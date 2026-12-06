using System.Globalization;
using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public sealed class Stm32H7FdcanNode : CanBusNodeBase, IStm32H7ClockConsumer
{
    public const uint MaxMessageRamWords = 2559u; // 2560 - 1 guard for ST HAL L6161 off-by-one bug
    public const ushort DefaultStdFilters = 32;
    public const ushort DefaultExtFilters = 16;
    public const ushort MaxStdFilters = 128;
    public const ushort MaxExtFilters = 64;
    public const uint StdFilterWordBytes = 4u;
    public const uint ExtFilterWordBytes = 8u;
    public const uint FilterShadowAlign = 4u;
    public const byte MaxHwRxFifo0Depth = 64;
    public const byte MaxHwTxFifoDepth = 32;

    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string FdcanHeader = "<arch/chip/stm32h7_fdcan.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CStruct FdcanDriverConfigSchema = new(
        new CType("stm32h7_fdcan_driver_config_t", FdcanHeader),
        [
            new CField("instance", new CIdent("FDCAN1_BASE", HalHeader, 0x4000A000UL, CIntKind.UIntPtr)),
            new CField("rx_ring_buf", new CRefStorage(new StorageRequest("proto_can_rx_ring", CanFamily.DefaultRxRingBytes, CanFamily.FrameAlign))),
            new CField("std_filter_shadow", new CRefStorage(new StorageRequest("proto_can_std_filters", DefaultStdFilters * StdFilterWordBytes, FilterShadowAlign))),
            new CField("ext_filter_shadow", new CRefStorage(new StorageRequest("proto_can_ext_filters", DefaultExtFilters * ExtFilterWordBytes, FilterShadowAlign))),
            new CField("instance_number", new CInt(1u, CIntKind.U32)),
            new CField("rx_ring_frames", new CInt(CanFamily.DefaultSwRxRingFrames, CIntKind.U32)),
            new CField("frame_format", new CIdent("FDCAN_FRAME_FD_BRS", HalHeader, 0x00000300UL, CIntKind.U32)),
            new CField("tx_fifo_queue_mode", new CIdent("FDCAN_TX_FIFO_OPERATION", HalHeader, 0x00000000UL, CIntKind.U32)),
            new CField("elmt_size_code", new CIdent("FDCAN_DATA_BYTES_64", HalHeader, 0x12UL, CIntKind.U32)),
            new CField("msg_ram_offset", new CInt(0u, CIntKind.U16)),
            new CField("msg_ram_words", new CInt(928u, CIntKind.U16)),
            new CField("nominal_prescaler", new CInt(1u, CIntKind.U16)),
            new CField("nominal_tseg1", new CInt(127u, CIntKind.U16)),
            new CField("nominal_tseg2", new CInt(32u, CIntKind.U16)),
            new CField("nominal_sjw", new CInt(32u, CIntKind.U16)),
            new CField("data_prescaler", new CInt(1u, CIntKind.U8)),
            new CField("data_tseg1", new CInt(11u, CIntKind.U8)),
            new CField("data_tseg2", new CInt(4u, CIntKind.U8)),
            new CField("data_sjw", new CInt(4u, CIntKind.U8)),
            new CField("tdc_offset", new CInt(11u, CIntKind.U8)),
            new CField("tdc_filter", new CInt(0u, CIntKind.U8)),
            new CField("std_filters", new CInt(32u, CIntKind.U8)),
            new CField("ext_filters", new CInt(16u, CIntKind.U8)),
            new CField("hw_rx_fifo0_depth", new CInt(32u, CIntKind.U8)),
            new CField("hw_tx_fifo_depth", new CInt(16u, CIntKind.U8)),
            new CField("max_payload_bytes", new CInt(64u, CIntKind.U8)),
            new CField("transport_mode", FamilyDmaCaps.MapTransportMode(TransportMode.Irq)),
            new CField("tdc_enable", new CBool(true)),
            new CField("iso_mode", new CBool(true)),
            new CField("auto_retransmit", new CBool(true))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_fdcan_driver",
        Compatible: "st,stm32h7-fdcan",
        Header: FdcanHeader,
        ConfigSymbol: "STM32H7_FDCAN",
        Family: CanFamily.Ref,
        ConfigSchema: FdcanDriverConfigSchema,
        SupportsPoll: true,
        SupportsIrq: true,
        SupportsDma: false,
        PrivStateType: new CType("stm32h7_fdcan_priv_storage", FdcanHeader));

    private ushort compiledMessageRamOffset;
    private ushort compiledMessageRamWords;
    private StorageRequest? stdFilterShadowStorage;
    private StorageRequest? extFilterShadowStorage;

    public PartSelection Part { get; }
    public Stm32H7ClockPlanAdapter ClockPlan { get; }
    public FDCANPeripheral Instance { get; }
    public ChipPin Tx { get; }
    public ChipPin Rx { get; }
    public uint NominalSamplePointPermille { get; }
    public uint DataSamplePointPermille { get; }
    public byte HwRxFifo0Depth { get; }
    public byte HwTxFifoDepth { get; }
    public bool IsoMode { get; }
    public bool AutoRetransmit { get; }
    public byte NvicPriority { get; }

    public ushort MessageRamOffset => compiledMessageRamOffset;
    public ushort MessageRamWords => compiledMessageRamWords != 0 ? compiledMessageRamWords : ComputeMessageRamWords();

    public Stm32H7FdcanNode(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clockPlan,
        FDCANPeripheral instance,
        ChipPin tx,
        ChipPin rx,
        uint nominalBps = 500_000,
        uint? dataBps = null,
        uint nominalSamplePointPermille = 800,
        uint dataSamplePointPermille = 750,
        byte maxPayloadBytes = 64,
        ushort stdFilters = DefaultStdFilters,
        ushort extFilters = DefaultExtFilters,
        byte hwRxFifo0Depth = 32,
        byte hwTxFifoDepth = 16,
        ushort swRxRingFrames = CanFamily.DefaultSwRxRingFrames,
        CanMode mode = CanMode.Normal,
        CanTxMode txMode = CanTxMode.Fifo,
        bool isoMode = true,
        bool autoRetransmit = true,
        bool? fdEnabled = null,
        bool? brsEnabled = null,
        TransportMode transport = TransportMode.Irq,
        byte nvicPriority = 8,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(
            name: name,
            nominalBps: nominalBps,
            dataBps: dataBps ?? nominalBps,
            stdFilterCapacity: stdFilters,
            extFilterCapacity: extFilters,
            swRxRingFrames: swRxRingFrames,
            maxPayloadBytes: maxPayloadBytes,
            initialMode: mode,
            txMode: txMode,
            fdEnabled: ResolveFdEnabled(fdEnabled, brsEnabled, maxPayloadBytes, nominalBps, dataBps),
            brsEnabled: ResolveBrsEnabled(fdEnabled, brsEnabled, maxPayloadBytes, nominalBps, dataBps),
            transport: transport,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember)
    {
        ArgumentNullException.ThrowIfNull(part);
        ArgumentNullException.ThrowIfNull(clockPlan);
        ArgumentNullException.ThrowIfNull(instance);
        ArgumentNullException.ThrowIfNull(tx);
        ArgumentNullException.ThrowIfNull(rx);

        Part = part;
        ClockPlan = clockPlan;
        Instance = instance;
        Tx = tx;
        Rx = rx;
        NominalSamplePointPermille = nominalSamplePointPermille;
        DataSamplePointPermille = dataSamplePointPermille;
        HwRxFifo0Depth = hwRxFifo0Depth;
        HwTxFifoDepth = hwTxFifoDepth;
        IsoMode = isoMode;
        AutoRetransmit = autoRetransmit;
        NvicPriority = nvicPriority;
        compiledMessageRamWords = ComputeMessageRamWords();
    }

    public override DriverRef Driver => DriverRef;

    public uint EffectiveStdFilterShadowBytes =>
        StdFilterCapacity > 0
            ? AlignShadowBytes(checked((uint)StdFilterCapacity * StdFilterWordBytes))
            : 0u;

    public uint EffectiveExtFilterShadowBytes =>
        checked((uint)ExtFilterCapacity * ExtFilterWordBytes);

    private StorageRequest? StdFilterShadowStorage =>
        EffectiveStdFilterShadowBytes > 0u
            ? (stdFilterShadowStorage ??= new StorageRequest($"{Name}_std_filters", EffectiveStdFilterShadowBytes, FilterShadowAlign, RxRingMemoryDomain))
            : null;

    private StorageRequest? ExtFilterShadowStorage =>
        EffectiveExtFilterShadowBytes > 0u
            ? (extFilterShadowStorage ??= new StorageRequest($"{Name}_ext_filters", EffectiveExtFilterShadowBytes, FilterShadowAlign, RxRingMemoryDomain))
            : null;

    public override IEnumerable<StorageRequest> Storage
    {
        get
        {
            foreach (var st in base.Storage)
                yield return st;
            if (StdFilterShadowStorage is { } std)
                yield return std;
            if (ExtFilterShadowStorage is { } ext)
                yield return ext;
        }
    }

    internal static uint AlignShadowBytes(uint rawBytes) =>
        checked((rawBytes + (CanFamily.FrameAlign - 1u)) & ~(CanFamily.FrameAlign - 1u));

    public ushort ComputeMessageRamWords()
    {
        uint payloadWords = MaxPayloadBytes / 4u;
        uint elemWords = 2u + payloadWords;
        ulong total = (ulong)StdFilterCapacity * 1UL +
                      (ulong)ExtFilterCapacity * 2UL +
                      (ulong)HwRxFifo0Depth * elemWords +
                      (ulong)HwTxFifoDepth * elemWords;
        return total > ushort.MaxValue ? ushort.MaxValue : (ushort)total;
    }

    internal void SetCompiledMessageRamLayout(uint offsetWords, uint lengthWords)
    {
        compiledMessageRamOffset = (ushort)Math.Min(offsetWords, ushort.MaxValue);
        compiledMessageRamWords = (ushort)Math.Min(lengthWords, ushort.MaxValue);
    }

    public bool TrySolveTiming(out Stm32H7FdcanBitTimingSolution solution, out string error, out string category)
    {
        solution = default;
        error = string.Empty;
        category = "OSCFG_CLOCK_CONFLICT";

        if (ClockPlan.HasZeroDivider())
        {
            error = $"FDCAN '{Name}' cannot solve bit timing because the clock plan contains a zero divider.";
            return false;
        }

        uint kerHz;
        try
        {
            kerHz = ClockPlan.Plan.FdcanKernelHz(Instance);
        }
        catch (InvalidDataException ex)
        {
            error = Stm32H7ClockPlanAdapter.StripOscfgPrefix(ex.Message);
            return false;
        }

        return Stm32H7FdcanBitTimingSolver.TrySolve(
            kerHz,
            NominalBps,
            DataBps,
            FdEnabled,
            BrsEnabled,
            NominalSamplePointPermille,
            DataSamplePointPermille,
            out solution,
            out error,
            out category,
            maxKernelHz: Part.LineProfile.MaxFdcanKernelHz);
    }

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            // Shared RCC APB1H FDCAN clock gate: claim ONLY "clock-gate" (consistent-shared),
            // never exclusive "clock", so FDCAN1/2/3 coexist cleanly on one board.
            var clockCfg = new CStruct(
                Stm32H7Providers.Rcc.ConfigType,
                [
                    new CField("bus_group", new CIdent(Instance.BusGroupMacro, VariantHeader, Instance.BusGroupVal, CIntKind.U32)),
                    new CField("ll_bus_periph", new CIdent(Instance.BusPeriphMacro, LlBusHeader, Instance.BusPeriphVal, CIntKind.U32)),
                    new CField("hal_periph_clk", new CIdent(Instance.PeriphClkMacro, HalHeader, Instance.PeriphClkVal, CIntKind.U64))
                ]);
            yield return new ResourceUse(
                Stm32H7Providers.Rcc,
                clockCfg,
                [new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.BusPeriphVal:X}")]);

            var pinCfg = Stm32H7Providers.BuildGpioConfig(
            [
                BuildCanPinSpec(Tx, Instance.Name + "_TX", pull: PinPull.None),
                BuildCanPinSpec(Rx, Instance.Name + "_RX", pull: PinPull.Up)
            ]);
            yield return new ResourceUse(
                Stm32H7Providers.Gpio,
                pinCfg,
                [
                    new ResourceKey("pin", Tx.GpioName),
                    new ResourceKey("pin", Rx.GpioName)
                ]);

            if (Transport != TransportMode.Poll)
            {
                // Single-line IT0 strategy (ILS = 0)
                var irqCfg = new CStruct(
                    Stm32H7Providers.Irq.ConfigType,
                    [
                        new CField("irqn", new CIdent(Instance.It0IrqMacro, HalHeader, unchecked((ulong)(long)Instance.It0InterruptNumber), CIntKind.I32)),
                        new CField("priority", new CInt(NvicPriority, CIntKind.U8))
                    ]);
                yield return new ResourceUse(
                    Stm32H7Providers.Irq,
                    irqCfg,
                    [new ResourceKey("irq", $"IRQ:{Instance.It0InterruptNumber}")]);
            }
        }
    }

    public override CValue HwConfig
    {
        get
        {
            Stm32H7FdcanBitTimingSolution timing = TrySolveTiming(out var solved, out _, out _)
                ? solved
                : new Stm32H7FdcanBitTimingSolution(1, 127, 32, 32, NominalBps, 0.0, 800, 1, 11, 4, 4, DataBps, 0.0, 750, false, 0, 0);

            CIdent frameFormatIdent = !FdEnabled
                ? new CIdent("FDCAN_FRAME_CLASSIC", HalHeader, 0x00000000UL, CIntKind.U32)
                : BrsEnabled
                    ? new CIdent("FDCAN_FRAME_FD_BRS", HalHeader, 0x00000300UL, CIntKind.U32)
                    : new CIdent("FDCAN_FRAME_FD_NO_BRS", HalHeader, 0x00000100UL, CIntKind.U32);

            CIdent txModeIdent = TxMode == CanTxMode.PriorityQueue
                ? new CIdent("FDCAN_TX_QUEUE_OPERATION", HalHeader, 0x40000000UL, CIntKind.U32)
                : new CIdent("FDCAN_TX_FIFO_OPERATION", HalHeader, 0x00000000UL, CIntKind.U32);

            CIdent elmtSizeIdent = MapDataFieldSize(MaxPayloadBytes);

            return new CStruct(
                Driver.ConfigType,
                [
                    new CField("instance", new CIdent(Instance.InstanceMacro + "_BASE", HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
                    new CField("rx_ring_buf", RxRingStorage is { } rs ? new CRefStorage(rs) : CNull.Value),
                    new CField("std_filter_shadow", StdFilterShadowStorage is { } ss ? new CRefStorage(ss) : CNull.Value),
                    new CField("ext_filter_shadow", ExtFilterShadowStorage is { } es ? new CRefStorage(es) : CNull.Value),
                    new CField("instance_number", new CInt(Instance.InstanceNumber, CIntKind.U32)),
                    new CField("rx_ring_frames", new CInt(SwRxRingFrames, CIntKind.U32)),
                    new CField("frame_format", frameFormatIdent),
                    new CField("tx_fifo_queue_mode", txModeIdent),
                    new CField("elmt_size_code", elmtSizeIdent),
                    new CField("msg_ram_offset", new CInt(compiledMessageRamOffset, CIntKind.U16)),
                    new CField("msg_ram_words", new CInt(MessageRamWords, CIntKind.U16)),
                    new CField("nominal_prescaler", new CInt(timing.NominalPrescaler, CIntKind.U16)),
                    new CField("nominal_tseg1", new CInt(timing.NominalTimeSeg1, CIntKind.U16)),
                    new CField("nominal_tseg2", new CInt(timing.NominalTimeSeg2, CIntKind.U16)),
                    new CField("nominal_sjw", new CInt(timing.NominalSyncJumpWidth, CIntKind.U16)),
                    new CField("data_prescaler", new CInt(timing.DataPrescaler, CIntKind.U8)),
                    new CField("data_tseg1", new CInt(timing.DataTimeSeg1, CIntKind.U8)),
                    new CField("data_tseg2", new CInt(timing.DataTimeSeg2, CIntKind.U8)),
                    new CField("data_sjw", new CInt(timing.DataSyncJumpWidth, CIntKind.U8)),
                    new CField("tdc_offset", new CInt(timing.TdcOffset, CIntKind.U8)),
                    new CField("tdc_filter", new CInt(timing.TdcFilter, CIntKind.U8)),
                    new CField("std_filters", new CInt(Math.Min(StdFilterCapacity, (ushort)byte.MaxValue), CIntKind.U8)),
                    new CField("ext_filters", new CInt(Math.Min(ExtFilterCapacity, (ushort)byte.MaxValue), CIntKind.U8)),
                    new CField("hw_rx_fifo0_depth", new CInt(HwRxFifo0Depth, CIntKind.U8)),
                    new CField("hw_tx_fifo_depth", new CInt(HwTxFifoDepth, CIntKind.U8)),
                    new CField("max_payload_bytes", new CInt(MaxPayloadBytes, CIntKind.U8)),
                    new CField("transport_mode", FamilyDmaCaps.MapTransportMode(Transport)),
                    new CField("tdc_enable", new CBool(timing.TdcEnable)),
                    new CField("iso_mode", new CBool(IsoMode)),
                    new CField("auto_retransmit", new CBool(AutoRetransmit))
                ]);
        }
    }

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);

        uint fwKerHz = plan.FdcanKernelHz(Instance);
        if (plan.FdcanSource == FdcanClockSource.None || fwKerHz == 0u)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"FDCAN '{Name}' ({Instance.Name}) requires a non-zero firmware FDCAN kernel clock (ClockPlan.FdcanSource != None).");
            return;
        }

        uint maxFdcanHz = Part.LineProfile.MaxFdcanKernelHz;
        if (fwKerHz > maxFdcanHz)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"FDCAN '{Name}' ({Instance.Name}) firmware FDCAN kernel clock ({fwKerHz} Hz) exceeds {maxFdcanHz / 1_000_000u} MHz {Part.Part} ceiling.");
            return;
        }

        if (ClockPlan.Plan.FdcanSource != plan.FdcanSource)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"FDCAN '{Name}' ({Instance.Name}) selects FdcanSource={ClockPlan.Plan.FdcanSource}, conflicting with firmware FdcanSource={plan.FdcanSource} compiled from main board.");
            return;
        }

        uint devKerHz = ClockPlan.HasZeroDivider() ? fwKerHz : ClockPlan.Plan.FdcanKernelHz(Instance);
        if (devKerHz != fwKerHz)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"FDCAN '{Name}' ({Instance.Name}) expects FDCAN kernel clock {devKerHz} Hz, conflicting with firmware FDCAN clock {fwKerHz} Hz.");
            return;
        }

        if (!Stm32H7FdcanBitTimingSolver.TrySolve(
                fwKerHz,
                NominalBps,
                DataBps,
                FdEnabled,
                BrsEnabled,
                NominalSamplePointPermille,
                DataSamplePointPermille,
                out _,
                out string err,
                out string cat,
                maxKernelHz: maxFdcanHz))
        {
            ctx.Error(Source, cat, $"FDCAN '{Name}' ({Instance.Name}): {err}");
        }
    }

    internal static void ValidateAlsoSupportClock(
        Stm32H7FirmwareClockContext fwClock,
        SourceRef source,
        ValidationContext ctx)
    {
        uint maxFdcanHz = fwClock.Plan.MaxFdcanKernelHz;
        if (fwClock.Plan.FdcanSource == FdcanClockSource.None ||
            fwClock.Plan.FdcanKerHz == 0u ||
            fwClock.Plan.FdcanKerHz > maxFdcanHz)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"Firmware.AlsoSupport includes {DriverRef.ConfigSymbol}, which requires a valid firmware FDCAN kernel clock (ClockPlan.FdcanSource != None and 0 < FdcanKerHz <= {maxFdcanHz / 1_000_000u} MHz).");
        }
    }

    public override void Validate(ValidationContext ctx)
    {
        base.Validate(ctx);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"FDCAN peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u || Instance.InstanceNumber == 0u)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"FDCAN peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        ctx.Claim(new ResourceKey("can", Instance.Name), Source, Name, "OSCFG_RESOURCE_CONFLICT");

        if (Tx.GpioName == Rx.GpioName)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"FDCAN '{Name}' TX and RX must use distinct GPIO lines.");
        }

        foreach (var (pin, sig) in new[]
        {
            (Tx, Instance.Name + "_TX"),
            (Rx, Instance.Name + "_RX")
        })
        {
            if (!ReferenceEquals(pin.Part, Part))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"Pin '{pin.Name}' belongs to '{pin.Part.Part}', expected '{Part.Part}'.");
                continue;
            }

            if (!pin.Signals.Contains(sig))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"Pin '{pin.Name}' does not support signal '{sig}' on {Part.Part} ({Part.Package}).");
                continue;
            }

            try
            {
                _ = pin.AlternateFunction(sig);
            }
            catch (InvalidDataException ex)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT", Stm32H7ClockPlanAdapter.StripOscfgPrefix(ex.Message));
            }
        }

        if (StdFilterCapacity > MaxStdFilters)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FDCAN '{Name}' stdFilters ({StdFilterCapacity}) exceeds STM32H7 hardware limit ({MaxStdFilters}).");
        }

        if (ExtFilterCapacity > MaxExtFilters)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FDCAN '{Name}' extFilters ({ExtFilterCapacity}) exceeds STM32H7 hardware limit ({MaxExtFilters}).");
        }

        if (HwRxFifo0Depth is 0 or > MaxHwRxFifo0Depth)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FDCAN '{Name}' hwRxFifo0Depth ({HwRxFifo0Depth}) must be within 1..{MaxHwRxFifo0Depth}.");
        }

        if (HwTxFifoDepth is 0 or > MaxHwTxFifoDepth)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FDCAN '{Name}' hwTxFifoDepth ({HwTxFifoDepth}) must be within 1..{MaxHwTxFifoDepth}.");
        }

        if (Transport != TransportMode.Poll && NvicPriority is < 8 or > 15)
        {
            ctx.Error(Source, "OSCFG_IRQ_CONFLICT",
                $"FDCAN '{Name}' NVIC priority ({NvicPriority}) must be within kernel-safe range 8..15.");
        }

        if (ClockPlan.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"FDCAN '{Name}' ({Instance.Name}) cannot solve bit timing because the clock plan contains a zero divider.");
            return;
        }

        uint kerHz;
        try
        {
            ClockPlan.Plan.Validate();
            kerHz = ClockPlan.Plan.FdcanKernelHz(Instance);
        }
        catch (InvalidDataException ex)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", Stm32H7ClockPlanAdapter.StripOscfgPrefix(ex.Message));
            return;
        }

        if (ClockPlan.Plan.FdcanSource == FdcanClockSource.None || kerHz == 0u)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"FDCAN '{Name}' ({Instance.Name}) requires ClockPlan.FdcanSource != FdcanClockSource.None (e.g., Pll2Q = 80 MHz).");
            return;
        }

        ctx.CheckConsistentValue(
            new ResourceKey("clock-mux", "Fdcan"),
            ClockPlan.Plan.FdcanSource.ToString(),
            Source,
            ownerLabel: $"FDCAN '{Name}'",
            conflictCategory: "OSCFG_CLOCK_CONFLICT");

        if (!Stm32H7FdcanBitTimingSolver.TrySolve(
                kerHz,
                NominalBps,
                DataBps,
                FdEnabled,
                BrsEnabled,
                NominalSamplePointPermille,
                DataSamplePointPermille,
                out _,
                out string solverErr,
                out string solverCat,
                maxKernelHz: Part.LineProfile.MaxFdcanKernelHz))
        {
            ctx.Error(Source, solverCat, $"FDCAN '{Name}' ({Instance.Name}): {solverErr}");
        }
    }

    internal static void CompileSharedMessageRam(IPlatform platform, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(platform);
        ArgumentNullException.ThrowIfNull(ctx);

        var nodes = platform.Devices
            .OfType<Stm32H7FdcanNode>()
            .OrderBy(static n => n.Instance.InstanceNumber)
            .ThenBy(static n => n.Name, StringComparer.Ordinal)
            .ToArray();

        if (nodes.Length == 0)
            return;

        uint offset = 0u;
        foreach (var node in nodes)
        {
            uint words = node.ComputeMessageRamWords();
            node.SetCompiledMessageRamLayout(offset, words);
            offset = checked(offset + words);
        }

        if (offset > MaxMessageRamWords)
        {
            var culprit = nodes[^1];
            string breakdown = string.Join(", ", nodes.Select(n =>
                string.Create(CultureInfo.InvariantCulture, $"{n.Name}({n.Instance.Name})={n.ComputeMessageRamWords()}W")));
            ctx.Error(
                culprit.Source,
                "OSCFG_MEMORY_BUDGET",
                $"STM32H7 FDCAN shared Message RAM total ({offset} words: {breakdown}) exceeds {MaxMessageRamWords}-word limit (10 KB minus 1-word ST HAL guard).");
        }
    }

    private static bool ResolveFdEnabled(
        bool? fdEnabled,
        bool? brsEnabled,
        byte maxPayloadBytes,
        uint nominalBps,
        uint? dataBps)
    {
        if (fdEnabled.HasValue)
            return fdEnabled.Value;
        if (brsEnabled == true)
            return true;
        return maxPayloadBytes > 8 || (dataBps.HasValue && dataBps.Value != nominalBps);
    }

    private static bool ResolveBrsEnabled(
        bool? fdEnabled,
        bool? brsEnabled,
        byte maxPayloadBytes,
        uint nominalBps,
        uint? dataBps)
    {
        if (brsEnabled.HasValue)
            return brsEnabled.Value;
        bool fd = ResolveFdEnabled(fdEnabled, brsEnabled, maxPayloadBytes, nominalBps, dataBps);
        return fd && dataBps.HasValue && dataBps.Value != nominalBps;
    }

    private static CIdent MapDataFieldSize(byte payloadBytes) => payloadBytes switch
    {
        8  => new CIdent("FDCAN_DATA_BYTES_8",  HalHeader, 0x04UL, CIntKind.U32),
        12 => new CIdent("FDCAN_DATA_BYTES_12", HalHeader, 0x05UL, CIntKind.U32),
        16 => new CIdent("FDCAN_DATA_BYTES_16", HalHeader, 0x06UL, CIntKind.U32),
        20 => new CIdent("FDCAN_DATA_BYTES_20", HalHeader, 0x07UL, CIntKind.U32),
        24 => new CIdent("FDCAN_DATA_BYTES_24", HalHeader, 0x08UL, CIntKind.U32),
        32 => new CIdent("FDCAN_DATA_BYTES_32", HalHeader, 0x0AUL, CIntKind.U32),
        48 => new CIdent("FDCAN_DATA_BYTES_48", HalHeader, 0x0EUL, CIntKind.U32),
        _  => new CIdent("FDCAN_DATA_BYTES_64", HalHeader, 0x12UL, CIntKind.U32)
    };

    private static CInt BuildCanPinSpec(ChipPin pin, string signal, PinPull pull)
    {
        uint af = 0u;
        try
        {
            af = pin.AlternateFunction(signal);
        }
        catch (InvalidDataException)
        {
        }

        return Stm32H7Providers.BuildPinSpec(
            pin,
            alternate: af,
            mode: Stm32H7GpioPinMode.AlternatePushPull,
            pull: pull,
            speed: PinSpeed.VeryHigh, // 5 Mbps CAN-FD signal integrity
            initialHigh: true);
    }
}

public static class Stm32H7Fdcan
{
    public static Stm32H7FdcanNode Create(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clockPlan,
        FDCANPeripheral instance,
        ChipPin tx,
        ChipPin rx,
        uint nominalBps = 500_000,
        uint? dataBps = null,
        uint nominalSamplePointPermille = 800,
        uint dataSamplePointPermille = 750,
        byte maxPayloadBytes = 64,
        ushort stdFilters = Stm32H7FdcanNode.DefaultStdFilters,
        ushort extFilters = Stm32H7FdcanNode.DefaultExtFilters,
        byte hwRxFifo0Depth = 32,
        byte hwTxFifoDepth = 16,
        ushort swRxRingFrames = CanFamily.DefaultSwRxRingFrames,
        CanMode mode = CanMode.Normal,
        CanTxMode txMode = CanTxMode.Fifo,
        bool isoMode = true,
        bool autoRetransmit = true,
        bool? fdEnabled = null,
        bool? brsEnabled = null,
        TransportMode transport = TransportMode.Irq,
        byte nvicPriority = 8,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            name: name,
            part: part,
            clockPlan: clockPlan,
            instance: instance,
            tx: tx,
            rx: rx,
            nominalBps: nominalBps,
            dataBps: dataBps,
            nominalSamplePointPermille: nominalSamplePointPermille,
            dataSamplePointPermille: dataSamplePointPermille,
            maxPayloadBytes: maxPayloadBytes,
            stdFilters: stdFilters,
            extFilters: extFilters,
            hwRxFifo0Depth: hwRxFifo0Depth,
            hwTxFifoDepth: hwTxFifoDepth,
            swRxRingFrames: swRxRingFrames,
            mode: mode,
            txMode: txMode,
            isoMode: isoMode,
            autoRetransmit: autoRetransmit,
            fdEnabled: fdEnabled,
            brsEnabled: brsEnabled,
            transport: transport,
            nvicPriority: nvicPriority,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);

    public static DriverSupport Support(
        int maxDevices = 1,
        uint? swRxRingFrames = null,
        TransportMode transport = TransportMode.Irq,
        uint? stdFilters = null,
        uint? extFilters = null,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "")
    {
        if (maxDevices <= 0)
        {
            throw new ArgumentOutOfRangeException(
                nameof(maxDevices),
                "FDCAN DriverSupport maxDevices must be greater than 0.");
        }

        uint baseFrames = swRxRingFrames ?? checked((uint)maxDevices * CanFamily.DefaultSwRxRingFrames);
        uint effStd = stdFilters ?? checked((uint)maxDevices * Stm32H7FdcanNode.DefaultStdFilters);
        uint effExt = extFilters ?? checked((uint)maxDevices * Stm32H7FdcanNode.DefaultExtFilters);
        uint maxOdd = Math.Min(effStd, (uint)maxDevices);
        if (((maxOdd ^ effStd) & 1u) != 0u)
            maxOdd--;
        uint shadowBytes = checked(
            (effStd + maxOdd) * Stm32H7FdcanNode.StdFilterWordBytes +
            effExt * Stm32H7FdcanNode.ExtFilterWordBytes);
        uint extraFrames = shadowBytes == 0u
            ? 0u
            : checked((shadowBytes + CanFamily.FrameBytes - 1u) / CanFamily.FrameBytes);
        return CanFamily.Support(
            Stm32H7FdcanNode.DriverRef,
            maxDevices,
            checked(baseFrames + extraFrames),
            transport,
            file,
            member);
    }
}
