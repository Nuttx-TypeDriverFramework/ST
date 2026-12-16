using System.Globalization;
using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public sealed record Fdcan : CanBusNodeBase, IStm32H7ClockConsumer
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
            new CField("instance", new CInt(0UL, CIntKind.UIntPtr)),
            new CField("std_filter_shadow", new CRefStorage(new StorageRequest("proto_can_std_filters", DefaultStdFilters * StdFilterWordBytes, FilterShadowAlign))),
            new CField("ext_filter_shadow", new CRefStorage(new StorageRequest("proto_can_ext_filters", DefaultExtFilters * ExtFilterWordBytes, FilterShadowAlign))),
            new CField("instance_number", new CInt(1u, CIntKind.U32)),
            new CField("frame_format", new CInt(0UL, CIntKind.Hex32)),
            new CField("tx_fifo_queue_mode", new CInt(0UL, CIntKind.Hex32)),
            new CField("elmt_size_code", new CInt(0UL, CIntKind.U32)),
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

    // Self-tagged tuple prevents stale layout carryover across record 'with' clones without hand-written copy ctors.
    private (Fdcan Owner, ushort Offset, ushort Words)? compiledMessageRam;
    private StorageRequest? stdFilterShadowStorage;
    private StorageRequest? extFilterShadowStorage;

    public Fdcan(
        string name,
        FDCANPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, null, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    public FDCANPeripheral Instance { get; init; }
    public required ChipPin Tx { get; init; }
    public required ChipPin Rx { get; init; }
    public CanBitRate BitRate { get; init; } = CanBitRate.Fd(500_000);
    public byte HwRxFifo0Depth { get; init; } = 32;
    public byte HwTxFifoDepth { get; init; } = 16;
    public bool IsoMode { get; init; } = true;
    public bool AutoRetransmit { get; init; } = true;
    public PollOrIrq Transfer { get; init; } = Io.Irq;
    public byte NvicPriority { get; init; } = 8;

    private PartSelection? BoundPart { get; init; }
    private Stm32H7ClockPlan? BoundClock { get; init; }

    public PartSelection Part => BoundPart ?? Instance.Part;
    public bool IsBound => BoundClock is not null;

    public override uint NominalBps => BitRate?.NominalBps ?? 0u;
    public override uint DataBps => BitRate?.DataBps ?? 0u;
    public uint NominalSamplePointPermille => BitRate?.NominalSamplePointPermille ?? 800u;
    public uint DataSamplePointPermille => BitRate?.DataSamplePointPermille ?? 750u;
    public override byte MaxPayloadBytes => BitRate?.MaxPayloadBytes ?? 8;
    public override bool FdEnabled => BitRate?.FdEnabled ?? false;
    public override bool BrsEnabled => BitRate?.BrsEnabled ?? false;
    public override TransportMode Transport => Transfer.Mode;

    public ushort EffectiveMessageRamOffset =>
        compiledMessageRam is { } m && ReferenceEquals(m.Owner, this) ? m.Offset : (ushort)0;

    public ushort EffectiveMessageRamWords =>
        compiledMessageRam is { } m && ReferenceEquals(m.Owner, this) && m.Words != 0
            ? m.Words
            : ComputeMessageRamWords();

    public ushort MessageRamOffset => EffectiveMessageRamOffset;
    public ushort MessageRamWords => EffectiveMessageRamWords;

    public override DriverRef Driver => DriverRef;

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        var clone = (Fdcan)base.Bind(ctx);
        if (ctx.IsRemapOnly)
            return clone;

        var part = Stm32H7BindHelpers.BindPart(ctx, Source, Name);
        var clock = Stm32H7BindHelpers.BindClock(ctx, Source, Name);
        var bound = clone with { BoundPart = part, BoundClock = clock };
        bound.compiledMessageRam = null;
        return bound;
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    public uint EffectiveStdFilterShadowBytes =>
        StdFilters > 0
            ? AlignShadowBytes(checked((uint)StdFilters * StdFilterWordBytes))
            : 0u;

    public uint EffectiveExtFilterShadowBytes =>
        checked((uint)ExtFilters * ExtFilterWordBytes);

    private StorageRequest? StdFilterShadowStorage =>
        EffectiveStdFilterShadowBytes > 0u
            ? StorageRequest.GetOrRebuild(ref stdFilterShadowStorage, $"{Name}_std_filters", EffectiveStdFilterShadowBytes, FilterShadowAlign, RxRingMemoryDomain)
            : null;

    private StorageRequest? ExtFilterShadowStorage =>
        EffectiveExtFilterShadowBytes > 0u
            ? StorageRequest.GetOrRebuild(ref extFilterShadowStorage, $"{Name}_ext_filters", EffectiveExtFilterShadowBytes, FilterShadowAlign, RxRingMemoryDomain)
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
        ulong total = (ulong)StdFilters * 1UL +
                      (ulong)ExtFilters * 2UL +
                      (ulong)HwRxFifo0Depth * elemWords +
                      (ulong)HwTxFifoDepth * elemWords;
        return total > ushort.MaxValue ? ushort.MaxValue : (ushort)total;
    }

    internal void SetCompiledMessageRamLayout(uint offsetWords, uint lengthWords)
    {
        compiledMessageRam = (
            this,
            (ushort)Math.Min(offsetWords, ushort.MaxValue),
            (ushort)Math.Min(lengthWords, ushort.MaxValue));
    }

    public bool TrySolveTiming(out Stm32H7FdcanBitTimingSolution solution, out string error, out string category)
    {
        solution = default;
        error = string.Empty;
        category = "OSCFG_CLOCK_CONFLICT";

        var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
        if (clockPlan.HasZeroDivider())
        {
            error = $"FDCAN '{Name}' cannot solve bit timing because the clock plan contains a zero divider.";
            return false;
        }

        uint kerHz;
        try
        {
            kerHz = clockPlan.FdcanKernelHz(Instance);
        }
        catch (InvalidDataException ex)
        {
            error = HardwareDiagnostics.StripOscfgPrefix(ex.Message);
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
                    new CField("ll_bus_periph", new CIdent(Instance.BusPeriphMacro, LlBusHeader, Instance.BusPeriphVal, CIntKind.Hex32)),
                    new CField("hal_periph_clk", new CIdent(Instance.PeriphClkMacro, HalHeader, Instance.PeriphClkVal, CIntKind.Hex64))
                ]);
            yield return new ResourceUse(
                Stm32H7Providers.Rcc,
                clockCfg,
                [new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.BusPeriphVal:X}")]);

            if (Tx is not null && Rx is not null)
            {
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
            }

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
            Stm32H7FdcanBitTimingSolution timing = BoundClock is not null && TrySolveTiming(out var solved, out _, out _)
                ? solved
                : new Stm32H7FdcanBitTimingSolution(1, 127, 32, 32, NominalBps, 0.0, 800, 1, 11, 4, 4, DataBps, 0.0, 750, false, 0, 0);

            CIdent frameFormatIdent = !FdEnabled
                ? new CIdent("FDCAN_FRAME_CLASSIC", HalHeader, 0x00000000UL, CIntKind.Hex32)
                : BrsEnabled
                    ? new CIdent("FDCAN_FRAME_FD_BRS", HalHeader, 0x00000300UL, CIntKind.Hex32)
                    : new CIdent("FDCAN_FRAME_FD_NO_BRS", HalHeader, 0x00000100UL, CIntKind.Hex32);

            CIdent txModeIdent = TxMode == CanTxMode.PriorityQueue
                ? new CIdent("FDCAN_TX_QUEUE_OPERATION", HalHeader, 0x40000000UL, CIntKind.Hex32)
                : new CIdent("FDCAN_TX_FIFO_OPERATION", HalHeader, 0x00000000UL, CIntKind.Hex32);

            CIdent elmtSizeIdent = MapDataFieldSize(MaxPayloadBytes);

            return new CStruct(
                Driver.ConfigType,
                [
                    new CField("instance", new CIdent(Instance.InstanceMacro + "_BASE", HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
                    new CField("std_filter_shadow", StdFilterShadowStorage is { } ss ? new CRefStorage(ss) : CNull.Value),
                    new CField("ext_filter_shadow", ExtFilterShadowStorage is { } es ? new CRefStorage(es) : CNull.Value),
                    new CField("instance_number", new CInt(Instance.InstanceNumber, CIntKind.U32)),
                    new CField("frame_format", frameFormatIdent),
                    new CField("tx_fifo_queue_mode", txModeIdent),
                    new CField("elmt_size_code", elmtSizeIdent),
                    new CField("msg_ram_offset", new CInt(EffectiveMessageRamOffset, CIntKind.U16)),
                    new CField("msg_ram_words", new CInt(EffectiveMessageRamWords, CIntKind.U16)),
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
                    new CField("std_filters", new CInt(Math.Min(StdFilters, (ushort)byte.MaxValue), CIntKind.U8)),
                    new CField("ext_filters", new CInt(Math.Min(ExtFilters, (ushort)byte.MaxValue), CIntKind.U8)),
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

        var clk = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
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

        if (clk.FdcanSource != plan.FdcanSource)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"FDCAN '{Name}' ({Instance.Name}) selects FdcanSource={clk.FdcanSource}, conflicting with firmware FdcanSource={plan.FdcanSource} compiled from main board.");
            return;
        }

        uint devKerHz = clk.HasZeroDivider() ? fwKerHz : clk.FdcanKernelHz(Instance);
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
        ArgumentNullException.ThrowIfNull(ctx);
        var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);

        if (BitRate is null)
        {
            ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                $"FDCAN '{Name}' requires a non-null CanBitRate.");
        }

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

        if (Tx is null || Rx is null)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT", $"FDCAN '{Name}' requires non-null Tx and Rx pins.");
            return;
        }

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
                ctx.Error(Source, "OSCFG_PIN_CONFLICT", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
            }
        }

        if (StdFilters > MaxStdFilters)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FDCAN '{Name}' stdFilters ({StdFilters}) exceeds STM32H7 hardware limit ({MaxStdFilters}).");
        }

        if (ExtFilters > MaxExtFilters)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FDCAN '{Name}' extFilters ({ExtFilters}) exceeds STM32H7 hardware limit ({MaxExtFilters}).");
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

        if (Transport != TransportMode.Poll)
        {
            Stm32H7Providers.ValidateNvicPriority(ctx, Source, $"FDCAN '{Name}' NVIC priority", NvicPriority);
        }

        if (clockPlan.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"FDCAN '{Name}' ({Instance.Name}) cannot solve bit timing because the clock plan contains a zero divider.");
            return;
        }

        uint kerHz;
        try
        {
            clockPlan.Validate();
            kerHz = clockPlan.FdcanKernelHz(Instance);
        }
        catch (InvalidDataException ex)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
            return;
        }

        if (clockPlan.FdcanSource == FdcanClockSource.None || kerHz == 0u)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"FDCAN '{Name}' ({Instance.Name}) requires ClockPlan.FdcanSource != FdcanClockSource.None (e.g., Pll2Q = 80 MHz).");
            return;
        }

        ctx.CheckConsistentValue(
            new ResourceKey("clock-mux", "Fdcan"),
            clockPlan.FdcanSource.ToString(),
            Source,
            ownerLabel: $"FDCAN '{Name}'",
            conflictCategory: "OSCFG_CLOCK_CONFLICT");

        if (BitRate is not null && !Stm32H7FdcanBitTimingSolver.TrySolve(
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
            .OfType<Fdcan>()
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

    internal static void CompileOverlayMessageRam(
        IPlatform basePlatform,
        IReadOnlyList<IDeviceNode> overlayDevices,
        ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(basePlatform);
        ArgumentNullException.ThrowIfNull(overlayDevices);
        ArgumentNullException.ThrowIfNull(ctx);

        var overlayNodes = overlayDevices
            .OfType<Fdcan>()
            .OrderBy(static n => n.Instance.InstanceNumber)
            .ThenBy(static n => n.Name, StringComparer.Ordinal)
            .ToArray();

        if (overlayNodes.Length == 0)
            return;

        var baseNodes = basePlatform.Devices
            .OfType<Fdcan>()
            .OrderBy(static n => n.EffectiveMessageRamOffset)
            .ThenBy(static n => n.Instance.InstanceNumber)
            .ThenBy(static n => n.Name, StringComparer.Ordinal)
            .ToArray();

        var occupied = new List<(uint Start, uint End)>(baseNodes.Length + overlayNodes.Length);
        ulong baseWords = 0UL;
        foreach (var baseNode in baseNodes)
        {
            uint start = baseNode.EffectiveMessageRamOffset;
            uint words = baseNode.EffectiveMessageRamWords;
            uint end = (uint)Math.Min((ulong)start + words, uint.MaxValue);
            occupied.Add((start, end));
            baseWords += words;
        }
        occupied.Sort(static (a, b) => a.Start != b.Start ? a.Start.CompareTo(b.Start) : a.End.CompareTo(b.End));

        ulong totalAllWords = baseWords + overlayNodes.Aggregate(0UL, static (acc, n) => acc + n.ComputeMessageRamWords());
        foreach (var ovNode in overlayNodes)
        {
            uint words = ovNode.ComputeMessageRamWords();

            uint cursor = 0u;
            uint? placedOffset = null;
            foreach (var (occStart, occEnd) in occupied)
            {
                uint gapEnd = Math.Min(occStart, MaxMessageRamWords);
                if (gapEnd > cursor && gapEnd - cursor >= words)
                {
                    placedOffset = cursor;
                    break;
                }
                if (occEnd > cursor)
                    cursor = occEnd;
            }

            if (placedOffset is null && cursor <= MaxMessageRamWords && MaxMessageRamWords - cursor >= words)
                placedOffset = cursor;

            if (placedOffset is uint off)
            {
                ovNode.SetCompiledMessageRamLayout(off, words);
                occupied.Add((off, off + words));
                occupied.Sort(static (a, b) => a.Start != b.Start ? a.Start.CompareTo(b.Start) : a.End.CompareTo(b.End));
            }
            else
            {
                string breakdown = string.Join(", ",
                    baseNodes.Select(static n =>
                        string.Create(CultureInfo.InvariantCulture, $"{n.Name}({n.Instance.Name})={n.EffectiveMessageRamWords}W"))
                    .Concat(overlayNodes.Select(static n =>
                        string.Create(CultureInfo.InvariantCulture, $"{n.Name}({n.Instance.Name})={n.ComputeMessageRamWords()}W"))));
                ctx.Error(
                    ovNode.Source,
                    "OSCFG_MEMORY_BUDGET",
                    $"Overlay STM32H7 FDCAN '{ovNode.Name}' ({words}W) cannot fit in remaining shared Message RAM after base reservations ({totalAllWords}W total: {breakdown}; limit {MaxMessageRamWords}W).");
            }
        }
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

    public static DriverSupport Support(
        uint maxDevices = 1,
        uint? swRxRingFrames = null,
        TransportMode transport = TransportMode.Irq,
        uint? stdFilters = null,
        uint? extFilters = null,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "")
    {
        if (maxDevices == 0u)
        {
            throw new ArgumentOutOfRangeException(
                nameof(maxDevices),
                "FDCAN DriverSupport maxDevices must be greater than 0.");
        }

        uint baseFrames = swRxRingFrames ?? checked(maxDevices * CanFamily.DefaultSwRxRingFrames);
        uint effStd = stdFilters ?? checked(maxDevices * DefaultStdFilters);
        uint effExt = extFilters ?? checked(maxDevices * DefaultExtFilters);
        uint maxOdd = Math.Min(effStd, maxDevices);
        if (((maxOdd ^ effStd) & 1u) != 0u)
            maxOdd--;
        uint shadowBytes = checked(
            (effStd + maxOdd) * StdFilterWordBytes +
            effExt * ExtFilterWordBytes);
        uint extraFrames = shadowBytes == 0u
            ? 0u
            : checked((shadowBytes + CanFamily.FrameBytes - 1u) / CanFamily.FrameBytes);
        return CanFamily.Support(
            DriverRef,
            maxDevices,
            checked(baseFrames + extraFrames),
            transport,
            file,
            member);
    }
}
