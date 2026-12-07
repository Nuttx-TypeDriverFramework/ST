using System.Numerics;
using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public enum QspiFlashMode : byte
{
    Bank1 = 0,
    Bank2 = 1,
    DualFlash = 2,
}

public abstract record QspiFlashWiring
{
    private QspiFlashWiring() { }

    public abstract QspiFlashMode Mode { get; }

    public static QspiFlashWiring Bank1(IReadOnlyList<ChipPin> data) => new Bank1Wiring(data);
    public static QspiFlashWiring Bank2(IReadOnlyList<ChipPin> data) => new Bank2Wiring(data);
    public static QspiFlashWiring DualFlash(
        IReadOnlyList<ChipPin> bank1,
        IReadOnlyList<ChipPin> bank2) => new DualFlashWiring(bank1, bank2);

    internal sealed record Bank1Wiring(IReadOnlyList<ChipPin> Data) : QspiFlashWiring
    {
        public override QspiFlashMode Mode => QspiFlashMode.Bank1;
    }

    internal sealed record Bank2Wiring(IReadOnlyList<ChipPin> Data) : QspiFlashWiring
    {
        public override QspiFlashMode Mode => QspiFlashMode.Bank2;
    }

    internal sealed record DualFlashWiring(
        IReadOnlyList<ChipPin> Bank1Data,
        IReadOnlyList<ChipPin> Bank2Data) : QspiFlashWiring
    {
        public override QspiFlashMode Mode => QspiFlashMode.DualFlash;
    }
}

public sealed record QspiFlash : DeviceNode, IBindableDeviceNode, IMemoryWindowContributor, IStm32H7ClockConsumer
{
    public const uint MaxSdrClockHz = 133_000_000u;           // DS12110 STM32H743 VOS0 QUADSPI SDR ceiling
    public const uint MinFlashSizeBytes = 1u * 1024u * 1024u;
    public const uint MaxFlashSizeBytes = 128u * 1024u * 1024u; // Caps ES0392 FSIZE+1 <= 256 MiB MM window
    public const uint Max24BitPerChipBytes = 16u * 1024u * 1024u;
    public const uint MaxPageBytes = 512u;                    // Covers Dual-Flash 2 x 256 B pages
    public const uint MinDivider = 1u;
    public const uint MaxDivider = 256u;
    public const byte MinCsHighTimeCycles = 2;
    public const byte MaxCsHighTimeCycles = 8;
    public const ulong MinCsHighTimeNs = 50UL;

    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string QspiFlashHeader = "<arch/chip/stm32h7_qspi_flash.h>";
    private const string DmaHeader = "<nuttx/typed/dma.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CStruct QspiFlashDriverConfigSchema = new(
        new CType("stm32h7_qspi_flash_driver_config_t", QspiFlashHeader),
        [
            new CField("reg_base", new CInt(0UL, CIntKind.UIntPtr)),
            new CField("xip_base", new CInt(0UL, CIntKind.UIntPtr)),
            new CField("total_bytes", new CInt(64u * 1024u * 1024u, CIntKind.U32)),
            new CField("erase_size", new CInt(8192u, CIntKind.U32)),
            new CField("block_erase_size", new CInt(131072u, CIntKind.U32)),
            new CField("page_size", new CInt(512u, CIntKind.U32)),
            new CField("expected_jedec_id", new CInt(0x00000000UL, CIntKind.Hex32)),
            new CField("clock_divider", new CInt(2u, CIntKind.U32)),
            new CField("flash_mode", new CInt(0UL, CIntKind.U8)),
            new CField("mpu_region", new CInt(0UL, CIntKind.U8)),
            new CField("fsize_reg", new CInt(26u, CIntKind.U8)),
            new CField("cs_high_time_cycles", new CInt(6u, CIntKind.U8)),
            new CField("address_size_bits", new CInt(32u, CIntKind.U8)),
            new CField("quad_read_cmd", new CInt(0x6Cu, CIntKind.U8)),
            new CField("quad_read_dummy", new CInt(8u, CIntKind.U8)),
            new CField("quad_prog_cmd", new CInt(0x34u, CIntKind.U8)),
            new CField("sector_erase_cmd", new CInt(0x21u, CIntKind.U8)),
            new CField("block_erase_cmd", new CInt(0xDCu, CIntKind.U8)),
            new CField("transport_mode", MapTransportIdent(TransportMode.Irq)),
            new CField("irqn", new CInt(0UL, CIntKind.I32)),
            new CField("sample_shift_half", new CBool(true)),
            new CField("allow_xip_execute", new CBool(true)),
            new CField("volatile_qe_write", new CBool(true))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_qspi_flash_driver",
        Compatible: "st,stm32h7-qspi-flash",
        Header: QspiFlashHeader,
        ConfigSymbol: "STM32H7_QSPI_FLASH",
        Family: MtdFamily.Ref,
        ConfigSchema: QspiFlashDriverConfigSchema,
        SupportsPoll: true,
        SupportsIrq: true,
        SupportsDma: false,
        PrivStateType: new CType("stm32h7_qspi_flash_priv_storage", QspiFlashHeader));

    public QspiFlash(
        string name,
        QUADSPIPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    public QUADSPIPeripheral Instance { get; init; }
    public required ChipPin Ncs { get; init; }
    public required ChipPin Clk { get; init; }
    public required QspiFlashWiring Wiring { get; init; }
    public required QuadNorSpec Profile { get; init; }
    public uint MaxHz { get; init; } = 100_000_000u;
    public uint? ClockDivider { get; init; }
    public bool SampleShiftingHalfCycle { get; init; } = true;
    public bool AllowXipExecute { get; init; } = true;
    public PollOrIrq Transfer { get; init; } = Io.Irq;
    public byte NvicPriority { get; init; } = 10;
    public string? WindowName { get; init; }

    private PartSelection? BoundPart { get; init; }
    private Stm32H7ClockPlan? BoundClock { get; init; }

    public PartSelection Part => BoundPart ?? Instance.Part;
    public bool IsBound => BoundClock is not null;
    public TransportMode Transport => Transfer.Mode;

    public bool IsDualFlash => Wiring?.Mode == QspiFlashMode.DualFlash;
    public QspiFlashMode FlashMode => Wiring?.Mode ?? QspiFlashMode.Bank1;

    public override FamilyRef Family => MtdFamily.Ref;
    public override DriverRef Driver => DriverRef;
    public override InitLevel Level => InitLevel.Bus;

    public IDeviceNode Bind(NodeBindContext ctx)
    {
        if (ctx.IsRemapOnly)
            return this with { };

        var part = Stm32H7BindHelpers.BindPart(ctx, Source, Name);
        var clock = Stm32H7BindHelpers.BindClock(ctx, Source, Name);
        return this with { BoundPart = part, BoundClock = clock };
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    public string EffectiveWindowName =>
        !string.IsNullOrWhiteSpace(WindowName) ? WindowName.Trim() : Instance.Name;

    public byte MpuRegion => 12;

    private static CIdent MpuRegionIdent =>
        new("MPU_REGION_NUMBER12", HalHeader, 12UL, CIntKind.U8);

    private ulong EffectiveTotalBytesU64 =>
        Profile is null ? 0UL : (IsDualFlash ? (ulong)Profile.TotalBytes * 2UL : Profile.TotalBytes);

    private ulong EffectiveEraseSizeU64 =>
        Profile is null ? 0UL : (IsDualFlash ? (ulong)Profile.EraseSize * 2UL : Profile.EraseSize);

    private ulong EffectiveBlockEraseSizeU64 =>
        Profile is null ? 0UL : (IsDualFlash ? (ulong)Profile.BlockEraseSize * 2UL : Profile.BlockEraseSize);

    private ulong EffectivePageSizeU64 =>
        Profile is null ? 0UL : (IsDualFlash ? (ulong)Profile.PageSize * 2UL : Profile.PageSize);

    public uint EffectiveTotalBytes =>
        EffectiveTotalBytesU64 <= uint.MaxValue ? (uint)EffectiveTotalBytesU64 : 0u;

    public uint EffectiveEraseSize =>
        EffectiveEraseSizeU64 <= uint.MaxValue ? (uint)EffectiveEraseSizeU64 : 0u;

    public uint EffectiveBlockEraseSize =>
        EffectiveBlockEraseSizeU64 <= uint.MaxValue ? (uint)EffectiveBlockEraseSizeU64 : 0u;

    public uint EffectivePageSize =>
        EffectivePageSizeU64 <= uint.MaxValue ? (uint)EffectivePageSizeU64 : 0u;

    public byte EffectiveFsizeReg
    {
        get
        {
            ulong total = EffectiveTotalBytesU64;
            ulong minBytes = IsDualFlash ? MinFlashSizeBytes * 2UL : MinFlashSizeBytes;
            if (total < minBytes || total > MaxFlashSizeBytes || !BitOperations.IsPow2(total))
                return 0;

            return (byte)BitOperations.Log2(total);
        }
    }

    public byte EffectiveAddressSizeBits => Profile?.QuadReadCmd switch
    {
        0x6C or 0xEC => 32,
        0x6B or 0xEB => 24,
        _ => 0
    };

    public uint EffectiveMaxHz =>
        Profile is null ? 0u : (MaxHz > 0u ? Math.Min(MaxHz, Profile.MaxHz) : Profile.MaxHz);

    public uint ComputedClockDividerRaw
    {
        get
        {
            if (ClockDivider is { } manual)
                return manual;
            var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
            if (clockPlan.HasZeroDivider())
                return 0u;
            uint targetHz = EffectiveMaxHz;
            if (targetHz == 0u)
                return 0u;
            try
            {
                uint kerHz = clockPlan.QspiKernelHz(Instance);
                if (kerHz == 0u)
                    return 0u;
                ulong d = ((ulong)kerHz + targetHz - 1UL) / targetHz;
                return d > uint.MaxValue ? uint.MaxValue : (uint)d;
            }
            catch (Exception ex) when (ex is InvalidDataException or DivideByZeroException)
            {
                return 0u;
            }
        }
    }

    public uint EffectiveClockDivider =>
        Math.Clamp(ComputedClockDividerRaw, MinDivider, MaxDivider);

    public uint ActualClockHz
    {
        get
        {
            var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
            uint d = ComputedClockDividerRaw;
            if (d < MinDivider || d > MaxDivider || clockPlan.HasZeroDivider())
                return 0u;
            try
            {
                return clockPlan.QspiKernelHz(Instance) / d;
            }
            catch (Exception ex) when (ex is InvalidDataException or DivideByZeroException)
            {
                return 0u;
            }
        }
    }

    public byte EffectiveCsHighTimeCycles
    {
        get
        {
            if (BoundClock is null)
                return 6;
            uint actualHz = ActualClockHz;
            if (actualHz == 0u)
                return MaxCsHighTimeCycles;
            // ceil(50 ns * actualHz) + 1, clamped to [2..8]
            ulong cycles = ((ulong)actualHz * MinCsHighTimeNs + 999_999_999UL) / 1_000_000_000UL + 1UL;
            return (byte)Math.Clamp(cycles, (ulong)MinCsHighTimeCycles, (ulong)MaxCsHighTimeCycles);
        }
    }

    public override CValue FamilyConfig => new CStruct(
        MtdFamily.Ref.FamilyConfigType,
        [
            new CField("flags", new CInt(0, CIntKind.U32))
        ]);

    // Automatically contributes the QUADSPI (0x90000000) memory window so board.cs never
    // duplicates ExternalMemoryWindows["QUADSPI"]. At boot stm32h7_memory.c reads live
    // MPU Region 0 (NO_ACCESS) and guards runtime access as NONE until xip_enter() enables
    // MPU R12 and calls stm32h7_memory_refresh_window().
    public IEnumerable<MemoryWindow> MemoryWindows
    {
        get
        {
            if (Profile is null || Wiring is null || Instance.XipBase == 0u)
                yield break;

            ulong total = EffectiveTotalBytesU64;
            ulong minBytes = IsDualFlash ? MinFlashSizeBytes * 2UL : MinFlashSizeBytes;
            if (total < minBytes || total > MaxFlashSizeBytes || !BitOperations.IsPow2(total))
                yield break;

            MemoryAccess access = AllowXipExecute ? MemoryAccess.ReadExecute : MemoryAccess.Read;
            ulong masters =
                (1UL << (int)PartSelection.MdmaMasterId) |
                (1UL << (int)PartSelection.Dma2dMasterId) |
                (1UL << (int)PartSelection.LtdcMasterId);

            yield return new MemoryWindow(
                Name: EffectiveWindowName,
                CpuBase: Instance.XipBase,
                DmaBase: Instance.XipBase,
                Size: total,
                MasterMask: masters,
                Access: access,
                CachePolicy: CachePolicy.WriteThrough,
                CacheLineBytes: Part.CacheLineBytes);
        }
    }

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            // 1. Single QUADSPI AHB3 clock gate + RCC kernel clock query handle
            if (!string.IsNullOrWhiteSpace(Instance.BusGroupMacro) &&
                !string.IsNullOrWhiteSpace(Instance.BusPeriphMacro) &&
                !string.IsNullOrWhiteSpace(Instance.PeriphClkMacro))
            {
                var qspiClkCfg = new CStruct(
                    Stm32H7Providers.Rcc.ConfigType,
                    [
                        new CField("bus_group", new CIdent(Instance.BusGroupMacro, VariantHeader, Instance.BusGroupVal, CIntKind.U32)),
                        new CField("ll_bus_periph", new CIdent(Instance.BusPeriphMacro, LlBusHeader, Instance.BusPeriphVal, CIntKind.Hex32)),
                        new CField("hal_periph_clk", new CIdent(Instance.PeriphClkMacro, HalHeader, Instance.PeriphClkVal, CIntKind.Hex64))
                    ]);
                yield return new ResourceUse(
                    Stm32H7Providers.Rcc,
                    qspiClkCfg,
                    [
                        new ResourceKey("clock", Instance.Name),
                        new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.BusPeriphVal:X}")
                    ]);
            }

            // 2. 6 pins (Bank1 / Bank2) or 10 pins (DualFlash) in one GPIO resource
            if (TryGetValidPinPairs(out var pinPairs))
            {
                var pinSpecs = new CValue[pinPairs.Length];
                var pinClaims = new ResourceKey[pinPairs.Length];
                for (int i = 0; i < pinPairs.Length; i++)
                {
                    var (pin, sig) = pinPairs[i];
                    uint af = TryLookupAf(pin, sig);
                    pinSpecs[i] = Stm32H7Providers.BuildPinSpec(
                        pin,
                        alternate: af,
                        mode: Stm32H7GpioPinMode.AlternatePushPull,
                        pull: PinPull.None,
                        speed: PinSpeed.VeryHigh
                    );
                    pinClaims[i] = new ResourceKey("pin", pin.GpioName);
                }

                yield return new ResourceUse(
                    Stm32H7Providers.Gpio,
                    Stm32H7Providers.BuildGpioConfig(pinSpecs),
                    pinClaims);
            }

            // 3. NVIC QUADSPI_IRQn (only when Transport == Irq)
            if (Transport == TransportMode.Irq &&
                Instance.InterruptNumber >= 0 &&
                !string.IsNullOrWhiteSpace(Instance.IrqMacro))
            {
                var irqCfg = new CStruct(
                    Stm32H7Providers.Irq.ConfigType,
                    [
                        new CField("irqn", new CIdent(Instance.IrqMacro, HalHeader, unchecked((ulong)(long)Instance.InterruptNumber), CIntKind.I32)),
                        new CField("priority", new CInt(NvicPriority, CIntKind.U8))
                    ]);
                yield return new ResourceUse(
                    Stm32H7Providers.Irq,
                    irqCfg,
                    [new ResourceKey("irq", $"IRQ:{Instance.InterruptNumber}")]);
            }
        }
    }

    public override CValue HwConfig => new CStruct(
        Driver.ConfigType,
        [
            new CField("reg_base", !string.IsNullOrWhiteSpace(Instance.RegisterBaseMacro)
                ? new CIdent(Instance.RegisterBaseMacro, HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)
                : new CInt(Instance.RegisterBase, CIntKind.UIntPtr)),
            new CField("xip_base", !string.IsNullOrWhiteSpace(Instance.XipBaseMacro)
                ? new CIdent(Instance.XipBaseMacro, HalHeader, Instance.XipBase, CIntKind.UIntPtr)
                : new CInt(Instance.XipBase, CIntKind.UIntPtr)),
            new CField("total_bytes", new CInt(EffectiveTotalBytes, CIntKind.U32)),
            new CField("erase_size", new CInt(EffectiveEraseSize, CIntKind.U32)),
            new CField("block_erase_size", new CInt(EffectiveBlockEraseSize, CIntKind.U32)),
            new CField("page_size", new CInt(EffectivePageSize, CIntKind.U32)),
            new CField("expected_jedec_id", new CInt(Profile?.ExpectedJedecId ?? 0u, CIntKind.Hex32)),
            new CField("clock_divider", new CInt(BoundClock is null ? MinDivider : EffectiveClockDivider, CIntKind.U32)),
            new CField("flash_mode", MapFlashModeIdent(FlashMode)),
            new CField("mpu_region", MpuRegionIdent),
            new CField("fsize_reg", new CInt(EffectiveFsizeReg, CIntKind.U8)),
            new CField("cs_high_time_cycles", new CInt(EffectiveCsHighTimeCycles, CIntKind.U8)),
            new CField("address_size_bits", new CInt(EffectiveAddressSizeBits, CIntKind.U8)),
            new CField("quad_read_cmd", new CInt(Profile?.QuadReadCmd ?? 0u, CIntKind.U8)),
            new CField("quad_read_dummy", new CInt(Profile?.QuadReadDummy ?? 0u, CIntKind.U8)),
            new CField("quad_prog_cmd", new CInt(Profile?.QuadProgCmd ?? 0u, CIntKind.U8)),
            new CField("sector_erase_cmd", new CInt(Profile?.SectorEraseCmd ?? 0u, CIntKind.U8)),
            new CField("block_erase_cmd", new CInt(Profile?.BlockEraseCmd ?? 0u, CIntKind.U8)),
            new CField("transport_mode", MapTransportIdent(Transport)),
            new CField("irqn", !string.IsNullOrWhiteSpace(Instance.IrqMacro)
                ? new CIdent(Instance.IrqMacro, HalHeader, unchecked((ulong)(long)Instance.InterruptNumber), CIntKind.I32)
                : new CInt(unchecked((ulong)(long)Instance.InterruptNumber), CIntKind.I32)),
            new CField("sample_shift_half", new CBool(SampleShiftingHalfCycle)),
            new CField("allow_xip_execute", new CBool(AllowXipExecute)),
            new CField("volatile_qe_write", new CBool(Profile?.VolatileQeWrite ?? false))
        ]);

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);

        if (plan.LineProfile is not { HasQuadspi: true })
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"QUADSPI flash '{Name}' is not supported on SoC line '{plan.LineProfile?.LineName ?? "unknown"}'.");
            return;
        }

        var clk = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
        uint fwQspiHz = plan.QspiKernelHz(Instance);
        if (fwQspiHz == 0u)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"QUADSPI flash '{Name}' requires a non-zero firmware QSPI kernel clock, got 0 Hz.");
            return;
        }

        uint devQspiHz = clk.HasZeroDivider() ? fwQspiHz : clk.QspiKernelHz(Instance);
        if (devQspiHz != fwQspiHz)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"QUADSPI flash '{Name}' expects QSPI kernel clock {devQspiHz} Hz, which conflicts with firmware QSPI clock {fwQspiHz} Hz compiled from the main board.");
        }
    }

    internal static void ValidateAlsoSupportClock(
        Stm32H7FirmwareClockContext fwClock,
        SourceRef source,
        ValidationContext ctx)
    {
        if (fwClock.Plan.LineProfile is not { HasQuadspi: true })
        {
            ctx.Error(source, "OSCFG_TOPOLOGY",
                $"Firmware.AlsoSupport includes STM32H7_QSPI_FLASH, which is not supported on SoC line '{fwClock.Plan.LineProfile?.LineName ?? "unknown"}'.");
            return;
        }

        uint fwQspiHz = fwClock.Plan.QspiKerHz;
        if (fwQspiHz == 0u)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                "Firmware.AlsoSupport includes STM32H7_QSPI_FLASH, which requires a non-zero firmware QSPI kernel clock, got 0 Hz.");
        }
    }

    public override void Validate(ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(ctx);
        var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);

        if (!Part.LineProfile.HasQuadspi)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"QUADSPI flash '{Name}' is not supported on '{Part.Part}' ({Part.LineProfile.LineName}).");
        }

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"QUADSPI peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u ||
            Instance.XipBase == 0u ||
            Instance.InterruptNumber < 0 ||
            string.IsNullOrWhiteSpace(Instance.RegisterBaseMacro) ||
            string.IsNullOrWhiteSpace(Instance.XipBaseMacro) ||
            string.IsNullOrWhiteSpace(Instance.IrqMacro) ||
            string.IsNullOrWhiteSpace(Instance.BusGroupMacro) ||
            string.IsNullOrWhiteSpace(Instance.BusPeriphMacro) ||
            string.IsNullOrWhiteSpace(Instance.PeriphClkMacro))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"QUADSPI peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        ctx.Claim(new ResourceKey("quadspi", Instance.Name), Source, Name, "OSCFG_RESOURCE_CONFLICT");

        // Transport & NVIC priority checks
        if (Transport is not (TransportMode.Poll or TransportMode.Irq))
        {
            ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                $"QUADSPI flash '{Name}' supports Poll or Irq transport modes (got {Transport}).");
        }

        if (NvicPriority is < 8 or > 15)
        {
            ctx.Error(Source, "OSCFG_IRQ_CONFLICT",
                $"QUADSPI flash '{Name}' nvicPriority ({NvicPriority}) must be within kernel-allowed range 8..15.");
        }

        // Wiring presence check
        if (Wiring is null)
        {
            ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                $"QUADSPI flash '{Name}' requires a non-null QspiFlashWiring (Bank1, Bank2, or DualFlash).");
        }

        // NOR profile geometry & command checks
        if (Profile is null)
        {
            ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                $"QUADSPI flash '{Name}' requires a non-null QuadNorSpec Profile.");
        }
        else
        {
            bool isDual = IsDualFlash;
            ulong minLogicalBytes = isDual ? MinFlashSizeBytes * 2UL : MinFlashSizeBytes;
            ulong totalBytes = EffectiveTotalBytesU64;
            ulong eraseBytes = EffectiveEraseSizeU64;
            ulong blockBytes = EffectiveBlockEraseSizeU64;
            ulong pageBytes = EffectivePageSizeU64;

            if (!BitOperations.IsPow2(totalBytes) ||
                totalBytes < minLogicalBytes ||
                totalBytes > MaxFlashSizeBytes)
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"QUADSPI flash '{Name}' effective TotalBytes ({totalBytes}) must be a power of two within [{minLogicalBytes}, {MaxFlashSizeBytes}] (ES0392 FSIZE+1 <= 256 MiB).");
            }

            if (Profile.EraseSize < 4096u || !BitOperations.IsPow2(eraseBytes) ||
                (totalBytes > 0UL && totalBytes % eraseBytes != 0UL))
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"QUADSPI flash '{Name}' effective EraseSize ({eraseBytes}) must be a power of two (per-chip >= 4096) dividing TotalBytes.");
            }

            if (Profile.PageSize == 0u || !BitOperations.IsPow2(pageBytes) ||
                pageBytes > MaxPageBytes ||
                (eraseBytes > 0UL && pageBytes > eraseBytes))
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"QUADSPI flash '{Name}' effective PageSize ({pageBytes}) must be a power of two <= {MaxPageBytes} and <= EraseSize.");
            }

            if (Profile.BlockEraseSize != 0u)
            {
                if (!BitOperations.IsPow2(blockBytes) ||
                    blockBytes < eraseBytes ||
                    (totalBytes > 0UL && totalBytes % blockBytes != 0UL))
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"QUADSPI flash '{Name}' effective BlockEraseSize ({blockBytes}) must be 0 or a power of two >= EraseSize dividing TotalBytes.");
                }

                if (Profile.BlockEraseCmd == 0u)
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"QUADSPI flash '{Name}' profile.BlockEraseCmd must be non-zero when BlockEraseSize ({Profile.BlockEraseSize}) is non-zero.");
                }
            }

            if (Profile.ExpectedJedecId == 0u || (Profile.ExpectedJedecId & 0xFF000000u) != 0u)
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"QUADSPI flash '{Name}' profile.ExpectedJedecId (0x{Profile.ExpectedJedecId:X8}) must be a non-zero 24-bit JEDEC ID.");
            }

            if (Profile.QuadReadCmd is not (0x6C or 0xEC or 0x6B or 0xEB))
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"QUADSPI flash '{Name}' profile.QuadReadCmd (0x{Profile.QuadReadCmd:X2}) must be 0x6C/0xEC (4-Byte) or 0x6B/0xEB (3-Byte).");
            }
            else
            {
                if (EffectiveAddressSizeBits == 24 && Profile.TotalBytes > Max24BitPerChipBytes)
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"QUADSPI flash '{Name}' uses 24-bit read opcode 0x{Profile.QuadReadCmd:X2} but per-chip capacity ({Profile.TotalBytes} B) exceeds 16 MiB.");
                }

                if (Profile.QuadReadCmd is 0xEC or 0xEB)
                {
                    if (Profile.QuadReadDummy is < 2 or > 31)
                    {
                        ctx.Error(Source, "OSCFG_VALUE_RANGE",
                            $"QUADSPI flash '{Name}' 1-4-4 read opcode 0x{Profile.QuadReadCmd:X2} requires QuadReadDummy within 2..31 (got {Profile.QuadReadDummy}).");
                    }
                }
                else if (Profile.QuadReadDummy > 31)
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"QUADSPI flash '{Name}' profile.QuadReadDummy ({Profile.QuadReadDummy}) must be within 0..31.");
                }
            }

            if (Profile.QuadProgCmd == 0u || Profile.SectorEraseCmd == 0u)
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"QUADSPI flash '{Name}' profile.QuadProgCmd and SectorEraseCmd must be non-zero.");
            }

            if (Profile.MaxHz == 0u)
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                    $"QUADSPI flash '{Name}' profile.MaxHz must be greater than 0.");
            }

            if (MaxHz == 0u)
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                    $"QUADSPI flash '{Name}' maxHz must be greater than 0.");
            }
            else if (Profile.MaxHz > 0u && MaxHz > Profile.MaxHz)
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                    $"QUADSPI flash '{Name}' requested maxHz ({MaxHz} Hz) exceeds profile '{Profile.Name}' ceiling ({Profile.MaxHz} Hz).");
            }
        }

        // Clock & divider validation
        if (clockPlan.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"QUADSPI flash '{Name}' cannot compute kernel clock because the clock plan contains a zero divider.");
        }
        else if (Profile is not null && Part.LineProfile.HasQuadspi)
        {
            try
            {
                clockPlan.Validate();
                uint kerHz = clockPlan.QspiKernelHz(Instance);
                if (kerHz == 0u)
                {
                    ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                        $"QUADSPI flash '{Name}' kernel clock is 0 Hz.");
                }
                else
                {
                    uint targetHz = EffectiveMaxHz;
                    uint divider = ComputedClockDividerRaw;
                    if (divider < MinDivider || divider > MaxDivider)
                    {
                        ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                            $"QUADSPI flash '{Name}' clock divider ({divider}) lies outside valid hardware range [{MinDivider}..{MaxDivider}] for kernel clock {kerHz} Hz and target {targetHz} Hz.");
                    }
                    else
                    {
                        uint actualHz = kerHz / divider;
                        if (actualHz == 0u)
                        {
                            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                                $"QUADSPI flash '{Name}' computed bus clock is 0 Hz.");
                        }
                        else if (targetHz > 0u && actualHz > targetHz)
                        {
                            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                                $"QUADSPI flash '{Name}' actual clock ({actualHz} Hz = {kerHz} Hz / {divider}) exceeds target {targetHz} Hz.");
                        }
                        else if (actualHz > MaxSdrClockHz)
                        {
                            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                                $"QUADSPI flash '{Name}' actual clock ({actualHz} Hz) exceeds {Part.LineProfile.LineName} SDR limit ({MaxSdrClockHz} Hz).");
                        }
                    }
                }
            }
            catch (InvalidDataException ex)
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", Stm32H7ClockPlan.StripOscfgPrefix(ex.Message));
            }
        }

        // Pin validation (explicit null guards; never throw NRE)
        if (Ncs is null || Clk is null)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"QUADSPI flash '{Name}' requires non-null Ncs and Clk pins.");
            return;
        }

        if (Wiring is null)
            return;

        switch (Wiring)
        {
            case QspiFlashWiring.Bank1Wiring b1:
                if (b1.Data is null || b1.Data.Count != 4 || b1.Data.Any(static p => p is null))
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"QUADSPI flash '{Name}' Bank1 wiring requires exactly 4 non-null data pins (BK1_IO0..IO3), got {b1.Data?.Count ?? 0}.");
                    return;
                }
                break;

            case QspiFlashWiring.Bank2Wiring b2:
                if (b2.Data is null || b2.Data.Count != 4 || b2.Data.Any(static p => p is null))
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"QUADSPI flash '{Name}' Bank2 wiring requires exactly 4 non-null data pins (BK2_IO0..IO3), got {b2.Data?.Count ?? 0}.");
                    return;
                }
                break;

            case QspiFlashWiring.DualFlashWiring dual:
                if (dual.Bank1Data is null || dual.Bank1Data.Count != 4 || dual.Bank1Data.Any(static p => p is null))
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"QUADSPI flash '{Name}' DualFlash wiring requires exactly 4 non-null Bank 1 data pins (BK1_IO0..IO3), got {dual.Bank1Data?.Count ?? 0}.");
                    return;
                }

                if (dual.Bank2Data is null || dual.Bank2Data.Count != 4 || dual.Bank2Data.Any(static p => p is null))
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"QUADSPI flash '{Name}' DualFlash wiring requires exactly 4 non-null Bank 2 data pins (BK2_IO0..IO3), got {dual.Bank2Data?.Count ?? 0}.");
                    return;
                }
                break;
        }

        var seenGpioLines = new HashSet<string>(StringComparer.Ordinal);
        if (TryGetValidPinPairs(out var pinPairs))
        {
            foreach (var (pin, sig) in pinPairs)
            {
                if (!ReferenceEquals(pin.Part, Part))
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"QUADSPI flash '{Name}' pin '{pin.Name}' ({sig}) belongs to '{pin.Part.Part}', expected '{Part.Part}'.");
                    continue;
                }

                if (!seenGpioLines.Add(pin.GpioName))
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"QUADSPI flash '{Name}' reuses GPIO line '{pin.GpioName}' across multiple signals ({sig}).");
                }

                if (!pin.Signals.Contains(sig))
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"QUADSPI flash '{Name}' pin '{pin.Name}' does not support signal '{sig}' on {Part.Part} ({Part.Package}).");
                    continue;
                }

                try
                {
                    _ = pin.AlternateFunction(sig);
                }
                catch (InvalidDataException ex)
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT", Stm32H7ClockPlan.StripOscfgPrefix(ex.Message));
                }
            }
        }
    }

    private bool TryGetValidPinPairs(out (ChipPin Pin, string Signal)[] pairs)
    {
        if (Ncs is null || Clk is null || Wiring is null)
        {
            pairs = [];
            return false;
        }

        switch (Wiring)
        {
            case QspiFlashWiring.Bank1Wiring b1 when b1.Data is { Count: 4 } &&
                b1.Data[0] is not null && b1.Data[1] is not null && b1.Data[2] is not null && b1.Data[3] is not null:
                pairs =
                [
                    (Ncs,        "QUADSPI_BK1_NCS"),
                    (Clk,        "QUADSPI_CLK"),
                    (b1.Data[0], "QUADSPI_BK1_IO0"),
                    (b1.Data[1], "QUADSPI_BK1_IO1"),
                    (b1.Data[2], "QUADSPI_BK1_IO2"),
                    (b1.Data[3], "QUADSPI_BK1_IO3")
                ];
                return true;

            case QspiFlashWiring.Bank2Wiring b2 when b2.Data is { Count: 4 } &&
                b2.Data[0] is not null && b2.Data[1] is not null && b2.Data[2] is not null && b2.Data[3] is not null:
                pairs =
                [
                    (Ncs,        "QUADSPI_BK2_NCS"),
                    (Clk,        "QUADSPI_CLK"),
                    (b2.Data[0], "QUADSPI_BK2_IO0"),
                    (b2.Data[1], "QUADSPI_BK2_IO1"),
                    (b2.Data[2], "QUADSPI_BK2_IO2"),
                    (b2.Data[3], "QUADSPI_BK2_IO3")
                ];
                return true;

            case QspiFlashWiring.DualFlashWiring d when
                d.Bank1Data is { Count: 4 } && d.Bank2Data is { Count: 4 } &&
                d.Bank1Data[0] is not null && d.Bank1Data[1] is not null && d.Bank1Data[2] is not null && d.Bank1Data[3] is not null &&
                d.Bank2Data[0] is not null && d.Bank2Data[1] is not null && d.Bank2Data[2] is not null && d.Bank2Data[3] is not null:
                pairs =
                [
                    (Ncs,            "QUADSPI_BK1_NCS"),
                    (Clk,            "QUADSPI_CLK"),
                    (d.Bank1Data[0], "QUADSPI_BK1_IO0"),
                    (d.Bank1Data[1], "QUADSPI_BK1_IO1"),
                    (d.Bank1Data[2], "QUADSPI_BK1_IO2"),
                    (d.Bank1Data[3], "QUADSPI_BK1_IO3"),
                    (d.Bank2Data[0], "QUADSPI_BK2_IO0"),
                    (d.Bank2Data[1], "QUADSPI_BK2_IO1"),
                    (d.Bank2Data[2], "QUADSPI_BK2_IO2"),
                    (d.Bank2Data[3], "QUADSPI_BK2_IO3")
                ];
                return true;

            default:
                pairs = [];
                return false;
        }
    }

    private static uint TryLookupAf(ChipPin pin, string signal)
    {
        try
        {
            return pin.AlternateFunction(signal);
        }
        catch (InvalidDataException)
        {
            return 0u;
        }
    }

    private static CIdent MapFlashModeIdent(QspiFlashMode mode) => mode switch
    {
        QspiFlashMode.Bank1 => new CIdent("STM32H7_QSPI_MODE_BANK1", QspiFlashHeader, 0UL, CIntKind.U8),
        QspiFlashMode.Bank2 => new CIdent("STM32H7_QSPI_MODE_BANK2", QspiFlashHeader, 1UL, CIntKind.U8),
        QspiFlashMode.DualFlash => new CIdent("STM32H7_QSPI_MODE_DUAL_FLASH", QspiFlashHeader, 2UL, CIntKind.U8),
        _ => new CIdent("STM32H7_QSPI_MODE_BANK1", QspiFlashHeader, 0UL, CIntKind.U8)
    };

    private static CIdent MapTransportIdent(TransportMode mode) => mode switch
    {
        TransportMode.Poll => new CIdent("OS_TRANSPORT_POLL", DmaHeader, 0UL, CIntKind.U8),
        TransportMode.Irq => new CIdent("OS_TRANSPORT_IRQ", DmaHeader, 1UL, CIntKind.U8),
        TransportMode.Dma => new CIdent("OS_TRANSPORT_DMA", DmaHeader, 2UL, CIntKind.U8),
        _ => new CIdent("OS_TRANSPORT_POLL", DmaHeader, 0UL, CIntKind.U8)
    };

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        MtdFamily.Support(DriverRef, maxDevices, file: file, member: member);
}
