using System.Numerics;
using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public enum FmcSdramBank : byte
{
    Bank1 = 1,
    Bank2 = 2
}

public sealed record FmcSdramTiming(
    byte LoadToActive,
    byte ExitSelfRefresh,
    byte SelfRefresh,
    byte RowCycle,
    byte WriteRecovery,
    byte RpDelay,
    byte RcdDelay);

public abstract record FmcSdramBase : DeviceNode, IBindableDeviceNode, IMemoryWindowContributor, IExternalRamBandwidthProvider, IStm32H7ClockConsumer
{
    public const ulong MinSizeBytes = 1UL * 1024UL * 1024UL;
    public const ulong MaxSizeBytes = 256UL * 1024UL * 1024UL;
    public const ushort MinRefreshCount = 41;
    public const ushort MaxRefreshCount = 8191;
    public const uint Bank1CpuBase = 0xC0000000u;
    public const uint Bank2CpuBase = 0xD0000000u;

    protected const string VariantHeader = Stm32H7Providers.VariantHeader;
    protected const string FmcSdramHeader = "<arch/chip/stm32h7_fmc_sdram.h>";
    protected const string DmaHeader = "<nuttx/typed/dma.h>";
    protected const string HalHeader = Stm32H7Providers.HalHeader;
    protected const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CStruct FmcSdramDriverConfigSchema = new(
        new CType("stm32h7_fmc_sdram_driver_config_t", FmcSdramHeader),
        [
            new CField("cpu_base", new CInt(Bank1CpuBase, CIntKind.Hex32)),
            new CField("size_bytes", new CInt(32UL * 1024UL * 1024UL, CIntKind.U32)),
            new CField("refresh_count", new CInt(761, CIntKind.U16)),
            new CField("bank", new CInt(1, CIntKind.U8)),
            new CField("bus_width", new CInt(16, CIntKind.U8)),
            new CField("column_bits", new CInt(9, CIntKind.U8)),
            new CField("row_bits", new CInt(13, CIntKind.U8)),
            new CField("internal_banks", new CInt(4, CIntKind.U8)),
            new CField("cas_latency", new CInt(2, CIntKind.U8)),
            new CField("sd_clock_divider", new CInt(2, CIntKind.U8)),
            new CField("read_pipe_delay", new CInt(0, CIntKind.U8)),
            new CField("load_to_active", new CInt(2, CIntKind.U8)),
            new CField("exit_self_refresh", new CInt(8, CIntKind.U8)),
            new CField("self_refresh", new CInt(5, CIntKind.U8)),
            new CField("row_cycle", new CInt(7, CIntKind.U8)),
            new CField("write_recovery", new CInt(3, CIntKind.U8)),
            new CField("rp_delay", new CInt(2, CIntKind.U8)),
            new CField("rcd_delay", new CInt(2, CIntKind.U8)),
            new CField("auto_refresh_num", new CInt(8, CIntKind.U8)),
            new CField("cache_policy", MapCachePolicyIdent(CachePolicy.WriteBack)),
            new CField("read_burst", new CBool(true)),
            new CField("write_protection", new CBool(false)),
            new CField("allow_execute", new CBool(false))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_fmc_sdram_driver",
        Compatible: "st,stm32h7-fmc-sdram",
        Header: FmcSdramHeader,
        ConfigSymbol: "STM32H7_FMC_SDRAM",
        Family: NoneFamily.Ref,
        ConfigSchema: FmcSdramDriverConfigSchema,
        SupportsPoll: true,
        SupportsIrq: false,
        SupportsDma: false);

    private protected FmcSdramBase(
        string name,
        FmcSdramBank bank,
        string callerFile,
        string callerMember)
        : base(name, callerFile, callerMember)
    {
        Bank = bank;
    }

    public FmcSdramBank Bank { get; init; }
    public required ChipPin Sdcke { get; init; }
    public required ChipPin Sdne { get; init; }
    public required byte ColumnBits { get; init; }
    public required FmcSdramTiming Timing { get; init; }
    public byte SdClockDivider { get; init; } = 2;
    public byte CasLatency { get; init; } = 2;
    public bool ReadBurst { get; init; } = true;
    public byte ReadPipeDelay { get; init; } = 0;
    public uint RefreshPeriodMs { get; init; } = 64;
    public ushort? RefreshCount { get; init; }
    public byte AutoRefreshNum { get; init; } = 8;
    public CachePolicy CachePolicy { get; init; } = CachePolicy.WriteBack;
    public bool WriteProtection { get; init; } = false;
    public bool AllowExecute { get; init; } = false;
    public string? WindowName { get; init; }

    protected PartSelection? BoundPart { get; init; }
    protected Stm32H7ClockPlan? BoundClock { get; init; }

    public bool IsBound => BoundClock is not null;

    public abstract FMCPeripheral? EffectiveInstance { get; }
    public abstract PartSelection? EffectivePart { get; }
    public abstract byte EffectiveBusWidth { get; }
    public abstract byte EffectiveRowBits { get; }
    public abstract byte EffectiveInternalBanks { get; }

    public override FamilyRef Family => NoneFamily.Ref;
    public override DriverRef Driver => DriverRef;
    public override InitLevel Level => InitLevel.SocCore;
    public override CValue FamilyConfig => CNull.Value;

    public abstract IDeviceNode Bind(NodeBindContext ctx);

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    public uint CpuBase => Bank switch
    {
        FmcSdramBank.Bank1 => Bank1CpuBase,
        FmcSdramBank.Bank2 => Bank2CpuBase,
        _ => 0u
    };

    public ulong SizeBytes =>
        EffectiveBusWidth is 8 or 16 or 32 &&
        ColumnBits is >= 8 and <= 11 &&
        EffectiveRowBits is >= 11 and <= 13 &&
        EffectiveInternalBanks is 2 or 4
            ? (1UL << (EffectiveRowBits + ColumnBits)) * EffectiveInternalBanks * (ulong)(EffectiveBusWidth / 8)
            : 0UL;

    public string EffectiveWindowName =>
        !string.IsNullOrWhiteSpace(WindowName)
            ? WindowName.Trim()
            : (Bank == FmcSdramBank.Bank1 ? "FMC_SDRAM1" : "FMC_SDRAM2");

    public uint EffectiveMaxSdclkHz
    {
        get
        {
            var clk = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
            return EffectivePart is { } part
                ? Math.Min(part.LineProfile.MaxFmcSdclkHz, clk.MaxFmcSdclkHz)
                : clk.MaxFmcSdclkHz;
        }
    }

    public uint RamBusWidthBits => EffectiveBusWidth;
    public ulong RamClockHz => BoundClock is null ? 0UL : SdclkHz;

    public uint SdclkHz
    {
        get
        {
            var clk = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
            if (EffectiveInstance is not { } inst || SdClockDivider is not (2 or 3) || clk.HasZeroDivider())
                return 0u;
            try
            {
                return clk.FmcKernelHz(inst) / SdClockDivider;
            }
            catch (Exception ex) when (ex is InvalidDataException or DivideByZeroException)
            {
                return 0u;
            }
        }
    }

    public long ComputedRefreshCountRaw
    {
        get
        {
            if (RefreshCount is { } manual)
                return manual;
            if (RefreshPeriodMs == 0u || EffectiveRowBits is < 11 or > 13)
                return -1L;
            uint sdclk = BoundClock is null ? 0u : SdclkHz;
            if (sdclk == 0u)
                return -1L;
            ulong rows = 1UL << EffectiveRowBits;
            return (long)((ulong)sdclk * RefreshPeriodMs / (1000UL * rows)) - 20L;
        }
    }

    public ushort EffectiveRefreshCount =>
        (ushort)Math.Clamp(ComputedRefreshCountRaw, 0L, ushort.MaxValue);

    public IEnumerable<MemoryWindow> MemoryWindows
    {
        get
        {
            if (SizeBytes == 0UL || CpuBase == 0u || EffectivePart is not { } part)
                yield break;

            MemoryAccess access = WriteProtection
                ? (AllowExecute ? MemoryAccess.ReadExecute : MemoryAccess.Read)
                : (AllowExecute ? MemoryAccess.ReadWriteExecute : MemoryAccess.ReadWrite);

            yield return new MemoryWindow(
                Name: EffectiveWindowName,
                CpuBase: CpuBase,
                DmaBase: CpuBase,
                Size: SizeBytes,
                MasterMask: PartSelection.FmcMastersMask,
                Access: access,
                CachePolicy: CachePolicy,
                CacheLineBytes: CachePolicy == CachePolicy.None ? 0u : part.CacheLineBytes);
        }
    }

    public override CValue HwConfig => new CStruct(
        Driver.ConfigType,
        [
            new CField("cpu_base", new CInt(CpuBase, CIntKind.Hex32)),
            new CField("size_bytes", new CInt(Math.Min(SizeBytes, uint.MaxValue), CIntKind.U32)),
            new CField("refresh_count", new CInt(EffectiveRefreshCount, CIntKind.U16)),
            new CField("bank", new CInt((byte)Bank, CIntKind.U8)),
            new CField("bus_width", new CInt(EffectiveBusWidth, CIntKind.U8)),
            new CField("column_bits", new CInt(ColumnBits, CIntKind.U8)),
            new CField("row_bits", new CInt(EffectiveRowBits, CIntKind.U8)),
            new CField("internal_banks", new CInt(EffectiveInternalBanks, CIntKind.U8)),
            new CField("cas_latency", new CInt(CasLatency, CIntKind.U8)),
            new CField("sd_clock_divider", new CInt(SdClockDivider, CIntKind.U8)),
            new CField("read_pipe_delay", new CInt(ReadPipeDelay, CIntKind.U8)),
            new CField("load_to_active", new CInt(Timing?.LoadToActive ?? 0, CIntKind.U8)),
            new CField("exit_self_refresh", new CInt(Timing?.ExitSelfRefresh ?? 0, CIntKind.U8)),
            new CField("self_refresh", new CInt(Timing?.SelfRefresh ?? 0, CIntKind.U8)),
            new CField("row_cycle", new CInt(Timing?.RowCycle ?? 0, CIntKind.U8)),
            new CField("write_recovery", new CInt(Timing?.WriteRecovery ?? 0, CIntKind.U8)),
            new CField("rp_delay", new CInt(Timing?.RpDelay ?? 0, CIntKind.U8)),
            new CField("rcd_delay", new CInt(Timing?.RcdDelay ?? 0, CIntKind.U8)),
            new CField("auto_refresh_num", new CInt(AutoRefreshNum, CIntKind.U8)),
            new CField("cache_policy", MapCachePolicyIdent(CachePolicy)),
            new CField("read_burst", new CBool(ReadBurst)),
            new CField("write_protection", new CBool(WriteProtection)),
            new CField("allow_execute", new CBool(AllowExecute))
        ]);

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);

        var clk = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
        if (EffectiveInstance is not { } inst)
            return;

        uint fwFmcHz = plan.FmcKernelHz(inst);
        if (fwFmcHz == 0u)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"FMC SDRAM '{Name}' requires a non-zero firmware FMC kernel clock, got 0 Hz.");
            return;
        }
        uint devFmcHz = clk.HasZeroDivider() ? fwFmcHz : clk.FmcKernelHz(inst);
        if (devFmcHz != fwFmcHz)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"FMC SDRAM '{Name}' expects FMC kernel clock {devFmcHz} Hz, which conflicts with firmware FMC clock {fwFmcHz} Hz compiled from the main board.");
        }
    }

    internal static void ValidateAlsoSupportClock(
        Stm32H7FirmwareClockContext fwClock,
        SourceRef source,
        ValidationContext ctx)
    {
        uint fwFmcHz = fwClock.Plan.FmcKerHz;
        if (fwFmcHz == 0u)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                "Firmware.AlsoSupport includes STM32H7_FMC_SDRAM, which requires a non-zero firmware FMC kernel clock, got 0 Hz.");
        }
    }

    protected ResourceUse BuildRccResource(FMCPeripheral inst)
    {
        var clockCfg = new CStruct(
            Stm32H7Providers.Rcc.ConfigType,
            [
                new CField("bus_group", new CIdent(inst.BusGroupMacro, VariantHeader, inst.BusGroupVal, CIntKind.U32)),
                new CField("ll_bus_periph", new CIdent(inst.BusPeriphMacro, LlBusHeader, inst.BusPeriphVal, CIntKind.Hex32)),
                new CField("hal_periph_clk", new CIdent(inst.PeriphClkMacro, HalHeader, inst.PeriphClkVal, CIntKind.Hex64))
            ]);
        return new ResourceUse(
            Stm32H7Providers.Rcc,
            clockCfg,
            [
                new ResourceKey("clock", $"{inst.Name}:Bank{(byte)Bank}"),
                new ResourceKey("clock-gate", $"{inst.BusGroupVal}:0x{inst.BusPeriphVal:X}")
            ]);
    }

    protected void ValidateCommon(ValidationContext ctx, FMCPeripheral inst, PartSelection part, Stm32H7ClockPlan clockPlan)
    {
        if (!ReferenceEquals(inst.Part, part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"FMC peripheral '{inst.Name}' belongs to '{inst.Part.Part}', expected '{part.Part}'.");
        }

        if (inst.RegisterBase == 0u)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"FMC peripheral '{inst.Name}' is not routable on '{part.Part}'.");
        }

        if (!Enum.IsDefined(Bank))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FMC SDRAM '{Name}' bank ({(byte)Bank}) must be Bank1 (1) or Bank2 (2).");
        }
        else
        {
            ctx.Claim(new ResourceKey("fmc-sdram-bank", Bank.ToString()), Source, Name, "OSCFG_RESOURCE_CONFLICT");
        }

        if (Timing is null)
        {
            ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                $"FMC SDRAM '{Name}' requires a non-null FmcSdramTiming.");
        }
        else
        {
            ctx.CheckConsistentValue(
                new ResourceKey("fmc-sdram-shared", "sdcr-sdtr"),
                $"div={SdClockDivider},burst={ReadBurst},pipe={ReadPipeDelay},trc={Timing.RowCycle},trp={Timing.RpDelay},refresh={EffectiveRefreshCount}",
                Source,
                Name,
                "OSCFG_RESOURCE_CONFLICT");
        }

        if (EffectiveBusWidth is not (8 or 16 or 32))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FMC SDRAM '{Name}' busWidth ({EffectiveBusWidth}) must be 8, 16, or 32.");
        }

        if (ColumnBits is < 8 or > 11)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FMC SDRAM '{Name}' columnBits ({ColumnBits}) must be in range 8..11.");
        }

        if (EffectiveRowBits is < 11 or > 13)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FMC SDRAM '{Name}' rowBits ({EffectiveRowBits}) must be in range 11..13.");
        }

        if (EffectiveInternalBanks is not (2 or 4))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FMC SDRAM '{Name}' internalBanks ({EffectiveInternalBanks}) must be 2 or 4.");
        }

        ulong size = SizeBytes;
        if (size > 0UL && (!BitOperations.IsPow2(size) || size < MinSizeBytes || size > MaxSizeBytes))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FMC SDRAM '{Name}' computed size ({size} bytes) must be a power of two within [{MinSizeBytes}, {MaxSizeBytes}] bytes.");
        }

        if (SdClockDivider is not (2 or 3))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FMC SDRAM '{Name}' sdClockDivider ({SdClockDivider}) must be 2 or 3.");
        }

        if (CasLatency is < 1 or > 3)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FMC SDRAM '{Name}' casLatency ({CasLatency}) must be in range 1..3.");
        }

        if (ReadPipeDelay > 2)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FMC SDRAM '{Name}' readPipeDelay ({ReadPipeDelay}) must be in range 0..2.");
        }

        if (AutoRefreshNum is < 1 or > 16)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FMC SDRAM '{Name}' autoRefreshNum ({AutoRefreshNum}) must be in range 1..16.");
        }

        if (!Enum.IsDefined(CachePolicy))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FMC SDRAM '{Name}' cachePolicy ({CachePolicy}) is not a valid CachePolicy.");
        }

        if (Timing is not null)
        {
            void CheckTimingCycle(string fieldName, byte value)
            {
                if (value is < 1 or > 16)
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"FMC SDRAM '{Name}' timing.{fieldName} ({value}) must be in range 1..16 SDCLK cycles.");
                }
            }

            CheckTimingCycle(nameof(FmcSdramTiming.LoadToActive), Timing.LoadToActive);
            CheckTimingCycle(nameof(FmcSdramTiming.ExitSelfRefresh), Timing.ExitSelfRefresh);
            CheckTimingCycle(nameof(FmcSdramTiming.SelfRefresh), Timing.SelfRefresh);
            CheckTimingCycle(nameof(FmcSdramTiming.RowCycle), Timing.RowCycle);
            CheckTimingCycle(nameof(FmcSdramTiming.WriteRecovery), Timing.WriteRecovery);
            CheckTimingCycle(nameof(FmcSdramTiming.RpDelay), Timing.RpDelay);
            CheckTimingCycle(nameof(FmcSdramTiming.RcdDelay), Timing.RcdDelay);

            int minTwrFromTras = (int)Timing.SelfRefresh - (int)Timing.RcdDelay;
            if (Timing.WriteRecovery < minTwrFromTras)
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"FMC SDRAM '{Name}' timing.WriteRecovery ({Timing.WriteRecovery}) violates RM0468 constraint tWR >= tRAS - tRCD ({Timing.SelfRefresh} - {Timing.RcdDelay} = {minTwrFromTras}).");
            }

            int minTwrFromTrc = (int)Timing.RowCycle - (int)Timing.RcdDelay - (int)Timing.RpDelay;
            if (Timing.WriteRecovery < minTwrFromTrc)
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"FMC SDRAM '{Name}' timing.WriteRecovery ({Timing.WriteRecovery}) violates RM0468 constraint tWR >= tRC - tRCD - tRP ({Timing.RowCycle} - {Timing.RcdDelay} - {Timing.RpDelay} = {minTwrFromTrc}).");
            }
        }

        // Clock & SDCLK frequency + refresh count checks.
        uint sdclkHz = 0u;
        if (clockPlan.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"FMC SDRAM '{Name}' cannot compute kernel frequency because the clock plan contains a zero divider.");
        }
        else
        {
            try
            {
                clockPlan.Validate();
                uint fmcKerHz = clockPlan.FmcKernelHz(inst);
                if (fmcKerHz == 0u)
                {
                    ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                        $"FMC SDRAM '{Name}' kernel clock is 0 Hz.");
                }
                else if (SdClockDivider is 2 or 3)
                {
                    sdclkHz = fmcKerHz / SdClockDivider;
                    if (sdclkHz == 0u)
                    {
                        ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                            $"FMC SDRAM '{Name}' computed SDCLK is 0 Hz.");
                    }
                    else if (sdclkHz > EffectiveMaxSdclkHz)
                    {
                        ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                            $"FMC SDRAM '{Name}' SDCLK ({sdclkHz} Hz = {fmcKerHz} Hz / {SdClockDivider}) exceeds {part.Part} maximum ({EffectiveMaxSdclkHz} Hz).");
                    }
                }
            }
            catch (InvalidDataException ex)
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
            }
        }

        if (RefreshCount is { } manualRefresh)
        {
            if (manualRefresh < MinRefreshCount || manualRefresh > MaxRefreshCount)
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"FMC SDRAM '{Name}' refreshCount ({manualRefresh}) must be within [{MinRefreshCount}, {MaxRefreshCount}].");
            }
        }
        else
        {
            if (RefreshPeriodMs == 0u)
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"FMC SDRAM '{Name}' refreshPeriodMs must be greater than 0.");
            }
            else if (sdclkHz > 0u && EffectiveRowBits is >= 11 and <= 13)
            {
                long computedCount = ComputedRefreshCountRaw;
                if (computedCount < MinRefreshCount || computedCount > MaxRefreshCount)
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"FMC SDRAM '{Name}' computed refresh_count ({computedCount}) at SDCLK {sdclkHz} Hz, refreshPeriodMs={RefreshPeriodMs}, rows={1u << EffectiveRowBits} lies outside [{MinRefreshCount}, {MaxRefreshCount}].");
                }
            }
        }
    }

    protected void ValidateFmcPin(
        ValidationContext ctx,
        PartSelection part,
        HashSet<string> seenGpioLines,
        ChipPin? pin,
        string signal)
    {
        if (pin is null)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"FMC SDRAM '{Name}' is missing required pin for signal '{signal}'.");
            return;
        }
        if (!ReferenceEquals(pin.Part, part))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"Pin '{pin.Name}' ({signal}) belongs to '{pin.Part.Part}', expected '{part.Part}'.");
            return;
        }
        if (!seenGpioLines.Add(pin.GpioName))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"FMC SDRAM '{Name}' reuses GPIO line '{pin.GpioName}' across multiple signals ({signal}).");
        }
        if (!pin.Signals.Contains(signal))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"Pin '{pin.Name}' does not support signal '{signal}' on {part.Part} ({part.Package}).");
            return;
        }
        try
        {
            _ = pin.AlternateFunction(signal);
        }
        catch (InvalidDataException ex)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
        }
    }

    protected static IEnumerable<ResourceUse> EmitGpioChunks(List<(ChipPin Pin, string Signal)> group)
    {
        const int maxPerResource = Stm32H7Providers.MaxPinsPerResource;
        for (int offset = 0; offset < group.Count; offset += maxPerResource)
        {
            int count = Math.Min(maxPerResource, group.Count - offset);
            var pinSpecs = new CValue[count];
            var claims = new ResourceKey[count];
            for (int i = 0; i < count; i++)
            {
                var (pin, sig) = group[offset + i];
                uint af = TryLookupAf(pin, sig);
                pinSpecs[i] = Stm32H7Providers.BuildPinSpec(
                    pin,
                    alternate: af,
                    mode: Stm32H7GpioPinMode.AlternatePushPull,
                    pull: PinPull.None,
                    speed: PinSpeed.VeryHigh);
                claims[i] = new ResourceKey("pin", pin.GpioName);
            }

            yield return new ResourceUse(
                Stm32H7Providers.Gpio,
                Stm32H7Providers.BuildGpioConfig(pinSpecs),
                claims);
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

    protected static CIdent MapCachePolicyIdent(CachePolicy policy) => policy switch
    {
        CachePolicy.None => new CIdent("OS_CACHE_POLICY_NONE", DmaHeader, 0UL, CIntKind.U8),
        CachePolicy.WriteThrough => new CIdent("OS_CACHE_POLICY_WRITE_THROUGH", DmaHeader, 1UL, CIntKind.U8),
        CachePolicy.WriteBack => new CIdent("OS_CACHE_POLICY_WRITE_BACK", DmaHeader, 2UL, CIntKind.U8),
        _ => new CIdent("OS_CACHE_POLICY_NONE", DmaHeader, 0UL, CIntKind.U8)
    };
}

public sealed record FmcSdram : FmcSdramBase, IHasChildDevices
{
    public FmcSdram(
        string name,
        FMCPeripheral instance,
        FmcSdramBank bank,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, bank, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    public FMCPeripheral Instance { get; init; }
    public required IReadOnlyList<ChipPin> Address { get; init; }
    public required IReadOnlyList<ChipPin> BankAddress { get; init; }
    public required IReadOnlyList<ChipPin> Data { get; init; }
    public required IReadOnlyList<ChipPin> ByteMasks { get; init; }
    public required ChipPin Sdclk { get; init; }
    public required ChipPin Sdnras { get; init; }
    public required ChipPin Sdncas { get; init; }
    public required ChipPin Sdnwe { get; init; }
    public FmcSdramSecondary? SecondaryBank { get; init; }

    IEnumerable<IDeviceNode> IHasChildDevices.ChildDevices =>
        SecondaryBank is not null ? [SecondaryBank] : [];

    public PartSelection Part => BoundPart ?? Instance.Part;

    public byte BusWidth => Data?.Count is 8 or 16 or 32 ? (byte)Data.Count : (byte)0;
    public byte RowBits => Address?.Count is 11 or 12 or 13 ? (byte)Address.Count : (byte)0;
    public byte InternalBanks => BankAddress?.Count switch
    {
        1 => 2,
        2 => 4,
        _ => 0
    };

    public override FMCPeripheral EffectiveInstance => Instance;
    public override PartSelection EffectivePart => Part;
    public override byte EffectiveBusWidth => BusWidth;
    public override byte EffectiveRowBits => RowBits;
    public override byte EffectiveInternalBanks => InternalBanks;

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        if (ctx.IsRemapOnly)
            return this with { };

        var part = Stm32H7BindHelpers.BindPart(ctx, Source, Name);
        var clock = Stm32H7BindHelpers.BindClock(ctx, Source, Name);
        return this with { BoundPart = part, BoundClock = clock, SecondaryBank = null };
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            yield return BuildRccResource(Instance);

            string sdckeSignal = Bank == FmcSdramBank.Bank2 ? "FMC_SDCKE1" : "FMC_SDCKE0";
            string sdneSignal = Bank == FmcSdramBank.Bank2 ? "FMC_SDNE1" : "FMC_SDNE0";

            // All SDRAM pins (control + bank address + byte masks + address + data) in a single
            // unified GPIO resource (up to 64 packed 32-bit pin specs per standard FDT cell array).
            var allPins = new List<(ChipPin Pin, string Signal)>(64);
            if (Sdcke is not null) allPins.Add((Sdcke, sdckeSignal));
            if (Sdne is not null) allPins.Add((Sdne, sdneSignal));
            if (Sdclk is not null) allPins.Add((Sdclk, "FMC_SDCLK"));
            if (Sdnras is not null) allPins.Add((Sdnras, "FMC_SDNRAS"));
            if (Sdncas is not null) allPins.Add((Sdncas, "FMC_SDNCAS"));
            if (Sdnwe is not null) allPins.Add((Sdnwe, "FMC_SDNWE"));

            if (BankAddress is not null)
            {
                for (int i = 0; i < BankAddress.Count; i++)
                {
                    if (BankAddress[i] is { } ba)
                        allPins.Add((ba, $"FMC_BA{i}"));
                }
            }
            if (ByteMasks is not null)
            {
                for (int i = 0; i < ByteMasks.Count; i++)
                {
                    if (ByteMasks[i] is { } nbl)
                        allPins.Add((nbl, $"FMC_NBL{i}"));
                }
            }
            if (Address is not null)
            {
                for (int i = 0; i < Address.Count; i++)
                {
                    if (Address[i] is { } a)
                        allPins.Add((a, $"FMC_A{i}"));
                }
            }
            if (Data is not null)
            {
                for (int i = 0; i < Data.Count; i++)
                {
                    if (Data[i] is { } d)
                        allPins.Add((d, $"FMC_D{i}"));
                }
            }

            foreach (var use in EmitGpioChunks(allPins))
                yield return use;
        }
    }

    public override void Validate(ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(ctx);
        var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);

        ValidateCommon(ctx, Instance, Part, clockPlan);

        var seenGpioLines = new HashSet<string>(StringComparer.Ordinal);
        string sdckeSig = Bank == FmcSdramBank.Bank2 ? "FMC_SDCKE1" : "FMC_SDCKE0";
        string sdneSig = Bank == FmcSdramBank.Bank2 ? "FMC_SDNE1" : "FMC_SDNE0";
        ValidateFmcPin(ctx, Part, seenGpioLines, Sdcke, sdckeSig);
        ValidateFmcPin(ctx, Part, seenGpioLines, Sdne, sdneSig);
        ValidateFmcPin(ctx, Part, seenGpioLines, Sdclk, "FMC_SDCLK");
        ValidateFmcPin(ctx, Part, seenGpioLines, Sdnras, "FMC_SDNRAS");
        ValidateFmcPin(ctx, Part, seenGpioLines, Sdncas, "FMC_SDNCAS");
        ValidateFmcPin(ctx, Part, seenGpioLines, Sdnwe, "FMC_SDNWE");

        if (Address is null || Address.Count is < 11 or > 13)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"FMC SDRAM '{Name}' Address pin list must contain 11, 12, or 13 pins (A0..A10/A11/A12), got {Address?.Count ?? 0}.");
        }
        if (Address is not null)
        {
            for (int i = 0; i < Address.Count; i++)
                ValidateFmcPin(ctx, Part, seenGpioLines, Address[i], $"FMC_A{i}");
        }

        if (BankAddress is null || BankAddress.Count is not (1 or 2))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"FMC SDRAM '{Name}' BankAddress pin list must contain 1 or 2 pins (BA0..BA1), got {BankAddress?.Count ?? 0}.");
        }
        if (BankAddress is not null)
        {
            for (int i = 0; i < BankAddress.Count; i++)
                ValidateFmcPin(ctx, Part, seenGpioLines, BankAddress[i], $"FMC_BA{i}");
        }

        if (Data is null || Data.Count is not (8 or 16 or 32))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"FMC SDRAM '{Name}' Data pin list must contain 8, 16, or 32 pins (D0..Dn), got {Data?.Count ?? 0}.");
        }
        if (Data is not null)
        {
            for (int i = 0; i < Data.Count; i++)
                ValidateFmcPin(ctx, Part, seenGpioLines, Data[i], $"FMC_D{i}");
        }

        int expectedNbl = BusWidth is 8 or 16 or 32 ? BusWidth / 8 : 0;
        if (ByteMasks is null || (expectedNbl > 0 && ByteMasks.Count != expectedNbl))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"FMC SDRAM '{Name}' with busWidth={BusWidth} requires exactly {expectedNbl} byte-mask pin(s) (NBL0..NBL{Math.Max(0, expectedNbl - 1)}), got {ByteMasks?.Count ?? 0}.");
        }
        if (ByteMasks is not null)
        {
            for (int i = 0; i < ByteMasks.Count; i++)
                ValidateFmcPin(ctx, Part, seenGpioLines, ByteMasks[i], $"FMC_NBL{i}");
        }
    }

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        new(
            Driver: DriverRef,
            MaxDevices: maxDevices,
            Source: new SourceRef(file, member));

    public static DriverCapacity Max(
        int devices,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        new(
            Driver: DriverRef,
            MaxDevices: devices,
            Source: new SourceRef(file, member));
}

public sealed record FmcSdramSecondary : FmcSdramBase
{
    public FmcSdramSecondary(
        string name,
        FmcSdramBank bank,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, bank, callerFile, callerMember)
    {
    }

    public FmcSdram? Parent { get; init; }
    protected override IDeviceNode? ParentNode => Parent;

    public byte? BusWidth { get; init; }
    public byte? RowBits { get; init; }
    public byte? InternalBanks { get; init; }

    public override FMCPeripheral? EffectiveInstance => Parent?.Instance;
    public override PartSelection? EffectivePart => BoundPart ?? Parent?.Part;
    public override byte EffectiveBusWidth => BusWidth ?? Parent?.EffectiveBusWidth ?? 0;
    public override byte EffectiveRowBits => RowBits ?? Parent?.EffectiveRowBits ?? 0;
    public override byte EffectiveInternalBanks => InternalBanks ?? Parent?.EffectiveInternalBanks ?? 0;

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        var effectiveParent = ctx.AssignedParent ?? (IDeviceNode?)Parent;
        if (effectiveParent is null)
        {
            if (!ctx.IsRemapOnly)
                ctx.Error(Source, "OSCFG_TOPOLOGY", $"FMC SDRAM secondary bank '{Name}' requires a parent FmcSdram device.");
            return this with { };
        }

        if (effectiveParent is not FmcSdram primary)
        {
            if (!ctx.IsRemapOnly)
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"FMC SDRAM secondary bank '{Name}' requires a parent FmcSdram device, got '{effectiveParent.GetType().Name}'.");
            return this with { };
        }

        var resolved = ctx.Resolve(primary);
        if (ctx.IsRemapOnly)
            return this with { Parent = resolved };

        var part = Stm32H7BindHelpers.BindPart(ctx, Source, Name);
        var clock = Stm32H7BindHelpers.BindClock(ctx, Source, Name);
        return this with { Parent = resolved, BoundPart = part, BoundClock = clock };
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            if (Parent is null)
                yield break;

            yield return BuildRccResource(Parent.Instance);

            string sdckeSignal = Bank == FmcSdramBank.Bank2 ? "FMC_SDCKE1" : "FMC_SDCKE0";
            string sdneSignal = Bank == FmcSdramBank.Bank2 ? "FMC_SDNE1" : "FMC_SDNE0";
            var allPins = new List<(ChipPin Pin, string Signal)>(2);
            if (Sdcke is not null) allPins.Add((Sdcke, sdckeSignal));
            if (Sdne is not null) allPins.Add((Sdne, sdneSignal));

            foreach (var use in EmitGpioChunks(allPins))
                yield return use;
        }
    }

    public override void Validate(ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(ctx);
        var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);

        if (Parent is null)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"FMC SDRAM secondary bank '{Name}' must bind to a non-null primary FmcSdram bank.");
            return;
        }

        var part = BoundPart ?? Parent.Part;
        var inst = Parent.Instance;

        if (!ReferenceEquals(Parent.Part, part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"FMC SDRAM secondary bank '{Name}' must share the same chip and FMC controller instance as primary bank '{Parent.Name}'.");
        }
        if (Bank == Parent.Bank)
        {
            ctx.Error(Source, "OSCFG_RESOURCE_CONFLICT",
                $"FMC SDRAM secondary bank '{Name}' cannot use the same bank ({Bank}) as primary bank '{Parent.Name}'.");
        }
        if (EffectiveBusWidth > Parent.EffectiveBusWidth)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FMC SDRAM secondary bank '{Name}' busWidth ({EffectiveBusWidth}) cannot exceed primary bank '{Parent.Name}' busWidth ({Parent.EffectiveBusWidth}).");
        }
        if (EffectiveRowBits > Parent.EffectiveRowBits)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FMC SDRAM secondary bank '{Name}' rowBits ({EffectiveRowBits}) cannot exceed primary bank '{Parent.Name}' rowBits ({Parent.EffectiveRowBits}).");
        }
        if (EffectiveInternalBanks > Parent.EffectiveInternalBanks)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FMC SDRAM secondary bank '{Name}' internalBanks ({EffectiveInternalBanks}) cannot exceed primary bank '{Parent.Name}' internalBanks ({Parent.EffectiveInternalBanks}).");
        }

        ValidateCommon(ctx, inst, part, clockPlan);

        var seenGpioLines = new HashSet<string>(StringComparer.Ordinal);
        string sdckeSig = Bank == FmcSdramBank.Bank2 ? "FMC_SDCKE1" : "FMC_SDCKE0";
        string sdneSig = Bank == FmcSdramBank.Bank2 ? "FMC_SDNE1" : "FMC_SDNE0";
        ValidateFmcPin(ctx, part, seenGpioLines, Sdcke, sdckeSig);
        ValidateFmcPin(ctx, part, seenGpioLines, Sdne, sdneSig);
    }
}
