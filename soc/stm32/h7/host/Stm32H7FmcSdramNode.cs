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

public sealed class Stm32H7FmcSdramNode : IDeviceNode, IMemoryWindowContributor, IExternalRamBandwidthProvider, IStm32H7ClockConsumer
{
    public const uint MaxSdclkHz = 137_500_000u;
    public const ulong MinSizeBytes = 1UL * 1024UL * 1024UL;
    public const ulong MaxSizeBytes = 256UL * 1024UL * 1024UL;
    public const ushort MinRefreshCount = 41;
    public const ushort MaxRefreshCount = 8191;
    public const uint Bank1CpuBase = 0xC0000000u;
    public const uint Bank2CpuBase = 0xD0000000u;

    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string FmcSdramHeader = "<arch/chip/stm32h7_fmc_sdram.h>";
    private const string DmaHeader = "<nuttx/typed/dma.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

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

    private readonly Stm32H7FmcSdramNode? primaryBank;

    public string Name { get; }
    public IDeviceNode? Parent => primaryBank;
    public Stm32H7FmcSdramNode? PrimaryBank => primaryBank;
    public FamilyRef Family => NoneFamily.Ref;
    public DriverRef Driver => DriverRef;
    public SourceRef Source { get; }
    public InitLevel Level => InitLevel.SocCore;

    public PartSelection Part { get; }
    public Stm32H7ClockPlanAdapter Clock { get; }
    public FMCPeripheral Instance { get; }
    public FmcSdramBank Bank { get; }
    public byte BusWidth { get; }
    public byte ColumnBits { get; }
    public byte RowBits { get; }
    public byte InternalBanks { get; }
    public byte SdClockDivider { get; }
    public byte CasLatency { get; }
    public bool ReadBurst { get; }
    public byte ReadPipeDelay { get; }
    public FmcSdramTiming Timing { get; }
    public uint RefreshPeriodMs { get; }
    public ushort? RefreshCountOverride { get; }
    public byte AutoRefreshNum { get; }
    public CachePolicy CachePolicy { get; }
    public bool WriteProtection { get; }
    public bool AllowExecute { get; }
    public string? WindowName { get; }
    public bool SharedBusPins { get; }

    public IReadOnlyList<ChipPin> AddressPins { get; }
    public IReadOnlyList<ChipPin> BankAddressPins { get; }
    public IReadOnlyList<ChipPin> DataPins { get; }
    public IReadOnlyList<ChipPin> ByteMaskPins { get; }
    public ChipPin? Sdclk { get; }
    public ChipPin Sdcke { get; }
    public ChipPin Sdne { get; }
    public ChipPin? Sdnras { get; }
    public ChipPin? Sdncas { get; }
    public ChipPin? Sdnwe { get; }

    public uint CpuBase => Bank switch
    {
        FmcSdramBank.Bank1 => Bank1CpuBase,
        FmcSdramBank.Bank2 => Bank2CpuBase,
        _ => 0u
    };

    public ulong SizeBytes =>
        BusWidth is 8 or 16 or 32 &&
        ColumnBits is >= 8 and <= 11 &&
        RowBits is >= 11 and <= 13 &&
        InternalBanks is 2 or 4
            ? (1UL << (RowBits + ColumnBits)) * InternalBanks * (ulong)(BusWidth / 8)
            : 0UL;

    public string EffectiveWindowName =>
        !string.IsNullOrWhiteSpace(WindowName)
            ? WindowName.Trim()
            : (Bank == FmcSdramBank.Bank1 ? "FMC_SDRAM1" : "FMC_SDRAM2");

    public uint EffectiveMaxSdclkHz => Math.Min(Part.LineProfile.MaxFmcSdclkHz, Clock.Plan.MaxFmcSdclkHz);

    public uint RamBusWidthBits => BusWidth;
    public ulong RamClockHz => SdclkHz;

    public uint SdclkHz
    {
        get
        {
            if (SdClockDivider is not (2 or 3) || Clock.HasZeroDivider())
                return 0u;
            try
            {
                return Clock.Plan.FmcKernelHz(Instance) / SdClockDivider;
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
            if (RefreshCountOverride is { } manual)
                return manual;
            if (RefreshPeriodMs == 0u || RowBits is < 11 or > 13)
                return -1L;
            uint sdclk = SdclkHz;
            if (sdclk == 0u)
                return -1L;
            ulong rows = 1UL << RowBits;
            return (long)((ulong)sdclk * RefreshPeriodMs / (1000UL * rows)) - 20L;
        }
    }

    public ushort EffectiveRefreshCount =>
        (ushort)Math.Clamp(ComputedRefreshCountRaw, 0L, ushort.MaxValue);

    public IEnumerable<StorageRequest> Storage => [];
    public CValue FamilyConfig => CNull.Value;

    public Stm32H7FmcSdramNode(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clockPlan,
        FMCPeripheral instance,
        FmcSdramBank bank,
        byte busWidth,
        IReadOnlyList<ChipPin> address,
        IReadOnlyList<ChipPin> bankAddress,
        IReadOnlyList<ChipPin> data,
        IReadOnlyList<ChipPin> byteMasks,
        ChipPin? sdclk,
        ChipPin sdcke,
        ChipPin sdne,
        ChipPin? sdnras,
        ChipPin? sdncas,
        ChipPin? sdnwe,
        byte columnBits,
        byte rowBits,
        byte internalBanks,
        FmcSdramTiming timing,
        byte sdClockDivider = 2,
        byte casLatency = 2,
        bool readBurst = true,
        byte readPipeDelay = 0,
        uint refreshPeriodMs = 64,
        ushort? refreshCount = null,
        byte autoRefreshNum = 8,
        CachePolicy cachePolicy = CachePolicy.WriteBack,
        bool writeProtection = false,
        bool allowExecute = false,
        string? windowName = null,
        bool sharedBusPins = false,
        Stm32H7FmcSdramNode? primaryBank = null,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
    {
        ArgumentNullException.ThrowIfNull(part);
        ArgumentNullException.ThrowIfNull(clockPlan);
        ArgumentNullException.ThrowIfNull(instance);
        ArgumentNullException.ThrowIfNull(address);
        ArgumentNullException.ThrowIfNull(bankAddress);
        ArgumentNullException.ThrowIfNull(data);
        ArgumentNullException.ThrowIfNull(byteMasks);
        ArgumentNullException.ThrowIfNull(sdcke);
        ArgumentNullException.ThrowIfNull(sdne);
        ArgumentNullException.ThrowIfNull(timing);

        Name = name;
        Part = part;
        Clock = clockPlan;
        Instance = instance;
        Bank = bank;
        BusWidth = busWidth;
        AddressPins = address.ToArray();
        BankAddressPins = bankAddress.ToArray();
        DataPins = data.ToArray();
        ByteMaskPins = byteMasks.ToArray();
        Sdclk = sdclk;
        Sdcke = sdcke;
        Sdne = sdne;
        Sdnras = sdnras;
        Sdncas = sdncas;
        Sdnwe = sdnwe;
        ColumnBits = columnBits;
        RowBits = rowBits;
        InternalBanks = internalBanks;
        Timing = timing;
        SdClockDivider = sdClockDivider;
        CasLatency = casLatency;
        ReadBurst = readBurst;
        ReadPipeDelay = readPipeDelay;
        RefreshPeriodMs = refreshPeriodMs;
        RefreshCountOverride = refreshCount;
        AutoRefreshNum = autoRefreshNum;
        CachePolicy = cachePolicy;
        WriteProtection = writeProtection;
        AllowExecute = allowExecute;
        WindowName = windowName;
        SharedBusPins = sharedBusPins;
        this.primaryBank = primaryBank;
        Source = source ?? new SourceRef(
            string.IsNullOrWhiteSpace(callerFile) ? "board.cs" : callerFile,
            string.IsNullOrWhiteSpace(callerMember) ? name : callerMember);
    }

    public IEnumerable<MemoryWindow> MemoryWindows
    {
        get
        {
            if (SizeBytes == 0UL || CpuBase == 0u)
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
                CacheLineBytes: CachePolicy == CachePolicy.None ? 0u : Part.CacheLineBytes);
        }
    }

    public IEnumerable<ResourceUse> Resources
    {
        get
        {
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
                [
                    new ResourceKey("clock", $"{Instance.Name}:Bank{(byte)Bank}"),
                    new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.BusPeriphVal:X}")
                ]);

            string sdckeSignal = Bank == FmcSdramBank.Bank2 ? "FMC_SDCKE1" : "FMC_SDCKE0";
            string sdneSignal = Bank == FmcSdramBank.Bank2 ? "FMC_SDNE1" : "FMC_SDNE0";

            // All SDRAM pins (control + bank address + byte masks + address + data) in a single
            // unified GPIO resource (up to 64 packed 32-bit pin specs per standard FDT cell array).
            var allPins = new List<(ChipPin Pin, string Signal)>(64)
            {
                (Sdcke, sdckeSignal),
                (Sdne, sdneSignal)
            };
            if (!SharedBusPins)
            {
                if (Sdclk is not null) allPins.Add((Sdclk, "FMC_SDCLK"));
                if (Sdnras is not null) allPins.Add((Sdnras, "FMC_SDNRAS"));
                if (Sdncas is not null) allPins.Add((Sdncas, "FMC_SDNCAS"));
                if (Sdnwe is not null) allPins.Add((Sdnwe, "FMC_SDNWE"));
                for (int i = 0; i < BankAddressPins.Count; i++)
                {
                    if (BankAddressPins[i] is { } ba)
                        allPins.Add((ba, $"FMC_BA{i}"));
                }
                for (int i = 0; i < ByteMaskPins.Count; i++)
                {
                    if (ByteMaskPins[i] is { } nbl)
                        allPins.Add((nbl, $"FMC_NBL{i}"));
                }
                for (int i = 0; i < AddressPins.Count; i++)
                {
                    if (AddressPins[i] is { } a)
                        allPins.Add((a, $"FMC_A{i}"));
                }
                for (int i = 0; i < DataPins.Count; i++)
                {
                    if (DataPins[i] is { } d)
                        allPins.Add((d, $"FMC_D{i}"));
                }
            }
            foreach (var use in EmitGpioChunks(allPins))
                yield return use;
        }
    }

    public CValue HwConfig => new CStruct(
        Driver.ConfigType,
        [
            new CField("cpu_base", new CInt(CpuBase, CIntKind.Hex32)),
            new CField("size_bytes", new CInt(Math.Min(SizeBytes, uint.MaxValue), CIntKind.U32)),
            new CField("refresh_count", new CInt(EffectiveRefreshCount, CIntKind.U16)),
            new CField("bank", new CInt((byte)Bank, CIntKind.U8)),
            new CField("bus_width", new CInt(BusWidth, CIntKind.U8)),
            new CField("column_bits", new CInt(ColumnBits, CIntKind.U8)),
            new CField("row_bits", new CInt(RowBits, CIntKind.U8)),
            new CField("internal_banks", new CInt(InternalBanks, CIntKind.U8)),
            new CField("cas_latency", new CInt(CasLatency, CIntKind.U8)),
            new CField("sd_clock_divider", new CInt(SdClockDivider, CIntKind.U8)),
            new CField("read_pipe_delay", new CInt(ReadPipeDelay, CIntKind.U8)),
            new CField("load_to_active", new CInt(Timing.LoadToActive, CIntKind.U8)),
            new CField("exit_self_refresh", new CInt(Timing.ExitSelfRefresh, CIntKind.U8)),
            new CField("self_refresh", new CInt(Timing.SelfRefresh, CIntKind.U8)),
            new CField("row_cycle", new CInt(Timing.RowCycle, CIntKind.U8)),
            new CField("write_recovery", new CInt(Timing.WriteRecovery, CIntKind.U8)),
            new CField("rp_delay", new CInt(Timing.RpDelay, CIntKind.U8)),
            new CField("rcd_delay", new CInt(Timing.RcdDelay, CIntKind.U8)),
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

        uint fwFmcHz = plan.FmcKernelHz(Instance);
        if (fwFmcHz == 0u)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"FMC SDRAM '{Name}' requires a non-zero firmware FMC kernel clock, got 0 Hz.");
            return;
        }
        uint devFmcHz = Clock.HasZeroDivider() ? fwFmcHz : Clock.Plan.FmcKernelHz(Instance);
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

    public void Validate(ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(ctx);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"FMC peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"FMC peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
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

        if (SharedBusPins)
        {
            if (primaryBank is null)
            {
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"FMC SDRAM secondary bank '{Name}' must bind to a non-null primaryBank.");
            }
            else
            {
                if (primaryBank.SharedBusPins)
                {
                    ctx.Error(Source, "OSCFG_TOPOLOGY",
                        $"FMC SDRAM secondary bank '{Name}' cannot chain onto another secondary bank '{primaryBank.Name}'.");
                }
                if (!ReferenceEquals(primaryBank.Part, Part) || !ReferenceEquals(primaryBank.Instance, Instance))
                {
                    ctx.Error(Source, "OSCFG_TOPOLOGY",
                        $"FMC SDRAM secondary bank '{Name}' must share the same chip and FMC controller instance as primary bank '{primaryBank.Name}'.");
                }
                if (Bank == primaryBank.Bank)
                {
                    ctx.Error(Source, "OSCFG_RESOURCE_CONFLICT",
                        $"FMC SDRAM secondary bank '{Name}' cannot use the same bank ({Bank}) as primary bank '{primaryBank.Name}'.");
                }
                if (BusWidth > primaryBank.BusWidth)
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"FMC SDRAM secondary bank '{Name}' busWidth ({BusWidth}) cannot exceed primary bank '{primaryBank.Name}' busWidth ({primaryBank.BusWidth}).");
                }
                if (RowBits > primaryBank.RowBits)
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"FMC SDRAM secondary bank '{Name}' rowBits ({RowBits}) cannot exceed primary bank '{primaryBank.Name}' rowBits ({primaryBank.RowBits}).");
                }
                if (InternalBanks > primaryBank.InternalBanks)
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"FMC SDRAM secondary bank '{Name}' internalBanks ({InternalBanks}) cannot exceed primary bank '{primaryBank.Name}' internalBanks ({primaryBank.InternalBanks}).");
                }
            }
        }

        ctx.CheckConsistentValue(
            new ResourceKey("fmc-sdram-shared", "sdcr-sdtr"),
            $"div={SdClockDivider},burst={ReadBurst},pipe={ReadPipeDelay},trc={Timing.RowCycle},trp={Timing.RpDelay},refresh={EffectiveRefreshCount}",
            Source,
            Name,
            "OSCFG_RESOURCE_CONFLICT");

        if (BusWidth is not (8 or 16 or 32))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FMC SDRAM '{Name}' busWidth ({BusWidth}) must be 8, 16, or 32.");
        }

        if (ColumnBits is < 8 or > 11)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FMC SDRAM '{Name}' columnBits ({ColumnBits}) must be in range 8..11.");
        }

        if (RowBits is < 11 or > 13)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FMC SDRAM '{Name}' rowBits ({RowBits}) must be in range 11..13.");
        }

        if (InternalBanks is not (2 or 4))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"FMC SDRAM '{Name}' internalBanks ({InternalBanks}) must be 2 or 4.");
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

        // Validate all 7 timing parameters (1..16 SDCLK cycles) and RM0468 hardware constraints.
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

        // Clock & SDCLK frequency + refresh count checks.
        uint sdclkHz = 0u;
        if (Clock.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"FMC SDRAM '{Name}' cannot compute kernel frequency because the clock plan contains a zero divider.");
        }
        else
        {
            try
            {
                Clock.Plan.Validate();
                uint fmcKerHz = Clock.Plan.FmcKernelHz(Instance);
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
                            $"FMC SDRAM '{Name}' SDCLK ({sdclkHz} Hz = {fmcKerHz} Hz / {SdClockDivider}) exceeds {Part.Part} maximum ({EffectiveMaxSdclkHz} Hz).");
                    }
                }
            }
            catch (InvalidDataException ex)
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", Stm32H7ClockPlanAdapter.StripOscfgPrefix(ex.Message));
            }
        }

        if (RefreshCountOverride is { } manualRefresh)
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
            else if (sdclkHz > 0u && RowBits is >= 11 and <= 13)
            {
                long computedCount = ComputedRefreshCountRaw;
                if (computedCount < MinRefreshCount || computedCount > MaxRefreshCount)
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"FMC SDRAM '{Name}' computed refresh_count ({computedCount}) at SDCLK {sdclkHz} Hz, refreshPeriodMs={RefreshPeriodMs}, rows={1u << RowBits} lies outside [{MinRefreshCount}, {MaxRefreshCount}].");
                }
            }
        }

        // Pin validation (analog-switch pads PC2_C/PC3_C are explicitly permitted on FMC!).
        var seenGpioLines = new HashSet<string>(StringComparer.Ordinal);
        void ValidateFmcPin(ChipPin? pin, string signal)
        {
            if (pin is null)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"FMC SDRAM '{Name}' is missing required pin for signal '{signal}'.");
                return;
            }
            if (!ReferenceEquals(pin.Part, Part))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"Pin '{pin.Name}' ({signal}) belongs to '{pin.Part.Part}', expected '{Part.Part}'.");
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
                    $"Pin '{pin.Name}' does not support signal '{signal}' on {Part.Part} ({Part.Package}).");
                return;
            }
            try
            {
                _ = pin.AlternateFunction(signal);
            }
            catch (InvalidDataException ex)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT", Stm32H7ClockPlanAdapter.StripOscfgPrefix(ex.Message));
            }
        }

        string sdckeSig = Bank == FmcSdramBank.Bank2 ? "FMC_SDCKE1" : "FMC_SDCKE0";
        string sdneSig = Bank == FmcSdramBank.Bank2 ? "FMC_SDNE1" : "FMC_SDNE0";
        ValidateFmcPin(Sdcke, sdckeSig);
        ValidateFmcPin(Sdne, sdneSig);

        if (!SharedBusPins)
        {
            ValidateFmcPin(Sdclk, "FMC_SDCLK");
            ValidateFmcPin(Sdnras, "FMC_SDNRAS");
            ValidateFmcPin(Sdncas, "FMC_SDNCAS");
            ValidateFmcPin(Sdnwe, "FMC_SDNWE");

            if (RowBits is >= 11 and <= 13 && AddressPins.Count != RowBits)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"FMC SDRAM '{Name}' with rowBits={RowBits} requires exactly {RowBits} address pins (A0..A{RowBits - 1}), got {AddressPins.Count}.");
            }
            for (int i = 0; i < AddressPins.Count; i++)
                ValidateFmcPin(AddressPins[i], $"FMC_A{i}");

            int expectedBa = InternalBanks == 2 ? 1 : 2;
            if (InternalBanks is 2 or 4 && BankAddressPins.Count != expectedBa)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"FMC SDRAM '{Name}' with internalBanks={InternalBanks} requires exactly {expectedBa} bank address pin(s), got {BankAddressPins.Count}.");
            }
            for (int i = 0; i < BankAddressPins.Count; i++)
                ValidateFmcPin(BankAddressPins[i], $"FMC_BA{i}");

            if (BusWidth is 8 or 16 or 32)
            {
                if (DataPins.Count != BusWidth)
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"FMC SDRAM '{Name}' with busWidth={BusWidth} requires exactly {BusWidth} data pins (D0..D{BusWidth - 1}), got {DataPins.Count}.");
                }
                int expectedNbl = BusWidth / 8;
                if (ByteMaskPins.Count != expectedNbl)
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"FMC SDRAM '{Name}' with busWidth={BusWidth} requires exactly {expectedNbl} byte-mask pin(s) (NBL0..NBL{expectedNbl - 1}), got {ByteMaskPins.Count}.");
                }
            }
            for (int i = 0; i < DataPins.Count; i++)
                ValidateFmcPin(DataPins[i], $"FMC_D{i}");
            for (int i = 0; i < ByteMaskPins.Count; i++)
                ValidateFmcPin(ByteMaskPins[i], $"FMC_NBL{i}");
        }
    }

    private static IEnumerable<ResourceUse> EmitGpioChunks(List<(ChipPin Pin, string Signal)> group)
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
                    speed: PinSpeed.VeryHigh
                );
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

    private static CIdent MapCachePolicyIdent(CachePolicy policy) => policy switch
    {
        CachePolicy.None => new CIdent("OS_CACHE_POLICY_NONE", DmaHeader, 0UL, CIntKind.U8),
        CachePolicy.WriteThrough => new CIdent("OS_CACHE_POLICY_WRITE_THROUGH", DmaHeader, 1UL, CIntKind.U8),
        CachePolicy.WriteBack => new CIdent("OS_CACHE_POLICY_WRITE_BACK", DmaHeader, 2UL, CIntKind.U8),
        _ => new CIdent("OS_CACHE_POLICY_NONE", DmaHeader, 0UL, CIntKind.U8)
    };
}

public static class Stm32H7FmcSdram
{
    public static Stm32H7FmcSdramNode Create16Bit(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clockPlan,
        FMCPeripheral instance,
        FmcSdramBank bank,
        IReadOnlyList<ChipPin> address,
        IReadOnlyList<ChipPin> bankAddress,
        IReadOnlyList<ChipPin> data,
        IReadOnlyList<ChipPin> byteMasks,
        ChipPin sdclk,
        ChipPin sdcke,
        ChipPin sdne,
        ChipPin sdnras,
        ChipPin sdncas,
        ChipPin sdnwe,
        byte columnBits,
        byte rowBits,
        byte internalBanks,
        FmcSdramTiming timing,
        byte sdClockDivider = 2,
        byte casLatency = 2,
        bool readBurst = true,
        byte readPipeDelay = 0,
        uint refreshPeriodMs = 64,
        ushort? refreshCount = null,
        byte autoRefreshNum = 8,
        CachePolicy cachePolicy = CachePolicy.WriteBack,
        bool writeProtection = false,
        bool allowExecute = false,
        string? windowName = null,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
    {
        ArgumentNullException.ThrowIfNull(sdclk);
        ArgumentNullException.ThrowIfNull(sdnras);
        ArgumentNullException.ThrowIfNull(sdncas);
        ArgumentNullException.ThrowIfNull(sdnwe);

        return new Stm32H7FmcSdramNode(
            name: name,
            part: part,
            clockPlan: clockPlan,
            instance: instance,
            bank: bank,
            busWidth: 16,
            address: address,
            bankAddress: bankAddress,
            data: data,
            byteMasks: byteMasks,
            sdclk: sdclk,
            sdcke: sdcke,
            sdne: sdne,
            sdnras: sdnras,
            sdncas: sdncas,
            sdnwe: sdnwe,
            columnBits: columnBits,
            rowBits: rowBits,
            internalBanks: internalBanks,
            timing: timing,
            sdClockDivider: sdClockDivider,
            casLatency: casLatency,
            readBurst: readBurst,
            readPipeDelay: readPipeDelay,
            refreshPeriodMs: refreshPeriodMs,
            refreshCount: refreshCount,
            autoRefreshNum: autoRefreshNum,
            cachePolicy: cachePolicy,
            writeProtection: writeProtection,
            allowExecute: allowExecute,
            windowName: windowName,
            sharedBusPins: false,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);
    }

    public static Stm32H7FmcSdramNode Create32Bit(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clockPlan,
        FMCPeripheral instance,
        FmcSdramBank bank,
        IReadOnlyList<ChipPin> address,
        IReadOnlyList<ChipPin> bankAddress,
        IReadOnlyList<ChipPin> data,
        IReadOnlyList<ChipPin> byteMasks,
        ChipPin sdclk,
        ChipPin sdcke,
        ChipPin sdne,
        ChipPin sdnras,
        ChipPin sdncas,
        ChipPin sdnwe,
        byte columnBits,
        byte rowBits,
        byte internalBanks,
        FmcSdramTiming timing,
        byte sdClockDivider = 2,
        byte casLatency = 2,
        bool readBurst = true,
        byte readPipeDelay = 0,
        uint refreshPeriodMs = 64,
        ushort? refreshCount = null,
        byte autoRefreshNum = 8,
        CachePolicy cachePolicy = CachePolicy.WriteBack,
        bool writeProtection = false,
        bool allowExecute = false,
        string? windowName = null,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
    {
        ArgumentNullException.ThrowIfNull(sdclk);
        ArgumentNullException.ThrowIfNull(sdnras);
        ArgumentNullException.ThrowIfNull(sdncas);
        ArgumentNullException.ThrowIfNull(sdnwe);

        return new Stm32H7FmcSdramNode(
            name: name,
            part: part,
            clockPlan: clockPlan,
            instance: instance,
            bank: bank,
            busWidth: 32,
            address: address,
            bankAddress: bankAddress,
            data: data,
            byteMasks: byteMasks,
            sdclk: sdclk,
            sdcke: sdcke,
            sdne: sdne,
            sdnras: sdnras,
            sdncas: sdncas,
            sdnwe: sdnwe,
            columnBits: columnBits,
            rowBits: rowBits,
            internalBanks: internalBanks,
            timing: timing,
            sdClockDivider: sdClockDivider,
            casLatency: casLatency,
            readBurst: readBurst,
            readPipeDelay: readPipeDelay,
            refreshPeriodMs: refreshPeriodMs,
            refreshCount: refreshCount,
            autoRefreshNum: autoRefreshNum,
            cachePolicy: cachePolicy,
            writeProtection: writeProtection,
            allowExecute: allowExecute,
            windowName: windowName,
            sharedBusPins: false,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);
    }

    public static Stm32H7FmcSdramNode CreateSecondaryBank(
        string name,
        Stm32H7FmcSdramNode primaryBank,
        FmcSdramBank bank,
        byte busWidth,
        ChipPin sdcke,
        ChipPin sdne,
        byte columnBits,
        byte rowBits,
        byte internalBanks,
        FmcSdramTiming timing,
        byte sdClockDivider = 2,
        byte casLatency = 2,
        bool readBurst = true,
        byte readPipeDelay = 0,
        uint refreshPeriodMs = 64,
        ushort? refreshCount = null,
        byte autoRefreshNum = 8,
        CachePolicy cachePolicy = CachePolicy.WriteBack,
        bool writeProtection = false,
        bool allowExecute = false,
        string? windowName = null,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
    {
        ArgumentNullException.ThrowIfNull(primaryBank);
        return new(
            name: name,
            part: primaryBank.Part,
            clockPlan: primaryBank.Clock,
            instance: primaryBank.Instance,
            bank: bank,
            busWidth: busWidth,
            address: [],
            bankAddress: [],
            data: [],
            byteMasks: [],
            sdclk: null,
            sdcke: sdcke,
            sdne: sdne,
            sdnras: null,
            sdncas: null,
            sdnwe: null,
            columnBits: columnBits,
            rowBits: rowBits,
            internalBanks: internalBanks,
            timing: timing,
            sdClockDivider: sdClockDivider,
            casLatency: casLatency,
            readBurst: readBurst,
            readPipeDelay: readPipeDelay,
            refreshPeriodMs: refreshPeriodMs,
            refreshCount: refreshCount,
            autoRefreshNum: autoRefreshNum,
            cachePolicy: cachePolicy,
            writeProtection: writeProtection,
            allowExecute: allowExecute,
            windowName: windowName,
            sharedBusPins: true,
            primaryBank: primaryBank,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);
    }

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        new(
            Driver: Stm32H7FmcSdramNode.DriverRef,
            MaxDevices: maxDevices,
            Source: new SourceRef(file, member));

    public static DriverCapacity Max(
        int devices,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        new(
            Driver: Stm32H7FmcSdramNode.DriverRef,
            MaxDevices: devices,
            Source: new SourceRef(file, member));
}
