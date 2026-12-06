using System.Numerics;
using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public sealed record OspiFlash : DeviceNode, IBindableDeviceNode, IMemoryWindowContributor, IStm32H7ClockConsumer
{
    public const uint MaxSdrClockHz = 140_000_000u; // DS13313 VOS0 OCTOSPI SDR ceiling
    public const uint MinFlashSizeBytes = 1u * 1024u * 1024u;
    public const uint MaxFlashSizeBytes = 256u * 1024u * 1024u;
    public const uint MinPrescaler = 1u;
    public const uint MaxPrescaler = 256u;

    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string OspiFlashHeader = "<arch/chip/stm32h7_ospi_flash.h>";
    private const string DmaHeader = "<nuttx/typed/dma.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CStruct OspiFlashDriverConfigSchema = new(
        new CType("stm32h7_ospi_flash_driver_config_t", OspiFlashHeader),
        [
            new CField("reg_base", new CIdent("OCTOSPI1_R_BASE", HalHeader, 0x52005000UL, CIntKind.UIntPtr)),
            new CField("xip_base", new CIdent("OCTOSPI1_BASE", HalHeader, 0x90000000UL, CIntKind.UIntPtr)),
            new CField("total_bytes", new CInt(64u * 1024u * 1024u, CIntKind.U32)),
            new CField("erase_size", new CInt(4096u, CIntKind.U32)),
            new CField("block_erase_size", new CInt(65536u, CIntKind.U32)),
            new CField("page_size", new CInt(256u, CIntKind.U32)),
            new CField("expected_jedec_id", new CInt(0x00000000UL, CIntKind.Hex32)),
            new CField("clock_prescaler", new CInt(2u, CIntKind.U32)),
            new CField("io_port", new CInt(1u, CIntKind.U8)),
            new CField("mpu_region", new CIdent("MPU_REGION_NUMBER12", HalHeader, 12UL, CIntKind.U8)),
            new CField("device_size_pow2", new CInt(26u, CIntKind.U8)),
            new CField("quad_read_cmd", new CInt(0x6Cu, CIntKind.U8)),
            new CField("quad_read_dummy", new CInt(8u, CIntKind.U8)),
            new CField("quad_prog_cmd", new CInt(0x34u, CIntKind.U8)),
            new CField("sector_erase_cmd", new CInt(0x21u, CIntKind.U8)),
            new CField("block_erase_cmd", new CInt(0xDCu, CIntKind.U8)),
            new CField("transport_mode", MapTransportIdent(TransportMode.Irq)),
            new CField("irqn", new CIdent("OCTOSPI1_IRQn", HalHeader, 92UL, CIntKind.I32)),
            new CField("sample_shift_half", new CBool(true)),
            new CField("allow_xip_execute", new CBool(true)),
            new CField("volatile_qe_write", new CBool(true))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_ospi_flash_driver",
        Compatible: "st,stm32h7-ospi-flash",
        Header: OspiFlashHeader,
        ConfigSymbol: "STM32H7_OSPI_FLASH",
        Family: MtdFamily.Ref,
        ConfigSchema: OspiFlashDriverConfigSchema,
        SupportsPoll: true,
        SupportsIrq: true,
        SupportsDma: false,
        PrivStateType: new CType("stm32h7_ospi_flash_priv_storage", OspiFlashHeader));

    public OspiFlash(
        string name,
        OCTOSPIPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    public OCTOSPIPeripheral Instance { get; init; }
    public required ChipPin Ncs { get; init; }
    public required ChipPin Clk { get; init; }
    public required IReadOnlyList<ChipPin> Data { get; init; }
    public required QuadNorSpec Profile { get; init; }
    public uint MaxHz { get; init; } = 100_000_000u;
    public uint? ClockPrescaler { get; init; }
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

    public ChipPin? Io0 => Data is { Count: > 0 } ? Data[0] : null;
    public ChipPin? Io1 => Data is { Count: > 1 } ? Data[1] : null;
    public ChipPin? Io2 => Data is { Count: > 2 } ? Data[2] : null;
    public ChipPin? Io3 => Data is { Count: > 3 } ? Data[3] : null;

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

    public byte IoPort => Instance.InstanceNumber switch
    {
        1u => 1,
        2u => 2,
        _ => 0
    };

    public byte MpuRegion => Instance.InstanceNumber switch
    {
        1u => 12,
        2u => 13,
        _ => 0
    };

    private CIdent MpuRegionIdent => Instance.InstanceNumber switch
    {
        1u => new CIdent("MPU_REGION_NUMBER12", HalHeader, 12UL, CIntKind.U8),
        2u => new CIdent("MPU_REGION_NUMBER13", HalHeader, 13UL, CIntKind.U8),
        _ => new CIdent("MPU_REGION_NUMBER12", HalHeader, 12UL, CIntKind.U8)
    };

    public uint EffectiveMaxHz =>
        Profile is null ? 0u : (MaxHz > 0u ? Math.Min(MaxHz, Profile.MaxHz) : Profile.MaxHz);

    public byte DeviceSizePow2 =>
        Profile is not null && Profile.TotalBytes > 0u && BitOperations.IsPow2(Profile.TotalBytes)
            ? (byte)BitOperations.Log2(Profile.TotalBytes)
            : (byte)0;

    public uint ComputedClockPrescalerRaw
    {
        get
        {
            if (ClockPrescaler is { } manual)
                return manual;
            var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
            if (clockPlan.HasZeroDivider())
                return 0u;
            uint targetHz = EffectiveMaxHz;
            if (targetHz == 0u)
                return 0u;
            try
            {
                uint kerHz = clockPlan.OspiKernelHz(Instance);
                if (kerHz == 0u)
                    return 0u;
                ulong p = ((ulong)kerHz + targetHz - 1UL) / targetHz;
                return p > uint.MaxValue ? uint.MaxValue : (uint)p;
            }
            catch (Exception ex) when (ex is InvalidDataException or DivideByZeroException)
            {
                return 0u;
            }
        }
    }

    public uint EffectiveClockPrescaler =>
        Math.Clamp(ComputedClockPrescalerRaw, MinPrescaler, MaxPrescaler);

    public uint ActualClockHz
    {
        get
        {
            var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
            uint p = ComputedClockPrescalerRaw;
            if (p < MinPrescaler || p > MaxPrescaler || clockPlan.HasZeroDivider())
                return 0u;
            try
            {
                return clockPlan.OspiKernelHz(Instance) / p;
            }
            catch (Exception ex) when (ex is InvalidDataException or DivideByZeroException)
            {
                return 0u;
            }
        }
    }

    public override CValue FamilyConfig => new CStruct(
        MtdFamily.Ref.FamilyConfigType,
        [
            new CField("flags", new CInt(0, CIntKind.U32))
        ]);

    // Automatically contributes the OCTOSPI1 (0x90000000) or OCTOSPI2 (0x70000000)
    // memory window so board.cs never repeats ExternalMemoryWindows["OCTOSPIx"].
    // DTB carries the target XIP capability (Read/ReadExecute + WriteThrough + 32B);
    // at boot stm32h7_memory.c reads live MPU Region 0 (NO_ACCESS) and guards runtime
    // access as NONE until xip_enter() enables MPU R12/R13 and calls
    // stm32h7_memory_refresh_window().
    public IEnumerable<MemoryWindow> MemoryWindows
    {
        get
        {
            if (Profile is null || Profile.TotalBytes == 0u || Instance.XipBase == 0u)
                yield break;

            MemoryAccess access = AllowXipExecute ? MemoryAccess.ReadExecute : MemoryAccess.Read;
            yield return new MemoryWindow(
                Name: EffectiveWindowName,
                CpuBase: Instance.XipBase,
                DmaBase: Instance.XipBase,
                Size: Profile.TotalBytes,
                MasterMask: (1UL << (int)PartSelection.MdmaMasterId) | (1UL << (int)PartSelection.Dma2dMasterId),
                Access: access,
                CachePolicy: CachePolicy.WriteThrough,
                CacheLineBytes: Part.CacheLineBytes);
        }
    }

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            // 1a. OCTOSPI controller AHB3 clock + RCC kernel clock query handle
            var ospiClkCfg = new CStruct(
                Stm32H7Providers.Rcc.ConfigType,
                [
                    new CField("bus_group", new CIdent(Instance.BusGroupMacro, VariantHeader, Instance.BusGroupVal, CIntKind.U32)),
                    new CField("ll_bus_periph", new CIdent(Instance.BusPeriphMacro, LlBusHeader, Instance.BusPeriphVal, CIntKind.U32)),
                    new CField("hal_periph_clk", new CIdent(Instance.PeriphClkMacro, HalHeader, Instance.PeriphClkVal, CIntKind.U64))
                ]);
            yield return new ResourceUse(
                Stm32H7Providers.Rcc,
                ospiClkCfg,
                [
                    new ResourceKey("clock", Instance.Name),
                    new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.BusPeriphVal:X}")
                ]);

            // 1b. Shared OCTOSPIM I/O manager AHB3 clock gate
            var ioMgrClkCfg = new CStruct(
                Stm32H7Providers.Rcc.ConfigType,
                [
                    new CField("bus_group", new CIdent(Instance.BusGroupMacro, VariantHeader, Instance.BusGroupVal, CIntKind.U32)),
                    new CField("ll_bus_periph", new CIdent(Instance.IoMgrBusPeriphMacro, LlBusHeader, Instance.IoMgrBusPeriphVal, CIntKind.U32)),
                    new CField("hal_periph_clk", new CInt(0UL, CIntKind.U64))
                ]);
            yield return new ResourceUse(
                Stm32H7Providers.Rcc,
                ioMgrClkCfg,
                [new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.IoMgrBusPeriphVal:X}")]);

            // 2. 6 Quad-SPI pins on OCTOSPIM Port 1 or Port 2 (VeryHigh speed, PushPull, NoPull)
            if (TryGetValidQuadPinPairs(out var pinPairs))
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

            // 3. NVIC OCTOSPI1_IRQn / OCTOSPI2_IRQn (only when Transport == Irq)
            if (Transport == TransportMode.Irq)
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
            new CField("reg_base", new CIdent(Instance.RegisterBaseMacro, HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
            new CField("xip_base", new CIdent(Instance.XipBaseMacro, HalHeader, Instance.XipBase, CIntKind.UIntPtr)),
            new CField("total_bytes", new CInt(Profile?.TotalBytes ?? 0u, CIntKind.U32)),
            new CField("erase_size", new CInt(Profile?.EraseSize ?? 0u, CIntKind.U32)),
            new CField("block_erase_size", new CInt(Profile?.BlockEraseSize ?? 0u, CIntKind.U32)),
            new CField("page_size", new CInt(Profile?.PageSize ?? 0u, CIntKind.U32)),
            new CField("expected_jedec_id", new CInt(Profile?.ExpectedJedecId ?? 0u, CIntKind.Hex32)),
            new CField("clock_prescaler", new CInt(BoundClock is null ? MinPrescaler : EffectiveClockPrescaler, CIntKind.U32)),
            new CField("io_port", new CInt(IoPort, CIntKind.U8)),
            new CField("mpu_region", MpuRegionIdent),
            new CField("device_size_pow2", new CInt(DeviceSizePow2, CIntKind.U8)),
            new CField("quad_read_cmd", new CInt(Profile?.QuadReadCmd ?? 0u, CIntKind.U8)),
            new CField("quad_read_dummy", new CInt(Profile?.QuadReadDummy ?? 0u, CIntKind.U8)),
            new CField("quad_prog_cmd", new CInt(Profile?.QuadProgCmd ?? 0u, CIntKind.U8)),
            new CField("sector_erase_cmd", new CInt(Profile?.SectorEraseCmd ?? 0u, CIntKind.U8)),
            new CField("block_erase_cmd", new CInt(Profile?.BlockEraseCmd ?? 0u, CIntKind.U8)),
            new CField("transport_mode", MapTransportIdent(Transport)),
            new CField("irqn", new CIdent(Instance.IrqMacro, HalHeader, unchecked((ulong)(long)Instance.InterruptNumber), CIntKind.I32)),
            new CField("sample_shift_half", new CBool(SampleShiftingHalfCycle)),
            new CField("allow_xip_execute", new CBool(AllowXipExecute)),
            new CField("volatile_qe_write", new CBool(Profile?.VolatileQeWrite ?? false))
        ]);

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);

        var clk = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
        uint fwOspiHz = plan.OspiKernelHz(Instance);
        if (fwOspiHz == 0u)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"OCTOSPI flash '{Name}' requires a non-zero firmware OSPI kernel clock, got 0 Hz.");
            return;
        }

        uint devOspiHz = clk.HasZeroDivider() ? fwOspiHz : clk.OspiKernelHz(Instance);
        if (devOspiHz != fwOspiHz)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"OCTOSPI flash '{Name}' expects OSPI kernel clock {devOspiHz} Hz, which conflicts with firmware OSPI clock {fwOspiHz} Hz compiled from the main board.");
        }
    }

    internal static void ValidateAlsoSupportClock(
        Stm32H7FirmwareClockContext fwClock,
        SourceRef source,
        ValidationContext ctx)
    {
        uint fwOspiHz = fwClock.Plan.OspiKerHz;
        if (fwOspiHz == 0u)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                "Firmware.AlsoSupport includes STM32H7_OSPI_FLASH, which requires a non-zero firmware OSPI kernel clock, got 0 Hz.");
        }
    }

    public override void Validate(ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(ctx);
        var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"OCTOSPI peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u || Instance.XipBase == 0u ||
            Instance.InstanceNumber is not (1u or 2u))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"OCTOSPI flash '{Name}' supports OCTOSPI1 (0x90000000 MPU R12) and OCTOSPI2 (0x70000000 MPU R13), got '{Instance.Name}'.");
        }

        ctx.Claim(new ResourceKey("octospi", Instance.Name), Source, Name, "OSCFG_RESOURCE_CONFLICT");

        // Transport & NVIC priority checks
        if (Transport is not (TransportMode.Poll or TransportMode.Irq))
        {
            ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                $"OCTOSPI flash '{Name}' supports Poll or Irq transport modes (got {Transport}).");
        }

        if (NvicPriority is < 8 or > 15)
        {
            ctx.Error(Source, "OSCFG_IRQ_CONFLICT",
                $"OCTOSPI flash '{Name}' nvicPriority ({NvicPriority}) must be within kernel-allowed range 8..15.");
        }

        // NOR profile geometry & command checks
        if (Profile is null)
        {
            ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                $"OCTOSPI flash '{Name}' requires a non-null QuadNorSpec Profile.");
        }
        else
        {
            if (!BitOperations.IsPow2(Profile.TotalBytes) ||
                Profile.TotalBytes < MinFlashSizeBytes ||
                Profile.TotalBytes > MaxFlashSizeBytes)
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"OCTOSPI flash '{Name}' profile.TotalBytes ({Profile.TotalBytes}) must be a power of two within [{MinFlashSizeBytes}, {MaxFlashSizeBytes}].");
            }

            if (Profile.EraseSize < 4096u || !BitOperations.IsPow2(Profile.EraseSize) ||
                (Profile.TotalBytes > 0u && Profile.TotalBytes % Profile.EraseSize != 0u))
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"OCTOSPI flash '{Name}' profile.EraseSize ({Profile.EraseSize}) must be a power of two >= 4096 dividing TotalBytes.");
            }

            if (Profile.PageSize == 0u || !BitOperations.IsPow2(Profile.PageSize) ||
                (Profile.EraseSize > 0u && Profile.PageSize > Profile.EraseSize))
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"OCTOSPI flash '{Name}' profile.PageSize ({Profile.PageSize}) must be a power of two <= EraseSize.");
            }

            if (Profile.BlockEraseSize != 0u &&
                (!BitOperations.IsPow2(Profile.BlockEraseSize) ||
                 Profile.BlockEraseSize < Profile.EraseSize ||
                 (Profile.TotalBytes > 0u && Profile.TotalBytes % Profile.BlockEraseSize != 0u)))
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"OCTOSPI flash '{Name}' profile.BlockEraseSize ({Profile.BlockEraseSize}) must be 0 or a power of two >= EraseSize dividing TotalBytes.");
            }

            if (Profile.ExpectedJedecId == 0u || (Profile.ExpectedJedecId & 0xFF000000u) != 0u)
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"OCTOSPI flash '{Name}' profile.ExpectedJedecId (0x{Profile.ExpectedJedecId:X8}) must be a non-zero 24-bit JEDEC ID.");
            }

            if (Profile.QuadReadCmd is not (0x6C or 0xEC))
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"OCTOSPI flash '{Name}' profile.QuadReadCmd (0x{Profile.QuadReadCmd:X2}) must be 0x6C (1-1-4 4B) or 0xEC (1-4-4 4B).");
            }

            if (Profile.QuadReadDummy > 31)
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"OCTOSPI flash '{Name}' profile.QuadReadDummy ({Profile.QuadReadDummy}) must be within 0..31.");
            }

            if (Profile.QuadProgCmd == 0u || Profile.SectorEraseCmd == 0u)
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"OCTOSPI flash '{Name}' profile.QuadProgCmd and SectorEraseCmd must be non-zero.");
            }

            if (Profile.MaxHz == 0u)
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                    $"OCTOSPI flash '{Name}' profile.MaxHz must be greater than 0.");
            }

            if (MaxHz == 0u)
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                    $"OCTOSPI flash '{Name}' maxHz must be greater than 0.");
            }
            else if (Profile.MaxHz > 0u && MaxHz > Profile.MaxHz)
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                    $"OCTOSPI flash '{Name}' requested maxHz ({MaxHz} Hz) exceeds profile '{Profile.Name}' ceiling ({Profile.MaxHz} Hz).");
            }
        }

        if (clockPlan.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"OCTOSPI flash '{Name}' cannot compute kernel clock because the clock plan contains a zero divider.");
        }
        else if (Profile is not null)
        {
            try
            {
                clockPlan.Validate();
                uint kerHz = clockPlan.OspiKernelHz(Instance);
                if (kerHz == 0u)
                {
                    ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                        $"OCTOSPI flash '{Name}' kernel clock is 0 Hz.");
                }
                else
                {
                    uint targetHz = EffectiveMaxHz;
                    uint prescaler = ComputedClockPrescalerRaw;
                    if (prescaler < MinPrescaler || prescaler > MaxPrescaler)
                    {
                        ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                            $"OCTOSPI flash '{Name}' clock prescaler ({prescaler}) lies outside valid hardware range [{MinPrescaler}..{MaxPrescaler}] for kernel clock {kerHz} Hz and target {targetHz} Hz.");
                    }
                    else
                    {
                        uint actualHz = kerHz / prescaler;
                        if (actualHz == 0u)
                        {
                            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                                $"OCTOSPI flash '{Name}' computed bus clock is 0 Hz.");
                        }
                        else if (targetHz > 0u && actualHz > targetHz)
                        {
                            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                                $"OCTOSPI flash '{Name}' actual clock ({actualHz} Hz = {kerHz} Hz / {prescaler}) exceeds target {targetHz} Hz.");
                        }
                        else if (actualHz > MaxSdrClockHz)
                        {
                            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                                $"OCTOSPI flash '{Name}' actual clock ({actualHz} Hz) exceeds {Part.LineProfile.LineName} SDR limit ({MaxSdrClockHz} Hz).");
                        }
                    }
                }
            }
            catch (InvalidDataException ex)
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", Stm32H7ClockPlan.StripOscfgPrefix(ex.Message));
            }
        }

        // Pin validation
        if (Ncs is null || Clk is null)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"OCTOSPI flash '{Name}' requires non-null Ncs and Clk pins.");
            return;
        }

        if (Data is null || Data.Count != 4 || Data.Any(static p => p is null))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"OCTOSPI flash '{Name}' requires exactly 4 non-null Quad-SPI Data pins (IO0..IO3), got {Data?.Count ?? 0}.");
            return;
        }

        var seenGpioLines = new HashSet<string>(StringComparer.Ordinal);
        if (TryGetValidQuadPinPairs(out var pinPairs))
        {
            foreach (var (pin, sig) in pinPairs)
            {
                if (!ReferenceEquals(pin.Part, Part))
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"OCTOSPI flash '{Name}' pin '{pin.Name}' ({sig}) belongs to '{pin.Part.Part}', expected '{Part.Part}'.");
                    continue;
                }

                if (!seenGpioLines.Add(pin.GpioName))
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"OCTOSPI flash '{Name}' reuses GPIO line '{pin.GpioName}' across multiple signals ({sig}).");
                }

                if (!pin.Signals.Contains(sig))
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"OCTOSPI flash '{Name}' pin '{pin.Name}' does not support signal '{sig}' on {Part.Part} ({Part.Package}).");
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

    private bool TryGetValidQuadPinPairs(out (ChipPin Pin, string Signal)[] pairs)
    {
        if (Ncs is null || Clk is null || Data is null || Data.Count != 4 ||
            Data[0] is null || Data[1] is null || Data[2] is null || Data[3] is null)
        {
            pairs = [];
            return false;
        }

        string prefix = IoPort == 2 ? "OCTOSPIM_P2" : "OCTOSPIM_P1";
        pairs =
        [
            (Ncs,     $"{prefix}_NCS"),
            (Clk,     $"{prefix}_CLK"),
            (Data[0], $"{prefix}_IO0"),
            (Data[1], $"{prefix}_IO1"),
            (Data[2], $"{prefix}_IO2"),
            (Data[3], $"{prefix}_IO3")
        ];
        return true;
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
        MtdFamily.Support(DriverRef, maxDevices, file, member);
}
