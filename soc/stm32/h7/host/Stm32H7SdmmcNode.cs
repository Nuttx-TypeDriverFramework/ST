using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public sealed class Stm32H7SdmmcNode : SdmmcSlotNodeBase, IStm32H7ClockConsumer
{
    public const uint MaxSdmmcKernelHz = 200_000_000u;
    public const uint IdentCeilingHz = 400_000u;
    public const uint MaxClkDiv = 0x3FFu;

    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string SdmmcHeader = "<arch/chip/stm32h7_sdmmc.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private readonly string? bounceMemoryDomain;

    private static readonly CStruct SdmmcDriverConfigSchema = new(
        new CType("stm32h7_sdmmc_driver_config_t", SdmmcHeader),
        [
            new CField("instance", new CIdent("SDMMC2_BASE", HalHeader, 0x48022400UL, CIntKind.UIntPtr)),
            new CField("instance_number", new CInt(2, CIntKind.U32)),
            new CField("idma_master_id", new CInt(PartSelection.Sdmmc2IdmaMasterId, CIntKind.U8)),
            new CField("bus_width", MapBusWidth(SdmmcBusWidth.Width4Bit)),
            new CField("media_policy", MapMediaPolicy(SdmmcMediaPolicy.SdOnly)),
            new CField("irq_priority", new CInt(8, CIntKind.U8)),
            new CField("removable", new CBool(true)),
            new CField("cd_active_low", new CBool(true)),
            new CField("wp_active_low", new CBool(false)),
            new CField("cd_pin", new CInt(Stm32H7PinSpec.None, CIntKind.Hex32)),
            new CField("wp_pin", new CInt(Stm32H7PinSpec.None, CIntKind.Hex32))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_sdmmc_driver",
        Compatible: "st,stm32h7-sdmmc",
        Header: SdmmcHeader,
        ConfigSymbol: "STM32H7_SDMMC",
        Family: BlockFamily.Ref,
        ConfigSchema: SdmmcDriverConfigSchema,
        SupportsPoll: true,
        SupportsIrq: true,
        SupportsDma: true,
        SupportedMasterMask: (1UL << (int)PartSelection.Sdmmc1IdmaMasterId) | (1UL << (int)PartSelection.Sdmmc2IdmaMasterId),
        PrivStateType: new CType("stm32h7_sdmmc_priv_storage", SdmmcHeader));

    public PartSelection Part { get; }
    public Stm32H7ClockPlanAdapter Clock { get; }
    public SDMMCPeripheral Instance { get; }
    public ChipPin Ck { get; }
    public ChipPin Cmd { get; }
    public ChipPin D0 { get; }
    public ChipPin? D1 { get; }
    public ChipPin? D2 { get; }
    public ChipPin? D3 { get; }
    public ChipPin? D4 { get; }
    public ChipPin? D5 { get; }
    public ChipPin? D6 { get; }
    public ChipPin? D7 { get; }
    public ChipPin? Cd { get; }
    public bool CdActiveLow { get; }
    public ChipPin? Wp { get; }
    public bool WpActiveLow { get; }
    public PinPull BusPull { get; }
    public PinSpeed PinSpeed { get; }
    public byte IrqPriority { get; }

    public Stm32H7SdmmcNode(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clockPlan,
        SDMMCPeripheral instance,
        ChipPin ck,
        ChipPin cmd,
        ChipPin d0,
        ChipPin? d1 = null,
        ChipPin? d2 = null,
        ChipPin? d3 = null,
        ChipPin? d4 = null,
        ChipPin? d5 = null,
        ChipPin? d6 = null,
        ChipPin? d7 = null,
        uint maxHz = MaxSd3v3HighSpeedHz,
        SdmmcBusWidth busWidth = SdmmcBusWidth.Width4Bit,
        SdmmcMediaPolicy media = SdmmcMediaPolicy.Auto,
        bool removable = true,
        ChipPin? cd = null,
        bool cdActiveLow = true,
        ChipPin? wp = null,
        bool wpActiveLow = false,
        TransportMode transport = TransportMode.Dma,
        uint? bounceSectors = null,
        string? bounceMemoryDomain = null,
        string? vfsPath = null,
        PinPull busPull = PinPull.Up,
        PinSpeed pinSpeed = PinSpeed.VeryHigh,
        byte irqPriority = 8,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(
            name,
            maxHz,
            busWidth,
            media,
            removable,
            supports1v8Signaling: false,
            transport,
            bounceSectors,
            vfsPath,
            source,
            callerFile,
            callerMember)
    {
        ArgumentNullException.ThrowIfNull(part);
        ArgumentNullException.ThrowIfNull(clockPlan);
        ArgumentNullException.ThrowIfNull(instance);
        ArgumentNullException.ThrowIfNull(ck);
        ArgumentNullException.ThrowIfNull(cmd);
        ArgumentNullException.ThrowIfNull(d0);

        Part = part;
        Clock = clockPlan;
        Instance = instance;
        Ck = ck;
        Cmd = cmd;
        D0 = d0;
        D1 = d1;
        D2 = d2;
        D3 = d3;
        D4 = d4;
        D5 = d5;
        D6 = d6;
        D7 = d7;
        Cd = cd;
        CdActiveLow = cdActiveLow;
        Wp = wp;
        WpActiveLow = wpActiveLow;
        BusPull = busPull;
        PinSpeed = pinSpeed;
        IrqPriority = irqPriority;
        this.bounceMemoryDomain = bounceMemoryDomain;
    }

    protected override IChip Chip => Part;
    protected override string? BounceMemoryDomain => bounceMemoryDomain;
    protected override uint? IdmaMasterId => Instance.IdmaMasterId > 0u ? Instance.IdmaMasterId : null;
    public override DriverRef Driver => DriverRef;

    public override IEnumerable<ResourceUse> Resources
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
                    new ResourceKey("clock", Instance.Name),
                    new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.BusPeriphVal:X}")
                ]);

            var pins = new List<CValue>(12)
            {
                BuildCkPinSpec(),
                BuildBusPinSpec(Cmd, Instance.Name + "_CMD"),
                BuildBusPinSpec(D0, Instance.Name + "_D0")
            };
            var pinKeys = new List<ResourceKey>(12)
            {
                new("pin", Ck.GpioName),
                new("pin", Cmd.GpioName),
                new("pin", D0.GpioName)
            };

            void AddBusPin(ChipPin? pin, string suffix)
            {
                if (pin is null)
                    return;
                pins.Add(BuildBusPinSpec(pin, Instance.Name + suffix));
                pinKeys.Add(new ResourceKey("pin", pin.GpioName));
            }

            if (BusWidth is SdmmcBusWidth.Width4Bit or SdmmcBusWidth.Width8Bit)
            {
                AddBusPin(D1, "_D1");
                AddBusPin(D2, "_D2");
                AddBusPin(D3, "_D3");
            }

            if (BusWidth == SdmmcBusWidth.Width8Bit)
            {
                AddBusPin(D4, "_D4");
                AddBusPin(D5, "_D5");
                AddBusPin(D6, "_D6");
                AddBusPin(D7, "_D7");
            }

            if (Cd is { } cdPin)
            {
                pins.Add(BuildDetectPinSpec(cdPin, CdActiveLow));
                pinKeys.Add(new ResourceKey("pin", cdPin.GpioName));
                if (Removable)
                {
                    pinKeys.Add(new ResourceKey("exti-line", $"EXTI{cdPin.Line}"));
                }
            }

            if (Wp is { } wpPin)
            {
                pins.Add(BuildDetectPinSpec(wpPin, WpActiveLow));
                pinKeys.Add(new ResourceKey("pin", wpPin.GpioName));
            }

            var pinCfg = Stm32H7Providers.BuildGpioConfig(pins);
            yield return new ResourceUse(Stm32H7Providers.Gpio, pinCfg, pinKeys);

            if (Transport != TransportMode.Poll)
            {
                var irqCfg = new CStruct(
                    Stm32H7Providers.Irq.ConfigType,
                    [
                        new CField("irqn", new CIdent(Instance.Name + "_IRQn", HalHeader, unchecked((ulong)(long)Instance.InterruptNumber), CIntKind.I32)),
                        new CField("priority", new CInt(IrqPriority, CIntKind.U8))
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
            new CField("instance", new CIdent(Instance.InstanceMacro + "_BASE", HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
            new CField("instance_number", new CInt(Instance.InstanceNumber, CIntKind.U32)),
            new CField("idma_master_id", new CInt(Instance.IdmaMasterId, CIntKind.U8)),
            new CField("bus_width", MapBusWidth(BusWidth)),
            new CField("media_policy", MapMediaPolicy(Media)),
            new CField("irq_priority", new CInt(IrqPriority, CIntKind.U8)),
            new CField("removable", new CBool(Removable)),
            new CField("cd_active_low", new CBool(CdActiveLow)),
            new CField("wp_active_low", new CBool(WpActiveLow)),
            new CField("cd_pin", Cd is { } cdPin ? BuildDetectPinSpec(cdPin, CdActiveLow) : new CInt(Stm32H7PinSpec.None, CIntKind.Hex32)),
            new CField("wp_pin", Wp is { } wpPin ? BuildDetectPinSpec(wpPin, WpActiveLow) : new CInt(Stm32H7PinSpec.None, CIntKind.Hex32))
        ]);

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);

        uint fwSdmmcHz = plan.SdmmcKernelHz(Instance);
        if (fwSdmmcHz == 0u)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"SDMMC '{Name}' ({Instance.Name}) requires an enabled firmware SDMMC kernel clock (SdmmcSource = Pll1Q or Pll2R), got 0 Hz.");
            return;
        }
        uint devSdmmcHz = Clock.HasZeroDivider() ? fwSdmmcHz : Clock.Plan.SdmmcKernelHz(Instance);
        if (devSdmmcHz != fwSdmmcHz)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"SDMMC '{Name}' ({Instance.Name}) expects kernel clock {devSdmmcHz} Hz, which conflicts with firmware SDMMC clock {fwSdmmcHz} Hz compiled from the main board.");
        }
    }

    internal static void ValidateAlsoSupportClock(
        Stm32H7FirmwareClockContext fwClock,
        SourceRef source,
        ValidationContext ctx)
    {
        uint fwSdmmcHz = fwClock.Plan.SdmmcKerHz;
        if (fwSdmmcHz == 0u)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                "Firmware.AlsoSupport includes STM32H7_SDMMC, which requires an enabled firmware SDMMC kernel clock (SdmmcSource = Pll1Q or Pll2R), got 0 Hz.");
        }
    }

    public override void Validate(ValidationContext ctx)
    {
        base.Validate(ctx);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"SDMMC peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u || Instance.IdmaMasterId == 0u)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"SDMMC peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        switch (BusWidth)
        {
            case SdmmcBusWidth.Width1Bit:
                if (D1 is not null || D2 is not null || D3 is not null ||
                    D4 is not null || D5 is not null || D6 is not null || D7 is not null)
                {
                    ctx.Error(Source, "OSCFG_TOPOLOGY",
                        $"SDMMC slot '{Name}' is configured as 1-bit and must not specify D1..D7 pins.");
                }
                break;

            case SdmmcBusWidth.Width4Bit:
                if (D1 is null || D2 is null || D3 is null)
                {
                    ctx.Error(Source, "OSCFG_TOPOLOGY",
                        $"SDMMC slot '{Name}' is configured as 4-bit and requires D1, D2, and D3 pins.");
                }
                if (D4 is not null || D5 is not null || D6 is not null || D7 is not null)
                {
                    ctx.Error(Source, "OSCFG_TOPOLOGY",
                        $"SDMMC slot '{Name}' is configured as 4-bit and must not specify D4..D7 pins.");
                }
                break;

            case SdmmcBusWidth.Width8Bit:
                if (D1 is null || D2 is null || D3 is null ||
                    D4 is null || D5 is null || D6 is null || D7 is null)
                {
                    ctx.Error(Source, "OSCFG_TOPOLOGY",
                        $"SDMMC slot '{Name}' is configured as 8-bit and requires all D0..D7 pins.");
                }
                break;
        }

        var seenGpioLines = new HashSet<string>(StringComparer.Ordinal);
        void CheckDistinctAndPart(ChipPin pin, string role)
        {
            if (!ReferenceEquals(pin.Part, Part))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"Pin '{pin.Name}' ({role}) belongs to '{pin.Part.Part}', expected '{Part.Part}'.");
            }
            if (!seenGpioLines.Add(pin.GpioName))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"SDMMC slot '{Name}' reuses GPIO line '{pin.GpioName}' across multiple signals ({role}).");
            }
        }

        void ValidateAfBusPin(ChipPin? pin, string suffix)
        {
            if (pin is null)
                return;

            string sig = Instance.Name + suffix;
            CheckDistinctAndPart(pin, sig);

            if (pin.IsAnalogSwitchPad)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"SDMMC slot '{Name}' high-speed signal '{sig}' cannot use analog-switch pad '{pin.Name}'; use direct digital pad '{pin.GpioName}'.");
                return;
            }

            if (!ReferenceEquals(pin.Part, Part))
                return;

            if (!pin.Signals.Contains(sig))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"Pin '{pin.Name}' does not support signal '{sig}' on {Part.Part} ({Part.Package}).");
                return;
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

        ValidateAfBusPin(Ck, "_CK");
        ValidateAfBusPin(Cmd, "_CMD");
        ValidateAfBusPin(D0, "_D0");
        if (BusWidth is SdmmcBusWidth.Width4Bit or SdmmcBusWidth.Width8Bit)
        {
            ValidateAfBusPin(D1, "_D1");
            ValidateAfBusPin(D2, "_D2");
            ValidateAfBusPin(D3, "_D3");
        }
        if (BusWidth == SdmmcBusWidth.Width8Bit)
        {
            ValidateAfBusPin(D4, "_D4");
            ValidateAfBusPin(D5, "_D5");
            ValidateAfBusPin(D6, "_D6");
            ValidateAfBusPin(D7, "_D7");
        }

        if (Cd is { } cdPin)
        {
            CheckDistinctAndPart(cdPin, "CD");
            if (cdPin.IsAnalogSwitchPad)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"SDMMC slot '{Name}' card-detect pin cannot use analog-switch pad '{cdPin.Name}'; use '{cdPin.GpioName}'.");
            }
        }

        if (Wp is { } wpPin)
        {
            CheckDistinctAndPart(wpPin, "WP");
            if (wpPin.IsAnalogSwitchPad)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"SDMMC slot '{Name}' write-protect pin cannot use analog-switch pad '{wpPin.Name}'; use '{wpPin.GpioName}'.");
            }
        }

        if (!Enum.IsDefined(BusPull) || !Enum.IsDefined(PinSpeed))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"SDMMC slot '{Name}' has an invalid GPIO electrical configuration.");
        }

        if (IrqPriority is < 8 or > 15)
        {
            ctx.Error(Source, "OSCFG_IRQ_CONFLICT",
                $"SDMMC slot '{Name}' ({Instance.Name}) NVIC priority ({IrqPriority}) must be within kernel-safe range 8..15.");
        }

        if (Clock.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"SDMMC slot '{Name}' cannot compute kernel frequency because the clock plan contains a zero divider.");
        }
        else
        {
            try
            {
                Clock.Plan.Validate();
                uint kernelHz = Clock.Plan.SdmmcKernelHz(Instance);
                if (kernelHz == 0u)
                {
                    ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                        $"SDMMC slot '{Name}' ({Instance.Name}) kernel clock is 0 Hz; configure ClockPlan.SdmmcSource = SdmmcClockSource.Pll1Q or Pll2R.");
                }
                else if (kernelHz > MaxSdmmcKernelHz)
                {
                    ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                        $"SDMMC slot '{Name}' ({Instance.Name}) kernel clock ({kernelHz} Hz) exceeds DS13313 limit ({MaxSdmmcKernelHz} Hz).");
                }
                else
                {
                    uint minDividedHz = (uint)(((ulong)kernelHz + (2UL * MaxClkDiv) - 1UL) / (2UL * MaxClkDiv));
                    if (minDividedHz > IdentCeilingHz)
                    {
                        ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                            $"SDMMC slot '{Name}' ({Instance.Name}) kernel clock ({kernelHz} Hz) cannot divide down to <= {IdentCeilingHz} Hz identification clock (minimum reachable is {minDividedHz} Hz).");
                    }
                    else if (MaxHz > 0u && MaxHz < minDividedHz)
                    {
                        ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                            $"SDMMC slot '{Name}' MaxHz ({MaxHz} Hz) is below minimum reachable SDMMC_CK ({minDividedHz} Hz) at kernel clock {kernelHz} Hz.");
                    }
                }
            }
            catch (InvalidDataException ex)
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", Stm32H7ClockPlanAdapter.StripOscfgPrefix(ex.Message));
            }
        }
    }

    private CInt BuildCkPinSpec()
    {
        uint af = TryLookupAf(Ck, Instance.Name + "_CK");
        return Stm32H7Providers.BuildPinSpec(
            Ck,
            alternate: af,
            mode: Stm32H7GpioPinMode.AlternatePushPull,
            pull: PinPull.None,
            speed: PinSpeed);
    }

    private CInt BuildBusPinSpec(ChipPin pin, string signal)
    {
        uint af = TryLookupAf(pin, signal);
        return Stm32H7Providers.BuildPinSpec(
            pin,
            alternate: af,
            mode: Stm32H7GpioPinMode.AlternatePushPull,
            pull: BusPull,
            speed: PinSpeed);
    }

    private static CInt BuildDetectPinSpec(ChipPin pin, bool activeLow) =>
        Stm32H7Providers.BuildPinSpec(
            pin,
            alternate: 0u,
            mode: Stm32H7GpioPinMode.Input,
            pull: activeLow ? PinPull.Up : PinPull.Down,
            speed: PinSpeed.Low);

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
}

public static class Stm32H7Sdmmc
{
    public static Stm32H7SdmmcNode Create1Bit(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clockPlan,
        SDMMCPeripheral instance,
        ChipPin ck,
        ChipPin cmd,
        ChipPin d0,
        uint maxHz = SdmmcSlotNodeBase.MaxSd3v3HighSpeedHz,
        SdmmcMediaPolicy media = SdmmcMediaPolicy.Auto,
        bool removable = true,
        ChipPin? cd = null,
        bool cdActiveLow = true,
        ChipPin? wp = null,
        bool wpActiveLow = false,
        TransportMode transport = TransportMode.Dma,
        uint? bounceSectors = null,
        string? bounceMemoryDomain = null,
        string? vfsPath = null,
        PinPull busPull = PinPull.Up,
        PinSpeed pinSpeed = PinSpeed.VeryHigh,
        byte irqPriority = 8,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            name: name,
            part: part,
            clockPlan: clockPlan,
            instance: instance,
            ck: ck,
            cmd: cmd,
            d0: d0,
            maxHz: maxHz,
            busWidth: SdmmcBusWidth.Width1Bit,
            media: media,
            removable: removable,
            cd: cd,
            cdActiveLow: cdActiveLow,
            wp: wp,
            wpActiveLow: wpActiveLow,
            transport: transport,
            bounceSectors: bounceSectors,
            bounceMemoryDomain: bounceMemoryDomain,
            vfsPath: vfsPath,
            busPull: busPull,
            pinSpeed: pinSpeed,
            irqPriority: irqPriority,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);

    public static Stm32H7SdmmcNode Create4Bit(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clockPlan,
        SDMMCPeripheral instance,
        ChipPin ck,
        ChipPin cmd,
        ChipPin d0,
        ChipPin d1,
        ChipPin d2,
        ChipPin d3,
        uint maxHz = SdmmcSlotNodeBase.MaxSd3v3HighSpeedHz,
        SdmmcMediaPolicy media = SdmmcMediaPolicy.Auto,
        bool removable = true,
        ChipPin? cd = null,
        bool cdActiveLow = true,
        ChipPin? wp = null,
        bool wpActiveLow = false,
        TransportMode transport = TransportMode.Dma,
        uint? bounceSectors = null,
        string? bounceMemoryDomain = null,
        string? vfsPath = null,
        PinPull busPull = PinPull.Up,
        PinSpeed pinSpeed = PinSpeed.VeryHigh,
        byte irqPriority = 8,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
    {
        ArgumentNullException.ThrowIfNull(d1);
        ArgumentNullException.ThrowIfNull(d2);
        ArgumentNullException.ThrowIfNull(d3);

        return new(
            name: name,
            part: part,
            clockPlan: clockPlan,
            instance: instance,
            ck: ck,
            cmd: cmd,
            d0: d0,
            d1: d1,
            d2: d2,
            d3: d3,
            maxHz: maxHz,
            busWidth: SdmmcBusWidth.Width4Bit,
            media: media,
            removable: removable,
            cd: cd,
            cdActiveLow: cdActiveLow,
            wp: wp,
            wpActiveLow: wpActiveLow,
            transport: transport,
            bounceSectors: bounceSectors,
            bounceMemoryDomain: bounceMemoryDomain,
            vfsPath: vfsPath,
            busPull: busPull,
            pinSpeed: pinSpeed,
            irqPriority: irqPriority,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);
    }

    public static Stm32H7SdmmcNode Create8Bit(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clockPlan,
        SDMMCPeripheral instance,
        ChipPin ck,
        ChipPin cmd,
        ChipPin d0,
        ChipPin d1,
        ChipPin d2,
        ChipPin d3,
        ChipPin d4,
        ChipPin d5,
        ChipPin d6,
        ChipPin d7,
        uint maxHz = SdmmcSlotNodeBase.MaxEmmc3v3HighSpeedHz,
        SdmmcMediaPolicy media = SdmmcMediaPolicy.EmmcOnly,
        bool removable = false,
        ChipPin? cd = null,
        bool cdActiveLow = true,
        ChipPin? wp = null,
        bool wpActiveLow = false,
        TransportMode transport = TransportMode.Dma,
        uint? bounceSectors = null,
        string? bounceMemoryDomain = null,
        string? vfsPath = null,
        PinPull busPull = PinPull.Up,
        PinSpeed pinSpeed = PinSpeed.VeryHigh,
        byte irqPriority = 8,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
    {
        ArgumentNullException.ThrowIfNull(d1);
        ArgumentNullException.ThrowIfNull(d2);
        ArgumentNullException.ThrowIfNull(d3);
        ArgumentNullException.ThrowIfNull(d4);
        ArgumentNullException.ThrowIfNull(d5);
        ArgumentNullException.ThrowIfNull(d6);
        ArgumentNullException.ThrowIfNull(d7);

        return new(
            name: name,
            part: part,
            clockPlan: clockPlan,
            instance: instance,
            ck: ck,
            cmd: cmd,
            d0: d0,
            d1: d1,
            d2: d2,
            d3: d3,
            d4: d4,
            d5: d5,
            d6: d6,
            d7: d7,
            maxHz: maxHz,
            busWidth: SdmmcBusWidth.Width8Bit,
            media: media,
            removable: removable,
            cd: cd,
            cdActiveLow: cdActiveLow,
            wp: wp,
            wpActiveLow: wpActiveLow,
            transport: transport,
            bounceSectors: bounceSectors,
            bounceMemoryDomain: bounceMemoryDomain,
            vfsPath: vfsPath,
            busPull: busPull,
            pinSpeed: pinSpeed,
            irqPriority: irqPriority,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);
    }

    public static DriverSupport Support(
        uint maxDevices = 1,
        TransportMode transport = TransportMode.Dma,
        uint? bounceSectors = null,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        SdmmcSlotNodeBase.Support(
            Stm32H7SdmmcNode.DriverRef,
            maxDevices,
            transport,
            bounceSectors,
            file,
            member);
}
