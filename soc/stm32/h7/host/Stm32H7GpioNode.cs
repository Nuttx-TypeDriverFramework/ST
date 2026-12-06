using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public sealed class Stm32H7GpioNode : GpioNodeBase
{
    private const string GpioDriverHeader = "<arch/chip/stm32h7_gpio_driver.h>";

    private static readonly CStruct GpioDriverConfigSchema = new(
        new CType("stm32h7_gpio_driver_config_t", GpioDriverHeader),
        [
            new CField("irq_priority", new CInt(10, CIntKind.U8)),
            new CField("irq_enabled", new CBool(false))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_gpio_driver",
        Compatible: "st,stm32h7-gpio-line",
        Header: GpioDriverHeader,
        ConfigSymbol: "STM32H7_GPIO_DRIVER",
        Family: GpioFamily.Ref,
        ConfigSchema: GpioDriverConfigSchema,
        SupportsPoll: true,
        SupportsIrq: true,
        SupportsDma: false,
        PrivStateType: new CType("stm32h7_gpio_priv_storage", GpioDriverHeader));

    public PartSelection Part { get; }
    public ChipPin Pin { get; }
    public PinSpeed Speed { get; }
    public byte IrqPriority { get; }

    public Stm32H7GpioNode(
        string name,
        PartSelection part,
        ChipPin pin,
        GpioDirection direction,
        GpioDrive drive = GpioDrive.PushPull,
        GpioPull pull = GpioPull.None,
        GpioLevel initialLevel = GpioLevel.Inactive,
        bool activeLow = false,
        bool enableIrq = false,
        uint debounceMs = 0,
        byte irqPriority = 10,
        PinSpeed speed = PinSpeed.Low,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(
            name: name,
            direction: direction,
            drive: drive,
            pull: pull,
            initialLevel: initialLevel,
            activeLow: activeLow,
            enableIrq: enableIrq,
            debounceMs: debounceMs,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember)
    {
        ArgumentNullException.ThrowIfNull(part);
        ArgumentNullException.ThrowIfNull(pin);

        Part = part;
        Pin = pin;
        Speed = speed;
        IrqPriority = irqPriority;
    }

    public override DriverRef Driver => DriverRef;

    public override InitLevel Level => InitLevel.SocInfra;

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            var pinMode = Direction switch
            {
                GpioDirection.Output when Drive == GpioDrive.OpenDrain => Stm32H7GpioPinMode.OutputOpenDrain,
                GpioDirection.Output => Stm32H7GpioPinMode.OutputPushPull,
                _ => Stm32H7GpioPinMode.Input
            };

            bool initialPhysHigh = Direction == GpioDirection.Output && InitialPhysicalHigh;
            PinPull pinPull = Pull switch
            {
                GpioPull.Up => PinPull.Up,
                GpioPull.Down => PinPull.Down,
                _ => PinPull.None
            };
            var pinSpec = Stm32H7Providers.BuildPinSpec(
                Pin,
                alternate: 0u,
                mode: pinMode,
                pull: pinPull,
                speed: Speed,
                initialHigh: initialPhysHigh);

            var claims = new List<ResourceKey>(EnableIrq ? 2 : 1)
            {
                new("pin", Pin.GpioName)
            };
            if (EnableIrq)
            {
                claims.Add(new ResourceKey("exti-line", $"EXTI{Pin.Line}"));
            }

            yield return new ResourceUse(
                Stm32H7Providers.Gpio,
                Stm32H7Providers.BuildGpioConfig([pinSpec]),
                claims);
        }
    }

    public override CValue HwConfig => new CStruct(
        Driver.ConfigType,
        [
            new CField("irq_priority", new CInt(EnableIrq ? IrqPriority : 0u, CIntKind.U8)),
            new CField("irq_enabled", new CBool(EnableIrq))
        ]);

    public override void Validate(ValidationContext ctx)
    {
        base.Validate(ctx);

        if (!ReferenceEquals(Pin.Part, Part))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"GPIO '{Name}' pin '{Pin.Name}' belongs to '{Pin.Part.Part}', expected '{Part.Part}'.");
        }

        if (Pin.PortIndex >= 11u || Pin.Line >= 16u)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"GPIO '{Name}' pin '{Pin.Name}' has invalid port index ({Pin.PortIndex}) or line ({Pin.Line}).");
        }

        if (!Enum.IsDefined(Speed))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"GPIO '{Name}' speed ({Speed}) is not a valid PinSpeed value.");
        }

        if (EnableIrq && IrqPriority is < 8 or > 15)
        {
            ctx.Error(Source, "OSCFG_IRQ_CONFLICT",
                $"GPIO '{Name}' ({Pin.GpioName}) EXTI NVIC priority ({IrqPriority}) must be within kernel-safe range 8..15.");
        }
    }
}

public static class Stm32H7Gpio
{
    public static Stm32H7GpioNode Output(
        string name,
        PartSelection chip,
        ChipPin pin,
        GpioDrive drive = GpioDrive.PushPull,
        GpioPull pull = GpioPull.None,
        bool activeLow = false,
        bool initialActive = false,
        PinSpeed speed = PinSpeed.Low,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            name: name,
            part: chip,
            pin: pin,
            direction: GpioDirection.Output,
            drive: drive,
            pull: pull,
            initialLevel: initialActive ? GpioLevel.Active : GpioLevel.Inactive,
            activeLow: activeLow,
            enableIrq: false,
            debounceMs: 0,
            irqPriority: 0,
            speed: speed,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);

    public static Stm32H7GpioNode OpenDrain(
        string name,
        PartSelection chip,
        ChipPin pin,
        GpioPull pull = GpioPull.None,
        bool activeLow = false,
        bool initialActive = false,
        PinSpeed speed = PinSpeed.Low,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        Output(
            name: name,
            chip: chip,
            pin: pin,
            drive: GpioDrive.OpenDrain,
            pull: pull,
            activeLow: activeLow,
            initialActive: initialActive,
            speed: speed,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);

    public static Stm32H7GpioNode Led(
        string name,
        PartSelection chip,
        ChipPin pin,
        bool activeLow = false,
        bool initialOn = false,
        PinSpeed speed = PinSpeed.Low,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        Output(
            name: name,
            chip: chip,
            pin: pin,
            drive: GpioDrive.PushPull,
            pull: GpioPull.None,
            activeLow: activeLow,
            initialActive: initialOn,
            speed: speed,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);

    public static Stm32H7GpioNode ResetPin(
        string name,
        PartSelection chip,
        ChipPin pin,
        bool activeLow = true,
        bool assertedInitially = false,
        GpioDrive drive = GpioDrive.PushPull,
        GpioPull pull = GpioPull.None,
        PinSpeed speed = PinSpeed.Low,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        Output(
            name: name,
            chip: chip,
            pin: pin,
            drive: drive,
            pull: pull,
            activeLow: activeLow,
            initialActive: assertedInitially,
            speed: speed,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);

    public static Stm32H7GpioNode Input(
        string name,
        PartSelection chip,
        ChipPin pin,
        bool activeLow = false,
        GpioPull pull = GpioPull.None,
        bool enableIrq = false,
        uint debounceMs = 0,
        byte irqPriority = 10,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            name: name,
            part: chip,
            pin: pin,
            direction: GpioDirection.Input,
            drive: GpioDrive.PushPull,
            pull: pull,
            initialLevel: GpioLevel.Inactive,
            activeLow: activeLow,
            enableIrq: enableIrq,
            debounceMs: debounceMs,
            irqPriority: irqPriority,
            speed: PinSpeed.Low,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);

    public static Stm32H7GpioNode Button(
        string name,
        PartSelection chip,
        ChipPin pin,
        bool activeLow = true,
        GpioPull pull = GpioPull.Up,
        bool enableIrq = true,
        uint debounceMs = 20,
        byte irqPriority = 10,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        Input(
            name: name,
            chip: chip,
            pin: pin,
            activeLow: activeLow,
            pull: pull,
            enableIrq: enableIrq,
            debounceMs: debounceMs,
            irqPriority: irqPriority,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        GpioFamily.Support(Stm32H7GpioNode.DriverRef, maxDevices, file, member);
}
