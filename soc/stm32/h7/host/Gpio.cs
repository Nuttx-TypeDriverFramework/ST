using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public sealed record Gpio : GpioNodeBase
{
    public const byte DefaultIrqPriority = 10;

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

    public Gpio(
        string name,
        PinSignal<ChipPin> pin,
        GpioMode mode,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, null, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(mode);
        Pin = pin;
        Mode = mode;
    }

    public PinSignal<ChipPin> Pin { get; init; }
    public GpioMode Mode { get; init; }
    public PinSpeed Speed { get; init; } = PinSpeed.Low;
    public byte? IrqPriority { get; init; }

    private PartSelection? BoundPart { get; init; }
    public PartSelection? Part => BoundPart ?? Pin.Pin?.Part;

    public byte EffectiveIrqPriority => EnableIrq ? (IrqPriority ?? DefaultIrqPriority) : (byte)0;

    public override DriverRef Driver => DriverRef;
    public override InitLevel Level => InitLevel.SocInfra;

    public override GpioDirection Direction =>
        Mode is GpioMode.OutputMode ? GpioDirection.Output : GpioDirection.Input;

    public override GpioDrive Drive =>
        Mode is GpioMode.OutputMode o ? o.Drive : GpioDrive.PushPull;

    public override GpioPull Pull => Mode switch
    {
        GpioMode.OutputMode o => o.Pull,
        GpioMode.InputMode i => i.Pull,
        _ => GpioPull.None
    };

    public override GpioLevel InitialLevel =>
        Mode is GpioMode.OutputMode { InitialActive: true } ? GpioLevel.Active : GpioLevel.Inactive;

    public override bool ActiveLow => Pin.IsActiveLow;
    public override bool EnableIrq => Mode is GpioMode.InputMode { Irq: not null };
    public override uint DebounceMs => Mode is GpioMode.InputMode { Irq: { } irq } ? irq.DebounceMs : 0u;

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        var clone = (Gpio)base.Bind(ctx);
        if (ctx.IsRemapOnly)
            return clone;

        var part = Stm32H7BindHelpers.BindPart(ctx, Source, Name);
        return clone with { BoundPart = part };
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            if (Pin.Pin is not { } pin)
                yield break;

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
            var pinSpec = new CInt(
                Stm32H7PinSpec.Pack(
                    pin,
                    af: 0u,
                    mode: pinMode,
                    pull: pinPull,
                    speed: Speed,
                    initialHigh: initialPhysHigh,
                    exti: EnableIrq),
                CIntKind.Hex32);

            var claims = new List<ResourceKey>(EnableIrq ? 2 : 1)
            {
                new("pin", pin.GpioName)
            };
            if (EnableIrq)
            {
                claims.Add(new ResourceKey("exti-line", $"EXTI{pin.Line}"));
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
            new CField("irq_priority", new CInt(EffectiveIrqPriority, CIntKind.U8)),
            new CField("irq_enabled", new CBool(EnableIrq))
        ]);

    public override void Validate(ValidationContext ctx)
    {
        base.Validate(ctx);

        if (Mode is null)
        {
            ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                $"GPIO '{Name}' requires a non-null GpioMode.");
        }

        if (!EnableIrq && IrqPriority is not null)
        {
            ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                $"GPIO '{Name}' cannot specify IrqPriority when IRQ is not enabled.");
        }

        if (Pin.Pin is not { } pin)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"GPIO '{Name}' requires a valid non-null pin signal.");
            return;
        }

        var expectedPart = BoundPart ?? pin.Part;
        if (!ReferenceEquals(pin.Part, expectedPart))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"GPIO '{Name}' pin '{pin.Name}' belongs to '{pin.Part.Part}', expected '{expectedPart.Part}'.");
        }

        if (pin.PortIndex >= 11u || pin.Line >= 16u)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"GPIO '{Name}' pin '{pin.Name}' has invalid port index ({pin.PortIndex}) or line ({pin.Line}).");
        }

        if (!Enum.IsDefined(Speed))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"GPIO '{Name}' speed ({Speed}) is not a valid PinSpeed value.");
        }

        if (EnableIrq)
        {
            Stm32H7Providers.ValidateNvicPriority(ctx, Source, $"GPIO '{Name}' ({pin.GpioName}) EXTI NVIC priority", EffectiveIrqPriority);
        }
    }

    public static Gpio Led(
        string name,
        PinSignal<ChipPin> pin,
        bool initialOn = false,
        PinSpeed speed = PinSpeed.Low,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(name, pin, GpioMode.Output(initialActive: initialOn), callerFile, callerMember)
        {
            Speed = speed
        };

    public static Gpio Button(
        string name,
        PinSignal<ChipPin> pin,
        GpioPull pull = GpioPull.Up,
        uint debounceMs = 20,
        byte? irqPriority = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(name, pin, GpioMode.Input(pull: pull, irq: new GpioIrq(debounceMs)), callerFile, callerMember)
        {
            IrqPriority = irqPriority
        };

    public static Gpio Reset(
        string name,
        PinSignal<ChipPin> pin,
        bool assertedInitially = false,
        GpioDrive drive = GpioDrive.PushPull,
        GpioPull pull = GpioPull.None,
        PinSpeed speed = PinSpeed.Low,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            name,
            pin,
            drive == GpioDrive.OpenDrain
                ? GpioMode.OpenDrain(initialActive: assertedInitially, pull: pull)
                : GpioMode.Output(initialActive: assertedInitially, pull: pull),
            callerFile,
            callerMember)
        {
            Speed = speed
        };

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        GpioFamily.Support(DriverRef, maxDevices, file, member);
}
