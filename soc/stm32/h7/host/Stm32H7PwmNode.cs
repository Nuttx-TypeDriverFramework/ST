using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public sealed class Stm32H7PwmNode : PwmChannelNodeBase
{
    private const string PwmHeader = "<arch/chip/stm32h7_pwm.h>";

    private static readonly CStruct PwmDriverConfigSchema = new(
        new CType("stm32h7_pwm_driver_config_t", PwmHeader),
        [
            new CField("channel", new CInt(1, CIntKind.U8))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_pwm_driver",
        Compatible: "st,stm32h7-pwm",
        Header: PwmHeader,
        ConfigSymbol: "STM32H7_PWM",
        Family: PwmFamily.Ref,
        ConfigSchema: PwmDriverConfigSchema,
        SupportsPoll: true,
        SupportsIrq: false,
        SupportsDma: false,
        PrivStateType: new CType("stm32h7_pwm_priv_storage", PwmHeader));

    public Stm32H7TimNode ParentTim { get; }
    public TimChannel Channel { get; }
    public ChipPin Pin { get; }
    public PinSpeed Speed { get; }

    public string ChannelSignal => $"{ParentTim.Instance.Name}_CH{(byte)Channel}";

    public Stm32H7PwmNode(
        string name,
        Stm32H7TimNode parent,
        TimChannel channel,
        ChipPin pin,
        PwmPolarity polarity = PwmPolarity.ActiveHigh,
        PwmIdleLevel idleLevel = PwmIdleLevel.Low,
        uint initialDutyPpm = 0,
        PinSpeed speed = PinSpeed.High,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(
            name: name,
            parent: parent ?? throw new ArgumentNullException(nameof(parent)),
            initialPeriodNs: parent.InitialPeriodNs,
            initialDutyPpm: initialDutyPpm,
            polarity: polarity,
            idleLevel: idleLevel,
            periodPolicy: parent.PeriodPolicy,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember)
    {
        ArgumentNullException.ThrowIfNull(pin);

        ParentTim = parent;
        Channel = channel;
        Pin = pin;
        Speed = speed;
    }

    public override DriverRef Driver => DriverRef;

    public override InitLevel Level => InitLevel.Bus;

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            uint af = TryLookupAf(Pin, ChannelSignal);
            var pinSpec = Stm32H7Providers.BuildPinSpec(
                Pin,
                alternate: af,
                mode: Stm32H7GpioPinMode.AlternatePushPull,
                pull: PinPull.None,
                speed: Speed,
                initialHigh: IdleLevel == PwmIdleLevel.High);

            yield return new ResourceUse(
                Stm32H7Providers.Gpio,
                Stm32H7Providers.BuildGpioConfig([pinSpec]),
                [new ResourceKey("pin", Pin.GpioName)]);
        }
    }

    public override CValue HwConfig => new CStruct(
        Driver.ConfigType,
        [
            new CField("channel", new CInt((byte)Channel, CIntKind.U8))
        ]);

    public override void Validate(ValidationContext ctx)
    {
        base.Validate(ctx);

        var tim = ParentTim.Instance;

        if (tim.MaxChannels == 0)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"PWM '{Name}' cannot attach to basic timer '{tim.Name}' (has 0 capture/compare channels; use Stm32H7Tim.CreateTrigger for TRGO only).");
            return;
        }

        if (ParentTim.TrgoUpdate)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"PWM '{Name}' cannot attach to TRGO-only trigger timer '{ParentTim.Name}' ({tim.Name}).");
            return;
        }

        if (!Enum.IsDefined(Channel) || (byte)Channel < 1 || (byte)Channel > tim.MaxChannels)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"PWM '{Name}' channel CH{(byte)Channel} exceeds '{tim.Name}' supported channel range (CH1..CH{tim.MaxChannels}).");
        }
        else
        {
            ctx.Claim(
                new ResourceKey("tim-channel", $"{tim.Name}.CH{(byte)Channel}"),
                Source,
                Name,
                "OSCFG_RESOURCE_CONFLICT");
        }

        if (ParentTim.PeriodPolicy == PwmPeriodPolicy.Mutable)
        {
            ctx.Claim(
                new ResourceKey("tim-mutable-exclusive", tim.Name),
                Source,
                Name,
                "OSCFG_RESOURCE_CONFLICT");
        }

        if (!Enum.IsDefined(Speed))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"PWM '{Name}' speed ({Speed}) is not a valid PinSpeed value.");
        }

        if (!ReferenceEquals(Pin.Part, ParentTim.Part))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"PWM '{Name}' pin '{Pin.Name}' belongs to '{Pin.Part.Part}', expected '{ParentTim.Part.Part}'.");
            return;
        }

        if (!Pin.Signals.Contains(ChannelSignal))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"PWM '{Name}' pin '{Pin.Name}' does not support signal '{ChannelSignal}' on {ParentTim.Part.Part} ({ParentTim.Part.Package}).");
            return;
        }

        try
        {
            _ = Pin.AlternateFunction(ChannelSignal);
        }
        catch (InvalidDataException ex)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT", Stm32H7ClockPlanAdapter.StripOscfgPrefix(ex.Message));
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
}

public static class Stm32H7Pwm
{
    public static Stm32H7PwmNode Create(
        string name,
        Stm32H7TimNode parent,
        TimChannel channel,
        ChipPin pin,
        PwmPolarity polarity = PwmPolarity.ActiveHigh,
        PwmIdleLevel idleLevel = PwmIdleLevel.Low,
        uint initialDutyPpm = 0,
        PinSpeed speed = PinSpeed.High,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            name: name,
            parent: parent,
            channel: channel,
            pin: pin,
            polarity: polarity,
            idleLevel: idleLevel,
            initialDutyPpm: initialDutyPpm,
            speed: speed,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);

    public static DriverSupport Support(
        int maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        PwmFamily.Support(Stm32H7PwmNode.DriverRef, maxDevices, file, member);
}
