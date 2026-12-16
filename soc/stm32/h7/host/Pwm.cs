using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public sealed record Pwm : PwmChannelNodeBase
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

    public Pwm(
        string name,
        TimChannel channel,
        ChipPin pin,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, null, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(pin);
        Channel = channel;
        Pin = pin;
    }

    public Tim? Parent { get; init; }
    protected override IDeviceNode? ParentNode => Parent;

    public TimChannel Channel { get; init; }
    public ChipPin Pin { get; init; }
    public PinSpeed Speed { get; init; } = PinSpeed.High;

    public string ChannelSignal => Parent is not null ? $"{Parent.Instance.Name}_CH{(byte)Channel}" : string.Empty;

    public override ulong InitialPeriodNs => Parent?.InitialPeriodNs ?? 0UL;
    public override PwmPeriodPolicy PeriodPolicy => Parent?.PeriodPolicy ?? PwmPeriodPolicy.Fixed;
    public override DriverRef Driver => DriverRef;
    public override InitLevel Level => InitLevel.Bus;

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        var clone = (Pwm)base.Bind(ctx);
        var effectiveParent = ctx.AssignedParent ?? (IDeviceNode?)Parent;
        if (effectiveParent is null)
        {
            if (!ctx.IsRemapOnly)
                ctx.Error(Source, "OSCFG_TOPOLOGY", $"PWM '{Name}' requires a parent Tim device.");
            return clone;
        }

        if (effectiveParent is not Tim timParent)
        {
            if (!ctx.IsRemapOnly)
                ctx.Error(Source, "OSCFG_TOPOLOGY", $"PWM '{Name}' requires a parent Tim device, got '{effectiveParent.GetType().Name}'.");
            return clone;
        }

        var resolved = ctx.Resolve(timParent);
        return clone with { Parent = resolved };
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            if (Parent is null || Pin is null)
                yield break;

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

        if (Parent is null)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY", $"PWM '{Name}' requires a parent Tim device.");
            return;
        }

        if (Pin is null)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT", $"PWM '{Name}' requires a non-null pin.");
            return;
        }

        var tim = Parent.Instance;

        if (tim.MaxChannels == 0)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"PWM '{Name}' cannot attach to basic timer '{tim.Name}' (has 0 capture/compare channels; use Tim.Trigger for TRGO only).");
            return;
        }

        if (Parent.TrgoUpdate)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"PWM '{Name}' cannot attach to TRGO-only trigger timer '{Parent.Name}' ({tim.Name}).");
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

        if (Parent.PeriodPolicy == PwmPeriodPolicy.Mutable)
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

        if (!ReferenceEquals(Pin.Part, Parent.Part))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"PWM '{Name}' pin '{Pin.Name}' belongs to '{Pin.Part.Part}', expected '{Parent.Part.Part}'.");
            return;
        }

        if (!Pin.Signals.Contains(ChannelSignal))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"PWM '{Name}' pin '{Pin.Name}' does not support signal '{ChannelSignal}' on {Parent.Part.Part} ({Parent.Part.Package}).");
            return;
        }

        try
        {
            _ = Pin.AlternateFunction(ChannelSignal);
        }
        catch (InvalidDataException ex)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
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

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "")
    {
        var sup = PwmFamily.Support(DriverRef, maxDevices, file, member);
        return sup with
        {
            ExtraConfigSymbols = [.. (sup.ExtraConfigSymbols ?? []), "STM32H7_TIM"]
        };
    }
}
