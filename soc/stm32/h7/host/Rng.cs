using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public sealed record Rng : RngNodeBase, IStm32H7ClockConsumer
{
    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string RngHeader = "<arch/chip/stm32h7_rng.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CStruct RngDriverConfigSchema = new(
        new CType("stm32h7_rng_driver_config_t", RngHeader),
        [
            new CField("instance", new CInt(0UL, CIntKind.UIntPtr))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_rng_driver",
        Compatible: "st,stm32h7-rng",
        Header: RngHeader,
        ConfigSymbol: "STM32H7_RNG",
        Family: RngFamily.Ref,
        ConfigSchema: RngDriverConfigSchema,
        SupportsPoll: true,
        SupportsIrq: false,
        SupportsDma: false,
        PrivStateType: new CType("stm32h7_rng_priv_storage", RngHeader));

    public Rng(
        string name,
        RNGPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, null, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    public RNGPeripheral Instance { get; init; }

    private PartSelection? BoundPart { get; init; }
    private Stm32H7ClockPlan? BoundClock { get; init; }

    public PartSelection Part => BoundPart ?? Instance.Part;

    public override DriverRef Driver => DriverRef;

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        var clone = (Rng)base.Bind(ctx);
        if (ctx.IsRemapOnly)
            return clone;

        var part = Stm32H7BindHelpers.BindPart(ctx, Source, Name);
        var clock = Stm32H7BindHelpers.BindClock(ctx, Source, Name);
        return clone with { BoundPart = part, BoundClock = clock };
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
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
                [
                    new ResourceKey("clock", Instance.Name),
                    new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.BusPeriphVal:X}")
                ]);
        }
    }

    public override CValue HwConfig => new CStruct(
        Driver.ConfigType,
        [
            new CField("instance", new CIdent(Instance.RegisterBaseMacro, HalHeader, Instance.RegisterBase, CIntKind.UIntPtr))
        ]);

    public override void Validate(ValidationContext ctx)
    {
        base.Validate(ctx);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"RNG peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u ||
            string.IsNullOrWhiteSpace(Instance.RegisterBaseMacro) ||
            string.IsNullOrWhiteSpace(Instance.BusGroupMacro) ||
            Instance.BusPeriphVal == 0UL ||
            string.IsNullOrWhiteSpace(Instance.BusPeriphMacro) ||
            Instance.PeriphClkVal == 0UL ||
            string.IsNullOrWhiteSpace(Instance.PeriphClkMacro))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"RNG peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        ctx.Claim(new ResourceKey("rng", Instance.Name), Source, Name, "OSCFG_RESOURCE_CONFLICT");

        if (BoundClock is not null && !BoundClock.HasZeroDivider())
        {
            ValidateAgainstClockPlan(BoundClock, ctx);
        }
    }

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);

        RngClockSource effective = plan.EffectiveRngSource(rngEnabled: true);
        if (effective == RngClockSource.None)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"RNG '{Name}' requires an enabled RNG kernel clock (Hsi48 or Pll1Q <= 48 MHz), but Clock.RngSource is explicitly None.");
            return;
        }

        try
        {
            plan.ValidateRngClockConstraints(effective);
        }
        catch (InvalidDataException ex)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
        }
    }

    public void ValidateFirmwareClock(Stm32H7FirmwareClockContext fwClock, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(fwClock);
        ArgumentNullException.ThrowIfNull(ctx);

        if (fwClock.HasZeroDivider)
            return;

        if (fwClock.EffectiveRngSource == RngClockSource.None)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"RNG '{Name}' requires an enabled RNG kernel clock in the compiled firmware, but mainboard Clock resolves rng_source=None. Declare Rng on mainboard, reserve Rng.Support() in Firmware.AlsoSupport, or set Clock.RngSource explicitly.");
            return;
        }

        try
        {
            fwClock.Plan.ValidateRngClockConstraints(fwClock.EffectiveRngSource);
        }
        catch (InvalidDataException ex)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
        }
    }

    internal static void ValidateAlsoSupportClock(
        Stm32H7FirmwareClockContext fwClock,
        SourceRef source,
        ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(fwClock);
        ArgumentNullException.ThrowIfNull(source);
        ArgumentNullException.ThrowIfNull(ctx);

        if (fwClock.HasZeroDivider)
            return;

        if (fwClock.EffectiveRngSource == RngClockSource.None)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                "Firmware.AlsoSupport reserves STM32H7 RNG, but Clock.RngSource is explicitly None. Remove RngSource=None or choose Hsi48 / Pll1Q (<= 48 MHz).");
            return;
        }

        try
        {
            fwClock.Plan.ValidateRngClockConstraints(fwClock.EffectiveRngSource);
        }
        catch (InvalidDataException ex)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
        }
    }

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        RngFamily.Support(DriverRef, maxDevices, file: file, member: member);
}
