using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public sealed record Iwdg : WdtNodeBase
{
    private const string IwdgHeader = "<arch/chip/stm32h7_iwdg.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;

    private static readonly CStruct IwdgDriverConfigSchema = new(
        new CType("stm32h7_iwdg_driver_config_t", IwdgHeader),
        [
            new CField("instance", new CInt(0UL, CIntKind.UIntPtr)),
            new CField("freeze_on_debug", new CBool(false))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_iwdg_driver",
        Compatible: "st,stm32h7-iwdg",
        Header: IwdgHeader,
        ConfigSymbol: "STM32H7_IWDG",
        Family: WdtFamily.Ref,
        ConfigSchema: IwdgDriverConfigSchema,
        SupportsPoll: true,
        SupportsIrq: false,
        SupportsDma: false,
        PrivStateType: new CType("stm32h7_iwdg_priv_storage", IwdgHeader));

    public Iwdg(
        string name,
        IWDGPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, null, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    public IWDGPeripheral Instance { get; init; }
    public bool FreezeOnDebug { get; init; } = false;

    private PartSelection? BoundPart { get; init; }
    public PartSelection Part => BoundPart ?? Instance.Part;

    public override DriverRef Driver => DriverRef;

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        var clone = (Iwdg)base.Bind(ctx);
        if (ctx.IsRemapOnly)
            return clone;

        var part = Stm32H7BindHelpers.BindPart(ctx, Source, Name);
        return clone with { BoundPart = part };
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    public override IEnumerable<ResourceUse> Resources => [];

    public override CValue HwConfig => new CStruct(
        Driver.ConfigType,
        [
            new CField("instance", new CIdent(Instance.RegisterBaseMacro, HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
            new CField("freeze_on_debug", new CBool(FreezeOnDebug))
        ]);

    public override void Validate(ValidationContext ctx)
    {
        base.Validate(ctx);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"IWDG peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u ||
            string.IsNullOrWhiteSpace(Instance.RegisterBaseMacro))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"IWDG peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        ctx.Claim(new ResourceKey("iwdg", Instance.Name), Source, Name, "OSCFG_RESOURCE_CONFLICT");
    }

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        WdtFamily.Support(DriverRef, maxDevices, file: file, member: member);
}
