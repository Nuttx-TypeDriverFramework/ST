using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public sealed record Wwdg : WdtNodeBase
{
    public const byte MinNvicPriority = 8;
    public const byte MaxNvicPriority = 15;
    public const byte DefaultNvicPriority = 8;

    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string WwdgHeader = "<arch/chip/stm32h7_wwdg.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CStruct WwdgDriverConfigSchema = new(
        new CType("stm32h7_wwdg_driver_config_t", WwdgHeader),
        [
            new CField("instance", new CInt(0UL, CIntKind.UIntPtr)),
            new CField("freeze_on_debug", new CBool(false))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_wwdg_driver",
        Compatible: "st,stm32h7-wwdg",
        Header: WwdgHeader,
        ConfigSymbol: "STM32H7_WWDG",
        Family: WdtFamily.Ref,
        ConfigSchema: WwdgDriverConfigSchema,
        SupportsPoll: true,
        SupportsIrq: true,
        SupportsDma: false,
        PrivStateType: new CType("stm32h7_wwdg_priv_storage", WwdgHeader));

    public Wwdg(
        string name,
        WWDGPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, null, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    public WWDGPeripheral Instance { get; init; }
    public bool FreezeOnDebug { get; init; } = false;
    public byte NvicPriority { get; init; } = DefaultNvicPriority;

    private PartSelection? BoundPart { get; init; }
    public PartSelection Part => BoundPart ?? Instance.Part;

    public override DriverRef Driver => DriverRef;

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        var clone = (Wwdg)base.Bind(ctx);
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
            // 1. APB3 WWDG1 peripheral clock gate (fixed PCLK3 kernel clock, hal_periph_clk = 0UL)
            var clockCfg = new CStruct(
                Stm32H7Providers.Rcc.ConfigType,
                [
                    new CField("bus_group", new CIdent(Instance.BusGroupMacro, VariantHeader, Instance.BusGroupVal, CIntKind.U32)),
                    new CField("ll_bus_periph", new CIdent(Instance.BusPeriphMacro, LlBusHeader, Instance.BusPeriphVal, CIntKind.Hex32)),
                    new CField("hal_periph_clk", new CInt(0UL, CIntKind.U64))
                ]);
            yield return new ResourceUse(
                Stm32H7Providers.Rcc,
                clockCfg,
                [
                    new ResourceKey("clock", Instance.Name),
                    new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.BusPeriphVal:X}")
                ]);

            // 2. NVIC WWDG_IRQn (0) — Early Wakeup Interrupt (EWI)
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
                $"WWDG peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u ||
            Instance.InterruptNumber < 0 ||
            string.IsNullOrWhiteSpace(Instance.RegisterBaseMacro) ||
            string.IsNullOrWhiteSpace(Instance.BusGroupMacro) ||
            string.IsNullOrWhiteSpace(Instance.BusPeriphMacro) ||
            string.IsNullOrWhiteSpace(Instance.IrqMacro))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"WWDG peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        ctx.Claim(new ResourceKey("wwdg", Instance.Name), Source, Name, "OSCFG_RESOURCE_CONFLICT");

        if (NvicPriority is < MinNvicPriority or > MaxNvicPriority)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"WWDG '{Name}' nvicPriority ({NvicPriority}) must be within [{MinNvicPriority}..{MaxNvicPriority}].");
        }
    }

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        WdtFamily.Support(DriverRef, maxDevices, file: file, member: member);
}
