using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public sealed record Crc : CrcNodeBase
{
    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string CrcHeader = "<arch/chip/stm32h7_crc.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CStruct CrcDriverConfigSchema = new(
        new CType("stm32h7_crc_driver_config_t", CrcHeader),
        [
            new CField("instance", new CInt(0UL, CIntKind.UIntPtr))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_crc_driver",
        Compatible: "st,stm32h7-crc",
        Header: CrcHeader,
        ConfigSymbol: "STM32H7_CRC",
        Family: CrcFamily.Ref,
        ConfigSchema: CrcDriverConfigSchema,
        SupportsPoll: true,
        SupportsIrq: false,
        SupportsDma: false,
        PrivStateType: new CType("stm32h7_crc_priv_storage", CrcHeader));

    public Crc(
        string name,
        CRCPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, null, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    public CRCPeripheral Instance { get; init; }

    private PartSelection? BoundPart { get; init; }
    public PartSelection Part => BoundPart ?? Instance.Part;

    public override DriverRef Driver => DriverRef;

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        var clone = (Crc)base.Bind(ctx);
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
            // AHB4 CRC peripheral clock gate (fixed HCLK4 kernel clock, hal_periph_clk = 0UL)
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
                $"CRC peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u ||
            string.IsNullOrWhiteSpace(Instance.RegisterBaseMacro) ||
            string.IsNullOrWhiteSpace(Instance.BusGroupMacro) ||
            string.IsNullOrWhiteSpace(Instance.BusPeriphMacro))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"CRC peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        ctx.Claim(new ResourceKey("crc", Instance.Name), Source, Name, "OSCFG_RESOURCE_CONFLICT");
    }

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        CrcFamily.Support(DriverRef, maxDevices, file: file, member: member);
}
