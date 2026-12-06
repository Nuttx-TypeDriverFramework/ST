using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public sealed class Stm32H7Dma2dNode : Gfx2dNodeBase
{
    public const byte MinNvicPriority = 8;
    public const byte MaxNvicPriority = 15;
    public const byte DefaultNvicPriority = 11;

    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string Dma2dHeader = "<arch/chip/stm32h7_dma2d.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CStruct Dma2dDriverConfigSchema = new(
        new CType("stm32h7_dma2d_driver_config_t", Dma2dHeader),
        [
            new CField("instance", new CIdent("DMA2D_BASE", HalHeader, 0x52001000UL, CIntKind.UIntPtr)),
            new CField("dma_master_id", new CInt(PartSelection.Dma2dMasterId, CIntKind.U32)),
            new CField("dead_time_cycles", new CInt(0UL, CIntKind.U8))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_dma2d_driver",
        Compatible: "st,stm32h7-dma2d",
        Header: Dma2dHeader,
        ConfigSymbol: "STM32H7_DMA2D",
        Family: Gfx2dFamily.Ref,
        ConfigSchema: Dma2dDriverConfigSchema,
        SupportsPoll: false,
        SupportsIrq: true,
        SupportsDma: true,
        SupportedMasterMask: 1UL << (int)PartSelection.Dma2dMasterId,
        PrivStateType: new CType("stm32h7_dma2d_priv_storage", Dma2dHeader));

    public PartSelection Part { get; }
    public DMA2DPeripheral Instance { get; }
    public byte DeadTimeCycles { get; }
    public byte NvicPriority { get; }

    public Stm32H7Dma2dNode(
        string name,
        PartSelection part,
        DMA2DPeripheral instance,
        byte deadTimeCycles = 0,
        byte nvicPriority = DefaultNvicPriority,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(
            name: name,
            parent: null,
            flags: 0u,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(name);
        ArgumentNullException.ThrowIfNull(part);
        ArgumentNullException.ThrowIfNull(instance);

        Part = part;
        Instance = instance;
        DeadTimeCycles = deadTimeCycles;
        NvicPriority = nvicPriority;
    }

    public override DriverRef Driver => DriverRef;

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            // 1. AHB3 DMA2D peripheral clock gate (fixed HCLK3 kernel clock, hal_periph_clk = 0UL)
            var clockCfg = new CStruct(
                Stm32H7Providers.Rcc.ConfigType,
                [
                    new CField("bus_group", new CIdent(Instance.BusGroupMacro, VariantHeader, Instance.BusGroupVal, CIntKind.U32)),
                    new CField("ll_bus_periph", new CIdent(Instance.BusPeriphMacro, LlBusHeader, Instance.BusPeriphVal, CIntKind.U32)),
                    new CField("hal_periph_clk", new CInt(0UL, CIntKind.U64))
                ]);
            yield return new ResourceUse(
                Stm32H7Providers.Rcc,
                clockCfg,
                [
                    new ResourceKey("clock", Instance.Name),
                    new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.BusPeriphVal:X}")
                ]);

            // 2. NVIC DMA2D_IRQn (90) — transfer complete (TC), transfer error (TE), config error (CE)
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
            new CField("instance", new CIdent(Instance.InstanceMacro + "_BASE", HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
            new CField("dma_master_id", new CInt(Instance.DmaMasterId, CIntKind.U32)),
            new CField("dead_time_cycles", new CInt(DeadTimeCycles, CIntKind.U8))
        ]);

    public override void Validate(ValidationContext ctx)
    {
        base.Validate(ctx);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"DMA2D peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u || Instance.DmaMasterId == 0u ||
            Instance.InterruptNumber <= 0 ||
            string.IsNullOrWhiteSpace(Instance.BusGroupMacro) ||
            string.IsNullOrWhiteSpace(Instance.BusPeriphMacro) ||
            string.IsNullOrWhiteSpace(Instance.IrqMacro))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"DMA2D peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        ctx.Claim(new ResourceKey("peripheral", Instance.Name), Source, Name, "OSCFG_RESOURCE_CONFLICT");

        if (NvicPriority is < MinNvicPriority or > MaxNvicPriority)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"DMA2D '{Name}' nvicPriority ({NvicPriority}) must be within [{MinNvicPriority}..{MaxNvicPriority}].");
        }
    }
}

public static class Stm32H7Dma2d
{
    public static Stm32H7Dma2dNode Create(
        string name,
        PartSelection chip,
        DMA2DPeripheral instance,
        byte deadTimeCycles = 0,
        byte nvicPriority = Stm32H7Dma2dNode.DefaultNvicPriority,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            name: name,
            part: chip,
            instance: instance,
            deadTimeCycles: deadTimeCycles,
            nvicPriority: nvicPriority,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        Gfx2dFamily.Support(Stm32H7Dma2dNode.DriverRef, maxDevices, file: file, member: member);
}
