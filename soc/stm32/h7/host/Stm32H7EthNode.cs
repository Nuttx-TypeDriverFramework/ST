using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public sealed class Stm32H7EthNode : EthMacNodeBase, IDmaRegionConsumer
{
    public const uint DescriptorStrideBytes = 32u;
    public const uint FrameBufferBytes = 1536u;

    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string EthHeader = "<arch/chip/stm32h7_eth.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CStruct EthDriverConfigSchema = new(
        new CType("stm32h7_eth_driver_config_t", EthHeader),
        [
            new CField("instance", new CIdent("ETH_BASE", HalHeader, 0x40028000UL, CIntKind.UIntPtr)),
            new CField("dma_master_id", new CInt(PartSelection.EthDmaMasterId, CIntKind.U32)),
            new CField("rmii", new CBool(true))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_eth_driver",
        Compatible: "st,stm32h7-eth",
        Header: EthHeader,
        ConfigSymbol: "STM32H7_ETH",
        Family: EthFamily.Ref,
        ConfigSchema: EthDriverConfigSchema,
        SupportsPoll: false,
        SupportsIrq: false,
        SupportsDma: true,
        SupportedMasterMask: 1UL << (int)PartSelection.EthDmaMasterId,
        PrivStateType: new CType("stm32h7_eth_priv_storage", EthHeader));

    public PartSelection Part { get; }
    public Stm32H7ClockPlanAdapter ClockPlan { get; }
    public ETHPeripheral Instance { get; }

    public ChipPin Mdc { get; }
    public ChipPin Mdio { get; }
    public ChipPin RefClk { get; }
    public ChipPin CrsDv { get; }
    public ChipPin Rxd0 { get; }
    public ChipPin Rxd1 { get; }
    public ChipPin TxEn { get; }
    public ChipPin Txd0 { get; }
    public ChipPin Txd1 { get; }
    public byte NvicPriority { get; }

    public uint DmaBudgetBytes =>
        checked((uint)(RxDescCount + TxDescCount) * (DescriptorStrideBytes + FrameBufferBytes));

    public Stm32H7EthNode(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clockPlan,
        ETHPeripheral instance,
        ChipPin mdc,
        ChipPin mdio,
        ChipPin refClk,
        ChipPin crsDv,
        ChipPin rxd0,
        ChipPin rxd1,
        ChipPin txEn,
        ChipPin txd0,
        ChipPin txd1,
        byte rxDescriptors = EthFamily.DefaultRxDescCount,
        byte txDescriptors = EthFamily.DefaultTxDescCount,
        ushort mtu = EthFamily.DefaultMtu,
        string? macAddress = null,
        string netifPrefix = "eth",
        byte nvicPriority = 9,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(
            name: name,
            rmii: true,
            mtu: mtu,
            txDescCount: txDescriptors,
            rxDescCount: rxDescriptors,
            macAddress: macAddress,
            netifPrefix: netifPrefix,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember)
    {
        ArgumentNullException.ThrowIfNull(part);
        ArgumentNullException.ThrowIfNull(clockPlan);
        ArgumentNullException.ThrowIfNull(instance);
        ArgumentNullException.ThrowIfNull(mdc);
        ArgumentNullException.ThrowIfNull(mdio);
        ArgumentNullException.ThrowIfNull(refClk);
        ArgumentNullException.ThrowIfNull(crsDv);
        ArgumentNullException.ThrowIfNull(rxd0);
        ArgumentNullException.ThrowIfNull(rxd1);
        ArgumentNullException.ThrowIfNull(txEn);
        ArgumentNullException.ThrowIfNull(txd0);
        ArgumentNullException.ThrowIfNull(txd1);

        Part = part;
        ClockPlan = clockPlan;
        Instance = instance;
        Mdc = mdc;
        Mdio = mdio;
        RefClk = refClk;
        CrsDv = crsDv;
        Rxd0 = rxd0;
        Rxd1 = rxd1;
        TxEn = txEn;
        Txd0 = txd0;
        Txd1 = txd1;
        NvicPriority = nvicPriority;
    }

    public override DriverRef Driver => DriverRef;

    public IReadOnlyList<DmaRegionBudget> DmaRegionBudgets =>
    [
        new(
            MasterId: Instance.DmaMasterId,
            Bytes: DmaBudgetBytes,
            AlignBytes: DescriptorStrideBytes,
            Purpose: "ETH 32B descriptor rings and 1536B frame buffers")
    ];

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            // 1. All three AHB1 ETH bus clocks (ETH1MAC | ETH1TX | ETH1RX = 0x00038000)
            //    as separate RCC ResourceUse entries so every LL macro gets a C _Static_assert.
            yield return BuildRccUse(
                Instance.MacBusPeriphMacro,
                Instance.MacBusPeriphVal,
                [
                    new ResourceKey("clock", Instance.Name + "_MAC"),
                    new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.MacBusPeriphVal:X}")
                ]);

            yield return BuildRccUse(
                Instance.TxBusPeriphMacro,
                Instance.TxBusPeriphVal,
                [
                    new ResourceKey("clock", Instance.Name + "_TX"),
                    new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.TxBusPeriphVal:X}")
                ]);

            yield return BuildRccUse(
                Instance.RxBusPeriphMacro,
                Instance.RxBusPeriphVal,
                [
                    new ResourceKey("clock", Instance.Name + "_RX"),
                    new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.RxBusPeriphVal:X}")
                ]);

            // 2. 9 RMII pins (all AF11, PushPull, NoPull, VeryHigh speed for 50 MHz RMII timing)
            var rmiiPins = GetRmiiPinPairs();
            var pinSpecs = new CValue[rmiiPins.Length];
            var pinClaims = new ResourceKey[rmiiPins.Length];
            for (int i = 0; i < rmiiPins.Length; i++)
            {
                var (pin, sig) = rmiiPins[i];
                uint af = TryLookupAf(pin, sig);
                pinSpecs[i] = Stm32H7Providers.BuildPinSpec(
                    pin,
                    alternate: af,
                    mode: Stm32H7GpioPinMode.AlternatePushPull,
                    pull: PinPull.None,
                    speed: PinSpeed.VeryHigh);
                pinClaims[i] = new ResourceKey("pin", pin.GpioName);
            }

            yield return new ResourceUse(
                Stm32H7Providers.Gpio,
                Stm32H7Providers.BuildGpioConfig(pinSpecs),
                pinClaims);

            // 3. NVIC ETH_IRQn (61)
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
            new CField("rmii", new CBool(Rmii))
        ]);

    public override void Validate(ValidationContext ctx)
    {
        base.Validate(ctx);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"ETH peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u || Instance.DmaMasterId == 0u)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"ETH peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        ctx.Claim(new ResourceKey("eth", Instance.Name), Source, Name, "OSCFG_RESOURCE_CONFLICT");

        var seenPins = new HashSet<string>(StringComparer.Ordinal);
        foreach (var (pin, sig) in GetRmiiPinPairs())
        {
            if (!ReferenceEquals(pin.Part, Part))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"ETH '{Name}' pin '{pin.Name}' ({sig}) belongs to '{pin.Part.Part}', expected '{Part.Part}'.");
                continue;
            }

            if (!seenPins.Add(pin.GpioName))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"ETH '{Name}' reuses GPIO line '{pin.GpioName}' across multiple RMII signals ({sig}).");
            }

            if (!pin.Signals.Contains(sig))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"ETH '{Name}' pin '{pin.Name}' does not support signal '{sig}' on {Part.Part} ({Part.Package}).");
                continue;
            }

            try
            {
                uint af = pin.AlternateFunction(sig);
                if (af != 11u)
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"ETH '{Name}' pin '{pin.Name}' ({sig}) resolved unexpected AF{af} (expected AF11).");
                }
            }
            catch (InvalidDataException ex)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT", Stm32H7ClockPlanAdapter.StripOscfgPrefix(ex.Message));
            }
        }

        if (NvicPriority is < 8 or > 15)
        {
            ctx.Error(Source, "OSCFG_IRQ_CONFLICT",
                $"ETH '{Name}' ({Instance.Name}) NVIC priority ({NvicPriority}) must be within kernel-safe range 8..15.");
        }

        if (ClockPlan.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"ETH '{Name}' cannot validate HCLK/MDC divider because the clock plan contains a zero divider.");
        }
        else
        {
            try
            {
                ClockPlan.Plan.Validate();
                if (ClockPlan.Plan.HclkHz < 20_000_000u)
                {
                    ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                        $"ETH '{Name}' requires AHB HCLK >= 20 MHz for MDIO CSR clock range, got {ClockPlan.Plan.HclkHz} Hz.");
                }
            }
            catch (InvalidDataException ex)
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", Stm32H7ClockPlanAdapter.StripOscfgPrefix(ex.Message));
            }
        }
    }

    private ResourceUse BuildRccUse(string periphMacro, ulong periphVal, IReadOnlyList<ResourceKey> claims)
    {
        var clkCfg = new CStruct(
            Stm32H7Providers.Rcc.ConfigType,
            [
                new CField("bus_group", new CIdent(Instance.BusGroupMacro, VariantHeader, Instance.BusGroupVal, CIntKind.U32)),
                new CField("ll_bus_periph", new CIdent(periphMacro, LlBusHeader, periphVal, CIntKind.U32)),
                new CField("hal_periph_clk", new CInt(0UL, CIntKind.U64))
            ]);
        return new ResourceUse(Stm32H7Providers.Rcc, clkCfg, claims);
    }

    private (ChipPin Pin, string Signal)[] GetRmiiPinPairs() =>
    [
        (Mdc,    "ETH_MDC"),
        (Mdio,   "ETH_MDIO"),
        (RefClk, "ETH_REF_CLK"),
        (CrsDv,  "ETH_CRS_DV"),
        (Rxd0,   "ETH_RXD0"),
        (Rxd1,   "ETH_RXD1"),
        (TxEn,   "ETH_TX_EN"),
        (Txd0,   "ETH_TXD0"),
        (Txd1,   "ETH_TXD1")
    ];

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

public static class Stm32H7Eth
{
    public static Stm32H7EthNode CreateRmii(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clockPlan,
        ETHPeripheral instance,
        ChipPin mdc,
        ChipPin mdio,
        ChipPin refClk,
        ChipPin crsDv,
        ChipPin rxd0,
        ChipPin rxd1,
        ChipPin txEn,
        ChipPin txd0,
        ChipPin txd1,
        byte rxDescriptors = EthFamily.DefaultRxDescCount,
        byte txDescriptors = EthFamily.DefaultTxDescCount,
        ushort mtu = EthFamily.DefaultMtu,
        string? macAddress = null,
        string netifPrefix = "eth",
        byte nvicPriority = 9,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            name: name,
            part: part,
            clockPlan: clockPlan,
            instance: instance,
            mdc: mdc,
            mdio: mdio,
            refClk: refClk,
            crsDv: crsDv,
            rxd0: rxd0,
            rxd1: rxd1,
            txEn: txEn,
            txd0: txd0,
            txd1: txd1,
            rxDescriptors: rxDescriptors,
            txDescriptors: txDescriptors,
            mtu: mtu,
            macAddress: macAddress,
            netifPrefix: netifPrefix,
            nvicPriority: nvicPriority,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        EthFamily.Support(Stm32H7EthNode.DriverRef, maxDevices, extraConfigSymbols: ["OS_DMA"], file: file, member: member);
}
