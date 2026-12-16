using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public sealed record Eth : EthMacNodeBase, IHasChildDevices, IDmaRegionConsumer, IStm32H7ClockConsumer
{
    public const uint DescriptorStrideBytes = 32u;
    public const uint FrameBufferBytes = 1536u;
    public const uint MinMdioHclkHz = 20_000_000u;

    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string EthHeader = "<arch/chip/stm32h7_eth.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CStruct EthDriverConfigSchema = new(
        new CType("stm32h7_eth_driver_config_t", EthHeader),
        [
            new CField("instance", new CInt(0UL, CIntKind.UIntPtr)),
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

    public Eth(
        string name,
        ETHPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, null, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    public ETHPeripheral Instance { get; init; }
    public required ChipPin Mdc { get; init; }
    public required ChipPin Mdio { get; init; }
    public required ChipPin RefClk { get; init; }
    public required ChipPin CrsDv { get; init; }
    public required ChipPin Rxd0 { get; init; }
    public required ChipPin Rxd1 { get; init; }
    public required ChipPin TxEn { get; init; }
    public required ChipPin Txd0 { get; init; }
    public required ChipPin Txd1 { get; init; }
    public byte NvicPriority { get; init; } = 9;
    public IEthPhyNode? Phy { get; init; }

    IEnumerable<IDeviceNode> IHasChildDevices.ChildDevices => Phy is not null ? [Phy] : [];

    private PartSelection? BoundPart { get; init; }
    private Stm32H7ClockPlan? BoundClock { get; init; }

    public PartSelection Part => BoundPart ?? Instance.Part;
    public bool IsBound => BoundClock is not null;

    public uint DmaBudgetBytes =>
        checked((uint)(RxDescriptors + TxDescriptors) * (DescriptorStrideBytes + FrameBufferBytes));

    public override DriverRef Driver => DriverRef;

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        var clone = (Eth)base.Bind(ctx);
        if (ctx.IsRemapOnly)
            return clone;

        var part = Stm32H7BindHelpers.BindPart(ctx, Source, Name);
        var clock = Stm32H7BindHelpers.BindClock(ctx, Source, Name);
        return clone with { BoundPart = part, BoundClock = clock, Phy = null };
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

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
            if (rmiiPins.All(static p => p.Pin is not null))
            {
                var pinSpecs = new CValue[rmiiPins.Length];
                var pinClaims = new ResourceKey[rmiiPins.Length];
                for (int i = 0; i < rmiiPins.Length; i++)
                {
                    var (pin, sig) = rmiiPins[i];
                    uint af = TryLookupAf(pin!, sig);
                    pinSpecs[i] = Stm32H7Providers.BuildPinSpec(
                        pin!,
                        alternate: af,
                        mode: Stm32H7GpioPinMode.AlternatePushPull,
                        pull: PinPull.None,
                        speed: PinSpeed.VeryHigh);
                    pinClaims[i] = new ResourceKey("pin", pin!.GpioName);
                }

                yield return new ResourceUse(
                    Stm32H7Providers.Gpio,
                    Stm32H7Providers.BuildGpioConfig(pinSpecs),
                    pinClaims);
            }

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
        ArgumentNullException.ThrowIfNull(ctx);
        var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
        base.Validate(ctx);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"ETH peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (!Rmii)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"ETH '{Name}' ({Instance.Name}) only supports RMII mode (Rmii must be true; MII is unsupported on STM32H7).");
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
            if (pin is null)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"ETH '{Name}' requires a non-null pin for RMII signal '{sig}'.");
                continue;
            }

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
                ctx.Error(Source, "OSCFG_PIN_CONFLICT", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
            }
        }

        Stm32H7Providers.ValidateNvicPriority(ctx, Source, $"ETH '{Name}' ({Instance.Name}) NVIC priority", NvicPriority);

        ValidateAgainstClockPlan(clockPlan, ctx);
    }

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);

        if (plan.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"ETH '{Name}' cannot validate HCLK/MDC divider because the clock plan contains a zero divider.");
            return;
        }

        try
        {
            plan.Validate();
            if (plan.HclkHz < MinMdioHclkHz)
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                    $"ETH '{Name}' requires AHB HCLK >= 20 MHz for MDIO CSR clock range, got {plan.HclkHz} Hz.");
            }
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

        if (fwClock.Plan.HclkHz < MinMdioHclkHz)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"Firmware.AlsoSupport includes {DriverRef.ConfigSymbol}, which requires AHB HCLK >= 20 MHz for MDIO CSR clock range, got {fwClock.Plan.HclkHz} Hz.");
        }
    }

    private ResourceUse BuildRccUse(string periphMacro, ulong periphVal, IReadOnlyList<ResourceKey> claims)
    {
        var clkCfg = new CStruct(
            Stm32H7Providers.Rcc.ConfigType,
            [
                new CField("bus_group", new CIdent(Instance.BusGroupMacro, VariantHeader, Instance.BusGroupVal, CIntKind.U32)),
                new CField("ll_bus_periph", new CIdent(periphMacro, LlBusHeader, periphVal, CIntKind.Hex32)),
                new CField("hal_periph_clk", new CInt(0UL, CIntKind.U64))
            ]);
        return new ResourceUse(Stm32H7Providers.Rcc, clkCfg, claims);
    }

    private (ChipPin? Pin, string Signal)[] GetRmiiPinPairs() =>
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

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        EthFamily.Support(DriverRef, maxDevices, extraConfigSymbols: ["OS_DMA"], file: file, member: member);
}
