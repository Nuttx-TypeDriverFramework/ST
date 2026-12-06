using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families.Usb;
using ST.STM32.STM32H7.STM32H723;

namespace ST.STM32.STM32H7.Host;

public sealed class Stm32H7UsbDevNode : UsbDevNodeBase, IStm32H7ClockConsumer
{
    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string UsbDeviceHeader = "<arch/chip/stm32h7_usb_device.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;
    private const string LlUsbHeader = "<stm32h7xx_ll_usb.h>";

    private static readonly CType U16Type = new("uint16_t", "<stdint.h>");

    private static readonly CStruct UsbDeviceDriverConfigSchema = new(
        new CType("stm32h7_usb_device_driver_config_t", UsbDeviceHeader),
        [
            new CField("instance", new CIdent("USB1_OTG_HS_PERIPH_BASE", HalHeader, 0x40040000UL, CIntKind.UIntPtr)),
            new CField("tx_fifo_words", new CArray(U16Type,
            [
                new CInt(64u, CIntKind.U16), new CInt(64u, CIntKind.U16), new CInt(64u, CIntKind.U16),
                new CInt(64u, CIntKind.U16), new CInt(64u, CIntKind.U16), new CInt(64u, CIntKind.U16),
                new CInt(64u, CIntKind.U16), new CInt(64u, CIntKind.U16), new CInt(64u, CIntKind.U16)
            ])),
            new CField("tx_fifo_count", new CInt(9u, CIntKind.U32)),
            new CField("rx_fifo_words", new CInt(224u, CIntKind.U16)),
            new CField("phy_itface", new CIdent("USB_OTG_EMBEDDED_PHY", LlUsbHeader, 2UL, CIntKind.U8)),
            new CField("speed", new CIdent("USBD_FS_SPEED", LlUsbHeader, 2UL, CIntKind.U8)),
            new CField("dev_endpoints", new CInt(9u, CIntKind.U8)),
            new CField("vbus_sensing_enable", new CBool(false)),
            new CField("dma_enable", new CBool(false))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_usb_device_driver",
        Compatible: "st,stm32h7-usb-device",
        Header: UsbDeviceHeader,
        ConfigSymbol: "STM32H7_USB_DEVICE",
        Family: UsbDevFamily.Ref,
        ConfigSchema: UsbDeviceDriverConfigSchema,
        SupportsPoll: false,
        SupportsIrq: true,
        SupportsDma: true,
        SupportedMasterMask: 1UL << (int)PartSelection.Usb1OtgHsDmaMasterId,
        PrivStateType: new CType("stm32h7_usb_device_priv_storage", UsbDeviceHeader));

    private readonly string? bufferMemoryDomain;

    public PartSelection Part { get; }
    public Stm32H7ClockPlanAdapter Clock { get; }
    public USBPeripheral Instance { get; }

    // Embedded FS pins
    public ChipPin? Dm { get; }
    public ChipPin? Dp { get; }
    public ChipPin? IdPin { get; }
    public ChipPin? SofPin { get; }

    // External ULPI HS pins (12 signals)
    public ChipPin? UlpiCk { get; }
    public ChipPin? UlpiStp { get; }
    public ChipPin? UlpiDir { get; }
    public ChipPin? UlpiNxt { get; }
    public ChipPin? UlpiD0 { get; }
    public ChipPin? UlpiD1 { get; }
    public ChipPin? UlpiD2 { get; }
    public ChipPin? UlpiD3 { get; }
    public ChipPin? UlpiD4 { get; }
    public ChipPin? UlpiD5 { get; }
    public ChipPin? UlpiD6 { get; }
    public ChipPin? UlpiD7 { get; }

    // Optional VBUS sense pin (shared)
    public ChipPin? VbusSensePin { get; }
    public bool VbusSensing { get; }
    public byte IrqPriority { get; }

    internal Stm32H7UsbDevNode(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clockPlan,
        USBPeripheral instance,
        UsbPhyKind phy,
        TransportMode transport,
        UsbDeviceIdentity identity,
        ChipPin? dm = null,
        ChipPin? dp = null,
        ChipPin? idPin = null,
        ChipPin? sofPin = null,
        ChipPin? ulpiCk = null,
        ChipPin? ulpiStp = null,
        ChipPin? ulpiDir = null,
        ChipPin? ulpiNxt = null,
        ChipPin? ulpiD0 = null,
        ChipPin? ulpiD1 = null,
        ChipPin? ulpiD2 = null,
        ChipPin? ulpiD3 = null,
        ChipPin? ulpiD4 = null,
        ChipPin? ulpiD5 = null,
        ChipPin? ulpiD6 = null,
        ChipPin? ulpiD7 = null,
        ChipPin? vbusSensePin = null,
        bool vbusSensing = false,
        uint ep0BufBytes = UsbDevFamily.DefaultEp0BufBytes,
        byte msOs20VendorCode = UsbDescriptorLimits.DefaultMsOs20VendorCode,
        string? bufferMemoryDomain = null,
        byte irqPriority = 8,
        CompiledUsbTopology? compiledTopology = null,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(
            name,
            phy,
            transport,
            identity,
            ep0BufBytes,
            msOs20VendorCode,
            compiledTopology,
            source,
            callerFile,
            callerMember)
    {
        ArgumentNullException.ThrowIfNull(part);
        ArgumentNullException.ThrowIfNull(clockPlan);
        ArgumentNullException.ThrowIfNull(instance);

        Part = part;
        Clock = clockPlan;
        Instance = instance;
        Dm = dm;
        Dp = dp;
        IdPin = idPin;
        SofPin = sofPin;
        UlpiCk = ulpiCk;
        UlpiStp = ulpiStp;
        UlpiDir = ulpiDir;
        UlpiNxt = ulpiNxt;
        UlpiD0 = ulpiD0;
        UlpiD1 = ulpiD1;
        UlpiD2 = ulpiD2;
        UlpiD3 = ulpiD3;
        UlpiD4 = ulpiD4;
        UlpiD5 = ulpiD5;
        UlpiD6 = ulpiD6;
        UlpiD7 = ulpiD7;
        VbusSensePin = vbusSensePin;
        VbusSensing = vbusSensing;
        IrqPriority = irqPriority;
        this.bufferMemoryDomain = bufferMemoryDomain;
    }

    public override DriverRef Driver => DriverRef;
    public override byte MaxDeviceEndpoints => Instance.MaxDeviceEndpoints;
    public override ushort TotalFifoWords => Instance.FifoWords;

    protected override IChip Chip => Part;
    protected override string? BufferMemoryDomain => bufferMemoryDomain;
    protected override uint? TxDmaMasterId => Instance.DmaMasterId > 0u ? Instance.DmaMasterId : null;
    protected override uint? RxDmaMasterId => Instance.DmaMasterId > 0u ? Instance.DmaMasterId : null;
    protected override ushort TxDmaAlignBytes => 4;
    protected override ushort RxDmaAlignBytes => 4;

    public override IUsbDeviceNode WithCompiledTopology(CompiledUsbTopology topology)
    {
        ArgumentNullException.ThrowIfNull(topology);
        return new Stm32H7UsbDevNode(
            name: Name,
            part: Part,
            clockPlan: Clock,
            instance: Instance,
            phy: Phy,
            transport: Transport,
            identity: Identity,
            dm: Dm,
            dp: Dp,
            idPin: IdPin,
            sofPin: SofPin,
            ulpiCk: UlpiCk,
            ulpiStp: UlpiStp,
            ulpiDir: UlpiDir,
            ulpiNxt: UlpiNxt,
            ulpiD0: UlpiD0,
            ulpiD1: UlpiD1,
            ulpiD2: UlpiD2,
            ulpiD3: UlpiD3,
            ulpiD4: UlpiD4,
            ulpiD5: UlpiD5,
            ulpiD6: UlpiD6,
            ulpiD7: UlpiD7,
            vbusSensePin: VbusSensePin,
            vbusSensing: VbusSensing,
            ep0BufBytes: Ep0BufBytes,
            msOs20VendorCode: MsOs20VendorCode,
            bufferMemoryDomain: bufferMemoryDomain,
            irqPriority: IrqPriority,
            compiledTopology: topology,
            source: Source);
    }

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            // 1. RCC bus gate(s) + controller exclusive claim
            if (Phy == UsbPhyKind.ExternalUlpiHs)
            {
                // Strictly TWO separate RCC ResourceUse entries (never bitwise-OR CIdent):
                // [0] USB1OTGHS core bus clock (hal_periph_clk = 0u, external 60 MHz ULPI_CK)
                var coreClkCfg = new CStruct(
                    Stm32H7Providers.Rcc.ConfigType,
                    [
                        new CField("bus_group", new CIdent(Instance.BusGroupMacro, VariantHeader, Instance.BusGroupVal, CIntKind.U32)),
                        new CField("ll_bus_periph", new CIdent(Instance.BusPeriphMacro, LlBusHeader, Instance.BusPeriphVal, CIntKind.U32)),
                        new CField("hal_periph_clk", new CInt(0UL, CIntKind.U64))
                    ]);
                yield return new ResourceUse(
                    Stm32H7Providers.Rcc,
                    coreClkCfg,
                    [
                        new ResourceKey("usb-controller", Instance.Name),
                        new ResourceKey("clock", Instance.Name),
                        new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.BusPeriphVal:X}")
                    ]);

                // [1] USB1OTGHSULPI PHY bus clock (hal_periph_clk = 0u)
                var ulpiClkCfg = new CStruct(
                    Stm32H7Providers.Rcc.ConfigType,
                    [
                        new CField("bus_group", new CIdent(Instance.BusGroupMacro, VariantHeader, Instance.BusGroupVal, CIntKind.U32)),
                        new CField("ll_bus_periph", new CIdent(Instance.UlpiBusPeriphMacro, LlBusHeader, Instance.UlpiBusPeriphVal, CIntKind.U32)),
                        new CField("hal_periph_clk", new CInt(0UL, CIntKind.U64))
                    ]);
                yield return new ResourceUse(
                    Stm32H7Providers.Rcc,
                    ulpiClkCfg,
                    [
                        new ResourceKey("clock", Instance.Name + "_ULPI"),
                        new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.UlpiBusPeriphVal:X}")
                    ]);
            }
            else
            {
                // Embedded FS: single RCC gate for USB1OTGHS + RCC_PERIPHCLK_USB (48 MHz)
                var fsClkCfg = new CStruct(
                    Stm32H7Providers.Rcc.ConfigType,
                    [
                        new CField("bus_group", new CIdent(Instance.BusGroupMacro, VariantHeader, Instance.BusGroupVal, CIntKind.U32)),
                        new CField("ll_bus_periph", new CIdent(Instance.BusPeriphMacro, LlBusHeader, Instance.BusPeriphVal, CIntKind.U32)),
                        new CField("hal_periph_clk", new CIdent(Instance.PeriphClkMacro, HalHeader, Instance.PeriphClkVal, CIntKind.U64))
                    ]);
                yield return new ResourceUse(
                    Stm32H7Providers.Rcc,
                    fsClkCfg,
                    [
                        new ResourceKey("usb-controller", Instance.Name),
                        new ResourceKey("clock", Instance.Name),
                        new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.BusPeriphVal:X}")
                    ]);
            }

            // 2. GPIO pinmux resource
            var pinSpecs = new List<CValue>(16);
            var pinKeys = new List<ResourceKey>(16);

            void AddAfPin(ChipPin? pin, string signalSuffix, int pullKind = 0)
            {
                if (pin is null)
                    return;
                string sig = Instance.SignalPrefix + signalSuffix;
                uint af = TryLookupAf(pin, sig);
                pinSpecs.Add(Stm32H7Providers.BuildPinSpec(
                    pin,
                    alternate: af,
                    mode: Stm32H7GpioPinMode.AlternatePushPull,
                    pullKind: pullKind,
                    speedKind: 3)); // GPIO_SPEED_FREQ_VERY_HIGH
                pinKeys.Add(new ResourceKey("pin", pin.GpioName));
            }

            if (Phy == UsbPhyKind.ExternalUlpiHs)
            {
                AddAfPin(UlpiCk, "_ULPI_CK");
                AddAfPin(UlpiStp, "_ULPI_STP");
                AddAfPin(UlpiDir, "_ULPI_DIR");
                AddAfPin(UlpiNxt, "_ULPI_NXT");
                AddAfPin(UlpiD0, "_ULPI_D0");
                AddAfPin(UlpiD1, "_ULPI_D1");
                AddAfPin(UlpiD2, "_ULPI_D2");
                AddAfPin(UlpiD3, "_ULPI_D3");
                AddAfPin(UlpiD4, "_ULPI_D4");
                AddAfPin(UlpiD5, "_ULPI_D5");
                AddAfPin(UlpiD6, "_ULPI_D6");
                AddAfPin(UlpiD7, "_ULPI_D7");
            }
            else
            {
                AddAfPin(Dm, "_DM");
                AddAfPin(Dp, "_DP");
                AddAfPin(IdPin, "_ID", pullKind: 1);
                AddAfPin(SofPin, "_SOF");
            }

            if (VbusSensePin is { } vbusPin)
            {
                pinSpecs.Add(Stm32H7Providers.BuildPinSpec(
                    vbusPin,
                    alternate: 0u,
                    mode: Stm32H7GpioPinMode.Input,
                    pullKind: 0,
                    speedKind: 0));
                pinKeys.Add(new ResourceKey("pin", vbusPin.GpioName));
            }

            if (pinSpecs.Count > 0)
            {
                yield return new ResourceUse(
                    Stm32H7Providers.Gpio,
                    Stm32H7Providers.BuildGpioConfig(pinSpecs),
                    pinKeys);
            }

            // 3. NVIC IRQ resource (OTG_HS_IRQn = 77)
            var irqCfg = new CStruct(
                Stm32H7Providers.Irq.ConfigType,
                [
                    new CField("irqn", new CIdent(Instance.IrqMacro, HalHeader, unchecked((ulong)(long)Instance.InterruptNumber), CIntKind.I32)),
                    new CField("priority", new CInt(IrqPriority, CIntKind.U8))
                ]);
            yield return new ResourceUse(
                Stm32H7Providers.Irq,
                irqCfg,
                [new ResourceKey("irq", $"IRQ:{Instance.InterruptNumber}")]);
        }
    }

    public override CValue HwConfig
    {
        get
        {
            ushort rxFifoWords = CompiledTopology?.RxFifoWords ?? 224;
            ushort[] txWords = CompiledTopology?.TxFifoWords is { Length: > 0 } compiledTx
                ? compiledTx
                : [64];

            var txItems = new CValue[txWords.Length];
            for (int i = 0; i < txWords.Length; i++)
            {
                txItems[i] = new CInt(txWords[i], CIntKind.U16);
            }

            bool isUlpi = Phy == UsbPhyKind.ExternalUlpiHs;
            CIdent phyIdent = isUlpi
                ? new CIdent("USB_OTG_ULPI_PHY", LlUsbHeader, 1UL, CIntKind.U8)
                : new CIdent("USB_OTG_EMBEDDED_PHY", LlUsbHeader, 2UL, CIntKind.U8);
            CIdent speedIdent = isUlpi
                ? new CIdent("USBD_HS_SPEED", LlUsbHeader, 0UL, CIntKind.U8)
                : new CIdent("USBD_FS_SPEED", LlUsbHeader, 2UL, CIntKind.U8);

            return new CStruct(
                Driver.ConfigType,
                [
                    new CField("instance", new CIdent(Instance.RegisterBaseMacro, HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
                    new CField("tx_fifo_words", new CArray(U16Type, txItems)),
                    new CField("tx_fifo_count", new CInt((ulong)txWords.Length, CIntKind.U32)),
                    new CField("rx_fifo_words", new CInt(rxFifoWords, CIntKind.U16)),
                    new CField("phy_itface", phyIdent),
                    new CField("speed", speedIdent),
                    new CField("dev_endpoints", new CInt(Instance.MaxDeviceEndpoints, CIntKind.U8)),
                    new CField("vbus_sensing_enable", new CBool(VbusSensing)),
                    new CField("dma_enable", new CBool(Transport == TransportMode.Dma))
                ]);
        }
    }

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);

        if (Phy != UsbPhyKind.EmbeddedFs)
            return;

        uint fwUsbHz = plan.UsbKernelHz(Instance);
        if (!Stm32H7ClockPlan.IsUsbHzInRange(fwUsbHz))
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"USB '{Name}' ({Instance.Name}) Embedded FS PHY requires a firmware 48 MHz +/- 0.25% USB clock (UsbSource = Hsi48, Pll3Q, or Pll1Q), got {fwUsbHz} Hz.");
            return;
        }
        uint devUsbHz = Clock.HasZeroDivider() ? fwUsbHz : Clock.Plan.UsbKernelHz(Instance);
        if (devUsbHz != fwUsbHz)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"USB '{Name}' ({Instance.Name}) expects kernel clock {devUsbHz} Hz, which conflicts with firmware USB clock {fwUsbHz} Hz compiled from the main board.");
        }
    }

    internal static void ValidateAlsoSupportClock(
        Stm32H7FirmwareClockContext fwClock,
        SourceRef source,
        ValidationContext ctx)
    {
        bool hasAnyUsbDev = fwClock.AllFirmwareDevices.Any(d => d is Stm32H7UsbDevNode);
        bool hasOnlyUlpiUsbDev = hasAnyUsbDev &&
            fwClock.AllFirmwareDevices.OfType<Stm32H7UsbDevNode>().All(u => u.Phy == UsbPhyKind.ExternalUlpiHs);
        if (hasOnlyUlpiUsbDev)
            return;

        uint fwUsbHz = fwClock.Plan.UsbKerHz;
        if (!Stm32H7ClockPlan.IsUsbHzInRange(fwUsbHz))
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"Firmware.AlsoSupport includes STM32H7_USB_DEVICE (FS capable), which requires a firmware 48 MHz +/- 0.25% USB clock (UsbSource = Hsi48, Pll3Q, or Pll1Q), got {fwUsbHz} Hz.");
        }
    }

    public override void Validate(ValidationContext ctx)
    {
        base.Validate(ctx);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"USB peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u || Instance.MaxDeviceEndpoints == 0 || Instance.FifoWords == 0)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"USB peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        if (Phy == UsbPhyKind.EmbeddedFs)
        {
            if (!Instance.HasEmbeddedFsPhy)
            {
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"USB peripheral '{Instance.Name}' does not support Embedded FS PHY.");
            }
            if (Transport == TransportMode.Dma && Instance.DmaMasterId == 0u)
            {
                ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                    $"USB peripheral '{Instance.Name}' has no internal DMA master; Embedded FS PHY must use TransportMode.Irq.");
            }
        }
        else if (Phy == UsbPhyKind.ExternalUlpiHs)
        {
            if (!Instance.HasUlpiPhy)
            {
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"USB peripheral '{Instance.Name}' does not support External ULPI HS PHY.");
            }
            if (Transport != TransportMode.Dma)
            {
                ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                    $"USB device '{Name}' with External ULPI HS PHY must use TransportMode.Dma.");
            }
        }

        if (VbusSensing && VbusSensePin is null)
        {
            ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                $"USB device '{Name}' enables VbusSensing but does not specify vbusSensePin.");
        }

        var seenGpioLines = new HashSet<string>(StringComparer.Ordinal);

        void CheckDistinctAndPart(ChipPin pin, string role)
        {
            if (!ReferenceEquals(pin.Part, Part))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"Pin '{pin.Name}' ({role}) belongs to '{pin.Part.Part}', expected '{Part.Part}'.");
            }
            if (!seenGpioLines.Add(pin.GpioName))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"USB device '{Name}' reuses GPIO line '{pin.GpioName}' across multiple signals ({role}).");
            }
        }

        void ValidateAfPin(ChipPin? pin, string suffix, bool required)
        {
            string sig = Instance.SignalPrefix + suffix;
            if (pin is null)
            {
                if (required)
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"USB device '{Name}' is missing required pin for signal '{sig}'.");
                }
                return;
            }

            CheckDistinctAndPart(pin, sig);
            if (!ReferenceEquals(pin.Part, Part))
                return;

            if (!pin.Signals.Contains(sig))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"Pin '{pin.Name}' does not support signal '{sig}' on {Part.Part} ({Part.Package}).");
                return;
            }

            try
            {
                _ = pin.AlternateFunction(sig);
            }
            catch (InvalidDataException ex)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT", Stm32H7ClockPlanAdapter.StripOscfgPrefix(ex.Message));
            }
        }

        if (Phy == UsbPhyKind.ExternalUlpiHs)
        {
            ValidateAfPin(UlpiCk, "_ULPI_CK", required: true);
            ValidateAfPin(UlpiStp, "_ULPI_STP", required: true);
            ValidateAfPin(UlpiDir, "_ULPI_DIR", required: true);
            ValidateAfPin(UlpiNxt, "_ULPI_NXT", required: true);
            ValidateAfPin(UlpiD0, "_ULPI_D0", required: true);
            ValidateAfPin(UlpiD1, "_ULPI_D1", required: true);
            ValidateAfPin(UlpiD2, "_ULPI_D2", required: true);
            ValidateAfPin(UlpiD3, "_ULPI_D3", required: true);
            ValidateAfPin(UlpiD4, "_ULPI_D4", required: true);
            ValidateAfPin(UlpiD5, "_ULPI_D5", required: true);
            ValidateAfPin(UlpiD6, "_ULPI_D6", required: true);
            ValidateAfPin(UlpiD7, "_ULPI_D7", required: true);
        }
        else
        {
            ValidateAfPin(Dm, "_DM", required: true);
            ValidateAfPin(Dp, "_DP", required: true);
            ValidateAfPin(IdPin, "_ID", required: false);
            ValidateAfPin(SofPin, "_SOF", required: false);
        }

        if (VbusSensePin is { } vbusPin)
        {
            CheckDistinctAndPart(vbusPin, "VBUS");
            if (ReferenceEquals(vbusPin.Part, Part))
            {
                string vbusSig = Instance.SignalPrefix + "_VBUS";
                if (!vbusPin.Signals.Contains(vbusSig))
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"Pin '{vbusPin.Name}' does not carry signal '{vbusSig}' on {Part.Part} ({Part.Package}).");
                }
            }
        }

        if (IrqPriority is < 8 or > 15)
        {
            ctx.Error(Source, "OSCFG_IRQ_CONFLICT",
                $"USB device '{Name}' ({Instance.Name}) NVIC priority ({IrqPriority}) must be within kernel-safe range 8..15.");
        }

        if (Phy == UsbPhyKind.EmbeddedFs)
        {
            if (Clock.HasZeroDivider())
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                    $"USB device '{Name}' cannot compute 48 MHz USB clock because the clock plan contains a zero divider.");
            }
            else
            {
                try
                {
                    Clock.Plan.Validate();
                    uint usbHz = Clock.Plan.UsbKernelHz(Instance);
                    if (!Stm32H7ClockPlan.IsUsbHzInRange(usbHz))
                    {
                        ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                            $"USB device '{Name}' ({Instance.Name}) Embedded FS PHY requires 48 MHz +/- 0.25% USB clock (configure UsbSource = Hsi48, Pll3Q, or Pll1Q), got {usbHz} Hz.");
                    }
                }
                catch (InvalidDataException ex)
                {
                    ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", Stm32H7ClockPlanAdapter.StripOscfgPrefix(ex.Message));
                }
            }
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

public static class Stm32H7UsbDev
{
    public static Stm32H7UsbDevNode CreateFs(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clockPlan,
        USBPeripheral instance,
        ChipPin dm,
        ChipPin dp,
        UsbDeviceIdentity identity,
        bool vbusSensing = false,
        ChipPin? vbusSensePin = null,
        ChipPin? idPin = null,
        ChipPin? sofPin = null,
        TransportMode transport = TransportMode.Irq,
        uint ep0BufBytes = UsbDevFamily.DefaultEp0BufBytes,
        byte msOs20VendorCode = UsbDescriptorLimits.DefaultMsOs20VendorCode,
        string? bufferMemoryDomain = null,
        byte irqPriority = 8,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
    {
        ArgumentNullException.ThrowIfNull(dm);
        ArgumentNullException.ThrowIfNull(dp);

        return new Stm32H7UsbDevNode(
            name: name,
            part: part,
            clockPlan: clockPlan,
            instance: instance,
            phy: UsbPhyKind.EmbeddedFs,
            transport: transport,
            identity: identity,
            dm: dm,
            dp: dp,
            idPin: idPin,
            sofPin: sofPin,
            vbusSensePin: vbusSensePin,
            vbusSensing: vbusSensing,
            ep0BufBytes: ep0BufBytes,
            msOs20VendorCode: msOs20VendorCode,
            bufferMemoryDomain: bufferMemoryDomain,
            irqPriority: irqPriority,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);
    }

    public static Stm32H7UsbDevNode CreateUlpiHs(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clockPlan,
        USBPeripheral instance,
        ChipPin ck,
        ChipPin stp,
        ChipPin dir,
        ChipPin nxt,
        ChipPin d0,
        ChipPin d1,
        ChipPin d2,
        ChipPin d3,
        ChipPin d4,
        ChipPin d5,
        ChipPin d6,
        ChipPin d7,
        UsbDeviceIdentity identity,
        bool vbusSensing = false,
        ChipPin? vbusSensePin = null,
        TransportMode transport = TransportMode.Dma,
        uint ep0BufBytes = UsbDevFamily.DefaultEp0BufBytes,
        byte msOs20VendorCode = UsbDescriptorLimits.DefaultMsOs20VendorCode,
        string? bufferMemoryDomain = null,
        byte irqPriority = 8,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
    {
        ArgumentNullException.ThrowIfNull(ck);
        ArgumentNullException.ThrowIfNull(stp);
        ArgumentNullException.ThrowIfNull(dir);
        ArgumentNullException.ThrowIfNull(nxt);
        ArgumentNullException.ThrowIfNull(d0);
        ArgumentNullException.ThrowIfNull(d1);
        ArgumentNullException.ThrowIfNull(d2);
        ArgumentNullException.ThrowIfNull(d3);
        ArgumentNullException.ThrowIfNull(d4);
        ArgumentNullException.ThrowIfNull(d5);
        ArgumentNullException.ThrowIfNull(d6);
        ArgumentNullException.ThrowIfNull(d7);

        return new Stm32H7UsbDevNode(
            name: name,
            part: part,
            clockPlan: clockPlan,
            instance: instance,
            phy: UsbPhyKind.ExternalUlpiHs,
            transport: transport,
            identity: identity,
            ulpiCk: ck,
            ulpiStp: stp,
            ulpiDir: dir,
            ulpiNxt: nxt,
            ulpiD0: d0,
            ulpiD1: d1,
            ulpiD2: d2,
            ulpiD3: d3,
            ulpiD4: d4,
            ulpiD5: d5,
            ulpiD6: d6,
            ulpiD7: d7,
            vbusSensePin: vbusSensePin,
            vbusSensing: vbusSensing,
            ep0BufBytes: ep0BufBytes,
            msOs20VendorCode: msOs20VendorCode,
            bufferMemoryDomain: bufferMemoryDomain,
            irqPriority: irqPriority,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);
    }

    public static DriverSupport Support(
        uint maxDevices = 1,
        TransportMode transport = TransportMode.Irq,
        uint? storageBytes = null,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        UsbDevFamily.Support(
            Stm32H7UsbDevNode.DriverRef,
            maxDevices,
            transport,
            storageBytes,
            extraConfigSymbols: null,
            file: file,
            member: member);
}
