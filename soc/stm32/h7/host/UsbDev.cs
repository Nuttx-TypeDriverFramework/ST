using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families.Usb;

namespace ST.STM32.STM32H7.Host;

public abstract record UsbPhy
{
    private UsbPhy() { }
    public abstract UsbPhyKind Kind { get; }
    public abstract TransportMode Transport { get; }

    public sealed record EmbeddedFsPhy(
        ChipPin Dm,
        ChipPin Dp,
        IrqOrDma Transfer = default, // default == TransportMode.Irq (CS1736 safe)
        ChipPin? Id = null,
        ChipPin? Sof = null) : UsbPhy
    {
        public override UsbPhyKind Kind => UsbPhyKind.EmbeddedFs;
        public override TransportMode Transport => Transfer.Mode;
    }

    public sealed record UlpiHsPhy(
        ChipPin Ck,
        ChipPin Stp,
        ChipPin Dir,
        ChipPin Nxt,
        IReadOnlyList<ChipPin> Data) : UsbPhy
    {
        public override UsbPhyKind Kind => UsbPhyKind.ExternalUlpiHs;
        public override TransportMode Transport => TransportMode.Dma; // Invariant!
    }

    public static UsbPhy EmbeddedFs(
        ChipPin dm, ChipPin dp, IrqOrDma transfer = default, ChipPin? id = null, ChipPin? sof = null) =>
        new EmbeddedFsPhy(dm, dp, transfer, id, sof);

    public static UsbPhy UlpiHs(
        ChipPin ck, ChipPin stp, ChipPin dir, ChipPin nxt, IReadOnlyList<ChipPin> data) =>
        new UlpiHsPhy(ck, stp, dir, nxt, data);
}

public sealed record UsbDev : UsbDevNodeBase, IHasChildDevices, IStm32H7ClockConsumer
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
        SupportedMasterMask: 1UL << (int)PartSelection.UsbOtgDmaMasterId,
        PrivStateType: new CType("stm32h7_usb_device_priv_storage", UsbDeviceHeader));

    public UsbDev(
        string name,
        USBPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, null, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    public USBPeripheral Instance { get; init; }
    public required UsbPhy Phy { get; init; }
    public ChipPin? VbusSense { get; init; }
    public byte IrqPriority { get; init; } = 8;
    public IReadOnlyList<IUsbFunctionNode> Functions { get; init; } = [];

    IEnumerable<IDeviceNode> IHasChildDevices.ChildDevices => Functions;

    private PartSelection? BoundPart { get; init; }
    private Stm32H7ClockPlan? BoundClock { get; init; }

    public PartSelection Part => BoundPart ?? Instance.Part;
    public bool IsBound => BoundClock is not null;
    public bool VbusSensing => VbusSense is not null;

    public override UsbPhyKind PhyKind => Phy?.Kind ?? UsbPhyKind.EmbeddedFs;
    public override TransportMode Transport => Phy?.Transport ?? TransportMode.Irq;
    public override DriverRef Driver => DriverRef;
    public override byte MaxDeviceEndpoints => Instance.MaxDeviceEndpoints;
    public override ushort TotalFifoWords => Instance.FifoWords;

    protected override IChip Chip => Part;
    protected override uint? TxDmaMasterId => Instance.DmaMasterId > 0u ? Instance.DmaMasterId : null;
    protected override uint? RxDmaMasterId => Instance.DmaMasterId > 0u ? Instance.DmaMasterId : null;
    protected override ushort TxDmaAlignBytes => 4;
    protected override ushort RxDmaAlignBytes => 4;

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        var clone = (UsbDev)base.Bind(ctx);
        if (ctx.IsRemapOnly)
            return clone;

        var part = Stm32H7BindHelpers.BindPart(ctx, Source, Name);
        var clock = Stm32H7BindHelpers.BindClock(ctx, Source, Name);
        return clone with { BoundPart = part, BoundClock = clock, Functions = [] };
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            // 1. RCC bus gate(s) + controller exclusive claim
            if (PhyKind == UsbPhyKind.ExternalUlpiHs)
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

            void AddAfPin(ChipPin? pin, string signalSuffix, PinPull pull = PinPull.None)
            {
                if (pin is null)
                    return;
                string sig = Instance.SignalPrefix + signalSuffix;
                uint af = TryLookupAf(pin, sig);
                pinSpecs.Add(Stm32H7Providers.BuildPinSpec(
                    pin,
                    alternate: af,
                    mode: Stm32H7GpioPinMode.AlternatePushPull,
                    pull: pull,
                    speed: PinSpeed.VeryHigh));
                pinKeys.Add(new ResourceKey("pin", pin.GpioName));
            }

            switch (Phy)
            {
                case UsbPhy.UlpiHsPhy ulpi:
                    AddAfPin(ulpi.Ck, "_ULPI_CK");
                    AddAfPin(ulpi.Stp, "_ULPI_STP");
                    AddAfPin(ulpi.Dir, "_ULPI_DIR");
                    AddAfPin(ulpi.Nxt, "_ULPI_NXT");
                    if (ulpi.Data is { Count: 8 })
                    {
                        for (int i = 0; i < 8; i++)
                            AddAfPin(ulpi.Data[i], $"_ULPI_D{i}");
                    }
                    break;

                case UsbPhy.EmbeddedFsPhy fs:
                    AddAfPin(fs.Dm, "_DM");
                    AddAfPin(fs.Dp, "_DP");
                    AddAfPin(fs.Id, "_ID", pull: PinPull.Up);
                    AddAfPin(fs.Sof, "_SOF");
                    break;
            }

            if (VbusSense is { } vbusPin)
            {
                pinSpecs.Add(Stm32H7Providers.BuildPinSpec(
                    vbusPin,
                    alternate: 0u,
                    mode: Stm32H7GpioPinMode.Input,
                    pull: PinPull.None,
                    speed: PinSpeed.Low));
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

            bool isUlpi = PhyKind == UsbPhyKind.ExternalUlpiHs;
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

        var clk = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
        if (PhyKind != UsbPhyKind.EmbeddedFs)
            return;

        uint fwUsbHz = plan.UsbKernelHz(Instance);
        if (!Stm32H7ClockPlan.IsUsbHzInRange(fwUsbHz))
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"USB '{Name}' ({Instance.Name}) Embedded FS PHY requires a firmware 48 MHz +/- 0.25% USB clock (UsbSource = Hsi48, Pll3Q, or Pll1Q), got {fwUsbHz} Hz.");
            return;
        }
        uint devUsbHz = clk.HasZeroDivider() ? fwUsbHz : clk.UsbKernelHz(Instance);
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
        bool hasAnyUsbDev = fwClock.AllFirmwareDevices.Any(d => d is UsbDev);
        bool hasOnlyUlpiUsbDev = hasAnyUsbDev &&
            fwClock.AllFirmwareDevices.OfType<UsbDev>().All(u => u.PhyKind == UsbPhyKind.ExternalUlpiHs);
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
        ArgumentNullException.ThrowIfNull(ctx);
        var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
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

        if (Phy is null)
        {
            ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                $"USB device '{Name}' requires a non-null UsbPhy.");
            return;
        }

        if (PhyKind == UsbPhyKind.EmbeddedFs)
        {
            if (!Instance.HasEmbeddedFsPhy)
            {
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"USB peripheral '{Instance.Name}' does not support Embedded FS PHY.");
            }
            if (Transport == TransportMode.Dma && Instance.DmaMasterId == 0u)
            {
                ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                    $"USB peripheral '{Instance.Name}' has no internal DMA master; Embedded FS PHY must use Io.Irq.");
            }
        }
        else if (PhyKind == UsbPhyKind.ExternalUlpiHs)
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
                ctx.Error(Source, "OSCFG_PIN_CONFLICT", Stm32H7ClockPlan.StripOscfgPrefix(ex.Message));
            }
        }

        switch (Phy)
        {
            case UsbPhy.UlpiHsPhy ulpi:
                ValidateAfPin(ulpi.Ck, "_ULPI_CK", required: true);
                ValidateAfPin(ulpi.Stp, "_ULPI_STP", required: true);
                ValidateAfPin(ulpi.Dir, "_ULPI_DIR", required: true);
                ValidateAfPin(ulpi.Nxt, "_ULPI_NXT", required: true);
                if (ulpi.Data is null || ulpi.Data.Count != 8)
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"USB device '{Name}' External ULPI HS PHY requires exactly 8 Data pins (D0..D7), got {ulpi.Data?.Count ?? 0}.");
                }
                else
                {
                    for (int i = 0; i < 8; i++)
                        ValidateAfPin(ulpi.Data[i], $"_ULPI_D{i}", required: true);
                }
                break;

            case UsbPhy.EmbeddedFsPhy fs:
                ValidateAfPin(fs.Dm, "_DM", required: true);
                ValidateAfPin(fs.Dp, "_DP", required: true);
                ValidateAfPin(fs.Id, "_ID", required: false);
                ValidateAfPin(fs.Sof, "_SOF", required: false);
                break;
        }

        if (VbusSense is { } vbusPin)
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

        if (PhyKind == UsbPhyKind.EmbeddedFs)
        {
            if (clockPlan.HasZeroDivider())
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                    $"USB device '{Name}' cannot compute 48 MHz USB clock because the clock plan contains a zero divider.");
            }
            else
            {
                try
                {
                    clockPlan.Validate();
                    uint usbHz = clockPlan.UsbKernelHz(Instance);
                    if (!Stm32H7ClockPlan.IsUsbHzInRange(usbHz))
                    {
                        ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                            $"USB device '{Name}' ({Instance.Name}) Embedded FS PHY requires 48 MHz +/- 0.25% USB clock (configure UsbSource = Hsi48, Pll3Q, or Pll1Q), got {usbHz} Hz.");
                    }
                }
                catch (InvalidDataException ex)
                {
                    ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", Stm32H7ClockPlan.StripOscfgPrefix(ex.Message));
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

    public static DriverSupport Support(
        uint maxDevices = 1,
        TransportMode transport = TransportMode.Irq,
        uint? storageBytes = null,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        UsbDevFamily.Support(
            DriverRef,
            maxDevices,
            transport,
            storageBytes,
            extraConfigSymbols: null,
            file: file,
            member: member);
}
