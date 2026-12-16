using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public readonly record struct SpiNvic(byte Spi = 8, byte RxDma = 8, byte TxDma = 8)
{
    public SpiNvic() : this(8, 8, 8) { }
}

public sealed record Spi : SpiBusNodeBase, IHasChildDevices, IStm32H7ClockConsumer
{
    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string SpiHeader = "<arch/chip/stm32h7_spi.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CStruct SpiDriverConfigSchema = new(
        new CType("stm32h7_spi_driver_config_t", SpiHeader),
        [
            new CField("instance", new CInt(0UL, CIntKind.UIntPtr))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_spi_driver",
        Compatible: "st,stm32h7-spi",
        Header: SpiHeader,
        ConfigSymbol: "STM32H7_SPI",
        Family: SpiFamily.Ref,
        ConfigSchema: SpiDriverConfigSchema,
        SupportedMasterMask: (1UL << (int)PartSelection.Dma1MasterId) |
                             (1UL << (int)PartSelection.Dma2MasterId) |
                             (1UL << (int)PartSelection.BdmaMasterId),
        PrivStateType: new CType("stm32h7_spi_priv_storage", SpiHeader));

    public Spi(
        string name,
        SPIPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, null, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    public SPIPeripheral Instance { get; init; }
    public required ChipPin Sck { get; init; }
    public required ChipPin Miso { get; init; }
    public required ChipPin Mosi { get; init; }
    public DuplexIo<ChipDmaStream> Transfer { get; init; } = Io.Irq;
    public PinPull PinPull { get; init; } = PinPull.None;
    public PinSpeed PinSpeed { get; init; } = PinSpeed.VeryHigh;
    public Stm32H7DmaPriority RxDmaPriority { get; init; } = Stm32H7DmaPriority.Medium;
    public Stm32H7DmaPriority TxDmaPriority { get; init; } = Stm32H7DmaPriority.Medium;
    public SpiNvic Nvic { get; init; } = new(8, 8, 8);
    public IReadOnlyList<ISpiDeviceNode> Devices { get; init; } = [];

    IEnumerable<IDeviceNode> IHasChildDevices.ChildDevices => Devices;

    private PartSelection? BoundPart { get; init; }
    private Stm32H7ClockPlan? BoundClock { get; init; }

    public PartSelection Part => BoundPart ?? Instance.Part;
    public bool IsBound => BoundClock is not null;
    public ChipDmaStream? RxDma => Transfer.Rx;
    public ChipDmaStream? TxDma => Transfer.Tx;

    public override TransportMode Transport => Transfer.Mode;
    protected override IChip Chip => Part;
    protected override uint? TxDmaMasterId => Transport == TransportMode.Dma ? TxDma?.Controller.MasterId : null;
    protected override uint? RxDmaMasterId => Transport == TransportMode.Dma ? RxDma?.Controller.MasterId : null;
    protected override ushort TxDmaAlignBytes => 1;
    protected override ushort RxDmaAlignBytes => 1;
    protected override uint TxDmaMaxStepBytes => 32768u;
    protected override uint RxDmaMaxStepBytes => 32768u;
    public override DriverRef Driver => DriverRef;

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        var clone = (Spi)base.Bind(ctx);
        if (ctx.IsRemapOnly)
            return clone;

        var part = Stm32H7BindHelpers.BindPart(ctx, Source, Name);
        var clock = Stm32H7BindHelpers.BindClock(ctx, Source, Name);
        return clone with { BoundPart = part, BoundClock = clock, Devices = [] };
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

            if (Sck is not null && Miso is not null && Mosi is not null)
            {
                var pinCfg = Stm32H7Providers.BuildGpioConfig(
                [
                    BuildSpiPinSpec(Sck, Instance.Name + "_SCK"),
                    BuildSpiPinSpec(Miso, Instance.Name + "_MISO"),
                    BuildSpiPinSpec(Mosi, Instance.Name + "_MOSI")
                ]);
                yield return new ResourceUse(
                    Stm32H7Providers.Gpio,
                    pinCfg,
                    [
                        new ResourceKey("pin", Sck.GpioName),
                        new ResourceKey("pin", Miso.GpioName),
                        new ResourceKey("pin", Mosi.GpioName)
                    ]);
            }

            if (Transport != TransportMode.Poll)
            {
                var irqCfg = new CStruct(
                    Stm32H7Providers.Irq.ConfigType,
                    [
                        new CField("irqn", new CIdent(Instance.Name + "_IRQn", HalHeader, unchecked((ulong)(long)Instance.InterruptNumber), CIntKind.I32)),
                        new CField("priority", new CInt(Nvic.Spi, CIntKind.U8))
                    ]);
                yield return new ResourceUse(
                    Stm32H7Providers.Irq,
                    irqCfg,
                    [new ResourceKey("irq", $"IRQ:{Instance.InterruptNumber}")]);
            }

            if (Transport == TransportMode.Dma)
            {
                if (RxDma is { } rxStream)
                {
                    int rxReq = Instance.HasDmaRequests ? Instance.RxDmaRequestNumber : 0;
                    yield return new ResourceUse(
                        Stm32H7Providers.Dma,
                        Stm32H7Providers.BuildDmaRoute(
                            rxStream, Instance.RxDmaRequestMacro, rxReq, RxDmaPriority, Nvic.RxDma),
                        [
                            new ResourceKey("dma-stream", $"{rxStream.Controller.Name}.{(rxStream.IsBdma ? "CH" : "S")}{rxStream.Number}"),
                            new ResourceKey("irq", $"IRQ:{rxStream.InterruptNumber}")
                        ]);
                }

                if (TxDma is { } txStream)
                {
                    int txReq = Instance.HasDmaRequests ? Instance.TxDmaRequestNumber : 0;
                    yield return new ResourceUse(
                        Stm32H7Providers.Dma,
                        Stm32H7Providers.BuildDmaRoute(
                            txStream, Instance.TxDmaRequestMacro, txReq, TxDmaPriority, Nvic.TxDma),
                        [
                            new ResourceKey("dma-stream", $"{txStream.Controller.Name}.{(txStream.IsBdma ? "CH" : "S")}{txStream.Number}"),
                            new ResourceKey("irq", $"IRQ:{txStream.InterruptNumber}")
                        ]);
                }
            }
        }
    }

    public override CValue HwConfig => new CStruct(
        Driver.ConfigType,
        [
            new CField("instance", new CIdent(Instance.InstanceMacro + "_BASE", HalHeader, Instance.RegisterBase, CIntKind.UIntPtr))
        ]);

    public override ResourceUse BuildCsPinResource(IPin csPin, bool activeLow, SourceRef ownerSource)
    {
        if (csPin is not ChipPin cp || !ReferenceEquals(cp.Part, Part))
        {
            throw new InvalidDataException(
                $"{ownerSource.File}:{ownerSource.Member} OSCFG_PIN_CONFLICT: CS pin '{csPin.Name}' does not belong to {Part.Part}.");
        }

        PinPull pull = activeLow ? PinPull.Up : PinPull.Down;
        var pinCfg = Stm32H7Providers.BuildGpioConfig(
        [
            Stm32H7Providers.BuildPinSpec(
                cp,
                alternate: 0u,
                alternateFunction: false,
                openDrain: false,
                pull: pull,
                speed: PinSpeed,
                initialHigh: activeLow)
        ]);

        return new ResourceUse(
            Stm32H7Providers.Gpio,
            pinCfg,
            [new ResourceKey("pin", cp.GpioName)]);
    }

    public override uint GetCsPinHandle(IPin csPin, bool activeLow, SourceRef ownerSource)
    {
        if (csPin is not ChipPin cp || !ReferenceEquals(cp.Part, Part))
        {
            throw new InvalidDataException(
                $"{ownerSource.File}:{ownerSource.Member} OSCFG_PIN_CONFLICT: CS pin '{csPin.Name}' does not belong to {Part.Part}.");
        }

        return ((cp.PortIndex & 0xFFu) << 8) |
               (cp.Line & 0xFFu) |
               (activeLow ? 0u : 0x10000u);
    }

    public override void ValidateCsPin(IPin csPin, SourceRef ownerSource, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(csPin);
        ArgumentNullException.ThrowIfNull(ctx);

        if (csPin is not ChipPin cp || !ReferenceEquals(cp.Part, Part))
        {
            ctx.Error(ownerSource, "OSCFG_PIN_CONFLICT",
                $"CS pin '{csPin.Name}' does not belong to chip '{Part.Part}' of SPI bus '{Name}'.");
        }
    }

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);

        var clk = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
        uint fwSpiHz = plan.SpiKernelHz(Instance);
        if (fwSpiHz == 0u)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"SPI bus '{Name}' ({Instance.Name}) requires a non-zero firmware SPI kernel clock, got 0 Hz.");
            return;
        }
        uint devSpiHz = clk.HasZeroDivider() ? fwSpiHz : clk.SpiKernelHz(Instance);
        if (devSpiHz != fwSpiHz)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"SPI bus '{Name}' ({Instance.Name}) expects kernel clock {devSpiHz} Hz, which conflicts with firmware SPI clock {fwSpiHz} Hz compiled from the main board.");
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

        if (fwClock.Plan.Pclk1Hz == 0u && fwClock.Plan.Pclk2Hz == 0u && fwClock.Plan.Pclk4Hz == 0u)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"Firmware.AlsoSupport includes {DriverRef.ConfigSymbol}, which requires non-zero APB bus clocks.");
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
                $"SPI peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Sck is null || Miso is null || Mosi is null)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT", $"SPI bus '{Name}' requires non-null Sck, Miso, and Mosi pins.");
            return;
        }

        if (Sck.GpioName == Miso.GpioName || Sck.GpioName == Mosi.GpioName || Miso.GpioName == Mosi.GpioName)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"SPI bus '{Name}' SCK, MISO, and MOSI must use distinct GPIO lines.");
        }

        foreach (var (pin, sig) in new[]
        {
            (Sck, Instance.Name + "_SCK"),
            (Miso, Instance.Name + "_MISO"),
            (Mosi, Instance.Name + "_MOSI")
        })
        {
            if (!ReferenceEquals(pin.Part, Part))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"Pin '{pin.Name}' belongs to '{pin.Part.Part}', expected '{Part.Part}'.");
                continue;
            }

            if (!pin.Signals.Contains(sig))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"Pin '{pin.Name}' does not support signal '{sig}' on {Part.Part} ({Part.Package}).");
                continue;
            }

            try
            {
                _ = pin.AlternateFunction(sig);
            }
            catch (InvalidDataException ex)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
            }
        }

        if (!Enum.IsDefined(PinPull) || !Enum.IsDefined(PinSpeed))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"SPI bus '{Name}' has an invalid GPIO electrical configuration.");
        }

        if (!Enum.IsDefined(RxDmaPriority) || !Enum.IsDefined(TxDmaPriority))
        {
            ctx.Error(Source, "OSCFG_DMA_EXHAUSTED",
                $"SPI bus '{Name}' has an invalid DMA priority.");
        }

        Stm32H7Providers.ValidateNvicPriority(ctx, Source, $"SPI bus '{Name}' {Instance.Name} IRQ NVIC priority", Nvic.Spi);

        if (Transport == TransportMode.Dma)
        {
            if (!Instance.HasDmaRequests)
            {
                ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                    $"SPI peripheral '{Instance.Name}' on {Part.Part} does not support DMA requests.");
            }

            if (RxDma is null || TxDma is null)
            {
                ctx.Error(Source, "OSCFG_DMA_EXHAUSTED",
                    $"SPI bus '{Name}' uses TransportMode.Dma and requires both rxDma and txDma streams/channels.");
            }
            else
            {
                if (!ReferenceEquals(RxDma.Controller.Part, Part) || !ReferenceEquals(TxDma.Controller.Part, Part))
                {
                    ctx.Error(Source, "OSCFG_DMA_EXHAUSTED",
                        $"SPI bus '{Name}' DMA streams/channels must belong to '{Part.Part}'.");
                }
                else if (Instance.UsesBdma)
                {
                    if (!RxDma.IsBdma || !TxDma.IsBdma)
                    {
                        ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                            $"SPI bus '{Name}' ({Instance.Name}) resides in D3 domain and requires BDMA channels, got '{RxDma.Controller.Name}' / '{TxDma.Controller.Name}'.");
                    }
                }
                else if (RxDma.IsBdma || TxDma.IsBdma ||
                         (RxDma.Controller != Part.DMA1 && RxDma.Controller != Part.DMA2) ||
                         (TxDma.Controller != Part.DMA1 && TxDma.Controller != Part.DMA2))
                {
                    ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                        $"SPI bus '{Name}' ({Instance.Name}) resides in D2 domain and requires DMA1 or DMA2 streams, got '{RxDma.Controller.Name}' / '{TxDma.Controller.Name}'.");
                }

                if (RxDma == TxDma)
                {
                    ctx.Error(Source, "OSCFG_DMA_EXHAUSTED",
                        $"SPI bus '{Name}' RX and TX must use distinct DMA streams/channels.");
                }

                Stm32H7Providers.ValidateNvicPriority(ctx, Source, $"SPI bus '{Name}' {Instance.Name} RX DMA IRQ NVIC priority", Nvic.RxDma);
                Stm32H7Providers.ValidateNvicPriority(ctx, Source, $"SPI bus '{Name}' {Instance.Name} TX DMA IRQ NVIC priority", Nvic.TxDma);
            }
        }

        if (clockPlan.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"SPI bus '{Name}' cannot compute kernel frequency because the clock plan contains a zero divider.");
        }
        else
        {
            try
            {
                clockPlan.Validate();
                uint kernelHz = clockPlan.SpiKernelHz(Instance);
                uint maxKernelHz = Instance.Name is "SPI1" or "SPI2" or "SPI3"
                    ? Part.LineProfile.MaxSpi123KernelHz
                    : Part.LineProfile.MaxSpi456KernelHz;
                if (kernelHz == 0u || kernelHz > maxKernelHz)
                {
                    ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                        $"SPI bus '{Name}' ({Instance.Name}) kernel frequency {kernelHz} Hz exceeds {Part.LineProfile.LineName} limit ({maxKernelHz} Hz).");
                }
                else if (MaxHz > 0u)
                {
                    uint minSckHz = (kernelHz + 255u) / 256u;
                    if (MaxHz < minSckHz)
                    {
                        ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                            $"SPI bus '{Name}' MaxHz ({MaxHz} Hz) is below minimum reachable SCK ({minSckHz} Hz) at kernel clock {kernelHz} Hz (/256 prescaler).");
                    }
                }
            }
            catch (InvalidDataException ex)
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
            }
        }
    }

    private CInt BuildSpiPinSpec(ChipPin pin, string signal)
    {
        uint af = 0u;
        try
        {
            af = pin.AlternateFunction(signal);
        }
        catch (InvalidDataException)
        {
        }

        return Stm32H7Providers.BuildPinSpec(
            pin,
            alternate: af,
            alternateFunction: true,
            openDrain: false,
            pull: PinPull,
            speed: PinSpeed);
    }

    public static DriverSupport Support(
        uint maxDevices = 1,
        TransportMode transport = TransportMode.Irq,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        SpiFamily.Support(DriverRef, maxDevices, transport, file, member);
}
