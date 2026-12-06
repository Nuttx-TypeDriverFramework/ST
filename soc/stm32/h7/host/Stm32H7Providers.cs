using CSConfig.Hardware;

namespace ST.STM32.STM32H7.Host;

public enum Stm32H7GpioPinMode
{
    Input = 0,
    OutputPushPull = 1,
    OutputOpenDrain = 2,
    AlternatePushPull = 3,
    AlternateOpenDrain = 4,
    Analog = 5
}

public enum PinPull : byte
{
    None = 0,
    Up = 1,
    Down = 2
}

public enum PinSpeed : byte
{
    Low = 0,
    Medium = 1,
    High = 2,
    VeryHigh = 3
}

public sealed record Stm32H7ProviderNode(string Symbol, string Header, ResourceKind Kind, CValue? ConfigSchema = null) : IProviderNode
{
    public CType ConfigType => new($"{Symbol}_config_t", Header);
}

public static class Stm32H7Providers
{
    internal const string VariantHeader = "<arch/chip/stm32h7_variant.h>";
    internal const string RccHeader = "<arch/chip/stm32h7_rcc.h>";
    internal const string GpioHeader = "<arch/chip/stm32h7_gpio.h>";
    internal const string IrqHeader = "<arch/chip/stm32h7_irq.h>";
    internal const string DmaHeader = "<arch/chip/stm32h7_dma.h>";
    internal const string HalHeader = "<stm32h7xx_hal.h>";
    internal const string LlBusHeader = "<stm32h7xx_ll_bus.h>";

    public const int MaxPinsPerResource = 64;

    internal static readonly CType PinSpecType = new("stm32h7_pin_spec", GpioHeader);
    internal static readonly CType DmaRouteType = new("stm32h7_dma_route_hw_config", DmaHeader);

    internal static readonly CStruct DmaRouteSchema = new(
        DmaRouteType,
        [
            new CField("controller_base", new CIdent("DMA1_BASE", HalHeader, 0x40020000UL, CIntKind.UIntPtr)),
            new CField("stream_base", new CIdent("DMA1_Stream0_BASE", HalHeader, 0x40020010UL, CIntKind.UIntPtr)),
            new CField("stream_number", new CInt(0, CIntKind.U32)),
            new CField("master_id", new CInt(PartSelection.Dma1MasterId, CIntKind.U32)),
            new CField("request", new CInt(0, CIntKind.U32)),
            new CField("priority", new CIdent("DMA_PRIORITY_LOW", HalHeader, 0UL, CIntKind.U32)),
            new CField("irqn", new CInt(0, CIntKind.I32)),
            new CField("irq_priority", new CInt(8, CIntKind.U8)),
            new CField("is_bdma", new CBool(false))
        ]);

    private static readonly CStruct RccSchema = new(
        new CType("stm32h7_rcc_config_t", RccHeader),
        [
            new CField("bus_group", new CIdent("STM32H7_LL_BUS_APB2_GRP1", VariantHeader, 7UL, CIntKind.U32)),
            new CField("ll_bus_periph", new CIdent("LL_APB2_GRP1_PERIPH_USART1", LlBusHeader, 16UL, CIntKind.U32)),
            new CField("hal_periph_clk", new CIdent("RCC_PERIPHCLK_USART1", HalHeader, 1UL, CIntKind.U64))
        ]);

    private static readonly CStruct GpioSchema = new(
        new CType("stm32h7_gpio_config_t", GpioHeader),
        [
            new CField("pins", new CArray(PinSpecType,
                Enumerable.Repeat<CValue>(new CInt(0UL, CIntKind.Hex32), MaxPinsPerResource).ToArray())),
            new CField("pin_count", new CInt((ulong)MaxPinsPerResource, CIntKind.U32))
        ]);

    private static readonly CStruct IrqSchema = new(
        new CType("stm32h7_irq_config_t", IrqHeader),
        [
            new CField("irqn", new CInt(0, CIntKind.I32)),
            new CField("priority", new CInt(8, CIntKind.U8))
        ]);

    public static Stm32H7ProviderNode Rcc { get; } = new("stm32h7_rcc", RccHeader, ResourceKind.Clock, RccSchema);
    public static Stm32H7ProviderNode Gpio { get; } = new("stm32h7_gpio", GpioHeader, ResourceKind.Pin, GpioSchema);
    public static Stm32H7ProviderNode Irq { get; } = new("stm32h7_irq", IrqHeader, ResourceKind.Irq, IrqSchema);
    public static Stm32H7ProviderNode Dma { get; } = new("stm32h7_dma", DmaHeader, ResourceKind.Dma, DmaRouteSchema);

    public static IReadOnlyList<IProviderNode> All { get; } = [Rcc, Gpio, Irq, Dma];

    internal static ulong DmaControllerBase(string controllerName) => controllerName switch
    {
        "DMA1" => 0x40020000UL,
        "DMA2" => 0x40020400UL,
        "BDMA" => 0x58025400UL,
        _ => throw new InvalidDataException($"OSCFG_DMA_EXHAUSTED: Unsupported STM32H7 DMA controller '{controllerName}'.")
    };

    internal static ulong DmaStreamBase(string controllerName, int streamNumber) =>
        controllerName == "BDMA"
            ? DmaControllerBase(controllerName) + 0x08UL + (ulong)streamNumber * 0x14UL
            : DmaControllerBase(controllerName) + 0x10UL + (ulong)streamNumber * 0x18UL;

    internal static (string Macro, ulong Value) GpioModeIdent(Stm32H7GpioPinMode mode) => mode switch
    {
        Stm32H7GpioPinMode.Input => ("GPIO_MODE_INPUT", 0UL),
        Stm32H7GpioPinMode.OutputPushPull => ("GPIO_MODE_OUTPUT_PP", 1UL),
        Stm32H7GpioPinMode.OutputOpenDrain => ("GPIO_MODE_OUTPUT_OD", 17UL),
        Stm32H7GpioPinMode.AlternatePushPull => ("GPIO_MODE_AF_PP", 2UL),
        Stm32H7GpioPinMode.AlternateOpenDrain => ("GPIO_MODE_AF_OD", 18UL),
        Stm32H7GpioPinMode.Analog => ("GPIO_MODE_ANALOG", 3UL),
        _ => throw new InvalidDataException($"OSCFG_PIN_CONFLICT: Unsupported STM32H7 GPIO pin mode '{mode}'.")
    };

    internal static (string Macro, ulong Value) GpioModeIdent(bool alternateFunction, bool openDrain) =>
        GpioModeIdent((alternateFunction, openDrain) switch
        {
            (true, false) => Stm32H7GpioPinMode.AlternatePushPull,
            (true, true) => Stm32H7GpioPinMode.AlternateOpenDrain,
            (false, false) => Stm32H7GpioPinMode.OutputPushPull,
            (false, true) => Stm32H7GpioPinMode.OutputOpenDrain
        });

    internal static (string Macro, ulong Value) GpioPullIdent(PinPull pull) => pull switch
    {
        PinPull.None => ("GPIO_NOPULL", 0UL),
        PinPull.Down => ("GPIO_PULLDOWN", 2UL),
        _ => ("GPIO_PULLUP", 1UL)
    };

    internal static (string Macro, ulong Value) GpioSpeedIdent(PinSpeed speed) => speed switch
    {
        PinSpeed.Low => ("GPIO_SPEED_FREQ_LOW", 0UL),
        PinSpeed.Medium => ("GPIO_SPEED_FREQ_MEDIUM", 1UL),
        PinSpeed.High => ("GPIO_SPEED_FREQ_HIGH", 2UL),
        _ => ("GPIO_SPEED_FREQ_VERY_HIGH", 3UL)
    };

    internal static (string Macro, ulong Value) DmaPriorityIdent(Stm32H7DmaPriority priority) => priority switch
    {
        Stm32H7DmaPriority.Medium => ("DMA_PRIORITY_MEDIUM", 0x10000UL),
        Stm32H7DmaPriority.High => ("DMA_PRIORITY_HIGH", 0x20000UL),
        Stm32H7DmaPriority.VeryHigh => ("DMA_PRIORITY_VERY_HIGH", 0x30000UL),
        _ => ("DMA_PRIORITY_LOW", 0UL)
    };

    public static CInt BuildPinSpec(
        ChipPin pin,
        uint alternate,
        Stm32H7GpioPinMode mode,
        PinPull pull,
        PinSpeed speed,
        bool initialHigh = false,
        bool? closeAnalogSwitch = null) =>
        new(Stm32H7PinSpec.Pack(pin, alternate, mode, pull, speed, initialHigh, closeAnalogSwitch),
            CIntKind.Hex32);

    public static CInt BuildPinSpec(
        ChipPin pin,
        uint alternate,
        bool alternateFunction,
        bool openDrain,
        PinPull pull,
        PinSpeed speed,
        bool initialHigh = false,
        bool? closeAnalogSwitch = null) =>
        BuildPinSpec(
            pin,
            alternate,
            (alternateFunction, openDrain) switch
            {
                (true, false) => Stm32H7GpioPinMode.AlternatePushPull,
                (true, true) => Stm32H7GpioPinMode.AlternateOpenDrain,
                (false, false) => Stm32H7GpioPinMode.OutputPushPull,
                (false, true) => Stm32H7GpioPinMode.OutputOpenDrain
            },
            pull,
            speed,
            initialHigh,
            closeAnalogSwitch);

    public static CStruct BuildGpioConfig(IReadOnlyList<CValue> pinSpecs) =>
        new(
            Gpio.ConfigType,
            [
                new CField("pins", new CArray(PinSpecType, pinSpecs)),
                new CField("pin_count", new CInt((ulong)pinSpecs.Count, CIntKind.U32))
            ]);

    internal static CStruct BuildDmaRoute(
        ChipDmaStream stream,
        string requestMacro,
        int requestNumber,
        Stm32H7DmaPriority priority,
        byte irqPriority)
    {
        string ctrlName = stream.Controller.Name;
        bool isBdma = stream.Controller.IsBdma;
        string streamMacro = isBdma ? $"{ctrlName}_Channel{stream.Number}_BASE" : $"{ctrlName}_Stream{stream.Number}_BASE";
        string irqnMacro = isBdma ? $"{ctrlName}_Channel{stream.Number}_IRQn" : $"{ctrlName}_Stream{stream.Number}_IRQn";
        var (prioMacro, prioVal) = DmaPriorityIdent(priority);
        return new CStruct(
            DmaRouteType,
            [
                new CField("controller_base", new CIdent(stream.Controller.InstanceMacro + "_BASE", HalHeader, DmaControllerBase(ctrlName), CIntKind.UIntPtr)),
                new CField("stream_base", new CIdent(streamMacro, HalHeader, DmaStreamBase(ctrlName, stream.Number), CIntKind.UIntPtr)),
                new CField("stream_number", new CInt((ulong)stream.Number, CIntKind.U32)),
                new CField("master_id", new CInt(stream.Controller.MasterId, CIntKind.U32)),
                new CField("request", new CIdent(requestMacro, HalHeader, (ulong)Math.Max(0, requestNumber), CIntKind.U32)),
                new CField("priority", new CIdent(prioMacro, HalHeader, prioVal, CIntKind.U32)),
                new CField("irqn", new CIdent(irqnMacro, HalHeader, unchecked((ulong)(long)stream.InterruptNumber), CIntKind.I32)),
                new CField("irq_priority", new CInt(irqPriority, CIntKind.U8)),
                new CField("is_bdma", new CBool(isBdma))
            ]);
    }
}
