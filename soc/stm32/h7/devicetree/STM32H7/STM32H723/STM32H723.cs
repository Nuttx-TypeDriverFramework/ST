namespace ST.STM32.STM32H7.STM32H723;

internal sealed class Stm32H723DeviceTree : Stm32H7DeviceTree
{
    private static string H723Cmsis(int line) => $"hal/CMSIS/Device/ST/STM32H7xx/Include/stm32h723xx.h:{line}";

    internal static PartSelection Package(string part, string package, string xml, string sha256,
        string nuttxPart, int flashBytes, Action<ResourceLayer>? changes = null) =>
        new Stm32H723DeviceTree().Select(part, package, xml, sha256, nuttxPart, flashBytes,
            supportsAxiSramWorkaround: false, changes);

    protected override Stm32H7RouteTable Routes => H723HalRoutes.Table;

    protected override uint LookupAlternateFunction(ChipPin pin, string signal) =>
        H723PinAfData.Lookup(pin, signal);

    protected override bool IsFmPlusCapablePin(ChipPin pin) =>
        H723PinAfData.IsFmPlusCapablePin(pin);

    protected override void Variant(ResourceLayer layer)
    {
        layer.Add(Device.ADC3, "ADC3", H723Cmsis(2528));
        layer.Add(Device.BDMA, "BDMA", H723Cmsis(2538));
        layer.Add(Device.CORDIC, "CORDIC", H723Cmsis(2536));
        layer.Add(Device.DTS, "DTS", H723Cmsis(2463));
        layer.Add(Device.ETH, "ETH", H723Cmsis(2666));
        layer.Add(Device.FDCAN3, "FDCAN3", H723Cmsis(2452));
        layer.Add(Device.FMAC, "FMAC", H723Cmsis(2535));
        layer.Add(Device.I2C5, "I2C5", H723Cmsis(2448));
        layer.Add(Device.LPTIM4, "LPTIM4", H723Cmsis(2464));
        layer.Add(Device.LPTIM5, "LPTIM5", H723Cmsis(2465));
        layer.Add(Device.LTDC, "LTDC", H723Cmsis(2660));
        layer.Add(Device.OCTOSPI1, "OCTOSPI1", H723Cmsis(2646));
        layer.Add(Device.OCTOSPI2, "OCTOSPI2", H723Cmsis(2648));
        layer.Add(Device.OCTOSPIM, "OCTOSPIM", H723Cmsis(2650));
        layer.Add(Device.PSSI, "PSSI", H723Cmsis(2510));
        layer.Add(Device.RAMECC1, "RAMECC1", H723Cmsis(2548));
        layer.Add(Device.RAMECC2, "RAMECC2", H723Cmsis(2556));
        layer.Add(Device.RAMECC3, "RAMECC3", H723Cmsis(2561));
        layer.Add(Device.SAI4, "SAI4", H723Cmsis(2491));
        layer.Add(Device.TIM23, "TIM23", H723Cmsis(2453));
        layer.Add(Device.TIM24, "TIM24", H723Cmsis(2454));
        layer.Add(Device.UART9, "UART9", H723Cmsis(2440));
        layer.Add(Device.USART10, "USART10", H723Cmsis(2437));
    }
}
