namespace ST.STM32.STM32H7.STM32H743;

internal sealed class Stm32H743DeviceTree : Stm32H7DeviceTree
{
    private static string H743Cmsis(int line) => $"hal/CMSIS/Device/ST/STM32H7xx/Include/stm32h743xx.h:{line}";

    internal static PartSelection Package(string part, string package, string xml, string sha256,
        string nuttxPart, int flashBytes, Action<ResourceLayer>? changes = null) =>
        new Stm32H743DeviceTree().Select(part, package, xml, sha256, nuttxPart, flashBytes,
            supportsAxiSramWorkaround: false, changes);

    internal static PartSelection PackageFromDatasheet(string part, string package, string datasheetRef,
        string nuttxPart, int flashBytes, ChipPinData[] bondout, Action<ResourceLayer>? changes = null) =>
        new Stm32H743DeviceTree().SelectFromDatasheet(part, package, datasheetRef, nuttxPart, flashBytes,
            bondout, supportsAxiSramWorkaround: false, changes);

    protected override Stm32H7RouteTable Routes => H743HalRoutes.Table;

    protected override uint LookupAlternateFunction(ChipPin pin, string signal) =>
        H743PinAfData.Lookup(pin, signal);

    protected override bool IsFmPlusCapablePin(ChipPin pin) =>
        H743PinAfData.IsFmPlusCapablePin(pin);

    protected override void Variant(ResourceLayer layer)
    {
        layer.Add(Device.ADC3, "ADC3", H743Cmsis(2540));
        layer.Add(Device.BDMA, "BDMA", H743Cmsis(2548));
        layer.Add(Device.ETH, "ETH", H743Cmsis(2675));
        layer.Add(Device.GPIOI, "GPIOI", H743Cmsis(2534));
        layer.Add(Device.HRTIM1, "HRTIM1", H743Cmsis(2497));
        layer.Add(Device.JPEG, "JPEG", H743Cmsis(2668));
        layer.Add(Device.LPTIM4, "LPTIM4", H743Cmsis(2464));
        layer.Add(Device.LPTIM5, "LPTIM5", H743Cmsis(2465));
        layer.Add(Device.LTDC, "LTDC", H743Cmsis(2669));
        layer.Add(Device.QUADSPI, "QUADSPI", H743Cmsis(2658));
        layer.Add(Device.RAMECC1, "RAMECC1", H743Cmsis(2558));
        layer.Add(Device.RAMECC2, "RAMECC2", H743Cmsis(2566));
        layer.Add(Device.RAMECC3, "RAMECC3", H743Cmsis(2571));
        layer.Add(Device.SAI2, "SAI2", H743Cmsis(2489));
        layer.Add(Device.SAI3, "SAI3", H743Cmsis(2490));
        layer.Add(Device.SAI4, "SAI4", H743Cmsis(2491));
        layer.Add(Device.USB2_OTG_FS, "USB2_OTG_FS", H743Cmsis(2688));
    }
}
