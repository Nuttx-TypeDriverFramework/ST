namespace ST.STM32.STM32H7.STM32H743;

internal sealed class Stm32H743DeviceTree : Stm32H7DeviceTree
{
    private static string H743Cmsis(int line) => $"hal/CMSIS/Device/ST/STM32H7xx/Include/stm32h743xx.h:{line}";

    internal static PartSelection Package(string part, string package, string sourceDoc, string sourceSha256,
        string nuttxPart, int flashBytes, ChipPinData[] bondout, Action<ResourceLayer>? changes = null) =>
        new Stm32H743DeviceTree().SelectWithBondout(part, package, sourceDoc, sourceSha256, nuttxPart, flashBytes,
            "cortex-m7", "arm", "armv7e-m", [],
            H743HalRoutes.ExtIrqCount, H743HalRoutes.CacheLineBytes, H743HalRoutes.AxiSramBytes,
            supportsAxiSramWorkaround: false, bondout, changes,
            d2Sram12Bytes: H743HalRoutes.D2Sram12Bytes,
            d2Sram3Bytes: H743HalRoutes.D2Sram3Bytes,
            d3Sram4Bytes: H743HalRoutes.D3Sram4Bytes);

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

    protected override Peripheral Create(PartSelection chip, Device device, Mapping mapping)
    {
        var name = device.ToString();
        var (instanceMacro, source) = mapping;
        if (H743HalRoutes.Uarts.TryGetValue(name, out var uart))
            return new UartPeripheral(chip, name, instanceMacro, source,
                uart.Id, uart.RegisterBase, uart.Irq, uart.Rx, uart.Tx);
        if (H743HalRoutes.Spis.TryGetValue(name, out var spi))
            return new SPIPeripheral(chip, name, instanceMacro, source,
                spi.Id, spi.RegisterBase, spi.Irq, spi.Rx, spi.Tx, spi.UsesBdma,
                spi.BusGroupMacro, spi.BusGroupVal,
                spi.BusPeriphMacro, spi.BusPeriphVal,
                spi.PeriphClkMacro, spi.PeriphClkVal);
        if (H743HalRoutes.I2cs.TryGetValue(name, out var i2c))
            return new I2CPeripheral(chip, name, instanceMacro, source,
                i2c.Id, i2c.RegisterBase, i2c.EvIrq, i2c.ErIrq, i2c.Rx, i2c.Tx, i2c.UsesBdma,
                i2c.BusGroupMacro, i2c.BusGroupVal,
                i2c.BusPeriphMacro, i2c.BusPeriphVal,
                i2c.PeriphClkMacro, i2c.PeriphClkVal);
        if (H743HalRoutes.Sdmmcs.TryGetValue(name, out var sdmmc))
            return new SDMMCPeripheral(chip, name, instanceMacro, source,
                sdmmc.Id, sdmmc.RegisterBase, sdmmc.Irq, sdmmc.IdmaMasterId,
                sdmmc.BusGroupMacro, sdmmc.BusGroupVal,
                sdmmc.BusPeriphMacro, sdmmc.BusPeriphVal,
                sdmmc.PeriphClkMacro, sdmmc.PeriphClkVal);
        if (H743HalRoutes.Usbs.TryGetValue(name, out var usb))
            return new USBPeripheral(chip, name, instanceMacro, source,
                usb.Id, usb.RegisterBase, usb.RegisterBaseMacro, usb.Irq, usb.IrqMacro,
                usb.MaxDeviceEndpoints, usb.MaxHostChannels, usb.FifoWords,
                usb.HasEmbeddedFsPhy, usb.HasUlpiPhy, usb.DmaMasterId,
                usb.BusGroupMacro, usb.BusGroupVal,
                usb.BusPeriphMacro, usb.BusPeriphVal,
                usb.UlpiBusPeriphMacro, usb.UlpiBusPeriphVal,
                usb.PeriphClkMacro, usb.PeriphClkVal,
                usb.SignalPrefix);
        if (H743HalRoutes.Tims.TryGetValue(name, out var tim))
            return new TIMPeripheral(chip, name, instanceMacro, source,
                tim.Id, tim.RegisterBase, tim.MaxChannels, tim.ApbBus,
                tim.Is32Bit, tim.HasBdtr, tim.HasTrgo,
                tim.BusGroupMacro, tim.BusGroupVal,
                tim.BusPeriphMacro, tim.BusPeriphVal);
        if (H743HalRoutes.Adcs.TryGetValue(name, out var adc))
            return new ADCPeripheral(chip, name, instanceMacro, source,
                adc.Id, adc.RegisterBase, adc.Irq, adc.IrqMacro,
                adc.DmaReq, adc.DmaReqMacro, adc.UsesBdma,
                adc.IsAdc3V90, adc.MaxResBits, adc.SupportsInternal,
                adc.BusGroupMacro, adc.BusGroupVal,
                adc.BusPeriphMacro, adc.BusPeriphVal,
                adc.PeriphClkMacro, adc.PeriphClkVal);
        if (H743HalRoutes.Fdcans.TryGetValue(name, out var fdcan))
            return new FDCANPeripheral(chip, name, instanceMacro, source,
                fdcan.Id, fdcan.RegisterBase,
                fdcan.It0Irq, fdcan.It0IrqMacro,
                fdcan.It1Irq, fdcan.It1IrqMacro,
                fdcan.BusGroupMacro, fdcan.BusGroupVal,
                fdcan.BusPeriphMacro, fdcan.BusPeriphVal,
                fdcan.PeriphClkMacro, fdcan.PeriphClkVal);
        return device switch
        {
            Device.DMA1 => new DmaPeripheral(chip, name, instanceMacro, source, PartSelection.Dma1MasterId, H743HalRoutes.DmaStreamIrqs[0]),
            Device.DMA2 => new DmaPeripheral(chip, name, instanceMacro, source, PartSelection.Dma2MasterId, H743HalRoutes.DmaStreamIrqs[1]),
            Device.BDMA => new BDMAPeripheral(chip, name, instanceMacro, source, PartSelection.BdmaMasterId, H743HalRoutes.BdmaChannelIrqs),
            Device.FMC => new FMCPeripheral(chip, name, instanceMacro, source,
                H743HalRoutes.Fmc.RegisterBase, H743HalRoutes.Fmc.Irq,
                H743HalRoutes.Fmc.BusGroupMacro, H743HalRoutes.Fmc.BusGroupVal,
                H743HalRoutes.Fmc.BusPeriphMacro, H743HalRoutes.Fmc.BusPeriphVal,
                H743HalRoutes.Fmc.PeriphClkMacro, H743HalRoutes.Fmc.PeriphClkVal),
            Device.LTDC => new LTDCPeripheral(chip, name, instanceMacro, source,
                H743HalRoutes.Ltdc.RegisterBase, H743HalRoutes.Ltdc.Irq, H743HalRoutes.Ltdc.IrqMacro,
                H743HalRoutes.Ltdc.ErIrq, H743HalRoutes.Ltdc.ErIrqMacro,
                H743HalRoutes.Ltdc.DmaMasterId,
                H743HalRoutes.Ltdc.BusGroupMacro, H743HalRoutes.Ltdc.BusGroupVal,
                H743HalRoutes.Ltdc.BusPeriphMacro, H743HalRoutes.Ltdc.BusPeriphVal,
                H743HalRoutes.Ltdc.PeriphClkMacro, H743HalRoutes.Ltdc.PeriphClkVal),
            Device.ETH => new ETHPeripheral(chip, name, instanceMacro, source,
                H743HalRoutes.Eth.RegisterBase, H743HalRoutes.Eth.Irq, H743HalRoutes.Eth.IrqMacro,
                H743HalRoutes.Eth.DmaMasterId,
                H743HalRoutes.Eth.BusGroupMacro, H743HalRoutes.Eth.BusGroupVal,
                H743HalRoutes.Eth.MacBusPeriphMacro, H743HalRoutes.Eth.MacBusPeriphVal,
                H743HalRoutes.Eth.TxBusPeriphMacro, H743HalRoutes.Eth.TxBusPeriphVal,
                H743HalRoutes.Eth.RxBusPeriphMacro, H743HalRoutes.Eth.RxBusPeriphVal),
            Device.LPUART1 => new UartPeripheral(chip, name, instanceMacro, source,
                0, H743HalRoutes.Lpuart1Base, H743HalRoutes.Lpuart1Irq, null, null),
            _ => base.Create(chip, device, mapping)
        };
    }
}
