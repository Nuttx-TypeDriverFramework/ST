namespace ST.STM32.STM32H7.STM32H723;

internal sealed class Stm32H723DeviceTree : Stm32H7DeviceTree
{
    private static string H723Cmsis(int line) => $"hal/CMSIS/Device/ST/STM32H7xx/Include/stm32h723xx.h:{line}";

    internal static PartSelection Package(string part, string package, string xml, string sha256,
        string nuttxPart, int flashBytes, Action<ResourceLayer>? changes = null) =>
        new Stm32H723DeviceTree().Select(part, package, xml, sha256, nuttxPart, flashBytes,
            "cortex-m7", "arm", "armv7e-m", [],
            H723HalRoutes.ExtIrqCount, H723HalRoutes.CacheLineBytes, H723HalRoutes.AxiSramBytes,
            supportsAxiSramWorkaround: false, changes);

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

    protected override Peripheral Create(PartSelection chip, Device device, Mapping mapping)
    {
        var name = device.ToString();
        var (instanceMacro, source) = mapping;
        if (H723HalRoutes.Uarts.TryGetValue(name, out var uart))
            return new UartPeripheral(chip, name, instanceMacro, source,
                uart.Id, uart.RegisterBase, uart.Irq, uart.Rx, uart.Tx);
        if (H723HalRoutes.Spis.TryGetValue(name, out var spi))
            return new SPIPeripheral(chip, name, instanceMacro, source,
                spi.Id, spi.RegisterBase, spi.Irq, spi.Rx, spi.Tx, spi.UsesBdma,
                spi.BusGroupMacro, spi.BusGroupVal,
                spi.BusPeriphMacro, spi.BusPeriphVal,
                spi.PeriphClkMacro, spi.PeriphClkVal);
        if (H723HalRoutes.I2cs.TryGetValue(name, out var i2c))
            return new I2CPeripheral(chip, name, instanceMacro, source,
                i2c.Id, i2c.RegisterBase, i2c.EvIrq, i2c.ErIrq, i2c.Rx, i2c.Tx, i2c.UsesBdma,
                i2c.BusGroupMacro, i2c.BusGroupVal,
                i2c.BusPeriphMacro, i2c.BusPeriphVal,
                i2c.PeriphClkMacro, i2c.PeriphClkVal);
        if (H723HalRoutes.Sdmmcs.TryGetValue(name, out var sdmmc))
            return new SDMMCPeripheral(chip, name, instanceMacro, source,
                sdmmc.Id, sdmmc.RegisterBase, sdmmc.Irq, sdmmc.IdmaMasterId,
                sdmmc.BusGroupMacro, sdmmc.BusGroupVal,
                sdmmc.BusPeriphMacro, sdmmc.BusPeriphVal,
                sdmmc.PeriphClkMacro, sdmmc.PeriphClkVal);
        if (H723HalRoutes.Usbs.TryGetValue(name, out var usb))
            return new USBPeripheral(chip, name, instanceMacro, source,
                usb.Id, usb.RegisterBase, usb.RegisterBaseMacro, usb.Irq, usb.IrqMacro,
                usb.MaxDeviceEndpoints, usb.MaxHostChannels, usb.FifoWords,
                usb.HasEmbeddedFsPhy, usb.HasUlpiPhy, usb.DmaMasterId,
                usb.BusGroupMacro, usb.BusGroupVal,
                usb.BusPeriphMacro, usb.BusPeriphVal,
                usb.UlpiBusPeriphMacro, usb.UlpiBusPeriphVal,
                usb.PeriphClkMacro, usb.PeriphClkVal,
                usb.SignalPrefix);
        if (H723HalRoutes.Tims.TryGetValue(name, out var tim))
            return new TIMPeripheral(chip, name, instanceMacro, source,
                tim.Id, tim.RegisterBase, tim.MaxChannels, tim.ApbBus,
                tim.Is32Bit, tim.HasBdtr, tim.HasTrgo,
                tim.BusGroupMacro, tim.BusGroupVal,
                tim.BusPeriphMacro, tim.BusPeriphVal);
        if (H723HalRoutes.Adcs.TryGetValue(name, out var adc))
            return new ADCPeripheral(chip, name, instanceMacro, source,
                adc.Id, adc.RegisterBase, adc.Irq, adc.IrqMacro,
                adc.DmaReq, adc.DmaReqMacro, adc.UsesBdma,
                adc.IsAdc3V90, adc.MaxResBits, adc.SupportsInternal,
                adc.BusGroupMacro, adc.BusGroupVal,
                adc.BusPeriphMacro, adc.BusPeriphVal,
                adc.PeriphClkMacro, adc.PeriphClkVal);
        if (H723HalRoutes.Fdcans.TryGetValue(name, out var fdcan))
            return new FDCANPeripheral(chip, name, instanceMacro, source,
                fdcan.Id, fdcan.RegisterBase,
                fdcan.It0Irq, fdcan.It0IrqMacro,
                fdcan.It1Irq, fdcan.It1IrqMacro,
                fdcan.BusGroupMacro, fdcan.BusGroupVal,
                fdcan.BusPeriphMacro, fdcan.BusPeriphVal,
                fdcan.PeriphClkMacro, fdcan.PeriphClkVal);
        if (H723HalRoutes.Octospis.TryGetValue(name, out var ospi))
            return new OCTOSPIPeripheral(chip, name, instanceMacro, source,
                ospi.Id, ospi.RegisterBase, ospi.RegisterBaseMacro,
                ospi.XipBase, ospi.XipBaseMacro,
                ospi.Irq, ospi.IrqMacro,
                ospi.BusGroupMacro, ospi.BusGroupVal,
                ospi.BusPeriphMacro, ospi.BusPeriphVal,
                ospi.IoMgrBusPeriphMacro, ospi.IoMgrBusPeriphVal,
                ospi.PeriphClkMacro, ospi.PeriphClkVal);
        return device switch
        {
            Device.DMA1 => new DmaPeripheral(chip, name, instanceMacro, source, PartSelection.Dma1MasterId, H723HalRoutes.DmaStreamIrqs[0]),
            Device.DMA2 => new DmaPeripheral(chip, name, instanceMacro, source, PartSelection.Dma2MasterId, H723HalRoutes.DmaStreamIrqs[1]),
            Device.BDMA => new BDMAPeripheral(chip, name, instanceMacro, source, PartSelection.BdmaMasterId, H723HalRoutes.BdmaChannelIrqs),
            Device.FMC => new FMCPeripheral(chip, name, instanceMacro, source,
                H723HalRoutes.Fmc.RegisterBase, H723HalRoutes.Fmc.Irq,
                H723HalRoutes.Fmc.BusGroupMacro, H723HalRoutes.Fmc.BusGroupVal,
                H723HalRoutes.Fmc.BusPeriphMacro, H723HalRoutes.Fmc.BusPeriphVal,
                H723HalRoutes.Fmc.PeriphClkMacro, H723HalRoutes.Fmc.PeriphClkVal),
            Device.ETH => new ETHPeripheral(chip, name, instanceMacro, source,
                H723HalRoutes.Eth.RegisterBase, H723HalRoutes.Eth.Irq, H723HalRoutes.Eth.IrqMacro,
                H723HalRoutes.Eth.DmaMasterId,
                H723HalRoutes.Eth.BusGroupMacro, H723HalRoutes.Eth.BusGroupVal,
                H723HalRoutes.Eth.MacBusPeriphMacro, H723HalRoutes.Eth.MacBusPeriphVal,
                H723HalRoutes.Eth.TxBusPeriphMacro, H723HalRoutes.Eth.TxBusPeriphVal,
                H723HalRoutes.Eth.RxBusPeriphMacro, H723HalRoutes.Eth.RxBusPeriphVal),
            Device.LTDC => new LTDCPeripheral(chip, name, instanceMacro, source,
                H723HalRoutes.Ltdc.RegisterBase, H723HalRoutes.Ltdc.Irq, H723HalRoutes.Ltdc.IrqMacro,
                H723HalRoutes.Ltdc.ErIrq, H723HalRoutes.Ltdc.ErIrqMacro,
                H723HalRoutes.Ltdc.DmaMasterId,
                H723HalRoutes.Ltdc.BusGroupMacro, H723HalRoutes.Ltdc.BusGroupVal,
                H723HalRoutes.Ltdc.BusPeriphMacro, H723HalRoutes.Ltdc.BusPeriphVal,
                H723HalRoutes.Ltdc.PeriphClkMacro, H723HalRoutes.Ltdc.PeriphClkVal),
            Device.LPUART1 => new UartPeripheral(chip, name, instanceMacro, source,
                0, H723HalRoutes.Lpuart1Base, H723HalRoutes.Lpuart1Irq, null, null),
            _ => base.Create(chip, device, mapping)
        };
    }
}
