namespace ST.STM32.STM32H7;

internal abstract class Stm32H7DeviceTree
{
    protected static string FamilyCmsis(int line) => $"hal/CMSIS/Device/ST/STM32H7xx/Include/stm32h7xx.h:{line}";

    private static void Family(ResourceLayer layer)
    {
        layer.Add(Device.ADC1, "ADC1", FamilyCmsis(2526));
        layer.Add(Device.ADC2, "ADC2", FamilyCmsis(2527));
        layer.Add(Device.CEC, "CEC", FamilyCmsis(2455));
        layer.Add(Device.COMP1, "COMP1", FamilyCmsis(2469));
        layer.Add(Device.COMP2, "COMP2", FamilyCmsis(2470));
        layer.Add(Device.CRC, "CRC", FamilyCmsis(2513));
        layer.Add(Device.CRS, "CRS", FamilyCmsis(2441));
        layer.Add(Device.DAC1, "DAC1", FamilyCmsis(2458));
        layer.Add(Device.DBGMCU, "DBGMCU", FamilyCmsis(2655));
        layer.Add(Device.DCMI, "DCMI", FamilyCmsis(2509));
        layer.Add(Device.DFSDM1, "DFSDM1_Channel0", FamilyCmsis(2496));
        layer.Add(Device.DMA1, "DMA1", FamilyCmsis(2598));
        layer.Add(Device.DMA2, "DMA2", FamilyCmsis(2588));
        layer.Add(Device.DMA2D, "DMA2D", FamilyCmsis(2508));
        layer.Add(Device.DMAMUX1, "DMAMUX1", FamilyCmsis(2609));
        layer.Add(Device.DMAMUX2, "DMAMUX2", FamilyCmsis(2565));
        layer.Add(Device.EXTI, "EXTI", FamilyCmsis(2477));
        layer.Add(Device.FDCAN1, "FDCAN1", FamilyCmsis(2449));
        layer.Add(Device.FDCAN2, "FDCAN2", FamilyCmsis(2450));
        layer.Add(Device.FLASH, "FLASH", FamilyCmsis(2512));
        layer.Add(Device.FMC, "FMC_Bank1_R", FamilyCmsis(2640));
        layer.Add(Device.GPIOA, "GPIOA", FamilyCmsis(2515));
        layer.Add(Device.GPIOB, "GPIOB", FamilyCmsis(2516));
        layer.Add(Device.GPIOC, "GPIOC", FamilyCmsis(2517));
        layer.Add(Device.GPIOD, "GPIOD", FamilyCmsis(2518));
        layer.Add(Device.GPIOE, "GPIOE", FamilyCmsis(2519));
        layer.Add(Device.GPIOF, "GPIOF", FamilyCmsis(2520));
        layer.Add(Device.GPIOG, "GPIOG", FamilyCmsis(2521));
        layer.Add(Device.GPIOH, "GPIOH", FamilyCmsis(2522));
        layer.Add(Device.GPIOJ, "GPIOJ", FamilyCmsis(2523));
        layer.Add(Device.GPIOK, "GPIOK", FamilyCmsis(2524));
        layer.Add(Device.HSEM, "HSEM", FamilyCmsis(2657));
        layer.Add(Device.I2C1, "I2C1", FamilyCmsis(2444));
        layer.Add(Device.I2C2, "I2C2", FamilyCmsis(2445));
        layer.Add(Device.I2C3, "I2C3", FamilyCmsis(2446));
        layer.Add(Device.I2C4, "I2C4", FamilyCmsis(2447));
        layer.Add(Device.IWDG1, "IWDG1", FamilyCmsis(2428));
        layer.Add(Device.LPTIM1, "LPTIM1", FamilyCmsis(2456));
        layer.Add(Device.LPTIM2, "LPTIM2", FamilyCmsis(2461));
        layer.Add(Device.LPTIM3, "LPTIM3", FamilyCmsis(2462));
        layer.Add(Device.LPUART1, "LPUART1", FamilyCmsis(2459));
        layer.Add(Device.MDIOS, "MDIOS", FamilyCmsis(2664));
        layer.Add(Device.MDMA, "MDMA", FamilyCmsis(2667));
        layer.Add(Device.OPAMP, "OPAMP", FamilyCmsis(2472));
        layer.Add(Device.OPAMP1, "OPAMP1", FamilyCmsis(2473));
        layer.Add(Device.OPAMP2, "OPAMP2", FamilyCmsis(2474));
        layer.Add(Device.PWR, "PWR", FamilyCmsis(2457));
        layer.Add(Device.RCC, "RCC", FamilyCmsis(2511));
        layer.Add(Device.RNG, "RNG", FamilyCmsis(2532));
        layer.Add(Device.RTC, "RTC", FamilyCmsis(2424));
        layer.Add(Device.SAI1, "SAI1", FamilyCmsis(2488));
        layer.Add(Device.SDMMC1, "SDMMC1", FamilyCmsis(2652));
        layer.Add(Device.SDMMC2, "SDMMC2", FamilyCmsis(2533));
        layer.Add(Device.SPDIFRX, "SPDIFRX", FamilyCmsis(2495));
        layer.Add(Device.SPI1, "SPI1", FamilyCmsis(2481));
        layer.Add(Device.SPI2, "SPI2", FamilyCmsis(2429));
        layer.Add(Device.SPI3, "SPI3", FamilyCmsis(2430));
        layer.Add(Device.SPI4, "SPI4", FamilyCmsis(2431));
        layer.Add(Device.SPI5, "SPI5", FamilyCmsis(2432));
        layer.Add(Device.SPI6, "SPI6", FamilyCmsis(2433));
        layer.Add(Device.SWPMI1, "SWPMI1", FamilyCmsis(2460));
        layer.Add(Device.SYSCFG, "SYSCFG", FamilyCmsis(2467));
        layer.Add(Device.TIM1, "TIM1", FamilyCmsis(2480));
        layer.Add(Device.TIM12, "TIM12", FamilyCmsis(2484));
        layer.Add(Device.TIM13, "TIM13", FamilyCmsis(2421));
        layer.Add(Device.TIM14, "TIM14", FamilyCmsis(2422));
        layer.Add(Device.TIM15, "TIM15", FamilyCmsis(2485));
        layer.Add(Device.TIM16, "TIM16", FamilyCmsis(2486));
        layer.Add(Device.TIM17, "TIM17", FamilyCmsis(2487));
        layer.Add(Device.TIM2, "TIM2", FamilyCmsis(2415));
        layer.Add(Device.TIM3, "TIM3", FamilyCmsis(2416));
        layer.Add(Device.TIM4, "TIM4", FamilyCmsis(2417));
        layer.Add(Device.TIM5, "TIM5", FamilyCmsis(2418));
        layer.Add(Device.TIM6, "TIM6", FamilyCmsis(2419));
        layer.Add(Device.TIM7, "TIM7", FamilyCmsis(2420));
        layer.Add(Device.TIM8, "TIM8", FamilyCmsis(2482));
        layer.Add(Device.UART4, "UART4", FamilyCmsis(2442));
        layer.Add(Device.UART5, "UART5", FamilyCmsis(2443));
        layer.Add(Device.UART7, "UART7", FamilyCmsis(2438));
        layer.Add(Device.UART8, "UART8", FamilyCmsis(2439));
        layer.Add(Device.USART1, "USART1", FamilyCmsis(2483));
        layer.Add(Device.USART2, "USART2", FamilyCmsis(2434));
        layer.Add(Device.USART3, "USART3", FamilyCmsis(2435));
        layer.Add(Device.USART6, "USART6", FamilyCmsis(2436));
        layer.Add(Device.USB1_OTG_HS, "USB1_OTG_HS", FamilyCmsis(2686));
        layer.Add(Device.VREFBUF, "VREFBUF", FamilyCmsis(2423));
        layer.Add(Device.WWDG1, "WWDG1", FamilyCmsis(2425));
    }

    protected abstract Stm32H7RouteTable Routes { get; }
    protected abstract void Variant(ResourceLayer layer);
    protected abstract uint LookupAlternateFunction(ChipPin pin, string signal);
    protected virtual bool IsFmPlusCapablePin(ChipPin pin) => false;

    protected PartSelection Select(string part, string package, string xml, string sha256,
        string nuttxPart, int flashBytes, bool supportsAxiSramWorkaround = false,
        Action<ResourceLayer>? packageChanges = null) =>
        SelectWithBondout(part, package, BondoutSourceKind.VendorXml, xml, sha256, nuttxPart, flashBytes,
            VendorBondout.Read(xml, package, flashBytes, sha256),
            supportsAxiSramWorkaround, packageChanges);

    protected PartSelection SelectFromDatasheet(string part, string package, string datasheetRef,
        string nuttxPart, int flashBytes, ChipPinData[] gpio,
        bool supportsAxiSramWorkaround = false, Action<ResourceLayer>? packageChanges = null) =>
        SelectWithBondout(part, package, BondoutSourceKind.DatasheetTable, datasheetRef, sourceSha256: null,
            nuttxPart, flashBytes, gpio, supportsAxiSramWorkaround, packageChanges);

    private PartSelection SelectWithBondout(string part, string package, BondoutSourceKind sourceKind,
        string sourceDocument, string? sourceSha256,
        string nuttxPart, int flashBytes, ChipPinData[] gpio,
        bool supportsAxiSramWorkaround = false, Action<ResourceLayer>? packageChanges = null)
    {
        var routes = Routes;
        var mappings = new Dictionary<Device, Mapping>();
        Family(new(mappings, "STM32H7"));
        Variant(new(mappings, GetType().Name));
        packageChanges?.Invoke(new(mappings, part));
        return new(part, package, sourceKind, sourceDocument, sourceSha256, nuttxPart, flashBytes,
            "cortex-m7", "arm", "armv7e-m", [],
            routes.ExtIrqCount, routes.CacheLineBytes, routes.AxiSramBytes, supportsAxiSramWorkaround,
            routes.LineProfile,
            LookupAlternateFunction,
            chip => mappings.Select(pair => Create(chip, pair.Key, pair.Value)).ToArray(),
            gpio,
            d2Sram12Bytes: routes.D2Sram12Bytes,
            d2Sram3Bytes: routes.D2Sram3Bytes,
            d3Sram4Bytes: routes.D3Sram4Bytes,
            isFmPlusCapablePin: IsFmPlusCapablePin);
    }

    protected virtual Peripheral Create(PartSelection chip, Device device, Mapping mapping)
    {
        var name = device.ToString();
        var (instanceMacro, source) = mapping;
        var routes = Routes;
        if (routes.Uarts.TryGetValue(name, out var uart))
            return new UartPeripheral(chip, name, instanceMacro, source,
                uart.Id, uart.RegisterBase, uart.Irq, uart.Rx, uart.Tx,
                uart.ClockMuxGroup,
                uart.BusGroupMacro, uart.BusGroupVal,
                uart.BusPeriphMacro, uart.BusPeriphVal,
                uart.PeriphClkMacro, uart.PeriphClkVal,
                uart.UsesBdma);
        if (routes.Spis.TryGetValue(name, out var spi))
            return new SPIPeripheral(chip, name, instanceMacro, source,
                spi.Id, spi.RegisterBase, spi.Irq, spi.Rx, spi.Tx, spi.UsesBdma,
                spi.BusGroupMacro, spi.BusGroupVal,
                spi.BusPeriphMacro, spi.BusPeriphVal,
                spi.PeriphClkMacro, spi.PeriphClkVal);
        if (routes.I2cs.TryGetValue(name, out var i2c))
            return new I2CPeripheral(chip, name, instanceMacro, source,
                i2c.Id, i2c.RegisterBase, i2c.EvIrq, i2c.ErIrq, i2c.Rx, i2c.Tx, i2c.UsesBdma,
                i2c.BusGroupMacro, i2c.BusGroupVal,
                i2c.BusPeriphMacro, i2c.BusPeriphVal,
                i2c.PeriphClkMacro, i2c.PeriphClkVal);
        if (routes.Sdmmcs.TryGetValue(name, out var sdmmc))
            return new SDMMCPeripheral(chip, name, instanceMacro, source,
                sdmmc.Id, sdmmc.RegisterBase, sdmmc.Irq, sdmmc.IdmaMasterId,
                sdmmc.BusGroupMacro, sdmmc.BusGroupVal,
                sdmmc.BusPeriphMacro, sdmmc.BusPeriphVal,
                sdmmc.PeriphClkMacro, sdmmc.PeriphClkVal);
        if (routes.Usbs.TryGetValue(name, out var usb))
            return new USBPeripheral(chip, name, instanceMacro, source,
                usb.Id, usb.RegisterBase, usb.RegisterBaseMacro, usb.Irq, usb.IrqMacro,
                usb.MaxDeviceEndpoints, usb.MaxHostChannels, usb.FifoWords,
                usb.HasEmbeddedFsPhy, usb.HasUlpiPhy, usb.DmaMasterId,
                usb.BusGroupMacro, usb.BusGroupVal,
                usb.BusPeriphMacro, usb.BusPeriphVal,
                usb.UlpiBusPeriphMacro, usb.UlpiBusPeriphVal,
                usb.PeriphClkMacro, usb.PeriphClkVal,
                usb.SignalPrefix);
        if (routes.Tims.TryGetValue(name, out var tim))
            return new TIMPeripheral(chip, name, instanceMacro, source,
                tim.Id, tim.RegisterBase, tim.MaxChannels, tim.ApbBus,
                tim.Is32Bit, tim.HasBdtr, tim.HasTrgo,
                tim.BusGroupMacro, tim.BusGroupVal,
                tim.BusPeriphMacro, tim.BusPeriphVal,
                tim.UpdateIrq, tim.UpdateIrqMacro, tim.CcIrq, tim.CcIrqMacro,
                tim.HasEncoder, tim.HasSlaveMode);
        if (routes.Adcs.TryGetValue(name, out var adc))
            return new ADCPeripheral(chip, name, instanceMacro, source,
                adc.Id, adc.RegisterBase, adc.Irq, adc.IrqMacro,
                adc.DmaReq, adc.DmaReqMacro, adc.UsesBdma,
                adc.IsAdc3V90, adc.MaxResBits, adc.SupportsInternal,
                adc.BusGroupMacro, adc.BusGroupVal,
                adc.BusPeriphMacro, adc.BusPeriphVal,
                adc.PeriphClkMacro, adc.PeriphClkVal);
        if (routes.Fdcans.TryGetValue(name, out var fdcan))
            return new FDCANPeripheral(chip, name, instanceMacro, source,
                fdcan.Id, fdcan.RegisterBase,
                fdcan.It0Irq, fdcan.It0IrqMacro,
                fdcan.It1Irq, fdcan.It1IrqMacro,
                fdcan.BusGroupMacro, fdcan.BusGroupVal,
                fdcan.BusPeriphMacro, fdcan.BusPeriphVal,
                fdcan.PeriphClkMacro, fdcan.PeriphClkVal);
        if (routes.Octospis.TryGetValue(name, out var ospi))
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
            Device.DMA1 => new DmaPeripheral(chip, name, instanceMacro, source, PartSelection.Dma1MasterId, routes.DmaStreamIrqs[0]),
            Device.DMA2 => new DmaPeripheral(chip, name, instanceMacro, source, PartSelection.Dma2MasterId, routes.DmaStreamIrqs[1]),
            Device.BDMA => new BDMAPeripheral(chip, name, instanceMacro, source, PartSelection.BdmaMasterId, routes.BdmaChannelIrqs),
            Device.FMC => new FMCPeripheral(chip, name, instanceMacro, source,
                routes.Fmc.RegisterBase, routes.Fmc.Irq,
                routes.Fmc.BusGroupMacro, routes.Fmc.BusGroupVal,
                routes.Fmc.BusPeriphMacro, routes.Fmc.BusPeriphVal,
                routes.Fmc.PeriphClkMacro, routes.Fmc.PeriphClkVal),
            Device.ETH => new ETHPeripheral(chip, name, instanceMacro, source,
                routes.Eth.RegisterBase, routes.Eth.Irq, routes.Eth.IrqMacro,
                routes.Eth.DmaMasterId,
                routes.Eth.BusGroupMacro, routes.Eth.BusGroupVal,
                routes.Eth.MacBusPeriphMacro, routes.Eth.MacBusPeriphVal,
                routes.Eth.TxBusPeriphMacro, routes.Eth.TxBusPeriphVal,
                routes.Eth.RxBusPeriphMacro, routes.Eth.RxBusPeriphVal),
            Device.LTDC => new LTDCPeripheral(chip, name, instanceMacro, source,
                routes.Ltdc.RegisterBase, routes.Ltdc.Irq, routes.Ltdc.IrqMacro,
                routes.Ltdc.ErIrq, routes.Ltdc.ErIrqMacro,
                routes.Ltdc.DmaMasterId,
                routes.Ltdc.BusGroupMacro, routes.Ltdc.BusGroupVal,
                routes.Ltdc.BusPeriphMacro, routes.Ltdc.BusPeriphVal,
                routes.Ltdc.PeriphClkMacro, routes.Ltdc.PeriphClkVal),
            Device.ADC1 or Device.ADC2 or Device.ADC3 => new ADCPeripheral(chip, name, instanceMacro, source),
            Device.ART => new ARTPeripheral(chip, name, instanceMacro, source),
            Device.BDMA1 or Device.BDMA2 => new BDMAPeripheral(chip, name, instanceMacro, source),
            Device.CEC => new CECPeripheral(chip, name, instanceMacro, source),
            Device.COMP1 or Device.COMP2 => new COMPPeripheral(chip, name, instanceMacro, source),
            Device.CORDIC => new CORDICPeripheral(chip, name, instanceMacro, source),
            Device.CRC => new CRCPeripheral(chip, name, instanceMacro, source,
                routes.Crc.RegisterBase, routes.Crc.RegisterBaseMacro,
                routes.Crc.BusGroupMacro, routes.Crc.BusGroupVal,
                routes.Crc.BusPeriphMacro, routes.Crc.BusPeriphVal),
            Device.CRS => new CRSPeripheral(chip, name, instanceMacro, source),
            Device.CRYP => new CRYPPeripheral(chip, name, instanceMacro, source),
            Device.DAC1 => new DACPeripheral(chip, name, instanceMacro, source,
                routes.Dac1.RegisterBase, routes.Dac1.RegisterBaseMacro,
                routes.Dac1.Irq, routes.Dac1.IrqMacro,
                routes.Dac1.Ch1DmaRequest, routes.Dac1.Ch1DmaRequestMacro,
                routes.Dac1.Ch2DmaRequest, routes.Dac1.Ch2DmaRequestMacro,
                routes.Dac1.BusGroupMacro, routes.Dac1.BusGroupVal,
                routes.Dac1.BusPeriphMacro, routes.Dac1.BusPeriphVal),
            Device.DAC2 => new DACPeripheral(chip, name, instanceMacro, source),
            Device.DBGMCU => new DBGMCUPeripheral(chip, name, instanceMacro, source),
            Device.DCMI => new DCMIPeripheral(chip, name, instanceMacro, source),
            Device.DFSDM1 or Device.DFSDM2 => new DFSDMPeripheral(chip, name, instanceMacro, source),
            Device.DMA2D => new DMA2DPeripheral(chip, name, instanceMacro, source,
                routes.Dma2d.RegisterBase, routes.Dma2d.Irq, routes.Dma2d.IrqMacro,
                routes.Dma2d.DmaMasterId,
                routes.Dma2d.BusGroupMacro, routes.Dma2d.BusGroupVal,
                routes.Dma2d.BusPeriphMacro, routes.Dma2d.BusPeriphVal),
            Device.DMAMUX1 or Device.DMAMUX2 => new DMAMUXPeripheral(chip, name, instanceMacro, source),
            Device.DSI => new DSIPeripheral(chip, name, instanceMacro, source),
            Device.DTS => new DTSPeripheral(chip, name, instanceMacro, source),
            Device.EXTI => new EXTIPeripheral(chip, name, instanceMacro, source),
            Device.FDCAN1 or Device.FDCAN2 or Device.FDCAN3 => new FDCANPeripheral(chip, name, instanceMacro, source),
            Device.FLASH => new FLASHPeripheral(chip, name, instanceMacro, source,
                routes.Flash.RegisterBase, routes.Flash.RegisterBaseMacro),
            Device.FMAC => new FMACPeripheral(chip, name, instanceMacro, source),
            Device.GFXMMU => new GFXMMUPeripheral(chip, name, instanceMacro, source),
            Device.GPIOA or Device.GPIOB or Device.GPIOC or Device.GPIOD or
                Device.GPIOE or Device.GPIOF or Device.GPIOG or Device.GPIOH or
                Device.GPIOI or Device.GPIOJ or Device.GPIOK => new GPIOPeripheral(chip, name, instanceMacro, source),
            Device.HASH => new HASHPeripheral(chip, name, instanceMacro, source),
            Device.HRTIM1 => new HRTIMPeripheral(chip, name, instanceMacro, source),
            Device.HSEM => new HSEMPeripheral(chip, name, instanceMacro, source),
            Device.I2C1 or Device.I2C2 or Device.I2C3 or Device.I2C4 or
                Device.I2C5 => new I2CPeripheral(chip, name, instanceMacro, source),
            Device.IWDG1 => new IWDGPeripheral(chip, name, instanceMacro, source,
                routes.Iwdg1.Id, routes.Iwdg1.RegisterBase, routes.Iwdg1.RegisterBaseMacro),
            Device.IWDG2 => new IWDGPeripheral(chip, name, instanceMacro, source),
            Device.JPEG => new JPEGPeripheral(chip, name, instanceMacro, source,
                routes.Jpeg.RegisterBase, routes.Jpeg.RegisterBaseMacro,
                routes.Jpeg.Irq, routes.Jpeg.IrqMacro,
                routes.Jpeg.DmaMasterId,
                routes.Jpeg.BusGroupMacro, routes.Jpeg.BusGroupVal,
                routes.Jpeg.BusPeriphMacro, routes.Jpeg.BusPeriphVal),
            Device.LPTIM1 or Device.LPTIM2 or Device.LPTIM3 or Device.LPTIM4 or
                Device.LPTIM5 => new LPTIMPeripheral(chip, name, instanceMacro, source),
            Device.MDIOS => new MDIOSPeripheral(chip, name, instanceMacro, source),
            Device.MDMA => new MDMAPeripheral(chip, name, instanceMacro, source,
                routes.Mdma.RegisterBase, routes.Mdma.MasterId,
                routes.Mdma.Irq, routes.Mdma.IrqMacro,
                routes.Mdma.BusGroupMacro, routes.Mdma.BusGroupVal,
                routes.Mdma.BusPeriphMacro, routes.Mdma.BusPeriphVal),
            Device.OCTOSPI1 or Device.OCTOSPI2 => new OCTOSPIPeripheral(chip, name, instanceMacro, source),
            Device.OCTOSPIM => new OCTOSPIMPeripheral(chip, name, instanceMacro, source),
            Device.OPAMP or Device.OPAMP1 or Device.OPAMP2 => new OPAMPPeripheral(chip, name, instanceMacro, source),
            Device.OTFDEC1 or Device.OTFDEC2 => new OTFDECPeripheral(chip, name, instanceMacro, source),
            Device.PSSI => new PSSIPeripheral(chip, name, instanceMacro, source),
            Device.PWR => new PWRPeripheral(chip, name, instanceMacro, source),
            Device.QUADSPI when routes.Quadspi is { } qspi => new QUADSPIPeripheral(chip, name, instanceMacro, source,
                qspi.RegisterBase, qspi.RegisterBaseMacro,
                qspi.XipBase, qspi.XipBaseMacro,
                qspi.Irq, qspi.IrqMacro,
                qspi.BusGroupMacro, qspi.BusGroupVal,
                qspi.BusPeriphMacro, qspi.BusPeriphVal,
                qspi.PeriphClkMacro, qspi.PeriphClkVal),
            Device.QUADSPI => new QUADSPIPeripheral(chip, name, instanceMacro, source),
            Device.RAMECC or Device.RAMECC1 or Device.RAMECC2 or Device.RAMECC3 => new RAMECCPeripheral(chip, name, instanceMacro, source),
            Device.RCC => new RCCPeripheral(chip, name, instanceMacro, source),
            Device.RNG => new RNGPeripheral(chip, name, instanceMacro, source,
                routes.Rng.RegisterBase, routes.Rng.RegisterBaseMacro,
                routes.Rng.BusGroupMacro, routes.Rng.BusGroupVal,
                routes.Rng.BusPeriphMacro, routes.Rng.BusPeriphVal,
                routes.Rng.PeriphClkMacro, routes.Rng.PeriphClkVal),
            Device.RTC => new RTCPeripheral(chip, name, instanceMacro, source,
                routes.Rtc.RegisterBase, routes.Rtc.RegisterBaseMacro,
                routes.Rtc.AlarmIrq, routes.Rtc.AlarmIrqMacro,
                routes.Rtc.WakeupIrq, routes.Rtc.WakeupIrqMacro,
                routes.Rtc.BackupRegCount,
                routes.Rtc.BusGroupMacro, routes.Rtc.BusGroupVal,
                routes.Rtc.BusPeriphMacro, routes.Rtc.BusPeriphVal),
            Device.SAI1 or Device.SAI2 or Device.SAI3 or Device.SAI4 => new SAIPeripheral(chip, name, instanceMacro, source),
            Device.SDMMC1 or Device.SDMMC2 => new SDMMCPeripheral(chip, name, instanceMacro, source),
            Device.SPDIFRX => new SPDIFRXPeripheral(chip, name, instanceMacro, source),
            Device.SPI1 or Device.SPI2 or Device.SPI3 or Device.SPI4 or
                Device.SPI5 or Device.SPI6 => new SPIPeripheral(chip, name, instanceMacro, source),
            Device.SWPMI1 => new SWPMIPeripheral(chip, name, instanceMacro, source),
            Device.SYSCFG => new SYSCFGPeripheral(chip, name, instanceMacro, source),
            Device.TAMP => new TAMPPeripheral(chip, name, instanceMacro, source),
            Device.TIM1 or Device.TIM12 or Device.TIM13 or Device.TIM14 or
                Device.TIM15 or Device.TIM16 or Device.TIM17 or Device.TIM2 or
                Device.TIM23 or Device.TIM24 or Device.TIM3 or Device.TIM4 or
                Device.TIM5 or Device.TIM6 or Device.TIM7 or Device.TIM8 => new TIMPeripheral(chip, name, instanceMacro, source),
            Device.USB1_OTG_HS or Device.USB2_OTG_FS => new USBPeripheral(chip, name, instanceMacro, source),
            Device.VREFBUF => new VREFBUFPeripheral(chip, name, instanceMacro, source),
            Device.WWDG1 => new WWDGPeripheral(chip, name, instanceMacro, source,
                routes.Wwdg1.Id, routes.Wwdg1.RegisterBase, routes.Wwdg1.RegisterBaseMacro,
                routes.Wwdg1.Irq, routes.Wwdg1.IrqMacro,
                routes.Wwdg1.BusGroupMacro, routes.Wwdg1.BusGroupVal,
                routes.Wwdg1.BusPeriphMacro, routes.Wwdg1.BusPeriphVal),
            Device.WWDG2 => new WWDGPeripheral(chip, name, instanceMacro, source),
            _ => throw new InvalidDataException($"OSCFG_TOPOLOGY: {chip.Part} missing peripheral binding for {name}")
        };
    }
}
