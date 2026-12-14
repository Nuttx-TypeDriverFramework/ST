namespace ST.STM32.STM32H7.STM32H743;

// STM32H743xx silicon deltas over shared STM32H7 series routes (RM0433 / DS12110 Rev V).
internal static class H743HalRoutes
{
    internal static readonly IReadOnlyDictionary<string, UartRoute> Uarts = Stm32H7BaseRoutes.CommonUarts;

    internal static readonly Stm32H7LineProfile LineProfile = new(
        lineName: "STM32H743",
        adc3Internal: new Adc3InternalChannels(VbatDiv4: 17, TempSensor: 18, VrefInt: 19),
        adc12TimTrgoExtsel: Stm32H7BaseRoutes.CommonAdc12TimTrgoExtsel,
        maxAdcKernelHz: 100_000_000u,
        maxFdcanKernelHz: 100_000_000u,
        maxFmcSdclkHz: 100_000_000u,
        maxPll3WideVcoHz: 960_000_000UL,
        hasQuadspi: true,
        hasOctospi: false,
        hasJpeg: true,
        flashBankCount: 2,
        dac1TimTrgoTriggers: Stm32H7BaseRoutes.CommonDac1TimTrgoTriggers,
        maxSpi123KernelHz: 200_000_000u,
        maxSpi456KernelHz: 120_000_000u,
        maxSdmmcKernelHz: 240_000_000u,
        maxFmcSdclkVos0Hz: 100_000_000u,
        maxFmcSdclkVos1Hz: 100_000_000u,
        maxFmcSdclkVos2Hz: 75_000_000u,
        maxFmcSdclkVos3Hz: 50_000_000u);

    internal static readonly Stm32H7RouteTable Table = new()
    {
        ExtIrqCount = 150,
        AxiSramBytes = 512 * 1024,
        D2Sram12Bytes = 256 * 1024,
        D2Sram3Bytes = 32 * 1024,
        D3Sram4Bytes = 64 * 1024,
        LineProfile = LineProfile,
        Uarts = Uarts,
        I2cs = Stm32H7BaseRoutes.BuildI2cs("RCC_PERIPHCLK_I2C123"),
        Usbs = Stm32H7BaseRoutes.Merge(
            Stm32H7BaseRoutes.CommonUsbs,
            ("USB2_OTG_FS", new UsbRoute(
                2u, 0x40080000u, "USB2_OTG_FS_PERIPH_BASE", 101, "OTG_FS_IRQn",
                9, 16, 1024, true, false, PartSelection.UsbOtgDmaMasterId,
                "STM32H7_LL_BUS_AHB1_GRP1", 1UL,
                "LL_AHB1_GRP1_PERIPH_USB2OTGHS", 0x08000000UL,
                "LL_AHB1_GRP1_PERIPH_USB2OTGHSULPI", 0x10000000UL,
                "RCC_PERIPHCLK_USB", 0x00040000UL,
                "USB_OTG_FS"))),
        Tims = Stm32H7BaseRoutes.CommonTims,
        Adcs = Stm32H7BaseRoutes.BuildAdcs(isAdc3V90: false, adc3MaxResBits: 16),
        Fdcans = Stm32H7BaseRoutes.CommonFdcans,
        Quadspi = new QuadspiRoute(
            0x52005000u, "QSPI_R_BASE",
            0x90000000u, "QSPI_BASE",
            92, "QUADSPI_IRQn",
            "STM32H7_LL_BUS_AHB3_GRP1", 3UL,
            "LL_AHB3_GRP1_PERIPH_QSPI", 0x00004000UL,
            "RCC_PERIPHCLK_QSPI", 0x02000000UL),
    };
}
