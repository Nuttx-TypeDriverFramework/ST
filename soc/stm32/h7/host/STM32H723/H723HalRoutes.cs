namespace ST.STM32.STM32H7.STM32H723;

// STM32H723xx silicon deltas over shared STM32H7 series routes (RM0468 / DS13313).
internal static class H723HalRoutes
{
    internal static readonly IReadOnlyDictionary<string, UartRoute> Uarts = Stm32H7BaseRoutes.Merge(
        Stm32H7BaseRoutes.CommonUarts,
        ("UART9",   new UartRoute(9u,  0x40011800u, 155, 116, 117, UartClockMuxGroup.Usart16910, "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_UART9",   1UL << 6, "RCC_PERIPHCLK_UART9",   1UL)),
        ("USART10", new UartRoute(10u, 0x40011C00u, 156, 118, 119, UartClockMuxGroup.Usart16910, "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_USART10", 1UL << 7, "RCC_PERIPHCLK_USART10", 1UL)));

    internal static readonly Stm32H7LineProfile LineProfile = new(
        lineName: "STM32H723",
        adc3Internal: new Adc3InternalChannels(VbatDiv4: 16, TempSensor: 17, VrefInt: 18),
        adc12TimTrgoExtsel: Stm32H7BaseRoutes.Merge(
            Stm32H7BaseRoutes.CommonAdc12TimTrgoExtsel,
            ("TIM23", new AdcTimTrgoExtsel("ADC_EXTERNALTRIG_T23_TRGO", 0x000006A0UL)),
            ("TIM24", new AdcTimTrgoExtsel("ADC_EXTERNALTRIG_T24_TRGO", 0x000006C0UL))),
        maxAdcKernelHz: 100_000_000u,
        maxFdcanKernelHz: 100_000_000u,
        maxFmcSdclkHz: 137_500_000u,
        maxPll3WideVcoHz: 836_000_000UL,
        hasQuadspi: false,
        hasOctospi: true,
        hasJpeg: false,
        dac1TimTrgoTriggers: Stm32H7BaseRoutes.Merge(
            Stm32H7BaseRoutes.CommonDac1TimTrgoTriggers,
            ("TIM23", new DacTimTrgoTrigger("DAC_TRIGGER_T23_TRGO", 0x0000003AUL)),
            ("TIM24", new DacTimTrgoTrigger("DAC_TRIGGER_T24_TRGO", 0x0000003EUL))),
        maxSpi123KernelHz: 250_000_000u,
        maxSpi456KernelHz: 125_000_000u,
        maxSdmmcKernelHz: 200_000_000u,
        maxFmcSdclkVos0Hz: 137_500_000u,
        maxFmcSdclkVos1Hz: 100_000_000u,
        maxFmcSdclkVos2Hz: 75_000_000u,
        maxFmcSdclkVos3Hz: 42_500_000u);

    internal static readonly Stm32H7RouteTable Table = new()
    {
        ExtIrqCount = 163,
        AxiSramBytes = 320 * 1024,
        LineProfile = LineProfile,
        Uarts = Uarts,
        I2cs = Stm32H7BaseRoutes.BuildI2cs(
            "RCC_PERIPHCLK_I2C1235",
            ("I2C5", new I2cRoute(5u, 0x40006400u, 157, 158, 124, 125, false,
                "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_I2C5", 0x02000000UL,
                "RCC_PERIPHCLK_I2C1235", 0x00000008UL))),
        Usbs = Stm32H7BaseRoutes.CommonUsbs,
        Tims = Stm32H7BaseRoutes.Merge(
            Stm32H7BaseRoutes.CommonTims,
            ("TIM23", new TimRoute(23u, 0x4000E000u, 4, 1, true, false, true, "STM32H7_LL_BUS_APB1_GRP2", 6UL, "LL_APB1_GRP2_PERIPH_TIM23", 0x01000000UL, 161, "TIM23_IRQn", null, "", true, true)),
            ("TIM24", new TimRoute(24u, 0x4000E400u, 4, 1, true, false, true, "STM32H7_LL_BUS_APB1_GRP2", 6UL, "LL_APB1_GRP2_PERIPH_TIM24", 0x02000000UL, 162, "TIM24_IRQn", null, "", true, true))),
        Adcs = Stm32H7BaseRoutes.BuildAdcs(isAdc3V90: true, adc3MaxResBits: 12),
        Fdcans = Stm32H7BaseRoutes.Merge(
            Stm32H7BaseRoutes.CommonFdcans,
            ("FDCAN3", new FdcanRoute(3u, 0x4000D400u, 159, "FDCAN3_IT0_IRQn", 160, "FDCAN3_IT1_IRQn",
                "STM32H7_LL_BUS_APB1_GRP2", 6UL, "LL_APB1_GRP2_PERIPH_FDCAN", 0x00000100UL,
                "RCC_PERIPHCLK_FDCAN", 0x00008000UL))),
        Octospis = new Dictionary<string, OctospiRoute>(StringComparer.Ordinal)
        {
            ["OCTOSPI1"] = new(1u, 0x52005000u, "OCTOSPI1_R_BASE", 0x90000000u, "OCTOSPI1_BASE", 92,  "OCTOSPI1_IRQn",
                "STM32H7_LL_BUS_AHB3_GRP1", 3UL, "LL_AHB3_GRP1_PERIPH_OSPI1", 0x00004000UL,
                "LL_AHB3_GRP1_PERIPH_OCTOSPIM", 0x00200000UL, "RCC_PERIPHCLK_OSPI", 0x02000000UL),
            ["OCTOSPI2"] = new(2u, 0x5200A000u, "OCTOSPI2_R_BASE", 0x70000000u, "OCTOSPI2_BASE", 150, "OCTOSPI2_IRQn",
                "STM32H7_LL_BUS_AHB3_GRP1", 3UL, "LL_AHB3_GRP1_PERIPH_OSPI2", 0x00080000UL,
                "LL_AHB3_GRP1_PERIPH_OCTOSPIM", 0x00200000UL, "RCC_PERIPHCLK_OSPI", 0x02000000UL),
        }.AsReadOnly(),
    };
}
