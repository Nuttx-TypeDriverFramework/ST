namespace ST.STM32.STM32H7.STM32H743;

// STM32H743xx peripheral routing metadata verified against
// hal/CMSIS/Device/ST/STM32H7xx/Include/stm32h743xx.h and RM0433 / DS12110.
internal static class H743HalRoutes
{
    internal const int ExtIrqCount = 150;
    internal const uint CacheLineBytes = 32;
    internal const uint AxiSramBytes = 512 * 1024;
    internal const uint D2Sram12Bytes = 256 * 1024; // SRAM1 (128 KB) + SRAM2 (128 KB) @ 0x30000000 (MPU R6)
    internal const uint D2Sram3Bytes = 32 * 1024;   // SRAM3 (32 KB) @ 0x30040000 (MPU R14)
    internal const uint D3Sram4Bytes = 64 * 1024;   // SRAM4 (64 KB) @ 0x38000000 (MPU R7)

    internal static readonly IReadOnlyDictionary<string, (uint Id, uint RegisterBase, int Irq, int Rx, int Tx, bool Apb2)> Uarts =
        new Dictionary<string, (uint, uint, int, int, int, bool)>(StringComparer.Ordinal)
        {
            ["USART1"] = (1, 0x40011000u, 37, 41, 42, true),
            ["USART2"] = (2, 0x40004400u, 38, 43, 44, false),
            ["USART3"] = (3, 0x40004800u, 39, 45, 46, false),
            ["UART4"]  = (4, 0x40004C00u, 52, 63, 64, false),
            ["UART5"]  = (5, 0x40005000u, 53, 65, 66, false),
            ["USART6"] = (6, 0x40011400u, 71, 71, 72, true),
            ["UART7"]  = (7, 0x40007800u, 82, 79, 80, false),
            ["UART8"]  = (8, 0x40007C00u, 83, 81, 82, false),
        };

    internal const uint Lpuart1Base = 0x58000C00u;
    internal const int Lpuart1Irq = 142;

    internal static readonly IReadOnlyDictionary<string, (uint Id, uint RegisterBase, int Irq, int? Rx, int? Tx, bool UsesBdma, string BusGroupMacro, ulong BusGroupVal, string BusPeriphMacro, ulong BusPeriphVal, string PeriphClkMacro, ulong PeriphClkVal)> Spis =
        new Dictionary<string, (uint, uint, int, int?, int?, bool, string, ulong, string, ulong, string, ulong)>(StringComparer.Ordinal)
        {
            ["SPI1"] = (1u, 0x40013000u, 35, 37, 38, false, "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_SPI1", 4096UL, "RCC_PERIPHCLK_SPI1", 4096UL),
            ["SPI2"] = (2u, 0x40003800u, 36, 39, 40, false, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_SPI2", 16384UL, "RCC_PERIPHCLK_SPI2", 4096UL),
            ["SPI3"] = (3u, 0x40003C00u, 51, 61, 62, false, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_SPI3", 32768UL, "RCC_PERIPHCLK_SPI3", 4096UL),
            ["SPI4"] = (4u, 0x40013400u, 84, 83, 84, false, "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_SPI4", 8192UL, "RCC_PERIPHCLK_SPI4", 8192UL),
            ["SPI5"] = (5u, 0x40015000u, 85, 85, 86, false, "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_SPI5", 1048576UL, "RCC_PERIPHCLK_SPI5", 8192UL),
            ["SPI6"] = (6u, 0x58001400u, 86, 11, 12, true,  "STM32H7_LL_BUS_APB4_GRP1", 9UL, "LL_APB4_GRP1_PERIPH_SPI6", 32UL, "RCC_PERIPHCLK_SPI6", 16384UL),
        };

    // Note: STM32H743xx uses RCC_PERIPHCLK_I2C123 (0x00000008UL); I2C5 does not exist on H743.
    internal static readonly IReadOnlyDictionary<string, (uint Id, uint RegisterBase, int EvIrq, int ErIrq, int? Rx, int? Tx, bool UsesBdma, string BusGroupMacro, ulong BusGroupVal, string BusPeriphMacro, ulong BusPeriphVal, string PeriphClkMacro, ulong PeriphClkVal)> I2cs =
        new Dictionary<string, (uint, uint, int, int, int?, int?, bool, string, ulong, string, ulong, string, ulong)>(StringComparer.Ordinal)
        {
            ["I2C1"] = (1u, 0x40005400u, 31, 32, 33, 34, false, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_I2C1", 0x00200000UL, "RCC_PERIPHCLK_I2C123", 0x00000008UL),
            ["I2C2"] = (2u, 0x40005800u, 33, 34, 35, 36, false, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_I2C2", 0x00400000UL, "RCC_PERIPHCLK_I2C123", 0x00000008UL),
            ["I2C3"] = (3u, 0x40005C00u, 72, 73, 73, 74, false, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_I2C3", 0x00800000UL, "RCC_PERIPHCLK_I2C123", 0x00000008UL),
            ["I2C4"] = (4u, 0x58001C00u, 95, 96, 13, 14, true,  "STM32H7_LL_BUS_APB4_GRP1", 9UL, "LL_APB4_GRP1_PERIPH_I2C4", 0x00000080UL, "RCC_PERIPHCLK_I2C4",   0x00000010UL),
        };

    internal static readonly IReadOnlyDictionary<string, (uint Id, uint RegisterBase, int Irq, uint IdmaMasterId, string BusGroupMacro, ulong BusGroupVal, string BusPeriphMacro, ulong BusPeriphVal, string PeriphClkMacro, ulong PeriphClkVal)> Sdmmcs =
        new Dictionary<string, (uint, uint, int, uint, string, ulong, string, ulong, string, ulong)>(StringComparer.Ordinal)
        {
            ["SDMMC1"] = (1u, 0x52007000u, 49,  PartSelection.Sdmmc1IdmaMasterId, "STM32H7_LL_BUS_AHB3_GRP1", 3UL, "LL_AHB3_GRP1_PERIPH_SDMMC1", 0x00010000UL, "RCC_PERIPHCLK_SDMMC", 0x00010000UL),
            ["SDMMC2"] = (2u, 0x48022400u, 124, PartSelection.Sdmmc2IdmaMasterId, "STM32H7_LL_BUS_AHB2_GRP1", 2UL, "LL_AHB2_GRP1_PERIPH_SDMMC2", 0x00000200UL, "RCC_PERIPHCLK_SDMMC", 0x00010000UL),
        };

    // STM32H743 has two OTG controllers on D2 AHB1:
    //   - USB1_OTG_HS (0x40040000, OTG_HS_IRQn=77, ULPI + Embedded FS PHY)
    //   - USB2_OTG_FS (0x40080000, OTG_FS_IRQn=101, Embedded FS PHY on PA11/PA12)
    internal static readonly IReadOnlyDictionary<string, (uint Id, uint RegisterBase, string RegisterBaseMacro, int Irq, string IrqMacro, byte MaxDeviceEndpoints, byte MaxHostChannels, ushort FifoWords, bool HasEmbeddedFsPhy, bool HasUlpiPhy, uint DmaMasterId, string BusGroupMacro, ulong BusGroupVal, string BusPeriphMacro, ulong BusPeriphVal, string UlpiBusPeriphMacro, ulong UlpiBusPeriphVal, string PeriphClkMacro, ulong PeriphClkVal, string SignalPrefix)> Usbs =
        new Dictionary<string, (uint, uint, string, int, string, byte, byte, ushort, bool, bool, uint, string, ulong, string, ulong, string, ulong, string, ulong, string)>(StringComparer.Ordinal)
        {
            ["USB1_OTG_HS"] = (
                1u, 0x40040000u, "USB1_OTG_HS_PERIPH_BASE", 77, "OTG_HS_IRQn",
                9, 16, 1024, true, true, PartSelection.Usb1OtgHsDmaMasterId,
                "STM32H7_LL_BUS_AHB1_GRP1", 1UL,
                "LL_AHB1_GRP1_PERIPH_USB1OTGHS", 0x02000000UL,
                "LL_AHB1_GRP1_PERIPH_USB1OTGHSULPI", 0x04000000UL,
                "RCC_PERIPHCLK_USB", 0x00040000UL,
                "USB_OTG_HS"),
            ["USB2_OTG_FS"] = (
                2u, 0x40080000u, "USB2_OTG_FS_PERIPH_BASE", 101, "OTG_FS_IRQn",
                9, 16, 1024, true, false, PartSelection.Usb1OtgHsDmaMasterId,
                "STM32H7_LL_BUS_AHB1_GRP1", 1UL,
                "LL_AHB1_GRP1_PERIPH_USB2OTGHS", 0x08000000UL,
                "LL_AHB1_GRP1_PERIPH_USB2OTGHSULPI", 0x10000000UL,
                "RCC_PERIPHCLK_USB", 0x00040000UL,
                "USB_OTG_FS"),
        };

    internal static readonly (uint RegisterBase, int Irq, string BusGroupMacro, ulong BusGroupVal, string BusPeriphMacro, ulong BusPeriphVal, string PeriphClkMacro, ulong PeriphClkVal) Fmc =
        (0x52004000u, 48, "STM32H7_LL_BUS_AHB3_GRP1", 3UL, "LL_AHB3_GRP1_PERIPH_FMC", 0x00001000UL, "RCC_PERIPHCLK_FMC", 0x01000000UL);

    // LTDC (D1 APB3 @ 0x50001000, LTDC_IRQn = 88, LTDC_ER_IRQn = 89, RCC_APB3ENR_LTDCEN = 0x08, MasterId = 10)
    internal static readonly (uint RegisterBase, int Irq, string IrqMacro, int ErIrq, string ErIrqMacro, uint DmaMasterId, string BusGroupMacro, ulong BusGroupVal, string BusPeriphMacro, ulong BusPeriphVal, string PeriphClkMacro, ulong PeriphClkVal) Ltdc =
        (0x50001000u, 88, "LTDC_IRQn", 89, "LTDC_ER_IRQn", PartSelection.LtdcMasterId,
         "STM32H7_LL_BUS_APB3_GRP1", 8UL, "LL_APB3_GRP1_PERIPH_LTDC", 0x00000008UL,
         "RCC_PERIPHCLK_LTDC", 0x20000000UL);

    // ETH (D2 AHB1 @ 0x40028000, ETH_IRQn = 61, RCC_AHB1ENR = ETH1MAC(0x8000)|ETH1TX(0x10000)|ETH1RX(0x20000), MasterId = 8)
    internal static readonly (uint RegisterBase, int Irq, string IrqMacro, uint DmaMasterId, string BusGroupMacro, ulong BusGroupVal, string MacBusPeriphMacro, ulong MacBusPeriphVal, string TxBusPeriphMacro, ulong TxBusPeriphVal, string RxBusPeriphMacro, ulong RxBusPeriphVal) Eth =
        (0x40028000u, 61, "ETH_IRQn", PartSelection.EthDmaMasterId,
         "STM32H7_LL_BUS_AHB1_GRP1", 1UL,
         "LL_AHB1_GRP1_PERIPH_ETH1MAC", 0x00008000UL,
         "LL_AHB1_GRP1_PERIPH_ETH1TX",  0x00010000UL,
         "LL_AHB1_GRP1_PERIPH_ETH1RX",  0x00020000UL);

    internal static readonly IReadOnlyDictionary<string, (uint Id, uint RegisterBase, byte MaxChannels, byte ApbBus, bool Is32Bit, bool HasBdtr, bool HasTrgo, string BusGroupMacro, ulong BusGroupVal, string BusPeriphMacro, ulong BusPeriphVal)> Tims =
        new Dictionary<string, (uint, uint, byte, byte, bool, bool, bool, string, ulong, string, ulong)>(StringComparer.Ordinal)
        {
            // APB2_GRP1 timers
            ["TIM1"]  = (1u,  0x40010000u, 4, 2, false, true,  true,  "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_TIM1",  0x00000001UL),
            ["TIM8"]  = (8u,  0x40010400u, 4, 2, false, true,  true,  "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_TIM8",  0x00000002UL),
            ["TIM15"] = (15u, 0x40014000u, 2, 2, false, true,  true,  "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_TIM15", 0x00010000UL),
            ["TIM16"] = (16u, 0x40014400u, 1, 2, false, true,  false, "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_TIM16", 0x00020000UL),
            ["TIM17"] = (17u, 0x40014800u, 1, 2, false, true,  false, "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_TIM17", 0x00040000UL),
            // APB1_GRP1 timers
            ["TIM2"]  = (2u,  0x40000000u, 4, 1, true,  false, true,  "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_TIM2",  0x00000001UL),
            ["TIM3"]  = (3u,  0x40000400u, 4, 1, false, false, true,  "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_TIM3",  0x00000002UL),
            ["TIM4"]  = (4u,  0x40000800u, 4, 1, false, false, true,  "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_TIM4",  0x00000004UL),
            ["TIM5"]  = (5u,  0x40000C00u, 4, 1, true,  false, true,  "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_TIM5",  0x00000008UL),
            ["TIM6"]  = (6u,  0x40001000u, 0, 1, false, false, true,  "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_TIM6",  0x00000010UL),
            ["TIM7"]  = (7u,  0x40001400u, 0, 1, false, false, true,  "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_TIM7",  0x00000020UL),
            ["TIM12"] = (12u, 0x40001800u, 2, 1, false, false, true,  "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_TIM12", 0x00000040UL),
            ["TIM13"] = (13u, 0x40001C00u, 1, 1, false, false, false, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_TIM13", 0x00000080UL),
            ["TIM14"] = (14u, 0x40002000u, 1, 1, false, false, false, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_TIM14", 0x00000100UL),
        };

    // STM32H743: ADC1/2 (D2 AHB1 16-bit) AND ADC3 (D3 AHB4 16-bit, IsAdc3V90 = false!)
    internal static readonly IReadOnlyDictionary<string, (uint Id, uint RegisterBase, int Irq, string IrqMacro, int? DmaReq, string DmaReqMacro, bool UsesBdma, bool IsAdc3V90, byte MaxResBits, bool SupportsInternal, string BusGroupMacro, ulong BusGroupVal, string BusPeriphMacro, ulong BusPeriphVal, string PeriphClkMacro, ulong PeriphClkVal)> Adcs =
        new Dictionary<string, (uint, uint, int, string, int?, string, bool, bool, byte, bool, string, ulong, string, ulong, string, ulong)>(StringComparer.Ordinal)
        {
            ["ADC1"] = (1u, 0x40022000u, 18,  "ADC_IRQn",  9,  "DMA_REQUEST_ADC1",  false, false, 16, false,
                        "STM32H7_LL_BUS_AHB1_GRP1", 1UL, "LL_AHB1_GRP1_PERIPH_ADC12", 0x00000020UL,
                        "RCC_PERIPHCLK_ADC", 0x00080000UL),
            ["ADC2"] = (2u, 0x40022100u, 18,  "ADC_IRQn",  10, "DMA_REQUEST_ADC2",  false, false, 16, false,
                        "STM32H7_LL_BUS_AHB1_GRP1", 1UL, "LL_AHB1_GRP1_PERIPH_ADC12", 0x00000020UL,
                        "RCC_PERIPHCLK_ADC", 0x00080000UL),
            ["ADC3"] = (3u, 0x58026000u, 127, "ADC3_IRQn", 17, "BDMA_REQUEST_ADC3", true,  false, 16, true,
                        "STM32H7_LL_BUS_AHB4_GRP1", 4UL, "LL_AHB4_GRP1_PERIPH_ADC3",  0x01000000UL,
                        "RCC_PERIPHCLK_ADC", 0x00080000UL),
        };

    // STM32H743 has FDCAN1 and FDCAN2 (FDCAN3 does not exist on H743).
    internal static readonly IReadOnlyDictionary<string, (uint Id, uint RegisterBase, int It0Irq, string It0IrqMacro, int It1Irq, string It1IrqMacro, string BusGroupMacro, ulong BusGroupVal, string BusPeriphMacro, ulong BusPeriphVal, string PeriphClkMacro, ulong PeriphClkVal)> Fdcans =
        new Dictionary<string, (uint, uint, int, string, int, string, string, ulong, string, ulong, string, ulong)>(StringComparer.Ordinal)
        {
            ["FDCAN1"] = (1u, 0x4000A000u, 19, "FDCAN1_IT0_IRQn", 21, "FDCAN1_IT1_IRQn",
                          "STM32H7_LL_BUS_APB1_GRP2", 6UL, "LL_APB1_GRP2_PERIPH_FDCAN", 0x00000100UL,
                          "RCC_PERIPHCLK_FDCAN", 0x00008000UL),
            ["FDCAN2"] = (2u, 0x4000A400u, 20, "FDCAN2_IT0_IRQn", 22, "FDCAN2_IT1_IRQn",
                          "STM32H7_LL_BUS_APB1_GRP2", 6UL, "LL_APB1_GRP2_PERIPH_FDCAN", 0x00000100UL,
                          "RCC_PERIPHCLK_FDCAN", 0x00008000UL),
        };

    internal static readonly int[][] DmaStreamIrqs =
    [
        [11, 12, 13, 14, 15, 16, 17, 47],
        [56, 57, 58, 59, 60, 68, 69, 70],
    ];

    internal static readonly int[] BdmaChannelIrqs = [129, 130, 131, 132, 133, 134, 135, 136];
}
