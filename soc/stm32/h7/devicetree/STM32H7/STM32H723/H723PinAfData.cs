using System.Collections.Frozen;

namespace ST.STM32.STM32H7.STM32H723;

// STM32H723 alternate-function deltas (151 entries) merged over Stm32H7BasePinAfData.CommonSignals (403 entries).
// Imported from ST STM32_open_pin_data, mcu/IP/GPIO-STM32H72_gpio_v1_0_Modes.xml
// SHA256 3589056b6537a909d273b6cd2a3acc3fe3faf8c07139ab02f95309ca0ee4c0bd
public static class H723PinAfData
{
    public static readonly FrozenDictionary<(string Pin, string Signal), byte> Signals =
        Stm32H7BasePinAfData.MergeSignals(
        [
            // ===== UART / USART / LPUART =====
            new(("PD14", "UART9_RX"), 11),
            new(("PG0", "UART9_RX"), 11),
            new(("PD15", "UART9_TX"), 11),
            new(("PG1", "UART9_TX"), 11),
            new(("PE2", "USART10_RX"), 4),
            new(("PG11", "USART10_RX"), 4),
            new(("PG12", "USART10_TX"), 4),
            new(("PE3", "USART10_TX"), 11),

            // ===== SPI1..SPI6 =====
            new(("PA0", "SPI6_NSS"), 5),
            new(("PA0_C", "SPI6_NSS"), 5),
            new(("PC12", "SPI6_SCK"), 5),

            // ===== SDMMC1 & SDMMC2 =====
            new(("PB13", "SDMMC1_D0"), 12),
            new(("PA0_C", "SDMMC2_CMD"), 9),
            new(("PC4", "SDMMC2_CKIN"), 10),
            new(("PG13", "SDMMC2_D6"), 10),
            new(("PG14", "SDMMC2_D7"), 10),

            // ===== USB OTG =====
            new(("PA8", "USB_OTG_HS_SOF"), 10),
            new(("PA10", "USB_OTG_HS_ID"), 10),
            new(("PA11", "USB_OTG_HS_DM"), 10),
            new(("PA12", "USB_OTG_HS_DP"), 10),

            // ===== FMC SDRAM =====
            new(("PC12", "FMC_D6"), 1),
            new(("PD2", "FMC_D7"), 1),
            new(("PA4", "FMC_D8"), 12),
            new(("PA5", "FMC_D9"), 12),
            new(("PB14", "FMC_D10"), 12),
            new(("PB15", "FMC_D11"), 12),
            new(("PC0", "FMC_D12"), 1),
            new(("PA7", "FMC_SDNWE"), 12),
            new(("PC4", "FMC_SDNE0"), 12),
            new(("PC5", "FMC_SDCKE0"), 12),

            // ===== I2C =====
            new(("PA9", "I2C3_SMBA"), 4),
            new(("PD11", "I2C4_SMBA"), 4),
            new(("PF13", "I2C4_SMBA"), 4),
            new(("PB5", "I2C4_SMBA"), 6),
            new(("PB9", "I2C4_SMBA"), 11),
            new(("PC10", "I2C5_SDA"), 4),
            new(("PC11", "I2C5_SCL"), 4),
            new(("PC12", "I2C5_SMBA"), 4),
            new(("PA8", "I2C5_SCL"), 6),
            new(("PA9", "I2C5_SMBA"), 6),
            new(("PC9", "I2C5_SDA"), 6),
            new(("PF0", "I2C5_SDA"), 6),
            new(("PF1", "I2C5_SCL"), 6),
            new(("PF2", "I2C5_SMBA"), 6),

            // ===== TIM =====
            new(("PC12", "TIM15_CH1"), 2),
            new(("PF0", "TIM23_CH1"), 13),
            new(("PF6", "TIM23_CH1"), 13),
            new(("PG12", "TIM23_CH1"), 13),
            new(("PF1", "TIM23_CH2"), 13),
            new(("PF7", "TIM23_CH2"), 13),
            new(("PG13", "TIM23_CH2"), 13),
            new(("PF2", "TIM23_CH3"), 13),
            new(("PF8", "TIM23_CH3"), 13),
            new(("PG14", "TIM23_CH3"), 13),
            new(("PF3", "TIM23_CH4"), 13),
            new(("PF9", "TIM23_CH4"), 13),
            new(("PF11", "TIM24_CH1"), 14),
            new(("PF12", "TIM24_CH2"), 14),
            new(("PF13", "TIM24_CH3"), 14),
            new(("PF14", "TIM24_CH4"), 14),

            // ===== FDCAN =====
            new(("PF6", "FDCAN3_RX"), 2),
            new(("PF7", "FDCAN3_TX"), 2),
            new(("PG9", "FDCAN3_TX"), 2),
            new(("PG10", "FDCAN3_RX"), 2),
            new(("PD12", "FDCAN3_RX"), 5),
            new(("PD13", "FDCAN3_TX"), 5),

            // ===== ETH MII/RMII =====
            new(("PB2", "ETH_TX_ER"), 11),
            new(("PA9", "ETH_TX_ER"), 11),

            // ===== LTDC RGB (STM32H723-only deltas over CommonSignals; DS13313) =====
            new(("PA7", "LTDC_VSYNC"), 14),
            new(("PA15", "LTDC_B6"), 14),
            new(("PA15", "LTDC_R3"), 9),
            new(("PB5", "LTDC_B5"), 3),
            new(("PB14", "LTDC_CLK"), 14),
            new(("PB15", "LTDC_G7"), 14),
            new(("PC0", "LTDC_G2"), 11),
            new(("PC1", "LTDC_G5"), 14),
            new(("PC4", "LTDC_R7"), 14),
            new(("PC5", "LTDC_DE"), 14),
            new(("PC10", "LTDC_B1"), 10),
            new(("PC11", "LTDC_B4"), 14),
            new(("PC12", "LTDC_R6"), 14),
            new(("PD0", "LTDC_B1"), 14),
            new(("PD2", "LTDC_B2"), 14),
            new(("PD2", "LTDC_B7"), 9),
            new(("PE0", "LTDC_R0"), 14),
            new(("PE1", "LTDC_R6"), 14),

            // ===== OCTOSPIM =====
            new(("PG6", "OCTOSPIM_P1_NCS"), 10),
            new(("PB6", "OCTOSPIM_P1_NCS"), 10),
            new(("PB10", "OCTOSPIM_P1_NCS"), 9),
            new(("PC11", "OCTOSPIM_P1_NCS"), 9),
            new(("PE11", "OCTOSPIM_P1_NCS"), 11),
            new(("PB2", "OCTOSPIM_P1_CLK"), 9),
            new(("PF10", "OCTOSPIM_P1_CLK"), 9),
            new(("PA3", "OCTOSPIM_P1_CLK"), 12),
            new(("PF11", "OCTOSPIM_P1_NCLK"), 9),
            new(("PB12", "OCTOSPIM_P1_NCLK"), 3),
            new(("PF8", "OCTOSPIM_P1_IO0"), 10),
            new(("PF9", "OCTOSPIM_P1_IO1"), 10),
            new(("PF7", "OCTOSPIM_P1_IO2"), 10),
            new(("PF6", "OCTOSPIM_P1_IO3"), 10),
            new(("PD11", "OCTOSPIM_P1_IO0"), 9),
            new(("PD12", "OCTOSPIM_P1_IO1"), 9),
            new(("PE2", "OCTOSPIM_P1_IO2"), 9),
            new(("PD13", "OCTOSPIM_P1_IO3"), 9),
            new(("PC9", "OCTOSPIM_P1_IO0"), 9),
            new(("PC10", "OCTOSPIM_P1_IO1"), 9),
            new(("PB1", "OCTOSPIM_P1_IO0"), 4),
            new(("PB0", "OCTOSPIM_P1_IO1"), 4),
            new(("PA2", "OCTOSPIM_P1_IO0"), 6),
            new(("PA3", "OCTOSPIM_P1_IO2"), 6),
            new(("PA7", "OCTOSPIM_P1_IO2"), 10),
            new(("PA6", "OCTOSPIM_P1_IO3"), 6),
            new(("PA1", "OCTOSPIM_P1_IO3"), 9),
            new(("PB12", "OCTOSPIM_P1_IO0"), 12),
            new(("PB13", "OCTOSPIM_P1_IO2"), 4),
            new(("PC2_C", "OCTOSPIM_P1_IO2"), 9),
            new(("PC2", "OCTOSPIM_P1_IO2"), 9),
            new(("PC3_C", "OCTOSPIM_P1_IO0"), 9),
            new(("PC3", "OCTOSPIM_P1_IO0"), 9),
            new(("PC1", "OCTOSPIM_P1_IO4"), 10),
            new(("PC2_C", "OCTOSPIM_P1_IO5"), 4),
            new(("PC2", "OCTOSPIM_P1_IO5"), 4),
            new(("PC3_C", "OCTOSPIM_P1_IO6"), 4),
            new(("PC3", "OCTOSPIM_P1_IO6"), 4),
            new(("PD4", "OCTOSPIM_P1_IO4"), 10),
            new(("PD5", "OCTOSPIM_P1_IO5"), 10),
            new(("PD6", "OCTOSPIM_P1_IO6"), 10),
            new(("PD7", "OCTOSPIM_P1_IO7"), 10),
            new(("PE7", "OCTOSPIM_P1_IO4"), 10),
            new(("PE8", "OCTOSPIM_P1_IO5"), 10),
            new(("PE9", "OCTOSPIM_P1_IO6"), 10),
            new(("PE10", "OCTOSPIM_P1_IO7"), 10),
            new(("PG9", "OCTOSPIM_P1_IO6"), 9),
            new(("PG14", "OCTOSPIM_P1_IO7"), 9),
            new(("PA1", "OCTOSPIM_P1_DQS"), 12),
            new(("PB2", "OCTOSPIM_P1_DQS"), 10),
            new(("PC5", "OCTOSPIM_P1_DQS"), 10),
            new(("PG12", "OCTOSPIM_P2_NCS"), 3),
            new(("PF4", "OCTOSPIM_P2_CLK"), 9),
            new(("PF5", "OCTOSPIM_P2_NCLK"), 9),
            new(("PF0", "OCTOSPIM_P2_IO0"), 9),
            new(("PF1", "OCTOSPIM_P2_IO1"), 9),
            new(("PF2", "OCTOSPIM_P2_IO2"), 9),
            new(("PF3", "OCTOSPIM_P2_IO3"), 9),
            new(("PG0", "OCTOSPIM_P2_IO4"), 9),
            new(("PG1", "OCTOSPIM_P2_IO5"), 9),
            new(("PG10", "OCTOSPIM_P2_IO6"), 3),
            new(("PG11", "OCTOSPIM_P2_IO7"), 9),
            new(("PF12", "OCTOSPIM_P2_DQS"), 9),
            new(("PG7", "OCTOSPIM_P2_DQS"), 9),
            new(("PG15", "OCTOSPIM_P2_DQS"), 9),
        ]);

    // DS13313 Table 7 FT_f pins supporting 20 mA I2C Fast-mode Plus (1 MHz) sink current.
    public static readonly FrozenSet<string> FmPlusCapablePins =
        Stm32H7BasePinAfData.MergeFmPlusPins("PC10", "PC11");

    public static bool IsFmPlusCapablePin(ChipPin pin) =>
        FmPlusCapablePins.Contains(pin.GpioName);

    public static uint Lookup(ChipPin pin, string signal) =>
        Stm32H7BasePinAfData.Lookup(Signals, pin, signal, "H723");
}
