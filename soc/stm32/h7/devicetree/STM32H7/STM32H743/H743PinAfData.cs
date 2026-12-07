using System.Collections.Frozen;

namespace ST.STM32.STM32H7.STM32H743;

// STM32H743 alternate-function deltas (192 entries) merged over Stm32H7BasePinAfData.CommonSignals (333 entries).
// Verified against ST STM32H743xI Datasheet (DS12110 Table 10 & Table 11) and RM0433 Reference Manual,
// covering all TFBGA240+25 bonded ports PA..PK.
public static class H743PinAfData
{
    public static readonly FrozenDictionary<(string Pin, string Signal), byte> Signals =
        Stm32H7BasePinAfData.MergeSignals(
        [
            // ===== UART / USART / LPUART =====
            new(("PI9", "UART4_RX"), 8),

            // ===== USB OTG =====
            new(("PA8", "USB_OTG_FS_SOF"), 10),
            new(("PA9", "USB_OTG_FS_VBUS"), 0),
            new(("PA10", "USB_OTG_FS_ID"), 10),
            new(("PA11", "USB_OTG_FS_DM"), 10),
            new(("PA12", "USB_OTG_FS_DP"), 10),
            new(("PA4", "USB_OTG_HS_SOF"), 12),
            new(("PB12", "USB_OTG_HS_ID"), 12),
            new(("PB13", "USB_OTG_HS_VBUS"), 0),
            new(("PB14", "USB_OTG_HS_DM"), 12),
            new(("PB15", "USB_OTG_HS_DP"), 12),
            new(("PH4", "USB_OTG_HS_ULPI_NXT"), 10),
            new(("PI11", "USB_OTG_HS_ULPI_DIR"), 10),

            // ===== FMC SDRAM =====
            new(("PH8", "FMC_D16"), 12),
            new(("PH9", "FMC_D17"), 12),
            new(("PH10", "FMC_D18"), 12),
            new(("PH11", "FMC_D19"), 12),
            new(("PH12", "FMC_D20"), 12),
            new(("PH13", "FMC_D21"), 12),
            new(("PH14", "FMC_D22"), 12),
            new(("PH15", "FMC_D23"), 12),
            new(("PI0", "FMC_D24"), 12),
            new(("PI1", "FMC_D25"), 12),
            new(("PI2", "FMC_D26"), 12),
            new(("PI3", "FMC_D27"), 12),
            new(("PI6", "FMC_D28"), 12),
            new(("PI7", "FMC_D29"), 12),
            new(("PI9", "FMC_D30"), 12),
            new(("PI10", "FMC_D31"), 12),
            new(("PI4", "FMC_NBL2"), 12),
            new(("PI5", "FMC_NBL3"), 12),
            new(("PH2", "FMC_SDCKE0"), 12),
            new(("PH7", "FMC_SDCKE1"), 12),
            new(("PH3", "FMC_SDNE0"), 12),
            new(("PH6", "FMC_SDNE1"), 12),
            new(("PH5", "FMC_SDNWE"), 12),

            // ===== LTDC RGB =====
            new(("PI12", "LTDC_HSYNC"), 14),
            new(("PI13", "LTDC_VSYNC"), 14),
            new(("PI14", "LTDC_CLK"), 14),
            new(("PI15", "LTDC_R0"), 14),
            new(("PJ0", "LTDC_R1"), 14),
            new(("PJ1", "LTDC_R2"), 14),
            new(("PJ2", "LTDC_R3"), 14),
            new(("PJ3", "LTDC_R4"), 14),
            new(("PJ4", "LTDC_R5"), 14),
            new(("PJ5", "LTDC_R6"), 14),
            new(("PJ6", "LTDC_R7"), 14),
            new(("PJ7", "LTDC_G0"), 14),
            new(("PJ8", "LTDC_G1"), 14),
            new(("PJ9", "LTDC_G2"), 14),
            new(("PJ10", "LTDC_G3"), 14),
            new(("PJ11", "LTDC_G4"), 14),
            new(("PK0", "LTDC_G5"), 14),
            new(("PK1", "LTDC_G6"), 14),
            new(("PK2", "LTDC_G7"), 14),
            new(("PJ12", "LTDC_B0"), 14),
            new(("PJ13", "LTDC_B1"), 14),
            new(("PJ14", "LTDC_B2"), 14),
            new(("PJ15", "LTDC_B3"), 14),
            new(("PK3", "LTDC_B4"), 14),
            new(("PK4", "LTDC_B5"), 14),
            new(("PK5", "LTDC_B6"), 14),
            new(("PK6", "LTDC_B7"), 14),
            new(("PK7", "LTDC_DE"), 14),
            new(("PG7", "LTDC_CLK"), 14),
            new(("PE14", "LTDC_CLK"), 14),
            new(("PC6", "LTDC_HSYNC"), 14),
            new(("PI10", "LTDC_HSYNC"), 14),
            new(("PA4", "LTDC_VSYNC"), 14),
            new(("PI9", "LTDC_VSYNC"), 14),
            new(("PF10", "LTDC_DE"), 14),
            new(("PE13", "LTDC_DE"), 14),
            new(("PG13", "LTDC_R0"), 14),
            new(("PH2", "LTDC_R0"), 14),
            new(("PA2", "LTDC_R1"), 14),
            new(("PH3", "LTDC_R1"), 14),
            new(("PA1", "LTDC_R2"), 14),
            new(("PC10", "LTDC_R2"), 14),
            new(("PH8", "LTDC_R2"), 14),
            new(("PB0", "LTDC_R3"), 9),
            new(("PH9", "LTDC_R3"), 14),
            new(("PA5", "LTDC_R4"), 14),
            new(("PA11", "LTDC_R4"), 14),
            new(("PH10", "LTDC_R4"), 14),
            new(("PA9", "LTDC_R5"), 14),
            new(("PA12", "LTDC_R5"), 14),
            new(("PC0", "LTDC_R5"), 14),
            new(("PH11", "LTDC_R5"), 14),
            new(("PA8", "LTDC_R6"), 14),
            new(("PB1", "LTDC_R6"), 9),
            new(("PH12", "LTDC_R6"), 14),
            new(("PE15", "LTDC_R7"), 14),
            new(("PG6", "LTDC_R7"), 14),
            new(("PE5", "LTDC_G0"), 14),
            new(("PE6", "LTDC_G1"), 14),
            new(("PA6", "LTDC_G2"), 14),
            new(("PH13", "LTDC_G2"), 14),
            new(("PE11", "LTDC_G3"), 14),
            new(("PG10", "LTDC_G3"), 9),
            new(("PH14", "LTDC_G3"), 14),
            new(("PB10", "LTDC_G4"), 14),
            new(("PH15", "LTDC_G4"), 14),
            new(("PB11", "LTDC_G5"), 14),
            new(("PI0", "LTDC_G5"), 14),
            new(("PC7", "LTDC_G6"), 14),
            new(("PI1", "LTDC_G6"), 14),
            new(("PD3", "LTDC_G7"), 14),
            new(("PG8", "LTDC_G7"), 14),
            new(("PI2", "LTDC_G7"), 14),
            new(("PE4", "LTDC_B0"), 14),
            new(("PG14", "LTDC_B0"), 14),
            new(("PG12", "LTDC_B1"), 14),
            new(("PA10", "LTDC_B1"), 14),
            new(("PD6", "LTDC_B2"), 14),
            new(("PG10", "LTDC_B2"), 14),
            new(("PA8", "LTDC_B3"), 13),
            new(("PD10", "LTDC_B3"), 14),
            new(("PG11", "LTDC_B3"), 14),
            new(("PE12", "LTDC_B4"), 14),
            new(("PG12", "LTDC_B4"), 9),
            new(("PI4", "LTDC_B4"), 14),
            new(("PA3", "LTDC_B5"), 14),
            new(("PI5", "LTDC_B5"), 14),
            new(("PB8", "LTDC_B6"), 14),
            new(("PI6", "LTDC_B6"), 14),
            new(("PB9", "LTDC_B7"), 14),
            new(("PI7", "LTDC_B7"), 14),

            // ===== QUADSPI =====
            new(("PB2", "QUADSPI_CLK"), 9),
            new(("PF10", "QUADSPI_CLK"), 9),
            new(("PB6", "QUADSPI_BK1_NCS"), 10),
            new(("PB10", "QUADSPI_BK1_NCS"), 9),
            new(("PG6", "QUADSPI_BK1_NCS"), 10),
            new(("PC9", "QUADSPI_BK1_IO0"), 9),
            new(("PD11", "QUADSPI_BK1_IO0"), 9),
            new(("PF8", "QUADSPI_BK1_IO0"), 10),
            new(("PC10", "QUADSPI_BK1_IO1"), 9),
            new(("PD12", "QUADSPI_BK1_IO1"), 9),
            new(("PF9", "QUADSPI_BK1_IO1"), 10),
            new(("PE2", "QUADSPI_BK1_IO2"), 9),
            new(("PF7", "QUADSPI_BK1_IO2"), 9),
            new(("PA1", "QUADSPI_BK1_IO3"), 9),
            new(("PD13", "QUADSPI_BK1_IO3"), 9),
            new(("PF6", "QUADSPI_BK1_IO3"), 9),
            new(("PC11", "QUADSPI_BK2_NCS"), 9),
            new(("PE7", "QUADSPI_BK2_IO0"), 10),
            new(("PH2", "QUADSPI_BK2_IO0"), 9),
            new(("PE8", "QUADSPI_BK2_IO1"), 10),
            new(("PH3", "QUADSPI_BK2_IO1"), 9),
            new(("PE9", "QUADSPI_BK2_IO2"), 10),
            new(("PG9", "QUADSPI_BK2_IO2"), 9),
            new(("PE10", "QUADSPI_BK2_IO3"), 10),
            new(("PG14", "QUADSPI_BK2_IO3"), 9),

            // ===== I2C =====
            new(("PH4", "I2C2_SCL"), 4),
            new(("PH5", "I2C2_SDA"), 4),
            new(("PH6", "I2C2_SMBA"), 4),
            new(("PH7", "I2C3_SCL"), 4),
            new(("PH8", "I2C3_SDA"), 4),
            new(("PH9", "I2C3_SMBA"), 4),
            new(("PH11", "I2C4_SCL"), 4),
            new(("PH12", "I2C4_SDA"), 4),

            // ===== TIM =====
            new(("PK1", "TIM1_CH1"), 1),
            new(("PJ11", "TIM1_CH2"), 1),
            new(("PJ9", "TIM1_CH3"), 1),
            new(("PH10", "TIM5_CH1"), 2),
            new(("PH11", "TIM5_CH2"), 2),
            new(("PH12", "TIM5_CH3"), 2),
            new(("PI0", "TIM5_CH4"), 2),
            new(("PI5", "TIM8_CH1"), 3),
            new(("PI6", "TIM8_CH2"), 3),
            new(("PI7", "TIM8_CH3"), 3),
            new(("PI2", "TIM8_CH4"), 3),
            new(("PH6", "TIM12_CH1"), 2),
            new(("PH9", "TIM12_CH2"), 2),

            // ===== FDCAN =====
            new(("PH13", "FDCAN1_TX"), 9),
            new(("PH14", "FDCAN1_RX"), 9),
            new(("PI9", "FDCAN1_RX"), 9),

            // ===== ETH MII/RMII =====
            new(("PH2", "ETH_CRS"), 11),
            new(("PH3", "ETH_COL"), 11),
            new(("PH6", "ETH_RXD2"), 11),
            new(("PH7", "ETH_RXD3"), 11),
            new(("PI10", "ETH_RX_ER"), 11),

            // ===== DCMI =====
            new(("PA4", "DCMI_HSYNC"), 13),
            new(("PA6", "DCMI_PIXCLK"), 13),
            new(("PB7", "DCMI_VSYNC"), 13),
            new(("PC6", "DCMI_D0"), 13),
            new(("PC7", "DCMI_D1"), 13),
            new(("PC8", "DCMI_D2"), 13),
            new(("PC9", "DCMI_D3"), 13),
            new(("PC11", "DCMI_D4"), 13),
            new(("PB6", "DCMI_D5"), 13),
            new(("PB8", "DCMI_D6"), 13),
            new(("PB9", "DCMI_D7"), 13),
        ]);

    // DS12110 Table 8 FT_f pins supporting 20 mA I2C Fast-mode Plus (1 MHz) sink current.
    public static readonly FrozenSet<string> FmPlusCapablePins =
        Stm32H7BasePinAfData.MergeFmPlusPins("PH4", "PH5", "PH7", "PH8", "PH11", "PH12");

    public static bool IsFmPlusCapablePin(ChipPin pin) =>
        FmPlusCapablePins.Contains(pin.GpioName);

    public static uint Lookup(ChipPin pin, string signal) =>
        Stm32H7BasePinAfData.Lookup(Signals, pin, signal, "H743");

    internal static ChipPinData[] BuildTfbga240Bondout()
    {
        // Build lookup from pad/gpio name -> all AF signals defined in Signals table.
        var sigsByPin = new Dictionary<string, List<string>>(StringComparer.Ordinal);
        foreach (var (pinName, signal) in Signals.Keys)
        {
            if (!sigsByPin.TryGetValue(pinName, out var list))
            {
                list = [];
                sigsByPin[pinName] = list;
            }
            list.Add(signal);
        }

        // All 168 GPIO pads (PA0..PJ15, PK0..PK7) + 4 dual-pad analog-switch pads (PA0_C, PA1_C, PC2_C, PC3_C)
        // bonded on STM32H743XIH6 TFBGA240+25 (DS12110 Table 8).
        var padNames = new List<string>(172);
        for (char bank = 'A'; bank <= 'J'; bank++)
        {
            for (int line = 0; line < 16; line++)
            {
                padNames.Add($"P{bank}{line}");
            }
        }
        for (int line = 0; line < 8; line++)
        {
            padNames.Add($"PK{line}");
        }
        padNames.Add("PA0_C");
        padNames.Add("PA1_C");
        padNames.Add("PC2_C");
        padNames.Add("PC3_C");

        var result = new ChipPinData[padNames.Count];
        for (int i = 0; i < padNames.Count; i++)
        {
            string pad = padNames[i];
            var pinSigs = new HashSet<string>(StringComparer.Ordinal) { "GPIO" };
            if (sigsByPin.TryGetValue(pad, out var exact))
            {
                foreach (var s in exact) pinSigs.Add(s);
            }
            if (pad == "PA4")
            {
                pinSigs.Add("DAC1_OUT1");
            }
            else if (pad == "PA5")
            {
                pinSigs.Add("DAC1_OUT2");
            }
            result[i] = new ChipPinData(pad, string.Empty, 0, pinSigs.Order(StringComparer.Ordinal).ToArray());
        }
        return result;
    }
}
