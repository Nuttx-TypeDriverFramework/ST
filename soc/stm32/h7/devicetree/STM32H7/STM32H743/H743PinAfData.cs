using System.Collections.Frozen;

namespace ST.STM32.STM32H7.STM32H743;

// STM32H743 alternate-function deltas (136 entries) merged over Stm32H7BasePinAfData.CommonSignals (403 entries).
// Verified against ST STM32_open_pin_data (STM32H743XIHx.xml / GPIO-STM32H747_gpio_v1_0_Modes.xml),
// STM32H743xI Datasheet (DS12110 Tables 8-11), and RM0433, covering all TFBGA240+25 bonded ports PA..PK.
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

            // ===== LTDC RGB (STM32H743-only deltas over CommonSignals; DS12110) =====
            new(("PI0", "LTDC_G5"), 14),
            new(("PI1", "LTDC_G6"), 14),
            new(("PI2", "LTDC_G7"), 14),
            new(("PI4", "LTDC_B4"), 14),
            new(("PI5", "LTDC_B5"), 14),
            new(("PI6", "LTDC_B6"), 14),
            new(("PI7", "LTDC_B7"), 14),
            new(("PI9", "LTDC_VSYNC"), 14),
            new(("PI10", "LTDC_HSYNC"), 14),
            new(("PI11", "LTDC_G6"), 9),
            new(("PI12", "LTDC_HSYNC"), 14),
            new(("PI13", "LTDC_VSYNC"), 14),
            new(("PI14", "LTDC_CLK"), 14),
            new(("PI15", "LTDC_R0"), 14),
            new(("PI15", "LTDC_G2"), 9),
            new(("PJ0", "LTDC_R1"), 14),
            new(("PJ0", "LTDC_R7"), 9),
            new(("PJ1", "LTDC_R2"), 14),
            new(("PJ2", "LTDC_R3"), 14),
            new(("PJ3", "LTDC_R4"), 14),
            new(("PJ4", "LTDC_R5"), 14),
            new(("PJ5", "LTDC_R6"), 14),
            new(("PJ6", "LTDC_R7"), 14),
            new(("PJ7", "LTDC_G0"), 14),
            new(("PJ12", "LTDC_B0"), 14),
            new(("PJ12", "LTDC_G3"), 9),
            new(("PJ13", "LTDC_B1"), 14),
            new(("PJ13", "LTDC_B4"), 9),
            new(("PJ14", "LTDC_B2"), 14),
            new(("PJ15", "LTDC_B3"), 14),
            new(("PK3", "LTDC_B4"), 14),
            new(("PK4", "LTDC_B5"), 14),
            new(("PK5", "LTDC_B6"), 14),
            new(("PK6", "LTDC_B7"), 14),
            new(("PK7", "LTDC_DE"), 14),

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

    // STM32H743XIH6 TFBGA240+25 analog pin signals (84 ADC1/2/3_INP/INN + 2 DAC1_OUT;
    // verified against ST STM32_open_pin_data STM32H743XIHx.xml & DS12110 Table 9).
    private static readonly FrozenDictionary<string, string[]> Tfbga240AnalogSignals =
        new Dictionary<string, string[]>(StringComparer.Ordinal)
        {
            ["PA0"]   = ["ADC1_INP16"],
            ["PA0_C"] = ["ADC1_INN1", "ADC1_INP0", "ADC2_INN1", "ADC2_INP0"],
            ["PA1"]   = ["ADC1_INN16", "ADC1_INP17"],
            ["PA1_C"] = ["ADC1_INP1", "ADC2_INP1"],
            ["PA2"]   = ["ADC1_INP14", "ADC2_INP14"],
            ["PA3"]   = ["ADC1_INP15", "ADC2_INP15"],
            ["PA4"]   = ["ADC1_INP18", "ADC2_INP18", "DAC1_OUT1"],
            ["PA5"]   = ["ADC1_INN18", "ADC1_INP19", "ADC2_INN18", "ADC2_INP19", "DAC1_OUT2"],
            ["PA6"]   = ["ADC1_INP3", "ADC2_INP3"],
            ["PA7"]   = ["ADC1_INN3", "ADC1_INP7", "ADC2_INN3", "ADC2_INP7"],
            ["PB0"]   = ["ADC1_INN5", "ADC1_INP9", "ADC2_INN5", "ADC2_INP9"],
            ["PB1"]   = ["ADC1_INP5", "ADC2_INP5"],
            ["PC0"]   = ["ADC1_INP10", "ADC2_INP10", "ADC3_INP10"],
            ["PC1"]   = ["ADC1_INN10", "ADC1_INP11", "ADC2_INN10", "ADC2_INP11", "ADC3_INN10", "ADC3_INP11"],
            ["PC2"]   = ["ADC1_INN11", "ADC1_INP12", "ADC2_INN11", "ADC2_INP12", "ADC3_INN11", "ADC3_INP12"],
            ["PC2_C"] = ["ADC3_INN1", "ADC3_INP0"],
            ["PC3"]   = ["ADC1_INN12", "ADC1_INP13", "ADC2_INN12", "ADC2_INP13"],
            ["PC3_C"] = ["ADC3_INP1"],
            ["PC4"]   = ["ADC1_INP4", "ADC2_INP4"],
            ["PC5"]   = ["ADC1_INN4", "ADC1_INP8", "ADC2_INN4", "ADC2_INP8"],
            ["PF3"]   = ["ADC3_INP5"],
            ["PF4"]   = ["ADC3_INN5", "ADC3_INP9"],
            ["PF5"]   = ["ADC3_INP4"],
            ["PF6"]   = ["ADC3_INN4", "ADC3_INP8"],
            ["PF7"]   = ["ADC3_INP3"],
            ["PF8"]   = ["ADC3_INN3", "ADC3_INP7"],
            ["PF9"]   = ["ADC3_INP2"],
            ["PF10"]  = ["ADC3_INN2", "ADC3_INP6"],
            ["PF11"]  = ["ADC1_INP2"],
            ["PF12"]  = ["ADC1_INN2", "ADC1_INP6"],
            ["PF13"]  = ["ADC2_INP2"],
            ["PF14"]  = ["ADC2_INN2", "ADC2_INP6"],
            ["PH2"]   = ["ADC3_INP13"],
            ["PH3"]   = ["ADC3_INN13", "ADC3_INP14"],
            ["PH4"]   = ["ADC3_INN14", "ADC3_INP15"],
            ["PH5"]   = ["ADC3_INN15", "ADC3_INP16"],
        }.ToFrozenDictionary(StringComparer.Ordinal);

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
            if (Tfbga240AnalogSignals.TryGetValue(pad, out var analog))
            {
                foreach (var s in analog) pinSigs.Add(s);
            }
            result[i] = new ChipPinData(pad, string.Empty, 0, pinSigs.Order(StringComparer.Ordinal).ToArray());
        }
        return result;
    }
}
