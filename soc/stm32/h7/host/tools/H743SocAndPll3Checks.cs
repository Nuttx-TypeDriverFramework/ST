#:project ../Stm32H7Host.csproj
#:property PublishAot=false
using System.Text.Json;
using CSConfig.Hardware;
using CSConfig.NuttX;
using CSConfig.NuttX.Families;
using ST.STM32.STM32H7;
using ST.STM32.STM32H7.Host;
using ST.STM32.STM32H7.STM32H743;

static void Check(bool cond, string msg)
{
    if (!cond)
        throw new InvalidOperationException("H743 check failed: " + msg);
}

var chip = STM32H743XIH6.Chip;

// 1. Silicon identity, memory topology (MPU R6 D2_SRAM12 256 KB + R14 D2_SRAM3 32 KB + D3_SRAM4 64 KB), and LTDC MasterId=10
Check(chip.Part == "STM32H743XIH6", "Part name mismatch");
Check(chip.Package == "TFBGA240+25", "Package mismatch");
Check(chip.NuttxPart == "STM32H743XI", "NuttxPart mismatch");
Check(chip.Identity["cmsis_part_define"] == "STM32H743xx", "cmsis_part_define mismatch");
Check(chip.FlashBytes == 2 * 1024 * 1024, "Flash must be 2 MB");
Check(chip.AxiSramBytes == 512 * 1024, "AXI SRAM must be 512 KB");
Check(chip.D2Sram12Bytes == 256 * 1024, "D2_SRAM12 must be 256 KB");
Check(chip.D2Sram3Bytes == 32 * 1024, "D2_SRAM3 must be 32 KB");
Check(chip.D3Sram4Bytes == 64 * 1024, "D3_SRAM4 must be 64 KB");
Check(PartSelection.LtdcMasterId == 10u, "LtdcMasterId must be 10");

ulong ltdcBit = 1UL << (int)PartSelection.LtdcMasterId;
var winByName = chip.MemoryWindows.ToDictionary(w => w.Name, StringComparer.Ordinal);
Check(winByName.ContainsKey("FLASH") && winByName["FLASH"].Size == 2UL * 1024 * 1024 && (winByName["FLASH"].MasterMask & ltdcBit) != 0, "FLASH window mismatch");
Check(winByName.ContainsKey("AXI_SRAM") && winByName["AXI_SRAM"].Size == 512UL * 1024 && (winByName["AXI_SRAM"].MasterMask & ltdcBit) != 0, "AXI_SRAM window mismatch");
Check(winByName.ContainsKey("D2_SRAM12") && winByName["D2_SRAM12"].CpuBase == 0x30000000UL && winByName["D2_SRAM12"].Size == 256UL * 1024 && (winByName["D2_SRAM12"].MasterMask & ltdcBit) != 0, "D2_SRAM12 window mismatch");
Check(winByName.ContainsKey("D2_SRAM3") && winByName["D2_SRAM3"].CpuBase == 0x30040000UL && winByName["D2_SRAM3"].Size == 32UL * 1024 && (winByName["D2_SRAM3"].MasterMask & ltdcBit) != 0, "D2_SRAM3 window mismatch");
Check(!winByName.ContainsKey("D2_SRAM"), "H743 must split D2 SRAM into D2_SRAM12 and D2_SRAM3");
Check(winByName.ContainsKey("D3_SRAM4") && winByName["D3_SRAM4"].Size == 64UL * 1024 && (winByName["D3_SRAM4"].MasterMask & ltdcBit) == 0, "D3_SRAM4 window mismatch");
Check((winByName["ITCM"].MasterMask & ltdcBit) == 0 && (winByName["DTCM"].MasterMask & ltdcBit) == 0, "ITCM/DTCM must NOT be LTDC-reachable");
Check((PartSelection.SdramHeapMastersMask & ltdcBit) != 0, "SdramHeapMastersMask must include LTDC");
Check((PartSelection.FmcMastersMask & ltdcBit) != 0, "FmcMastersMask must include LTDC");

// 2. Peripheral routing facts (LTDC, ADC3 16-bit, USB2_OTG_FS, I2C2/4, FMC, SDMMC1/2, TIM3, QUADSPI)
Check(chip.LTDC.RegisterBase == 0x50001000u && chip.LTDC.InterruptNumber == 88 && chip.LTDC.ErrorInterruptNumber == 89 && chip.LTDC.DmaMasterId == 10u, "LTDC route mismatch");
Check(chip.ADC3.MaxResolutionBits == 16 && !chip.ADC3.IsAdc3V90 && chip.ADC3.UsesBdma, "H743 ADC3 must be 16-bit non-V90");
Check(chip.USB2_OTG_FS.RegisterBase == 0x40080000u && chip.USB2_OTG_FS.InterruptNumber == 101 && chip.USB2_OTG_FS.SignalPrefix == "USB_OTG_FS", "USB2_OTG_FS route mismatch");
Check(chip.I2C2.PeriphClkMacro == "RCC_PERIPHCLK_I2C123", "H743 I2C2 must use RCC_PERIPHCLK_I2C123");
Check(chip.AvailableInstances.Contains("GPIOI") && chip.AvailableInstances.Contains("QUADSPI"), "H743 must expose GPIOI and QUADSPI");
Check(!chip.AvailableInstances.Contains("I2C5") && !chip.AvailableInstances.Contains("FDCAN3") && !chip.AvailableInstances.Contains("OCTOSPI1"), "H743 must not expose H723-only peripherals");

// 3. Pin AF verification: ALL 28 LTDC 24-bit RGB888 AF14 pins (PI12..15, PJ0..15, PK0..7)
(ChipPin Pin, string Signal)[] ltdc28 =
[
    (chip.PI12, "LTDC_HSYNC"), (chip.PI13, "LTDC_VSYNC"), (chip.PI14, "LTDC_CLK"), (chip.PK7, "LTDC_DE"),
    (chip.PI15, "LTDC_R0"), (chip.PJ0, "LTDC_R1"), (chip.PJ1, "LTDC_R2"), (chip.PJ2, "LTDC_R3"),
    (chip.PJ3,  "LTDC_R4"), (chip.PJ4, "LTDC_R5"), (chip.PJ5, "LTDC_R6"), (chip.PJ6, "LTDC_R7"),
    (chip.PJ7,  "LTDC_G0"), (chip.PJ8, "LTDC_G1"), (chip.PJ9, "LTDC_G2"), (chip.PJ10, "LTDC_G3"),
    (chip.PJ11, "LTDC_G4"), (chip.PK0, "LTDC_G5"), (chip.PK1, "LTDC_G6"), (chip.PK2, "LTDC_G7"),
    (chip.PJ12, "LTDC_B0"), (chip.PJ13, "LTDC_B1"), (chip.PJ14, "LTDC_B2"), (chip.PJ15, "LTDC_B3"),
    (chip.PK3,  "LTDC_B4"), (chip.PK4, "LTDC_B5"), (chip.PK5, "LTDC_B6"), (chip.PK6, "LTDC_B7"),
];
foreach (var (pin, sig) in ltdc28)
{
    Check(pin.AlternateFunction(sig) == 14u, $"Expected AF14 for {pin.Name}/{sig}");
}
Check(chip.PB0.AlternateFunction("TIM3_CH3") == 2u, "BL_CTR PB0 TIM3_CH3 must be AF2");
Check(chip.PB10.AlternateFunction("I2C2_SCL") == 4u && chip.PB11.AlternateFunction("I2C2_SDA") == 4u, "I2C2 PB10/PB11 AF4");
Check(chip.PD12.AlternateFunction("I2C4_SCL") == 4u && chip.PD13.AlternateFunction("I2C4_SDA") == 4u, "I2C4 PD12/PD13 AF4");
Check(chip.PA9.AlternateFunction("USART1_TX") == 7u && chip.PA10.AlternateFunction("USART1_RX") == 7u, "USART1 PA9/PA10 AF7");
Check(chip.PA11.AlternateFunction("USB_OTG_FS_DM") == 10u && chip.PA12.AlternateFunction("USB_OTG_FS_DP") == 10u, "USB FS PA11/PA12 AF10");
Check(chip.PC1.AlternateFunction("SDMMC2_CK") == 9u && chip.PA0.AlternateFunction("SDMMC2_CMD") == 9u, "SDMMC2 PC1/PA0 AF9");

// 4. H743ClockPlan: 25 MHz HSE -> 480 MHz SYSCLK (VOS0, LdoOnly), 240 MHz HCLK, 120 MHz APB, PLL2R=200 MHz -> 100 MHz FMC SDCLK
var clockPlan = new H743ClockPlan
{
    HseCrystalHz = 25_000_000,
    SupplyMode = H743SupplyMode.LdoOnly,
    Pll1Source = Pll1ClockSource.HseCrystal,
    Pll1M = 5, Pll1N = 192, Pll1P = 2, Pll1Q = 4,
    SystemSource = SystemClockSource.Pll1P,
    CpuDivider = 1, AhbDivider = 2,
    Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
    Pll2M = 5, Pll2N = 80, Pll2R = 2,
    FmcSource = FmcClockSource.Pll2R,
    UsbSource = UsbClockSource.Hsi48,
    HasLseCrystal = true,
};
clockPlan.Validate();
Check(clockPlan.CpuHz == 480_000_000u, $"Expected 480 MHz CPU, got {clockPlan.CpuHz}");
Check(clockPlan.HclkHz == 240_000_000u, $"Expected 240 MHz HCLK, got {clockPlan.HclkHz}");
Check(clockPlan.Pclk1Hz == 120_000_000u && clockPlan.Pclk2Hz == 120_000_000u, "Expected 120 MHz APB1/2");
Check(clockPlan.FmcKerHz == 200_000_000u, $"Expected 200 MHz FMC kernel clock, got {clockPlan.FmcKerHz}");
Check(clockPlan.MaxFmcSdclkHz == 100_000_000u, "H743 MaxFmcSdclkHz must be 100 MHz");
Check(clockPlan.UsbKerHz == 48_000_000u && clockPlan.UsbCrsSync, "USB HSI48 + CRS mismatch");

// Negative: ExternalBypass cannot exceed 400 MHz (VOS0 requires LdoOnly)
bool bypassRejected = false;
try
{
    new H743ClockPlan
    {
        HseCrystalHz = 25_000_000,
        SupplyMode = H743SupplyMode.ExternalBypass,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 5, Pll1N = 192, Pll1P = 2,
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
    }.Validate();
}
catch (InvalidDataException) { bypassRejected = true; }
Check(bypassRejected, "ExternalBypass > 400 MHz must be rejected");

// 5. FMC 32-bit Bank 2 SDRAM (IS42S32800J-7BLI @ 0xD0000000, 32 MB, 100 MHz SDCLK) + >100 MHz negative test
var clkAdapter = Stm32H7Clock.From(clockPlan);
var sdram = Stm32H7FmcSdram.Create32Bit(
    name: "sdram0",
    part: chip,
    clockPlan: clkAdapter,
    instance: chip.FMC,
    bank: FmcSdramBank.Bank2,
    address: [chip.PF0, chip.PF1, chip.PF2, chip.PF3, chip.PF4, chip.PF5, chip.PF12, chip.PF13, chip.PF14, chip.PF15, chip.PG0, chip.PG1],
    bankAddress: [chip.PG4, chip.PG5],
    data: [
        chip.PD14, chip.PD15, chip.PD0, chip.PD1, chip.PE7, chip.PE8, chip.PE9, chip.PE10,
        chip.PE11, chip.PE12, chip.PE13, chip.PE14, chip.PE15, chip.PD8, chip.PD9, chip.PD10,
        chip.PH8, chip.PH9, chip.PH10, chip.PH11, chip.PH12, chip.PH13, chip.PH14, chip.PH15,
        chip.PI0, chip.PI1, chip.PI2, chip.PI3, chip.PI6, chip.PI7, chip.PI9, chip.PI10
    ],
    byteMasks: [chip.PE0, chip.PE1, chip.PI4, chip.PI5],
    sdclk: chip.PG8,
    sdcke: chip.PH7,
    sdne: chip.PH6,
    sdnras: chip.PF11,
    sdncas: chip.PG15,
    sdnwe: chip.PC0,
    columnBits: 9,
    rowBits: 12,
    internalBanks: 4,
    timing: new FmcSdramTiming(2, 8, 5, 7, 3, 2, 2),
    sdClockDivider: 2,
    casLatency: 2,
    readBurst: true,
    readPipeDelay: 1);
var sdramCtx = new ValidationContext();
sdram.Validate(sdramCtx);
Check(!sdramCtx.HasErrors, "32-bit Bank2 SDRAM validation errors: " + string.Join("; ", sdramCtx.Diagnostics));
Check(sdram.CpuBase == 0xD0000000u && sdram.SizeBytes == 32UL * 1024 * 1024 && sdram.SdclkHz == 100_000_000u, "32-bit Bank2 SDRAM geometry/clock mismatch");
Check(sdram.MemoryWindows.Single().MasterMask == PartSelection.FmcMastersMask && (sdram.MemoryWindows.Single().MasterMask & ltdcBit) != 0, "SDRAM window must include LTDC");

// Negative: H743 SDRAM with 240 MHz D1HCLK / 2 = 120 MHz > 100 MHz DS12110 ceiling must fail!
var badFmcClock = new H743ClockPlan
{
    HseCrystalHz = 25_000_000,
    Pll1Source = Pll1ClockSource.HseCrystal,
    Pll1M = 5, Pll1N = 192, Pll1P = 2,
    SystemSource = SystemClockSource.Pll1P,
    CpuDivider = 1, AhbDivider = 2,
    Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
    FmcSource = FmcClockSource.D1Hclk, // 240 MHz / 2 = 120 MHz > 100 MHz!
};
var badSdram = Stm32H7FmcSdram.Create32Bit(
    "sdram_over", chip, Stm32H7Clock.From(badFmcClock), chip.FMC, FmcSdramBank.Bank2,
    address: sdram.AddressPins, bankAddress: sdram.BankAddressPins, data: sdram.DataPins, byteMasks: sdram.ByteMaskPins,
    sdclk: chip.PG8, sdcke: chip.PH7, sdne: chip.PH6, sdnras: chip.PF11, sdncas: chip.PG15, sdnwe: chip.PC0,
    columnBits: 9, rowBits: 12, internalBanks: 4, timing: new FmcSdramTiming(2, 8, 5, 7, 3, 2, 2));
var badCtx = new ValidationContext();
badSdram.Validate(badCtx);
Check(badCtx.HasErrors && badCtx.Diagnostics.Any(d => d.Category == "OSCFG_CLOCK_CONFLICT"), "H743 120 MHz SDCLK must fail OSCFG_CLOCK_CONFLICT");

// 6. Stm32H7Pll3Solver: Single panel WKS70WSV078-WCT (51.2 MHz, [40.8, 67.2] MHz) from 25 MHz HSE
var wks70 = new Stm32H7PixelClockConstraint("WKS70WSV078-WCT", 40_800_000u, 51_200_000u, 67_200_000u);
var solSingle = clkAdapter.SolvePll3ForPixelClocks([wks70]);
Check(solSingle.Pll3M is >= 1 and <= 63 && solSingle.Pll3N is >= 4 and <= 512 && solSingle.Pll3R is >= 1 and <= 128, "Single panel PLL3 bounds");
Check(solSingle.PanelDividers[0].ActualPclkHz is >= 40_800_000u and <= 67_200_000u, "Single panel PCLK out of bounds");
Check(solSingle.MaxRelativeError < 0.01, $"Single panel relative error {solSingle.MaxRelativeError:P3} >= 1%");
Console.WriteLine($"Single WKS70 solve: M={solSingle.Pll3M} N={solSingle.Pll3N} R={solSingle.Pll3R} VCO={solSingle.VcoHz / 1e6:F1}MHz PCLK={solSingle.PanelDividers[0].ActualPclkHz / 1e6:F3}MHz err={solSingle.MaxRelativeError:P3}");

// 7. Stm32H7Pll3Solver: Multi-panel joint VCO3 solve (WKS70 51.2 MHz + 800x480 33.0 MHz + 480x272 9.0 MHz) + shared 48 MHz USB PLL3Q
var p800 = new Stm32H7PixelClockConstraint("Panel800x480", 26_400_000u, 33_000_000u, 46_800_000u);
var p480 = new Stm32H7PixelClockConstraint("Panel480x272", 5_000_000u, 9_000_000u, 12_000_000u);
var solMulti = clkAdapter.SolvePll3ForPixelClocks([wks70, p800, p480]);
Check(solMulti.PanelDividers.Count == 3, "Multi-panel must emit 3 dividers");
Check(solMulti.MaxRelativeError < 0.02, $"Multi-panel max error {solMulti.MaxRelativeError:P3} too high");
foreach (var d in solMulti.PanelDividers)
{
    Console.WriteLine($"  Multi-panel {d.Label}: R={d.Pll3R} PCLK={d.ActualPclkHz / 1e6:F3}MHz err={d.RelativeError:P3}");
}

bool okUsb = Stm32H7Pll3Solver.TrySolve(
    25_000_000u, [wks70, p800, p480], out var solMultiUsb, out var errUsb, requireUsb48MHz: true);
Check(okUsb, "Multi-panel + USB 48 MHz solve failed: " + errUsb);
Check(solMultiUsb.Pll3Q > 0 && Stm32H7ClockPlan.IsUsbClockInRange(solMultiUsb.VcoHz, solMultiUsb.Pll3Q, false), "USB PLL3Q out of 48 MHz spec");
Console.WriteLine($"Multi+USB solve: M={solMultiUsb.Pll3M} N={solMultiUsb.Pll3N} Q={solMultiUsb.Pll3Q} VCO={solMultiUsb.VcoHz / 1e6:F1}MHz USB={solMultiUsb.VcoHz / solMultiUsb.Pll3Q / 1e6:F3}MHz maxErr={solMultiUsb.MaxRelativeError:P3}");

// 8. Manual override honored & validated (M=5, N=144, R=14 -> VCO3=720 MHz, PCLK=51.429 MHz)
var manualClock = new H743ClockPlan
{
    HseCrystalHz = 25_000_000,
    Pll1Source = Pll1ClockSource.HseCrystal,
    Pll1M = 5, Pll1N = 192, Pll1P = 2,
    SystemSource = SystemClockSource.Pll1P,
    CpuDivider = 1, AhbDivider = 2,
    Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
    Pll3M = 5, Pll3N = 144, Pll3R = 14,
};
manualClock.Validate();
Check(manualClock.LtdcKerHz == 720_000_000u / 14u, "Manual H743ClockPlan.LtdcKerHz mismatch");
var solManual = Stm32H7Clock.From(manualClock).SolvePll3ForPixelClocks([wks70, p800, p480]);
Check(solManual.Pll3M == 5 && solManual.Pll3N == 144 && solManual.Pll3R == 14, "Manual override must be preserved verbatim");
Check(solManual.PanelDividers[1].Pll3R == 22 && solManual.PanelDividers[2].Pll3R == 80, "Derived board dividers on 720 MHz VCO3 must be 22 and 80");

// 9. Negative: impossible joint constraint must fail cleanly
var impossible = new Stm32H7PixelClockConstraint("Impossible", 1_000_000u, 1_000_000u, 1_000_000u);
var tooHigh = new Stm32H7PixelClockConstraint("TooHigh", 150_000_000u, 150_000_000u, 150_000_000u);
bool okImpossible = Stm32H7Pll3Solver.TrySolve(25_000_000u, [impossible, tooHigh], out _, out var errImp);
Check(!okImpossible && !string.IsNullOrWhiteSpace(errImp), "Impossible joint VCO3 must fail cleanly");

// 10. Full STM32H743XIH6 LTDC Mainboard (32-bit SDRAM2 + TIM3/PWM PB0 + 28-pin RGB888 WKS70WSV078-WCT)
//     + Gate 1 Derived Board (.WithPanel(RgbPanel.Panel480x272, reset: lcdRst))
{
    var mainBoard = new H743LtdcMainBoard();
    var derivedBoard = new H743LtdcDerived480Board();
    var profile = HardwareProfile.From(mainBoard, [(derivedBoard, "devicetree/derived/panel_480.cs")]);

    Check(profile.ConfigRequirements.Any(r => r.Symbol == "STM32H7_LTDC" && r.Required),
        "Profile must require CONFIG_STM32H7_LTDC");
    Check(profile.ConfigRequirements.Any(r => r.Symbol == "OS_DISPLAY" && r.Required),
        "Profile must require CONFIG_OS_DISPLAY");
    Check(profile.ConfigRequirements.Any(r => r.Symbol == "OS_DMA" && r.Required),
        "Profile must require CONFIG_OS_DMA");

    var temp = Directory.CreateTempSubdirectory("stm32h743-ltdc-check-");
    try
    {
        PlatformArtifacts.Write(temp.FullName, profile);
        string genDir = Path.Combine(temp.FullName, "generated", "typed");
        string fwC = File.ReadAllText(Path.Combine(genDir, "typed_firmware.c"));
        string devH = File.ReadAllText(Path.Combine(genDir, "devices.h"));
        byte[] mainDtb = File.ReadAllBytes(Path.Combine(genDir, "board.dtb"));
        byte[] derivedDtb = File.ReadAllBytes(Path.Combine(genDir, "h743ltdcderived480board.dtb"));

        Check(fwC.Contains("stm32h7_ltdc_driver", StringComparison.Ordinal) &&
              fwC.Contains("g_os_drv_priv_stm32h7_ltdc_driver[1u]", StringComparison.Ordinal) &&
              fwC.Contains("OS_FAMILY_DISPLAY", StringComparison.Ordinal) &&
              fwC.Contains("OS_FAMILY_FLAG_SESSION_PARKED", StringComparison.Ordinal) &&
              fwC.Contains("g_os_display_devs[1u]", StringComparison.Ordinal) &&
              fwC.Contains("g_stm32h7_clock_config", StringComparison.Ordinal),
            "typed_firmware.c missing expected LTDC / OS_FAMILY_DISPLAY / PLL3 emission");

        Check(devH.Contains("OS_ALIAS_DISPLAY", StringComparison.Ordinal) &&
              devH.Contains("<nuttx/typed/display.h>", StringComparison.Ordinal),
            "devices.h missing OS_ALIAS_DISPLAY");

        using var mainDoc = JsonDocument.Parse(FdtDecoder.DecodeToJson(mainDtb));
        using var derivedDoc = JsonDocument.Parse(FdtDecoder.DecodeToJson(derivedDtb));

        string mainFp = mainDoc.RootElement.GetProperty("root").GetProperty("properties")
            .GetProperty("firmware-fingerprint").GetProperty("hex").GetString()!;
        string derivedFp = derivedDoc.RootElement.GetProperty("root").GetProperty("properties")
            .GetProperty("firmware-fingerprint").GetProperty("hex").GetString()!;
        Check(mainFp == derivedFp, "Main and derived LTDC DTBs must share exact firmware-fingerprint");

        var mainLcdNode = mainDoc.RootElement.GetProperty("root").GetProperty("nodes")
            .GetProperty("devices").GetProperty("nodes").GetProperty("lcd0").GetProperty("nodes");
        var mainHw = mainLcdNode.GetProperty("hw-config").GetProperty("properties");
        var mainFam = mainLcdNode.GetProperty("family-config").GetProperty("properties");

        uint mainWidth = mainHw.GetProperty("width").GetProperty("value").GetUInt32();
        uint mainHeight = mainHw.GetProperty("height").GetProperty("value").GetUInt32();
        uint mainMaster = mainHw.GetProperty("dma_master_id").GetProperty("value").GetUInt32();
        uint mainPll3R = mainHw.GetProperty("pll3r_div").GetProperty("value").GetUInt32();
        uint mainPclk = mainHw.GetProperty("pixel_clock_hz").GetProperty("value").GetUInt32();
        Check(mainWidth == 1024 && mainHeight == 600 && mainMaster == 10u,
            "Main board LTDC hw-config geometry/master mismatch");
        Check(mainPll3R is >= 1 and <= 128 && mainPclk is >= 40_800_000u and <= 67_200_000u,
            $"Main board auto-solved PLL3R={mainPll3R} PCLK={mainPclk} out of WKS70 range");
        Check(mainFam.GetProperty("reset_gpio_dev").GetProperty("type").GetString() == "empty" &&
              mainFam.GetProperty("backlight_dev").GetProperty("type").GetString() == "u32",
            "Main board LTDC family-config reset/backlight refs mismatch");

        // Verify 28 packed RGB888 pins (28 * 4 = 112 bytes) in single GPIO resource
        var mainResNodes = mainLcdNode.GetProperty("resources").GetProperty("nodes");
        bool found28Pins = false;
        foreach (var rProp in mainResNodes.EnumerateObject())
        {
            var rCfg = rProp.Value.GetProperty("nodes").GetProperty("config").GetProperty("properties");
            if (rCfg.TryGetProperty("pin_count", out var pc) && pc.GetProperty("value").GetUInt32() == 28u)
                found28Pins = true;
        }
        Check(found28Pins, "Main board LTDC must pack all 28 RGB888 pins into a single GPIO resource");

        var derivedLcdNode = derivedDoc.RootElement.GetProperty("root").GetProperty("nodes")
            .GetProperty("devices").GetProperty("nodes").GetProperty("lcd0").GetProperty("nodes");
        var derivedHw = derivedLcdNode.GetProperty("hw-config").GetProperty("properties");
        var derivedFam = derivedLcdNode.GetProperty("family-config").GetProperty("properties");

        uint dWidth = derivedHw.GetProperty("width").GetProperty("value").GetUInt32();
        uint dHeight = derivedHw.GetProperty("height").GetProperty("value").GetUInt32();
        uint dPll3R = derivedHw.GetProperty("pll3r_div").GetProperty("value").GetUInt32();
        uint dPclk = derivedHw.GetProperty("pixel_clock_hz").GetProperty("value").GetUInt32();
        Check(dWidth == 480 && dHeight == 272, "Derived board LTDC hw-config geometry mismatch");
        Check(dPll3R is >= 1 and <= 128 && dPclk is >= 5_000_000u and <= 12_000_000u,
            $"Derived board auto-solved PLL3R={dPll3R} PCLK={dPclk} out of 480x272 range");
        Check(derivedFam.GetProperty("reset_gpio_dev").GetProperty("type").GetString() == "u32" &&
              derivedFam.GetProperty("backlight_dev").GetProperty("type").GetString() == "u32",
            "Derived board LTDC family-config must include both reset_gpio_dev and backlight_dev");

        // Verify both boards share the EXACT SAME solved PLL3 VCO3!
        Console.WriteLine($"H743 LTDC E2E: Main 1024x600 R={mainPll3R} PCLK={mainPclk / 1e6:F3}MHz | Derived 480x272 R={dPll3R} PCLK={dPclk / 1e6:F3}MHz");
        ulong mainVcoEst = (ulong)mainPclk * mainPll3R;
        ulong derivedVcoEst = (ulong)dPclk * dPll3R;
        Check(Math.Abs((long)mainVcoEst - (long)derivedVcoEst) <= (long)Math.Max(mainPll3R, dPll3R),
            $"Main VCO3 ({mainVcoEst}) and derived VCO3 ({derivedVcoEst}) must match");
    }
    finally
    {
        temp.Delete(recursive: true);
    }
}

// 11. Bandwidth auto-discovery negative check: 16-bit SDRAM @ 100 MHz + 1024x600 RGB888 MUST fail OSCFG_DISPLAY_BANDWIDTH!
{
    bool threwBw = false;
    try
    {
        _ = HardwareProfile.From(new H743Ltdc16BitSdramOverBudgetBoard());
    }
    catch (InvalidDataException ex) when (ex.Message.Contains("OSCFG_DISPLAY_BANDWIDTH", StringComparison.Ordinal))
    {
        threwBw = true;
    }
    Check(threwBw, "16-bit Stm32H7FmcSdram + 1024x600 RGB888 must fail OSCFG_DISPLAY_BANDWIDTH");
}

// 12. LTDC negative checks: vfp == 0, CFBP/CFBLL > 8191, invalid AF14 pin, pin conflict
{
    var lcdPins = H743LtdcMainBoard.Lcd1Pins;

    // 12a. vfp == 0
    var badVfpNode = Stm32H7Ltdc.Create(
        "lcd_vfp0", chip, clockPlan, chip.LTDC,
        panel: H743LtdcMainBoard.TestPanel1024x600 with { Vfp = 0 },
        pins: lcdPins);
    var vfpCtx = new ValidationContext();
    badVfpNode.Validate(vfpCtx);
    Check(vfpCtx.HasErrors && vfpCtx.Diagnostics.Any(d => d.Description.Contains("VFP", StringComparison.Ordinal)),
        "vfp == 0 must be rejected");

    // 12b. CFBP / CFBLL > 8191 (2800 * 3 = 8400 -> CFBP=8448 > 8191)
    var badCfbNode = Stm32H7Ltdc.Create(
        "lcd_wide", chip, clockPlan, chip.LTDC,
        panel: H743LtdcMainBoard.TestPanel1024x600 with { Width = 2800 },
        pins: lcdPins);
    var cfbCtx = new ValidationContext();
    badCfbNode.Validate(cfbCtx);
    Check(cfbCtx.HasErrors &&
          cfbCtx.Diagnostics.Any(d => d.Description.Contains("CFBP", StringComparison.Ordinal)) &&
          cfbCtx.Diagnostics.Any(d => d.Description.Contains("CFBLL", StringComparison.Ordinal)),
        "CFBP/CFBLL > 8191 must be rejected");

    // 12c. Invalid AF14 pin (PA0 does not support LTDC_CLK)
    var badPins = Stm32H7LtdcPins.Rgb888(
        red: lcdPins.Red, green: lcdPins.Green, blue: lcdPins.Blue,
        pclk: chip.PA0, hsync: lcdPins.Hsync, vsync: lcdPins.Vsync, den: lcdPins.Den);
    var badPinNode = Stm32H7Ltdc.Create(
        "lcd_badpin", chip, clockPlan, chip.LTDC,
        panel: H743LtdcMainBoard.TestPanel1024x600,
        pins: badPins);
    var pinCtx = new ValidationContext();
    badPinNode.Validate(pinCtx);
    Check(pinCtx.HasErrors && pinCtx.Diagnostics.Any(d => d.Category == "OSCFG_PIN_CONFLICT"),
        "Invalid LTDC_CLK pin (PA0) must fail OSCFG_PIN_CONFLICT");

    // 12d. Cross-device pin overlap (claiming PI14 as GPIO while used by LTDC_CLK)
    bool threwConflict = false;
    try
    {
        _ = HardwareProfile.From(new H743LtdcPinConflictBoard());
    }
    catch (InvalidDataException ex) when (ex.Message.Contains("OSCFG_PIN_CONFLICT", StringComparison.Ordinal))
    {
        threwConflict = true;
    }
    Check(threwConflict, "Overlapping LTDC pin with GPIO must fail OSCFG_PIN_CONFLICT");
}

Console.WriteLine("All H743SocAndPll3Checks passed.");
return 0;

sealed class H743LtdcMainBoard : BoardDefinition
{
    public static readonly PartSelection H743 = STM32H743XIH6.Chip;

    public static readonly H743ClockPlan ClockPlan = new()
    {
        HseCrystalHz = 25_000_000,
        SupplyMode = H743SupplyMode.LdoOnly,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 5, Pll1N = 192, Pll1P = 2, Pll1Q = 4,
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
        Pll2M = 5, Pll2N = 80, Pll2R = 2,
        FmcSource = FmcClockSource.Pll2R,
        UsbSource = UsbClockSource.Hsi48,
        HasLseCrystal = true,
    };

    public static readonly RgbPanel TestPanel1024x600 = new(
        Name: "TestPanel1024x600",
        Width: 1024,
        Height: 600,
        Hsw: 20,
        Hbp: 140,
        Hfp: 160,
        Vsh: 3,
        Vbp: 20,
        Vfp: 12,
        PclkMinHz: 40_800_000u,
        PclkTypHz: 51_200_000u,
        PclkMaxHz: 67_200_000u,
        DefaultFormat: DisplayPixelFormat.Rgb888,
        HsyncPolarity: DisplaySignalPolarity.ActiveLow,
        VsyncPolarity: DisplaySignalPolarity.ActiveLow,
        DePolarity: DisplaySignalPolarity.ActiveLow,
        PixelClockEdge: DisplayPixelClockEdge.SampleRising,
        ResetPulseMs: 10,
        ResetSettleMs: 120,
        PowerOnBlankFrames: 2);

    public static readonly RgbPanel TestPanel480x272 = new(
        Name: "TestPanel480x272",
        Width: 480,
        Height: 272,
        Hsw: 1,
        Hbp: 40,
        Hfp: 5,
        Vsh: 1,
        Vbp: 8,
        Vfp: 8,
        PclkMinHz: 5_000_000u,
        PclkTypHz: 9_000_000u,
        PclkMaxHz: 12_000_000u,
        DefaultFormat: DisplayPixelFormat.Rgb565,
        HsyncPolarity: DisplaySignalPolarity.ActiveLow,
        VsyncPolarity: DisplaySignalPolarity.ActiveLow,
        DePolarity: DisplaySignalPolarity.ActiveLow,
        PixelClockEdge: DisplayPixelClockEdge.SampleRising,
        ResetPulseMs: 10,
        ResetSettleMs: 120,
        PowerOnBlankFrames: 2);

    public static readonly Stm32H7LtdcPins Lcd1Pins = Stm32H7LtdcPins.Rgb888(
        red:   [H743.PI15, H743.PJ0, H743.PJ1, H743.PJ2, H743.PJ3, H743.PJ4, H743.PJ5, H743.PJ6],
        green: [H743.PJ7,  H743.PJ8, H743.PJ9, H743.PJ10, H743.PJ11, H743.PK0, H743.PK1, H743.PK2],
        blue:  [H743.PJ12, H743.PJ13, H743.PJ14, H743.PJ15, H743.PK3, H743.PK4, H743.PK5, H743.PK6],
        pclk:  H743.PI14, hsync: H743.PI12, vsync: H743.PI13, den: H743.PK7);

    public static Stm32H7FmcSdramNode CreateMainSdram() => Stm32H7FmcSdram.Create32Bit(
        "sdram0", H743, Stm32H7Clock.From(ClockPlan), H743.FMC, FmcSdramBank.Bank2,
        address: [H743.PF0, H743.PF1, H743.PF2, H743.PF3, H743.PF4, H743.PF5, H743.PF12, H743.PF13, H743.PF14, H743.PF15, H743.PG0, H743.PG1],
        bankAddress: [H743.PG4, H743.PG5],
        data: [
            H743.PD14, H743.PD15, H743.PD0, H743.PD1, H743.PE7, H743.PE8, H743.PE9, H743.PE10,
            H743.PE11, H743.PE12, H743.PE13, H743.PE14, H743.PE15, H743.PD8, H743.PD9, H743.PD10,
            H743.PH8, H743.PH9, H743.PH10, H743.PH11, H743.PH12, H743.PH13, H743.PH14, H743.PH15,
            H743.PI0, H743.PI1, H743.PI2, H743.PI3, H743.PI6, H743.PI7, H743.PI9, H743.PI10
        ],
        byteMasks: [H743.PE0, H743.PE1, H743.PI4, H743.PI5],
        sdclk: H743.PG8, sdcke: H743.PH7, sdne: H743.PH6,
        sdnras: H743.PF11, sdncas: H743.PG15, sdnwe: H743.PC0,
        columnBits: 9, rowBits: 12, internalBanks: 4,
        timing: new FmcSdramTiming(2, 8, 5, 7, 3, 2, 2),
        sdClockDivider: 2, casLatency: 2, readBurst: true, readPipeDelay: 1);

    public override IChip Chip => H743;
    public override IClockPlan Clock => Stm32H7Clock.From(ClockPlan);

    public override IEnumerable<IDeviceNode> Devices
    {
        get
        {
            var sdram = CreateMainSdram();
            var tim3 = Stm32H7Tim.Create(
                "tim3", H743, Stm32H7Clock.From(ClockPlan), H743.TIM3,
                periodNs: PwmFamily.FreqHz(20_000),
                periodPolicy: PwmPeriodPolicy.Fixed);
            var bl0 = Stm32H7Pwm.Create(
                "bl0", parent: tim3, channel: TimChannel.Ch3, pin: H743.PB0,
                polarity: PwmPolarity.ActiveHigh, idleLevel: PwmIdleLevel.Low);
            var lcd0 = Stm32H7Ltdc.Create(
                "lcd0", H743, ClockPlan, H743.LTDC,
                panel: TestPanel1024x600,
                pins: Lcd1Pins,
                backlight: DisplayBacklight.Pwm(bl0));

            yield return sdram;
            yield return tim3;
            yield return bl0;
            yield return lcd0;
        }
    }

    public override Aliases Aliases => new() { ["display"] = "lcd0" };

    public override FirmwareDecl Firmware => new()
    {
        Dtb = DtbPartition.Flash(0x081E0000UL, 0x20000UL),
        AlsoSupport = [GpioFamily.Support(Stm32H7GpioNode.DriverRef, maxDevices: 1)]
    };
}

sealed class H743LtdcDerived480Board : DerivedBoard<H743LtdcMainBoard>
{
    public override IEnumerable<IDeviceNode> Devices
    {
        get
        {
            var baseDevices = Base.Devices.ToArray();
            var sdram = baseDevices.Single(d => d.Name == "sdram0");
            var tim3 = baseDevices.Single(d => d.Name == "tim3");
            var bl0 = (Stm32H7PwmNode)baseDevices.Single(d => d.Name == "bl0");
            var baseLcd = (Stm32H7LtdcNode)baseDevices.Single(d => d.Name == "lcd0");

            var lcdRst = Stm32H7Gpio.ResetPin("lcd_rst", H743LtdcMainBoard.H743, H743LtdcMainBoard.H743.PH5, activeLow: true, assertedInitially: true);
            var lcd0 = baseLcd.WithPanel(H743LtdcMainBoard.TestPanel480x272, reset: lcdRst, backlight: DisplayBacklight.Pwm(bl0));

            yield return sdram;
            yield return tim3;
            yield return bl0;
            yield return lcdRst;
            yield return lcd0;
        }
    }
}

sealed class H743Ltdc16BitSdramOverBudgetBoard : BoardDefinition
{
    public override IChip Chip => H743LtdcMainBoard.H743;
    public override IClockPlan Clock => Stm32H7Clock.From(H743LtdcMainBoard.ClockPlan);

    public override IEnumerable<IDeviceNode> Devices
    {
        get
        {
            var h = H743LtdcMainBoard.H743;
            var sdram16 = Stm32H7FmcSdram.Create16Bit(
                "sdram0", h, Stm32H7Clock.From(H743LtdcMainBoard.ClockPlan), h.FMC, FmcSdramBank.Bank2,
                address: [h.PF0, h.PF1, h.PF2, h.PF3, h.PF4, h.PF5, h.PF12, h.PF13, h.PF14, h.PF15, h.PG0, h.PG1],
                bankAddress: [h.PG4, h.PG5],
                data: [
                    h.PD14, h.PD15, h.PD0, h.PD1, h.PE7, h.PE8, h.PE9, h.PE10,
                    h.PE11, h.PE12, h.PE13, h.PE14, h.PE15, h.PD8, h.PD9, h.PD10
                ],
                byteMasks: [h.PE0, h.PE1],
                sdclk: h.PG8, sdcke: h.PH7, sdne: h.PH6,
                sdnras: h.PF11, sdncas: h.PG15, sdnwe: h.PC0,
                columnBits: 9, rowBits: 12, internalBanks: 4,
                timing: new FmcSdramTiming(2, 8, 5, 7, 3, 2, 2),
                sdClockDivider: 2, casLatency: 2, readBurst: true, readPipeDelay: 1);

            var lcd0 = Stm32H7Ltdc.Create(
                "lcd0", h, H743LtdcMainBoard.ClockPlan, h.LTDC,
                panel: H743LtdcMainBoard.TestPanel1024x600,
                pins: H743LtdcMainBoard.Lcd1Pins);

            yield return sdram16;
            yield return lcd0;
        }
    }

    public override Aliases Aliases => new() { ["display"] = "lcd0" };
    public override FirmwareDecl Firmware => new() { Dtb = DtbPartition.Flash(0x081E0000UL, 0x20000UL) };
}

sealed class H743LtdcPinConflictBoard : BoardDefinition
{
    public override IChip Chip => H743LtdcMainBoard.H743;
    public override IClockPlan Clock => Stm32H7Clock.From(H743LtdcMainBoard.ClockPlan);

    public override IEnumerable<IDeviceNode> Devices =>
    [
        Stm32H7Gpio.ResetPin("conflict_pin", H743LtdcMainBoard.H743, H743LtdcMainBoard.H743.PI14),
        Stm32H7Ltdc.Create(
            "lcd0", H743LtdcMainBoard.H743, H743LtdcMainBoard.ClockPlan, H743LtdcMainBoard.H743.LTDC,
            panel: H743LtdcMainBoard.TestPanel1024x600,
            pins: H743LtdcMainBoard.Lcd1Pins)
    ];

    public override Aliases Aliases => new() { ["display"] = "lcd0" };
    public override FirmwareDecl Firmware => new() { Dtb = DtbPartition.Flash(0x081E0000UL, 0x20000UL) };
}
