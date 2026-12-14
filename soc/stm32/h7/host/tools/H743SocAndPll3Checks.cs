#:project ../Stm32H7Host.csproj
#:property PublishAot=false
using System.Text.Json;
using CSConfig.Hardware;
using CSConfig.NuttX;
using CSConfig.NuttX.Families;
using ST.STM32.STM32H7;
using ST.STM32.STM32H7.Host;
using ST.STM32.STM32H7.STM32H723;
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
Check(chip.SocCompileDefinitions.SequenceEqual(["STM32H743xx"]), "SocCompileDefinitions mismatch");
Check(!chip.Identity.ContainsKey("cmsis_part_define"), "legacy cmsis_part_define identity key must be deleted");
Check(chip.ArchConfigSymbol == "ARCH_ARM" && chip.AddressBits == 32 && chip.LinkerEntrySymbol == "start", "arch-neutral IChip metadata mismatch");
Check(chip.FlashBytes == 2 * 1024 * 1024, "Flash must be 2 MB");
Check(chip.AxiSramBytes == 512 * 1024, "AXI SRAM must be 512 KB");
Check(chip.D2Sram12Bytes == 256 * 1024, "D2_SRAM12 must be 256 KB");
Check(chip.D2Sram3Bytes == 32 * 1024, "D2_SRAM3 must be 32 KB");
Check(chip.D3Sram4Bytes == 64 * 1024, "D3_SRAM4 must be 64 KB");
Check(PartSelection.LtdcMasterId == 10u, "LtdcMasterId must be 10");
Check(PartSelection.Dma2dMasterId == 11u, "Dma2dMasterId must be 11");

ulong ltdcBit = 1UL << (int)PartSelection.LtdcMasterId;
ulong dma2dBit = 1UL << (int)PartSelection.Dma2dMasterId;
var winByName = chip.MemoryWindows.ToDictionary(w => w.Name, StringComparer.Ordinal);
Check(winByName.ContainsKey("FLASH") && winByName["FLASH"].Size == 2UL * 1024 * 1024 && (winByName["FLASH"].MasterMask & ltdcBit) != 0 && (winByName["FLASH"].MasterMask & dma2dBit) != 0, "FLASH window mismatch");
Check(winByName.ContainsKey("AXI_SRAM") && winByName["AXI_SRAM"].Size == 512UL * 1024 && (winByName["AXI_SRAM"].MasterMask & ltdcBit) != 0 && (winByName["AXI_SRAM"].MasterMask & dma2dBit) != 0, "AXI_SRAM window mismatch");
Check(winByName.ContainsKey("D2_SRAM12") && winByName["D2_SRAM12"].CpuBase == 0x30000000UL && winByName["D2_SRAM12"].Size == 256UL * 1024 && (winByName["D2_SRAM12"].MasterMask & ltdcBit) != 0 && (winByName["D2_SRAM12"].MasterMask & dma2dBit) != 0, "D2_SRAM12 window mismatch");
Check(winByName.ContainsKey("D2_SRAM3") && winByName["D2_SRAM3"].CpuBase == 0x30040000UL && winByName["D2_SRAM3"].Size == 32UL * 1024 && (winByName["D2_SRAM3"].MasterMask & ltdcBit) != 0 && (winByName["D2_SRAM3"].MasterMask & dma2dBit) != 0, "D2_SRAM3 window mismatch");
Check(!winByName.ContainsKey("D2_SRAM"), "H743 must split D2 SRAM into D2_SRAM12 and D2_SRAM3");
Check(winByName.ContainsKey("D3_SRAM4") && winByName["D3_SRAM4"].Size == 64UL * 1024 && (winByName["D3_SRAM4"].MasterMask & ltdcBit) == 0 && (winByName["D3_SRAM4"].MasterMask & dma2dBit) == 0, "D3_SRAM4 window mismatch");
Check((winByName["ITCM"].MasterMask & (ltdcBit | dma2dBit)) == 0 && (winByName["DTCM"].MasterMask & (ltdcBit | dma2dBit)) == 0, "ITCM/DTCM must NOT be LTDC/DMA2D-reachable");
Check((PartSelection.SdramHeapMastersMask & ltdcBit) != 0 && (PartSelection.SdramHeapMastersMask & dma2dBit) != 0, "SdramHeapMastersMask must include LTDC and DMA2D");
Check((PartSelection.FmcMastersMask & ltdcBit) != 0 && (PartSelection.FmcMastersMask & dma2dBit) != 0, "FmcMastersMask must include LTDC and DMA2D");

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
var sdram = new FmcSdram("sdram0", chip.FMC, FmcSdramBank.Bank2)
{
    Address = [chip.PF0, chip.PF1, chip.PF2, chip.PF3, chip.PF4, chip.PF5, chip.PF12, chip.PF13, chip.PF14, chip.PF15, chip.PG0, chip.PG1],
    BankAddress = [chip.PG4, chip.PG5],
    Data =
    [
        chip.PD14, chip.PD15, chip.PD0, chip.PD1, chip.PE7, chip.PE8, chip.PE9, chip.PE10,
        chip.PE11, chip.PE12, chip.PE13, chip.PE14, chip.PE15, chip.PD8, chip.PD9, chip.PD10,
        chip.PH8, chip.PH9, chip.PH10, chip.PH11, chip.PH12, chip.PH13, chip.PH14, chip.PH15,
        chip.PI0, chip.PI1, chip.PI2, chip.PI3, chip.PI6, chip.PI7, chip.PI9, chip.PI10
    ],
    ByteMasks = [chip.PE0, chip.PE1, chip.PI4, chip.PI5],
    Sdclk = chip.PG8,
    Sdcke = chip.PH7,
    Sdne = chip.PH6,
    Sdnras = chip.PF11,
    Sdncas = chip.PG15,
    Sdnwe = chip.PC0,
    ColumnBits = 9,
    Timing = new FmcSdramTiming(2, 8, 5, 7, 3, 2, 2),
    SdClockDivider = 2,
    CasLatency = 2,
    ReadBurst = true,
    ReadPipeDelay = 1
}.Bind(chip, clockPlan);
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
var badSdram = (sdram with { Name = "sdram_over" }).Bind(chip, badFmcClock);
var badCtx = new ValidationContext();
badSdram.Validate(badCtx);
Check(badCtx.HasErrors && badCtx.Diagnostics.Any(d => d.Category == "OSCFG_CLOCK_CONFLICT"), "H743 120 MHz SDCLK must fail OSCFG_CLOCK_CONFLICT");

// 6. Stm32H7Pll3Solver: Single panel WKS70WSV078-WCT (51.2 MHz, [40.8, 67.2] MHz) from 25 MHz HSE
var wks70 = new Stm32H7PixelClockConstraint("WKS70WSV078-WCT", 40_800_000u, 51_200_000u, 67_200_000u);
var solSingle = clockPlan.SolvePll3ForPixelClocks([wks70]);
Check(solSingle.Pll3M is >= 1 and <= 63 && solSingle.Pll3N is >= 4 and <= 512 && solSingle.Pll3R is >= 1 and <= 128, "Single panel PLL3 bounds");
Check(solSingle.PanelDividers[0].ActualPclkHz is >= 40_800_000u and <= 67_200_000u, "Single panel PCLK out of bounds");
Check(solSingle.MaxRelativeError < 0.01, $"Single panel relative error {solSingle.MaxRelativeError:P3} >= 1%");
Console.WriteLine($"Single WKS70 solve: M={solSingle.Pll3M} N={solSingle.Pll3N} R={solSingle.Pll3R} VCO={solSingle.VcoHz / 1e6:F1}MHz PCLK={solSingle.PanelDividers[0].ActualPclkHz / 1e6:F3}MHz err={solSingle.MaxRelativeError:P3}");

// 7. Stm32H7Pll3Solver: Multi-panel joint VCO3 solve (WKS70 51.2 MHz + 800x480 33.0 MHz + 480x272 9.0 MHz) + shared 48 MHz USB PLL3Q
var p800 = new Stm32H7PixelClockConstraint("Panel800x480", 26_400_000u, 33_000_000u, 46_800_000u);
var p480 = new Stm32H7PixelClockConstraint("Panel480x272", 5_000_000u, 9_000_000u, 12_000_000u);
var solMulti = clockPlan.SolvePll3ForPixelClocks([wks70, p800, p480]);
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
var solManual = manualClock.SolvePll3ForPixelClocks([wks70, p800, p480]);
Check(solManual.Pll3M == 5 && solManual.Pll3N == 144 && solManual.Pll3R == 14, "Manual override must be preserved verbatim");
Check(solManual.PanelDividers[1].Pll3R == 22 && solManual.PanelDividers[2].Pll3R == 80, "Derived board dividers on 720 MHz VCO3 must be 22 and 80");

// 9. Negative: impossible joint constraint must fail cleanly
var impossible = new Stm32H7PixelClockConstraint("Impossible", 1_000_000u, 1_000_000u, 1_000_000u);
var tooHigh = new Stm32H7PixelClockConstraint("TooHigh", 150_000_000u, 150_000_000u, 150_000_000u);
bool okImpossible = Stm32H7Pll3Solver.TrySolve(25_000_000u, [impossible, tooHigh], out _, out var errImp);
Check(!okImpossible && !string.IsNullOrWhiteSpace(errImp), "Impossible joint VCO3 must fail cleanly");

// 10. Full STM32H743XIH6 LTDC Mainboard (32-bit SDRAM2 + TIM3/PWM PB0 + 28-pin RGB888 WKS70WSV078-WCT)
//     + Gate 1 Derived Board (with { Panel = RgbPanel.Panel480x272, ResetPin = lcdRst })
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
        uint mainMaxLayers = mainHw.GetProperty("max_layers").GetProperty("value").GetUInt32();
        Check(mainWidth == 1024 && mainHeight == 600 && mainMaster == 10u && mainMaxLayers == 2u,
            "Main board LTDC hw-config geometry/master/max_layers mismatch");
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
    var badVfpNode = new Ltdc("lcd_vfp0", chip.LTDC)
    {
        Panel = H743LtdcMainBoard.TestPanel1024x600 with { Vfp = 0 },
        Pins = lcdPins
    }.Bind(chip, clockPlan);
    var vfpCtx = new ValidationContext();
    badVfpNode.Validate(vfpCtx);
    Check(vfpCtx.HasErrors && vfpCtx.Diagnostics.Any(d => d.Description.Contains("VFP", StringComparison.Ordinal)),
        "vfp == 0 must be rejected");

    // 12b. CFBP / CFBLL > 8191 (2800 * 3 = 8400 -> CFBP=8448 > 8191)
    var badCfbNode = new Ltdc("lcd_wide", chip.LTDC)
    {
        Panel = H743LtdcMainBoard.TestPanel1024x600 with { Width = 2800 },
        Pins = lcdPins
    }.Bind(chip, clockPlan);
    var cfbCtx = new ValidationContext();
    badCfbNode.Validate(cfbCtx);
    Check(cfbCtx.HasErrors &&
          cfbCtx.Diagnostics.Any(d => d.Description.Contains("CFBP", StringComparison.Ordinal)) &&
          cfbCtx.Diagnostics.Any(d => d.Description.Contains("CFBLL", StringComparison.Ordinal)),
        "CFBP/CFBLL > 8191 must be rejected");

    // 12c. Invalid AF14 pin (PA0 does not support LTDC_CLK)
    var badPins = lcdPins with { Pclk = chip.PA0 };
    var badPinNode = new Ltdc("lcd_badpin", chip.LTDC)
    {
        Panel = H743LtdcMainBoard.TestPanel1024x600,
        Pins = badPins
    }.Bind(chip, clockPlan);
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

// 13. Stm32H7LineProfile: H743 vs H723 ADC3 internal channels (17/18/19 vs 16/17/18),
//     TIM TRGO EXTSEL tables, unified MaxPll3WideVcoHz (960 MHz vs 836 MHz), and FDCAN ceiling message
{
    var h723 = STM32H723ZGT6.Chip;

    // 13a. LineProfile immutable silicon facts
    Check(chip.LineProfile.LineName == "STM32H743", "H743 LineProfile.LineName mismatch");
    Check(chip.LineProfile.Adc3Internal == new Adc3InternalChannels(VbatDiv4: 17, TempSensor: 18, VrefInt: 19),
        $"H743 ADC3 internal channels must be 17/18/19, got {chip.LineProfile.Adc3Internal}");
    Check(chip.LineProfile.MaxAdcKernelHz == 100_000_000u &&
          chip.LineProfile.MaxFdcanKernelHz == 100_000_000u &&
          chip.LineProfile.MaxFmcSdclkHz == 100_000_000u &&
          chip.LineProfile.MaxPll3WideVcoHz == 960_000_000UL,
        "H743 LineProfile clock ceilings mismatch");
    Check(chip.LineProfile.Adc12TimTrgoExtsel.Count == 7 &&
          chip.LineProfile.Adc12TimTrgoExtsel.ContainsKey("TIM1") &&
          chip.LineProfile.Adc12TimTrgoExtsel.ContainsKey("TIM15") &&
          !chip.LineProfile.Adc12TimTrgoExtsel.ContainsKey("TIM23") &&
          !chip.LineProfile.Adc12TimTrgoExtsel.ContainsKey("TIM24"),
        "H743 ADC1/2 TIM TRGO EXTSEL table must exclude TIM23/TIM24");

    Check(h723.LineProfile.LineName == "STM32H723", "H723 LineProfile.LineName mismatch");
    Check(h723.LineProfile.Adc3Internal == new Adc3InternalChannels(VbatDiv4: 16, TempSensor: 17, VrefInt: 18),
        $"H723 ADC3 internal channels must be 16/17/18, got {h723.LineProfile.Adc3Internal}");
    Check(h723.LineProfile.MaxAdcKernelHz == 100_000_000u &&
          h723.LineProfile.MaxFdcanKernelHz == 100_000_000u &&
          h723.LineProfile.MaxFmcSdclkHz == 137_500_000u &&
          h723.LineProfile.MaxPll3WideVcoHz == 836_000_000UL,
        "H723 LineProfile clock ceilings mismatch");
    Check(h723.LineProfile.Adc12TimTrgoExtsel.Count == 9 &&
          h723.LineProfile.Adc12TimTrgoExtsel.ContainsKey("TIM23") &&
          h723.LineProfile.Adc12TimTrgoExtsel.ContainsKey("TIM24"),
        "H723 ADC1/2 TIM TRGO EXTSEL table must include TIM23/TIM24");

    // 13b. End-to-end AdcChannel HwConfig channel_number check on H743 vs H723
    static byte ReadSingleChannelNumber(AdcChannel chNode)
    {
        var hw = (CStruct)chNode.HwConfig;
        var arr = (CArray)hw.Fields.Single(f => f.Name == "channels").Value;
        var elem = (CStruct)arr.Items[0];
        var num = (CInt)elem.Fields.Single(f => f.Name == "channel_number").Value;
        return checked((byte)num.Value);
    }

    var h743AdcClock = new H743ClockPlan
    {
        HseCrystalHz = 25_000_000,
        SupplyMode = H743SupplyMode.LdoOnly,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 5, Pll1N = 192, Pll1P = 2,
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
        Pll2M = 5, Pll2N = 80, Pll2P = 4, // 400 / 4 = 100 MHz -> ADC <= 100 MHz
        AdcSource = AdcClockSource.Pll2P,
    };
    h743AdcClock.Validate();
    var h743Bound = new IDeviceNode[]
    {
        new Adc("adc3_h743", chip.ADC3)
        {
            Resolution = AdcResolution.Bits16,
            Channels =
            [
                AdcChannel.Internal("vbat_h743", AdcInternalInput.VbatDiv4, minSampleNs: 10_000),
                AdcChannel.Internal("temp_h743", AdcInternalInput.TempSensor, minSampleNs: 10_000),
                AdcChannel.Internal("vref_h743", AdcInternalInput.VrefInt, minSampleNs: 10_000)
            ]
        }
    }.BindGraph(chip, h743AdcClock);
    var h743Adc3 = (Adc)h743Bound.Single(d => d.Name == "adc3_h743");
    var h743Vbat = (AdcChannel)h743Bound.Single(d => d.Name == "vbat_h743");
    var h743Temp = (AdcChannel)h743Bound.Single(d => d.Name == "temp_h743");
    var h743Vref = (AdcChannel)h743Bound.Single(d => d.Name == "vref_h743");
    var h743AdcCtx = new ValidationContext();
    h743Adc3.Validate(h743AdcCtx);
    h743Vbat.Validate(h743AdcCtx);
    h743Temp.Validate(h743AdcCtx);
    h743Vref.Validate(h743AdcCtx);
    Check(!h743AdcCtx.HasErrors, "H743 ADC3 internal channels must validate cleanly: " + string.Join("; ", h743AdcCtx.Diagnostics));
    Check(ReadSingleChannelNumber(h743Vbat) == 17 &&
          ReadSingleChannelNumber(h743Temp) == 18 &&
          ReadSingleChannelNumber(h743Vref) == 19,
        $"H743 ADC3 emitted channel numbers must be 17/18/19, got {ReadSingleChannelNumber(h743Vbat)}/{ReadSingleChannelNumber(h743Temp)}/{ReadSingleChannelNumber(h743Vref)}");

    var h723AdcClock = new H723ClockPlan
    {
        HseCrystalHz = 25_000_000,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 10, Pll1N = 220, Pll1P = 1,
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
        Pll2M = 10, Pll2N = 160, Pll2P = 4, // 400 / 4 = 100 MHz
        AdcSource = AdcClockSource.Pll2P,
    };
    h723AdcClock.Validate();
    var h723Bound = new IDeviceNode[]
    {
        new Adc("adc3_h723", h723.ADC3)
        {
            Resolution = AdcResolution.Bits12,
            Channels =
            [
                AdcChannel.Internal("vbat_h723", AdcInternalInput.VbatDiv4, minSampleNs: 10_000),
                AdcChannel.Internal("temp_h723", AdcInternalInput.TempSensor, minSampleNs: 10_000),
                AdcChannel.Internal("vref_h723", AdcInternalInput.VrefInt, minSampleNs: 10_000)
            ]
        }
    }.BindGraph(h723, h723AdcClock);
    var h723Adc3 = (Adc)h723Bound.Single(d => d.Name == "adc3_h723");
    var h723Vbat = (AdcChannel)h723Bound.Single(d => d.Name == "vbat_h723");
    var h723Temp = (AdcChannel)h723Bound.Single(d => d.Name == "temp_h723");
    var h723Vref = (AdcChannel)h723Bound.Single(d => d.Name == "vref_h723");
    var h723AdcCtx = new ValidationContext();
    h723Adc3.Validate(h723AdcCtx);
    h723Vbat.Validate(h723AdcCtx);
    h723Temp.Validate(h723AdcCtx);
    h723Vref.Validate(h723AdcCtx);
    Check(!h723AdcCtx.HasErrors, "H723 ADC3 internal channels must validate cleanly: " + string.Join("; ", h723AdcCtx.Diagnostics));
    Check(ReadSingleChannelNumber(h723Vbat) == 16 &&
          ReadSingleChannelNumber(h723Temp) == 17 &&
          ReadSingleChannelNumber(h723Vref) == 18,
        $"H723 ADC3 emitted channel numbers must be 16/17/18, got {ReadSingleChannelNumber(h723Vbat)}/{ReadSingleChannelNumber(h723Temp)}/{ReadSingleChannelNumber(h723Vref)}");

    // 13c. Unified MaxPll3WideVcoHz (960 MHz H743 vs 836 MHz H723): VCO3 = 900 MHz works on H743 and fails on H723
    Check(clockPlan.MaxPll3WideVcoHz == 960_000_000UL, $"H743ClockPlan.MaxPll3WideVcoHz must be 960 MHz, got {clockPlan.MaxPll3WideVcoHz}");
    Check(h723AdcClock.MaxPll3WideVcoHz == 836_000_000UL, $"H723ClockPlan.MaxPll3WideVcoHz must be 836 MHz, got {h723AdcClock.MaxPll3WideVcoHz}");

    var p90 = new Stm32H7PixelClockConstraint("P90", 89_900_000u, 90_000_000u, 90_100_000u);
    var p100 = new Stm32H7PixelClockConstraint("P100", 99_900_000u, 100_000_000u, 100_100_000u);
    var solH743Vco900 = clockPlan.SolvePll3ForPixelClocks([p90, p100]);
    Check(solH743Vco900.VcoHz == 900_000_000UL && solH743Vco900.PanelDividers[0].Pll3R == 10 && solH743Vco900.PanelDividers[1].Pll3R == 9,
        $"H743 PLL3 solver must leverage 960 MHz ceiling to hit VCO3=900 MHz (got VCO={solH743Vco900.VcoHz})");

    bool h723Solved900 = h723AdcClock.TrySolvePll3ForPixelClocks([p90, p100], out _, out _);
    Check(!h723Solved900, "H723 PLL3 solver (836 MHz ceiling) must NOT accept a 900 MHz VCO3 solution");

    // 13d. FDCAN ceiling diagnostic uses real chip part name (never hardcoded STM32H723 on H743)
    var badFdcanClock = new H743ClockPlan
    {
        HseCrystalHz = 25_000_000,
        SupplyMode = H743SupplyMode.LdoOnly,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 5, Pll1N = 192, Pll1P = 2, Pll1Q = 8, // 960 / 8 = 120 MHz > 100 MHz ceiling!
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
        FdcanSource = FdcanClockSource.Pll1Q,
    };
    var badFdcan = new Fdcan("can0", chip.FDCAN1) { Tx = chip.PD1, Rx = chip.PD0 }.Bind(chip, badFdcanClock);
    var fdcanCtx = new ValidationContext();
    badFdcan.Validate(fdcanCtx);
    badFdcan.ValidateAgainstClockPlan(badFdcanClock, fdcanCtx);
    Check(fdcanCtx.HasErrors &&
          fdcanCtx.Diagnostics.Any(d => d.Description.Contains("STM32H743XIH6", StringComparison.Ordinal) &&
                                       !d.Description.Contains("STM32H723", StringComparison.Ordinal)),
        "H743 FDCAN ceiling diagnostic must cite STM32H743XIH6, not STM32H723");
}

// 14. PinAf deduplication, BGA VendorBondout provenance, HalFields deletion, UartRoute RouteTable metadata
{
    var h723 = STM32H723ZGT6.Chip;

    // 14a. Exact PinAf merge counts (403 common + 151 H723 = 554; 403 common + 136 H743 = 539)
    Check(Stm32H7BasePinAfData.CommonSignals.Count == 403,
        $"Expected 403 common PinAf tuples, got {Stm32H7BasePinAfData.CommonSignals.Count}");
    Check(H723PinAfData.Signals.Count == 554,
        $"Expected 554 merged H723 PinAf tuples, got {H723PinAfData.Signals.Count}");
    Check(H743PinAfData.Signals.Count == 539,
        $"Expected 539 merged H743 PinAf tuples, got {H743PinAfData.Signals.Count}");

    // 14b. Honest bondout provenance (no fake SHA-256 on datasheet-curated H743XIH6; real 64-hex SHA-256 on H723ZGT6 XML)
    Check(chip.SourceKind == BondoutSourceKind.DatasheetTable &&
          chip.SourceSha256 is null &&
          chip.SourceDocument.Contains("DS12110", StringComparison.Ordinal),
        $"H743XIH6 must report DatasheetTable provenance with null SourceSha256 (got {chip.SourceKind}, doc='{chip.SourceDocument}', sha='{chip.SourceSha256}')");
    Check(h723.SourceKind == BondoutSourceKind.VendorXml &&
          VendorBondout.IsValidSha256Hex(h723.SourceSha256) &&
          h723.PA9.PackagePosition == "101" &&
          h723.PA9.PhysicalPosition == 101,
        "H723ZGT6 must report VendorXml provenance with 64-hex SHA-256 and PackagePosition='101'");

    // 14c. VendorBondout BGA alphanumeric grid XML parsing (TFBGA240+25 geometry + synthetic TFBGA2+2 XML)
    Check(VendorBondout.TryParsePackageGeometry("TFBGA240+25", out bool isGrid240, out int balls240) &&
          isGrid240 && balls240 == 265,
        "VendorBondout must parse TFBGA240+25 as grid package with 265 balls");
    Check(VendorBondout.TryParsePackageGeometry("LQFP144", out bool isGrid144, out int pins144) &&
          !isGrid144 && pins144 == 144,
        "VendorBondout must parse LQFP144 as leaded package with 144 pins");
    Check(!VendorBondout.IsValidSha256Hex("DS12110-TABLE8-TFBGA240+25"),
        "VendorBondout.IsValidSha256Hex must reject non-SHA256 datasheet strings");

    const string syntheticBgaXml = """
        <?xml version="1.0" encoding="UTF-8"?>
        <Mcu Package="TFBGA2+2" RefName="STM32H743TestBga">
          <Flash>2048</Flash>
          <IONb>2</IONb>
          <Pin Name="PA9" Position="A1" Type="I/O">
            <Signal Name="GPIO" />
            <Signal Name="USART1_TX" />
          </Pin>
          <Pin Name="PI14" Position="AA12" Type="I/O">
            <Signal Name="GPIO" />
            <Signal Name="LTDC_CLK" />
          </Pin>
          <Pin Name="VDD" Position="B1" Type="Power" />
          <Pin Name="VSS" Position="B2" Type="Power" />
        </Mcu>
        """;
    using var bgaStream = new MemoryStream(System.Text.Encoding.UTF8.GetBytes(syntheticBgaXml));
    var bgaPins = VendorBondout.ParseXml(bgaStream, "STM32H743TestBga.xml", "TFBGA2+2", 2 * 1024 * 1024);
    Check(bgaPins.Length == 2 &&
          bgaPins.Any(p => p.Name == "PA9" && p.PackagePosition == "A1" && p.PhysicalPosition == 0) &&
          bgaPins.Any(p => p.Name == "PI14" && p.PackagePosition == "AA12" && p.PhysicalPosition == 0),
        "VendorBondout.ParseXml must parse alphanumeric BGA ball positions");

    // 14d. HalFields() string-dictionary round-trip must be deleted
    Check(typeof(Stm32H7ClockPlan).GetMethod("HalFields",
              System.Reflection.BindingFlags.Public | System.Reflection.BindingFlags.NonPublic | System.Reflection.BindingFlags.Instance) is null,
        "Legacy Stm32H7ClockPlan.HalFields() must be completely deleted");

    // 14e. UartRoute bus/clock metadata lives on RouteTable/UartPeripheral (no hardcoded USART1/6/9/10 switches)
    Check(h723.USART1.IsApb2 && h723.USART1.ClockMuxGroup == UartClockMuxGroup.Usart16910 &&
          h723.USART6.IsApb2 && h723.USART6.ClockMuxGroup == UartClockMuxGroup.Usart16910 &&
          h723.UART9.IsApb2 && h723.UART9.ClockMuxGroup == UartClockMuxGroup.Usart16910 &&
          h723.USART10.IsApb2 && h723.USART10.ClockMuxGroup == UartClockMuxGroup.Usart16910 &&
          !h723.USART2.IsApb2 && h723.USART2.ClockMuxGroup == UartClockMuxGroup.Usart234578 &&
          !h723.LPUART1.IsApb2 && h723.LPUART1.ClockMuxGroup == UartClockMuxGroup.Lpuart1 &&
          h723.LPUART1.BusGroupMacro == "STM32H7_LL_BUS_APB4_GRP1" &&
          h723.USART1.BusGroupMacro == "STM32H7_LL_BUS_APB2_GRP1" &&
          h723.USART2.BusGroupMacro == "STM32H7_LL_BUS_APB1_GRP1",
        "UartPeripheral RouteTable bus/clock metadata mismatch");
}

// 15. Host-side cross-board PLL3Q (USB) + Divergent PLL3R fail-closed validation (matches runtime stm32h7_ltdc.c OS_CONFIG_CONFLICT)
{
    // 15a. Manual PLL3 (M=5, N=144, Q=15 -> 48 MHz USB, R=14 -> 51.43 MHz) + divergent derived 480x272 (9 MHz) MUST fail closed!
    bool rejectedManualDivergent = false;
    try
    {
        _ = HardwareProfile.From(
            new H743LtdcUsbPll3QMainBoard(manualPll3R: 14u),
            [(new H743LtdcUsbPll3QDivergentDerivedBoard(manualPll3R: 14u), "devicetree/derived/panel_480_usb_pll3q.cs")]);
    }
    catch (InvalidDataException ex) when (
        ex.Message.Contains("OSCFG_CLOCK_CONFLICT", StringComparison.Ordinal) &&
        ex.Message.Contains("PLL3Q", StringComparison.Ordinal) &&
        ex.Message.Contains("OS_CONFIG_CONFLICT", StringComparison.Ordinal))
    {
        rejectedManualDivergent = true;
    }
    Check(rejectedManualDivergent,
        "UsbSource=Pll3Q with manual Pll3R=14 and divergent derived 480x272 panel must fail closed with OSCFG_CLOCK_CONFLICT/OS_CONFIG_CONFLICT");

    // 15b. Manual PLL3 VCO + USB PLL3Q with auto-solved PLL3R (Pll3R=0) + divergent derived 480x272 MUST also fail closed!
    bool rejectedAutoRDivergent = false;
    try
    {
        _ = HardwareProfile.From(
            new H743LtdcUsbPll3QMainBoard(manualPll3R: 0u),
            [(new H743LtdcUsbPll3QDivergentDerivedBoard(manualPll3R: 0u), "devicetree/derived/panel_480_usb_pll3q_autor.cs")]);
    }
    catch (InvalidDataException ex) when (
        ex.Message.Contains("OSCFG_CLOCK_CONFLICT", StringComparison.Ordinal) &&
        ex.Message.Contains("PLL3Q", StringComparison.Ordinal) &&
        ex.Message.Contains("OS_CONFIG_CONFLICT", StringComparison.Ordinal))
    {
        rejectedAutoRDivergent = true;
    }
    Check(rejectedAutoRDivergent,
        "UsbSource=Pll3Q with Pll3R=0 and divergent derived 480x272 panel must fail closed with OSCFG_CLOCK_CONFLICT/OS_CONFIG_CONFLICT");

    // 15c. Full auto-solver with requireUsb48MHz=true + requireUniformPll3R=true rejects disjoint panels
    bool okUniformDisjoint = Stm32H7Pll3Solver.TrySolve(
        25_000_000u, [wks70, p480], out _, out var errUniformDisjoint,
        maxWideVcoHz: chip.LineProfile.MaxPll3WideVcoHz,
        requireUsb48MHz: true,
        requireUniformPll3R: true);
    Check(!okUniformDisjoint &&
          errUniformDisjoint.Contains("PLL3Q", StringComparison.Ordinal) &&
          errUniformDisjoint.Contains("OS_CONFIG_CONFLICT", StringComparison.Ordinal),
        "Stm32H7Pll3Solver with requireUsb48MHz+requireUniformPll3R must reject disjoint panels");

    // 15d. Positive: UsbSource=Pll3Q with two panels sharing a single uniform PLL3R (51.43 MHz inside [40.8..67.2] & [45.0..55.0]) MUST succeed!
    var compatProfile = HardwareProfile.From(
        new H743LtdcUsbPll3QMainBoard(manualPll3R: 0u),
        [(new H743LtdcUsbPll3QCompatibleDerivedBoard(manualPll3R: 0u), "devicetree/derived/panel_compat_usb_pll3q.cs")]);
    var compatTemp = Directory.CreateTempSubdirectory("stm32h743-usb-pll3q-compat-");
    try
    {
        PlatformArtifacts.Write(compatTemp.FullName, compatProfile);
        string genDir = Path.Combine(compatTemp.FullName, "generated", "typed");
        using var mainDoc = JsonDocument.Parse(FdtDecoder.DecodeToJson(File.ReadAllBytes(Path.Combine(genDir, "board.dtb"))));
        using var derivedDoc = JsonDocument.Parse(FdtDecoder.DecodeToJson(File.ReadAllBytes(Path.Combine(genDir, "h743ltdcusbpll3qcompatiblederivedboard.dtb"))));

        uint mainR = mainDoc.RootElement.GetProperty("root").GetProperty("nodes")
            .GetProperty("devices").GetProperty("nodes").GetProperty("lcd0").GetProperty("nodes")
            .GetProperty("hw-config").GetProperty("properties").GetProperty("pll3r_div").GetProperty("value").GetUInt32();
        uint derivedR = derivedDoc.RootElement.GetProperty("root").GetProperty("nodes")
            .GetProperty("devices").GetProperty("nodes").GetProperty("lcd0").GetProperty("nodes")
            .GetProperty("hw-config").GetProperty("properties").GetProperty("pll3r_div").GetProperty("value").GetUInt32();
        Check(mainR == 14u && derivedR == 14u,
            $"UsbSource=Pll3Q compatible panels must share uniform PLL3R=14 (got main={mainR}, derived={derivedR})");
    }
    finally
    {
        compatTemp.Delete(recursive: true);
    }
}

// 16. STM32H7 DMA2D (OS_FAMILY_GFX2D): route table, DTB emission, deadTimeCycles, master mask, duplicate & priority validation
{
    var h723 = STM32H723ZGT6.Chip;
    foreach (var targetChip in new[] { chip, h723 })
    {
        Check(targetChip.DMA2D.RegisterBase == 0x52001000u &&
              targetChip.DMA2D.InterruptNumber == 90 &&
              targetChip.DMA2D.IrqMacro == "DMA2D_IRQn" &&
              targetChip.DMA2D.DmaMasterId == 11u &&
              targetChip.DMA2D.BusGroupMacro == "STM32H7_LL_BUS_AHB3_GRP1" &&
              targetChip.DMA2D.BusGroupVal == 3UL &&
              targetChip.DMA2D.BusPeriphMacro == "LL_AHB3_GRP1_PERIPH_DMA2D" &&
              targetChip.DMA2D.BusPeriphVal == 0x00000010UL,
            $"{targetChip.Part} DMA2D route mismatch");

        var wins = targetChip.MemoryWindows.ToDictionary(w => w.Name, StringComparer.Ordinal);
        Check((wins["FLASH"].MasterMask & dma2dBit) != 0UL &&
              (wins["AXI_SRAM"].MasterMask & dma2dBit) != 0UL &&
              (wins["ITCM"].MasterMask & dma2dBit) == 0UL &&
              (wins["DTCM"].MasterMask & dma2dBit) == 0UL &&
              (wins["D3_SRAM4"].MasterMask & dma2dBit) == 0UL,
            $"{targetChip.Part} DMA2D master reachability matrix mismatch");
    }

    var h723D2 = h723.MemoryWindows.Single(w => w.Name == "D2_SRAM");
    Check((h723D2.MasterMask & dma2dBit) != 0UL, "H723 D2_SRAM must include DMA2D master bit 11");

    // 16a. Mainboard with gfx0 (deadTimeCycles = 12, nvicPriority = 11) + Gate 1 headless derived board omitting gfx0
    var gfxProfile = HardwareProfile.From(
        new H743Dma2dMainBoard(deadTimeCycles: 12),
        [(new H743Dma2dDerivedOmitBoard(), "devicetree/derived/no_gfx.cs")]);

    Check(gfxProfile.ConfigRequirements.Any(r => r.Symbol == "STM32H7_DMA2D" && r.Required),
        "DMA2D profile must require CONFIG_STM32H7_DMA2D");
    Check(gfxProfile.ConfigRequirements.Any(r => r.Symbol == "OS_GFX2D" && r.Required),
        "DMA2D profile must require CONFIG_OS_GFX2D");
    Check(gfxProfile.ConfigRequirements.Any(r => r.Symbol == "OS_DMA" && r.Required),
        "DMA2D profile must require CONFIG_OS_DMA");

    var gfxTemp = Directory.CreateTempSubdirectory("stm32h743-dma2d-check-");
    try
    {
        PlatformArtifacts.Write(gfxTemp.FullName, gfxProfile);
        string genDir = Path.Combine(gfxTemp.FullName, "generated", "typed");
        string fwC = File.ReadAllText(Path.Combine(genDir, "typed_firmware.c"));
        string devH = File.ReadAllText(Path.Combine(genDir, "devices.h"));
        byte[] mainDtb = File.ReadAllBytes(Path.Combine(genDir, "board.dtb"));
        byte[] derivedDtb = File.ReadAllBytes(Path.Combine(genDir, "h743dma2dderivedomitboard.dtb"));

        Check(fwC.Contains("stm32h7_dma2d_driver", StringComparison.Ordinal) &&
              fwC.Contains("g_os_drv_priv_stm32h7_dma2d_driver[1u]", StringComparison.Ordinal) &&
              fwC.Contains("OS_FAMILY_GFX2D", StringComparison.Ordinal) &&
              fwC.Contains("g_os_gfx2d_devs[1u]", StringComparison.Ordinal),
            "typed_firmware.c missing expected DMA2D / OS_FAMILY_GFX2D emission");
        Check(devH.Contains("OS_ALIAS_GFX2D", StringComparison.Ordinal) &&
              devH.Contains("<nuttx/typed/gfx2d.h>", StringComparison.Ordinal),
            "devices.h missing OS_ALIAS_GFX2D");

        using var mainDoc = JsonDocument.Parse(FdtDecoder.DecodeToJson(mainDtb));
        using var derivedDoc = JsonDocument.Parse(FdtDecoder.DecodeToJson(derivedDtb));
        string mainFp = mainDoc.RootElement.GetProperty("root").GetProperty("properties")
            .GetProperty("firmware-fingerprint").GetProperty("hex").GetString()!;
        string derivedFp = derivedDoc.RootElement.GetProperty("root").GetProperty("properties")
            .GetProperty("firmware-fingerprint").GetProperty("hex").GetString()!;
        Check(mainFp == derivedFp, "Mainboard with gfx0 and derived board omitting optional gfx0 must share firmware-fingerprint");

        var gfxNode = mainDoc.RootElement.GetProperty("root").GetProperty("nodes")
            .GetProperty("devices").GetProperty("nodes").GetProperty("gfx0");
        var gfxProps = gfxNode.GetProperty("properties");
        var gfxHw = gfxNode.GetProperty("nodes").GetProperty("hw-config").GetProperty("properties");
        var gfxFam = gfxNode.GetProperty("nodes").GetProperty("family-config").GetProperty("properties");
        var gfxRes = gfxNode.GetProperty("nodes").GetProperty("resources").GetProperty("nodes");

        Check(gfxProps.GetProperty("compatible").GetProperty("value").GetString() == "st,stm32h7-dma2d" &&
              gfxProps.GetProperty("family").GetProperty("value").GetString() == "gfx2d" &&
              gfxProps.GetProperty("init-level").GetProperty("value").GetUInt32() == (uint)InitLevel.Bus,
            "gfx0 DTB metadata mismatch");
        Check(gfxHw.GetProperty("instance").GetProperty("value").GetUInt64() == 0x52001000UL &&
              gfxHw.GetProperty("dma_master_id").GetProperty("value").GetUInt32() == 11u &&
              gfxHw.GetProperty("dead_time_cycles").GetProperty("value").GetUInt32() == 12u,
            "gfx0 hw-config fields mismatch (instance/dma_master_id/dead_time_cycles)");
        Check(gfxFam.GetProperty("flags").GetProperty("value").GetUInt32() == 0u,
            "gfx0 family-config flags must be 0");

        var gfxResList = gfxProfile.MainPlatform.Devices.Single(d => d.Name == "gfx0").Resources.ToArray();
        Check(gfxResList.Length == 2 &&
              gfxResList.Any(r => r.Provider.Symbol == "stm32h7_rcc") &&
              gfxResList.Any(r => r.Provider.Symbol == "stm32h7_irq"),
            "gfx0 C# Resources must bind stm32h7_rcc and stm32h7_irq (0 GPIO resources)");

        int resCount = 0;
        bool sawRcc = false;
        bool sawIrq = false;
        foreach (var rProp in gfxRes.EnumerateObject())
        {
            resCount++;
            var rCfg = rProp.Value.GetProperty("nodes").GetProperty("config").GetProperty("properties");
            if (rCfg.TryGetProperty("bus_group", out var bgProp))
            {
                sawRcc = bgProp.GetProperty("value").GetUInt32() == 3u &&
                         rCfg.GetProperty("ll_bus_periph").GetProperty("value").GetUInt32() == 0x10u &&
                         rCfg.GetProperty("hal_periph_clk").GetProperty("value").GetUInt64() == 0UL;
            }
            else if (rCfg.TryGetProperty("irqn", out var irqProp))
            {
                sawIrq = irqProp.GetProperty("value").GetInt32() == 90 &&
                         rCfg.GetProperty("priority").GetProperty("value").GetUInt32() == 11u;
            }
        }
        Check(resCount == 2 && sawRcc && sawIrq, "gfx0 DTB must emit exactly 2 resources: stm32h7_rcc (AHB3/DMA2D/hal_periph_clk=0) and stm32h7_irq (90, prio=11)");
    }
    finally
    {
        gfxTemp.Delete(recursive: true);
    }

    // 16b. Dma2d deadTimeCycles default (0) & max (255) + Support() helper
    var gfxDefault = new Dma2d("gfx_def", chip.DMA2D);
    var gfxMaxDt = new Dma2d("gfx_max", chip.DMA2D) { DeadTimeCycles = 255, NvicPriority = 15 };
    Check(gfxDefault.DeadTimeCycles == 0 && gfxDefault.NvicPriority == 11, "DMA2D defaults must be deadTimeCycles=0, nvicPriority=11");
    Check(gfxMaxDt.DeadTimeCycles == 255 && gfxMaxDt.NvicPriority == 15, "DMA2D max deadTimeCycles=255, nvicPriority=15 mismatch");
    var maxCtx = new ValidationContext();
    gfxMaxDt.Validate(maxCtx);
    Check(!maxCtx.HasErrors, "DMA2D deadTimeCycles=255 and nvicPriority=15 must validate cleanly");
    var support = Dma2d.Support();
    Check(support.Driver == Dma2d.DriverRef && support.MaxDevices == 1u &&
          support.ExtraConfigSymbols is not null && support.ExtraConfigSymbols.Contains("OS_DMA"),
        "Dma2d.Support() must require OS_DMA");

    // 16c. Negative: nvicPriority out of [8..15] (7 and 16)
    foreach (byte badPrio in new byte[] { 7, 16 })
    {
        var badNode = new Dma2d("gfx_badprio", chip.DMA2D) { NvicPriority = badPrio };
        var pCtx = new ValidationContext();
        badNode.Validate(pCtx);
        Check(pCtx.HasErrors && pCtx.Diagnostics.Any(d => d.Category == "OSCFG_IRQ_CONFLICT"),
            $"DMA2D nvicPriority={badPrio} must fail OSCFG_IRQ_CONFLICT");
    }

    // 16d. Negative: cross-chip peripheral mismatch
    var crossChip = new Dma2d("gfx_cross", h723.DMA2D).Bind(chip);
    var ccCtx = new ValidationContext();
    crossChip.Validate(ccCtx);
    Check(ccCtx.HasErrors && ccCtx.Diagnostics.Any(d => d.Category == "OSCFG_TOPOLOGY"),
        "DMA2D cross-chip peripheral binding must fail OSCFG_TOPOLOGY");

    // 16e. Negative: duplicate DMA2D node conflict
    var dupCtx = new ValidationContext();
    new Dma2d("gfx0", chip.DMA2D).Validate(dupCtx);
    new Dma2d("gfx1", chip.DMA2D).Validate(dupCtx);
    Check(dupCtx.HasErrors && dupCtx.Diagnostics.Any(d => d.Category == "OSCFG_RESOURCE_CONFLICT"),
        "Duplicate DMA2D nodes must fail OSCFG_RESOURCE_CONFLICT");

    // 16f. Headless H723 board + AlsoSupport reservation
    var alsoProfile = HardwareProfile.From(new H723Dma2dAlsoSupportBoard());
    Check(alsoProfile.ConfigRequirements.Any(r => r.Symbol == "STM32H7_DMA2D" && r.Required) &&
          alsoProfile.ConfigRequirements.Any(r => r.Symbol == "OS_GFX2D" && r.Required) &&
          alsoProfile.ConfigRequirements.Any(r => r.Symbol == "OS_DMA" && r.Required),
        "H723 AlsoSupport Dma2d.Support() must derive STM32H7_DMA2D, OS_GFX2D, and OS_DMA");
}

// 17. LTDC MaxLayers hardware overlay schema, default=2, MaxLayers=1 legal, negative range tests, and fingerprint invariance
{
    var lcdPins = H743LtdcMainBoard.Lcd1Pins;

    // 17a. HardwareMaxLayers constant & static LtdcDriverConfigSchema max_layers field check
    Check(Ltdc.HardwareMaxLayers == 2, "Ltdc.HardwareMaxLayers must be 2");
    var schemaStruct = (CStruct)Ltdc.DriverRef.ConfigSchema!;
    var schemaMaxLayers = schemaStruct.Fields.SingleOrDefault(f => f.Name == "max_layers");
    Check(schemaMaxLayers is not null &&
          schemaMaxLayers.Value is CInt { Value: 2UL, Kind: CIntKind.U8 },
        "LtdcDriverConfigSchema must declare max_layers as CInt(2, U8)");

    // 17b. Default MaxLayers == 2 validates cleanly and emits max_layers=2 in HwConfig
    var defaultLtdc = new Ltdc("lcd_def", chip.LTDC)
    {
        Panel = H743LtdcMainBoard.TestPanel1024x600,
        Pins = lcdPins
    }.Bind(chip, clockPlan);
    Check(defaultLtdc.MaxLayers == 2, "Ltdc.MaxLayers must default to 2");
    var defCtx = new ValidationContext();
    defaultLtdc.Validate(defCtx);
    Check(!defCtx.HasErrors, "Default Ltdc (MaxLayers=2) must validate cleanly: " + string.Join("; ", defCtx.Diagnostics));
    var defHw = (CStruct)defaultLtdc.HwConfig;
    var defMaxLayersField = (CInt)defHw.Fields.Single(f => f.Name == "max_layers").Value;
    Check(defMaxLayersField.Value == 2UL && defMaxLayersField.Kind == CIntKind.U8,
        "Default Ltdc HwConfig must encode max_layers=2 (U8)");
    string? defDesc = DisplayFamily.Package.DescribeDevice(defaultLtdc);
    Check(defDesc is not null && defDesc.Contains(", 2 layers", StringComparison.Ordinal),
        $"Default dual-layer Ltdc DescribeDevice must include ', 2 layers' (got: '{defDesc}')");

    // 17c. Explicit MaxLayers == 1 is legal (board-level single-layer cap) and emits max_layers=1
    var singleLtdc = new Ltdc("lcd_single", chip.LTDC)
    {
        Panel = H743LtdcMainBoard.TestPanel1024x600,
        Pins = lcdPins,
        MaxLayers = 1
    }.Bind(chip, clockPlan);
    Check(singleLtdc.MaxLayers == 1, "Ltdc explicit MaxLayers=1 mismatch");
    var singleCtx = new ValidationContext();
    singleLtdc.Validate(singleCtx);
    Check(!singleCtx.HasErrors, "Ltdc with MaxLayers=1 must validate cleanly: " + string.Join("; ", singleCtx.Diagnostics));
    var singleHw = (CStruct)singleLtdc.HwConfig;
    var singleMaxLayersField = (CInt)singleHw.Fields.Single(f => f.Name == "max_layers").Value;
    Check(singleMaxLayersField.Value == 1UL && singleMaxLayersField.Kind == CIntKind.U8,
        "Single-layer Ltdc HwConfig must encode max_layers=1 (U8)");
    string? singleDesc = DisplayFamily.Package.DescribeDevice(singleLtdc);
    Check(singleDesc is not null && !singleDesc.Contains("layers", StringComparison.Ordinal),
        $"Single-layer Ltdc DescribeDevice must omit layer suffix (got: '{singleDesc}')");

    // 17d. Negative: MaxLayers == 3 -> single OSCFG_VALUE_RANGE error
    var overHwLtdc = new Ltdc("lcd_3layers", chip.LTDC)
    {
        Panel = H743LtdcMainBoard.TestPanel1024x600,
        Pins = lcdPins,
        MaxLayers = 3
    }.Bind(chip, clockPlan);
    var overHwCtx = new ValidationContext();
    overHwLtdc.Validate(overHwCtx);
    Check(overHwCtx.Errors.Count == 1 &&
          overHwCtx.Errors[0].Category == "OSCFG_VALUE_RANGE" &&
          overHwCtx.Errors[0].Description.Contains("hardware limit (2)", StringComparison.Ordinal),
        "Ltdc MaxLayers=3 must emit exactly one OSCFG_VALUE_RANGE error citing hardware limit (2)");

    // 17e. Negative: MaxLayers == 0 and MaxLayers == 33 -> single OSCFG_VALUE_RANGE error each (no duplicate!)
    foreach (byte badLayers in new byte[] { 0, 33 })
    {
        var badLayerLtdc = new Ltdc($"lcd_bad_{badLayers}", chip.LTDC)
        {
            Panel = H743LtdcMainBoard.TestPanel1024x600,
            Pins = lcdPins,
            MaxLayers = badLayers
        }.Bind(chip, clockPlan);
        var badLayerCtx = new ValidationContext();
        badLayerLtdc.Validate(badLayerCtx);
        Check(badLayerCtx.Errors.Count == 1 &&
              badLayerCtx.Errors[0].Category == "OSCFG_VALUE_RANGE",
            $"Ltdc MaxLayers={badLayers} must emit exactly one OSCFG_VALUE_RANGE error (got {badLayerCtx.Errors.Count})");
    }

    // 17f. Gate 1 fingerprint invariance: Mainboard (default MaxLayers=2) vs Derived board (MaxLayers=1)
    var singleDerivedProfile = HardwareProfile.From(
        new H743LtdcMainBoard(),
        [(new H743LtdcDerivedSingleLayerBoard(), "devicetree/derived/single_layer.cs")]);
    var ovlTemp = Directory.CreateTempSubdirectory("stm32h743-ltdc-ovl-check-");
    try
    {
        PlatformArtifacts.Write(ovlTemp.FullName, singleDerivedProfile);
        string genDir = Path.Combine(ovlTemp.FullName, "generated", "typed");
        string fwC = File.ReadAllText(Path.Combine(genDir, "typed_firmware.c"));
        Check(fwC.Contains("OS_FIELD(stm32h7_ltdc_driver_config_t, max_layers, U8)", StringComparison.Ordinal),
            "typed_firmware.c must emit OS_FIELD(stm32h7_ltdc_driver_config_t, max_layers, U8)");

        using var mainDoc = JsonDocument.Parse(FdtDecoder.DecodeToJson(File.ReadAllBytes(Path.Combine(genDir, "board.dtb"))));
        using var derivedDoc = JsonDocument.Parse(FdtDecoder.DecodeToJson(File.ReadAllBytes(Path.Combine(genDir, "h743ltdcderivedsinglelayerboard.dtb"))));
        string mainFp = mainDoc.RootElement.GetProperty("root").GetProperty("properties")
            .GetProperty("firmware-fingerprint").GetProperty("hex").GetString()!;
        string derivedFp = derivedDoc.RootElement.GetProperty("root").GetProperty("properties")
            .GetProperty("firmware-fingerprint").GetProperty("hex").GetString()!;
        Check(mainFp == derivedFp, "Main (MaxLayers=2) and derived (MaxLayers=1) LTDC DTBs must share exact firmware-fingerprint");

        uint mainLayers = mainDoc.RootElement.GetProperty("root").GetProperty("nodes")
            .GetProperty("devices").GetProperty("nodes").GetProperty("lcd0").GetProperty("nodes")
            .GetProperty("hw-config").GetProperty("properties").GetProperty("max_layers").GetProperty("value").GetUInt32();
        uint derivedLayers = derivedDoc.RootElement.GetProperty("root").GetProperty("nodes")
            .GetProperty("devices").GetProperty("nodes").GetProperty("lcd0").GetProperty("nodes")
            .GetProperty("hw-config").GetProperty("properties").GetProperty("max_layers").GetProperty("value").GetUInt32();
        Check(mainLayers == 2u && derivedLayers == 1u,
            $"DTB max_layers mismatch: expected main=2, derived=1, got main={mainLayers}, derived={derivedLayers}");
    }
    finally
    {
        ovlTemp.Delete(recursive: true);
    }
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

    public static readonly LtdcPins Lcd1Pins = new()
    {
        Red   = [H743.PI15, H743.PJ0, H743.PJ1, H743.PJ2, H743.PJ3, H743.PJ4, H743.PJ5, H743.PJ6],
        Green = [H743.PJ7,  H743.PJ8, H743.PJ9, H743.PJ10, H743.PJ11, H743.PK0, H743.PK1, H743.PK2],
        Blue  = [H743.PJ12, H743.PJ13, H743.PJ14, H743.PJ15, H743.PK3, H743.PK4, H743.PK5, H743.PK6],
        Pclk  = H743.PI14, Hsync = H743.PI12, Vsync = H743.PI13, Den = H743.PK7,
    };

    public static FmcSdram CreateMainSdram() => new("sdram0", H743.FMC, FmcSdramBank.Bank2)
    {
        Address = [H743.PF0, H743.PF1, H743.PF2, H743.PF3, H743.PF4, H743.PF5, H743.PF12, H743.PF13, H743.PF14, H743.PF15, H743.PG0, H743.PG1],
        BankAddress = [H743.PG4, H743.PG5],
        Data =
        [
            H743.PD14, H743.PD15, H743.PD0, H743.PD1, H743.PE7, H743.PE8, H743.PE9, H743.PE10,
            H743.PE11, H743.PE12, H743.PE13, H743.PE14, H743.PE15, H743.PD8, H743.PD9, H743.PD10,
            H743.PH8, H743.PH9, H743.PH10, H743.PH11, H743.PH12, H743.PH13, H743.PH14, H743.PH15,
            H743.PI0, H743.PI1, H743.PI2, H743.PI3, H743.PI6, H743.PI7, H743.PI9, H743.PI10
        ],
        ByteMasks = [H743.PE0, H743.PE1, H743.PI4, H743.PI5],
        Sdclk = H743.PG8, Sdcke = H743.PH7, Sdne = H743.PH6,
        Sdnras = H743.PF11, Sdncas = H743.PG15, Sdnwe = H743.PC0,
        ColumnBits = 9,
        Timing = new FmcSdramTiming(2, 8, 5, 7, 3, 2, 2),
        SdClockDivider = 2, CasLatency = 2, ReadBurst = true, ReadPipeDelay = 1
    };

    public override IChip Chip => H743;
    public override IClockPlan Clock => ClockPlan;

    public override IEnumerable<IDeviceNode> Devices
    {
        get
        {
            var bl0 = new Pwm("bl0", TimChannel.Ch3, H743.PB0);
            return
            [
                CreateMainSdram(),
                new Tim("tim3", H743.TIM3) { PeriodNs = PwmFamily.FreqHz(20_000), Channels = [bl0] },
                new Ltdc("lcd0", H743.LTDC) { Panel = TestPanel1024x600, Pins = Lcd1Pins, Backlight = DisplayBacklight.Pwm(bl0) },
            ];
        }
    }

    public override Aliases Aliases => [Alias.Required("display", "lcd0")];

    public override FirmwareDecl Firmware => new()
    {
        Dtb = DtbPartition.Flash(0x081E0000UL, 0x20000UL),
        AlsoSupport = [Gpio.Support(maxDevices: 1)]
    };
}

sealed class H743LtdcDerived480Board : DerivedBoard<H743LtdcMainBoard>
{
    public override IEnumerable<IDeviceNode> Devices
    {
        get
        {
            var lcdRst = Gpio.Reset("lcd_rst", H743LtdcMainBoard.H743.PH5.ActiveLow(), assertedInitially: true);
            return
            [
                Base.Device("sdram0"),
                Base.Device("tim3"),
                lcdRst,
                Base.Device<Ltdc>("lcd0") with { Panel = H743LtdcMainBoard.TestPanel480x272, ResetPin = lcdRst },
            ];
        }
    }
}

sealed class H743LtdcDerivedSingleLayerBoard : DerivedBoard<H743LtdcMainBoard>
{
    public override IEnumerable<IDeviceNode> Devices
    {
        get
        {
            var lcdRst = Gpio.Reset("lcd_rst", H743LtdcMainBoard.H743.PH5.ActiveLow(), assertedInitially: true);
            return
            [
                Base.Device("sdram0"),
                Base.Device("tim3"),
                lcdRst,
                Base.Device<Ltdc>("lcd0") with { MaxLayers = 1, ResetPin = lcdRst },
            ];
        }
    }
}

sealed class H743Ltdc16BitSdramOverBudgetBoard : BoardDefinition
{
    public override IChip Chip => H743LtdcMainBoard.H743;
    public override IClockPlan Clock => H743LtdcMainBoard.ClockPlan;

    public override IEnumerable<IDeviceNode> Devices
    {
        get
        {
            var h = H743LtdcMainBoard.H743;
            return
            [
                new FmcSdram("sdram0", h.FMC, FmcSdramBank.Bank2)
                {
                    Address = [h.PF0, h.PF1, h.PF2, h.PF3, h.PF4, h.PF5, h.PF12, h.PF13, h.PF14, h.PF15, h.PG0, h.PG1],
                    BankAddress = [h.PG4, h.PG5],
                    Data =
                    [
                        h.PD14, h.PD15, h.PD0, h.PD1, h.PE7, h.PE8, h.PE9, h.PE10,
                        h.PE11, h.PE12, h.PE13, h.PE14, h.PE15, h.PD8, h.PD9, h.PD10
                    ],
                    ByteMasks = [h.PE0, h.PE1],
                    Sdclk = h.PG8, Sdcke = h.PH7, Sdne = h.PH6,
                    Sdnras = h.PF11, Sdncas = h.PG15, Sdnwe = h.PC0,
                    ColumnBits = 9,
                    Timing = new FmcSdramTiming(2, 8, 5, 7, 3, 2, 2),
                    SdClockDivider = 2, CasLatency = 2, ReadBurst = true, ReadPipeDelay = 1
                },
                new Ltdc("lcd0", h.LTDC) { Panel = H743LtdcMainBoard.TestPanel1024x600, Pins = H743LtdcMainBoard.Lcd1Pins },
            ];
        }
    }

    public override Aliases Aliases => [Alias.Required("display", "lcd0")];
    public override FirmwareDecl Firmware => new() { Dtb = DtbPartition.Flash(0x081E0000UL, 0x20000UL) };
}

sealed class H743LtdcPinConflictBoard : BoardDefinition
{
    public override IChip Chip => H743LtdcMainBoard.H743;
    public override IClockPlan Clock => H743LtdcMainBoard.ClockPlan;

    public override IEnumerable<IDeviceNode> Devices =>
    [
        Gpio.Reset("conflict_pin", H743LtdcMainBoard.H743.PI14.ActiveLow()),
        new Ltdc("lcd0", H743LtdcMainBoard.H743.LTDC)
        {
            Panel = H743LtdcMainBoard.TestPanel1024x600,
            Pins = H743LtdcMainBoard.Lcd1Pins
        }
    ];

    public override Aliases Aliases => [Alias.Required("display", "lcd0")];
    public override FirmwareDecl Firmware => new() { Dtb = DtbPartition.Flash(0x081E0000UL, 0x20000UL) };
}

sealed class H743LtdcUsbPll3QMainBoard(uint manualPll3R) : BoardDefinition
{
    public H743ClockPlan Plan { get; } = new()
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
        UsbSource = UsbClockSource.Pll3Q,
        Pll3M = 5, Pll3N = 144, Pll3Q = 15, Pll3R = manualPll3R,
    };

    public override IChip Chip => H743LtdcMainBoard.H743;
    public override IClockPlan Clock => Plan;

    public override IEnumerable<IDeviceNode> Devices
    {
        get
        {
            var h = H743LtdcMainBoard.H743;
            var bl0 = new Pwm("bl0", TimChannel.Ch3, h.PB0);
            var lcdRst = Gpio.Reset("lcd_rst", h.PH5.ActiveLow(), assertedInitially: true);
            return
            [
                H743LtdcMainBoard.CreateMainSdram(),
                new Tim("tim3", h.TIM3) { PeriodNs = PwmFamily.FreqHz(20_000), Channels = [bl0] },
                lcdRst,
                new Ltdc("lcd0", h.LTDC)
                {
                    Panel = H743LtdcMainBoard.TestPanel1024x600,
                    Pins = H743LtdcMainBoard.Lcd1Pins,
                    Backlight = DisplayBacklight.Pwm(bl0),
                    ResetPin = lcdRst
                }
            ];
        }
    }

    public override Aliases Aliases => [Alias.Required("display", "lcd0")];
    public override FirmwareDecl Firmware => new() { Dtb = DtbPartition.Flash(0x081E0000UL, 0x20000UL) };
}

sealed class H743LtdcUsbPll3QDivergentDerivedBoard(uint manualPll3R) : BoardDefinition
{
    private readonly H743LtdcUsbPll3QMainBoard baseBoard = new(manualPll3R);
    public override IChip Chip => baseBoard.Chip;
    public override IClockPlan Clock => baseBoard.Clock;
    public override IEnumerable<IDeviceNode> Devices =>
    [
        baseBoard.Device("sdram0"),
        baseBoard.Device("tim3"),
        baseBoard.Device("lcd_rst"),
        baseBoard.Device<Ltdc>("lcd0") with { Panel = H743LtdcMainBoard.TestPanel480x272 },
    ];
    public override Aliases Aliases => [Alias.Bind("display", "lcd0")];
    public override FirmwareDecl Firmware => baseBoard.Firmware;
}

sealed class H743LtdcUsbPll3QCompatibleDerivedBoard(uint manualPll3R) : BoardDefinition
{
    private static readonly RgbPanel CompatPanel = H743LtdcMainBoard.TestPanel1024x600 with
    {
        Name = "CompatPanel1024x600",
        PclkMinHz = 45_000_000u,
        PclkTypHz = 50_000_000u,
        PclkMaxHz = 55_000_000u
    };

    private readonly H743LtdcUsbPll3QMainBoard baseBoard = new(manualPll3R);
    public override IChip Chip => baseBoard.Chip;
    public override IClockPlan Clock => baseBoard.Clock;
    public override IEnumerable<IDeviceNode> Devices =>
    [
        baseBoard.Device("sdram0"),
        baseBoard.Device("tim3"),
        baseBoard.Device("lcd_rst"),
        baseBoard.Device<Ltdc>("lcd0") with { Panel = CompatPanel },
    ];
    public override Aliases Aliases => [Alias.Bind("display", "lcd0")];
    public override FirmwareDecl Firmware => baseBoard.Firmware;
}

sealed class H743Dma2dMainBoard(byte deadTimeCycles = 0) : BoardDefinition
{
    public override IChip Chip => H743LtdcMainBoard.H743;
    public override IClockPlan Clock => H743LtdcMainBoard.ClockPlan;
    public override IEnumerable<IDeviceNode> Devices =>
    [
        new Dma2d("gfx0", H743LtdcMainBoard.H743.DMA2D) { DeadTimeCycles = deadTimeCycles }
    ];
    public override Aliases Aliases => [Alias.Optional("gfx2d", "gfx0")];
    public override FirmwareDecl Firmware => new()
    {
        Dtb = DtbPartition.Flash(0x081E0000UL, 0x20000UL),
    };
}

sealed class H743Dma2dDerivedOmitBoard : BoardDefinition
{
    public override IChip Chip => H743LtdcMainBoard.H743;
    public override IClockPlan Clock => H743LtdcMainBoard.ClockPlan;
    public override IEnumerable<IDeviceNode> Devices => [];
    public override FirmwareDecl Firmware => new()
    {
        Dtb = DtbPartition.Flash(0x081E0000UL, 0x20000UL),
        OptionalAliases = [("gfx2d", Gfx2dFamily.Ref)]
    };
}

sealed class H723Dma2dAlsoSupportBoard : BoardDefinition
{
    private static readonly H723ClockPlan H723Plan = new()
    {
        HseCrystalHz = 8_000_000,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 4, Pll1N = 275, Pll1P = 1,
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2
    };

    public override IChip Chip => STM32H723ZGT6.Chip;
    public override IClockPlan Clock => H723Plan;
    public override IEnumerable<IDeviceNode> Devices => [];
    public override FirmwareDecl Firmware => new()
    {
        Dtb = DtbPartition.Flash(0x080E0000UL, 0x10000UL),
        AlsoSupport = [Dma2d.Support()],
        OptionalAliases = [("gfx2d", Gfx2dFamily.Ref)]
    };
}
