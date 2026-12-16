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
        throw new InvalidOperationException("H7V3HostChecks failed: " + msg);
}

var h723 = STM32H723ZGT6.Chip;
var h743 = STM32H743XIH6.Chip;

var h723Clock = new H723ClockPlan
{
    HseCrystalHz = 8_000_000,
    Pll1Source = Pll1ClockSource.HseCrystal,
    Pll1M = 4, Pll1N = 275, Pll1P = 1,
    Pll2M = 4, Pll2N = 200, Pll2P = 8, Pll2Q = 5, Pll2R = 2,
    AdcSource = AdcClockSource.Pll2P,
    OspiSource = OspiClockSource.Pll2R,
    SystemSource = SystemClockSource.Pll1P,
    CpuDivider = 1, AhbDivider = 2,
    Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
};
h723Clock.Validate();

var h743Clock = new H743ClockPlan
{
    HseCrystalHz = 25_000_000,
    SupplyMode = H743SupplyMode.LdoOnly,
    Pll1Source = Pll1ClockSource.HseCrystal,
    Pll1M = 5, Pll1N = 192, Pll1P = 2, Pll1Q = 5, // 960 / 5 = 192 MHz <= 200 MHz H743 SPI1..3 cap
    Pll2M = 5, Pll2N = 80, Pll2P = 4, Pll2R = 2, // 400 / 4 = 100 MHz ADC, 400 / 2 = 200 MHz QSPI
    AdcSource = AdcClockSource.Pll2P,
    QspiSource = QspiClockSource.Pll2R,
    SystemSource = SystemClockSource.Pll1P,
    CpuDivider = 1, AhbDivider = 2,
    Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
};
h743Clock.Validate();

// ============================================================================
// 1. Positive LPUART1: Pclk4 default + TX BDMA (BDMA.CH0) + RX Irq
// ============================================================================
{
    Check(h723.LPUART1.UsesBdma && h743.LPUART1.UsesBdma,
        "LPUART1 must report UsesBdma == true on H723 and H743.");
    Check((Uart.DriverRef.SupportedMasterMask & (1UL << (int)PartSelection.BdmaMasterId)) != 0UL,
        "Uart.DriverRef.SupportedMasterMask must include BdmaMasterId.");

    var lp = new Uart("lpuart0", h723.LPUART1)
    {
        Tx = h723.PA9,
        Rx = h723.PA10,
        TxIo = Io.Dma(h723.BDMA.Channel0),
        RxIo = Io.Irq,
        Line = UartFamily.Line(115200),
        RxMode = UartRx.Raw(ringBytes: 256),
    }.Bind(h723, h723Clock);

    Check(lp.EffectiveKernelSource == UartClockSource.Pclk4,
        $"LPUART1 default EffectiveKernelSource must be Pclk4, got {lp.EffectiveKernelSource}.");

    var ctx = new ValidationContext();
    lp.Validate(ctx);
    Check(!ctx.HasErrors, "Positive LPUART1 (Pclk4 + TX BDMA.CH0 + RX Irq) failed: " + string.Join("; ", ctx.Diagnostics));

    var dmaUses = lp.Resources.Where(r => ReferenceEquals(r.Provider, Stm32H7Providers.Dma)).ToArray();
    Check(dmaUses.Length == 1, $"Expected exactly 1 DMA resource (TX BDMA), got {dmaUses.Length}.");
    Check(dmaUses[0].Claims.Any(c => c.Domain == "dma-stream" && c.Key == "BDMA.CH0"),
        "LPUART1 TX BDMA resource claim must be dma-stream 'BDMA.CH0'.");

    var dmaCfg = (CStruct)dmaUses[0].Config;
    var reqField = (CIdent)dmaCfg.Fields.Single(f => f.Name == "request").Value;
    var isBdmaField = (CBool)dmaCfg.Fields.Single(f => f.Name == "is_bdma").Value;
    Check(reqField.Name == "BDMA_REQUEST_LPUART1_TX" && reqField.NumericValue == 10UL && isBdmaField.Value,
        $"Expected BDMA_REQUEST_LPUART1_TX (10, is_bdma=true), got {reqField.Name} ({reqField.NumericValue}, is_bdma={isBdmaField.Value}).");

    // Full end-to-end profile & artifact emission for LPUART1 (Pclk4 + TX BDMA + RX Irq)
    var profile = HardwareProfile.From(new H723LpuartBoard(lpuartSrc: null));
    var temp = Directory.CreateTempSubdirectory("h7v3-lpuart-");
    try
    {
        PlatformArtifacts.Write(temp.FullName, profile);
        string genDir = Path.Combine(temp.FullName, "generated", "typed");
        string fwC = File.ReadAllText(Path.Combine(genDir, "typed_firmware.c"));
        byte[] dtb = File.ReadAllBytes(Path.Combine(genDir, "board.dtb"));

        Check(fwC.Contains("BDMA_REQUEST_LPUART1_TX", StringComparison.Ordinal),
            "typed_firmware.c must emit BDMA_REQUEST_LPUART1_TX.");
        Check(!fwC.Contains("STM32H7_CLOCK_MUX_LPUART1_HSI", StringComparison.Ordinal),
            "Default Pclk4 LPUART1 must not emit STM32H7_CLOCK_MUX_LPUART1_HSI.");

        using var doc = JsonDocument.Parse(FdtDecoder.DecodeToJson(dtb));
        var lpNode = doc.RootElement.GetProperty("root").GetProperty("nodes")
            .GetProperty("devices").GetProperty("nodes").GetProperty("lpuart0");
        Check(lpNode.GetProperty("nodes").GetProperty("hw-config").GetProperty("properties")
            .GetProperty("instance").GetProperty("value").GetUInt64() == h723.LPUART1.RegisterBase,
            "LPUART1 DTB register base mismatch.");
    }
    finally
    {
        temp.Delete(recursive: true);
    }

    // Positive LPUART1 with explicit HSI source emits STM32H7_CLOCK_MUX_LPUART1_HSI
    var hsiProfile = HardwareProfile.From(new H723LpuartBoard(lpuartSrc: UartClockSource.Hsi));
    var hsiTemp = Directory.CreateTempSubdirectory("h7v3-lpuart-hsi-");
    try
    {
        PlatformArtifacts.Write(hsiTemp.FullName, hsiProfile);
        string fwC = File.ReadAllText(Path.Combine(hsiTemp.FullName, "generated", "typed", "typed_firmware.c"));
        Check(fwC.Contains("STM32H7_CLOCK_MUX_LPUART1_HSI", StringComparison.Ordinal),
            "Explicit HSI LPUART1 must emit STM32H7_CLOCK_MUX_LPUART1_HSI.");
    }
    finally
    {
        hsiTemp.Delete(recursive: true);
    }
    Console.WriteLine("PASS [1] Positive LPUART1 (Pclk4 + HSI + TX BDMA.CH0 + RX Irq)");
}

// ============================================================================
// 2. Positive LPUART1 RX BDMA -> routes RX ring to D3_SRAM4 (dynamic heap)
//    + negative RX/TX non-BDMA + negative LPUART1 Pclk1/Pclk2 clock source
// ============================================================================
{
    var okRxBdma = new Uart("lpuart_rx_bdma", h723.LPUART1)
    {
        Tx = h723.PA9,
        Rx = h723.PA10,
        TxIo = Io.Dma(h723.BDMA.Channel0),
        RxIo = Io.Dma(h723.BDMA.Channel1),
        Line = UartFamily.Line(115200),
        RxMode = UartRx.Raw(ringBytes: 256),
    }.Bind(h723, h723Clock);

    var ctx = new ValidationContext();
    okRxBdma.Validate(ctx);
    Check(!ctx.HasErrors,
        "LPUART1 RX BDMA with D3_SRAM4 ring domain must validate cleanly, got: " +
        string.Join("; ", ctx.Diagnostics));
    var rxStorage = okRxBdma.Storage.Single();
    Check(rxStorage.MemoryDomain == "D3_SRAM4" && rxStorage.Bytes == 256u,
        $"LPUART1 RX BDMA ring storage must target D3_SRAM4 (256 B), got domain='{rxStorage.MemoryDomain}', bytes={rxStorage.Bytes}.");

    // Negative: LPUART1 RX assigned to DMA1 (D2 domain) instead of BDMA (D3 domain)
    var badRxDma1 = new Uart("lpuart_rx_dma1", h723.LPUART1)
    {
        Tx = h723.PA9,
        Rx = h723.PA10,
        TxIo = Io.Irq,
        RxIo = Io.Dma(h723.DMA1.Stream0),
        Line = UartFamily.Line(115200),
        RxMode = UartRx.Raw(ringBytes: 256),
    }.Bind(h723, h723Clock);
    var rxDma1Ctx = new ValidationContext();
    badRxDma1.Validate(rxDma1Ctx);
    Check(rxDma1Ctx.HasErrors && rxDma1Ctx.Diagnostics.Any(d => d.Category == "OSCFG_DMA_DOMAIN"),
        "LPUART1 RX on DMA1 must fail OSCFG_DMA_DOMAIN.");

    // Negative: LPUART1 TX assigned to DMA1 (D2 domain) instead of BDMA (D3 domain)
    var badTxDma1 = new Uart("lpuart_tx_dma1", h723.LPUART1)
    {
        Tx = h723.PA9,
        Rx = h723.PA10,
        TxIo = Io.Dma(h723.DMA1.Stream0),
        RxIo = Io.Irq,
    }.Bind(h723, h723Clock);
    var txCtx = new ValidationContext();
    badTxDma1.Validate(txCtx);
    Check(txCtx.HasErrors && txCtx.Diagnostics.Any(d => d.Category == "OSCFG_DMA_DOMAIN"),
        "LPUART1 TX on DMA1 must fail OSCFG_DMA_DOMAIN.");

    // Negative: LPUART1 clock source Pclk1 / Pclk2 rejected in ClockPlan and Uart.Validate
    foreach (var badSrc in new[] { UartClockSource.Pclk1, UartClockSource.Pclk2 })
    {
        bool planRejected = false;
        try
        {
            new H723ClockPlan
            {
                HseCrystalHz = 8_000_000,
                Pll1Source = Pll1ClockSource.HseCrystal,
                Pll1M = 4, Pll1N = 275, Pll1P = 1,
                SystemSource = SystemClockSource.Pll1P,
                CpuDivider = 1, AhbDivider = 2,
                Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
                Lpuart1Source = badSrc,
            }.Validate();
        }
        catch (InvalidDataException ex) when (ex.Message.Contains("OSCFG_CLOCK_CONFLICT", StringComparison.Ordinal))
        {
            planRejected = true;
        }
        Check(planRejected, $"ClockPlan.Lpuart1Source={badSrc} must fail OSCFG_CLOCK_CONFLICT.");

        var badSrcUart = new Uart($"lpuart_bad_{badSrc}", h723.LPUART1)
        {
            Tx = h723.PA9,
            Rx = h723.PA10,
            KernelSource = badSrc,
        }.Bind(h723, h723Clock);
        var srcCtx = new ValidationContext();
        badSrcUart.Validate(srcCtx);
        Check(srcCtx.HasErrors && srcCtx.Diagnostics.Any(d => d.Category == "OSCFG_CLOCK_CONFLICT"),
            $"LPUART1 KernelSource={badSrc} must fail OSCFG_CLOCK_CONFLICT.");
    }
    Console.WriteLine("PASS [2] Positive LPUART1 RX BDMA (D3_SRAM4) + negative D2 RX/TX + Pclk1/Pclk2 rejection");
}

// ============================================================================
// 3. Negative LPUART1 0.5 / 1.5 stop bits + "2%" baudrate OSCFG_CLOCK_CONFLICT
// ============================================================================
{
    foreach (byte badHalfBits in new byte[] { 1, 3 })
    {
        var badStop = new Uart($"lpuart_stop_{badHalfBits}", h723.LPUART1)
        {
            Tx = h723.PA9,
            Rx = h723.PA10,
            Line = new UartLineConfig(Baudrate: 115200, DataBits: 8, Parity: UartParity.None, StopHalfBits: badHalfBits),
        }.Bind(h723, h723Clock);
        var stopCtx = new ValidationContext();
        badStop.Validate(stopCtx);
        Check(stopCtx.HasErrors && stopCtx.Diagnostics.Any(d => d.Category == "OSCFG_VALUE_RANGE"),
            $"LPUART1 StopHalfBits={badHalfBits} (0.5/1.5 stop bits) must fail OSCFG_VALUE_RANGE.");
    }

    // Positive: 1 stop bit (2) and 2 stop bits (4) pass on LPUART1
    foreach (byte okHalfBits in new byte[] { 2, 4 })
    {
        var okStop = new Uart($"lpuart_stop_ok_{okHalfBits}", h723.LPUART1)
        {
            Tx = h723.PA9,
            Rx = h723.PA10,
            Line = new UartLineConfig(Baudrate: 115200, DataBits: 8, Parity: UartParity.None, StopHalfBits: okHalfBits),
        }.Bind(h723, h723Clock);
        var okCtx = new ValidationContext();
        okStop.Validate(okCtx);
        Check(!okCtx.HasErrors, $"LPUART1 StopHalfBits={okHalfBits} should pass: " + string.Join("; ", okCtx.Diagnostics));
    }

    // Negative baudrate >2% / out-of-range on LPUART1 preserves "2%" substring
    var badLpBaud = new Uart("lpuart_baud_oob", h723.LPUART1)
    {
        Tx = h723.PA9,
        Rx = h723.PA10,
        Line = UartFamily.Line(50_000_000),
    }.Bind(h723, h723Clock);
    var lpBaudCtx = new ValidationContext();
    badLpBaud.Validate(lpBaudCtx);
    Check(lpBaudCtx.HasErrors &&
          lpBaudCtx.Diagnostics.Any(d =>
              d.Category == "OSCFG_CLOCK_CONFLICT" &&
              d.Description.Contains("2%", StringComparison.Ordinal)),
        "LPUART1 unreachable baudrate must fail OSCFG_CLOCK_CONFLICT containing '2%'.");

    // Negative baudrate with BRR in range but error > 2% (64 MHz HSI, 3.9 Mbps -> BRR=16 -> 4.0 Mbps, 2.56% err)
    var badUsartErr = new Uart("usart_baud_err", h723.USART1)
    {
        Tx = h723.PA9,
        Rx = h723.PA10,
        KernelSource = UartClockSource.Hsi,
        Line = UartFamily.Line(3_900_000),
    }.Bind(h723, h723Clock);
    var usartErrCtx = new ValidationContext();
    badUsartErr.Validate(usartErrCtx);
    Check(usartErrCtx.HasErrors &&
          usartErrCtx.Diagnostics.Any(d =>
              d.Category == "OSCFG_CLOCK_CONFLICT" &&
              d.Description.Contains("2%", StringComparison.Ordinal)),
        "USART1 >2% baudrate error must fail OSCFG_CLOCK_CONFLICT containing '2%'.");

    Console.WriteLine("PASS [3] LPUART1 0.5/1.5 stop-bit rejection and '2%' OSCFG_CLOCK_CONFLICT preservation");
}

// ============================================================================
// 4. Negative Eth !Rmii -> OSCFG_TOPOLOGY
// ============================================================================
{
    var ethOk = new Eth("eth_ok", h723.ETH)
    {
        Mdc = h723.PC1, Mdio = h723.PA2, RefClk = h723.PA1, CrsDv = h723.PA7,
        Rxd0 = h723.PC4, Rxd1 = h723.PC5, TxEn = h723.PB11, Txd0 = h723.PG13, Txd1 = h723.PG14,
        Rmii = true,
    }.Bind(h723, h723Clock);
    var ethOkCtx = new ValidationContext();
    ethOk.Validate(ethOkCtx);
    Check(!ethOkCtx.HasErrors, "Positive RMII Eth must pass: " + string.Join("; ", ethOkCtx.Diagnostics));

    var ethMii = (ethOk with { Name = "eth_mii", Rmii = false }).Bind(h723, h723Clock);
    var ethMiiCtx = new ValidationContext();
    ethMii.Validate(ethMiiCtx);
    Check(ethMiiCtx.HasErrors &&
          ethMiiCtx.Diagnostics.Any(d =>
              d.Category == "OSCFG_TOPOLOGY" &&
              d.Description.Contains("RMII", StringComparison.OrdinalIgnoreCase)),
        "Eth with Rmii=false must fail OSCFG_TOPOLOGY citing RMII, got: " +
        string.Join("; ", ethMiiCtx.Diagnostics));

    Console.WriteLine("PASS [4] Eth !Rmii -> OSCFG_TOPOLOGY");
}

// ============================================================================
// 5. XspiFlashValidation (QSPI on H743 & OSPI on H723):
//    - PageSize > 512 (single & DualFlash effective)
//    - BlockEraseSize != 0 && BlockEraseCmd == 0
//    - QuadReadDummy outside 2..31 on 0xEB / 0xEC
// ============================================================================
{
    var baseSpec32 = new QuadNorSpec(
        Name: "TestNor32M",
        ExpectedJedecId: 0x00EF4019u,
        TotalBytes: 32u * 1024u * 1024u,
        EraseSize: 4096u,
        BlockEraseSize: 65536u,
        PageSize: 256u,
        QuadReadCmd: 0x6C,
        QuadReadDummy: 8,
        QuadProgCmd: 0x34,
        SectorEraseCmd: 0x21,
        BlockEraseCmd: 0xDC,
        VolatileQeWrite: true,
        MaxHz: 104_000_000u);

    var baseSpec16 = baseSpec32 with
    {
        Name = "TestNor16M",
        TotalBytes = 16u * 1024u * 1024u,
        QuadReadCmd = 0xEB,
        QuadReadDummy = 6,
    };

    QspiFlash MakeQspi(string name, QuadNorSpec spec, bool dual = false) =>
        (QspiFlash)new QspiFlash(name, h743.QUADSPI)
        {
            Ncs = h743.PG6,
            Clk = h743.PF10,
            Wiring = dual
                ? QspiFlashWiring.DualFlash(
                    [h743.PF8, h743.PF9, h743.PF7, h743.PF6],
                    [h743.PH2, h743.PH3, h743.PG9, h743.PG14])
                : QspiFlashWiring.Bank1([h743.PF8, h743.PF9, h743.PF7, h743.PF6]),
            Profile = spec,
            MaxHz = 100_000_000u,
        }.Bind(h743, h743Clock);

    OspiFlash MakeOspi(string name, QuadNorSpec spec) =>
        (OspiFlash)new OspiFlash(name, h723.OCTOSPI1)
        {
            Ncs = h723.PG6,
            Clk = h723.PB2,
            Data = [h723.PF8, h723.PF9, h723.PF7, h723.PF6],
            Profile = spec,
            MaxHz = 100_000_000u,
        }.Bind(h723, h723Clock);

    static ValidationContext ValidateNode(IDeviceNode node)
    {
        var c = new ValidationContext();
        node.Validate(c);
        return c;
    }

    // Positive controls
    Check(!ValidateNode(MakeQspi("qspi_ok", baseSpec32)).HasErrors, "Baseline QSPI Bank1 must pass.");
    Check(!ValidateNode(MakeQspi("qspi_dual_ok", baseSpec32, dual: true)).HasErrors, "Baseline QSPI DualFlash (effective 512 B page) must pass.");
    Check(!ValidateNode(MakeQspi("qspi_eb_ok", baseSpec16 with { QuadReadCmd = 0xEB, QuadReadDummy = 2 })).HasErrors, "QSPI 0xEB with QuadReadDummy=2 must pass.");
    Check(!ValidateNode(MakeQspi("qspi_ec_ok", baseSpec32 with { QuadReadCmd = 0xEC, QuadReadDummy = 31 })).HasErrors, "QSPI 0xEC with QuadReadDummy=31 must pass.");
    Check(!ValidateNode(MakeOspi("ospi_ok", baseSpec32)).HasErrors, "Baseline OSPI must pass.");
    Check(!ValidateNode(MakeOspi("ospi_ec_ok", baseSpec32 with { QuadReadCmd = 0xEC, QuadReadDummy = 2 })).HasErrors, "OSPI 0xEC with QuadReadDummy=2 must pass.");

    // 5a. PageSize > 512 (QSPI Bank1, QSPI DualFlash effective 1024 B, OSPI)
    foreach (var (label, node) in new (string, IDeviceNode)[]
    {
        ("QSPI Bank1 PageSize=1024", MakeQspi("qspi_pg1024", baseSpec32 with { PageSize = 1024u })),
        ("QSPI DualFlash per-chip PageSize=512 (effective 1024)", MakeQspi("qspi_dual_pg512", baseSpec32 with { PageSize = 512u }, dual: true)),
        ("OSPI PageSize=1024", MakeOspi("ospi_pg1024", baseSpec32 with { PageSize = 1024u })),
    })
    {
        var c = ValidateNode(node);
        Check(c.HasErrors && c.Diagnostics.Any(d => d.Category == "OSCFG_VALUE_RANGE" && d.Description.Contains("PageSize", StringComparison.Ordinal)),
            $"{label} must fail OSCFG_VALUE_RANGE citing PageSize.");
    }

    // 5b. BlockEraseSize != 0 && BlockEraseCmd == 0 (QSPI & OSPI)
    foreach (var (label, node) in new (string, IDeviceNode)[]
    {
        ("QSPI BlockEraseCmd=0", MakeQspi("qspi_blk0", baseSpec32 with { BlockEraseSize = 65536u, BlockEraseCmd = 0 })),
        ("OSPI BlockEraseCmd=0", MakeOspi("ospi_blk0", baseSpec32 with { BlockEraseSize = 65536u, BlockEraseCmd = 0 })),
    })
    {
        var c = ValidateNode(node);
        Check(c.HasErrors && c.Diagnostics.Any(d => d.Category == "OSCFG_VALUE_RANGE" && d.Description.Contains("BlockEraseCmd", StringComparison.Ordinal)),
            $"{label} must fail OSCFG_VALUE_RANGE citing BlockEraseCmd.");
    }

    // 5c. QuadReadDummy outside 2..31 on 0xEB / 0xEC (QSPI & OSPI)
    foreach (var (label, node) in new (string, IDeviceNode)[]
    {
        ("QSPI 0xEB dummy=1", MakeQspi("qspi_eb_d1", baseSpec16 with { QuadReadCmd = 0xEB, QuadReadDummy = 1 })),
        ("QSPI 0xEB dummy=32", MakeQspi("qspi_eb_d32", baseSpec16 with { QuadReadCmd = 0xEB, QuadReadDummy = 32 })),
        ("QSPI 0xEC dummy=0", MakeQspi("qspi_ec_d0", baseSpec32 with { QuadReadCmd = 0xEC, QuadReadDummy = 0 })),
        ("QSPI 0xEC dummy=32", MakeQspi("qspi_ec_d32", baseSpec32 with { QuadReadCmd = 0xEC, QuadReadDummy = 32 })),
        ("OSPI 0xEC dummy=1", MakeOspi("ospi_ec_d1", baseSpec32 with { QuadReadCmd = 0xEC, QuadReadDummy = 1 })),
        ("OSPI 0xEC dummy=32", MakeOspi("ospi_ec_d32", baseSpec32 with { QuadReadCmd = 0xEC, QuadReadDummy = 32 })),
        ("OSPI 0xEB 3B opcode", MakeOspi("ospi_eb_bad", baseSpec16 with { QuadReadCmd = 0xEB, QuadReadDummy = 6 })),
    })
    {
        var c = ValidateNode(node);
        Check(c.HasErrors && c.Diagnostics.Any(d => d.Category == "OSCFG_VALUE_RANGE"),
            $"{label} must fail OSCFG_VALUE_RANGE.");
    }

    Console.WriteLine("PASS [5] XspiFlashValidation (PageSize > 512, BlockEraseCmd == 0, QuadReadDummy 2..31 on 0xEB/0xEC for QSPI & OSPI)");
}

// ============================================================================
// 6. Spi LineProfile kernel clock ceiling caps (SPI1..3 vs SPI4..6 on H723 & H743)
// ============================================================================
{
    Check(h723.LineProfile.MaxSpi123KernelHz == 250_000_000u &&
          h723.LineProfile.MaxSpi456KernelHz == 125_000_000u &&
          h723.LineProfile.MaxFmcSdclkHzForVos(Stm32H7VosScale.Scale0) == 137_500_000u &&
          h723.LineProfile.MaxFmcSdclkHzForVos(Stm32H7VosScale.Scale1) == 100_000_000u &&
          h723.LineProfile.MaxFmcSdclkHzForVos(Stm32H7VosScale.Scale2) == 75_000_000u &&
          h723.LineProfile.MaxFmcSdclkHzForVos(Stm32H7VosScale.Scale3) == 42_500_000u,
        "H723 LineProfile SPI / FMC VOS ceilings mismatch.");

    Check(h743.LineProfile.MaxSpi123KernelHz == 200_000_000u &&
          h743.LineProfile.MaxSpi456KernelHz == 120_000_000u &&
          h743.LineProfile.MaxFmcSdclkHzForVos(Stm32H7VosScale.Scale0) == 100_000_000u &&
          h743.LineProfile.MaxFmcSdclkHzForVos(Stm32H7VosScale.Scale1) == 100_000_000u &&
          h743.LineProfile.MaxFmcSdclkHzForVos(Stm32H7VosScale.Scale2) == 75_000_000u &&
          h743.LineProfile.MaxFmcSdclkHzForVos(Stm32H7VosScale.Scale3) == 50_000_000u,
        "H743 LineProfile SPI / FMC VOS ceilings mismatch.");

    // Real clock plan checks:
    // H743 PLL1Q = 240 MHz is legal on H743ClockPlan (<= 240 MHz) but exceeds H743 SPI1..3 200 MHz ceiling!
    var h743FastPll1Q = new H743ClockPlan
    {
        HseCrystalHz = 25_000_000,
        SupplyMode = H743SupplyMode.LdoOnly,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 5, Pll1N = 192, Pll1P = 2, Pll1Q = 4, // 240 MHz
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
    };
    h743FastPll1Q.Validate();

    var h743Spi1Over = new Spi("spi1_h743_240m", h743.SPI1)
    {
        Sck = h743.PA5, Miso = h743.PA6, Mosi = h743.PA7,
    }.Bind(h743, h743FastPll1Q);
    var cH743Over = new ValidationContext();
    h743Spi1Over.Validate(cH743Over);
    Check(cH743Over.HasErrors && cH743Over.Diagnostics.Any(d => d.Category == "OSCFG_CLOCK_CONFLICT"),
        "H743 SPI1 @ 240 MHz PLL1Q must fail OSCFG_CLOCK_CONFLICT (> 200 MHz LineProfile cap).");

    var h743Spi1Ok = new Spi("spi1_h743_192m", h743.SPI1)
    {
        Sck = h743.PA5, Miso = h743.PA6, Mosi = h743.PA7,
    }.Bind(h743, h743Clock);
    var cH743Ok = new ValidationContext();
    h743Spi1Ok.Validate(cH743Ok);
    Check(!cH743Ok.HasErrors, "H743 SPI1 @ 192 MHz PLL1Q must pass: " + string.Join("; ", cH743Ok.Diagnostics));

    // Real SPI4 clock routing: H723 Pclk2=137.5 MHz (>125 MHz) falls back to 64 MHz HSI; H743 Pclk2=120 MHz (<=120 MHz) stays Pclk2
    Check(h723Clock.SpiKernelHz(h723.SPI4) == Stm32H7ClockPlan.HsiHz,
        $"H723 SPI4 with Pclk2=137.5 MHz (> 125 MHz) must select HSI (64 MHz), got {h723Clock.SpiKernelHz(h723.SPI4)}.");
    Check(h743Clock.SpiKernelHz(h743.SPI4) == 120_000_000u,
        $"H743 SPI4 with Pclk2=120 MHz (<= 120 MHz) must select Pclk2 (120 MHz), got {h743Clock.SpiKernelHz(h743.SPI4)}.");

    // Exact ceiling boundary checks (cap vs cap+1) on H723 & H743 for SPI1 and SPI4
    void CheckSpiBoundary(PartSelection part, SPIPeripheral inst, ChipPin sck, ChipPin miso, ChipPin mosi, uint capHz)
    {
        var atCap = new Spi($"{inst.Name}_at_cap", inst) { Sck = sck, Miso = miso, Mosi = mosi }
            .Bind(part, new SyntheticBoundaryClockPlan(part.LineProfile, spiKerHz: capHz));
        var okCtx = new ValidationContext();
        atCap.Validate(okCtx);
        Check(!okCtx.HasErrors, $"{part.Part} {inst.Name} at exact cap {capHz} Hz must pass: " + string.Join("; ", okCtx.Diagnostics));

        var overCap = new Spi($"{inst.Name}_over_cap", inst) { Sck = sck, Miso = miso, Mosi = mosi }
            .Bind(part, new SyntheticBoundaryClockPlan(part.LineProfile, spiKerHz: capHz + 1u));
        var badCtx = new ValidationContext();
        overCap.Validate(badCtx);
        Check(badCtx.HasErrors && badCtx.Diagnostics.Any(d => d.Category == "OSCFG_CLOCK_CONFLICT"),
            $"{part.Part} {inst.Name} at {capHz + 1u} Hz (> {capHz} Hz) must fail OSCFG_CLOCK_CONFLICT.");
    }

    CheckSpiBoundary(h723, h723.SPI1, h723.PA5, h723.PA6, h723.PA7, 250_000_000u);
    CheckSpiBoundary(h723, h723.SPI4, h723.PE2, h723.PE5, h723.PE6, 125_000_000u);
    CheckSpiBoundary(h743, h743.SPI1, h743.PA5, h743.PA6, h743.PA7, 200_000_000u);
    CheckSpiBoundary(h743, h743.SPI4, h743.PE2, h743.PE5, h743.PE6, 120_000_000u);

    Console.WriteLine("PASS [6] Spi LineProfile kernel clock ceiling caps (SPI1..3 vs SPI4..6 on H723 & H743)");
}

// ============================================================================
// 7. Adc min f_ADC (120 kHz V5 16-bit & 140 kHz V5_V90 ADC3, fAdcHz = kerHz / 2u)
// ============================================================================
{
    void CheckAdcMinClock(PartSelection part, ADCPeripheral inst, AdcResolution res, uint minFAdcHz)
    {
        uint passKerHz = minFAdcHz * 2u;
        uint failKerHz = passKerHz - 2u; // fAdcHz = minFAdcHz - 1

        var passClock = new SyntheticBoundaryClockPlan(part.LineProfile, adcKerHz: passKerHz);
        var passAdc = (Adc)new Adc($"{inst.Name}_min_ok", inst) { Resolution = res }.Bind(part, passClock);
        Check(passAdc.EffectiveAdcClockHz == minFAdcHz,
            $"{part.Part} {inst.Name} EffectiveAdcClockHz expected {minFAdcHz}, got {passAdc.EffectiveAdcClockHz}.");
        var okCtx = new ValidationContext();
        passAdc.Validate(okCtx);
        passAdc.ValidateAgainstClockPlan(passClock, okCtx);
        Check(!okCtx.HasErrors,
            $"{part.Part} {inst.Name} at kerHz={passKerHz} (f_ADC={minFAdcHz} Hz) must pass: " +
            string.Join("; ", okCtx.Diagnostics));

        var failClock = new SyntheticBoundaryClockPlan(part.LineProfile, adcKerHz: failKerHz);
        var failAdc = (Adc)new Adc($"{inst.Name}_min_fail", inst) { Resolution = res }.Bind(part, failClock);
        Check(failAdc.EffectiveAdcClockHz == minFAdcHz - 1u,
            $"{part.Part} {inst.Name} EffectiveAdcClockHz expected {minFAdcHz - 1u}, got {failAdc.EffectiveAdcClockHz}.");
        var failCtx = new ValidationContext();
        failAdc.Validate(failCtx);
        Check(failCtx.HasErrors && failCtx.Diagnostics.Any(d => d.Category == "OSCFG_CLOCK_CONFLICT"),
            $"{part.Part} {inst.Name} at kerHz={failKerHz} (f_ADC={minFAdcHz - 1u} Hz < {minFAdcHz} Hz) must fail OSCFG_CLOCK_CONFLICT.");

        var fwFailCtx = new ValidationContext();
        failAdc.ValidateAgainstClockPlan(failClock, fwFailCtx);
        Check(fwFailCtx.HasErrors && fwFailCtx.Diagnostics.Any(d => d.Category == "OSCFG_CLOCK_CONFLICT"),
            $"{part.Part} {inst.Name} ValidateAgainstClockPlan at kerHz={failKerHz} must fail OSCFG_CLOCK_CONFLICT.");
    }

    // V5 16-bit (120 kHz min): H723 ADC1, H743 ADC1, H743 ADC3 (non-V90)
    CheckAdcMinClock(h723, h723.ADC1, AdcResolution.Bits16, 120_000u);
    CheckAdcMinClock(h743, h743.ADC1, AdcResolution.Bits16, 120_000u);
    CheckAdcMinClock(h743, h743.ADC3, AdcResolution.Bits16, 120_000u);

    // V5_V90 12-bit (140 kHz min): H723 ADC3 (must reject 120 kHz / kerHz=240 kHz too!)
    CheckAdcMinClock(h723, h723.ADC3, AdcResolution.Bits12, 140_000u);

    var h723Adc3At120k = new Adc("adc3_v90_120k", h723.ADC3) { Resolution = AdcResolution.Bits12 }
        .Bind(h723, new SyntheticBoundaryClockPlan(h723.LineProfile, adcKerHz: 240_000u));
    var v90Ctx = new ValidationContext();
    h723Adc3At120k.Validate(v90Ctx);
    Check(v90Ctx.HasErrors && v90Ctx.Diagnostics.Any(d => d.Category == "OSCFG_CLOCK_CONFLICT"),
        "H723 V5_V90 ADC3 at f_ADC=120 kHz (kerHz=240 kHz) must fail OSCFG_CLOCK_CONFLICT (< 140 kHz min).");

    Console.WriteLine("PASS [7] Adc min f_ADC (120 kHz V5 16-bit & 140 kHz V5_V90 ADC3, fAdcHz = kerHz / 2u)");
}

// ============================================================================
// 8. H-C2: H743ClockPlan SupplyMode=ExternalBypass with zero dividers reports
//    OSCFG_CLOCK_CONFLICT cleanly (never DivideByZeroException!)
// ============================================================================
{
    foreach (var (label, plan) in new (string, H743ClockPlan)[]
    {
        ("ExternalBypass + Pll1P=0", new H743ClockPlan
        {
            HseCrystalHz = 25_000_000,
            SupplyMode = H743SupplyMode.ExternalBypass,
            Pll1Source = Pll1ClockSource.HseCrystal,
            Pll1M = 5, Pll1N = 192, Pll1P = 0,
            SystemSource = SystemClockSource.Pll1P,
            CpuDivider = 1, AhbDivider = 2,
            Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
        }),
        ("ExternalBypass + CpuDivider=0", new H743ClockPlan
        {
            HseCrystalHz = 25_000_000,
            SupplyMode = H743SupplyMode.ExternalBypass,
            Pll1Source = Pll1ClockSource.HseCrystal,
            Pll1M = 5, Pll1N = 192, Pll1P = 2,
            SystemSource = SystemClockSource.Pll1P,
            CpuDivider = 0, AhbDivider = 2,
            Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
        }),
        ("ExternalBypass + 480 MHz VOS0", new H743ClockPlan
        {
            HseCrystalHz = 25_000_000,
            SupplyMode = H743SupplyMode.ExternalBypass,
            Pll1Source = Pll1ClockSource.HseCrystal,
            Pll1M = 5, Pll1N = 192, Pll1P = 2,
            SystemSource = SystemClockSource.Pll1P,
            CpuDivider = 1, AhbDivider = 2,
            Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
        }),
    })
    {
        bool gotClockConflict = false;
        try
        {
            plan.Validate();
        }
        catch (InvalidDataException ex) when (ex.Message.Contains("OSCFG_CLOCK_CONFLICT", StringComparison.Ordinal))
        {
            gotClockConflict = true;
        }
        Check(gotClockConflict, $"H743 {label} must throw InvalidDataException(OSCFG_CLOCK_CONFLICT), not DivideByZeroException.");
    }

    Console.WriteLine("PASS [8] H-C2 H743ClockPlan zero-divider ExternalBypass reports OSCFG_CLOCK_CONFLICT cleanly");
}

// ============================================================================
// 9. H-C6: Variant-aware SDMMC max kernel clock (200 MHz H723 vs 240 MHz H743)
// ============================================================================
{
    Check(h723.LineProfile.MaxSdmmcKernelHz == 200_000_000u &&
          h743.LineProfile.MaxSdmmcKernelHz == 240_000_000u,
        "LineProfile.MaxSdmmcKernelHz must be 200 MHz on H723 and 240 MHz on H743.");

    // Positive: H743 SDMMC1 @ 240 MHz PLL1Q (960 / 4) passes Validate & ValidateAgainstClockPlan
    var h743Sd240Clk = new H743ClockPlan
    {
        HseCrystalHz = 25_000_000,
        SupplyMode = H743SupplyMode.LdoOnly,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 5, Pll1N = 192, Pll1P = 2, Pll1Q = 4, // 240 MHz
        SdmmcSource = SdmmcClockSource.Pll1Q,
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
    };
    h743Sd240Clk.Validate();
    var h743SdOk = (Sdmmc)new Sdmmc("sd0_h743_240m", h743.SDMMC1)
    {
        Ck = h743.PC12,
        Cmd = h743.PD2,
        Data = [h743.PC8, h743.PC9, h743.PC10, h743.PC11],
    }.Bind(h743, h743Sd240Clk);
    var sdOkCtx = new ValidationContext();
    h743SdOk.Validate(sdOkCtx);
    h743SdOk.ValidateAgainstClockPlan(h743Sd240Clk, sdOkCtx);
    Check(!sdOkCtx.HasErrors, "H743 SDMMC @ 240 MHz must pass: " + string.Join("; ", sdOkCtx.Diagnostics));

    // Negative: H723 SDMMC > 200 MHz fails OSCFG_CLOCK_CONFLICT citing STM32H723
    var h723OverSdClk = new SyntheticBoundaryClockPlan(h723.LineProfile, sdmmcKerHz: 200_000_001u);
    var h723SdBad = (Sdmmc)new Sdmmc("sd0_h723_over", h723.SDMMC1)
    {
        Ck = h723.PC12,
        Cmd = h723.PD2,
        Data = [h723.PC8, h723.PC9, h723.PC10, h723.PC11],
    }.Bind(h723, h723OverSdClk);
    var sdBadCtx = new ValidationContext();
    h723SdBad.Validate(sdBadCtx);
    Check(sdBadCtx.HasErrors && sdBadCtx.Diagnostics.Any(d =>
              d.Category == "OSCFG_CLOCK_CONFLICT" &&
              d.Description.Contains("STM32H723", StringComparison.Ordinal)),
        "H723 SDMMC > 200 MHz must fail OSCFG_CLOCK_CONFLICT citing STM32H723.");

    // Negative: H743 SDMMC > 240 MHz fails OSCFG_CLOCK_CONFLICT citing STM32H743
    var h743OverSdClk = new SyntheticBoundaryClockPlan(h743.LineProfile, sdmmcKerHz: 240_000_001u);
    var h743SdBad = (Sdmmc)new Sdmmc("sd0_h743_over", h743.SDMMC1)
    {
        Ck = h743.PC12,
        Cmd = h743.PD2,
        Data = [h743.PC8, h743.PC9, h743.PC10, h743.PC11],
    }.Bind(h743, h743OverSdClk);
    var sdBad743Ctx = new ValidationContext();
    h743SdBad.Validate(sdBad743Ctx);
    Check(sdBad743Ctx.HasErrors && sdBad743Ctx.Diagnostics.Any(d =>
              d.Category == "OSCFG_CLOCK_CONFLICT" &&
              d.Description.Contains("STM32H743", StringComparison.Ordinal)),
        "H743 SDMMC > 240 MHz must fail OSCFG_CLOCK_CONFLICT citing STM32H743.");

    Console.WriteLine("PASS [9] H-C6 Variant-aware SDMMC max kernel clock (200 MHz H723 vs 240 MHz H743)");
}

// ============================================================================
// 10. H-C7: SoC-line capability guards HasOctospi & HasJpeg
// ============================================================================
{
    Check(h723.LineProfile.HasOctospi && !h723.LineProfile.HasJpeg && !h723.LineProfile.HasQuadspi,
        "H723 LineProfile capabilities must be HasOctospi=true, HasJpeg=false, HasQuadspi=false.");
    Check(!h743.LineProfile.HasOctospi && h743.LineProfile.HasJpeg && h743.LineProfile.HasQuadspi,
        "H743 LineProfile capabilities must be HasOctospi=false, HasJpeg=true, HasQuadspi=true.");

    // Negative: H743 + OspiFlash.Support() -> OSCFG_TOPOLOGY
    bool h743OspiSupRejected = false;
    try
    {
        _ = HardwareProfile.From(new H743UnsupportedOspiSupportBoard());
    }
    catch (InvalidDataException ex) when (ex.Message.Contains("OSCFG_TOPOLOGY", StringComparison.Ordinal))
    {
        h743OspiSupRejected = true;
    }
    Check(h743OspiSupRejected, "H743 board with OspiFlash.Support() must fail OSCFG_TOPOLOGY.");

    // Negative: H743 + cross-line OspiFlash.ValidateAgainstClockPlan() -> records OSCFG_TOPOLOGY (no throw!)
    var ospiNode = (OspiFlash)new OspiFlash("ospi_xline", h723.OCTOSPI1)
    {
        Ncs = h723.PG6,
        Clk = h723.PB2,
        Data = [h723.PF8, h723.PF9, h723.PF7, h723.PF6],
        Profile = new QuadNorSpec(
            Name: "TestNor32M",
            ExpectedJedecId: 0x00EF4019u,
            TotalBytes: 32u * 1024u * 1024u,
            EraseSize: 4096u,
            BlockEraseSize: 65536u,
            PageSize: 256u,
            QuadReadCmd: 0x6C,
            QuadReadDummy: 8,
            QuadProgCmd: 0x34,
            SectorEraseCmd: 0x21,
            BlockEraseCmd: 0xDC,
            VolatileQeWrite: true,
            MaxHz: 104_000_000u),
        MaxHz = 100_000_000u,
    }.Bind(h723, h723Clock);
    var xlineCtx = new ValidationContext();
    ospiNode.ValidateAgainstClockPlan(h743Clock, xlineCtx);
    Check(xlineCtx.HasErrors && xlineCtx.Diagnostics.Any(d => d.Category == "OSCFG_TOPOLOGY"),
        "Cross-line OspiFlash.ValidateAgainstClockPlan(h743Clock) must record OSCFG_TOPOLOGY without throwing.");

    // Negative: H723 + Jpeg.Support() -> OSCFG_TOPOLOGY
    bool h723JpegSupRejected = false;
    try
    {
        _ = HardwareProfile.From(new H723UnsupportedJpegSupportBoard());
    }
    catch (InvalidDataException ex) when (ex.Message.Contains("OSCFG_TOPOLOGY", StringComparison.Ordinal))
    {
        h723JpegSupRejected = true;
    }
    Check(h723JpegSupRejected, "H723 board with Jpeg.Support() must fail OSCFG_TOPOLOGY.");

    Console.WriteLine("PASS [10] H-C7 SoC-line capability guards HasOctospi & HasJpeg");
}

// ============================================================================
// 11. H-C8: H723 UsbSource=Pll3Q with Pll3P=0, Pll3R=0 + USB/LTDC auto-solve
// ============================================================================
{
    var h723Pll3UsbOnly = new H723ClockPlan
    {
        HseCrystalHz = 8_000_000,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 4, Pll1N = 275, Pll1P = 1,
        Pll3M = 4, Pll3N = 192, Pll3P = 0, Pll3Q = 8, Pll3R = 0,
        UsbSource = UsbClockSource.Pll3Q,
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
    };
    h723Pll3UsbOnly.Validate();
    Check(h723Pll3UsbOnly.UsbKerHz == 48_000_000u,
        $"H723 UsbSource=Pll3Q (Pll3P=0, Pll3R=0) must yield 48 MHz, got {h723Pll3UsbOnly.UsbKerHz}.");

    // H723 USB (PLL3Q=48 MHz) + LTDC auto-solve with Pll3P=0, Pll3R=0
    var h723Panel = new Stm32H7PixelClockConstraint("H723Panel800x480", 26_400_000u, 33_000_000u, 46_800_000u);
    var h723Solved = h723Pll3UsbOnly.SolvePll3ForPixelClocks([h723Panel]);
    Check(h723Solved.Pll3Q == 8u &&
          Stm32H7ClockPlan.IsUsbClockInRange(h723Solved.VcoHz, h723Solved.Pll3Q, false) &&
          h723Solved.PanelDividers[0].ActualPclkHz is >= 26_400_000u and <= 46_800_000u,
        $"H723 USB+LTDC auto-solve out of spec: Q={h723Solved.Pll3Q}, PCLK={h723Solved.PanelDividers[0].ActualPclkHz}.");

    Console.WriteLine("PASS [11] H-C8 H723 UsbSource=Pll3Q (Pll3P=0, Pll3R=0) + USB/LTDC auto-solve");
}

// ============================================================================
// 12. H-C9 + H-C10: Uart NVIC priority emits OSCFG_IRQ_CONFLICT & shared Tim solver
// ============================================================================
{
    var badUartNvic = new Uart("uart_bad_prio", h723.USART1)
    {
        Tx = h723.PA9,
        Rx = h723.PA10,
        Nvic = new UartNvic(Uart: 7),
    }.Bind(h723, h723Clock);
    var nvicCtx = new ValidationContext();
    badUartNvic.Validate(nvicCtx);
    Check(nvicCtx.HasErrors &&
          nvicCtx.Diagnostics.Any(d => d.Category == "OSCFG_IRQ_CONFLICT") &&
          !nvicCtx.Diagnostics.Any(d => d.Category == "OSCFG_CLOCK_CONFLICT"),
        "UART invalid NVIC priority must emit OSCFG_IRQ_CONFLICT (not OSCFG_CLOCK_CONFLICT).");

    Check(Tim.TrySolveTiming(275_000_000u, 50_000UL, is32Bit: false, trgoUpdate: false,
              out uint pwmPsc, out uint pwmArr, out _, out _, out _) && pwmPsc == 0u && pwmArr == 13_749u,
        "Tim.TrySolveTiming regression after Stm32H7TimPeriodSolver extraction.");
    Check(ST.STM32.STM32H7.Host.Timer.TrySolveCounterTiming(240_000_000u, 1_000_000UL, is32Bit: true,
              out uint cntPsc, out uint cntArr, out _, out _, out _) && cntPsc == 0u && cntArr == 239_999u,
        "Timer.TrySolveCounterTiming regression after Stm32H7TimPeriodSolver extraction.");

    Console.WriteLine("PASS [12] H-C9 Uart OSCFG_IRQ_CONFLICT & H-C10 Stm32H7TimPeriodSolver");
}

// ============================================================================
// 13. H-3: Positive H743 external-pin AdcChannel & AdcStream (incl. _C & PH2..PH5)
// ============================================================================
{
    var h743AdcProfile = HardwareProfile.From(new H743ExternalAdcBoard());
    var h743AdcTemp = Directory.CreateTempSubdirectory("h7v3-h743-adc-");
    try
    {
        PlatformArtifacts.Write(h743AdcTemp.FullName, h743AdcProfile);
        string genDir = Path.Combine(h743AdcTemp.FullName, "generated", "typed");
        string fwC = File.ReadAllText(Path.Combine(genDir, "typed_firmware.c"));
        byte[] dtb = File.ReadAllBytes(Path.Combine(genDir, "board.dtb"));
        Check(fwC.Contains("stm32h7_adc_ch_driver", StringComparison.Ordinal) &&
              fwC.Contains("stm32h7_adc_stream_driver", StringComparison.Ordinal),
            "H743 external-pin ADC artifacts must emit both adc_ch and adc_stream descriptors.");

        using var doc = JsonDocument.Parse(FdtDecoder.DecodeToJson(dtb));
        var devNodes = doc.RootElement.GetProperty("root").GetProperty("nodes")
            .GetProperty("devices").GetProperty("nodes");
        Check(devNodes.TryGetProperty("adc1_se", out _) &&
              devNodes.TryGetProperty("adc1_diff", out _) &&
              devNodes.TryGetProperty("adc3_bga", out _) &&
              devNodes.TryGetProperty("adc2_stream", out _),
            "H743 external-pin AdcChannel (single-ended, differential, TFBGA240 PH2) and AdcStream must emit in board.dtb.");
    }
    finally
    {
        h743AdcTemp.Delete(recursive: true);
    }

    Console.WriteLine("PASS [13] H-3 Positive H743 external-pin AdcChannel & AdcStream (TFBGA240 analog signals)");
}

// ============================================================================
// 14. H-4: Positive H723 Ltdc host validation (promoted CommonSignals + H723 deltas)
// ============================================================================
{
    var h723LtdcProfile = HardwareProfile.From(new H723LtdcBoard());
    Check(h723LtdcProfile.ConfigRequirements.Any(r => r.Symbol == "STM32H7_LTDC" && r.Required),
        "H723 LTDC board must require STM32H7_LTDC.");

    var h723LtdcTemp = Directory.CreateTempSubdirectory("h7v3-h723-ltdc-");
    try
    {
        PlatformArtifacts.Write(h723LtdcTemp.FullName, h723LtdcProfile);
        string genDir = Path.Combine(h723LtdcTemp.FullName, "generated", "typed");
        string fwC = File.ReadAllText(Path.Combine(genDir, "typed_firmware.c"));
        byte[] dtb = File.ReadAllBytes(Path.Combine(genDir, "board.dtb"));
        Check(fwC.Contains("stm32h7_ltdc_driver", StringComparison.Ordinal),
            "H723 LTDC artifacts must emit stm32h7_ltdc_driver.");

        using var doc = JsonDocument.Parse(FdtDecoder.DecodeToJson(dtb));
        var devNodes = doc.RootElement.GetProperty("root").GetProperty("nodes")
            .GetProperty("devices").GetProperty("nodes");
        Check(devNodes.TryGetProperty("lcd0", out _),
            "H723 LTDC device 'lcd0' must emit in board.dtb.");
    }
    finally
    {
        h723LtdcTemp.Delete(recursive: true);
    }

    Console.WriteLine("PASS [14] H-4 Positive H723 Ltdc (promoted CommonSignals + H723-only LTDC deltas)");
}

// ============================================================================
// 15. H-10: Unified Stm32H7Providers.ValidateNvicPriority -> OSCFG_IRQ_CONFLICT
// ============================================================================
{
    var samplePanel = new RgbPanel(
        Name: "TestRgb565",
        Width: 480, Height: 272,
        Hsw: 41, Hbp: 2, Hfp: 2,
        Vsh: 10, Vbp: 2, Vfp: 2,
        PclkMinHz: 5_000_000u, PclkTypHz: 9_000_000u, PclkMaxHz: 12_000_000u,
        DefaultFormat: DisplayPixelFormat.Rgb565,
        HsyncPolarity: DisplaySignalPolarity.ActiveLow,
        VsyncPolarity: DisplaySignalPolarity.ActiveLow,
        DePolarity: DisplaySignalPolarity.ActiveLow,
        PixelClockEdge: DisplayPixelClockEdge.SampleRising,
        ResetPulseMs: 10, ResetSettleMs: 100, PowerOnBlankFrames: 1);

    var h723Pll3Clock = new H723ClockPlan
    {
        HseCrystalHz = 8_000_000,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 4, Pll1N = 275, Pll1P = 1,
        Pll3M = 4, Pll3N = 180, Pll3P = 2, Pll3Q = 4, Pll3R = 40, // 360 MHz / 40 = 9 MHz
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
    };
    h723Pll3Clock.Validate();

    var tim6Trig = (Tim)Tim.Trigger("tim6_nvic", h723.TIM6, 10_000u).Bind(h723, h723Clock);
    foreach (byte badPrio in new byte[] { 7, 16 })
    {
        var nodes = new (string Label, IDeviceNode Node)[]
        {
            ("Adc", new Adc("adc_prio", h723.ADC1) { IrqPriority = badPrio }.Bind(h723, h723Clock)),
            ("AdcStream", new AdcStream("adcs_prio", h723.ADC1)
            {
                Trigger = AdcTrigger.TimTrgo(tim6Trig),
                Dma = h723.DMA1.Stream0,
                Channels = [AdcChannelSpec.SingleEnded(h723.PA6)],
                RingFrames = 64u,
                IrqPriority = badPrio,
            }.Bind(h723, h723Clock)),
            ("Dac", new Dac("dac_prio", h723.DAC1)
            {
                Channels = [DacChannelSpec.Buffered(h723.PA4)],
                Trigger = DacTrigger.TimTrgo(tim6Trig),
                Dma = h723.DMA1.Stream1,
                IrqPriority = badPrio,
            }.Bind(h723, h723Clock)),
            ("Timer", new ST.STM32.STM32H7.Host.Timer("tmr_prio", h723.TIM2)
            {
                NvicPriority = badPrio,
            }.Bind(h723, h723Clock)),
            ("Ltdc", new Ltdc("ltdc_prio", h723.LTDC)
            {
                Panel = samplePanel,
                Pins = H723LtdcBoard.H723Rgb565Pins,
                NvicPriority = badPrio,
            }.Bind(h723, h723Pll3Clock)),
            ("Dma2d", new Dma2d("dma2d_prio", h723.DMA2D) { NvicPriority = badPrio }.Bind(h723, h723Clock)),
            ("Jpeg", new Jpeg("jpeg_prio", h743.JPEG) { NvicPriority = badPrio }.Bind(h743, h743Clock)),
            ("Rtc", new Rtc("rtc_prio", h723.RTC) { NvicPriority = badPrio }.Bind(h723, h723Clock)),
            ("Wwdg", new Wwdg("wwdg_prio", h723.WWDG1) { NvicPriority = badPrio }.Bind(h723, h723Clock)),
        };

        foreach (var (label, node) in nodes)
        {
            var c = new ValidationContext();
            node.Validate(c);
            Check(c.HasErrors &&
                  c.Diagnostics.Any(d => d.Category == "OSCFG_IRQ_CONFLICT") &&
                  !c.Diagnostics.Any(d => d.Category == "OSCFG_VALUE_RANGE" &&
                      d.Description.Contains("priority", StringComparison.OrdinalIgnoreCase)),
                $"{label} invalid NVIC priority {badPrio} must emit OSCFG_IRQ_CONFLICT (not OSCFG_VALUE_RANGE), got: " +
                string.Join("; ", c.Diagnostics));
        }
    }

    Console.WriteLine("PASS [15] H-10 Unified Stm32H7Providers.ValidateNvicPriority -> OSCFG_IRQ_CONFLICT");
}

// ============================================================================
// 16. H-11: Shared XspiFlashValidation.XipMasterMask includes LtdcMasterId
// ============================================================================
{
    ulong expectedXipMask =
        (1UL << (int)PartSelection.MdmaMasterId) |
        (1UL << (int)PartSelection.Dma2dMasterId) |
        (1UL << (int)PartSelection.LtdcMasterId);

    var xipSpec = new QuadNorSpec(
        Name: "XipCheckNor",
        ExpectedJedecId: 0x00EF4019u,
        TotalBytes: 32u * 1024u * 1024u,
        EraseSize: 4096u,
        BlockEraseSize: 65536u,
        PageSize: 256u,
        QuadReadCmd: 0x6C,
        QuadReadDummy: 8,
        QuadProgCmd: 0x34,
        SectorEraseCmd: 0x21,
        BlockEraseCmd: 0xDC,
        VolatileQeWrite: true,
        MaxHz: 104_000_000u);

    var ospiNode = (OspiFlash)new OspiFlash("ospi_xip", h723.OCTOSPI1)
    {
        Ncs = h723.PG6,
        Clk = h723.PB2,
        Data = [h723.PF8, h723.PF9, h723.PF7, h723.PF6],
        Profile = xipSpec,
        MaxHz = 100_000_000u,
    }.Bind(h723, h723Clock);

    var qspiNode = (QspiFlash)new QspiFlash("qspi_xip", h743.QUADSPI)
    {
        Ncs = h743.PG6,
        Clk = h743.PF10,
        Wiring = QspiFlashWiring.Bank1([h743.PF8, h743.PF9, h743.PF7, h743.PF6]),
        Profile = xipSpec,
        MaxHz = 100_000_000u,
    }.Bind(h743, h743Clock);

    Check(ospiNode.MemoryWindows.Single().MasterMask == expectedXipMask &&
          qspiNode.MemoryWindows.Single().MasterMask == expectedXipMask,
        $"Both OspiFlash and QspiFlash MemoryWindows must use shared XipMasterMask (0x{expectedXipMask:X}).");

    Console.WriteLine("PASS [16] H-11 Shared XspiFlashValidation.XipMasterMask (MDMA | DMA2D | LTDC)");
}

// ============================================================================
// 17. H-13: Precision diagnostics in Stm32H7Pll3Solver & Stm32H7ClockPlan
// ============================================================================
{
    var pA = new Stm32H7PixelClockConstraint("PanelA", 48_000_000u, 51_200_000u, 54_000_000u);
    var pB = new Stm32H7PixelClockConstraint("PanelB", 8_000_000u, 9_000_000u, 11_000_000u);

    // Non-USB shared PLL3 manual-mode uniform-R failure must NOT cite USB 48 MHz
    bool okManualR = Stm32H7Pll3Solver.TrySolve(
        pllSourceHz: 25_000_000u,
        constraints: [pA, pB],
        solution: out _,
        error: out string errManualR,
        requireUsb48MHz: false,
        manualPll3M: 5u, manualPll3N: 144u, manualPll3R: 14u,
        requireUniformPll3R: true);
    Check(!okManualR &&
          errManualR.Contains("non-LTDC peripherals", StringComparison.Ordinal) &&
          !errManualR.Contains("USB 48 MHz", StringComparison.Ordinal),
        $"Non-USB manual PLL3R diagnostic mismatch: {errManualR}");

    bool okManualNoR = Stm32H7Pll3Solver.TrySolve(
        pllSourceHz: 25_000_000u,
        constraints: [pA, pB],
        solution: out _,
        error: out string errManualNoR,
        requireUsb48MHz: false,
        manualPll3M: 5u, manualPll3N: 144u, manualPll3R: 0u,
        requireUniformPll3R: true);
    Check(!okManualNoR &&
          errManualNoR.Contains("non-LTDC peripherals", StringComparison.Ordinal) &&
          !errManualNoR.Contains("USB 48 MHz", StringComparison.Ordinal),
        $"Non-USB manual PLL3 VCO3 diagnostic mismatch: {errManualNoR}");

    // USB-locked manual-mode uniform-R failure MUST still cite USB 48 MHz
    bool okUsbR = Stm32H7Pll3Solver.TrySolve(
        pllSourceHz: 25_000_000u,
        constraints: [pA, pB],
        solution: out _,
        error: out string errUsbR,
        requireUsb48MHz: true,
        manualPll3M: 5u, manualPll3N: 144u, manualPll3Q: 15u, manualPll3R: 14u,
        requireUniformPll3R: true);
    Check(!okUsbR && errUsbR.Contains("USB 48 MHz", StringComparison.Ordinal),
        $"USB-locked manual PLL3R diagnostic must cite USB 48 MHz: {errUsbR}");

    // Stm32H7ClockPlan: AdcSource=Pll3R with Pll3R > MaxApbHz (no I2C on PLL3R) must cite ADC, not I2C
    string adcOverMsg = string.Empty;
    try
    {
        new H743ClockPlan
        {
            HseCrystalHz = 25_000_000,
            SupplyMode = H743SupplyMode.LdoOnly,
            Pll1Source = Pll1ClockSource.HseCrystal,
            Pll1M = 5, Pll1N = 192, Pll1P = 2,
            Pll3M = 5, Pll3N = 120, Pll3R = 4, // 600 MHz / 4 = 150 MHz > 120 MHz MaxApbHz & > 100 MHz ADC ceiling
            AdcSource = AdcClockSource.Pll3R,
            SystemSource = SystemClockSource.Pll1P,
            CpuDivider = 1, AhbDivider = 2,
            Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
        }.Validate();
    }
    catch (InvalidDataException ex)
    {
        adcOverMsg = ex.Message;
    }
    Check(adcOverMsg.Contains("ADC kernel clock ceiling", StringComparison.Ordinal) &&
          !adcOverMsg.Contains("I2C kernel clock ceiling", StringComparison.Ordinal),
        $"AdcSource=Pll3R without I2C on PLL3R must cite ADC ceiling (not I2C), got: {adcOverMsg}");

    // I2C on PLL3R exceeding MaxApbHz MUST still cite I2C kernel clock ceiling
    string i2cOverMsg = string.Empty;
    try
    {
        new H743ClockPlan
        {
            HseCrystalHz = 25_000_000,
            SupplyMode = H743SupplyMode.LdoOnly,
            Pll1Source = Pll1ClockSource.HseCrystal,
            Pll1M = 5, Pll1N = 192, Pll1P = 2,
            Pll3M = 5, Pll3N = 120, Pll3R = 4, // 150 MHz > 120 MHz MaxApbHz
            I2c1235Source = I2c1235ClockSource.Pll3R,
            SystemSource = SystemClockSource.Pll1P,
            CpuDivider = 1, AhbDivider = 2,
            Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
        }.Validate();
    }
    catch (InvalidDataException ex)
    {
        i2cOverMsg = ex.Message;
    }
    Check(i2cOverMsg.Contains("I2C kernel clock ceiling", StringComparison.Ordinal),
        $"I2c1235Source=Pll3R exceeding MaxApbHz must cite I2C ceiling, got: {i2cOverMsg}");

    Console.WriteLine("PASS [17] H-13 Precision diagnostics in Stm32H7Pll3Solver & Stm32H7ClockPlan");
}

// ============================================================================
// 18. Unified 3-Layer PLL3 Contract, Non-USB Auto-Solve Diagnostics & TIM Closure
// ============================================================================
{
    // (a) Manual shared VCO3 (Pll3M != 0, Pll3N != 0, Pll3R == 0) validates cleanly
    var sharedVco3Clock = new H743ClockPlan
    {
        HseCrystalHz = 25_000_000,
        SupplyMode = H743SupplyMode.LdoOnly,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 5, Pll1N = 192, Pll1P = 2,
        Pll3M = 5, Pll3N = 144, Pll3P = 0, Pll3Q = 0, Pll3R = 0, // 720 MHz shared VCO3
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
    };
    sharedVco3Clock.Validate();
    Check(sharedVco3Clock.LtdcKerHz == 0u,
        $"Headless VCO3-only plan must report LtdcKerHz == 0, got {sharedVco3Clock.LtdcKerHz}.");

    // End-to-end headless mainboard (Pll3M=5, Pll3N=144, Pll3R=0) + derived LTDC panel
    var headlessProfile = HardwareProfile.From(
        new H743HeadlessVco3MainBoard(),
        [(new H743HeadlessVco3DerivedLtdcBoard(), "devicetree/derived/headless_ltdc.cs")]);
    var headlessTemp = Directory.CreateTempSubdirectory("h7v3-vco3-headless-");
    try
    {
        PlatformArtifacts.Write(headlessTemp.FullName, headlessProfile);
        string genDir = Path.Combine(headlessTemp.FullName, "generated", "typed");
        string fwC = File.ReadAllText(Path.Combine(genDir, "typed_firmware.c"));
        byte[] derivedDtb = File.ReadAllBytes(Path.Combine(genDir, "h743-headless-vco3-derived-ltdc.dtb"));
        Check(fwC.Contains(".pll3_m = 5u", StringComparison.OrdinalIgnoreCase) &&
              fwC.Contains(".pll3_n = 144u", StringComparison.OrdinalIgnoreCase) &&
              fwC.Contains(".pll3_r = 0u", StringComparison.OrdinalIgnoreCase),
            "Headless shared-VCO3 mainboard must emit pll3_m=5, pll3_n=144, pll3_r=0 in typed_firmware.c.");

        using var doc = JsonDocument.Parse(FdtDecoder.DecodeToJson(derivedDtb));
        var lcdHw = doc.RootElement.GetProperty("root").GetProperty("nodes")
            .GetProperty("devices").GetProperty("nodes")
            .GetProperty("lcd0").GetProperty("nodes")
            .GetProperty("hw-config").GetProperty("properties");
        uint solvedR = lcdHw.GetProperty("pll3r_div").GetProperty("value").GetUInt32();
        uint solvedPclk = lcdHw.GetProperty("pixel_clock_hz").GetProperty("value").GetUInt32();
        Check(solvedR == 80u && solvedPclk == 9_000_000u,
            $"Derived LTDC on 720 MHz shared VCO3 must solve R=80 (9 MHz), got R={solvedR} PCLK={solvedPclk}.");
    }
    finally
    {
        headlessTemp.Delete(recursive: true);
    }

    // (b) Malformed partial PLL3 dividers fail closed with OSCFG_CLOCK_CONFLICT
    foreach (var (label, badPll3) in new (string, H743ClockPlan)[]
    {
        ("Pll3M only", new H743ClockPlan
        {
            HseCrystalHz = 25_000_000, SupplyMode = H743SupplyMode.LdoOnly,
            Pll1Source = Pll1ClockSource.HseCrystal, Pll1M = 5, Pll1N = 192, Pll1P = 2,
            Pll3M = 5, Pll3N = 0,
            SystemSource = SystemClockSource.Pll1P, CpuDivider = 1, AhbDivider = 2,
            Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
        }),
        ("Pll3N only", new H743ClockPlan
        {
            HseCrystalHz = 25_000_000, SupplyMode = H743SupplyMode.LdoOnly,
            Pll1Source = Pll1ClockSource.HseCrystal, Pll1M = 5, Pll1N = 192, Pll1P = 2,
            Pll3M = 0, Pll3N = 144,
            SystemSource = SystemClockSource.Pll1P, CpuDivider = 1, AhbDivider = 2,
            Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
        }),
        ("Pll3P without M/N", new H743ClockPlan
        {
            HseCrystalHz = 25_000_000, SupplyMode = H743SupplyMode.LdoOnly,
            Pll1Source = Pll1ClockSource.HseCrystal, Pll1M = 5, Pll1N = 192, Pll1P = 2,
            Pll3P = 2,
            SystemSource = SystemClockSource.Pll1P, CpuDivider = 1, AhbDivider = 2,
            Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
        }),
        ("Pll3Q without M/N", new H743ClockPlan
        {
            HseCrystalHz = 25_000_000, SupplyMode = H743SupplyMode.LdoOnly,
            Pll1Source = Pll1ClockSource.HseCrystal, Pll1M = 5, Pll1N = 192, Pll1P = 2,
            Pll3Q = 8,
            SystemSource = SystemClockSource.Pll1P, CpuDivider = 1, AhbDivider = 2,
            Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
        }),
        ("Pll3R without M/N", new H743ClockPlan
        {
            HseCrystalHz = 25_000_000, SupplyMode = H743SupplyMode.LdoOnly,
            Pll1Source = Pll1ClockSource.HseCrystal, Pll1M = 5, Pll1N = 192, Pll1P = 2,
            Pll3R = 14,
            SystemSource = SystemClockSource.Pll1P, CpuDivider = 1, AhbDivider = 2,
            Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
        }),
    })
    {
        bool rejected = false;
        try
        {
            badPll3.Validate();
        }
        catch (InvalidDataException ex) when (ex.Message.Contains("OSCFG_CLOCK_CONFLICT", StringComparison.Ordinal))
        {
            rejected = true;
        }
        Check(rejected, $"Malformed partial PLL3 plan ({label}) must fail OSCFG_CLOCK_CONFLICT.");
    }

    // (c) Standalone Pll3P != 0 and Pll3Q != 0 (UsbSource=None) lock PLL3 just like runtime pll3r_has_shared_consumer()
    var divA = new Stm32H7PixelClockConstraint("DivPanelA", 48_000_000u, 51_200_000u, 54_000_000u);
    var divB = new Stm32H7PixelClockConstraint("DivPanelB", 8_000_000u, 9_000_000u, 11_000_000u);
    foreach (var (tag, pll3P, pll3Q, expectedToken) in new (string, uint, uint, string)[]
    {
        ("standalone Pll3P", 2u, 0u, "Pll3P != 0 (PLL3P)"),
        ("standalone Pll3Q", 0u, 15u, "Pll3Q != 0 (PLL3Q)"),
    })
    {
        var lockedPlan = new H743ClockPlan
        {
            HseCrystalHz = 25_000_000, SupplyMode = H743SupplyMode.LdoOnly,
            Pll1Source = Pll1ClockSource.HseCrystal, Pll1M = 5, Pll1N = 192, Pll1P = 2,
            Pll3M = 5, Pll3N = 144, Pll3P = pll3P, Pll3Q = pll3Q, Pll3R = 14,
            UsbSource = UsbClockSource.None,
            SystemSource = SystemClockSource.Pll1P, CpuDivider = 1, AhbDivider = 2,
            Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
        };
        lockedPlan.Validate();
        Check(!lockedPlan.TrySolvePll3ForPixelClocks([divA, divB], out _, out string lockErr) &&
              lockErr.Contains("OS_CONFIG_CONFLICT", StringComparison.Ordinal),
            $"{tag} must forbid divergent LTDC PLL3R dividers, got: {lockErr}");

        bool derivedRejected = false;
        string derivedErr = string.Empty;
        try
        {
            _ = HardwareProfile.From(
                new H743HeadlessVco3MainBoard(pll3P: pll3P, pll3Q: pll3Q),
                [(new H743HeadlessVco3DerivedLtdcBoard(pll3P: pll3P, pll3Q: pll3Q), "devicetree/derived/headless_locked.cs")]);
        }
        catch (InvalidDataException ex)
        {
            derivedErr = ex.Message;
            derivedRejected = derivedErr.Contains(expectedToken, StringComparison.Ordinal) &&
                              derivedErr.Contains("OS_CONFIG_CONFLICT", StringComparison.Ordinal);
        }
        Check(derivedRejected,
            $"Headless mainboard with {tag} + Pll3R=0 must reject derived LTDC citing '{expectedToken}', got: {derivedErr}");
    }

    // (d) Stm32H7Pll3Solver.TrySolve auto-solve non-USB uniform-R failure cites non-LTDC peripherals (never USB/Hsi48)
    bool okAutoNonUsb = Stm32H7Pll3Solver.TrySolve(
        pllSourceHz: 25_000_000u,
        constraints: [divA, divB],
        solution: out _,
        error: out string errAutoNonUsb,
        requireUsb48MHz: false,
        requireUniformPll3R: true);
    Check(!okAutoNonUsb &&
          errAutoNonUsb.Contains("while PLL3 is shared with non-LTDC peripherals", StringComparison.Ordinal) &&
          errAutoNonUsb.Contains("Move shared peripherals off PLL3", StringComparison.Ordinal) &&
          !errAutoNonUsb.Contains("Hsi48", StringComparison.Ordinal) &&
          !errAutoNonUsb.Contains("USB", StringComparison.Ordinal),
        $"Auto-solve non-USB uniform-R diagnostic mismatch: {errAutoNonUsb}");

    // (e) Pwm.Support(), AdcStream.Support(), and Dac.Support(withDma: true) require STM32H7_TIM;
    //     Dac.Support(withDma: false) links standalone without STM32H7_TIM.
    Check((Pwm.Support().ExtraConfigSymbols ?? []).Contains("STM32H7_TIM", StringComparer.Ordinal),
        "Pwm.Support() must require STM32H7_TIM.");
    Check((AdcStream.Support().ExtraConfigSymbols ?? []).Contains("STM32H7_TIM", StringComparer.Ordinal) &&
          (AdcStream.Support().ExtraConfigSymbols ?? []).Contains("OS_DMA", StringComparer.Ordinal),
        "AdcStream.Support() must require both OS_DMA and STM32H7_TIM.");
    Check((Dac.Support(withDma: true).ExtraConfigSymbols ?? []).Contains("STM32H7_TIM", StringComparer.Ordinal) &&
          (Dac.Support(withDma: true).ExtraConfigSymbols ?? []).Contains("OS_DMA", StringComparer.Ordinal),
        "Dac.Support(withDma: true) must require both OS_DMA and STM32H7_TIM.");
    Check(!(Dac.Support(withDma: false).ExtraConfigSymbols ?? []).Contains("STM32H7_TIM", StringComparer.Ordinal),
        "Dac.Support(withDma: false) must NOT pull STM32H7_TIM.");

    Console.WriteLine("PASS [18] Unified 3-layer PLL3 contract, non-USB auto-solve diagnostics & TIM Support closure");
}

// ============================================================================
// 19. D2/D3/D4 Seam Closure:
//     - D3: Manual PLL3 (M=5, N=144, R=14) without shared consumer allows divergent
//           derived PLL3R; WITH shared consumer (UsbSource=Pll3Q or Pll3P!=0) rejects!
//     - D2: Headless AlsoSupport = [Ltdc.Support()] requires explicit VCO3, and
//           requires Pll3R != 0 when a shared PLL3 consumer is present.
//     - D4: Eth IStm32H7ClockConsumer (derived validation + AlsoSupport HCLK >= 20 MHz)
//           + reflection self-check covering EVERY concrete IStm32H7ClockConsumer!
// ============================================================================
{
    // 19a. D3 Positive: manual (Pll3M=5, Pll3N=144, Pll3R=14) with NO shared consumer + derived 9 MHz panel (R=80)
    {
        var d3OkProfile = HardwareProfile.From(
            new H743ManualPll3RMainBoard(pll3R: 14u, usbSource: UsbClockSource.None, pll3P: 0u, pll3Q: 0u),
            [(new H743ManualPll3RDerived480Board(pll3R: 14u, usbSource: UsbClockSource.None, pll3P: 0u, pll3Q: 0u),
              "devicetree/derived/d3_manual_r_ok.cs")]);
        var tmp = Directory.CreateTempSubdirectory("h7v3-d3-manual-r-");
        try
        {
            PlatformArtifacts.Write(tmp.FullName, d3OkProfile);
            string genDir = Path.Combine(tmp.FullName, "generated", "typed");
            using var mainDoc = JsonDocument.Parse(FdtDecoder.DecodeToJson(File.ReadAllBytes(Path.Combine(genDir, "board.dtb"))));
            using var derivedDoc = JsonDocument.Parse(FdtDecoder.DecodeToJson(File.ReadAllBytes(Path.Combine(genDir, "h743-manual-pll3r-derived480.dtb"))));

            uint mainR = mainDoc.RootElement.GetProperty("root").GetProperty("nodes")
                .GetProperty("devices").GetProperty("nodes").GetProperty("lcd0").GetProperty("nodes")
                .GetProperty("hw-config").GetProperty("properties").GetProperty("pll3r_div").GetProperty("value").GetUInt32();
            uint derivedR = derivedDoc.RootElement.GetProperty("root").GetProperty("nodes")
                .GetProperty("devices").GetProperty("nodes").GetProperty("lcd0").GetProperty("nodes")
                .GetProperty("hw-config").GetProperty("properties").GetProperty("pll3r_div").GetProperty("value").GetUInt32();
            Check(mainR == 14u && derivedR == 80u,
                $"D3 positive manual PLL3R without shared consumer must solve main R=14 and derived R=80, got main={mainR}, derived={derivedR}.");
        }
        finally
        {
            tmp.Delete(recursive: true);
        }
    }

    // 19b. D3 Negative: same manual VCO3 WITH shared consumer (UsbSource=Pll3Q or Pll3P!=0) + derived different R rejects!
    foreach (var (label, usbSrc, pll3P, pll3Q) in new (string, UsbClockSource, uint, uint)[]
    {
        ("UsbSource=Pll3Q", UsbClockSource.Pll3Q, 0u, 15u),
        ("Pll3P=2",         UsbClockSource.None,  2u, 0u),
    })
    {
        bool rejected = false;
        try
        {
            _ = HardwareProfile.From(
                new H743ManualPll3RMainBoard(pll3R: 14u, usbSource: usbSrc, pll3P: pll3P, pll3Q: pll3Q),
                [(new H743ManualPll3RDerived480Board(pll3R: 14u, usbSource: usbSrc, pll3P: pll3P, pll3Q: pll3Q),
                  "devicetree/derived/d3_manual_r_locked.cs")]);
        }
        catch (InvalidDataException ex) when (ex.Message.Contains("OSCFG_CLOCK_CONFLICT", StringComparison.Ordinal))
        {
            rejected = true;
        }
        Check(rejected, $"D3 negative manual PLL3R with shared consumer ({label}) + divergent derived panel must fail OSCFG_CLOCK_CONFLICT.");
    }

    // 19c. D2: Headless AlsoSupport = [Ltdc.Support()]
    {
        // Fail without explicit VCO3
        bool noVcoRejected = false;
        try
        {
            _ = HardwareProfile.From(new H743HeadlessLtdcSupportBoard(pll3M: 0u, pll3N: 0u, pll3P: 0u, pll3Q: 0u, pll3R: 0u, usbSource: UsbClockSource.None));
        }
        catch (InvalidDataException ex) when (ex.Message.Contains("OSCFG_CLOCK_CONFLICT", StringComparison.Ordinal))
        {
            noVcoRejected = true;
        }
        Check(noVcoRejected, "D2 headless AlsoSupport=[Ltdc.Support()] without explicit Pll3M/Pll3N must fail OSCFG_CLOCK_CONFLICT.");

        // Fail with shared consumer (Pll3P != 0 or UsbSource=Pll3Q) and Pll3R == 0
        foreach (var (tag, p3p, p3q, usbSrc) in new (string, uint, uint, UsbClockSource)[]
        {
            ("Pll3P=2, Pll3R=0",           2u, 0u,  UsbClockSource.None),
            ("UsbSource=Pll3Q, Pll3R=0",   0u, 15u, UsbClockSource.Pll3Q),
        })
        {
            bool sharedZeroRRejected = false;
            try
            {
                _ = HardwareProfile.From(new H743HeadlessLtdcSupportBoard(pll3M: 5u, pll3N: 144u, pll3P: p3p, pll3Q: p3q, pll3R: 0u, usbSource: usbSrc));
            }
            catch (InvalidDataException ex) when (ex.Message.Contains("OSCFG_CLOCK_CONFLICT", StringComparison.Ordinal))
            {
                sharedZeroRRejected = true;
            }
            Check(sharedZeroRRejected, $"D2 headless AlsoSupport=[Ltdc.Support()] with {tag} must fail OSCFG_CLOCK_CONFLICT.");
        }

        // Pass with explicit VCO3 (no shared consumer, Pll3R=0) and with shared consumer + explicit Pll3R != 0
        _ = HardwareProfile.From(new H743HeadlessLtdcSupportBoard(pll3M: 5u, pll3N: 144u, pll3P: 0u, pll3Q: 0u, pll3R: 0u, usbSource: UsbClockSource.None));
        _ = HardwareProfile.From(new H743HeadlessLtdcSupportBoard(pll3M: 5u, pll3N: 144u, pll3P: 0u, pll3Q: 15u, pll3R: 14u, usbSource: UsbClockSource.Pll3Q));
    }

    // 19d. D4: Headless AlsoSupport = [Eth.Support()] + derived-board Eth clock validation
    {
        // Fail when HclkHz < 20 MHz (64 MHz HSI / 4 = 16 MHz HCLK)
        bool lowHclkSupportRejected = false;
        try
        {
            _ = HardwareProfile.From(new H723HeadlessEthSupportBoard(cpuDivider: 4u));
        }
        catch (InvalidDataException ex) when (ex.Message.Contains("OSCFG_CLOCK_CONFLICT", StringComparison.Ordinal))
        {
            lowHclkSupportRejected = true;
        }
        Check(lowHclkSupportRejected, "D4 headless AlsoSupport=[Eth.Support()] with HCLK=16 MHz (< 20 MHz) must fail OSCFG_CLOCK_CONFLICT.");

        // Pass when HclkHz >= 20 MHz (64 MHz HSI / 2 = 32 MHz HCLK)
        _ = HardwareProfile.From(new H723HeadlessEthSupportBoard(cpuDivider: 2u));

        // Derived-board Eth clock validation against low-HCLK mainboard clock (via public PartSelection.ValidateDerivedDevices & HardwareProfile)
        var lowHclkPlan = new H723ClockPlan
        {
            HseCrystalHz = 8_000_000,
            Pll1Source = Pll1ClockSource.Hsi,
            Pll1M = 4, Pll1N = 32, Pll1P = 2,
            SystemSource = SystemClockSource.Hsi,
            CpuDivider = 4, AhbDivider = 1,
            Apb1Divider = 1, Apb2Divider = 1, Apb3Divider = 1, Apb4Divider = 1,
        };
        lowHclkPlan.Validate();
        var derivedEth = new Eth("eth_derived", h723.ETH)
        {
            Mdc = h723.PC1, Mdio = h723.PA2, RefClk = h723.PA1, CrsDv = h723.PA7,
            Rxd0 = h723.PC4, Rxd1 = h723.PC5, TxEn = h723.PB11, Txd0 = h723.PG13, Txd1 = h723.PG14,
            Rmii = true,
        }.Bind(h723, h723Clock);
        var lowCtx = new ValidationContext();
        ((IStm32H7ClockConsumer)derivedEth).ValidateAgainstClockPlan(lowHclkPlan, lowCtx);
        Check(lowCtx.HasErrors && lowCtx.Diagnostics.Any(d => d.Category == "OSCFG_CLOCK_CONFLICT"),
            "D4 derived-board Eth validated against 16 MHz HCLK mainboard must fail OSCFG_CLOCK_CONFLICT.");

        var okCtx = new ValidationContext();
        ((IStm32H7ClockConsumer)derivedEth).ValidateAgainstClockPlan(h723Clock, okCtx);
        Check(!okCtx.HasErrors, "D4 derived-board Eth validated against 275 MHz HCLK mainboard must pass: " + string.Join("; ", okCtx.Diagnostics));

        // End-to-end derived board adding Eth against >= 20 MHz HCLK mainboard succeeds
        _ = HardwareProfile.From(
            new H723HeadlessEthSupportBoard(cpuDivider: 2u),
            [(new H723HeadlessEthDerivedBoard(cpuDivider: 2u), "devicetree/derived/d4_eth_derived.cs")]);

        // End-to-end derived board adding Eth against < 20 MHz HCLK mainboard fails OSCFG_CLOCK_CONFLICT
        bool derivedLowHclkRejected = false;
        try
        {
            _ = HardwareProfile.From(
                new H723HeadlessEthSupportBoard(cpuDivider: 4u),
                [(new H723HeadlessEthDerivedBoard(cpuDivider: 4u), "devicetree/derived/d4_eth_derived_low.cs")]);
        }
        catch (InvalidDataException ex) when (ex.Message.Contains("OSCFG_CLOCK_CONFLICT", StringComparison.Ordinal))
        {
            derivedLowHclkRejected = true;
        }
        Check(derivedLowHclkRejected, "D4 end-to-end derived Eth on 16 MHz HCLK mainboard must fail OSCFG_CLOCK_CONFLICT.");
    }

    // 19e. D4 Reflection self-check: EVERY concrete IStm32H7ClockConsumer driver type in Stm32H7Host
    //      must be registered in Stm32H7AlsoSupportClockRegistry.Validators.
    {
        var hostAsm = typeof(IStm32H7ClockConsumer).Assembly;
        var registryType = hostAsm.GetType("ST.STM32.STM32H7.Host.Stm32H7AlsoSupportClockRegistry");
        Check(registryType is not null, "Stm32H7AlsoSupportClockRegistry type must exist in Stm32H7Host.");
        var validatorsField = registryType!.GetField(
            "Validators",
            System.Reflection.BindingFlags.Static | System.Reflection.BindingFlags.NonPublic);
        Check(validatorsField is not null, "Stm32H7AlsoSupportClockRegistry.Validators field must exist.");
        var validators = validatorsField!.GetValue(null) as IReadOnlyDictionary<string, Action<Stm32H7FirmwareClockContext, SourceRef, ValidationContext>>;
        Check(validators is not null, "Stm32H7AlsoSupportClockRegistry.Validators must be a non-null dictionary.");

        var concreteConsumers = hostAsm.GetTypes()
            .Where(t => t is { IsAbstract: false, IsInterface: false } &&
                        typeof(IStm32H7ClockConsumer).IsAssignableFrom(t))
            .OrderBy(t => t.FullName, StringComparer.Ordinal)
            .ToArray();
        Check(concreteConsumers.Length >= 15, $"Expected >= 15 concrete IStm32H7ClockConsumer types, found {concreteConsumers.Length}.");

        foreach (var consumerType in concreteConsumers)
        {
            var driverRefProp = consumerType.GetProperty(
                "DriverRef",
                System.Reflection.BindingFlags.Public |
                System.Reflection.BindingFlags.Static |
                System.Reflection.BindingFlags.FlattenHierarchy);
            Check(driverRefProp is not null, $"Concrete IStm32H7ClockConsumer '{consumerType.Name}' must expose static DriverRef.");
            var driverRef = driverRefProp!.GetValue(null) as DriverRef;
            Check(driverRef is not null && !string.IsNullOrWhiteSpace(driverRef.ConfigSymbol),
                $"Concrete IStm32H7ClockConsumer '{consumerType.Name}' has null/empty DriverRef.ConfigSymbol.");
            Check(validators!.ContainsKey(driverRef!.ConfigSymbol),
                $"Concrete IStm32H7ClockConsumer '{consumerType.Name}' ({driverRef.ConfigSymbol}) is missing from Stm32H7AlsoSupportClockRegistry.Validators.");
        }
    }

    Console.WriteLine("PASS [19] D2/D3/D4 Seam Closure (PLL3 uniform-R, headless LTDC/ETH AlsoSupport, derived ETH & full registry reflection)");
}

Console.WriteLine("H7V3HostChecks: ALL 19 CHECK GROUPS PASSED");

sealed class SyntheticBoundaryClockPlan : Stm32H7ClockPlan
{
    private readonly Stm32H7LineProfile profile;
    private readonly uint spiKerHz;
    private readonly uint adcKerHz;
    private readonly uint sdmmcKerHz;

    public SyntheticBoundaryClockPlan(
        Stm32H7LineProfile profile,
        uint spiKerHz = 64_000_000u,
        uint adcKerHz = 64_000_000u,
        uint sdmmcKerHz = 200_000_000u)
    {
        this.profile = profile;
        this.spiKerHz = spiKerHz;
        this.adcKerHz = adcKerHz;
        this.sdmmcKerHz = sdmmcKerHz;
        AdcSource = AdcClockSource.Clkp;
    }

    public override Stm32H7LineProfile LineProfile => profile;

    public override uint SpiKernelHz(SPIPeripheral instance) => spiKerHz;

    public override uint AdcKernelHz(ADCPeripheral instance) => adcKerHz;

    public override uint SdmmcKernelHz(SDMMCPeripheral instance) => sdmmcKerHz;
}

sealed class H743UnsupportedOspiSupportBoard : BoardDefinition
{
    private static readonly PartSelection H743 = STM32H743XIH6.Chip;

    public override string Name => "h743-ospi-unsupported-check";
    public override IChip Chip => H743;

    public override IClockPlan Clock { get; } = new H743ClockPlan
    {
        HseCrystalHz = 25_000_000,
        SupplyMode = H743SupplyMode.LdoOnly,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 5, Pll1N = 192, Pll1P = 2,
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
    };

    public override IEnumerable<IDeviceNode> Devices =>
    [
        new Uart("uart0", H743.USART1) { Tx = H743.PA9, Rx = H743.PA10 }
    ];

    public override Aliases Aliases => [Alias.Required("console", "uart0")];
    public override Chosen Chosen => new() { Console = "uart0" };

    public override FirmwareDecl Firmware => new()
    {
        Dtb = DtbPartition.Flash(address: 0x081E0000, size: 16 * 1024),
        AlsoSupport = [OspiFlash.Support()],
    };
}

sealed class H723UnsupportedJpegSupportBoard : BoardDefinition
{
    private static readonly PartSelection H723 = STM32H723ZGT6.Chip;

    public override string Name => "h723-jpeg-unsupported-check";
    public override IChip Chip => H723;

    public override IClockPlan Clock { get; } = new H723ClockPlan
    {
        HseCrystalHz = 8_000_000,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 4, Pll1N = 275, Pll1P = 1,
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
    };

    public override IEnumerable<IDeviceNode> Devices =>
    [
        new Uart("uart0", H723.USART1) { Tx = H723.PA9, Rx = H723.PA10 }
    ];

    public override Aliases Aliases => [Alias.Required("console", "uart0")];
    public override Chosen Chosen => new() { Console = "uart0" };

    public override FirmwareDecl Firmware => new()
    {
        Dtb = DtbPartition.Flash(address: 0x080E0000, size: 16 * 1024),
        AlsoSupport = [Jpeg.Support()],
    };
}

sealed class H723LpuartBoard(UartClockSource? lpuartSrc) : BoardDefinition
{
    private static readonly PartSelection H723 = STM32H723ZGT6.Chip;

    public override string Name => "h723-lpuart-v3-check";
    public override IChip Chip => H723;

    public override IClockPlan Clock { get; } = new H723ClockPlan
    {
        HseCrystalHz = 8_000_000,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 4, Pll1N = 275, Pll1P = 1,
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
        Lpuart1Source = lpuartSrc,
    };

    public override IEnumerable<IDeviceNode> Devices =>
    [
        new Uart("lpuart0", H723.LPUART1)
        {
            Tx = H723.PA9,
            Rx = H723.PA10,
            TxIo = Io.Dma(H723.BDMA.Channel0),
            RxIo = Io.Irq,
            KernelSource = lpuartSrc,
            Line = UartFamily.Line(115200),
            RxMode = UartRx.Raw(ringBytes: 256),
        }
    ];

    public override Aliases Aliases => [Alias.Required("console", "lpuart0")];
    public override Chosen Chosen => new() { Console = "lpuart0" };

    public override FirmwareDecl Firmware => new()
    {
        Dtb = DtbPartition.Flash(address: 0x080E0000, size: 16 * 1024),
    };
}

sealed class H743ExternalAdcBoard : BoardDefinition
{
    private static readonly PartSelection H743 = STM32H743XIH6.Chip;

    public override string Name => "h743-external-adc-check";
    public override IChip Chip => H743;

    public override IClockPlan Clock { get; } = new H743ClockPlan
    {
        HseCrystalHz = 25_000_000,
        SupplyMode = H743SupplyMode.LdoOnly,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 5, Pll1N = 192, Pll1P = 2,
        Pll2M = 5, Pll2N = 80, Pll2P = 4, // 100 MHz ADC kernel -> 50 MHz f_ADC
        AdcSource = AdcClockSource.Pll2P,
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
    };

    public override IEnumerable<IDeviceNode> Devices
    {
        get
        {
            var tim6 = Tim.Trigger("tim6_adc", H743.TIM6, 20_000u);
            var adc1 = new Adc("adc1", H743.ADC1)
            {
                Resolution = AdcResolution.Bits16,
                Channels =
                [
                    new AdcChannel("adc1_se", [AdcChannelSpec.SingleEnded(H743.PA6)]),
                    new AdcChannel("adc1_diff", [
                        AdcChannelSpec.Differential(H743.PA1_C, H743.PA0_C),
                        AdcChannelSpec.Differential(H743.PF11, H743.PF12),
                    ]),
                ],
            };
            var adc3 = new Adc("adc3", H743.ADC3)
            {
                Resolution = AdcResolution.Bits16,
                Channels =
                [
                    new AdcChannel("adc3_bga", [
                        AdcChannelSpec.SingleEnded(H743.PH2),
                        AdcChannelSpec.SingleEnded(H743.PC2_C),
                    ]),
                ],
            };
            var adc2Stream = new AdcStream("adc2_stream", H743.ADC2)
            {
                Resolution = AdcResolution.Bits16,
                Trigger = AdcTrigger.TimTrgo(tim6),
                Dma = H743.DMA1.Stream0,
                RingFrames = 64u,
                Channels =
                [
                    AdcChannelSpec.SingleEnded(H743.PC0),
                    AdcChannelSpec.SingleEnded(H743.PC4),
                ],
            };
            return [tim6, adc1, adc3, adc2Stream];
        }
    }

    public override Aliases Aliases =>
    [
        Alias.Required("adc_se", "adc1_se"),
        Alias.Required("adc_diff", "adc1_diff"),
        Alias.Required("adc_bga", "adc3_bga"),
        Alias.Required("adc_stream", "adc2_stream"),
    ];

    public override FirmwareDecl Firmware => new()
    {
        Dtb = DtbPartition.Flash(address: 0x081E0000, size: 16 * 1024),
    };
}

sealed class H723LtdcBoard : BoardDefinition
{
    private static readonly PartSelection H723 = STM32H723ZGT6.Chip;

    public static readonly LtdcPins H723Rgb565Pins = new()
    {
        // Exercises both promoted CommonSignals and H723-only LTDC deltas (PC0 G2 AF11, PB5 B5 AF3, PA15 B6 AF14).
        Red   = [H723.PB0, H723.PA5, H723.PA9, H723.PB1, H723.PG6],
        Green = [H723.PC0, H723.PG10, H723.PB10, H723.PB11, H723.PC7, H723.PD3],
        Blue  = [H723.PG11, H723.PG12, H723.PB5, H723.PA15, H723.PB9],
        Pclk  = H723.PG7,
        Hsync = H723.PC6,
        Vsync = H723.PA4,
        Den   = H723.PF10,
    };

    private static readonly RgbPanel H723Panel480x272 = new(
        Name: "H723Panel480x272",
        Width: 480, Height: 272,
        Hsw: 41, Hbp: 2, Hfp: 2,
        Vsh: 10, Vbp: 2, Vfp: 2,
        PclkMinHz: 5_000_000u, PclkTypHz: 9_000_000u, PclkMaxHz: 12_000_000u,
        DefaultFormat: DisplayPixelFormat.Rgb565,
        HsyncPolarity: DisplaySignalPolarity.ActiveLow,
        VsyncPolarity: DisplaySignalPolarity.ActiveLow,
        DePolarity: DisplaySignalPolarity.ActiveLow,
        PixelClockEdge: DisplayPixelClockEdge.SampleRising,
        ResetPulseMs: 10, ResetSettleMs: 120, PowerOnBlankFrames: 2);

    public override string Name => "h723-ltdc-check";
    public override IChip Chip => H723;

    public override IClockPlan Clock { get; } = new H723ClockPlan
    {
        HseCrystalHz = 8_000_000,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 4, Pll1N = 275, Pll1P = 1,
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
    };

    public override IEnumerable<IDeviceNode> Devices =>
    [
        new Ltdc("lcd0", H723.LTDC)
        {
            Panel = H723Panel480x272,
            Pins = H723Rgb565Pins,
        }
    ];

    public override Aliases Aliases => [Alias.Required("display", "lcd0")];

    public override FirmwareDecl Firmware => new()
    {
        Dtb = DtbPartition.Flash(address: 0x080E0000, size: 16 * 1024),
    };
}

class H743HeadlessVco3MainBoard(uint pll3P = 0u, uint pll3Q = 0u) : BoardDefinition
{
    protected static readonly PartSelection H743 = STM32H743XIH6.Chip;

    public override string Name => "h743-headless-vco3-main";
    public override IChip Chip => H743;

    public override IClockPlan Clock { get; } = new H743ClockPlan
    {
        HseCrystalHz = 25_000_000,
        SupplyMode = H743SupplyMode.LdoOnly,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 5, Pll1N = 192, Pll1P = 2,
        Pll3M = 5, Pll3N = 144, Pll3P = pll3P, Pll3Q = pll3Q, Pll3R = 0, // 720 MHz shared VCO3, DIVR3EN=0
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
    };

    public override IEnumerable<IDeviceNode> Devices =>
    [
        new Uart("uart0", H743.USART1) { Tx = H743.PA9, Rx = H743.PA10 }
    ];

    public override Aliases Aliases => [Alias.Required("console", "uart0")];
    public override Chosen Chosen => new() { Console = "uart0" };

    public override FirmwareDecl Firmware => new()
    {
        Dtb = DtbPartition.Flash(address: 0x081E0000, size: 16 * 1024),
        AlsoSupport = [Ltdc.Support()],
        OptionalAliases = [("display", DisplayFamily.Ref)],
    };
}

sealed class H743HeadlessVco3DerivedLtdcBoard(uint pll3P = 0u, uint pll3Q = 0u)
    : H743HeadlessVco3MainBoard(pll3P, pll3Q)
{
    private static readonly RgbPanel Panel480 = new(
        Name: "Derived480x272",
        Width: 480, Height: 272,
        Hsw: 41, Hbp: 2, Hfp: 2,
        Vsh: 10, Vbp: 2, Vfp: 2,
        PclkMinHz: 5_000_000u, PclkTypHz: 9_000_000u, PclkMaxHz: 12_000_000u,
        DefaultFormat: DisplayPixelFormat.Rgb565,
        HsyncPolarity: DisplaySignalPolarity.ActiveLow,
        VsyncPolarity: DisplaySignalPolarity.ActiveLow,
        DePolarity: DisplaySignalPolarity.ActiveLow,
        PixelClockEdge: DisplayPixelClockEdge.SampleRising,
        ResetPulseMs: 10, ResetSettleMs: 120, PowerOnBlankFrames: 1);

    private static readonly LtdcPins Rgb565Pins = new()
    {
        Red   = [H743.PH9, H743.PH10, H743.PH11, H743.PH12, H743.PG6],
        Green = [H743.PH13, H743.PH14, H743.PH15, H743.PI0, H743.PI1, H743.PI2],
        Blue  = [H743.PG11, H743.PG12, H743.PI5, H743.PI6, H743.PI7],
        Pclk  = H743.PG7,
        Hsync = H743.PI10,
        Vsync = H743.PI9,
        Den   = H743.PF10,
    };

    public override string Name => "h743-headless-vco3-derived-ltdc";

    public override IEnumerable<IDeviceNode> Devices =>
    [
        .. base.Devices,
        new Ltdc("lcd0", H743.LTDC)
        {
            Panel = Panel480,
            Pins = Rgb565Pins,
        }
    ];

    public override Aliases Aliases =>
    [
        Alias.Bind("console", "uart0"),
        Alias.Bind("display", "lcd0")
    ];
}

class H743ManualPll3RMainBoard(uint pll3R, UsbClockSource usbSource, uint pll3P, uint pll3Q) : BoardDefinition
{
    protected static readonly PartSelection H743 = STM32H743XIH6.Chip;

    protected static readonly LtdcPins Rgb565Pins = new()
    {
        Red   = [H743.PH9, H743.PH10, H743.PH11, H743.PH12, H743.PG6],
        Green = [H743.PH13, H743.PH14, H743.PH15, H743.PI0, H743.PI1, H743.PI2],
        Blue  = [H743.PG11, H743.PG12, H743.PI5, H743.PI6, H743.PI7],
        Pclk  = H743.PG7,
        Hsync = H743.PI10,
        Vsync = H743.PI9,
        Den   = H743.PF10,
    };

    private static readonly RgbPanel Panel1024 = new(
        Name: "Manual1024x600",
        Width: 1024, Height: 600,
        Hsw: 20, Hbp: 140, Hfp: 160,
        Vsh: 3, Vbp: 20, Vfp: 12,
        PclkMinHz: 40_800_000u, PclkTypHz: 51_200_000u, PclkMaxHz: 67_200_000u,
        DefaultFormat: DisplayPixelFormat.Rgb565,
        HsyncPolarity: DisplaySignalPolarity.ActiveLow,
        VsyncPolarity: DisplaySignalPolarity.ActiveLow,
        DePolarity: DisplaySignalPolarity.ActiveLow,
        PixelClockEdge: DisplayPixelClockEdge.SampleRising,
        ResetPulseMs: 10, ResetSettleMs: 120, PowerOnBlankFrames: 1);

    public override string Name => "h743-manual-pll3r-main";
    public override IChip Chip => H743;

    public override IClockPlan Clock { get; } = new H743ClockPlan
    {
        HseCrystalHz = 25_000_000,
        SupplyMode = H743SupplyMode.LdoOnly,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 5, Pll1N = 192, Pll1P = 2,
        Pll3M = 5, Pll3N = 144, Pll3P = pll3P, Pll3Q = pll3Q, Pll3R = pll3R, // 720 MHz VCO3
        UsbSource = usbSource,
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
    };

    public override IEnumerable<IDeviceNode> Devices =>
    [
        new Uart("uart0", H743.USART1) { Tx = H743.PA9, Rx = H743.PA10 },
        new Ltdc("lcd0", H743.LTDC) { Panel = Panel1024, Pins = Rgb565Pins }
    ];

    public override Aliases Aliases =>
    [
        Alias.Required("console", "uart0"),
        Alias.Required("display", "lcd0")
    ];
    public override Chosen Chosen => new() { Console = "uart0" };

    public override FirmwareDecl Firmware => new()
    {
        Dtb = DtbPartition.Flash(address: 0x081E0000, size: 16 * 1024),
    };
}

sealed class H743ManualPll3RDerived480Board(uint pll3R, UsbClockSource usbSource, uint pll3P, uint pll3Q)
    : H743ManualPll3RMainBoard(pll3R, usbSource, pll3P, pll3Q)
{
    private static readonly RgbPanel Panel480 = new(
        Name: "ManualDerived480x272",
        Width: 480, Height: 272,
        Hsw: 41, Hbp: 2, Hfp: 2,
        Vsh: 10, Vbp: 2, Vfp: 2,
        PclkMinHz: 5_000_000u, PclkTypHz: 9_000_000u, PclkMaxHz: 12_000_000u,
        DefaultFormat: DisplayPixelFormat.Rgb565,
        HsyncPolarity: DisplaySignalPolarity.ActiveLow,
        VsyncPolarity: DisplaySignalPolarity.ActiveLow,
        DePolarity: DisplaySignalPolarity.ActiveLow,
        PixelClockEdge: DisplayPixelClockEdge.SampleRising,
        ResetPulseMs: 10, ResetSettleMs: 120, PowerOnBlankFrames: 1);

    public override string Name => "h743-manual-pll3r-derived480";

    public override IEnumerable<IDeviceNode> Devices =>
    [
        new Uart("uart0", H743.USART1) { Tx = H743.PA9, Rx = H743.PA10 },
        new Ltdc("lcd0", H743.LTDC) { Panel = Panel480, Pins = Rgb565Pins }
    ];

    public override Aliases Aliases =>
    [
        Alias.Bind("console", "uart0"),
        Alias.Bind("display", "lcd0")
    ];
}

sealed class H743HeadlessLtdcSupportBoard(
    uint pll3M, uint pll3N, uint pll3P, uint pll3Q, uint pll3R, UsbClockSource usbSource) : BoardDefinition
{
    private static readonly PartSelection H743 = STM32H743XIH6.Chip;

    public override string Name => "h743-headless-ltdc-support";
    public override IChip Chip => H743;

    public override IClockPlan Clock { get; } = new H743ClockPlan
    {
        HseCrystalHz = 25_000_000,
        SupplyMode = H743SupplyMode.LdoOnly,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 5, Pll1N = 192, Pll1P = 2,
        Pll3M = pll3M, Pll3N = pll3N, Pll3P = pll3P, Pll3Q = pll3Q, Pll3R = pll3R,
        UsbSource = usbSource,
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
    };

    public override IEnumerable<IDeviceNode> Devices =>
    [
        new Uart("uart0", H743.USART1) { Tx = H743.PA9, Rx = H743.PA10 }
    ];

    public override Aliases Aliases => [Alias.Required("console", "uart0")];
    public override Chosen Chosen => new() { Console = "uart0" };

    public override FirmwareDecl Firmware => new()
    {
        Dtb = DtbPartition.Flash(address: 0x081E0000, size: 16 * 1024),
        AlsoSupport = [Ltdc.Support()],
    };
}

class H723HeadlessEthSupportBoard(uint cpuDivider) : BoardDefinition
{
    protected static readonly PartSelection H723 = STM32H723ZGT6.Chip;

    public override string Name => "h723-headless-eth-support";
    public override IChip Chip => H723;

    public override IClockPlan Clock { get; } = new H723ClockPlan
    {
        HseCrystalHz = 8_000_000,
        Pll1Source = Pll1ClockSource.Hsi,
        Pll1M = 4, Pll1N = 32, Pll1P = 2,
        SystemSource = SystemClockSource.Hsi,
        CpuDivider = cpuDivider,
        AhbDivider = 1,
        Apb1Divider = 1, Apb2Divider = 1, Apb3Divider = 1, Apb4Divider = 1,
    };

    public override IEnumerable<IDeviceNode> Devices =>
    [
        new Uart("uart0", H723.USART1) { Tx = H723.PA9, Rx = H723.PA10 }
    ];

    public override Aliases Aliases => [Alias.Required("console", "uart0")];
    public override Chosen Chosen => new() { Console = "uart0" };

    public override FirmwareDecl Firmware => new()
    {
        Dtb = DtbPartition.Flash(address: 0x080E0000, size: 16 * 1024),
        AlsoSupport = [Eth.Support()],
        OptionalAliases = [("eth", EthFamily.Ref)],
    };
}

sealed class H723HeadlessEthDerivedBoard(uint cpuDivider) : H723HeadlessEthSupportBoard(cpuDivider)
{
    public override string Name => "h723-headless-eth-derived";

    public override IEnumerable<IDeviceNode> Devices =>
    [
        .. base.Devices,
        new Eth("eth0", H723.ETH)
        {
            Mdc = H723.PC1, Mdio = H723.PA2, RefClk = H723.PA1, CrsDv = H723.PA7,
            Rxd0 = H723.PC4, Rxd1 = H723.PC5, TxEn = H723.PB11, Txd0 = H723.PG13, Txd1 = H723.PG14,
            Rmii = true,
        }
    ];

    public override Aliases Aliases =>
    [
        Alias.Bind("console", "uart0"),
        Alias.Bind("eth", "eth0"),
    ];
}
