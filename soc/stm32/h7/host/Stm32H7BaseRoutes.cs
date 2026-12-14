namespace ST.STM32.STM32H7;

internal readonly record struct UartRoute(
    uint Id, uint RegisterBase, int Irq, int? Rx, int? Tx, UartClockMuxGroup ClockMuxGroup,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal,
    string PeriphClkMacro, ulong PeriphClkVal,
    bool UsesBdma = false);

internal readonly record struct SpiRoute(
    uint Id, uint RegisterBase, int Irq, int? Rx, int? Tx, bool UsesBdma,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal,
    string PeriphClkMacro, ulong PeriphClkVal);

internal readonly record struct I2cRoute(
    uint Id, uint RegisterBase, int EvIrq, int ErIrq, int? Rx, int? Tx, bool UsesBdma,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal,
    string PeriphClkMacro, ulong PeriphClkVal);

internal readonly record struct SdmmcRoute(
    uint Id, uint RegisterBase, int Irq, uint IdmaMasterId,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal,
    string PeriphClkMacro, ulong PeriphClkVal);

internal readonly record struct UsbRoute(
    uint Id, uint RegisterBase, string RegisterBaseMacro, int Irq, string IrqMacro,
    byte MaxDeviceEndpoints, byte MaxHostChannels, ushort FifoWords,
    bool HasEmbeddedFsPhy, bool HasUlpiPhy, uint DmaMasterId,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal,
    string UlpiBusPeriphMacro, ulong UlpiBusPeriphVal,
    string PeriphClkMacro, ulong PeriphClkVal,
    string SignalPrefix);

internal readonly record struct FmcRoute(
    uint RegisterBase, int Irq,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal,
    string PeriphClkMacro, ulong PeriphClkVal);

internal readonly record struct LtdcRoute(
    uint RegisterBase, int Irq, string IrqMacro, int ErIrq, string ErIrqMacro, uint DmaMasterId,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal,
    string PeriphClkMacro, ulong PeriphClkVal);

internal readonly record struct Dma2dRoute(
    uint RegisterBase, int Irq, string IrqMacro, uint DmaMasterId,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal);

internal readonly record struct JpegRoute(
    uint RegisterBase, string RegisterBaseMacro, int Irq, string IrqMacro, uint DmaMasterId,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal);

internal readonly record struct MdmaRoute(
    uint RegisterBase, uint MasterId, int Irq, string IrqMacro,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal);

internal readonly record struct OctospiRoute(
    uint Id, uint RegisterBase, string RegisterBaseMacro, uint XipBase, string XipBaseMacro,
    int Irq, string IrqMacro,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal,
    string IoMgrBusPeriphMacro, ulong IoMgrBusPeriphVal,
    string PeriphClkMacro, ulong PeriphClkVal);

internal readonly record struct QuadspiRoute(
    uint RegisterBase, string RegisterBaseMacro,
    uint XipBase, string XipBaseMacro,
    int Irq, string IrqMacro,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal,
    string PeriphClkMacro, ulong PeriphClkVal);

internal readonly record struct CrcRoute(
    uint RegisterBase, string RegisterBaseMacro,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal);

internal readonly record struct IwdgRoute(
    uint Id, uint RegisterBase, string RegisterBaseMacro);

internal readonly record struct WwdgRoute(
    uint Id, uint RegisterBase, string RegisterBaseMacro,
    int Irq, string IrqMacro,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal);

internal readonly record struct RtcRoute(
    uint RegisterBase, string RegisterBaseMacro,
    int AlarmIrq, string AlarmIrqMacro,
    int WakeupIrq, string WakeupIrqMacro,
    byte BackupRegCount,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal);

internal readonly record struct RngRoute(
    uint RegisterBase, string RegisterBaseMacro,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal,
    string PeriphClkMacro, ulong PeriphClkVal);

internal readonly record struct FlashRoute(
    uint RegisterBase, string RegisterBaseMacro);

internal readonly record struct EthRoute(
    uint RegisterBase, int Irq, string IrqMacro, uint DmaMasterId,
    string BusGroupMacro, ulong BusGroupVal,
    string MacBusPeriphMacro, ulong MacBusPeriphVal,
    string TxBusPeriphMacro, ulong TxBusPeriphVal,
    string RxBusPeriphMacro, ulong RxBusPeriphVal);

internal readonly record struct DacRoute(
    uint RegisterBase, string RegisterBaseMacro,
    int Irq, string IrqMacro,
    int Ch1DmaRequest, string Ch1DmaRequestMacro,
    int Ch2DmaRequest, string Ch2DmaRequestMacro,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal);

internal readonly record struct TimRoute(
    uint Id, uint RegisterBase, byte MaxChannels, byte ApbBus, bool Is32Bit, bool HasBdtr, bool HasTrgo,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal,
    int UpdateIrq, string UpdateIrqMacro, int? CcIrq, string CcIrqMacro,
    bool HasEncoder, bool HasSlaveMode);

internal readonly record struct AdcRoute(
    uint Id, uint RegisterBase, int Irq, string IrqMacro, int? DmaReq, string DmaReqMacro,
    bool UsesBdma, bool IsAdc3V90, byte MaxResBits, bool SupportsInternal,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal,
    string PeriphClkMacro, ulong PeriphClkVal);

internal readonly record struct FdcanRoute(
    uint Id, uint RegisterBase, int It0Irq, string It0IrqMacro, int It1Irq, string It1IrqMacro,
    string BusGroupMacro, ulong BusGroupVal,
    string BusPeriphMacro, ulong BusPeriphVal,
    string PeriphClkMacro, ulong PeriphClkVal);

internal sealed class Stm32H7RouteTable
{
    public required int ExtIrqCount { get; init; }
    public uint CacheLineBytes { get; init; } = Stm32H7BaseRoutes.CacheLineBytes;
    public required uint AxiSramBytes { get; init; }
    public uint D2Sram12Bytes { get; init; } = 32u * 1024u;
    public uint D2Sram3Bytes { get; init; }
    public uint D3Sram4Bytes { get; init; } = 16u * 1024u;
    public required Stm32H7LineProfile LineProfile { get; init; }
    public required IReadOnlyDictionary<string, UartRoute> Uarts { get; init; }
    public IReadOnlyDictionary<string, SpiRoute> Spis { get; init; } = Stm32H7BaseRoutes.CommonSpis;
    public required IReadOnlyDictionary<string, I2cRoute> I2cs { get; init; }
    public IReadOnlyDictionary<string, SdmmcRoute> Sdmmcs { get; init; } = Stm32H7BaseRoutes.CommonSdmmcs;
    public required IReadOnlyDictionary<string, UsbRoute> Usbs { get; init; }
    public required IReadOnlyDictionary<string, TimRoute> Tims { get; init; }
    public required IReadOnlyDictionary<string, AdcRoute> Adcs { get; init; }
    public required IReadOnlyDictionary<string, FdcanRoute> Fdcans { get; init; }
    public IReadOnlyDictionary<string, OctospiRoute> Octospis { get; init; } = Stm32H7BaseRoutes.EmptyOctospis;
    public QuadspiRoute? Quadspi { get; init; }
    public FmcRoute Fmc { get; init; } = Stm32H7BaseRoutes.CommonFmc;
    public LtdcRoute Ltdc { get; init; } = Stm32H7BaseRoutes.CommonLtdc;
    public Dma2dRoute Dma2d { get; init; } = Stm32H7BaseRoutes.CommonDma2d;
    public JpegRoute Jpeg { get; init; } = Stm32H7BaseRoutes.CommonJpeg;
    public MdmaRoute Mdma { get; init; } = Stm32H7BaseRoutes.CommonMdma;
    public EthRoute Eth { get; init; } = Stm32H7BaseRoutes.CommonEth;
    public CrcRoute Crc { get; init; } = Stm32H7BaseRoutes.CommonCrc;
    public IwdgRoute Iwdg1 { get; init; } = Stm32H7BaseRoutes.CommonIwdg1;
    public WwdgRoute Wwdg1 { get; init; } = Stm32H7BaseRoutes.CommonWwdg1;
    public RtcRoute Rtc { get; init; } = Stm32H7BaseRoutes.CommonRtc;
    public RngRoute Rng { get; init; } = Stm32H7BaseRoutes.CommonRng;
    public DacRoute Dac1 { get; init; } = Stm32H7BaseRoutes.CommonDac1;
    public FlashRoute Flash { get; init; } = Stm32H7BaseRoutes.CommonFlash;
    public int[][] DmaStreamIrqs { get; init; } = Stm32H7BaseRoutes.DmaStreamIrqs;
    public int[] BdmaChannelIrqs { get; init; } = Stm32H7BaseRoutes.BdmaChannelIrqs;
}

internal static class Stm32H7BaseRoutes
{
    internal const uint CacheLineBytes = 32;

    internal static readonly IReadOnlyDictionary<string, OctospiRoute> EmptyOctospis =
        new Dictionary<string, OctospiRoute>(StringComparer.Ordinal).AsReadOnly();

    internal static readonly IReadOnlyDictionary<string, UartRoute> CommonUarts =
        new Dictionary<string, UartRoute>(StringComparer.Ordinal)
        {
            ["USART1"]  = new(1u, 0x40011000u, 37,  41,   42,   UartClockMuxGroup.Usart16910,  "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_USART1",  1UL << 4,  "RCC_PERIPHCLK_USART1",  1UL),
            ["USART2"]  = new(2u, 0x40004400u, 38,  43,   44,   UartClockMuxGroup.Usart234578, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_USART2",  1UL << 17, "RCC_PERIPHCLK_USART2",  2UL),
            ["USART3"]  = new(3u, 0x40004800u, 39,  45,   46,   UartClockMuxGroup.Usart234578, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_USART3",  1UL << 18, "RCC_PERIPHCLK_USART3",  2UL),
            ["UART4"]   = new(4u, 0x40004C00u, 52,  63,   64,   UartClockMuxGroup.Usart234578, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_UART4",   1UL << 19, "RCC_PERIPHCLK_UART4",   2UL),
            ["UART5"]   = new(5u, 0x40005000u, 53,  65,   66,   UartClockMuxGroup.Usart234578, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_UART5",   1UL << 20, "RCC_PERIPHCLK_UART5",   2UL),
            ["USART6"]  = new(6u, 0x40011400u, 71,  71,   72,   UartClockMuxGroup.Usart16910,  "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_USART6",  1UL << 5,  "RCC_PERIPHCLK_USART6",  1UL),
            ["UART7"]   = new(7u, 0x40007800u, 82,  79,   80,   UartClockMuxGroup.Usart234578, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_UART7",   1UL << 30, "RCC_PERIPHCLK_UART7",   2UL),
            ["UART8"]   = new(8u, 0x40007C00u, 83,  81,   82,   UartClockMuxGroup.Usart234578, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_UART8",   1UL << 31, "RCC_PERIPHCLK_UART8",   2UL),
            ["LPUART1"] = new(0u, 0x58000C00u, 142, 9,    10,   UartClockMuxGroup.Lpuart1,     "STM32H7_LL_BUS_APB4_GRP1", 9UL, "LL_APB4_GRP1_PERIPH_LPUART1", 1UL << 3,  "RCC_PERIPHCLK_LPUART1", 4UL, UsesBdma: true),
        }.AsReadOnly();

    internal static readonly IReadOnlyDictionary<string, SpiRoute> CommonSpis =
        new Dictionary<string, SpiRoute>(StringComparer.Ordinal)
        {
            ["SPI1"] = new(1u, 0x40013000u, 35, 37, 38, false, "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_SPI1", 4096UL,    "RCC_PERIPHCLK_SPI1", 4096UL),
            ["SPI2"] = new(2u, 0x40003800u, 36, 39, 40, false, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_SPI2", 16384UL,   "RCC_PERIPHCLK_SPI2", 4096UL),
            ["SPI3"] = new(3u, 0x40003C00u, 51, 61, 62, false, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_SPI3", 32768UL,   "RCC_PERIPHCLK_SPI3", 4096UL),
            ["SPI4"] = new(4u, 0x40013400u, 84, 83, 84, false, "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_SPI4", 8192UL,    "RCC_PERIPHCLK_SPI4", 8192UL),
            ["SPI5"] = new(5u, 0x40015000u, 85, 85, 86, false, "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_SPI5", 1048576UL, "RCC_PERIPHCLK_SPI5", 8192UL),
            ["SPI6"] = new(6u, 0x58001400u, 86, 11, 12, true,  "STM32H7_LL_BUS_APB4_GRP1", 9UL, "LL_APB4_GRP1_PERIPH_SPI6", 32UL,      "RCC_PERIPHCLK_SPI6", 16384UL),
        }.AsReadOnly();

    internal static readonly IReadOnlyDictionary<string, SdmmcRoute> CommonSdmmcs =
        new Dictionary<string, SdmmcRoute>(StringComparer.Ordinal)
        {
            ["SDMMC1"] = new(1u, 0x52007000u, 49,  PartSelection.Sdmmc1IdmaMasterId, "STM32H7_LL_BUS_AHB3_GRP1", 3UL, "LL_AHB3_GRP1_PERIPH_SDMMC1", 0x00010000UL, "RCC_PERIPHCLK_SDMMC", 0x00010000UL),
            ["SDMMC2"] = new(2u, 0x48022400u, 124, PartSelection.Sdmmc2IdmaMasterId, "STM32H7_LL_BUS_AHB2_GRP1", 2UL, "LL_AHB2_GRP1_PERIPH_SDMMC2", 0x00000200UL, "RCC_PERIPHCLK_SDMMC", 0x00010000UL),
        }.AsReadOnly();

    internal static readonly IReadOnlyDictionary<string, UsbRoute> CommonUsbs =
        new Dictionary<string, UsbRoute>(StringComparer.Ordinal)
        {
            ["USB1_OTG_HS"] = new(
                1u, 0x40040000u, "USB1_OTG_HS_PERIPH_BASE", 77, "OTG_HS_IRQn",
                9, 16, 1024, true, true, PartSelection.UsbOtgDmaMasterId,
                "STM32H7_LL_BUS_AHB1_GRP1", 1UL,
                "LL_AHB1_GRP1_PERIPH_USB1OTGHS", 0x02000000UL,
                "LL_AHB1_GRP1_PERIPH_USB1OTGHSULPI", 0x04000000UL,
                "RCC_PERIPHCLK_USB", 0x00040000UL,
                "USB_OTG_HS"),
        }.AsReadOnly();

    internal static readonly FmcRoute CommonFmc = new(
        0x52004000u, 48, "STM32H7_LL_BUS_AHB3_GRP1", 3UL,
        "LL_AHB3_GRP1_PERIPH_FMC", 0x00001000UL,
        "RCC_PERIPHCLK_FMC", 0x01000000UL);

    // LTDC (D1 APB3 @ 0x50001000, LTDC_IRQn = 88, LTDC_ER_IRQn = 89, RCC_APB3ENR_LTDCEN = 0x08, MasterId = 10)
    internal static readonly LtdcRoute CommonLtdc = new(
        0x50001000u, 88, "LTDC_IRQn", 89, "LTDC_ER_IRQn", PartSelection.LtdcMasterId,
        "STM32H7_LL_BUS_APB3_GRP1", 8UL,
        "LL_APB3_GRP1_PERIPH_LTDC", 0x00000008UL,
        "RCC_PERIPHCLK_LTDC", 0x20000000UL);

    // DMA2D (D1 AHB3 @ 0x52001000, DMA2D_IRQn = 90, RCC_AHB3ENR_DMA2DEN = 0x10, MasterId = 11, kernel clk = HCLK3)
    internal static readonly Dma2dRoute CommonDma2d = new(
        0x52001000u, 90, "DMA2D_IRQn", PartSelection.Dma2dMasterId,
        "STM32H7_LL_BUS_AHB3_GRP1", 3UL,
        "LL_AHB3_GRP1_PERIPH_DMA2D", 0x00000010UL);

    // JPEG (D1 AHB3 @ 0x52003000 JPGDEC_BASE, JPEG_IRQn = 121, RCC_AHB3ENR_JPGDECEN = 0x20, MasterId = 5 MDMA, kernel clk = HCLK3)
    internal static readonly JpegRoute CommonJpeg = new(
        0x52003000u, "JPGDEC_BASE", 121, "JPEG_IRQn", PartSelection.MdmaMasterId,
        "STM32H7_LL_BUS_AHB3_GRP1", 3UL,
        "LL_AHB3_GRP1_PERIPH_JPGDEC", 0x00000020UL);

    // MDMA (D1 AHB3 @ 0x52000000 MDMA_BASE, MDMA_IRQn = 122, RCC_AHB3ENR_MDMAEN = 0x01, MasterId = 5)
    internal static readonly MdmaRoute CommonMdma = new(
        0x52000000u, PartSelection.MdmaMasterId, 122, "MDMA_IRQn",
        "STM32H7_LL_BUS_AHB3_GRP1", 3UL,
        "LL_AHB3_GRP1_PERIPH_MDMA", 0x00000001UL);

    // ETH (D2 AHB1 @ 0x40028000, ETH_IRQn = 61, RCC_AHB1ENR = ETH1MAC|ETH1TX|ETH1RX, MasterId = 8)
    internal static readonly EthRoute CommonEth = new(
        0x40028000u, 61, "ETH_IRQn", PartSelection.EthDmaMasterId,
        "STM32H7_LL_BUS_AHB1_GRP1", 1UL,
        "LL_AHB1_GRP1_PERIPH_ETH1MAC", 0x00008000UL,
        "LL_AHB1_GRP1_PERIPH_ETH1TX",  0x00010000UL,
        "LL_AHB1_GRP1_PERIPH_ETH1RX",  0x00020000UL);

    // CRC (D3 AHB4 @ 0x58024C00 CRC_BASE, RCC_AHB4ENR_CRCEN = 0x00080000, kernel clk = HCLK4)
    internal static readonly CrcRoute CommonCrc = new(
        0x58024C00u, "CRC_BASE",
        "STM32H7_LL_BUS_AHB4_GRP1", 4UL,
        "LL_AHB4_GRP1_PERIPH_CRC", 0x00080000UL);

    // IWDG1 (D3 APB4 @ 0x58004800 IWDG1_BASE, LSI 32 kHz, no RCC gate / no IRQ)
    internal static readonly IwdgRoute CommonIwdg1 = new(
        1u, 0x58004800u, "IWDG1_BASE");

    // WWDG1 (D1 APB3 @ 0x50003000 WWDG1_BASE, WWDG_IRQn = 0, RCC_APB3ENR_WWDG1EN = 0x40, clock = PCLK3)
    internal static readonly WwdgRoute CommonWwdg1 = new(
        1u, 0x50003000u, "WWDG1_BASE", 0, "WWDG_IRQn",
        "STM32H7_LL_BUS_APB3_GRP1", 8UL,
        "LL_APB3_GRP1_PERIPH_WWDG1", 0x00000040UL);

    // RTC (D3 APB4 @ 0x58004000 RTC_BASE, RTC_Alarm_IRQn = 41, RTC_WKUP_IRQn = 3, 32 BKPxR, RCC_APB4ENR_RTCAPBEN = 0x00010000)
    internal static readonly RtcRoute CommonRtc = new(
        0x58004000u, "RTC_BASE",
        41, "RTC_Alarm_IRQn",
        3, "RTC_WKUP_IRQn",
        32,
        "STM32H7_LL_BUS_APB4_GRP1", 9UL,
        "LL_APB4_GRP1_PERIPH_RTCAPB", 0x00010000UL);

    // RNG (D2 AHB2 @ 0x48021800 RNG_BASE, RCC_AHB2ENR_RNGEN = 0x40, RCC_PERIPHCLK_RNG = 0x00020000)
    internal static readonly RngRoute CommonRng = new(
        0x48021800u, "RNG_BASE",
        "STM32H7_LL_BUS_AHB2_GRP1", 2UL,
        "LL_AHB2_GRP1_PERIPH_RNG", 0x00000040UL,
        "RCC_PERIPHCLK_RNG", 0x00020000UL);

    // DAC1 (D2 APB1 @ 0x40007400 DAC1_BASE, TIM6_DAC_IRQn = 54, DMAMUX1 req 67/68, RCC_APB1LENR_DAC12EN = 0x20000000)
    internal static readonly DacRoute CommonDac1 = new(
        0x40007400u, "DAC1_BASE", 54, "TIM6_DAC_IRQn",
        67, "DMA_REQUEST_DAC1_CH1", 68, "DMA_REQUEST_DAC1_CH2",
        "STM32H7_LL_BUS_APB1_GRP1", 5UL,
        "LL_APB1_GRP1_PERIPH_DAC12", 0x20000000UL);

    // FLASH (D1 AHB3 @ 0x52002000 FLASH_R_BASE)
    internal static readonly FlashRoute CommonFlash = new(
        0x52002000u, "FLASH_R_BASE");

    internal static readonly IReadOnlyDictionary<string, TimRoute> CommonTims =
        new Dictionary<string, TimRoute>(StringComparer.Ordinal)
        {
            // APB2_GRP1 timers (Advanced + BDTR General-Purpose; TIM16/17 lack TRGO master mode)
            ["TIM1"]  = new(1u,  0x40010000u, 4, 2, false, true,  true,  "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_TIM1",  0x00000001UL, 25,  "TIM1_UP_IRQn",             27,   "TIM1_CC_IRQn", true,  true),
            ["TIM8"]  = new(8u,  0x40010400u, 4, 2, false, true,  true,  "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_TIM8",  0x00000002UL, 44,  "TIM8_UP_TIM13_IRQn",       46,   "TIM8_CC_IRQn", true,  true),
            ["TIM15"] = new(15u, 0x40014000u, 2, 2, false, true,  true,  "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_TIM15", 0x00010000UL, 116, "TIM15_IRQn",               null, "",             false, true),
            ["TIM16"] = new(16u, 0x40014400u, 1, 2, false, true,  false, "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_TIM16", 0x00020000UL, 117, "TIM16_IRQn",               null, "",             false, false),
            ["TIM17"] = new(17u, 0x40014800u, 1, 2, false, true,  false, "STM32H7_LL_BUS_APB2_GRP1", 7UL, "LL_APB2_GRP1_PERIPH_TIM17", 0x00040000UL, 118, "TIM17_IRQn",               null, "",             false, false),
            // APB1_GRP1 timers (32-bit + 16-bit General-Purpose + Basic; TIM13/14 lack TRGO master mode)
            ["TIM2"]  = new(2u,  0x40000000u, 4, 1, true,  false, true,  "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_TIM2",  0x00000001UL, 28,  "TIM2_IRQn",                null, "",             true,  true),
            ["TIM3"]  = new(3u,  0x40000400u, 4, 1, false, false, true,  "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_TIM3",  0x00000002UL, 29,  "TIM3_IRQn",                null, "",             true,  true),
            ["TIM4"]  = new(4u,  0x40000800u, 4, 1, false, false, true,  "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_TIM4",  0x00000004UL, 30,  "TIM4_IRQn",                null, "",             true,  true),
            ["TIM5"]  = new(5u,  0x40000C00u, 4, 1, true,  false, true,  "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_TIM5",  0x00000008UL, 50,  "TIM5_IRQn",                null, "",             true,  true),
            ["TIM6"]  = new(6u,  0x40001000u, 0, 1, false, false, true,  "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_TIM6",  0x00000010UL, 54,  "TIM6_DAC_IRQn",            null, "",             false, false),
            ["TIM7"]  = new(7u,  0x40001400u, 0, 1, false, false, true,  "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_TIM7",  0x00000020UL, 55,  "TIM7_IRQn",                null, "",             false, false),
            ["TIM12"] = new(12u, 0x40001800u, 2, 1, false, false, true,  "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_TIM12", 0x00000040UL, 43,  "TIM8_BRK_TIM12_IRQn",      null, "",             false, true),
            ["TIM13"] = new(13u, 0x40001C00u, 1, 1, false, false, false, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_TIM13", 0x00000080UL, 44,  "TIM8_UP_TIM13_IRQn",       null, "",             false, false),
            ["TIM14"] = new(14u, 0x40002000u, 1, 1, false, false, false, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_TIM14", 0x00000100UL, 45,  "TIM8_TRG_COM_TIM14_IRQn",  null, "",             false, false),
        }.AsReadOnly();

    internal static readonly IReadOnlyDictionary<string, AdcRoute> CommonAdc12 =
        new Dictionary<string, AdcRoute>(StringComparer.Ordinal)
        {
            ["ADC1"] = new(1u, 0x40022000u, 18, "ADC_IRQn", 9,  "DMA_REQUEST_ADC1", false, false, 16, false,
                           "STM32H7_LL_BUS_AHB1_GRP1", 1UL, "LL_AHB1_GRP1_PERIPH_ADC12", 0x00000020UL,
                           "RCC_PERIPHCLK_ADC", 0x00080000UL),
            ["ADC2"] = new(2u, 0x40022100u, 18, "ADC_IRQn", 10, "DMA_REQUEST_ADC2", false, false, 16, false,
                           "STM32H7_LL_BUS_AHB1_GRP1", 1UL, "LL_AHB1_GRP1_PERIPH_ADC12", 0x00000020UL,
                           "RCC_PERIPHCLK_ADC", 0x00080000UL),
        }.AsReadOnly();

    internal static readonly IReadOnlyDictionary<string, FdcanRoute> CommonFdcans =
        new Dictionary<string, FdcanRoute>(StringComparer.Ordinal)
        {
            ["FDCAN1"] = new(1u, 0x4000A000u, 19, "FDCAN1_IT0_IRQn", 21, "FDCAN1_IT1_IRQn",
                             "STM32H7_LL_BUS_APB1_GRP2", 6UL, "LL_APB1_GRP2_PERIPH_FDCAN", 0x00000100UL,
                             "RCC_PERIPHCLK_FDCAN", 0x00008000UL),
            ["FDCAN2"] = new(2u, 0x4000A400u, 20, "FDCAN2_IT0_IRQn", 22, "FDCAN2_IT1_IRQn",
                             "STM32H7_LL_BUS_APB1_GRP2", 6UL, "LL_APB1_GRP2_PERIPH_FDCAN", 0x00000100UL,
                             "RCC_PERIPHCLK_FDCAN", 0x00008000UL),
        }.AsReadOnly();

    internal static readonly IReadOnlyDictionary<string, AdcTimTrgoExtsel> CommonAdc12TimTrgoExtsel =
        new Dictionary<string, AdcTimTrgoExtsel>(StringComparer.Ordinal)
        {
            ["TIM1"]  = new("ADC_EXTERNALTRIG_T1_TRGO",  0x00000520UL),
            ["TIM2"]  = new("ADC_EXTERNALTRIG_T2_TRGO",  0x00000560UL),
            ["TIM3"]  = new("ADC_EXTERNALTRIG_T3_TRGO",  0x00000480UL),
            ["TIM4"]  = new("ADC_EXTERNALTRIG_T4_TRGO",  0x00000580UL),
            ["TIM6"]  = new("ADC_EXTERNALTRIG_T6_TRGO",  0x000005A0UL),
            ["TIM8"]  = new("ADC_EXTERNALTRIG_T8_TRGO",  0x000004E0UL),
            ["TIM15"] = new("ADC_EXTERNALTRIG_T15_TRGO", 0x000005C0UL),
        }.AsReadOnly();

    internal static readonly IReadOnlyDictionary<string, DacTimTrgoTrigger> CommonDac1TimTrgoTriggers =
        new Dictionary<string, DacTimTrgoTrigger>(StringComparer.Ordinal)
        {
            ["TIM1"]  = new("DAC_TRIGGER_T1_TRGO",  0x00000006UL),
            ["TIM2"]  = new("DAC_TRIGGER_T2_TRGO",  0x0000000AUL),
            ["TIM4"]  = new("DAC_TRIGGER_T4_TRGO",  0x0000000EUL),
            ["TIM5"]  = new("DAC_TRIGGER_T5_TRGO",  0x00000012UL),
            ["TIM6"]  = new("DAC_TRIGGER_T6_TRGO",  0x00000016UL),
            ["TIM7"]  = new("DAC_TRIGGER_T7_TRGO",  0x0000001AUL),
            ["TIM8"]  = new("DAC_TRIGGER_T8_TRGO",  0x0000001EUL),
            ["TIM15"] = new("DAC_TRIGGER_T15_TRGO", 0x00000022UL),
        }.AsReadOnly();

    internal static readonly int[][] DmaStreamIrqs =
    [
        [11, 12, 13, 14, 15, 16, 17, 47],
        [56, 57, 58, 59, 60, 68, 69, 70],
    ];

    internal static readonly int[] BdmaChannelIrqs = [129, 130, 131, 132, 133, 134, 135, 136];

    internal static IReadOnlyDictionary<string, I2cRoute> BuildI2cs(
        string i2c123PeriphClkMacro,
        params (string Key, I2cRoute Value)[] extra)
    {
        var dict = new Dictionary<string, I2cRoute>(StringComparer.Ordinal)
        {
            ["I2C1"] = new(1u, 0x40005400u, 31, 32, 33, 34, false, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_I2C1", 0x00200000UL, i2c123PeriphClkMacro, 0x00000008UL),
            ["I2C2"] = new(2u, 0x40005800u, 33, 34, 35, 36, false, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_I2C2", 0x00400000UL, i2c123PeriphClkMacro, 0x00000008UL),
            ["I2C3"] = new(3u, 0x40005C00u, 72, 73, 73, 74, false, "STM32H7_LL_BUS_APB1_GRP1", 5UL, "LL_APB1_GRP1_PERIPH_I2C3", 0x00800000UL, i2c123PeriphClkMacro, 0x00000008UL),
            ["I2C4"] = new(4u, 0x58001C00u, 95, 96, 13, 14, true,  "STM32H7_LL_BUS_APB4_GRP1", 9UL, "LL_APB4_GRP1_PERIPH_I2C4", 0x00000080UL, "RCC_PERIPHCLK_I2C4", 0x00000010UL),
        };
        foreach (var (key, value) in extra)
            dict[key] = value;
        return dict.AsReadOnly();
    }

    internal static IReadOnlyDictionary<string, AdcRoute> BuildAdcs(bool isAdc3V90, byte adc3MaxResBits) =>
        Merge(CommonAdc12,
            ("ADC3", new AdcRoute(
                3u, 0x58026000u, 127, "ADC3_IRQn", 17, "BDMA_REQUEST_ADC3",
                true, isAdc3V90, adc3MaxResBits, true,
                "STM32H7_LL_BUS_AHB4_GRP1", 4UL, "LL_AHB4_GRP1_PERIPH_ADC3", 0x01000000UL,
                "RCC_PERIPHCLK_ADC", 0x00080000UL)));

    internal static IReadOnlyDictionary<string, TValue> Merge<TValue>(
        IReadOnlyDictionary<string, TValue> baseline,
        params (string Key, TValue Value)[] deltas)
    {
        var dict = new Dictionary<string, TValue>(baseline, StringComparer.Ordinal);
        foreach (var (key, value) in deltas)
            dict[key] = value;
        return dict.AsReadOnly();
    }
}
