#ifndef __H7_MOCK_STM32H7XX_HAL_H
#define __H7_MOCK_STM32H7XX_HAL_H

#include <stm32h7_cmsis.h>

typedef enum
{
  HAL_OK      = 0x00u,
  HAL_ERROR   = 0x01u,
  HAL_BUSY    = 0x02u,
  HAL_TIMEOUT = 0x03u
} HAL_StatusTypeDef;

typedef enum
{
  HAL_UNLOCKED = 0x00u,
  HAL_LOCKED   = 0x01u
} HAL_LockTypeDef;

#define __HAL_UNLOCK(handle) do { (handle)->Lock = HAL_UNLOCKED; } while (0)

uint32_t HAL_GetTick(void);
void HAL_NVIC_DisableIRQ(IRQn_Type irqn);
void HAL_NVIC_EnableIRQ(IRQn_Type irqn);

#ifndef REV_ID_Y
#  define REV_ID_Y                    UINT32_C(0x1003)
#endif

#ifndef LSI_VALUE
#  define LSI_VALUE                   UINT32_C(32000)
#endif

#ifndef H7_MOCK_CUSTOM_HAL_REVID
uint32_t HAL_GetREVID(void);
#endif

/* ==================== PWR / FLASH Latency / RCC ==================== */
#define PWR_FLAG_SCUEN                UINT32_C(0x00000001)
#define PWR_FLAG_ACTVOSRDY            UINT32_C(0x0000000D)
#define PWR_REGULATOR_VOLTAGE_SCALE0  0u
#define PWR_REGULATOR_VOLTAGE_SCALE1  1u
#define PWR_REGULATOR_VOLTAGE_SCALE2  2u
#define PWR_REGULATOR_VOLTAGE_SCALE3  3u

#define FLASH_LATENCY_0               0u
#define FLASH_LATENCY_1               1u
#define FLASH_LATENCY_2               2u
#define FLASH_LATENCY_3               3u
#define FLASH_LATENCY_4               4u

#define FLASH_PROGRAMMING_DELAY_0     0u
#define FLASH_PROGRAMMING_DELAY_1     1u
#define FLASH_PROGRAMMING_DELAY_2     2u
#define FLASH_PROGRAMMING_DELAY_3     3u

uint32_t h7_mock_pwr_get_flag(uint32_t flag);
#define __HAL_PWR_GET_FLAG(flag) h7_mock_pwr_get_flag(flag)

void HAL_PWR_EnableBkUpAccess(void);
uint32_t HAL_PWREx_GetVoltageRange(void);

#ifndef __HAL_PWR_VOLTAGESCALING_CONFIG
static inline void __HAL_PWR_VOLTAGESCALING_CONFIG(uint32_t regulator)
{
  if (regulator == PWR_REGULATOR_VOLTAGE_SCALE0)
    {
      SET_BIT(SYSCFG->PWRCR, SYSCFG_PWRCR_ODEN);
    }
  else
    {
      CLEAR_BIT(SYSCFG->PWRCR, SYSCFG_PWRCR_ODEN);
    }
}
#endif

#define RCC_PERIPHCLK_QSPI            UINT32_C(0x00000001)
#define RCC_PERIPHCLK_OSPI            UINT32_C(0x00000002)
#define RCC_PERIPHCLK_CKPER           UINT32_C(0x00000004)
#define RCC_PERIPHCLK_I2C123          UINT32_C(0x00000008)
#define RCC_PERIPHCLK_I2C1235         UINT32_C(0x00000010)
#define RCC_PERIPHCLK_PLL2_DIVP       UINT64_C(0x0000000100000000)
#define RCC_PERIPHCLK_PLL2_DIVQ       UINT64_C(0x0000000200000000)
#define RCC_PERIPHCLK_PLL2_DIVR       UINT64_C(0x0000000400000000)
#define RCC_PERIPHCLK_PLL3_DIVP       UINT64_C(0x0000000800000000)
#define RCC_PERIPHCLK_PLL3_DIVQ       UINT64_C(0x0000001000000000)
#define RCC_PERIPHCLK_PLL3_DIVR       UINT64_C(0x0000002000000000)

#define RCC_PLLCFGR_DIVP2EN           UINT32_C(0x00080000)
#define RCC_PLLCFGR_DIVQ2EN           UINT32_C(0x00100000)
#define RCC_PLLCFGR_DIVR2EN           UINT32_C(0x00200000)
#define RCC_PLLCFGR_DIVP3EN           UINT32_C(0x00400000)
#define RCC_PLLCFGR_DIVQ3EN           UINT32_C(0x00800000)
#define RCC_PLLCFGR_DIVR3EN           UINT32_C(0x01000000)

#define RCC_PLL2_DIVP                 RCC_PLLCFGR_DIVP2EN
#define RCC_PLL2_DIVQ                 RCC_PLLCFGR_DIVQ2EN
#define RCC_PLL2_DIVR                 RCC_PLLCFGR_DIVR2EN
#define RCC_PLL3_DIVP                 RCC_PLLCFGR_DIVP3EN
#define RCC_PLL3_DIVQ                 RCC_PLLCFGR_DIVQ3EN
#define RCC_PLL3_DIVR                 RCC_PLLCFGR_DIVR3EN

#define RCC_USART16CLKSOURCE_HSI      1u
#define RCC_USART16CLKSOURCE_D2PCLK2  2u
#define RCC_USART16910CLKSOURCE_HSI   1u
#define RCC_USART16910CLKSOURCE_D2PCLK2 2u
#define RCC_QSPICLKSOURCE_D1HCLK      1u
#define RCC_QSPICLKSOURCE_PLL         2u
#define RCC_QSPICLKSOURCE_PLL2        3u
#define RCC_QSPICLKSOURCE_CLKP        4u
#define RCC_OSPICLKSOURCE_D1HCLK      1u
#define RCC_OSPICLKSOURCE_PLL         2u
#define RCC_OSPICLKSOURCE_PLL2        3u
#define RCC_OSPICLKSOURCE_CLKP        4u
#define RCC_CLKPSOURCE_HSI            1u
#define RCC_I2C123CLKSOURCE_D2PCLK1   1u
#define RCC_I2C123CLKSOURCE_PLL3      2u
#define RCC_I2C123CLKSOURCE_HSI       3u
#define RCC_I2C123CLKSOURCE_CSI       4u
#define RCC_I2C1235CLKSOURCE_D2PCLK1  1u
#define RCC_I2C1235CLKSOURCE_PLL3     2u
#define RCC_I2C1235CLKSOURCE_HSI      3u
#define RCC_I2C1235CLKSOURCE_CSI      4u
#define RCC_CRS_SYNC_SOURCE_PIN       UINT32_C(0x00000000)
#define RCC_CRS_SYNC_SOURCE_LSE       CRS_CFGR_SYNCSRC_0
#define RCC_CRS_SYNC_SOURCE_USB1      CRS_CFGR_SYNCSRC_1
#define RCC_CRS_SYNC_SOURCE_USB2      (CRS_CFGR_SYNCSRC_1 | CRS_CFGR_SYNCSRC_0)

typedef struct
{
  uint32_t PLL2M;
  uint32_t PLL2N;
  uint32_t PLL2P;
  uint32_t PLL2Q;
  uint32_t PLL2R;
  uint32_t PLL2RGE;
  uint32_t PLL2VCOSEL;
  uint32_t PLL2FRACN;
} RCC_PLL2InitTypeDef;

typedef struct
{
  uint32_t PLL3M;
  uint32_t PLL3N;
  uint32_t PLL3P;
  uint32_t PLL3Q;
  uint32_t PLL3R;
  uint32_t PLL3RGE;
  uint32_t PLL3VCOSEL;
  uint32_t PLL3FRACN;
} RCC_PLL3InitTypeDef;

typedef struct
{
  uint64_t PeriphClockSelection;
  RCC_PLL2InitTypeDef PLL2;
  RCC_PLL3InitTypeDef PLL3;
  uint32_t Usart16ClockSelection;
  uint32_t Usart234578ClockSelection;
  uint32_t Lpuart1ClockSelection;
  uint32_t Spi123ClockSelection;
  uint32_t Spi45ClockSelection;
  uint32_t Spi6ClockSelection;
  uint32_t FmcClockSelection;
  uint32_t QspiClockSelection;
  uint32_t OspiClockSelection;
  uint32_t SdmmcClockSelection;
  uint32_t CkperClockSelection;
  uint32_t I2c123ClockSelection;
  uint32_t I2c1235ClockSelection;
  uint32_t I2c4ClockSelection;
  uint32_t AdcClockSelection;
  uint32_t FdcanClockSelection;
  uint32_t RngClockSelection;
  uint32_t UsbClockSelection;
} RCC_PeriphCLKInitTypeDef;

typedef struct
{
  uint32_t PLL3_P_Frequency;
  uint32_t PLL3_Q_Frequency;
  uint32_t PLL3_R_Frequency;
} PLL3_ClocksTypeDef;

void HAL_RCCEx_GetPLL3ClockFreq(PLL3_ClocksTypeDef *pll3);
uint32_t HAL_RCC_GetHCLKFreq(void);

#define RCC_FLAG_LSIRDY          UINT32_C(0x00000001)
#define RCC_FLAG_HSERDY          UINT32_C(0x00000002)
#define RCC_LSEDRIVE_LOW         0u
#define RCC_LSEDRIVE_MEDIUMLOW   1u
#define RCC_LSEDRIVE_MEDIUMHIGH  2u
#define RCC_LSEDRIVE_HIGH        3u
#define RCC_RTCCLKSOURCE_NO_CLK  UINT32_C(0x00000000)
#define RCC_RTCCLKSOURCE_LSE     UINT32_C(0x00000100)
#define RCC_RTCCLKSOURCE_LSI     UINT32_C(0x00000200)

uint32_t h7_mock_rcc_get_flag(uint32_t flag);
void     h7_mock_rcc_lsi_enable(void);
uint32_t h7_mock_rcc_get_rtc_source(void);
void     h7_mock_rcc_rtc_config(uint32_t src);
void     h7_mock_rcc_rtc_enable(void);
void     h7_mock_rcc_backup_reset(bool force);

#define __HAL_RCC_GET_FLAG(flag)          h7_mock_rcc_get_flag(flag)
#define __HAL_RCC_LSI_ENABLE()            h7_mock_rcc_lsi_enable()
#define __HAL_RCC_LSEDRIVE_CONFIG(d)      ((void)(d))
#define __HAL_RCC_GET_RTC_SOURCE()        h7_mock_rcc_get_rtc_source()
#define __HAL_RCC_RTC_CONFIG(src)         h7_mock_rcc_rtc_config(src)
#define __HAL_RCC_RTC_CLKPRESCALER(src)   ((void)(src))
#define __HAL_RCC_RTC_ENABLE()            h7_mock_rcc_rtc_enable()
#define __HAL_RCC_BACKUPRESET_FORCE()     h7_mock_rcc_backup_reset(true)
#define __HAL_RCC_BACKUPRESET_RELEASE()   h7_mock_rcc_backup_reset(false)

#ifndef __HAL_RCC_SYSCFG_IS_CLK_ENABLED
static inline uint32_t __HAL_RCC_SYSCFG_IS_CLK_ENABLED(void)
{
  return 1u;
}
#endif

/* ==================== FDCAN ==================== */
#define FDCAN_FRAME_CLASSIC           0u
#define FDCAN_FRAME_FD_NO_BRS         1u
#define FDCAN_FRAME_FD_BRS            2u
#define FDCAN_MODE_NORMAL             0u
#define FDCAN_MODE_BUS_MONITORING     1u
#define FDCAN_MODE_INTERNAL_LOOPBACK  2u
#define FDCAN_MODE_EXTERNAL_LOOPBACK  3u
#define FDCAN_TX_FIFO_OPERATION       0u
#define FDCAN_TX_QUEUE_OPERATION      1u
#define FDCAN_RX_FIFO0                0u
#define FDCAN_RX_FIFO_BLOCKING        0u
#define FDCAN_DATA_BYTES_8            0u
#define FDCAN_DATA_BYTES_12           1u
#define FDCAN_DATA_BYTES_16           2u
#define FDCAN_DATA_BYTES_20           3u
#define FDCAN_DATA_BYTES_24           4u
#define FDCAN_DATA_BYTES_32           5u
#define FDCAN_DATA_BYTES_48           6u
#define FDCAN_DATA_BYTES_64           7u
#define FDCAN_STANDARD_ID             0u
#define FDCAN_EXTENDED_ID             1u
#define FDCAN_DATA_FRAME              0u
#define FDCAN_REMOTE_FRAME            1u
#define FDCAN_ESI_ACTIVE              0u
#define FDCAN_ESI_PASSIVE             1u
#define FDCAN_BRS_OFF                 0u
#define FDCAN_BRS_ON                  1u
#define FDCAN_CLASSIC_CAN             0u
#define FDCAN_FD_CAN                  1u
#define FDCAN_NO_TX_EVENTS            0u
#define FDCAN_ACCEPT_IN_RX_FIFO0      0u
#define FDCAN_REJECT                  2u
#define FDCAN_FILTER_REMOTE           0u
#define FDCAN_REJECT_REMOTE           1u
#define FDCAN_FILTER_RANGE            0u
#define FDCAN_FILTER_DUAL             1u
#define FDCAN_FILTER_MASK             2u
#define FDCAN_FILTER_DISABLE          0u
#define FDCAN_FILTER_TO_RXFIFO0       1u
#define FDCAN_FILTER_REJECT           3u
#define FDCAN_TIMESTAMP_PRESC_1       0u
#define FDCAN_TIMESTAMP_INTERNAL      1u
#define FDCAN_INTERRUPT_LINE0         0u
#define FDCAN_PROTOCOL_ERROR_NONE     0u
#define FDCAN_PROTOCOL_ERROR_STUFF    1u
#define FDCAN_PROTOCOL_ERROR_FORM     2u
#define FDCAN_PROTOCOL_ERROR_ACK      3u
#define FDCAN_PROTOCOL_ERROR_BIT1     4u
#define FDCAN_PROTOCOL_ERROR_BIT0      5u
#define FDCAN_PROTOCOL_ERROR_CRC       6u
#define FDCAN_PROTOCOL_ERROR_NO_CHANGE UINT32_C(0x00000007)

#define FDCAN_IT_RX_FIFO0_NEW_MESSAGE   UINT32_C(0x00000001)
#define FDCAN_IT_RX_FIFO0_MESSAGE_LOST  UINT32_C(0x00000008)
#define FDCAN_IT_TX_COMPLETE            UINT32_C(0x00000200)
#define FDCAN_IT_TX_FIFO_EMPTY          UINT32_C(0x00000800)
#define FDCAN_IT_ERROR_PASSIVE          UINT32_C(0x00800000)
#define FDCAN_IT_ERROR_WARNING          UINT32_C(0x01000000)
#define FDCAN_IT_BUS_OFF                UINT32_C(0x02000000)

#define FDCAN_FLAG_RX_FIFO0_NEW_MESSAGE  FDCAN_IT_RX_FIFO0_NEW_MESSAGE
#define FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST FDCAN_IT_RX_FIFO0_MESSAGE_LOST
#define FDCAN_FLAG_TX_COMPLETE           FDCAN_IT_TX_COMPLETE
#define FDCAN_FLAG_TX_FIFO_EMPTY         FDCAN_IT_TX_FIFO_EMPTY
#define FDCAN_FLAG_ERROR_PASSIVE         FDCAN_IT_ERROR_PASSIVE
#define FDCAN_FLAG_ERROR_WARNING         FDCAN_IT_ERROR_WARNING
#define FDCAN_FLAG_BUS_OFF               FDCAN_IT_BUS_OFF

#define HAL_FDCAN_STATE_RESET 0u
#define HAL_FDCAN_STATE_READY 1u
#define HAL_FDCAN_STATE_BUSY  2u

typedef struct
{
  uint32_t FrameFormat;
  uint32_t Mode;
  uint32_t AutoRetransmission;
  uint32_t TransmitPause;
  uint32_t ProtocolException;
  uint32_t NominalPrescaler;
  uint32_t NominalSyncJumpWidth;
  uint32_t NominalTimeSeg1;
  uint32_t NominalTimeSeg2;
  uint32_t DataPrescaler;
  uint32_t DataSyncJumpWidth;
  uint32_t DataTimeSeg1;
  uint32_t DataTimeSeg2;
  uint32_t MessageRAMOffset;
  uint32_t StdFiltersNbr;
  uint32_t ExtFiltersNbr;
  uint32_t RxFifo0ElmtsNbr;
  uint32_t RxFifo0ElmtSize;
  uint32_t RxFifo1ElmtsNbr;
  uint32_t RxFifo1ElmtSize;
  uint32_t RxBuffersNbr;
  uint32_t RxBufferSize;
  uint32_t TxEventsNbr;
  uint32_t TxBuffersNbr;
  uint32_t TxFifoQueueElmtsNbr;
  uint32_t TxFifoQueueMode;
  uint32_t TxElmtSize;
} FDCAN_InitTypeDef;

typedef struct
{
  uintptr_t StandardFilterSA;
  uintptr_t ExtendedFilterSA;
  uintptr_t RxFIFO0SA;
} FDCAN_MsgRamAddressTypeDef;

typedef struct
{
  FDCAN_GlobalTypeDef        *Instance;
  FDCAN_InitTypeDef           Init;
  FDCAN_MsgRamAddressTypeDef  msgRam;
  uint32_t                    State;
} FDCAN_HandleTypeDef;

typedef struct
{
  uint32_t Identifier;
  uint32_t IdType;
  uint32_t TxFrameType;
  uint32_t DataLength;
  uint32_t ErrorStateIndicator;
  uint32_t BitRateSwitch;
  uint32_t FDFormat;
  uint32_t TxEventFifoControl;
  uint32_t MessageMarker;
} FDCAN_TxHeaderTypeDef;

typedef struct
{
  uint32_t IdType;
  uint32_t FilterIndex;
  uint32_t FilterType;
  uint32_t FilterConfig;
  uint32_t FilterID1;
  uint32_t FilterID2;
} FDCAN_FilterTypeDef;

typedef struct
{
  uint32_t LastErrorCode;
  uint32_t DataLastErrorCode;
  uint32_t Warning;
  uint32_t ErrorPassive;
  uint32_t BusOff;
  uint32_t TDCvalue;
} FDCAN_ProtocolStatusTypeDef;

typedef struct
{
  uint32_t TxErrorCnt;
  uint32_t RxErrorCnt;
} FDCAN_ErrorCountersTypeDef;

HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef *hfdcan);
HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef *hfdcan);
HAL_StatusTypeDef HAL_FDCAN_Stop(FDCAN_HandleTypeDef *hfdcan);
HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef *hfdcan,
                                               uint32_t non_std, uint32_t non_ext,
                                               uint32_t rem_std, uint32_t rem_ext);
HAL_StatusTypeDef HAL_FDCAN_ConfigRxFifoOverwrite(FDCAN_HandleTypeDef *hfdcan,
                                                  uint32_t fifo, uint32_t mode);
HAL_StatusTypeDef HAL_FDCAN_EnableISOMode(FDCAN_HandleTypeDef *hfdcan);
HAL_StatusTypeDef HAL_FDCAN_DisableISOMode(FDCAN_HandleTypeDef *hfdcan);
HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef *hfdcan,
                                                      uint32_t off, uint32_t filt);
HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef *hfdcan);
HAL_StatusTypeDef HAL_FDCAN_DisableTxDelayCompensation(FDCAN_HandleTypeDef *hfdcan);
HAL_StatusTypeDef HAL_FDCAN_ConfigTimestampCounter(FDCAN_HandleTypeDef *hfdcan, uint32_t presc);
HAL_StatusTypeDef HAL_FDCAN_EnableTimestampCounter(FDCAN_HandleTypeDef *hfdcan, uint32_t mode);
HAL_StatusTypeDef HAL_FDCAN_ConfigInterruptLines(FDCAN_HandleTypeDef *hfdcan,
                                                 uint32_t it, uint32_t line);
HAL_StatusTypeDef HAL_FDCAN_ActivateNotification(FDCAN_HandleTypeDef *hfdcan,
                                                 uint32_t it, uint32_t tx_bufs);
HAL_StatusTypeDef HAL_FDCAN_DeactivateNotification(FDCAN_HandleTypeDef *hfdcan, uint32_t it);
HAL_StatusTypeDef HAL_FDCAN_AbortTxRequest(FDCAN_HandleTypeDef *hfdcan, uint32_t bufs);
uint32_t          HAL_FDCAN_GetTxFifoFreeLevel(const FDCAN_HandleTypeDef *hfdcan);
HAL_StatusTypeDef HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *hfdcan,
                                                const FDCAN_TxHeaderTypeDef *hdr,
                                                const uint8_t *data);
uint32_t          HAL_FDCAN_GetLatestTxFifoQRequestBuffer(const FDCAN_HandleTypeDef *hfdcan);
HAL_StatusTypeDef HAL_FDCAN_ConfigFilter(FDCAN_HandleTypeDef *hfdcan,
                                         const FDCAN_FilterTypeDef *filter);
HAL_StatusTypeDef HAL_FDCAN_GetProtocolStatus(const FDCAN_HandleTypeDef *hfdcan,
                                              FDCAN_ProtocolStatusTypeDef *psr);
HAL_StatusTypeDef HAL_FDCAN_GetErrorCounters(const FDCAN_HandleTypeDef *hfdcan,
                                             FDCAN_ErrorCountersTypeDef *ecr);

/* ==================== MDMA ==================== */
typedef struct
{
  MDMA_Channel_TypeDef *Instance;
} MDMA_HandleTypeDef;

void HAL_MDMA_IRQHandler(MDMA_HandleTypeDef *hmdma);

/* ==================== DMA ==================== */
#define DMA_PERIPH_TO_MEMORY  0u
#define DMA_PINC_DISABLE      0u
#define DMA_MINC_ENABLE       1u
#define DMA_PDATAALIGN_BYTE   0u
#define DMA_MDATAALIGN_BYTE   0u
#define DMA_NORMAL            0u
#define DMA_FIFOMODE_DISABLE  0u

#define DMA_PRIORITY_LOW       UINT32_C(0x00000000)
#define DMA_PRIORITY_MEDIUM    UINT32_C(0x00010000)
#define DMA_PRIORITY_HIGH      UINT32_C(0x00020000)
#define DMA_PRIORITY_VERY_HIGH UINT32_C(0x00030000)

#define IS_DMA_PRIORITY(p)     (((p) == DMA_PRIORITY_LOW) || \
                                ((p) == DMA_PRIORITY_MEDIUM) || \
                                ((p) == DMA_PRIORITY_HIGH) || \
                                ((p) == DMA_PRIORITY_VERY_HIGH))
#define IS_DMA_REQUEST(r)      ((r) <= UINT32_C(137))
#define IS_BDMA_REQUEST(r)     ((r) <= UINT32_C(17))

#define DMA_IT_TC             UINT32_C(0x00000010)
#define DMA_IT_HT             UINT32_C(0x00000008)
#define DMA_IT_TE             UINT32_C(0x00000004)
#define DMA_IT_DME            UINT32_C(0x00000002)
#define DMA_IT_FE             UINT32_C(0x00000080)

#define DMA_REQUEST_DAC1_CH1  67u
#define DMA_REQUEST_DAC1_CH2  68u

typedef struct
{
  uint32_t Request;
  uint32_t Direction;
  uint32_t PeriphInc;
  uint32_t MemInc;
  uint32_t PeriphDataAlignment;
  uint32_t MemDataAlignment;
  uint32_t Mode;
  uint32_t Priority;
  uint32_t FIFOMode;
} DMA_InitTypeDef;

typedef struct
{
  void            *Instance;
  DMA_InitTypeDef  Init;
  uint32_t         mock_flags;
  uint32_t         mock_it_mask;
} DMA_HandleTypeDef;

HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef *hdma);
HAL_StatusTypeDef HAL_DMA_DeInit(DMA_HandleTypeDef *hdma);

#define __HAL_BDMA_GET_GI_FLAG_INDEX(hdma)  ((void)(hdma), UINT32_C(0x01))
#define __HAL_DMA_GET_TC_FLAG_INDEX(hdma)   ((void)(hdma), UINT32_C(0x02))
#define __HAL_DMA_GET_HT_FLAG_INDEX(hdma)   ((void)(hdma), UINT32_C(0x04))
#define __HAL_DMA_GET_TE_FLAG_INDEX(hdma)   ((void)(hdma), UINT32_C(0x08))
#define __HAL_DMA_GET_DME_FLAG_INDEX(hdma)  ((void)(hdma), UINT32_C(0x10))
#define __HAL_DMA_GET_FE_FLAG_INDEX(hdma)   ((void)(hdma), UINT32_C(0x20))
#define __HAL_DMA_GET_FLAG(hdma, fl)        (((hdma)->mock_flags) & (fl))
#define __HAL_DMA_CLEAR_FLAG(hdma, fl)      do { (hdma)->mock_flags &= ~(fl); } while (0)
#define __HAL_DMA_ENABLE_IT(hdma, it)       do { (hdma)->mock_it_mask |= (it); } while (0)
#define __HAL_DMA_DISABLE_IT(hdma, it)      do { (hdma)->mock_it_mask &= ~(it); } while (0)
#define __HAL_DMA_GET_IT_SOURCE(hdma, it)   (((hdma)->mock_it_mask) & (it))

/* ==================== UART ==================== */
#define UART_PRESCALER_DIV1         0u
#define UART_PRESCALER_DIV2         1u
#define UART_PRESCALER_DIV4         2u
#define UART_PRESCALER_DIV6         3u
#define UART_PRESCALER_DIV8         4u
#define UART_PRESCALER_DIV10        5u
#define UART_PRESCALER_DIV12        6u
#define UART_PRESCALER_DIV16        7u
#define UART_PRESCALER_DIV32        8u
#define UART_PRESCALER_DIV64        9u
#define UART_PRESCALER_DIV128       10u
#define UART_PRESCALER_DIV256       11u
#define UART_WORDLENGTH_7B          0u
#define UART_WORDLENGTH_8B          1u
#define UART_WORDLENGTH_9B          2u
#define UART_STOPBITS_1             0u
#define UART_STOPBITS_1_5           1u
#define UART_STOPBITS_2             2u
#define UART_PARITY_NONE            0u
#define UART_PARITY_EVEN            1u
#define UART_PARITY_ODD             2u
#define UART_MODE_TX                1u
#define UART_MODE_RX                2u
#define UART_MODE_TX_RX             3u
#define UART_HWCONTROL_NONE         0u
#define UART_OVERSAMPLING_16        0u
#define UART_ONE_BIT_SAMPLE_DISABLE 0u
#define UART_TXFIFO_THRESHOLD_7_8   0u
#define UART_RXFIFO_THRESHOLD_3_4   0u

#define UART_FLAG_PE                UINT32_C(0x0001)
#define UART_FLAG_FE                UINT32_C(0x0002)
#define UART_FLAG_NE                UINT32_C(0x0004)
#define UART_FLAG_ORE               UINT32_C(0x0008)
#define UART_FLAG_IDLE              UINT32_C(0x0010)
#define UART_FLAG_TC                UINT32_C(0x0040)
#define UART_FLAG_TXE               UINT32_C(0x0080)
#define UART_FLAG_TXFT              UINT32_C(0x0100)

#define UART_CLEAR_PEF              UART_FLAG_PE
#define UART_CLEAR_FEF              UART_FLAG_FE
#define UART_CLEAR_NEF              UART_FLAG_NE
#define UART_CLEAR_OREF             UART_FLAG_ORE
#define UART_CLEAR_TCF              UART_FLAG_TC

#define UART_IT_RXFT                UINT32_C(0x0001)
#define UART_IT_RXNE                UINT32_C(0x0002)
#define UART_IT_IDLE                UINT32_C(0x0004)
#define UART_IT_PE                  UINT32_C(0x0008)
#define UART_IT_ERR                 UINT32_C(0x0010)
#define UART_IT_TXFT                UINT32_C(0x0020)
#define UART_IT_TXE                 UINT32_C(0x0040)
#define UART_IT_TC                  UINT32_C(0x0080)

#define UART_TXDATA_FLUSH_REQUEST   UINT32_C(0x0008)

typedef struct
{
  uint32_t BaudRate;
  uint32_t WordLength;
  uint32_t StopBits;
  uint32_t Parity;
  uint32_t Mode;
  uint32_t HwFlowCtl;
  uint32_t OverSampling;
  uint32_t OneBitSampling;
  uint32_t ClockPrescaler;
} UART_InitTypeDef;

typedef struct
{
  uint32_t AdvFeatureInit;
} UART_AdvFeatureInitTypeDef;

typedef struct
{
  USART_TypeDef             *Instance;
  UART_InitTypeDef           Init;
  UART_AdvFeatureInitTypeDef AdvancedInit;
} UART_HandleTypeDef;

HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UART_DeInit(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UARTEx_SetTxFifoThreshold(UART_HandleTypeDef *huart, uint32_t th);
HAL_StatusTypeDef HAL_UARTEx_SetRxFifoThreshold(UART_HandleTypeDef *huart, uint32_t th);
HAL_StatusTypeDef HAL_UARTEx_EnableFifoMode(UART_HandleTypeDef *huart);
HAL_StatusTypeDef HAL_UARTEx_DisableFifoMode(UART_HandleTypeDef *huart);

#define __HAL_UART_GET_FLAG(h, f)      ((((h)->Instance->ISR) & (f)) != 0u)
#define __HAL_UART_CLEAR_FLAG(h, f)    do { (h)->Instance->ISR &= ~(f); } while (0)
#define __HAL_UART_CLEAR_IDLEFLAG(h)   do { (h)->Instance->ISR &= ~UART_FLAG_IDLE; } while (0)
#define __HAL_UART_ENABLE_IT(h, it)    do { (h)->Instance->CR1 |= (it); } while (0)
#define __HAL_UART_DISABLE_IT(h, it)   do { (h)->Instance->CR1 &= ~(it); } while (0)
#define __HAL_UART_GET_IT_SOURCE(h, it) ((((h)->Instance->CR1) & (it)) != 0u ? SET : RESET)
#define __HAL_UART_SEND_REQ(h, req)    ((void)(h), (void)(req))

/* ==================== SPI ==================== */
#define SPI_BAUDRATEPRESCALER_2                 0u
#define SPI_BAUDRATEPRESCALER_4                 1u
#define SPI_BAUDRATEPRESCALER_8                 2u
#define SPI_BAUDRATEPRESCALER_16                3u
#define SPI_BAUDRATEPRESCALER_32                4u
#define SPI_BAUDRATEPRESCALER_64                5u
#define SPI_BAUDRATEPRESCALER_128               6u
#define SPI_BAUDRATEPRESCALER_256               7u
#define SPI_MODE_MASTER                         1u
#define SPI_DIRECTION_2LINES                    0u
#define SPI_DATASIZE_8BIT                       7u
#define SPI_POLARITY_LOW                        0u
#define SPI_POLARITY_HIGH                       1u
#define SPI_PHASE_1EDGE                         0u
#define SPI_PHASE_2EDGE                         1u
#define SPI_NSS_SOFT                            1u
#define SPI_FIRSTBIT_MSB                        0u
#define SPI_FIRSTBIT_LSB                        1u
#define SPI_TIMODE_DISABLE                      0u
#define SPI_CRCCALCULATION_DISABLE              0u
#define SPI_NSS_PULSE_DISABLE                   0u
#define SPI_NSS_POLARITY_LOW                    0u
#define SPI_FIFO_THRESHOLD_01DATA               0u
#define SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN 0u
#define SPI_MASTER_SS_IDLENESS_00CYCLE          0u
#define SPI_MASTER_INTERDATA_IDLENESS_00CYCLE   0u
#define SPI_MASTER_RX_AUTOSUSP_DISABLE          0u
#define SPI_MASTER_KEEP_IO_STATE_ENABLE         1u
#define SPI_IO_SWAP_DISABLE                     0u

typedef struct
{
  uint32_t Mode;
  uint32_t Direction;
  uint32_t DataSize;
  uint32_t CLKPolarity;
  uint32_t CLKPhase;
  uint32_t NSS;
  uint32_t BaudRatePrescaler;
  uint32_t FirstBit;
  uint32_t TIMode;
  uint32_t CRCCalculation;
  uint32_t CRCPolynomial;
  uint32_t NSSPMode;
  uint32_t NSSPolarity;
  uint32_t FifoThreshold;
  uint32_t TxCRCInitializationPattern;
  uint32_t RxCRCInitializationPattern;
  uint32_t MasterSSIdleness;
  uint32_t MasterInterDataIdleness;
  uint32_t MasterReceiverAutoSusp;
  uint32_t MasterKeepIOState;
  uint32_t IOSwap;
} SPI_InitTypeDef;

typedef struct
{
  SPI_TypeDef    *Instance;
  SPI_InitTypeDef Init;
} SPI_HandleTypeDef;

HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *hspi);
HAL_StatusTypeDef HAL_SPI_DeInit(SPI_HandleTypeDef *hspi);

/* ==================== RNG ==================== */
#define RNG_CED_ENABLE            0u
#define RNG_FLAG_DRDY             RNG_SR_DRDY
#define RNG_FLAG_CECS             RNG_SR_CECS
#define RNG_FLAG_SECS             RNG_SR_SECS
#define RNG_IT_CEI                RNG_SR_CEIS
#define RNG_IT_SEI                RNG_SR_SEIS
#define HAL_RNG_ERROR_NONE        UINT32_C(0x00)
#define HAL_RNG_ERROR_CLOCK       UINT32_C(0x01)
#define HAL_RNG_ERROR_SEED        UINT32_C(0x02)
#define HAL_RNG_ERROR_TIMEOUT     UINT32_C(0x04)
#define HAL_RNG_ERROR_BUSY        UINT32_C(0x08)

typedef struct
{
  uint32_t ClockErrorDetection;
} RNG_InitTypeDef;

typedef struct
{
  RNG_TypeDef    *Instance;
  RNG_InitTypeDef Init;
  uint32_t        RandomNumber;
  uint32_t        ErrorCode;
  uint8_t         Lock;
  uint8_t         State;
} RNG_HandleTypeDef;

#define __HAL_RNG_DISABLE(h)            do { (h)->Instance->CR = 0u; } while (0)
#define __HAL_RNG_RESET_HANDLE_STATE(h) do { (h)->State = 0u; } while (0)
#define __HAL_RNG_GET_FLAG(h, fl)       ((((h)->Instance->SR) & (fl)) != 0u ? SET : RESET)
#define __HAL_RNG_GET_IT(h, it)         ((((h)->Instance->SR) & (it)) != 0u ? SET : RESET)

HAL_StatusTypeDef HAL_RNG_Init(RNG_HandleTypeDef *hrng);
HAL_StatusTypeDef HAL_RNG_DeInit(RNG_HandleTypeDef *hrng);
HAL_StatusTypeDef HAL_RNG_GenerateRandomNumber(RNG_HandleTypeDef *hrng, uint32_t *random32bit);
uint32_t          HAL_RNG_GetError(const RNG_HandleTypeDef *hrng);

/* ==================== LTDC ==================== */
#define MAX_LAYER                        2u
#define LTDC_LAYER_1                     0u
#define LTDC_LAYER_2                     1u
#define LTDC_PIXEL_FORMAT_ARGB8888       0u
#define LTDC_PIXEL_FORMAT_RGB888         1u
#define LTDC_PIXEL_FORMAT_RGB565         2u
#define LTDC_PIXEL_FORMAT_ARGB1555       3u
#define LTDC_PIXEL_FORMAT_ARGB4444       4u
#define LTDC_BLENDING_FACTOR1_CA         0x400u
#define LTDC_BLENDING_FACTOR2_CA         0x005u
#define LTDC_BLENDING_FACTOR1_PAxCA      0x600u
#define LTDC_BLENDING_FACTOR2_PAxCA      0x007u
#define LTDC_HSPOLARITY_AL               0u
#define LTDC_HSPOLARITY_AH               1u
#define LTDC_VSPOLARITY_AL               0u
#define LTDC_VSPOLARITY_AH               1u
#define LTDC_DEPOLARITY_AL               0u
#define LTDC_DEPOLARITY_AH               1u
#define LTDC_PCPOLARITY_IPC              0u
#define LTDC_PCPOLARITY_IIPC             1u
#define LTDC_RELOAD_IMMEDIATE            LTDC_SRCR_IMR
#define LTDC_RELOAD_VERTICAL_BLANKING    LTDC_SRCR_VBR
#define LTDC_IT_LI                       UINT32_C(0x01)
#define LTDC_IT_FU                       UINT32_C(0x02)
#define LTDC_IT_TE                       UINT32_C(0x04)
#define LTDC_IT_RR                       UINT32_C(0x08)
#define LTDC_FLAG_LI                     LTDC_IT_LI
#define LTDC_FLAG_FU                     LTDC_IT_FU
#define LTDC_FLAG_TE                     LTDC_IT_TE
#define LTDC_FLAG_RR                     LTDC_IT_RR
#define HAL_LTDC_ERROR_NONE              0u

typedef struct
{
  uint8_t Blue;
  uint8_t Green;
  uint8_t Red;
} LTDC_ColorTypeDef;

typedef struct
{
  uint32_t          HSPolarity;
  uint32_t          VSPolarity;
  uint32_t          DEPolarity;
  uint32_t          PCPolarity;
  uint32_t          HorizontalSync;
  uint32_t          VerticalSync;
  uint32_t          AccumulatedHBP;
  uint32_t          AccumulatedVBP;
  uint32_t          AccumulatedActiveW;
  uint32_t          AccumulatedActiveH;
  uint32_t          TotalWidth;
  uint32_t          TotalHeigh;
  LTDC_ColorTypeDef Backcolor;
} LTDC_InitTypeDef;

typedef struct
{
  uint32_t          WindowX0;
  uint32_t          WindowX1;
  uint32_t          WindowY0;
  uint32_t          WindowY1;
  uint32_t          PixelFormat;
  uint32_t          Alpha;
  uint32_t          Alpha0;
  uint32_t          BlendingFactor1;
  uint32_t          BlendingFactor2;
  uint32_t          FBStartAdress;
  uint32_t          ImageWidth;
  uint32_t          ImageHeight;
  LTDC_ColorTypeDef Backcolor;
} LTDC_LayerCfgTypeDef;

typedef struct
{
  LTDC_TypeDef    *Instance;
  LTDC_InitTypeDef Init;
  uint32_t         ErrorCode;
  uint8_t          Lock;
  uint8_t          State;
} LTDC_HandleTypeDef;

#define LTDC_LAYER(hltdc, idx) (&((hltdc)->Instance->layers[(idx)]))
#define __HAL_LTDC_ENABLE(h)             do { (h)->Instance->GCR |= LTDC_GCR_LTDCEN; } while (0)
#define __HAL_LTDC_DISABLE(h)            do { (h)->Instance->GCR &= ~LTDC_GCR_LTDCEN; } while (0)
#define __HAL_LTDC_ENABLE_IT(h, it)      do { (h)->Instance->IER |= (it); } while (0)
#define __HAL_LTDC_DISABLE_IT(h, it)     do { (h)->Instance->IER &= ~(it); } while (0)
#define __HAL_LTDC_GET_IT_SOURCE(h, it)  (((h)->Instance->IER) & (it))
#define __HAL_LTDC_GET_FLAG(h, fl)       (((h)->Instance->ISR) & (fl))
#define __HAL_LTDC_CLEAR_FLAG(h, fl)     do { (h)->Instance->ISR &= ~(fl); (h)->Instance->ICR |= (fl); } while (0)
#define __HAL_LTDC_RESET_HANDLE_STATE(h) do { (h)->State = 0u; } while (0)

void h7_mock_ltdc_reload_immediate(LTDC_HandleTypeDef *hltdc);
#define __HAL_LTDC_RELOAD_IMMEDIATE_CONFIG(h) h7_mock_ltdc_reload_immediate(h)

HAL_StatusTypeDef HAL_LTDC_Init(LTDC_HandleTypeDef *hltdc);
HAL_StatusTypeDef HAL_LTDC_ConfigLayer_NoReload(LTDC_HandleTypeDef *hltdc,
                                                LTDC_LayerCfgTypeDef *cfg,
                                                uint32_t layer_idx);
HAL_StatusTypeDef HAL_LTDC_ConfigColorKeying_NoReload(LTDC_HandleTypeDef *hltdc,
                                                      uint32_t rgb,
                                                      uint32_t layer_idx);
HAL_StatusTypeDef HAL_LTDC_ProgramLineEvent(LTDC_HandleTypeDef *hltdc, uint32_t line);
HAL_StatusTypeDef HAL_LTDC_Reload(LTDC_HandleTypeDef *hltdc, uint32_t reload_type);

/* ==================== Internal FLASH ==================== */
#define FLASH_NB_32BITWORD_IN_FLASHWORD  8u
#define FLASH_TYPEERASE_SECTORS          0u
#define FLASH_BANK_1                     1u
#define FLASH_BANK_2                     2u
#define FLASH_VOLTAGE_RANGE_3            2u
#define FLASH_PSIZE_WORD                 2u
#define FLASH_TYPEPROGRAM_FLASHWORD      0u
#define FLASH_FLAG_EOP_BANK1             UINT32_C(0x00010000)
#define FLASH_FLAG_ALL_ERRORS_BANK1      UINT32_C(0x0FEF0000)
#define FLASH_FLAG_EOP_BANK2             UINT32_C(0x00010000)
#define FLASH_FLAG_ALL_ERRORS_BANK2      UINT32_C(0x0FEF0000)
#define FLASH_R_BASE                     UINT32_C(0x52002000)

typedef struct
{
  uint32_t TypeErase;
  uint32_t Banks;
  uint32_t Sector;
  uint32_t NbSectors;
  uint32_t VoltageRange;
} FLASH_EraseInitTypeDef;

HAL_StatusTypeDef HAL_FLASHEx_Unlock_Bank1(void);
HAL_StatusTypeDef HAL_FLASHEx_Unlock_Bank2(void);
HAL_StatusTypeDef HAL_FLASHEx_Lock_Bank1(void);
HAL_StatusTypeDef HAL_FLASHEx_Lock_Bank2(void);
HAL_StatusTypeDef HAL_FLASHEx_Erase(FLASH_EraseInitTypeDef *pEraseInit, uint32_t *SectorError);
HAL_StatusTypeDef HAL_FLASH_Program(uint32_t TypeProgram, uint32_t FlashAddress, uint32_t DataAddress);
uint32_t          HAL_FLASH_GetError(void);

#define __HAL_FLASH_CLEAR_FLAG_BANK1(fl) ((void)(fl))
#define __HAL_FLASH_CLEAR_FLAG_BANK2(fl) ((void)(fl))
#define __HAL_FLASH_SET_PSIZE(ps, bk)    ((void)(ps), (void)(bk))

/* ==================== ADC ==================== */
#define ADC_CLOCK_ASYNC_DIV2             0u
#define ADC_CLOCK_ASYNC_DIV1             1u
#define ADC_RESOLUTION_16B               0u
#define ADC_RESOLUTION_14B               1u
#define ADC_RESOLUTION_12B               2u
#define ADC_RESOLUTION_10B               3u
#define ADC_RESOLUTION_8B                4u
#define ADC_SCAN_DISABLE                 0u
#define ADC_SCAN_ENABLE                  1u
#define ADC_EOC_SINGLE_CONV              1u
#define ADC_SOFTWARE_START               0u
#define ADC_EXTERNALTRIGCONVEDGE_NONE    0u
#define ADC_OVR_DATA_OVERWRITTEN         1u
#define ADC_LEFTBITSHIFT_NONE            0u
#define ADC_CONVERSIONDATA_DR            0u
#define ADC_CONVERSIONDATA_DMA_ONESHOT   1u
#define ADC_CONVERSIONDATA_DMA_CIRCULAR  2u
#define ADC_CALIB_OFFSET                 0u
#define ADC_CALIB_OFFSET_LINEARITY       1u
#define ADC_SINGLE_ENDED                 0u
#define ADC_DIFFERENTIAL_ENDED           1u
#define ADC_OFFSET_NONE                  0u

#define ADC_REGULAR_RANK_1   1u
#define ADC_REGULAR_RANK_2   2u
#define ADC_REGULAR_RANK_3   3u
#define ADC_REGULAR_RANK_4   4u
#define ADC_REGULAR_RANK_5   5u
#define ADC_REGULAR_RANK_6   6u
#define ADC_REGULAR_RANK_7   7u
#define ADC_REGULAR_RANK_8   8u
#define ADC_REGULAR_RANK_9   9u
#define ADC_REGULAR_RANK_10  10u
#define ADC_REGULAR_RANK_11  11u
#define ADC_REGULAR_RANK_12  12u
#define ADC_REGULAR_RANK_13  13u
#define ADC_REGULAR_RANK_14  14u
#define ADC_REGULAR_RANK_15  15u
#define ADC_REGULAR_RANK_16  16u

#define ADC_CHANNEL_0        0u
#define ADC_CHANNEL_1        1u
#define ADC_CHANNEL_2        2u
#define ADC_CHANNEL_3        3u
#define ADC_CHANNEL_4        4u
#define ADC_CHANNEL_5        5u
#define ADC_CHANNEL_6        6u
#define ADC_CHANNEL_7        7u
#define ADC_CHANNEL_8        8u
#define ADC_CHANNEL_9        9u
#define ADC_CHANNEL_10       10u
#define ADC_CHANNEL_11       11u
#define ADC_CHANNEL_12       12u
#define ADC_CHANNEL_13       13u
#define ADC_CHANNEL_14       14u
#define ADC_CHANNEL_15       15u
#define ADC_CHANNEL_16       16u
#define ADC_CHANNEL_17       17u
#define ADC_CHANNEL_18       18u
#define ADC_CHANNEL_19       19u
#define ADC_CHANNEL_VREFINT  17u
#define ADC_CHANNEL_TEMPSENSOR 18u
#define ADC_CHANNEL_VBAT     19u

#define ADC_SAMPLETIME_1CYCLE_5    0u
#define ADC_SAMPLETIME_2CYCLES_5   1u
#define ADC_SAMPLETIME_8CYCLES_5   2u
#define ADC_SAMPLETIME_16CYCLES_5  3u
#define ADC_SAMPLETIME_32CYCLES_5  4u
#define ADC_SAMPLETIME_64CYCLES_5  5u
#define ADC_SAMPLETIME_387CYCLES_5 6u
#define ADC_SAMPLETIME_810CYCLES_5 7u

extern const uint16_t g_mock_vrefint_cal;
extern const uint16_t g_mock_ts_cal1;
extern const uint16_t g_mock_ts_cal2;
#define VREFINT_CAL_ADDR        (&g_mock_vrefint_cal)
#define VREFINT_CAL_VREF        3300u
#define TEMPSENSOR_CAL1_ADDR    (&g_mock_ts_cal1)
#define TEMPSENSOR_CAL2_ADDR    (&g_mock_ts_cal2)
#define TEMPSENSOR_CAL1_TEMP    30
#define TEMPSENSOR_CAL2_TEMP    130
#define TEMPSENSOR_CAL_VREFANALOG 3300

typedef struct
{
  uint32_t ClockPrescaler;
  uint32_t Resolution;
  uint32_t ScanConvMode;
  uint32_t EOCSelection;
  uint32_t LowPowerAutoWait;
  uint32_t ContinuousConvMode;
  uint32_t NbrOfConversion;
  uint32_t DiscontinuousConvMode;
  uint32_t NbrOfDiscConversion;
  uint32_t ExternalTrigConv;
  uint32_t ExternalTrigConvEdge;
  uint32_t ConversionDataManagement;
  uint32_t Overrun;
  uint32_t LeftBitShift;
  uint32_t OversamplingMode;
} ADC_InitTypeDef;

typedef struct
{
  uint32_t Channel;
  uint32_t Rank;
  uint32_t SamplingTime;
  uint32_t SingleDiff;
  uint32_t OffsetNumber;
  uint32_t Offset;
  uint32_t OffsetRightShift;
  uint32_t OffsetSignedSaturation;
} ADC_ChannelConfTypeDef;

typedef struct
{
  ADC_TypeDef    *Instance;
  ADC_InitTypeDef Init;
} ADC_HandleTypeDef;

HAL_StatusTypeDef HAL_ADC_Init(ADC_HandleTypeDef *hadc);
HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef *hadc, const ADC_ChannelConfTypeDef *cfg);
HAL_StatusTypeDef HAL_ADCEx_Calibration_Start(ADC_HandleTypeDef *hadc, uint32_t mode, uint32_t single_diff);

/* ==================== DAC ==================== */
#define DAC_CHANNEL_1              UINT32_C(0x00)
#define DAC_CHANNEL_2              UINT32_C(0x10)
#define DAC_ALIGN_12B_R            0u
#define DAC_TRIGGER_NONE           0u
#define DAC_TRIGGER_T1_TRGO        1u
#define DAC_TRIGGER_T2_TRGO        2u
#define DAC_TRIGGER_T4_TRGO        4u
#define DAC_TRIGGER_T5_TRGO        5u
#define DAC_TRIGGER_T6_TRGO        6u
#define DAC_TRIGGER_T7_TRGO        7u
#define DAC_TRIGGER_T8_TRGO        8u
#define DAC_TRIGGER_T15_TRGO       15u
#define DAC_SAMPLEANDHOLD_DISABLE  0u
#define DAC_SAMPLEANDHOLD_ENABLE   1u
#define DAC_OUTPUTBUFFER_ENABLE    0u
#define DAC_OUTPUTBUFFER_DISABLE   1u
#define DAC_CHIPCONNECT_EXTERNAL   0u
#define DAC_CHIPCONNECT_INTERNAL   1u
#define DAC_TRIMMING_FACTORY       0u
#define DAC_TRIMMING_USER          1u

#define DAC_CR_EN1                 UINT32_C(0x00000001)
#define DAC_CR_DMAEN1              UINT32_C(0x00001000)
#define DAC_CR_DMAUDRIE1           UINT32_C(0x00002000)
#define DAC_CR_EN2                 UINT32_C(0x00010000)
#define DAC_CR_DMAEN2              UINT32_C(0x10000000)
#define DAC_CR_DMAUDRIE2           UINT32_C(0x20000000)

#define DAC_IT_DMAUDR1             DAC_CR_DMAUDRIE1
#define DAC_IT_DMAUDR2             DAC_CR_DMAUDRIE2
#define DAC_FLAG_DMAUDR1           UINT32_C(0x00002000)
#define DAC_FLAG_DMAUDR2           UINT32_C(0x20000000)

#define HAL_DAC_STATE_RESET        0u
#define HAL_DAC_STATE_READY        1u

typedef struct
{
  uint32_t DAC_SampleTime;
  uint32_t DAC_HoldTime;
  uint32_t DAC_RefreshTime;
} DAC_SampleAndHoldConfTypeDef;

typedef struct
{
  uint32_t                     DAC_Trigger;
  uint32_t                     DAC_OutputBuffer;
  uint32_t                     DAC_ConnectOnChipPeripheral;
  uint32_t                     DAC_UserTrimming;
  uint32_t                     DAC_TrimmingValue;
  uint32_t                     DAC_SampleAndHold;
  DAC_SampleAndHoldConfTypeDef DAC_SampleAndHoldConfig;
} DAC_ChannelConfTypeDef;

typedef struct
{
  DAC_TypeDef *Instance;
  uint8_t      Lock;
  uint8_t      State;
} DAC_HandleTypeDef;

void h7_mock_dac_enable_it(DAC_HandleTypeDef *hdac, uint32_t it);
void h7_mock_dac_disable_it(DAC_HandleTypeDef *hdac, uint32_t it);
void h7_mock_dac_clear_flag(DAC_HandleTypeDef *hdac, uint32_t fl);
uint32_t h7_mock_dac_get_it_source(const DAC_HandleTypeDef *hdac, uint32_t it);
uint32_t h7_mock_dac_get_flag(const DAC_HandleTypeDef *hdac, uint32_t fl);

#define __HAL_DAC_ENABLE_IT(h, it)     h7_mock_dac_enable_it((h), (it))
#define __HAL_DAC_DISABLE_IT(h, it)    h7_mock_dac_disable_it((h), (it))
#define __HAL_DAC_CLEAR_FLAG(h, fl)    h7_mock_dac_clear_flag((h), (fl))
#define __HAL_DAC_GET_IT_SOURCE(h, it) h7_mock_dac_get_it_source((h), (it))
#define __HAL_DAC_GET_FLAG(h, fl)      h7_mock_dac_get_flag((h), (fl))

HAL_StatusTypeDef HAL_DAC_Init(DAC_HandleTypeDef *hdac);
HAL_StatusTypeDef HAL_DAC_DeInit(DAC_HandleTypeDef *hdac);
HAL_StatusTypeDef HAL_DAC_ConfigChannel(DAC_HandleTypeDef *hdac,
                                        const DAC_ChannelConfTypeDef *sConfig,
                                        uint32_t Channel);
HAL_StatusTypeDef HAL_DAC_Start(DAC_HandleTypeDef *hdac, uint32_t Channel);
HAL_StatusTypeDef HAL_DAC_Stop(DAC_HandleTypeDef *hdac, uint32_t Channel);
HAL_StatusTypeDef HAL_DAC_SetValue(DAC_HandleTypeDef *hdac, uint32_t Channel,
                                   uint32_t Alignment, uint32_t Data);
uint32_t          HAL_DAC_GetValue(const DAC_HandleTypeDef *hdac, uint32_t Channel);
HAL_StatusTypeDef HAL_DACEx_DualStart(DAC_HandleTypeDef *hdac);
HAL_StatusTypeDef HAL_DACEx_DualStop(DAC_HandleTypeDef *hdac);
HAL_StatusTypeDef HAL_DACEx_DualSetValue(DAC_HandleTypeDef *hdac, uint32_t Alignment,
                                         uint32_t Data1, uint32_t Data2);
HAL_StatusTypeDef HAL_DACEx_SelfCalibrate(DAC_HandleTypeDef *hdac,
                                          DAC_ChannelConfTypeDef *sConfig,
                                          uint32_t Channel);

/* ==================== RTC ==================== */
#define RTC_HOURFORMAT_24               0u
#define RTC_OUTPUT_DISABLE              0u
#define RTC_OUTPUT_POLARITY_HIGH        0u
#define RTC_OUTPUT_TYPE_OPENDRAIN       0u
#define RTC_OUTPUT_REMAP_NONE           0u
#define RTC_FORMAT_BIN                  0u
#define RTC_HOURFORMAT12_AM             0u
#define RTC_DAYLIGHTSAVING_NONE         0u
#define RTC_STOREOPERATION_RESET        0u
#define RTC_STOREOPERATION_SET          1u
#define RTC_ALARM_A                     1u
#define RTC_ALARM_B                     2u
#define RTC_IT_ALRA                     UINT32_C(0x1000)
#define RTC_IT_ALRB                     UINT32_C(0x2000)
#define RTC_FLAG_ALRAF                  UINT32_C(0x0100)
#define RTC_FLAG_ALRBF                  UINT32_C(0x0200)
#define RTC_ALARMMASK_NONE              UINT32_C(0x00)
#define RTC_ALARMMASK_SECONDS           UINT32_C(0x01)
#define RTC_ALARMMASK_MINUTES           UINT32_C(0x02)
#define RTC_ALARMMASK_HOURS             UINT32_C(0x04)
#define RTC_ALARMMASK_DATEWEEKDAY       UINT32_C(0x08)
#define RTC_ALARMMASK_ALL               UINT32_C(0x0F)
#define RTC_ALARMDATEWEEKDAYSEL_DATE    0u
#define RTC_ALARMDATEWEEKDAYSEL_WEEKDAY 1u
#define RTC_ALARMSUBSECONDMASK_ALL      0u
#define RTC_ALARMSUBSECONDMASK_NONE     15u
#define RTC_SMOOTHCALIB_PERIOD_32SEC    0u
#define RTC_SMOOTHCALIB_PLUSPULSES_SET   1u
#define RTC_SMOOTHCALIB_PLUSPULSES_RESET 0u
#define HAL_RTC_STATE_RESET             0u
#define HAL_RTC_STATE_READY             1u

typedef struct
{
  uint32_t HourFormat;
  uint32_t AsynchPrediv;
  uint32_t SynchPrediv;
  uint32_t OutPut;
  uint32_t OutPutPolarity;
  uint32_t OutPutType;
  uint32_t OutPutRemap;
} RTC_InitTypeDef;

typedef struct
{
  RTC_TypeDef    *Instance;
  RTC_InitTypeDef Init;
  uint8_t         Lock;
  uint8_t         State;
} RTC_HandleTypeDef;

typedef struct
{
  uint8_t  Hours;
  uint8_t  Minutes;
  uint8_t  Seconds;
  uint8_t  TimeFormat;
  uint32_t SubSeconds;
  uint32_t DayLightSaving;
  uint32_t StoreOperation;
} RTC_TimeTypeDef;

typedef struct
{
  uint8_t WeekDay;
  uint8_t Month;
  uint8_t Date;
  uint8_t Year;
} RTC_DateTypeDef;

typedef struct
{
  RTC_TimeTypeDef AlarmTime;
  uint32_t        AlarmMask;
  uint32_t        AlarmSubSecondMask;
  uint32_t        AlarmDateWeekDaySel;
  uint8_t         AlarmDateWeekDay;
  uint32_t        Alarm;
} RTC_AlarmTypeDef;

#define __HAL_RTC_WRITEPROTECTION_DISABLE(h) ((void)(h))
#define __HAL_RTC_WRITEPROTECTION_ENABLE(h)  ((void)(h))
#define __HAL_RTC_ALARMA_DISABLE(h)          ((void)(h))
#define __HAL_RTC_ALARMB_DISABLE(h)          ((void)(h))
#define __HAL_RTC_ALARM_DISABLE_IT(h, it)    ((void)(h), (void)(it))
#define __HAL_RTC_ALARM_CLEAR_FLAG(h, fl)    do { (h)->Instance->ISR &= ~(fl); } while (0)
#define __HAL_RTC_ALARM_GET_FLAG(h, fl)      (((h)->Instance->ISR) & (fl))
#define __HAL_RTC_ALARM_EXTI_CLEAR_FLAG()    ((void)0)
#define __HAL_RTC_IS_CALENDAR_INITIALIZED(h) (((h)->Instance->ISR) & UINT32_C(0x0010))

HAL_StatusTypeDef HAL_RTC_Init(RTC_HandleTypeDef *hrtc);
HAL_StatusTypeDef HAL_RTC_DeInit(RTC_HandleTypeDef *hrtc);
HAL_StatusTypeDef HAL_RTC_WaitForSynchro(RTC_HandleTypeDef *hrtc);
HAL_StatusTypeDef HAL_RTC_GetTime(const RTC_HandleTypeDef *hrtc, RTC_TimeTypeDef *t, uint32_t fmt);
HAL_StatusTypeDef HAL_RTC_GetDate(const RTC_HandleTypeDef *hrtc, RTC_DateTypeDef *d, uint32_t fmt);
HAL_StatusTypeDef HAL_RTC_SetTime(RTC_HandleTypeDef *hrtc, RTC_TimeTypeDef *t, uint32_t fmt);
HAL_StatusTypeDef HAL_RTC_SetDate(RTC_HandleTypeDef *hrtc, RTC_DateTypeDef *d, uint32_t fmt);
HAL_StatusTypeDef HAL_RTC_SetAlarm_IT(RTC_HandleTypeDef *hrtc, RTC_AlarmTypeDef *a, uint32_t fmt);
HAL_StatusTypeDef HAL_RTC_DeactivateAlarm(RTC_HandleTypeDef *hrtc, uint32_t alarm);
void              HAL_RTC_AlarmIRQHandler(RTC_HandleTypeDef *hrtc);
HAL_StatusTypeDef HAL_RTCEx_DisableBypassShadow(RTC_HandleTypeDef *hrtc);
uint32_t          HAL_RTCEx_BKUPRead(const RTC_HandleTypeDef *hrtc, uint32_t idx);
void              HAL_RTCEx_BKUPWrite(RTC_HandleTypeDef *hrtc, uint32_t idx, uint32_t val);
HAL_StatusTypeDef HAL_RTCEx_SetSmoothCalib(RTC_HandleTypeDef *hrtc,
                                           uint32_t period, uint32_t plus, uint32_t minus);

#endif /* __H7_MOCK_STM32H7XX_HAL_H */
