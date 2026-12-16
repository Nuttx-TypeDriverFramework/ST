#ifndef __H7_MOCK_STM32H7_CMSIS_H
#define __H7_MOCK_STM32H7_CMSIS_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifndef USE_HAL_DRIVER
#  define USE_HAL_DRIVER 1
#endif

#ifndef HAL_MDMA_MODULE_ENABLED
#  define HAL_MDMA_MODULE_ENABLED 1
#endif

#ifndef __NVIC_PRIO_BITS
#  define __NVIC_PRIO_BITS 4u
#endif

#define SET_BIT(REG, BIT)     ((REG) |= (BIT))
#define CLEAR_BIT(REG, BIT)   ((REG) &= ~(BIT))
#define READ_BIT(REG, BIT)    ((REG) & (BIT))
#define CLEAR_REG(REG)        ((REG) = 0u)
#define WRITE_REG(REG, VAL)   ((REG) = (VAL))
#define READ_REG(REG)         ((REG))
#define MODIFY_REG(REG, CLEARMASK, SETMASK) \
  WRITE_REG((REG), (((READ_REG(REG)) & (~(CLEARMASK))) | (SETMASK)))

static inline void __NOP(void) {}
static inline void __DSB(void) {}
static inline void __ISB(void) {}

typedef enum
{
  EXTI0_IRQn         = 6,
  EXTI1_IRQn         = 7,
  EXTI2_IRQn         = 8,
  EXTI3_IRQn         = 9,
  EXTI4_IRQn         = 10,
  DMA1_Stream0_IRQn  = 11,
  DMA1_Stream1_IRQn  = 12,
  DMA1_Stream2_IRQn  = 13,
  DMA1_Stream3_IRQn  = 14,
  DMA1_Stream4_IRQn  = 15,
  DMA1_Stream5_IRQn  = 16,
  DMA1_Stream6_IRQn  = 17,
  ADC_IRQn           = 18,
  FDCAN1_IT0_IRQn    = 19,
  FDCAN2_IT0_IRQn    = 20,
  EXTI9_5_IRQn       = 23,
  USART1_IRQn        = 37,
  EXTI15_10_IRQn     = 40,
  RTC_Alarm_IRQn     = 41,
  DMA1_Stream7_IRQn  = 47,
  TIM6_DAC_IRQn      = 54,
  DMA2_Stream0_IRQn  = 56,
  DMA2_Stream1_IRQn  = 57,
  DMA2_Stream2_IRQn  = 58,
  DMA2_Stream3_IRQn  = 59,
  DMA2_Stream4_IRQn  = 60,
  DMA2_Stream5_IRQn  = 68,
  DMA2_Stream6_IRQn  = 69,
  DMA2_Stream7_IRQn  = 70,
  OTG_HS_IRQn        = 77,
  LTDC_IRQn          = 88,
  LTDC_ER_IRQn       = 89,
  OTG_FS_IRQn        = 101,
  MDMA_IRQn          = 122,
  ADC3_IRQn          = 127,
  BDMA_Channel0_IRQn = 129,
  BDMA_Channel1_IRQn = 130,
  BDMA_Channel2_IRQn = 131,
  BDMA_Channel3_IRQn = 132,
  BDMA_Channel4_IRQn = 133,
  BDMA_Channel5_IRQn = 134,
  BDMA_Channel6_IRQn = 135,
  BDMA_Channel7_IRQn = 136,
  FDCAN3_IT0_IRQn    = 159
} IRQn_Type;

#define DMA1_Stream0_IRQn  DMA1_Stream0_IRQn
#define FMC_R_BASE         UINT32_C(0x52004000)

void NVIC_SetPendingIRQ(IRQn_Type irqn);

typedef enum
{
  RESET = 0u,
  SET   = 1u
} FlagStatus, ITStatus;

typedef enum
{
  DISABLE = 0u,
  ENABLE  = 1u
} FunctionalState;

/* ---------- GPIO ---------- */
typedef struct
{
  volatile uint32_t MODER;
  volatile uint32_t ODR;
  volatile uint32_t BSRR;
} GPIO_TypeDef;

/* ---------- FDCAN ---------- */
typedef struct
{
  volatile uint32_t CCCR;
  volatile uint32_t PSR;
  volatile uint32_t IR;
  volatile uint32_t IE;
  volatile uint32_t ILE;
  volatile uint32_t TXBC;
  volatile uint32_t TXBRP;
  volatile uint32_t TXBTO;
  volatile uint32_t TXBCF;
  volatile uint32_t TXBTIE;
  volatile uint32_t RXF0S;
  volatile uint32_t RXF0A;
} FDCAN_GlobalTypeDef;

#define FDCAN_CCCR_INIT       UINT32_C(0x00000001)
#define FDCAN_TXBC_TFQM       UINT32_C(0x40000000)
#define FDCAN_PSR_LEC_Pos     0U
#define FDCAN_PSR_LEC_Msk     UINT32_C(0x00000007)
#define FDCAN_PSR_LEC         FDCAN_PSR_LEC_Msk
#define FDCAN_PSR_EP          UINT32_C(0x00000020)
#define FDCAN_PSR_EW          UINT32_C(0x00000040)
#define FDCAN_PSR_BO          UINT32_C(0x00000080)
#define FDCAN_PSR_DLEC_Pos    8U
#define FDCAN_PSR_DLEC_Msk    UINT32_C(0x00000700)
#define FDCAN_PSR_DLEC        FDCAN_PSR_DLEC_Msk
#define FDCAN_PSR_TDCV_Pos    16U
#define FDCAN_PSR_TDCV_Msk    UINT32_C(0x007F0000)
#define FDCAN_PSR_TDCV        FDCAN_PSR_TDCV_Msk
#define FDCAN_RXF0S_F0FL_Pos  0u
#define FDCAN_RXF0S_F0FL      UINT32_C(0x0000007F)
#define FDCAN_RXF0S_F0GI_Pos  8u
#define FDCAN_RXF0S_F0GI      UINT32_C(0x00003F00)
#define FDCAN_IR_MASK         UINT32_C(0x3FFFFFFF)

/* ---------- MDMA ---------- */
typedef struct
{
  volatile uint32_t GISR0;
} MDMA_TypeDef;

typedef struct
{
  volatile uint32_t CISR;
  volatile uint32_t CIFCR;
  volatile uint32_t CESR;
  volatile uint32_t CCR;
} MDMA_Channel_TypeDef;

#define MDMA_CCR_EN           UINT32_C(0x00000001)
#define MDMA_IT_TE            UINT32_C(0x00000002)
#define MDMA_IT_CTC           UINT32_C(0x00000004)
#define MDMA_IT_BRT           UINT32_C(0x00000008)
#define MDMA_IT_BT            UINT32_C(0x00000010)
#define MDMA_IT_BFTC          UINT32_C(0x00000020)

#define MDMA_FLAG_TE          UINT32_C(0x00000001)
#define MDMA_FLAG_CTC         UINT32_C(0x00000002)
#define MDMA_FLAG_BRT         UINT32_C(0x00000004)
#define MDMA_FLAG_BT          UINT32_C(0x00000008)
#define MDMA_FLAG_BFTC        UINT32_C(0x00000010)

/* ---------- DMA / BDMA (exact RM0433/RM0468 stream/channel strides) ---------- */
typedef struct
{
  volatile uint32_t CR;
  volatile uint32_t NDTR;
  volatile uint32_t PAR;
  volatile uint32_t M0AR;
  volatile uint32_t M1AR;
  volatile uint32_t FCR;
} DMA_Stream_TypeDef;

_Static_assert(sizeof(DMA_Stream_TypeDef) == 0x18u, "DMA stream stride");

typedef struct
{
  volatile uint32_t  LISR;
  volatile uint32_t  HISR;
  volatile uint32_t  LIFCR;
  volatile uint32_t  HIFCR;
  DMA_Stream_TypeDef streams[8];
} DMA_TypeDef;

typedef struct
{
  volatile uint32_t CCR;
  volatile uint32_t CNDTR;
  volatile uint32_t CPAR;
  volatile uint32_t CM0AR;
  volatile uint32_t CM1AR;
} BDMA_Channel_TypeDef;

_Static_assert(sizeof(BDMA_Channel_TypeDef) == 0x14u, "BDMA channel stride");

typedef struct
{
  volatile uint32_t    ISR;
  volatile uint32_t    IFCR;
  BDMA_Channel_TypeDef channels[8];
} BDMA_TypeDef;

/* ---------- USART ---------- */
typedef struct
{
  volatile uint32_t CR1;
  volatile uint32_t CR2;
  volatile uint32_t CR3;
  volatile uint32_t BRR;
  volatile uint32_t ISR;
  volatile uint32_t ICR;
  volatile uint32_t RDR;
  volatile uint32_t TDR;
  bool              is_lpuart;
} USART_TypeDef;

#define IS_LPUART_INSTANCE(inst) ((inst) != NULL && (inst)->is_lpuart)

/* ---------- SPI ---------- */
typedef struct
{
  volatile uint32_t CR1;
  volatile uint32_t CR2;
  volatile uint32_t CFG1;
  volatile uint32_t CFG2;
  volatile uint32_t IER;
  volatile uint32_t SR;
  volatile uint32_t IFCR;
  volatile uint32_t TXDR;
  volatile uint32_t RXDR;
} SPI_TypeDef;

/* ---------- RNG ---------- */
typedef struct
{
  volatile uint32_t CR;
  volatile uint32_t SR;
  volatile uint32_t DR;
} RNG_TypeDef;

#define RNG_SR_DRDY UINT32_C(0x00000001)
#define RNG_SR_CECS UINT32_C(0x00000002)
#define RNG_SR_SECS UINT32_C(0x00000004)
#define RNG_SR_CEIS UINT32_C(0x00000020)
#define RNG_SR_SEIS UINT32_C(0x00000040)

/* ---------- LTDC & GPV ---------- */
typedef struct
{
  volatile uint32_t CR;
  volatile uint32_t CFBLR;
  volatile uint32_t CKCR;
} LTDC_Layer_TypeDef;

typedef struct
{
  volatile uint32_t  GCR;
  volatile uint32_t  SRCR;
  volatile uint32_t  IER;
  volatile uint32_t  ISR;
  volatile uint32_t  ICR;
  LTDC_Layer_TypeDef layers[2];
} LTDC_TypeDef;

#define LTDC_GCR_LTDCEN         UINT32_C(0x00000001)
#define LTDC_SRCR_IMR           UINT32_C(0x00000001)
#define LTDC_SRCR_VBR           UINT32_C(0x00000002)
#define LTDC_LxCR_LEN           UINT32_C(0x00000001)
#define LTDC_LxCR_COLKEN        UINT32_C(0x00000002)
#define LTDC_LxCFBLR_CFBLL_Pos  0u
#define LTDC_LxCFBLR_CFBLL_Msk  UINT32_C(0x00001FFF)
#define LTDC_LxCFBLR_CFBP_Pos   16u
#define LTDC_LxCFBLR_CFBP_Msk   UINT32_C(0x1FFF0000)

typedef struct
{
  volatile uint32_t AXI_INI6_READ_QOS;
} GPV_TypeDef;

/* ---------- ADC ---------- */
typedef struct
{
  volatile uint32_t ISR;
  volatile uint32_t IER;
  volatile uint32_t CR;
  volatile uint32_t CFGR;
  volatile uint32_t PCSEL;
  volatile uint32_t PCSEL_RES0;
  volatile uint32_t DR;
  bool              enabled;
  bool              conv_ongoing;
  bool              stop_ongoing;
  bool              disable_ongoing;
} ADC_TypeDef;

typedef struct
{
  volatile uint32_t CCR;
} ADC_Common_TypeDef;

#define ADC_ISR_ADRDY UINT32_C(0x00000001)
#define ADC_ISR_EOC   UINT32_C(0x00000004)
#define ADC_ISR_EOS   UINT32_C(0x00000008)
#define ADC_ISR_OVR   UINT32_C(0x00000010)

/* ---------- DAC ---------- */
typedef struct
{
  volatile uint32_t CR;
  volatile uint32_t SR;
  volatile uint32_t DHR12R1;
  volatile uint32_t DHR12R2;
  volatile uint32_t DHR12RD;
  volatile uint32_t DOR1;
  volatile uint32_t DOR2;
} DAC_TypeDef;

/* ---------- RTC & TIM ---------- */
typedef struct
{
  volatile uint32_t TR;
  volatile uint32_t DR;
  volatile uint32_t CR;
  volatile uint32_t ISR;
  volatile uint32_t PRER;
  volatile uint32_t CALR;
  volatile uint32_t BKP[32];
} RTC_TypeDef;

typedef struct
{
  volatile uint32_t CR1;
  volatile uint32_t CR2;
} TIM_TypeDef;

/* ---------- SYSCFG ---------- */
typedef struct
{
  volatile uint32_t PMCR;
  volatile uint32_t PWRCR;
} SYSCFG_TypeDef;

#ifndef SYSCFG_PWRCR_ODEN
#  define SYSCFG_PWRCR_ODEN   UINT32_C(0x00000001)
#endif

/* ---------- CRS ---------- */
typedef struct
{
  volatile uint32_t CR;
  volatile uint32_t CFGR;
  volatile uint32_t ISR;
  volatile uint32_t ICR;
} CRS_TypeDef;

#define CRS_CR_CEN_Pos        (5U)
#define CRS_CR_CEN_Msk        (UINT32_C(0x1) << CRS_CR_CEN_Pos)
#define CRS_CR_CEN            CRS_CR_CEN_Msk
#define CRS_CR_AUTOTRIMEN_Pos (6U)
#define CRS_CR_AUTOTRIMEN_Msk (UINT32_C(0x1) << CRS_CR_AUTOTRIMEN_Pos)
#define CRS_CR_AUTOTRIMEN     CRS_CR_AUTOTRIMEN_Msk
#define CRS_CFGR_SYNCSRC_Pos  (28U)
#define CRS_CFGR_SYNCSRC_Msk  (UINT32_C(0x3) << CRS_CFGR_SYNCSRC_Pos)
#define CRS_CFGR_SYNCSRC      CRS_CFGR_SYNCSRC_Msk
#define CRS_CFGR_SYNCSRC_0    (UINT32_C(0x1) << CRS_CFGR_SYNCSRC_Pos)
#define CRS_CFGR_SYNCSRC_1    (UINT32_C(0x2) << CRS_CFGR_SYNCSRC_Pos)

/* ---------- FMC SDRAM (Bank 5/6) ---------- */
typedef struct
{
  volatile uint32_t SDCR[2];
  volatile uint32_t SDTR[2];
  volatile uint32_t SDRTR;
} FMC_Bank5_6_TypeDef;

#define FMC_SDRTR_CRE         UINT32_C(0x00000001)
#define FMC_SDRTR_COUNT       UINT32_C(0x00003FFE)
#define FMC_SDRTR_REIE        UINT32_C(0x00004000)

/* ---------- RCC BDCR mask ---------- */
#define RCC_BDCR_RTCSEL UINT32_C(0x00000300)

/* ---------- Mock Peripheral Instances (defined in h7_mock_platform.c) ---------- */
extern FDCAN_GlobalTypeDef  g_mock_fdcan1;
extern FDCAN_GlobalTypeDef  g_mock_fdcan2;
extern FDCAN_GlobalTypeDef  g_mock_fdcan3;
extern MDMA_TypeDef         g_mock_mdma;
extern MDMA_Channel_TypeDef g_mock_mdma_ch[16];
extern DMA_TypeDef          g_mock_dma1;
extern DMA_TypeDef          g_mock_dma2;
extern BDMA_TypeDef         g_mock_bdma;
extern RNG_TypeDef          g_mock_rng;
extern LTDC_TypeDef         g_mock_ltdc;
extern GPV_TypeDef          g_mock_gpv;
extern ADC_TypeDef          g_mock_adc1;
extern ADC_TypeDef          g_mock_adc2;
extern ADC_TypeDef          g_mock_adc3;
extern ADC_Common_TypeDef   g_mock_adc12_common;
extern ADC_Common_TypeDef   g_mock_adc3_common;
extern DAC_TypeDef          g_mock_dac1;
extern RTC_TypeDef          g_mock_rtc;
extern SYSCFG_TypeDef       g_mock_syscfg;
extern CRS_TypeDef          g_mock_crs;
extern FMC_Bank5_6_TypeDef  g_mock_fmc_sdram;

#define FDCAN1         (&g_mock_fdcan1)
#define FDCAN2         (&g_mock_fdcan2)
#define FDCAN3         (&g_mock_fdcan3)
#define MDMA           (&g_mock_mdma)
#define MDMA_Channel0  (&g_mock_mdma_ch[0])
#define MDMA_Channel1  (&g_mock_mdma_ch[1])
#define MDMA_Channel2  (&g_mock_mdma_ch[2])
#define MDMA_Channel3  (&g_mock_mdma_ch[3])
#define MDMA_Channel4  (&g_mock_mdma_ch[4])
#define MDMA_Channel5  (&g_mock_mdma_ch[5])
#define MDMA_Channel6  (&g_mock_mdma_ch[6])
#define MDMA_Channel7  (&g_mock_mdma_ch[7])
#define MDMA_Channel8  (&g_mock_mdma_ch[8])
#define MDMA_Channel9  (&g_mock_mdma_ch[9])
#define MDMA_Channel10 (&g_mock_mdma_ch[10])
#define MDMA_Channel11 (&g_mock_mdma_ch[11])
#define MDMA_Channel12 (&g_mock_mdma_ch[12])
#define MDMA_Channel13 (&g_mock_mdma_ch[13])
#define MDMA_Channel14 (&g_mock_mdma_ch[14])
#define MDMA_Channel15 (&g_mock_mdma_ch[15])
#define DMA1_BASE      ((uintptr_t)&g_mock_dma1)
#define DMA2_BASE      ((uintptr_t)&g_mock_dma2)
#define BDMA_BASE      ((uintptr_t)&g_mock_bdma)
#define RNG            (&g_mock_rng)
#define LTDC           (&g_mock_ltdc)
#define GPV            (&g_mock_gpv)
#define ADC1           (&g_mock_adc1)
#define ADC2           (&g_mock_adc2)
#define ADC3           (&g_mock_adc3)
#define DAC1           (&g_mock_dac1)
#define RTC            (&g_mock_rtc)
#ifndef SYSCFG
#  define SYSCFG       (&g_mock_syscfg)
#endif
#ifndef CRS
#  define CRS          (&g_mock_crs)
#endif
#ifndef FMC_Bank5_6_R
#  define FMC_Bank5_6_R (&g_mock_fmc_sdram)
#endif

#endif /* __H7_MOCK_STM32H7_CMSIS_H */
