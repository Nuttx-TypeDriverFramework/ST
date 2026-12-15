#ifndef __H7_MOCK_STM32H7XX_LL_SDMMC_H
#define __H7_MOCK_STM32H7XX_LL_SDMMC_H

#include <stm32h7_cmsis.h>
#include <stdint.h>

#ifndef H7_MOCK_CUSTOM_SDMMC_TYPEDEF
typedef struct
{
  volatile uint32_t POWER;
  volatile uint32_t CLKCR;
  volatile uint32_t ARG;
  volatile uint32_t CMD;
  volatile uint32_t RESPCMD;
  volatile uint32_t RESP1;
  volatile uint32_t RESP2;
  volatile uint32_t RESP3;
  volatile uint32_t RESP4;
  volatile uint32_t DTIMER;
  volatile uint32_t DLEN;
  volatile uint32_t DCTRL;
  volatile uint32_t DCOUNT;
  volatile uint32_t STA;
  volatile uint32_t ICR;
  volatile uint32_t MASK;
  volatile uint32_t IDMACTRL;
  volatile uint32_t IDMABASE0;
  volatile uint32_t FIFO;
} SDMMC_TypeDef;
#endif

#define SDMMC_MAX_DATA_LENGTH          UINT32_C(0x01FFFFFF)
#define SDMMC_IDMA_IDMAEN              UINT32_C(0x00000001)
#define SDMMC_DISABLE_IDMA             UINT32_C(0x00000000)
#define SDMMC_ENABLE_IDMA_SINGLE_BUFF  SDMMC_IDMA_IDMAEN
#define SDMMC_DCTRL_DTEN               (UINT32_C(1) << 0)
#define SDMMC_DCTRL_DTDIR              (UINT32_C(1) << 1)
#define SDMMC_DCTRL_DTMODE             (UINT32_C(3) << 2)
#define SDMMC_DCTRL_DBLOCKSIZE         (UINT32_C(0xF) << 4)
#define SDMMC_DCTRL_FIFORST            (UINT32_C(1) << 13)
#define SDMMC_CLKCR_BUSSPEED           (UINT32_C(1) << 19)
#define SDMMC_CMD_CMDTRANS             (UINT32_C(1) << 6)
#define SDMMC_CMD_CMDSTOP              (UINT32_C(1) << 7)
#define SDMMC_CMD_WAITRESP_0           (UINT32_C(1) << 8)
#define SDMMC_CMD_CPSMEN               (UINT32_C(1) << 12)
#define SDMMC_CMD_STOP_TRANSMISSION    UINT32_C(12)
#define SDMMC_POWER_PWRCTRL            UINT32_C(0x00000003)

#define SDMMC_FLAG_CCRCFAIL            (UINT32_C(1) << 0)
#define SDMMC_FLAG_DCRCFAIL            (UINT32_C(1) << 1)
#define SDMMC_FLAG_CTIMEOUT            (UINT32_C(1) << 2)
#define SDMMC_FLAG_DTIMEOUT            (UINT32_C(1) << 3)
#define SDMMC_FLAG_TXUNDERR            (UINT32_C(1) << 4)
#define SDMMC_FLAG_RXOVERR             (UINT32_C(1) << 5)
#define SDMMC_FLAG_CMDREND             (UINT32_C(1) << 6)
#define SDMMC_FLAG_CMDSENT             (UINT32_C(1) << 7)
#define SDMMC_FLAG_DATAEND             (UINT32_C(1) << 8)
#define SDMMC_FLAG_DHOLD               (UINT32_C(1) << 9)
#define SDMMC_FLAG_DBCKEND             (UINT32_C(1) << 10)
#define SDMMC_FLAG_DABORT              (UINT32_C(1) << 11)
#define SDMMC_FLAG_DPSMACT             (UINT32_C(1) << 12)
#define SDMMC_FLAG_CMDACT              (UINT32_C(1) << 13)
#define SDMMC_FLAG_TXFIFOHE            (UINT32_C(1) << 14)
#define SDMMC_FLAG_RXFIFOHF            (UINT32_C(1) << 15)
#define SDMMC_FLAG_TXFIFOF             (UINT32_C(1) << 16)
#define SDMMC_FLAG_RXFIFOE             (UINT32_C(1) << 19)
#define SDMMC_FLAG_BUSYD0              (UINT32_C(1) << 20)
#define SDMMC_FLAG_BUSYD0END           (UINT32_C(1) << 21)
#define SDMMC_FLAG_SDIOIT              (UINT32_C(1) << 22)
#define SDMMC_FLAG_ACKFAIL             (UINT32_C(1) << 23)
#define SDMMC_FLAG_ACKTIMEOUT          (UINT32_C(1) << 24)
#define SDMMC_FLAG_VSWEND              (UINT32_C(1) << 25)
#define SDMMC_FLAG_CKSTOP              (UINT32_C(1) << 26)
#define SDMMC_STA_IDMATE               (UINT32_C(1) << 27)
#define SDMMC_FLAG_IDMATE              SDMMC_STA_IDMATE
#define SDMMC_FLAG_IDMABTC             (UINT32_C(1) << 28)

#define SDMMC_IT_DCRCFAIL              SDMMC_FLAG_DCRCFAIL
#define SDMMC_IT_DTIMEOUT              SDMMC_FLAG_DTIMEOUT
#define SDMMC_IT_TXUNDERR              SDMMC_FLAG_TXUNDERR
#define SDMMC_IT_RXOVERR               SDMMC_FLAG_RXOVERR
#define SDMMC_IT_DATAEND               SDMMC_FLAG_DATAEND
#define SDMMC_IT_TXFIFOHE              SDMMC_FLAG_TXFIFOHE
#define SDMMC_IT_RXFIFOHF              SDMMC_FLAG_RXFIFOHF
#define SDMMC_IT_BUSYD0END             SDMMC_FLAG_BUSYD0END
#define SDMMC_IT_IDMABTC               SDMMC_FLAG_IDMABTC

#define SDMMC_STATIC_CMD_FLAGS         (SDMMC_FLAG_CCRCFAIL | SDMMC_FLAG_CTIMEOUT | SDMMC_FLAG_CMDREND | SDMMC_FLAG_CMDSENT | SDMMC_FLAG_BUSYD0END)
#define SDMMC_STATIC_DATA_FLAGS        (SDMMC_FLAG_DCRCFAIL | SDMMC_FLAG_DTIMEOUT | SDMMC_FLAG_TXUNDERR | SDMMC_FLAG_RXOVERR | SDMMC_FLAG_DATAEND | SDMMC_FLAG_DHOLD | SDMMC_FLAG_DBCKEND | SDMMC_FLAG_DABORT | SDMMC_FLAG_IDMATE | SDMMC_FLAG_IDMABTC)
#define SDMMC_STATIC_FLAGS             (SDMMC_STATIC_CMD_FLAGS | SDMMC_STATIC_DATA_FLAGS | SDMMC_FLAG_SDIOIT | SDMMC_FLAG_ACKFAIL | SDMMC_FLAG_ACKTIMEOUT | SDMMC_FLAG_VSWEND | SDMMC_FLAG_CKSTOP)

#define SDMMC_CLOCK_EDGE_RISING                UINT32_C(0)
#define SDMMC_CLOCK_POWER_SAVE_DISABLE         UINT32_C(0)
#define SDMMC_CLOCK_POWER_SAVE_ENABLE          UINT32_C(1)
#define SDMMC_BUS_WIDE_1B                      UINT32_C(0)
#define SDMMC_BUS_WIDE_4B                      UINT32_C(1)
#define SDMMC_BUS_WIDE_8B                      UINT32_C(2)
#define SDMMC_HARDWARE_FLOW_CONTROL_ENABLE     UINT32_C(1)

#define SDMMC_DATABLOCK_SIZE_1B                UINT32_C(0)
#define SDMMC_DATABLOCK_SIZE_2B                UINT32_C(1)
#define SDMMC_DATABLOCK_SIZE_4B                UINT32_C(2)
#define SDMMC_DATABLOCK_SIZE_8B                UINT32_C(3)
#define SDMMC_DATABLOCK_SIZE_16B               UINT32_C(4)
#define SDMMC_DATABLOCK_SIZE_32B               UINT32_C(5)
#define SDMMC_DATABLOCK_SIZE_64B               UINT32_C(6)
#define SDMMC_DATABLOCK_SIZE_128B              UINT32_C(7)
#define SDMMC_DATABLOCK_SIZE_256B              UINT32_C(8)
#define SDMMC_DATABLOCK_SIZE_512B              UINT32_C(9)
#define SDMMC_DATABLOCK_SIZE_1024B             UINT32_C(10)
#define SDMMC_DATABLOCK_SIZE_2048B             UINT32_C(11)
#define SDMMC_DATABLOCK_SIZE_4096B             UINT32_C(12)
#define SDMMC_DATABLOCK_SIZE_8192B             UINT32_C(13)
#define SDMMC_DATABLOCK_SIZE_16384B            UINT32_C(14)

#define SDMMC_TRANSFER_DIR_TO_CARD             UINT32_C(0)
#define SDMMC_TRANSFER_DIR_TO_SDMMC            UINT32_C(1)
#define SDMMC_TRANSFER_MODE_BLOCK              UINT32_C(0)
#define SDMMC_DPSM_DISABLE                     UINT32_C(0)
#define SDMMC_WAIT_NO                          UINT32_C(0)
#define SDMMC_CPSM_ENABLE                      UINT32_C(1)
#define SDMMC_RESPONSE_NO                      UINT32_C(0)
#define SDMMC_RESPONSE_SHORT                   UINT32_C(1)
#define SDMMC_RESPONSE_LONG                    UINT32_C(3)
#define SDMMC_RESP1                            UINT32_C(0)
#define SDMMC_RESP2                            UINT32_C(1)
#define SDMMC_RESP3                            UINT32_C(2)
#define SDMMC_RESP4                            UINT32_C(3)

#define SDMMC_OCR_ADDR_OUT_OF_RANGE            UINT32_C(0x80000000)
#define SDMMC_OCR_ADDR_MISALIGNED              UINT32_C(0x40000000)
#define SDMMC_OCR_BLOCK_LEN_ERR                UINT32_C(0x20000000)
#define SDMMC_OCR_WRITE_PROT_VIOLATION         UINT32_C(0x04000000)
#define SDMMC_OCR_ERASE_RESET                  UINT32_C(0x00002000)
#define SDMMC_OCR_ERRORBITS                    UINT32_C(0xFDFFE008)

typedef struct
{
  uint32_t ClockEdge;
  uint32_t ClockPowerSave;
  uint32_t BusWide;
  uint32_t HardwareFlowControl;
  uint32_t ClockDiv;
} SDMMC_InitTypeDef;

typedef struct
{
  uint32_t Argument;
  uint32_t CmdIndex;
  uint32_t Response;
  uint32_t WaitForInterrupt;
  uint32_t CPSM;
} SDMMC_CmdInitTypeDef;

typedef struct
{
  uint32_t DataTimeOut;
  uint32_t DataLength;
  uint32_t DataBlockSize;
  uint32_t TransferDir;
  uint32_t TransferMode;
  uint32_t DPSM;
} SDMMC_DataInitTypeDef;

#ifndef H7_MOCK_CUSTOM_LL_SDMMC
#  define __SDMMC_GET_FLAG(inst, f)     (((inst)->STA & (f)) != 0u)
#  define __SDMMC_CLEAR_FLAG(inst, f)   do { (inst)->ICR |= (f); (inst)->STA &= ~(f); } while (0)
#  define __SDMMC_ENABLE_IT(inst, it)   ((inst)->MASK |= (it))
#  define __SDMMC_DISABLE_IT(inst, it)  ((inst)->MASK &= ~(it))
#  define __SDMMC_CMDTRANS_ENABLE(inst) ((inst)->CMD |= (UINT32_C(1) << 6))
#  define __SDMMC_CMDTRANS_DISABLE(inst) ((inst)->CMD &= ~(UINT32_C(1) << 6))
#  define __SDMMC_CMDSTOP_ENABLE(inst)  ((inst)->CMD |= (UINT32_C(1) << 7))
#  define __SDMMC_CMDSTOP_DISABLE(inst) ((inst)->CMD &= ~(UINT32_C(1) << 7))

static inline uint32_t SDMMC_Init(SDMMC_TypeDef *s, SDMMC_InitTypeDef i)
{
  s->CLKCR = i.ClockDiv | (i.BusWide << 14);
  return 0u;
}
static inline uint32_t SDMMC_PowerState_ON(SDMMC_TypeDef *s)  { s->POWER = 3u; return 0u; }
static inline uint32_t SDMMC_PowerState_OFF(SDMMC_TypeDef *s) { s->POWER = 0u; return 0u; }
static inline uint32_t SDMMC_GetPowerState(const SDMMC_TypeDef *s)
{
  return s->POWER & SDMMC_POWER_PWRCTRL;
}
static inline uint32_t SDMMC_SendCommand(SDMMC_TypeDef *s, SDMMC_CmdInitTypeDef *c)
{
  s->ARG = c->Argument;
  s->CMD = (s->CMD & UINT32_C(0xC0)) | c->CmdIndex;
  return 0u;
}
static inline uint32_t SDMMC_ConfigData(SDMMC_TypeDef *s, SDMMC_DataInitTypeDef *d)
{
  s->DTIMER = d->DataTimeOut;
  s->DLEN   = d->DataLength;
  s->DCTRL  = d->DataBlockSize << 4;
  return 0u;
}
static inline uint32_t SDMMC_ReadFIFO(SDMMC_TypeDef *s) { return s->FIFO; }
static inline uint32_t SDMMC_WriteFIFO(SDMMC_TypeDef *s, uint32_t *w)
{
  s->FIFO = *w;
  return 0u;
}
static inline uint32_t SDMMC_GetResponse(const SDMMC_TypeDef *s, uint32_t r)
{
  switch (r)
    {
      case SDMMC_RESP1: return s->RESP1;
      case SDMMC_RESP2: return s->RESP2;
      case SDMMC_RESP3: return s->RESP3;
      default:          return s->RESP4;
    }
}
static inline uint8_t SDMMC_GetCommandResponse(const SDMMC_TypeDef *s)
{
  return (uint8_t)s->RESPCMD;
}
#endif /* H7_MOCK_CUSTOM_LL_SDMMC */

#endif /* __H7_MOCK_STM32H7XX_LL_SDMMC_H */
