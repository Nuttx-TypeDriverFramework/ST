#ifndef __H7_MOCK_ARCH_CHIP_STM32H7_ETH_H
#define __H7_MOCK_ARCH_CHIP_STM32H7_ETH_H

#include <stm32h7xx_hal.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef MODIFY_REG
#  define MODIFY_REG(REG, CLEARMASK, SETMASK) \
     WRITE_REG((REG), (((READ_REG(REG)) & (~(CLEARMASK))) | (SETMASK)))
#endif

#ifndef __DMB
#  define __DMB() __DSB()
#endif

#ifndef __H7_MOCK_ETH_TYPEDEFS
#define __H7_MOCK_ETH_TYPEDEFS

#define ETH_TX_DESC_CNT              2U
#define ETH_RX_DESC_CNT              2U

typedef struct
{
  volatile uint32_t MACCR;
  volatile uint32_t MTLTQOMR;
  volatile uint32_t DMACCR;
  volatile uint32_t DMACTCR;
  volatile uint32_t DMACRCR;
  volatile uint32_t DMACTDLAR;
  volatile uint32_t DMACRDLAR;
  volatile uint32_t DMACTDTPR;
  volatile uint32_t DMACRDTPR;
  volatile uint32_t DMACTDRLR;
  volatile uint32_t DMACRDRLR;
  volatile uint32_t DMACIER;
  volatile uint32_t DMACSR;
  volatile uint32_t DMADSR;
} ETH_TypeDef;

typedef struct
{
  volatile uint32_t DESC0;
  volatile uint32_t DESC1;
  volatile uint32_t DESC2;
  volatile uint32_t DESC3;
  uint32_t          BackupAddr0;
  uint32_t          BackupAddr1;
} ETH_DMADescTypeDef;

typedef struct
{
  uint8_t            *MACAddr;
  uint32_t            MediaInterface;
  ETH_DMADescTypeDef *TxDesc;
  ETH_DMADescTypeDef *RxDesc;
  uint32_t            RxBuffLen;
} ETH_InitTypeDef;

typedef struct
{
  ETH_TypeDef    *Instance;
  ETH_InitTypeDef Init;
} ETH_HandleTypeDef;

typedef struct
{
  uint32_t Speed;
  uint32_t DuplexMode;
} ETH_MACConfigTypeDef;

typedef struct
{
  FunctionalState HashMulticast;
} ETH_MACFilterConfigTypeDef;

#define HAL_ETH_MII_MODE             UINT32_C(0x00000000)
#define HAL_ETH_RMII_MODE            UINT32_C(0x00000001)
#ifndef SYSCFG_ETH_MII
#  define SYSCFG_ETH_MII             UINT32_C(0x00000000)
#  define SYSCFG_ETH_RMII            UINT32_C(0x00800000)
#endif
#define ETH_SPEED_10M                UINT32_C(0x00000000)
#define ETH_SPEED_100M               UINT32_C(0x00004000)
#define ETH_HALFDUPLEX_MODE          UINT32_C(0x00000000)
#define ETH_FULLDUPLEX_MODE          UINT32_C(0x00002000)

#define ETH_MACCR_RE                 UINT32_C(0x00000001)
#define ETH_MACCR_TE                 UINT32_C(0x00000002)
#define ETH_MTLTQOMR_FTQ             UINT32_C(0x00000001)

#define ETH_DMACCR_DSL               UINT32_C(0x001C0000)
#define ETH_DMACCR_DSL_128BIT        UINT32_C(0x00100000)
#define ETH_DMACTCR_ST               UINT32_C(0x00000001)
#define ETH_DMACRCR_SR               UINT32_C(0x00000001)
#define ETH_DMADSR_RPS               UINT32_C(0x00000F00)
#define ETH_DMADSR_TPS               UINT32_C(0x0000F000)

#define ETH_DMACIER_TIE              UINT32_C(0x00000001)
#define ETH_DMACIER_RIE              UINT32_C(0x00000040)
#define ETH_DMACIER_RBUE             UINT32_C(0x00000080)
#define ETH_DMACIER_FBEE             UINT32_C(0x00001000)
#define ETH_DMACIER_AIE              UINT32_C(0x00004000)
#define ETH_DMACIER_NIE              UINT32_C(0x00008000)

#define ETH_DMACSR_TI                UINT32_C(0x00000001)
#define ETH_DMACSR_TPS               UINT32_C(0x00000002)
#define ETH_DMACSR_TBU               UINT32_C(0x00000004)
#define ETH_DMACSR_RI                UINT32_C(0x00000040)
#define ETH_DMACSR_RBU               UINT32_C(0x00000080)
#define ETH_DMACSR_RPS               UINT32_C(0x00000100)
#define ETH_DMACSR_FBE               UINT32_C(0x00001000)
#define ETH_DMACSR_AIS               UINT32_C(0x00004000)
#define ETH_DMACSR_NIS               UINT32_C(0x00008000)

#define ETH_DMARXNDESCRF_BUF1V       UINT32_C(0x01000000)
#define ETH_DMARXNDESCRF_IOC         UINT32_C(0x40000000)
#define ETH_DMARXNDESCRF_OWN         UINT32_C(0x80000000)

#define ETH_DMARXNDESCWBF_PL         UINT32_C(0x00007FFF)
#define ETH_DMARXNDESCWBF_ES         UINT32_C(0x00008000)
#define ETH_DMARXNDESCWBF_LD         UINT32_C(0x10000000)
#define ETH_DMARXNDESCWBF_FD         UINT32_C(0x20000000)
#define ETH_DMARXNDESCWBF_CTXT       UINT32_C(0x40000000)
#define ETH_DMARXNDESCWBF_OWN        UINT32_C(0x80000000)

#define ETH_DMATXNDESCRF_B1L         UINT32_C(0x00003FFF)
#define ETH_DMATXNDESCRF_IOC         UINT32_C(0x80000000)
#define ETH_DMATXNDESCRF_FL          UINT32_C(0x00007FFF)
#define ETH_DMATXNDESCRF_LD          UINT32_C(0x10000000)
#define ETH_DMATXNDESCRF_FD          UINT32_C(0x20000000)
#define ETH_DMATXNDESCRF_OWN         UINT32_C(0x80000000)

#define ETH_DMATXNDESCWBF_ES         UINT32_C(0x00008000)
#define ETH_DMATXNDESCWBF_OWN        UINT32_C(0x80000000)

#ifndef ETH_IRQn
#  define ETH_IRQn                   ((IRQn_Type)61)
#endif

#ifndef H7_MOCK_CUSTOM_HAL_ETH
HAL_StatusTypeDef HAL_ETH_Init(ETH_HandleTypeDef *heth);
void              HAL_ETH_SetMDIOClockRange(ETH_HandleTypeDef *heth);
HAL_StatusTypeDef HAL_ETH_GetMACConfig(ETH_HandleTypeDef *heth,
                                       ETH_MACConfigTypeDef *mac_cfg);
HAL_StatusTypeDef HAL_ETH_SetMACConfig(ETH_HandleTypeDef *heth,
                                       ETH_MACConfigTypeDef *mac_cfg);
HAL_StatusTypeDef HAL_ETH_ReadPHYRegister(ETH_HandleTypeDef *heth,
                                          uint32_t phy_addr,
                                          uint32_t phy_reg,
                                          uint32_t *reg_val);
HAL_StatusTypeDef HAL_ETH_WritePHYRegister(ETH_HandleTypeDef *heth,
                                           uint32_t phy_addr,
                                           uint32_t phy_reg,
                                           uint32_t reg_val);
HAL_StatusTypeDef HAL_ETH_SetHashTable(ETH_HandleTypeDef *heth, uint32_t *hash_table);
HAL_StatusTypeDef HAL_ETH_GetMACFilterConfig(ETH_HandleTypeDef *heth,
                                             ETH_MACFilterConfigTypeDef *flt);
HAL_StatusTypeDef HAL_ETH_SetMACFilterConfig(ETH_HandleTypeDef *heth,
                                             ETH_MACFilterConfigTypeDef *flt);
#endif

#endif /* __H7_MOCK_ETH_TYPEDEFS */

/* Expand priv_storage for 64-bit host tests while keeping real driver config. */
#define stm32h7_eth_priv_storage stm32h7_eth_priv_storage_arm32
#include <stm32h7_eth.h>
#undef stm32h7_eth_priv_storage

typedef struct stm32h7_eth_priv_storage
{
  _Alignas(32) uint8_t opaque[1024];
} stm32h7_eth_priv_storage;

#ifdef __cplusplus
}
#endif

#endif /* __H7_MOCK_ARCH_CHIP_STM32H7_ETH_H */
