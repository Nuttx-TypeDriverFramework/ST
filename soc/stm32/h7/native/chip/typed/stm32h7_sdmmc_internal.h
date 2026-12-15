/* Private shared definitions for split STM32H7 SDMMC driver
 * (stm32h7_sdmmc.c <-> stm32h7_sdmmc_xfer.c).
 *
 * DAG purity: forward-declares struct stm32h7_sdmmc_driver_config without
 * including <arch/chip/stm32h7_sdmmc.h>. Zero bare void *.
 */
#ifndef __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_SDMMC_INTERNAL_H
#define __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_SDMMC_INTERNAL_H

#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>
#ifdef CONFIG_SCHED_LPWORK
#  include <nuttx/wqueue.h>
#endif
#include <nuttx/typed/backend/sdmmc.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_gpio.h>

#include <stdbool.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_sdmmc.h>

#ifdef __cplusplus
extern "C" {
#endif

struct stm32h7_sdmmc_driver_config;

#define STM32H7_SDMMC_IDENT_MAX_HZ    400000u

/* Sector-aligned 25-bit DLEN ceiling: 65535u * 512u */
#define STM32H7_SDMMC_MAX_DATA_BYTES  0x01FFFE00u

/* Command completion flags cleared AFTER response — excludes SDMMC_FLAG_BUSYD0END */
#define STM32H7_SDMMC_CMD_DONE_FLAGS \
  (SDMMC_FLAG_CCRCFAIL | SDMMC_FLAG_CTIMEOUT | SDMMC_FLAG_CMDREND | \
   SDMMC_FLAG_CMDSENT  | SDMMC_FLAG_DABORT)

/* Status-register data errors (STA[27] IDMATE is read-only status; MASK[27] is Reserved 0) */
#define STM32H7_SDMMC_DATA_ERR_FLAGS \
  (SDMMC_FLAG_DCRCFAIL | SDMMC_FLAG_DTIMEOUT | SDMMC_FLAG_RXOVERR | \
   SDMMC_FLAG_TXUNDERR | SDMMC_FLAG_IDMATE)

/* RM0468 §55.9.13: Never set reserved MASKR bit 27 (IDMATE has no IE bit). */
#define STM32H7_SDMMC_DATA_XFER_IT \
  (SDMMC_IT_DCRCFAIL | SDMMC_IT_DTIMEOUT | SDMMC_IT_RXOVERR | \
   SDMMC_IT_TXUNDERR | SDMMC_IT_DATAEND  | SDMMC_IT_RXFIFOHF | \
   SDMMC_IT_TXFIFOHE | SDMMC_IT_IDMABTC)

#define SDMMC_HW_RES(c)          ((os_result){ (c), OS_DOMAIN_STORAGE, 0u, 0u })
#define SDMMC_HW_RES_DET(c, det) ((os_result){ (c), OS_DOMAIN_STORAGE, 0u, (det) })

/* Single-thread / bus-serialized lifecycle bits (never shared with LPWORK or presence readers) */
#define SDMMC_PF_BUS_ACQUIRED    (UINT8_C(1) << 0)
#define SDMMC_PF_IRQ_ATTACHED    (UINT8_C(1) << 1)
#define SDMMC_PF_BUSY_SEM_INIT   (UINT8_C(1) << 2)
#define SDMMC_PF_CLK_HELD        (UINT8_C(1) << 3)

typedef enum sdmmc_xfer_mode
{
  SDMMC_XFER_IDLE   = 0u,
  SDMMC_XFER_IRQ_RX = 1u,
  SDMMC_XFER_IRQ_TX = 2u,
  SDMMC_XFER_DMA_RX = 3u,
  SDMMC_XFER_DMA_TX = 4u
} sdmmc_xfer_mode;

typedef enum sdmmc_busy_state
{
  SDMMC_BUSY_IDLE    = 0u,
  SDMMC_BUSY_WAITING = 1u,
  SDMMC_BUSY_DONE    = 2u
} sdmmc_busy_state;

typedef enum sdmmc_cd_state
{
  SDMMC_CD_NONE     = 0u,
  SDMMC_CD_POLL     = 1u,
  SDMMC_CD_ATTACHED = 2u,
  SDMMC_CD_READY    = 3u
} sdmmc_cd_state;

typedef struct sdmmc_pin_id
{
  uint8_t port;
  uint8_t line;
} sdmmc_pin_id;

typedef struct stm32h7_sdmmc_port
{
  os_sdmmc_slot                             slot;
  os_sdmmc_hc_backend                       hc;
  os_irq_listener                           irq_listener;
  stm32h7_exti_listener                     cd_exti_listener;
  const os_device_desc                     *dev; /* Non-NULL iff probed/in-use */
  const struct stm32h7_sdmmc_driver_config *hw_cfg;
  SDMMC_TypeDef                            *sdmmcx;
  spinlock_t                                lock;
  sem_t                                     busy_sem;
#ifdef CONFIG_SCHED_LPWORK
  struct work_s                             cd_debounce_work;
#endif
  const uint8_t                            *tx_buf;
  uint8_t                                  *rx_buf;
  uint32_t                                  xfer_len;
  uint32_t                                  xfer_offset;
  uint32_t                                  bus_hz;
  uint32_t                                  rcc_bus_periph;
  uint32_t                                  saved_clkcr;
  IRQn_Type                                 attached_irqn;
  uint8_t                                   rcc_bus_group;
  uint8_t                                   transport_mode;
  sdmmc_pin_id                              cmd_pin;
  sdmmc_pin_id                              cd_pin;
  sdmmc_pin_id                              wp_pin;
  sdmmc_xfer_mode                           xfer_mode;
  sdmmc_busy_state                          busy_state;
  sdmmc_cd_state                            cd_state;        /* Protected by port->lock */
  uint8_t                                   flags;           /* SDMMC_PF_* bus-thread bits */
  bool                                      bus_powered;
  bool                                      has_cd;          /* Immutable after probe */
  bool                                      has_wp;          /* Immutable after probe */
  bool                                      cd_active_low;   /* Immutable after probe */
  bool                                      cd_last_present; /* Protected by port->lock */
  bool                                      hw_fault;        /* Protected by port->lock */
} stm32h7_sdmmc_port;

static inline bool sdmmc_flag_get(const stm32h7_sdmmc_port *port, uint8_t bit)
{
  return (port->flags & bit) != 0u;
}

static inline void sdmmc_flag_set(stm32h7_sdmmc_port *port, uint8_t bit, bool on)
{
  if (on)
    {
      port->flags |= bit;
    }
  else
    {
      port->flags &= (uint8_t)~bit;
    }
}

static inline bool sdmmc_xfer_is_dma(sdmmc_xfer_mode mode)
{
  return mode == SDMMC_XFER_DMA_RX || mode == SDMMC_XFER_DMA_TX;
}

/* RM0468 §55.9.5: CPSM is busy while STA.CMDACT == 1 OR during the CDC window
 * while CMD.CPSMEN == 1 (hardware clears CPSMEN only when CPSM returns to Idle).
 * Passing SDMMC_FLAG_DPSMACT in sta_busy_mask checks both CPSM and DPSM.
 */
bool stm32h7_sdmmc_sm_busy(const SDMMC_TypeDef *sdmmcx, uint32_t sta_busy_mask);
bool stm32h7_sdmmc_is_hw_faulted(stm32h7_sdmmc_port *port);

static inline bool sdmmc_cpsm_busy(const SDMMC_TypeDef *sdmmcx)
{
  return stm32h7_sdmmc_sm_busy(sdmmcx, 0u);
}

static inline bool sdmmc_sm_busy(const SDMMC_TypeDef *sdmmcx)
{
  return stm32h7_sdmmc_sm_busy(sdmmcx, SDMMC_FLAG_DPSMACT);
}

static inline void sdmmc_clear_xfer_locked(stm32h7_sdmmc_port *port)
{
  port->xfer_mode   = SDMMC_XFER_IDLE;
  port->tx_buf      = NULL;
  port->rx_buf      = NULL;
  port->xfer_len    = 0u;
  port->xfer_offset = 0u;
}

/* Downward data/command/quiesce ops implemented in stm32h7_sdmmc_xfer.c */
bool stm32h7_sdmmc_quiesce_hw_sync(SDMMC_TypeDef *sdmmcx,
                                   uint8_t rcc_bus_group,
                                   uint32_t rcc_bus_periph,
                                   bool restore_bus,
                                   uint32_t saved_clkcr);
bool stm32h7_sdmmc_abort_halt_internal(stm32h7_sdmmc_port *port,
                                       bool restore_bus);
bool stm32h7_sdmmc_abort_halt(os_sdmmc_hc_backend *hc);
void stm32h7_sdmmc_wake_waiters(os_sdmmc_hc_backend *hc);

os_result stm32h7_sdmmc_exec_cmd(os_sdmmc_hc_backend *hc,
                                 os_sdmmc_cmd *cmd,
                                 os_deadline deadline,
                                 const volatile bool *abort_flag);

os_result stm32h7_sdmmc_wait_busy(os_sdmmc_hc_backend *hc,
                                  os_deadline deadline,
                                  const volatile bool *abort_flag);

os_result stm32h7_sdmmc_xfer_poll(os_sdmmc_hc_backend *hc,
                                  os_sdmmc_cmd *cmd,
                                  const uint8_t *tx_buf,
                                  uint8_t *rx_buf,
                                  uint32_t byte_len,
                                  uint8_t block_size_log2,
                                  uint32_t data_timeout_ms,
                                  os_deadline deadline,
                                  const volatile bool *abort_flag);

os_result stm32h7_sdmmc_xfer_irq(os_sdmmc_hc_backend *hc,
                                 os_sdmmc_cmd *cmd,
                                 const uint8_t *tx_buf,
                                 uint8_t *rx_buf,
                                 uint32_t byte_len,
                                 uint8_t block_size_log2,
                                 uint32_t data_timeout_ms,
                                 os_deadline deadline);

os_result stm32h7_sdmmc_xfer_dma(os_sdmmc_hc_backend *hc,
                                 os_sdmmc_cmd *cmd,
                                 uintptr_t safe_dma_addr,
                                 bool is_rx,
                                 uint32_t byte_len,
                                 uint8_t block_size_log2,
                                 uint32_t data_timeout_ms,
                                 os_deadline deadline);

void stm32h7_sdmmc_irq_handler(os_irq_listener *self);

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_SDMMC_INTERNAL_H */
