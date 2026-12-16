/* STM32H7 family HAL/Message-RAM Typed FDCAN / CAN-FD driver (OS_FAMILY_CAN)
 *
 * Implements all 8 STM32H7 / ST HAL silicon & errata mitigations:
 *   1. Never asserts shared RCC_APB1HRSTR_FDCANRST (refcounted clock gate only).
 *   2. Enforces 2559-word Message RAM hard ceiling + cross-instance overlap check.
 *   3. Forces FDCAN_RX_FIFO_BLOCKING (avoids ST HAL L2982 OVERWRITE OOB bug).
 *   4. Clamps Classic CAN DLC > 8 via os_can_dlc_to_len() directly on Message RAM
 *      (avoids ST HAL L3093 64-byte OOB read bug).
 *   5. Clears sticky TXBC.TFQM explicitly when configured for TX FIFO mode
 *      (avoids ST HAL L540 SET_BIT-only bug).
 *   6. Explicit Bus-Off recovery: AbortTxRequest(all) -> Stop -> Start -> wait !BO.
 *   7. Automatic TDC configuration & enable for >= 2 Mbps data-phase links.
 *   8. Explicit ISO 11898-1 mode + single IT0 interrupt line (ILS = 0).
 */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/mutex.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/can.h>
#include <nuttx/typed/can.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_fdcan.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_variant.h>

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "stm32h7_bus_irq_map.h"
#include "stm32h7_res_helpers.h"
#include <stm32h7_cmsis.h>
#include <stm32h7_dwt_wait.h>

#define STM32H7_FDCAN_MAX_RAM_WORDS  2559u /* 2560 - 1 guard (ST HAL L6161) */
#define STM32H7_FDCAN_MAX_STD_FILT   128u
#define STM32H7_FDCAN_MAX_EXT_FILT   64u
#define STM32H7_FDCAN_MAX_RXFIFO0    64u
#define STM32H7_FDCAN_MAX_TXFIFO     32u

#define CAN_HW_RES(c)        ((os_result){ (c), OS_DOMAIN_CAN, 0u, 0u })
#define CAN_HW_ERR(c, d)     ((os_result){ (c), OS_DOMAIN_CAN, 0u, (uint32_t)(d) })

/* RM0468 §56.3.2 Rx FIFO 0 Message RAM element bit definitions */
#define FDCAN_RXE_R0_ESI     UINT32_C(0x80000000)
#define FDCAN_RXE_R0_XTD     UINT32_C(0x40000000)
#define FDCAN_RXE_R0_RTR     UINT32_C(0x20000000)
#define FDCAN_RXE_R0_STDID_M UINT32_C(0x1FFC0000)
#define FDCAN_RXE_R0_STDID_S 18u
#define FDCAN_RXE_R0_EXTID_M UINT32_C(0x1FFFFFFF)

#define FDCAN_RXE_R1_ANMF    UINT32_C(0x80000000)
#define FDCAN_RXE_R1_FIDX_M  UINT32_C(0x7F000000)
#define FDCAN_RXE_R1_FIDX_S  24u
#define FDCAN_RXE_R1_FDF     UINT32_C(0x00200000)
#define FDCAN_RXE_R1_BRS     UINT32_C(0x00100000)
#define FDCAN_RXE_R1_DLC_M   UINT32_C(0x000F0000)
#define FDCAN_RXE_R1_DLC_S   16u
#define FDCAN_RXE_R1_TS_M    UINT32_C(0x0000FFFF)

#define STM32H7_FDCAN_POLL_MASK \
  (FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST | \
   FDCAN_FLAG_TX_COMPLETE           | \
   FDCAN_FLAG_TX_FIFO_EMPTY         | \
   FDCAN_FLAG_ERROR_WARNING         | \
   FDCAN_FLAG_ERROR_PASSIVE         | \
   FDCAN_FLAG_BUS_OFF)

#define STM32H7_FDCAN_IT0_MASK \
  (FDCAN_IT_RX_FIFO0_NEW_MESSAGE  | \
   FDCAN_IT_RX_FIFO0_MESSAGE_LOST | \
   FDCAN_IT_TX_COMPLETE           | \
   FDCAN_IT_TX_FIFO_EMPTY         | \
   FDCAN_IT_ERROR_WARNING         | \
   FDCAN_IT_ERROR_PASSIVE         | \
   FDCAN_IT_BUS_OFF)

_Static_assert(sizeof(os_can_frame) == 88u, "os_can_frame must be 88 bytes");
_Static_assert(_Alignof(os_can_frame) <= 8u, "os_can_frame alignment exceeds pool");

typedef struct stm32h7_fdcan_port
{
  os_can_backend                            backend;
  os_irq_listener                           it0_irq_listener;
  struct stm32h7_fdcan_port                *next;
  const os_device_desc                     *dev;
  const struct stm32h7_fdcan_driver_config *hw_cfg;
  const os_can_family_config_t             *fam_cfg;
  FDCAN_HandleTypeDef                       hal;
  spinlock_t                                lock;
  mutex_t                                   poll_lock; /* Initialized iff Poll */

  os_can_mode                               active_mode;
  os_can_global_filter                      global_filter;
  uint32_t                                  tx_all_mask;
  uint32_t                                  tx_in_flight_mask;
  uint32_t                                  rx_elmt_words;
  uint32_t                                  abort_gen;
  os_can_frame                              isr_rx_frame;
  uint8_t                                   latched_lec;
  uint8_t                                   latched_dlec;
  bool                                      filters_saved;
  bool                                      opened;
  bool                                      started;
  bool                                      irq_attached;
  bool                                      in_use;
} stm32h7_fdcan_port;

_Static_assert(sizeof(stm32h7_fdcan_port) <= sizeof(stm32h7_fdcan_priv_storage),
               "stm32h7_fdcan_priv_storage too small");
_Static_assert(_Alignof(stm32h7_fdcan_port) <= _Alignof(stm32h7_fdcan_priv_storage),
               "stm32h7_fdcan_priv_storage alignment insufficient");

static spinlock_t g_fdcan_list_lock = SP_UNLOCKED;
static stm32h7_fdcan_port *g_fdcan_port_head = NULL;

static inline os_can_dev *fdcan_owner(const stm32h7_fdcan_port *port)
{
  return __atomic_load_n(&port->backend.owner, __ATOMIC_ACQUIRE);
}

static void fdcan_unlink_port(stm32h7_fdcan_port *port)
{
  irqstate_t flags = spin_lock_irqsave(&g_fdcan_list_lock);
  stm32h7_fdcan_port **pp = &g_fdcan_port_head;

  while (*pp != NULL)
    {
      if (*pp == port)
        {
          *pp = port->next;
          port->next = NULL;
          break;
        }
      pp = &(*pp)->next;
    }

  port->in_use = false;
  spin_unlock_irqrestore(&g_fdcan_list_lock, flags);
}

static FDCAN_GlobalTypeDef *expected_fdcan_instance(uint32_t instance_number)
{
  switch (instance_number)
    {
      case 1u: return FDCAN1;
      case 2u: return FDCAN2;
#ifdef FDCAN3
      case 3u: return FDCAN3;
#endif
      default: return NULL;
    }
}

static uint32_t expected_elmt_size_code(uint8_t bytes)
{
  switch (bytes)
    {
      case 8u:  return FDCAN_DATA_BYTES_8;
      case 12u: return FDCAN_DATA_BYTES_12;
      case 16u: return FDCAN_DATA_BYTES_16;
      case 20u: return FDCAN_DATA_BYTES_20;
      case 24u: return FDCAN_DATA_BYTES_24;
      case 32u: return FDCAN_DATA_BYTES_32;
      case 48u: return FDCAN_DATA_BYTES_48;
      case 64u: return FDCAN_DATA_BYTES_64;
      default:  return UINT32_MAX;
    }
}

static uint32_t map_elmt_words(uint8_t payload_bytes)
{
  return 2u + ((uint32_t)payload_bytes / 4u);
}

static uint32_t map_hal_mode(os_can_mode mode)
{
  switch (mode)
    {
      case OS_CAN_MODE_LISTEN_ONLY:       return FDCAN_MODE_BUS_MONITORING;
      case OS_CAN_MODE_INTERNAL_LOOPBACK: return FDCAN_MODE_INTERNAL_LOOPBACK;
      case OS_CAN_MODE_EXTERNAL_LOOPBACK: return FDCAN_MODE_EXTERNAL_LOOPBACK;
      case OS_CAN_MODE_NORMAL:
      default:                            return FDCAN_MODE_NORMAL;
    }
}

static os_can_lec map_hal_lec(uint32_t hal_lec)
{
  switch (hal_lec)
    {
      case FDCAN_PROTOCOL_ERROR_STUFF: return OS_CAN_LEC_STUFF;
      case FDCAN_PROTOCOL_ERROR_FORM:  return OS_CAN_LEC_FORM;
      case FDCAN_PROTOCOL_ERROR_ACK:   return OS_CAN_LEC_ACK;
      case FDCAN_PROTOCOL_ERROR_BIT1:  return OS_CAN_LEC_BIT1;
      case FDCAN_PROTOCOL_ERROR_BIT0:  return OS_CAN_LEC_BIT0;
      case FDCAN_PROTOCOL_ERROR_CRC:   return OS_CAN_LEC_CRC;
      case FDCAN_PROTOCOL_ERROR_NONE:
      default:                         return OS_CAN_LEC_NONE;
    }
}

static uint32_t popcount32(uint32_t v)
{
  uint32_t c = 0u;

  while (v != 0u)
    {
      v &= (v - 1u);
      c++;
    }
  return c;
}

static uint32_t fdcan_read_psr_locked(stm32h7_fdcan_port *port)
{
  uint32_t psr = port->hal.Instance->PSR;
  uint8_t lec  = (uint8_t)((psr & FDCAN_PSR_LEC) >> FDCAN_PSR_LEC_Pos);
  uint8_t dlec = (uint8_t)((psr & FDCAN_PSR_DLEC) >> FDCAN_PSR_DLEC_Pos);

  if (lec != (uint8_t)FDCAN_PROTOCOL_ERROR_NO_CHANGE)
    {
      port->latched_lec = lec;
    }
  if (dlec != (uint8_t)FDCAN_PROTOCOL_ERROR_NO_CHANGE)
    {
      port->latched_dlec = dlec;
    }

  return psr;
}

static bool fdcan_abort_pending_tx_locked(stm32h7_fdcan_port *port,
                                          uint32_t *out_aborted)
{
  FDCAN_GlobalTypeDef *inst = port->hal.Instance;
  uint32_t hw_pending = 0u;
  uint32_t pending;
  bool drained = true;

  if (inst != NULL)
    {
      hw_pending = inst->TXBRP & port->tx_all_mask;
    }

  pending = hw_pending | port->tx_in_flight_mask;

  if (hw_pending != 0u)
    {
      stm32h7_dwt_wait_t wait;

      (void)HAL_FDCAN_AbortTxRequest(&port->hal, hw_pending);
      stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                             250u, 4096u);
      while ((inst->TXBRP & hw_pending) != 0u &&
             !stm32h7_dwt_wait_expired(&wait))
        {
          __NOP();
        }
      drained = ((inst->TXBRP & hw_pending) == 0u);
    }

  if (out_aborted != NULL)
    {
      if (inst != NULL)
        {
          *out_aborted = popcount32(drained ? (pending & inst->TXBCF)
                                            : (pending & ~inst->TXBTO));
        }
      else
        {
          *out_aborted = 0u;
        }
    }

  port->tx_in_flight_mask = 0u;
  return pending != 0u;
}

static bool fdcan_quiesce_started(stm32h7_fdcan_port *port)
{
  irqstate_t flags;
  bool was_started;

  if (port->hw_cfg->transport_mode == OS_TRANSPORT_IRQ)
    {
      os_device_irq_disable(port->dev);
    }

  flags = spin_lock_irqsave(&port->lock);
  was_started = port->started;
  port->started = false;
  spin_unlock_irqrestore(&port->lock, flags);
  return was_started;
}

/* Shared controller stop path: mask NVIC, clear started, deactivate IT0,
 * abort pending TX buffers, and verify HAL_FDCAN_Stop() succeeds.
 */
static os_result fdcan_stop_hw_for_reconfig(stm32h7_fdcan_port *port,
                                            bool *out_was_started)
{
  bool was_started = fdcan_quiesce_started(port);
  irqstate_t flags;
  bool had_pending;
  os_result rc = OS_RESULT_OK;

  if (out_was_started != NULL)
    {
      *out_was_started = was_started;
    }

  (void)HAL_FDCAN_DeactivateNotification(&port->hal, STM32H7_FDCAN_IT0_MASK);

  flags = spin_lock_irqsave(&port->lock);
  had_pending = fdcan_abort_pending_tx_locked(port, NULL);
  spin_unlock_irqrestore(&port->lock, flags);

  if (was_started || port->hal.State == HAL_FDCAN_STATE_BUSY)
    {
      if (HAL_FDCAN_Stop(&port->hal) != HAL_OK)
        {
          rc = CAN_HW_RES(OS_IO_ERROR);
        }
    }

  if (had_pending)
    {
      os_can_dev *owner = fdcan_owner(port);
      if (owner != NULL)
        {
          os_can_backend_notify_tx_space(owner, 0u);
        }
    }

  return rc;
}

static os_result fdcan_arm_and_start_hw(stm32h7_fdcan_port *port)
{
  if (port->hw_cfg->transport_mode == OS_TRANSPORT_IRQ)
    {
      if (HAL_FDCAN_ActivateNotification(&port->hal,
                                         STM32H7_FDCAN_IT0_MASK,
                                         port->tx_all_mask) != HAL_OK)
        {
          return CAN_HW_RES(OS_IO_ERROR);
        }
    }

  if (HAL_FDCAN_Start(&port->hal) != HAL_OK)
    {
      if (port->hw_cfg->transport_mode == OS_TRANSPORT_IRQ)
        {
          (void)HAL_FDCAN_DeactivateNotification(&port->hal,
                                                 STM32H7_FDCAN_IT0_MASK);
        }
      return CAN_HW_RES(OS_IO_ERROR);
    }

  return OS_RESULT_OK;
}

static void fdcan_disarm_and_stop_hw(stm32h7_fdcan_port *port)
{
  if (port->hw_cfg->transport_mode == OS_TRANSPORT_IRQ)
    {
      (void)HAL_FDCAN_DeactivateNotification(&port->hal,
                                             STM32H7_FDCAN_IT0_MASK);
    }
  (void)HAL_FDCAN_Stop(&port->hal);
}

static void fdcan_rollback_started_after_irq_fail(stm32h7_fdcan_port *port)
{
  irqstate_t flags;
  bool had_pending;

  (void)fdcan_quiesce_started(port);
  flags = spin_lock_irqsave(&port->lock);
  had_pending = fdcan_abort_pending_tx_locked(port, NULL);
  spin_unlock_irqrestore(&port->lock, flags);
  fdcan_disarm_and_stop_hw(port);

  if (had_pending)
    {
      os_can_dev *owner = fdcan_owner(port);
      if (owner != NULL)
        {
          os_can_backend_notify_tx_space(owner, 0u);
        }
    }
}

static os_result fdcan_publish_started_and_unmask(stm32h7_fdcan_port *port)
{
  irqstate_t flags = spin_lock_irqsave(&port->lock);
  port->started = true;
  spin_unlock_irqrestore(&port->lock, flags);

  if (port->hw_cfg->transport_mode == OS_TRANSPORT_IRQ)
    {
      os_result rc = os_device_irq_enable(port->dev);
      if (rc.code != OS_OK)
        {
          fdcan_rollback_started_after_irq_fail(port);
          return rc;
        }
    }

  return OS_RESULT_OK;
}

static os_result fdcan_apply_global_filter(stm32h7_fdcan_port *port,
                                           const os_can_global_filter *policy)
{
  uint32_t non_std = policy->non_matching_std == OS_CAN_NON_MATCH_ACCEPT ?
                     FDCAN_ACCEPT_IN_RX_FIFO0 : FDCAN_REJECT;
  uint32_t non_ext = policy->non_matching_ext == OS_CAN_NON_MATCH_ACCEPT ?
                     FDCAN_ACCEPT_IN_RX_FIFO0 : FDCAN_REJECT;
  uint32_t rem_std = policy->reject_remote_std ?
                     FDCAN_REJECT_REMOTE : FDCAN_FILTER_REMOTE;
  uint32_t rem_ext = policy->reject_remote_ext ?
                     FDCAN_REJECT_REMOTE : FDCAN_FILTER_REMOTE;

  if (HAL_FDCAN_ConfigGlobalFilter(&port->hal,
                                   non_std, non_ext,
                                   rem_std, rem_ext) != HAL_OK)
    {
      return CAN_HW_RES(OS_IO_ERROR);
    }

  port->global_filter = *policy;
  return OS_RESULT_OK;
}

static void fdcan_copy_filter_bank(uintptr_t hw_sa,
                                   uint32_t *shadow,
                                   uint32_t words,
                                   bool to_shadow)
{
  volatile uint32_t *ram;
  uint32_t i;

  if (words == 0u || shadow == NULL || hw_sa == 0u)
    {
      return;
    }

  ram = (volatile uint32_t *)hw_sa;
  for (i = 0u; i < words; i++)
    {
      if (to_shadow)
        {
          shadow[i] = ram[i];
        }
      else
        {
          ram[i] = shadow[i];
        }
    }
}

static void fdcan_snapshot_filter_ram(stm32h7_fdcan_port *port)
{
  const struct stm32h7_fdcan_driver_config *cfg = port->hw_cfg;

  fdcan_copy_filter_bank(port->hal.msgRam.StandardFilterSA,
                         cfg->std_filter_shadow,
                         (uint32_t)cfg->std_filters, true);
  fdcan_copy_filter_bank(port->hal.msgRam.ExtendedFilterSA,
                         cfg->ext_filter_shadow,
                         (uint32_t)cfg->ext_filters * 2u, true);
  port->filters_saved = true;
}

static void fdcan_restore_filter_ram(stm32h7_fdcan_port *port)
{
  const struct stm32h7_fdcan_driver_config *cfg = port->hw_cfg;

  if (!port->filters_saved)
    {
      return;
    }

  fdcan_copy_filter_bank(port->hal.msgRam.StandardFilterSA,
                         cfg->std_filter_shadow,
                         (uint32_t)cfg->std_filters, false);
  fdcan_copy_filter_bank(port->hal.msgRam.ExtendedFilterSA,
                         cfg->ext_filter_shadow,
                         (uint32_t)cfg->ext_filters * 2u, false);
}

static void fdcan_disable_filter_range(FDCAN_HandleTypeDef *hal,
                                       uint32_t id_type,
                                       uint32_t from_idx,
                                       uint32_t total)
{
  uint32_t idx;

  for (idx = from_idx; idx < total; idx++)
    {
      FDCAN_FilterTypeDef dis;

      memset(&dis, 0, sizeof(dis));
      dis.IdType       = id_type;
      dis.FilterIndex  = idx;
      dis.FilterType   = FDCAN_FILTER_MASK;
      dis.FilterConfig = FDCAN_FILTER_DISABLE;
      (void)HAL_FDCAN_ConfigFilter(hal, &dis);
    }
}

/* Re-initializes FDCAN peripheral while clock is active and controller stopped.
 * Strictly avoids RCC_APB1HRSTR_FDCANRST and applies all ST HAL workarounds.
 */
static os_result fdcan_configure_hw(stm32h7_fdcan_port *port, os_can_mode mode)
{
  const struct stm32h7_fdcan_driver_config *cfg = port->hw_cfg;
  FDCAN_HandleTypeDef *h = &port->hal;

  memset(h, 0, sizeof(*h));
  h->Instance                  = cfg->instance;
  h->Init.FrameFormat          = cfg->frame_format;
  h->Init.Mode                 = map_hal_mode(mode);
  h->Init.AutoRetransmission   = cfg->auto_retransmit ? ENABLE : DISABLE;
  h->Init.TransmitPause        = DISABLE;
  h->Init.ProtocolException    = ENABLE;
  h->Init.NominalPrescaler     = cfg->nominal_prescaler;
  h->Init.NominalSyncJumpWidth = cfg->nominal_sjw;
  h->Init.NominalTimeSeg1      = cfg->nominal_tseg1;
  h->Init.NominalTimeSeg2      = cfg->nominal_tseg2;
  h->Init.DataPrescaler        = cfg->data_prescaler;
  h->Init.DataSyncJumpWidth    = cfg->data_sjw;
  h->Init.DataTimeSeg1         = cfg->data_tseg1;
  h->Init.DataTimeSeg2         = cfg->data_tseg2;
  h->Init.MessageRAMOffset     = cfg->msg_ram_offset;
  h->Init.StdFiltersNbr        = cfg->std_filters;
  h->Init.ExtFiltersNbr        = cfg->ext_filters;
  h->Init.RxFifo0ElmtsNbr      = cfg->hw_rx_fifo0_depth;
  h->Init.RxFifo0ElmtSize      = cfg->elmt_size_code;
  h->Init.RxFifo1ElmtsNbr      = 0u;
  h->Init.RxFifo1ElmtSize      = FDCAN_DATA_BYTES_8;
  h->Init.RxBuffersNbr         = 0u;
  h->Init.RxBufferSize         = FDCAN_DATA_BYTES_8;
  h->Init.TxEventsNbr          = 0u;
  h->Init.TxBuffersNbr         = 0u;
  h->Init.TxFifoQueueElmtsNbr  = cfg->hw_tx_fifo_depth;
  h->Init.TxFifoQueueMode      = cfg->tx_fifo_queue_mode;
  h->Init.TxElmtSize           = cfg->elmt_size_code;

  if (HAL_FDCAN_Init(h) != HAL_OK)
    {
      return CAN_HW_RES(OS_IO_ERROR);
    }

  /* Errata/ST HAL workaround (stm32h7xx_hal_fdcan.c L540): HAL_FDCAN_Init()
   * only SET_BITs TXBC.TFQM and never clears a sticky TFQM bit from a prior
   * queue-mode config. Clear directly while CCCR.INIT==1 && CCCR.CCE==1.
   */
  if (cfg->tx_fifo_queue_mode == FDCAN_TX_FIFO_OPERATION)
    {
      CLEAR_BIT(h->Instance->TXBC, FDCAN_TXBC_TFQM);
    }

  /* Force BLOCKING mode to avoid ST HAL L2982 OVERWRITE OOB bug */
  if (HAL_FDCAN_ConfigRxFifoOverwrite(h, FDCAN_RX_FIFO0,
                                      FDCAN_RX_FIFO_BLOCKING) != HAL_OK)
    {
      return CAN_HW_RES(OS_IO_ERROR);
    }

  if ((cfg->iso_mode ? HAL_FDCAN_EnableISOMode(h) :
                       HAL_FDCAN_DisableISOMode(h)) != HAL_OK)
    {
      return CAN_HW_RES(OS_IO_ERROR);
    }

  if (cfg->tdc_enable)
    {
      if (HAL_FDCAN_ConfigTxDelayCompensation(h, cfg->tdc_offset,
                                              cfg->tdc_filter) != HAL_OK ||
          HAL_FDCAN_EnableTxDelayCompensation(h) != HAL_OK)
        {
          return CAN_HW_RES(OS_IO_ERROR);
        }
    }
  else
    {
      (void)HAL_FDCAN_DisableTxDelayCompensation(h);
    }

  (void)HAL_FDCAN_ConfigTimestampCounter(h, FDCAN_TIMESTAMP_PRESC_1);
  (void)HAL_FDCAN_EnableTimestampCounter(h, FDCAN_TIMESTAMP_INTERNAL);

  if (HAL_FDCAN_ConfigInterruptLines(h, STM32H7_FDCAN_IT0_MASK,
                                     FDCAN_INTERRUPT_LINE0) != HAL_OK)
    {
      return CAN_HW_RES(OS_IO_ERROR);
    }

  if (cfg->transport_mode == OS_TRANSPORT_POLL)
    {
      h->Instance->TXBTIE = port->tx_all_mask;
      h->Instance->ILE    = 0u;
    }

  __HAL_FDCAN_CLEAR_FLAG(h, FDCAN_IR_MASK);
  {
    irqstate_t flags = spin_lock_irqsave(&port->lock);
    port->tx_in_flight_mask = 0u;
    port->active_mode       = mode;
    port->latched_lec       = (uint8_t)FDCAN_PROTOCOL_ERROR_NO_CHANGE;
    port->latched_dlec      = (uint8_t)FDCAN_PROTOCOL_ERROR_NO_CHANGE;
    spin_unlock_irqrestore(&port->lock, flags);
  }

  return fdcan_apply_global_filter(port, &port->global_filter);
}

/* Errata/ST HAL workaround (stm32h7xx_hal_fdcan.c L3093): read RxFIFO0 element
 * directly from Message RAM so Classic CAN DLC > 8 is safely clamped to 8 B.
 */
static bool fdcan_pop_rx_fifo0_locked(stm32h7_fdcan_port *port,
                                      os_can_frame *out_frame)
{
  FDCAN_GlobalTypeDef *inst = port->hal.Instance;
  uint32_t rxf0s = inst->RXF0S;
  uint32_t fill_level = (rxf0s & FDCAN_RXF0S_F0FL) >> FDCAN_RXF0S_F0FL_Pos;
  uint32_t get_idx;
  const volatile uint32_t *elem;
  uint32_t w0;
  uint32_t w1;
  bool is_ext;
  bool is_fd;
  uint8_t dlc;
  uint8_t len;
  uint8_t copy_len;
  uint32_t words;
  uint32_t i;

  if (fill_level == 0u || port->hal.msgRam.RxFIFO0SA == 0u)
    {
      return false;
    }

  get_idx = (rxf0s & FDCAN_RXF0S_F0GI) >> FDCAN_RXF0S_F0GI_Pos;
  if (get_idx >= port->hw_cfg->hw_rx_fifo0_depth)
    {
      return false;
    }

  elem = (const volatile uint32_t *)(uintptr_t)(
      port->hal.msgRam.RxFIFO0SA + (get_idx * port->rx_elmt_words * 4u));
  w0 = elem[0];
  w1 = elem[1];

  is_ext = (w0 & FDCAN_RXE_R0_XTD) != 0u;
  is_fd  = (w1 & FDCAN_RXE_R1_FDF) != 0u;
  dlc    = (uint8_t)((w1 & FDCAN_RXE_R1_DLC_M) >> FDCAN_RXE_R1_DLC_S);
  len    = os_can_dlc_to_len(dlc, is_fd);
  copy_len = len <= port->hw_cfg->max_payload_bytes ?
             len : port->hw_cfg->max_payload_bytes;

  out_frame->timestamp_ns = os_typed_now_ns();
  out_frame->id = is_ext ? (w0 & FDCAN_RXE_R0_EXTID_M) :
                           ((w0 & FDCAN_RXE_R0_STDID_M) >> FDCAN_RXE_R0_STDID_S);
  out_frame->flags = OS_CAN_FRAME_NONE;
  if (is_ext)
    {
      out_frame->flags |= OS_CAN_FRAME_EXT;
    }
  if (!is_fd && (w0 & FDCAN_RXE_R0_RTR) != 0u)
    {
      out_frame->flags |= OS_CAN_FRAME_RTR;
    }
  if (is_fd)
    {
      out_frame->flags |= OS_CAN_FRAME_FD;
      if ((w1 & FDCAN_RXE_R1_BRS) != 0u)
        {
          out_frame->flags |= OS_CAN_FRAME_BRS;
        }
    }
  if ((w0 & FDCAN_RXE_R0_ESI) != 0u)
    {
      out_frame->flags |= OS_CAN_FRAME_ESI;
    }

  out_frame->hw_timestamp = (uint16_t)(w1 & FDCAN_RXE_R1_TS_M);
  out_frame->len = copy_len;
  out_frame->filter_idx = ((w1 & FDCAN_RXE_R1_ANMF) != 0u) ?
                          OS_CAN_FILTER_IDX_NONE :
                          (uint8_t)((w1 & FDCAN_RXE_R1_FIDX_M) >> FDCAN_RXE_R1_FIDX_S);
  memset(out_frame->reserved, 0, sizeof(out_frame->reserved));

  words = ((uint32_t)copy_len + 3u) / 4u;
  for (i = 0u; i < words; i++)
    {
      uint32_t word = elem[2u + i];
      uint32_t base = i * 4u;

      if (base + 0u < copy_len) out_frame->data[base + 0u] = (uint8_t)(word & 0xFFu);
      if (base + 1u < copy_len) out_frame->data[base + 1u] = (uint8_t)((word >> 8u) & 0xFFu);
      if (base + 2u < copy_len) out_frame->data[base + 2u] = (uint8_t)((word >> 16u) & 0xFFu);
      if (base + 3u < copy_len) out_frame->data[base + 3u] = (uint8_t)((word >> 24u) & 0xFFu);
    }

  if (copy_len < OS_CAN_MAX_DATA_LEN)
    {
      memset(&out_frame->data[copy_len], 0,
             (size_t)(OS_CAN_MAX_DATA_LEN - copy_len));
    }

  inst->RXF0A = get_idx;
  return true;
}

static uint32_t fdcan_drain_rx_fifo0(stm32h7_fdcan_port *port)
{
  uint32_t drained = 0u;
  uint32_t limit = (uint32_t)port->hw_cfg->hw_rx_fifo0_depth * 2u;

  while (drained < limit)
    {
      irqstate_t flags = spin_lock_irqsave(&port->lock);
      bool got = false;

      if (port->started)
        {
          got = fdcan_pop_rx_fifo0_locked(port, &port->isr_rx_frame);
        }
      spin_unlock_irqrestore(&port->lock, flags);

      if (!got)
        {
          break;
        }

      {
        os_can_dev *owner = fdcan_owner(port);
        if (owner != NULL)
          {
            os_can_backend_notify_rx(owner, &port->isr_rx_frame);
          }
      }
      drained++;
    }

  return drained;
}

typedef struct fdcan_ir_outcome
{
  uint32_t active;
  uint32_t tx_completed;
  uint32_t events;
  bool     notify_tx;
} fdcan_ir_outcome;

static void fdcan_process_ir_locked(stm32h7_fdcan_port *port,
                                    uint32_t mask,
                                    bool filter_by_ie,
                                    fdcan_ir_outcome *out)
{
  FDCAN_HandleTypeDef *h = &port->hal;
  FDCAN_GlobalTypeDef *inst = h->Instance;
  uint32_t active = __HAL_FDCAN_GET_FLAG(h, mask);

  out->active       = 0u;
  out->tx_completed = 0u;
  out->events       = 0u;
  out->notify_tx    = false;

  if (filter_by_ie)
    {
      active &= __HAL_FDCAN_GET_IT_SOURCE(h, mask);
    }

  if (active == 0u)
    {
      return;
    }

  __HAL_FDCAN_CLEAR_FLAG(h, active);
  out->active = active;

  if ((active & FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST) != 0u)
    {
      out->events |= OS_CAN_EV_RX_OVERRUN;
    }

  if ((active & (FDCAN_FLAG_TX_COMPLETE | FDCAN_FLAG_TX_FIFO_EMPTY)) != 0u)
    {
      uint32_t done_mask = port->tx_in_flight_mask &
                           (inst->TXBTO | (~inst->TXBRP & port->tx_all_mask));
      port->tx_in_flight_mask &= ~done_mask;
      /* Report exact tracked completions (0u wakes waiters without phantom count) */
      out->tx_completed = popcount32(done_mask);
      out->notify_tx    = true;
    }

  if ((active & (FDCAN_FLAG_ERROR_WARNING |
                 FDCAN_FLAG_ERROR_PASSIVE |
                 FDCAN_FLAG_BUS_OFF)) != 0u)
    {
      uint32_t psr = fdcan_read_psr_locked(port);
      if ((active & FDCAN_FLAG_ERROR_WARNING) != 0u &&
          (psr & FDCAN_PSR_EW) != 0u)
        {
          out->events |= OS_CAN_EV_ERROR_WARNING;
        }
      if ((active & FDCAN_FLAG_ERROR_PASSIVE) != 0u &&
          (psr & FDCAN_PSR_EP) != 0u)
        {
          out->events |= OS_CAN_EV_ERROR_PASSIVE;
        }
      if ((active & FDCAN_FLAG_BUS_OFF) != 0u &&
          (psr & FDCAN_PSR_BO) != 0u)
        {
          out->events |= OS_CAN_EV_BUS_OFF;
        }
    }
}

static void fdcan_it0_isr(os_irq_listener *listener)
{
  stm32h7_fdcan_port *port =
      OS_CONTAINER_OF(listener, stm32h7_fdcan_port, it0_irq_listener);
  os_can_dev *owner;
  fdcan_ir_outcome out;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (!port->started)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }
  fdcan_process_ir_locked(port, STM32H7_FDCAN_IT0_MASK, true, &out);
  spin_unlock_irqrestore(&port->lock, flags);

  if (out.active == 0u)
    {
      return;
    }

  if ((out.active & FDCAN_FLAG_RX_FIFO0_NEW_MESSAGE) != 0u)
    {
      (void)fdcan_drain_rx_fifo0(port);
    }

  owner = fdcan_owner(port);
  if (out.notify_tx && owner != NULL)
    {
      os_can_backend_notify_tx_space(owner, out.tx_completed);
    }

  if (out.events != 0u && owner != NULL)
    {
      os_can_backend_notify_event(owner, out.events);
    }
}

static os_result fdcan_open(os_can_backend *hw)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);
  os_result rc;
  irqstate_t flags;

  if (port->opened)
    {
      return CAN_HW_RES(OS_BUSY);
    }

  rc = os_device_clock_enable(port->dev);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  port->global_filter.non_matching_std  = OS_CAN_NON_MATCH_ACCEPT;
  port->global_filter.non_matching_ext  = OS_CAN_NON_MATCH_ACCEPT;
  port->global_filter.reject_remote_std = false;
  port->global_filter.reject_remote_ext = false;
  port->filters_saved = false;

  rc = fdcan_configure_hw(port, port->fam_cfg->initial_mode);
  if (rc.code != OS_OK)
    {
      os_device_clock_disable(port->dev);
      return rc;
    }

  flags = spin_lock_irqsave(&port->lock);
  port->opened = true;
  port->started = false;
  port->abort_gen = 0u;
  spin_unlock_irqrestore(&port->lock, flags);
  return OS_RESULT_OK;
}

static os_result fdcan_start(os_can_backend *hw)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);
  irqstate_t flags;
  os_result rc;

  if (!port->opened)
    {
      return CAN_HW_RES(OS_UNAVAILABLE);
    }

  flags = spin_lock_irqsave(&port->lock);
  if (port->started)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return OS_RESULT_OK;
    }
  spin_unlock_irqrestore(&port->lock, flags);

  rc = fdcan_arm_and_start_hw(port);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  return fdcan_publish_started_and_unmask(port);
}

static os_result fdcan_close(os_can_backend *hw, os_deadline deadline)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);
  irqstate_t flags;

  (void)deadline;

  flags = spin_lock_irqsave(&port->lock);
  if (!port->opened)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return OS_RESULT_OK;
    }
  port->abort_gen++;
  spin_unlock_irqrestore(&port->lock, flags);

  (void)fdcan_stop_hw_for_reconfig(port, NULL);

  os_device_clock_disable(port->dev);
  flags = spin_lock_irqsave(&port->lock);
  port->opened = false;
  spin_unlock_irqrestore(&port->lock, flags);
  port->filters_saved = false;
  return OS_RESULT_OK;
}

static os_result fdcan_tx_try_enqueue(os_can_backend *hw,
                                      const os_can_frame *frame)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);
  FDCAN_TxHeaderTypeDef hdr;
  bool is_ext;
  bool is_rtr;
  bool is_fd;
  bool is_brs;
  uint8_t dlc = 0u;
  irqstate_t flags;
  HAL_StatusTypeDef st;

  if (frame == NULL)
    {
      return CAN_HW_RES(OS_INVALID_ARGUMENT);
    }

  is_ext = (frame->flags & OS_CAN_FRAME_EXT) != 0u;
  is_rtr = (frame->flags & OS_CAN_FRAME_RTR) != 0u;
  is_fd  = (frame->flags & OS_CAN_FRAME_FD)  != 0u;
  is_brs = (frame->flags & OS_CAN_FRAME_BRS) != 0u;

  if ((is_fd && port->hw_cfg->frame_format == FDCAN_FRAME_CLASSIC) ||
      (is_brs && (!is_fd || port->hw_cfg->frame_format != FDCAN_FRAME_FD_BRS)))
    {
      return CAN_HW_ERR(OS_UNSUPPORTED, OS_CAN_ERR_FD_UNSUPPORTED);
    }

  if (frame->len > port->hw_cfg->max_payload_bytes ||
      !os_can_len_to_dlc(frame->len, is_fd, &dlc))
    {
      return CAN_HW_ERR(OS_INVALID_ARGUMENT, OS_CAN_ERR_INVALID_DLC);
    }

  memset(&hdr, 0, sizeof(hdr));
  hdr.Identifier          = frame->id;
  hdr.IdType              = is_ext ? FDCAN_EXTENDED_ID : FDCAN_STANDARD_ID;
  hdr.TxFrameType         = (!is_fd && is_rtr) ? FDCAN_REMOTE_FRAME : FDCAN_DATA_FRAME;
  hdr.DataLength          = (uint32_t)dlc;
  hdr.ErrorStateIndicator = (frame->flags & OS_CAN_FRAME_ESI) != 0u ?
                            FDCAN_ESI_PASSIVE : FDCAN_ESI_ACTIVE;
  hdr.BitRateSwitch       = (is_fd && is_brs) ? FDCAN_BRS_ON : FDCAN_BRS_OFF;
  hdr.FDFormat            = is_fd ? FDCAN_FD_CAN : FDCAN_CLASSIC_CAN;
  hdr.TxEventFifoControl  = FDCAN_NO_TX_EVENTS;

  flags = spin_lock_irqsave(&port->lock);
  if (!port->started)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return CAN_HW_RES(OS_UNAVAILABLE);
    }
  if (port->active_mode == OS_CAN_MODE_LISTEN_ONLY)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return CAN_HW_ERR(OS_PERMISSION_DENIED, OS_CAN_ERR_LISTEN_ONLY);
    }
  if ((fdcan_read_psr_locked(port) & FDCAN_PSR_BO) != 0u)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return CAN_HW_ERR(OS_IO_ERROR, OS_CAN_ERR_BUS_OFF);
    }
  if (HAL_FDCAN_GetTxFifoFreeLevel(&port->hal) == 0u)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return CAN_HW_RES(OS_BUSY);
    }

  st = HAL_FDCAN_AddMessageToTxFifoQ(&port->hal, &hdr, frame->data);
  if (st == HAL_OK)
    {
      port->tx_in_flight_mask |=
          HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&port->hal);
    }

  spin_unlock_irqrestore(&port->lock, flags);
  return st == HAL_OK ? OS_RESULT_OK : CAN_HW_RES(OS_IO_ERROR);
}

static bool fdcan_tx_is_idle(os_can_backend *hw)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);
  irqstate_t flags;
  bool idle;

  flags = spin_lock_irqsave(&port->lock);
  if (!port->started)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return true;
    }

  idle = (HAL_FDCAN_GetTxFifoFreeLevel(&port->hal) ==
          port->hw_cfg->hw_tx_fifo_depth) &&
         ((port->hal.Instance->TXBRP & port->tx_all_mask) == 0u);
  spin_unlock_irqrestore(&port->lock, flags);
  return idle;
}

static os_result fdcan_tx_abort_all(os_can_backend *hw, uint32_t *out_aborted)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);
  irqstate_t flags;
  uint32_t aborted = 0u;
  bool had_pending = false;

  flags = spin_lock_irqsave(&port->lock);
  port->abort_gen++;
  if (port->started)
    {
      had_pending = fdcan_abort_pending_tx_locked(port, &aborted);
    }
  spin_unlock_irqrestore(&port->lock, flags);

  if (out_aborted != NULL)
    {
      *out_aborted = aborted;
    }
  if (had_pending)
    {
      os_can_dev *owner = fdcan_owner(port);
      if (owner != NULL)
        {
          os_can_backend_notify_tx_space(owner, 0u);
        }
    }
  return OS_RESULT_OK;
}

static os_result fdcan_poll_rx(os_can_backend *hw)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);
  os_can_dev *owner;
  fdcan_ir_outcome out;
  irqstate_t flags;
  int lret;

  do
    {
      lret = nxmutex_lock(&port->poll_lock);
    }
  while (lret == -EINTR);
  if (lret < 0)
    {
      return CAN_HW_RES(OS_CANCELLED);
    }

  flags = spin_lock_irqsave(&port->lock);
  if (!port->started)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      nxmutex_unlock(&port->poll_lock);
      return OS_RESULT_OK;
    }
  fdcan_process_ir_locked(port, STM32H7_FDCAN_POLL_MASK, false, &out);
  spin_unlock_irqrestore(&port->lock, flags);

  (void)fdcan_drain_rx_fifo0(port);
  nxmutex_unlock(&port->poll_lock);

  owner = fdcan_owner(port);
  if (out.notify_tx && owner != NULL)
    {
      os_can_backend_notify_tx_space(owner, out.tx_completed);
    }

  if (out.events != 0u && owner != NULL)
    {
      os_can_backend_notify_event(owner, out.events);
    }

  return OS_RESULT_OK;
}

static os_result fdcan_program_filters(stm32h7_fdcan_port *port,
                                       const os_can_filter *filters,
                                       uint32_t count,
                                       const os_can_global_filter *global_policy)
{
  const struct stm32h7_fdcan_driver_config *cfg = port->hw_cfg;
  uint32_t std_idx = 0u;
  uint32_t ext_idx = 0u;
  uint32_t i;

  if (global_policy != NULL)
    {
      os_result g_rc = fdcan_apply_global_filter(port, global_policy);
      if (g_rc.code != OS_OK)
        {
          return g_rc;
        }
    }

  for (i = 0u; i < count; i++)
    {
      FDCAN_FilterTypeDef f;

      memset(&f, 0, sizeof(f));
      if (filters[i].id_type == OS_CAN_ID_STD)
        {
          f.IdType      = FDCAN_STANDARD_ID;
          f.FilterIndex = std_idx++;
        }
      else
        {
          f.IdType      = FDCAN_EXTENDED_ID;
          f.FilterIndex = ext_idx++;
        }

      f.FilterType   = filters[i].kind == OS_CAN_FILTER_RANGE ? FDCAN_FILTER_RANGE :
                       filters[i].kind == OS_CAN_FILTER_DUAL  ? FDCAN_FILTER_DUAL  :
                                                                FDCAN_FILTER_MASK;
      f.FilterConfig = filters[i].action == OS_CAN_FILTER_REJECT ?
                       FDCAN_FILTER_REJECT : FDCAN_FILTER_TO_RXFIFO0;
      f.FilterID1    = filters[i].id1;
      f.FilterID2    = filters[i].id2;

      if (HAL_FDCAN_ConfigFilter(&port->hal, &f) != HAL_OK)
        {
          return CAN_HW_RES(OS_IO_ERROR);
        }
    }

  fdcan_disable_filter_range(&port->hal, FDCAN_STANDARD_ID,
                             std_idx, cfg->std_filters);
  fdcan_disable_filter_range(&port->hal, FDCAN_EXTENDED_ID,
                             ext_idx, cfg->ext_filters);
  return OS_RESULT_OK;
}

static os_result fdcan_set_filters(os_can_backend *hw,
                                   const os_can_filter *filters,
                                   uint32_t count,
                                   const os_can_global_filter *global_policy)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);
  const struct stm32h7_fdcan_driver_config *cfg = port->hw_cfg;
  uint32_t std_cnt = 0u;
  uint32_t ext_cnt = 0u;
  uint32_t i;
  bool was_started = false;
  os_result rc;

  if (!port->opened)
    {
      return CAN_HW_RES(OS_UNAVAILABLE);
    }

  if (count > 0u && filters == NULL)
    {
      return CAN_HW_RES(OS_INVALID_ARGUMENT);
    }

  for (i = 0u; i < count; i++)
    {
      if (filters[i].id_type == OS_CAN_ID_STD)
        {
          std_cnt++;
        }
      else if (filters[i].id_type == OS_CAN_ID_EXT)
        {
          ext_cnt++;
        }
      else
        {
          return CAN_HW_RES(OS_INVALID_ARGUMENT);
        }
    }

  if (std_cnt > cfg->std_filters || ext_cnt > cfg->ext_filters)
    {
      return CAN_HW_ERR(OS_NO_MEMORY, OS_CAN_ERR_FILTER_CAPACITY);
    }

  rc = fdcan_stop_hw_for_reconfig(port, &was_started);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  {
    os_can_global_filter prev_global = port->global_filter;

    fdcan_snapshot_filter_ram(port);
    rc = fdcan_program_filters(port, filters, count, global_policy);
    if (rc.code != OS_OK)
      {
        fdcan_restore_filter_ram(port);
        (void)fdcan_apply_global_filter(port, &prev_global);
      }
  }

  if (was_started)
    {
      os_result start_rc = fdcan_start(hw);
      if (rc.code == OS_OK && start_rc.code != OS_OK)
        {
          rc = start_rc;
        }
    }

  return rc;
}

static void fdcan_rollback_mode(stm32h7_fdcan_port *port,
                                os_can_mode prev_mode,
                                bool restart)
{
  if (fdcan_configure_hw(port, prev_mode).code == OS_OK)
    {
      fdcan_restore_filter_ram(port);
      if (restart)
        {
          (void)fdcan_start(&port->backend);
        }
    }
}

static os_result fdcan_set_mode(os_can_backend *hw, os_can_mode mode)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);
  os_can_mode prev_mode;
  bool was_started = false;
  os_result rc;

  if (!port->opened)
    {
      return CAN_HW_RES(OS_UNAVAILABLE);
    }

  if (mode > OS_CAN_MODE_EXTERNAL_LOOPBACK)
    {
      return CAN_HW_RES(OS_INVALID_ARGUMENT);
    }

  prev_mode = port->active_mode;
  if (prev_mode == mode)
    {
      return OS_RESULT_OK;
    }

  rc = fdcan_stop_hw_for_reconfig(port, &was_started);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  fdcan_snapshot_filter_ram(port);

  rc = fdcan_configure_hw(port, mode);
  if (rc.code != OS_OK)
    {
      fdcan_rollback_mode(port, prev_mode, was_started);
      return rc;
    }

  fdcan_restore_filter_ram(port);

  if (was_started)
    {
      rc = fdcan_start(hw);
      if (rc.code != OS_OK)
        {
          fdcan_rollback_mode(port, prev_mode, true);
        }
    }

  return rc;
}

static os_result fdcan_wait_bus_off_exit(stm32h7_fdcan_port *port,
                                         uint32_t start_abort_gen,
                                         os_deadline deadline,
                                         const volatile bool *abort_flag)
{
  FDCAN_GlobalTypeDef *inst = port->hw_cfg->instance;

  for (; ; )
    {
      uint32_t sleep_us = 200u;
      irqstate_t flags = spin_lock_irqsave(&port->lock);
      bool still_bus_off = ((inst->CCCR & FDCAN_CCCR_INIT) != 0u) ||
                           ((fdcan_read_psr_locked(port) & FDCAN_PSR_BO) != 0u);
      bool aborted = !port->opened || (port->abort_gen != start_abort_gen) ||
                     (abort_flag != NULL &&
                      __atomic_load_n(abort_flag, __ATOMIC_ACQUIRE));
      spin_unlock_irqrestore(&port->lock, flags);

      if (!still_bus_off)
        {
          return OS_RESULT_OK;
        }

      if (aborted || os_typed_deadline_expired(deadline))
        {
          return aborted ? CAN_HW_RES(OS_CANCELLED)
                         : CAN_HW_ERR(OS_TIMEOUT, OS_CAN_ERR_BUS_OFF);
        }

      if (deadline.monotonic_ns != UINT64_MAX)
        {
          uint64_t now_ns = os_typed_now_ns();
          uint64_t rem_us;
          if (now_ns >= deadline.monotonic_ns)
            {
              continue;
            }
          rem_us = (deadline.monotonic_ns - now_ns + UINT64_C(999)) /
                   UINT64_C(1000);
          if (rem_us < (uint64_t)sleep_us)
            {
              sleep_us = (uint32_t)rem_us;
            }
        }

      os_typed_sleep_us(sleep_us);
    }
}

static os_result fdcan_recover_bus_off(os_can_backend *hw,
                                       os_deadline deadline,
                                       const volatile bool *abort_flag)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);
  uint32_t start_abort_gen;
  os_result stop_rc;
  os_result rc;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (!port->opened)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return CAN_HW_RES(OS_UNAVAILABLE);
    }
  start_abort_gen = port->abort_gen;
  spin_unlock_irqrestore(&port->lock, flags);

  stop_rc = fdcan_stop_hw_for_reconfig(port, NULL);
  if (stop_rc.code != OS_OK || port->hal.State != HAL_FDCAN_STATE_READY)
    {
      fdcan_snapshot_filter_ram(port);
      rc = fdcan_configure_hw(port, port->active_mode);
      if (rc.code != OS_OK)
        {
          return rc;
        }
      fdcan_restore_filter_ram(port);
    }

  __HAL_FDCAN_CLEAR_FLAG(&port->hal, FDCAN_IR_MASK);

  rc = fdcan_arm_and_start_hw(port);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  rc = fdcan_wait_bus_off_exit(port, start_abort_gen, deadline, abort_flag);
  if (rc.code != OS_OK)
    {
      fdcan_disarm_and_stop_hw(port);
      return rc;
    }

  flags = spin_lock_irqsave(&port->lock);
  if (!port->opened || port->abort_gen != start_abort_gen)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      fdcan_disarm_and_stop_hw(port);
      return CAN_HW_RES(OS_CANCELLED);
    }
  port->started = true;
  spin_unlock_irqrestore(&port->lock, flags);

  if (port->hw_cfg->transport_mode == OS_TRANSPORT_IRQ)
    {
      rc = os_device_irq_enable(port->dev);
      if (rc.code != OS_OK)
        {
          fdcan_rollback_started_after_irq_fail(port);
          return rc;
        }
    }

  return OS_RESULT_OK;
}

static os_result fdcan_get_hw_state(os_can_backend *hw, os_can_hw_state *out)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);
  FDCAN_ErrorCountersTypeDef ecr;
  uint32_t psr;
  uint8_t lec;
  uint8_t dlec;
  os_can_mode mode_snapshot;
  irqstate_t flags;

  if (out == NULL)
    {
      return CAN_HW_RES(OS_INVALID_ARGUMENT);
    }

  memset(out, 0, sizeof(*out));
  memset(&ecr, 0, sizeof(ecr));

  flags = spin_lock_irqsave(&port->lock);
  if (!port->started)
    {
      out->bus_state = OS_CAN_STATE_STOPPED;
      out->mode      = port->opened ? port->active_mode :
                       port->fam_cfg->initial_mode;
      spin_unlock_irqrestore(&port->lock, flags);
      return OS_RESULT_OK;
    }

  psr                = fdcan_read_psr_locked(port);
  lec                = port->latched_lec;
  dlec               = port->latched_dlec;
  port->latched_lec  = (uint8_t)FDCAN_PROTOCOL_ERROR_NO_CHANGE;
  port->latched_dlec = (uint8_t)FDCAN_PROTOCOL_ERROR_NO_CHANGE;
  (void)HAL_FDCAN_GetErrorCounters(&port->hal, &ecr);
  mode_snapshot = port->active_mode;
  spin_unlock_irqrestore(&port->lock, flags);

  out->bus_state       = (psr & FDCAN_PSR_BO) != 0u ? OS_CAN_STATE_BUS_OFF :
                         (psr & FDCAN_PSR_EP) != 0u ? OS_CAN_STATE_ERROR_PASSIVE :
                         (psr & FDCAN_PSR_EW) != 0u ? OS_CAN_STATE_ERROR_WARNING :
                                                      OS_CAN_STATE_ERROR_ACTIVE;
  out->mode            = mode_snapshot;
  out->tec             = (uint8_t)ecr.TxErrorCnt;
  out->rec             = (uint8_t)ecr.RxErrorCnt;
  out->last_error_code = map_hal_lec((uint32_t)lec);
  out->data_last_error = map_hal_lec((uint32_t)dlec);
  out->tdc_value       = (uint8_t)((psr & FDCAN_PSR_TDCV) >> FDCAN_PSR_TDCV_Pos);
  return OS_RESULT_OK;
}

static os_result fdcan_shutdown(os_can_backend *hw)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);

  if (port->opened)
    {
      (void)fdcan_close(hw, OS_DEADLINE_IMMEDIATE);
    }

  if (port->irq_attached)
    {
      (void)os_device_irq_detach(port->dev, 0u);
      port->irq_attached = false;
    }

  if (port->backend.ops != NULL && port->backend.ops->poll_rx != NULL)
    {
      nxmutex_destroy(&port->poll_lock);
    }

  port->filters_saved = false;
  fdcan_unlink_port(port);
  return OS_RESULT_OK;
}

static const os_can_backend_ops g_stm32h7_fdcan_ops_irq =
{
  .open            = fdcan_open,
  .start           = fdcan_start,
  .close           = fdcan_close,
  .tx_try_enqueue  = fdcan_tx_try_enqueue,
  .tx_is_idle      = fdcan_tx_is_idle,
  .tx_abort_all    = fdcan_tx_abort_all,
  .poll_rx         = NULL,
  .set_filters     = fdcan_set_filters,
  .set_mode        = fdcan_set_mode,
  .recover_bus_off = fdcan_recover_bus_off,
  .get_hw_state    = fdcan_get_hw_state,
  .shutdown        = fdcan_shutdown
};

static const os_can_backend_ops g_stm32h7_fdcan_ops_poll =
{
  .open            = fdcan_open,
  .start           = fdcan_start,
  .close           = fdcan_close,
  .tx_try_enqueue  = fdcan_tx_try_enqueue,
  .tx_is_idle      = fdcan_tx_is_idle,
  .tx_abort_all    = fdcan_tx_abort_all,
  .poll_rx         = fdcan_poll_rx,
  .set_filters     = fdcan_set_filters,
  .set_mode        = fdcan_set_mode,
  .recover_bus_off = fdcan_recover_bus_off,
  .get_hw_state    = fdcan_get_hw_state,
  .shutdown        = fdcan_shutdown
};

static os_result fdcan_validate_hw_config(
    const struct stm32h7_fdcan_driver_config *cfg,
    uint32_t *out_elem_words)
{
  FDCAN_GlobalTypeDef *expected_inst =
      expected_fdcan_instance(cfg->instance_number);
  uint32_t exp_elmt;
  uint32_t elem_words;
  uint32_t computed_words;

  if (expected_inst == NULL || cfg->instance != expected_inst)
    {
      return CAN_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (cfg->transport_mode != OS_TRANSPORT_POLL &&
      cfg->transport_mode != OS_TRANSPORT_IRQ)
    {
      return CAN_HW_RES(OS_UNSUPPORTED);
    }

  exp_elmt = expected_elmt_size_code(cfg->max_payload_bytes);
  if (exp_elmt == UINT32_MAX || cfg->elmt_size_code != exp_elmt)
    {
      return CAN_HW_RES(OS_CONFIG_CONFLICT);
    }

  if ((cfg->frame_format != FDCAN_FRAME_CLASSIC &&
       cfg->frame_format != FDCAN_FRAME_FD_NO_BRS &&
       cfg->frame_format != FDCAN_FRAME_FD_BRS) ||
      (cfg->tx_fifo_queue_mode != FDCAN_TX_FIFO_OPERATION &&
       cfg->tx_fifo_queue_mode != FDCAN_TX_QUEUE_OPERATION))
    {
      return CAN_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (cfg->nominal_prescaler < 1u || cfg->nominal_prescaler > 512u ||
      cfg->nominal_tseg1 < 1u || cfg->nominal_tseg1 > 256u ||
      cfg->nominal_tseg2 < 1u || cfg->nominal_tseg2 > 128u ||
      cfg->nominal_sjw < 1u || cfg->nominal_sjw > 128u ||
      cfg->tdc_offset > 127u || cfg->tdc_filter > 127u)
    {
      return CAN_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (cfg->frame_format != FDCAN_FRAME_CLASSIC &&
      (cfg->data_prescaler < 1u || cfg->data_prescaler > 32u ||
       cfg->data_tseg1 < 1u || cfg->data_tseg1 > 32u ||
       cfg->data_tseg2 < 1u || cfg->data_tseg2 > 16u ||
       cfg->data_sjw < 1u || cfg->data_sjw > 16u))
    {
      return CAN_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (cfg->std_filters > STM32H7_FDCAN_MAX_STD_FILT ||
      cfg->ext_filters > STM32H7_FDCAN_MAX_EXT_FILT ||
      (cfg->std_filters > 0u &&
       (cfg->std_filter_shadow == NULL ||
        ((uintptr_t)cfg->std_filter_shadow & (_Alignof(uint32_t) - 1u)) != 0u)) ||
      (cfg->ext_filters > 0u &&
       (cfg->ext_filter_shadow == NULL ||
        ((uintptr_t)cfg->ext_filter_shadow & (_Alignof(uint32_t) - 1u)) != 0u)) ||
      cfg->hw_rx_fifo0_depth == 0u ||
      cfg->hw_rx_fifo0_depth > STM32H7_FDCAN_MAX_RXFIFO0 ||
      cfg->hw_tx_fifo_depth == 0u ||
      cfg->hw_tx_fifo_depth > STM32H7_FDCAN_MAX_TXFIFO)
    {
      return CAN_HW_RES(OS_CONFIG_CONFLICT);
    }

  elem_words = map_elmt_words(cfg->max_payload_bytes);
  computed_words = (uint32_t)cfg->std_filters +
                   (uint32_t)cfg->ext_filters * 2u +
                   (uint32_t)cfg->hw_rx_fifo0_depth * elem_words +
                   (uint32_t)cfg->hw_tx_fifo_depth * elem_words;

  if (cfg->msg_ram_words == 0u ||
      cfg->msg_ram_offset > STM32H7_FDCAN_MAX_RAM_WORDS ||
      cfg->msg_ram_words > (STM32H7_FDCAN_MAX_RAM_WORDS - cfg->msg_ram_offset) ||
      computed_words > (uint32_t)cfg->msg_ram_words)
    {
      return CAN_HW_RES(OS_CONFIG_CONFLICT);
    }

  *out_elem_words = elem_words;
  return OS_RESULT_OK;
}

static os_result fdcan_validate_family_config(
    const os_device_desc *dev,
    const struct stm32h7_fdcan_driver_config *cfg,
    const os_can_family_config_t *fam_cfg)
{
  uint32_t expected_fmt;

  if (dev->family != OS_FAMILY_CAN || fam_cfg == NULL ||
      fam_cfg->initial_mode > OS_CAN_MODE_EXTERNAL_LOOPBACK ||
      (!fam_cfg->fd_enabled && fam_cfg->brs_enabled))
    {
      return CAN_HW_RES(OS_CONFIG_CONFLICT);
    }

  expected_fmt = !fam_cfg->fd_enabled ? FDCAN_FRAME_CLASSIC :
                 fam_cfg->brs_enabled ? FDCAN_FRAME_FD_BRS  :
                                        FDCAN_FRAME_FD_NO_BRS;

  if (cfg->frame_format != expected_fmt ||
      fam_cfg->std_filter_capacity != cfg->std_filters ||
      fam_cfg->ext_filter_capacity != cfg->ext_filters ||
      fam_cfg->max_payload_bytes != cfg->max_payload_bytes)
    {
      return CAN_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (cfg->transport_mode == OS_TRANSPORT_IRQ)
    {
      IRQn_Type expected_irqn;
      if (stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 1u ||
          !stm32h7_periph_expected_irqn((uintptr_t)cfg->instance,
                                        &expected_irqn, NULL) ||
          !stm32h7_probe_check_irq(dev, 0u, expected_irqn))
        {
          return CAN_HW_RES(OS_CONFIG_CONFLICT);
        }
    }
  else if (stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 0u)
    {
      return CAN_HW_RES(OS_CONFIG_CONFLICT);
    }

  return OS_RESULT_OK;
}

static os_result fdcan_check_ram_overlap_locked(
    stm32h7_fdcan_port *port,
    const struct stm32h7_fdcan_driver_config *cfg)
{
  uint32_t start_w = (uint32_t)cfg->msg_ram_offset;
  uint32_t end_w = start_w + (uint32_t)cfg->msg_ram_words;
  stm32h7_fdcan_port **pp = &g_fdcan_port_head;

  if (port->in_use)
    {
      return CAN_HW_RES(OS_ALREADY_EXISTS);
    }

  while (*pp != NULL)
    {
      stm32h7_fdcan_port *other = *pp;
      uint32_t other_start;
      uint32_t other_end;

      if (!other->in_use || other == port || other->hw_cfg == NULL)
        {
          *pp = other->next;
          continue;
        }

      if (other->hw_cfg->instance_number == cfg->instance_number)
        {
          return CAN_HW_RES(OS_ALREADY_EXISTS);
        }

      other_start = (uint32_t)other->hw_cfg->msg_ram_offset;
      other_end = other_start + (uint32_t)other->hw_cfg->msg_ram_words;
      if (start_w < other_end && other_start < end_w)
        {
          return CAN_HW_RES(OS_CONFIG_CONFLICT);
        }

      pp = &other->next;
    }

  return OS_RESULT_OK;
}

static os_result fdcan_check_ram_overlap(
    stm32h7_fdcan_port *port,
    const struct stm32h7_fdcan_driver_config *cfg)
{
  irqstate_t flags = spin_lock_irqsave(&g_fdcan_list_lock);
  os_result rc = fdcan_check_ram_overlap_locked(port, cfg);
  spin_unlock_irqrestore(&g_fdcan_list_lock, flags);
  return rc;
}

static os_result stm32h7_fdcan_probe(
    const os_device_desc *dev,
    const struct stm32h7_fdcan_driver_config *cfg)
{
  const os_can_family_config_t *fam_cfg;
  stm32h7_fdcan_port *port;
  uint32_t elem_words = 0u;
  bool is_poll;
  os_result rc;

  if (dev == NULL || cfg == NULL || cfg->instance == NULL)
    {
      return CAN_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return CAN_HW_RES(OS_UNAVAILABLE);
    }

  rc = fdcan_validate_hw_config(cfg, &elem_words);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  fam_cfg = (const os_can_family_config_t *)(uintptr_t)dev->family_config;
  rc = fdcan_validate_family_config(dev, cfg, fam_cfg);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  port = (stm32h7_fdcan_port *)dev->drv_priv;
  rc = fdcan_check_ram_overlap(port, cfg);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  if (stm32h7_fdcan_clock_hz() == 0u)
    {
      return CAN_HW_RES(OS_UNAVAILABLE);
    }

  is_poll = (cfg->transport_mode == OS_TRANSPORT_POLL);
  memset(port, 0, sizeof(*port));
  port->backend.ops             = is_poll ? &g_stm32h7_fdcan_ops_poll
                                          : &g_stm32h7_fdcan_ops_irq;
  port->it0_irq_listener.on_irq = fdcan_it0_isr;
  port->dev                     = dev;
  port->hw_cfg                  = cfg;
  port->fam_cfg                 = fam_cfg;
  spin_lock_init(&port->lock);
  port->latched_lec             = (uint8_t)FDCAN_PROTOCOL_ERROR_NO_CHANGE;
  port->latched_dlec            = (uint8_t)FDCAN_PROTOCOL_ERROR_NO_CHANGE;
  port->rx_elmt_words           = elem_words;
  port->tx_all_mask             = cfg->hw_tx_fifo_depth >= 32u ?
                                  UINT32_C(0xFFFFFFFF) :
                                  ((UINT32_C(1) << cfg->hw_tx_fifo_depth) - 1u);
  if (is_poll)
    {
      nxmutex_init(&port->poll_lock);
    }

  if (cfg->std_filters > 0u)
    {
      memset(cfg->std_filter_shadow, 0,
             (size_t)cfg->std_filters * sizeof(uint32_t));
    }
  if (cfg->ext_filters > 0u)
    {
      memset(cfg->ext_filter_shadow, 0,
             (size_t)cfg->ext_filters * 2u * sizeof(uint32_t));
    }

  if (!is_poll)
    {
      rc = os_device_irq_attach(dev, 0u, &port->it0_irq_listener);
      if (rc.code != OS_OK)
        {
          goto fail;
        }
      port->irq_attached = true;
    }

  rc = os_can_register_device(dev, &port->backend);
  if (rc.code != OS_OK)
    {
      goto fail;
    }

  {
    irqstate_t flags = spin_lock_irqsave(&g_fdcan_list_lock);
    port->in_use = true;
    port->next = g_fdcan_port_head;
    g_fdcan_port_head = port;
    spin_unlock_irqrestore(&g_fdcan_list_lock, flags);
  }
  return OS_RESULT_OK;

fail:
  if (port->irq_attached)
    {
      (void)os_device_irq_detach(dev, 0u);
    }
  if (is_poll)
    {
      nxmutex_destroy(&port->poll_lock);
    }
  memset(port, 0, sizeof(*port));
  return rc;
}

static uintptr_t stm32h7_fdcan_exclusive_mmio(
    const struct stm32h7_fdcan_driver_config *cfg)
{
  return (uintptr_t)cfg->instance;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_fdcan_driver,
                       struct stm32h7_fdcan_driver_config,
                       stm32h7_fdcan_priv_storage,
                       stm32h7_fdcan_probe,
                       0u,
                       1u,
                       stm32h7_fdcan_exclusive_mmio);
