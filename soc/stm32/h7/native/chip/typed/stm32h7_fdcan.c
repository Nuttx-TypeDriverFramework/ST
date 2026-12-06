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
#include <nuttx/kmalloc.h>
#include <nuttx/mutex.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/can.h>
#include <nuttx/typed/can.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_fdcan.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "stm32h7_res_helpers.h"
#include <stm32h7_cmsis.h>

#define STM32H7_MAX_FDCAN_PORTS      3u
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
  os_can_dev                               *family_dev;
  FDCAN_HandleTypeDef                       hal;
  spinlock_t                                lock;
  mutex_t                                   poll_lock;

  os_can_mode                               active_mode;
  os_can_global_filter                      global_filter;
  uint32_t                                  tx_all_mask;
  uint32_t                                  tx_in_flight_mask;
  uint32_t                                  rx_elmt_words;
  uint32_t                                  abort_gen;
  os_can_frame                              isr_rx_frame;
  uint32_t                                 *saved_std_ram;
  uint32_t                                 *saved_ext_ram;
  bool                                      filters_saved;
  bool                                      opened;
  bool                                      started;
  bool                                      irq_attached;
  bool                                      poll_lock_init;
  bool                                      in_use;
} stm32h7_fdcan_port;

_Static_assert(sizeof(stm32h7_fdcan_port) <= sizeof(stm32h7_fdcan_priv_storage),
               "stm32h7_fdcan_priv_storage too small");
_Static_assert(_Alignof(stm32h7_fdcan_port) <= _Alignof(stm32h7_fdcan_priv_storage),
               "stm32h7_fdcan_priv_storage alignment insufficient");

static stm32h7_fdcan_port *g_fdcan_port_head = NULL;

static void fdcan_unlink_port(stm32h7_fdcan_port *port)
{
  stm32h7_fdcan_port **pp = &g_fdcan_port_head;

  while (*pp != NULL)
    {
      if (*pp == port)
        {
          *pp = port->next;
          port->next = NULL;
          return;
        }

      pp = &(*pp)->next;
    }
}

static void fdcan_free_saved_filters(stm32h7_fdcan_port *port)
{
  if (port->saved_std_ram != NULL)
    {
      kmm_free(port->saved_std_ram);
      port->saved_std_ram = NULL;
    }

  if (port->saved_ext_ram != NULL)
    {
      kmm_free(port->saved_ext_ram);
      port->saved_ext_ram = NULL;
    }

  port->filters_saved = false;
}

static FDCAN_GlobalTypeDef *expected_fdcan_instance(uint32_t instance_number)
{
  switch (instance_number)
    {
      case 1u:
        return FDCAN1;
      case 2u:
        return FDCAN2;
#ifdef FDCAN3
      case 3u:
        return FDCAN3;
#endif
      default:
        return NULL;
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
  port->tx_in_flight_mask = 0u;
  spin_unlock_irqrestore(&port->lock, flags);

  return was_started;
}

static uint32_t map_elmt_words(uint8_t payload_bytes)
{
  return 2u + ((uint32_t)payload_bytes / 4u);
}

static uint32_t map_hal_mode(os_can_mode mode)
{
  switch (mode)
    {
      case OS_CAN_MODE_LISTEN_ONLY:
        return FDCAN_MODE_BUS_MONITORING;
      case OS_CAN_MODE_INTERNAL_LOOPBACK:
        return FDCAN_MODE_INTERNAL_LOOPBACK;
      case OS_CAN_MODE_EXTERNAL_LOOPBACK:
        return FDCAN_MODE_EXTERNAL_LOOPBACK;
      case OS_CAN_MODE_NORMAL:
      default:
        return FDCAN_MODE_NORMAL;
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
      default:
        return OS_CAN_LEC_NONE;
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

static os_result fdcan_apply_global_filter(stm32h7_fdcan_port *port,
                                           const os_can_global_filter *policy)
{
  uint32_t non_std =
      policy->non_matching_std == OS_CAN_NON_MATCH_ACCEPT ?
          FDCAN_ACCEPT_IN_RX_FIFO0 : FDCAN_REJECT;
  uint32_t non_ext =
      policy->non_matching_ext == OS_CAN_NON_MATCH_ACCEPT ?
          FDCAN_ACCEPT_IN_RX_FIFO0 : FDCAN_REJECT;
  uint32_t rem_std =
      policy->reject_remote_std ? FDCAN_REJECT_REMOTE : FDCAN_FILTER_REMOTE;
  uint32_t rem_ext =
      policy->reject_remote_ext ? FDCAN_REJECT_REMOTE : FDCAN_FILTER_REMOTE;

  if (HAL_FDCAN_ConfigGlobalFilter(&port->hal,
                                   non_std, non_ext,
                                   rem_std, rem_ext) != HAL_OK)
    {
      return CAN_HW_RES(OS_IO_ERROR);
    }

  port->global_filter = *policy;
  return OS_RESULT_OK;
}

static void fdcan_snapshot_filter_ram(stm32h7_fdcan_port *port)
{
  const struct stm32h7_fdcan_driver_config *cfg = port->hw_cfg;
  const volatile uint32_t *src;
  uint32_t i;

  if (cfg->std_filters > 0u &&
      port->saved_std_ram != NULL &&
      port->hal.msgRam.StandardFilterSA != 0u)
    {
      src = (const volatile uint32_t *)(uintptr_t)port->hal.msgRam.StandardFilterSA;
      for (i = 0u; i < cfg->std_filters; i++)
        {
          port->saved_std_ram[i] = src[i];
        }
    }

  if (cfg->ext_filters > 0u &&
      port->saved_ext_ram != NULL &&
      port->hal.msgRam.ExtendedFilterSA != 0u)
    {
      src = (const volatile uint32_t *)(uintptr_t)port->hal.msgRam.ExtendedFilterSA;
      for (i = 0u; i < (uint32_t)cfg->ext_filters * 2u; i++)
        {
          port->saved_ext_ram[i] = src[i];
        }
    }

  port->filters_saved = true;
}

static void fdcan_restore_filter_ram(stm32h7_fdcan_port *port)
{
  const struct stm32h7_fdcan_driver_config *cfg = port->hw_cfg;
  volatile uint32_t *dst;
  uint32_t i;

  if (!port->filters_saved)
    {
      return;
    }

  if (cfg->std_filters > 0u &&
      port->saved_std_ram != NULL &&
      port->hal.msgRam.StandardFilterSA != 0u)
    {
      dst = (volatile uint32_t *)(uintptr_t)port->hal.msgRam.StandardFilterSA;
      for (i = 0u; i < cfg->std_filters; i++)
        {
          dst[i] = port->saved_std_ram[i];
        }
    }

  if (cfg->ext_filters > 0u &&
      port->saved_ext_ram != NULL &&
      port->hal.msgRam.ExtendedFilterSA != 0u)
    {
      dst = (volatile uint32_t *)(uintptr_t)port->hal.msgRam.ExtendedFilterSA;
      for (i = 0u; i < (uint32_t)cfg->ext_filters * 2u; i++)
        {
          dst[i] = port->saved_ext_ram[i];
        }
    }
}

/* Re-initializes FDCAN peripheral while clock is active and controller stopped.
 * Strictly avoids RCC_APB1HRSTR_FDCANRST and applies all ST HAL workarounds.
 */
static os_result fdcan_configure_hw(stm32h7_fdcan_port *port, os_can_mode mode)
{
  const struct stm32h7_fdcan_driver_config *cfg = port->hw_cfg;
  FDCAN_HandleTypeDef *h = &port->hal;

  /* Rule #5: zero-init HAL handle before HAL_FDCAN_Init() */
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

  /* Rule #5: HAL_FDCAN_Init() only SET_BITs TXBC.TFQM (L540) and never clears
   * a sticky TFQM bit left from a prior queue-mode configuration. Clear while
   * CCCR.INIT == 1 and CCCR.CCE == 1.
   */
  if (cfg->tx_fifo_queue_mode == FDCAN_TX_FIFO_OPERATION)
    {
      CLEAR_BIT(h->Instance->TXBC, FDCAN_TXBC_TFQM);
    }

  /* Rule #3: force BLOCKING mode to avoid ST HAL L2982 OVERWRITE OOB bug */
  if (HAL_FDCAN_ConfigRxFifoOverwrite(h, FDCAN_RX_FIFO0,
                                      FDCAN_RX_FIFO_BLOCKING) != HAL_OK)
    {
      return CAN_HW_RES(OS_IO_ERROR);
    }

  /* Rule #8: explicit ISO 11898-1 FD frame format mode */
  if (cfg->iso_mode)
    {
      if (HAL_FDCAN_EnableISOMode(h) != HAL_OK)
        {
          return CAN_HW_RES(OS_IO_ERROR);
        }
    }
  else
    {
      if (HAL_FDCAN_DisableISOMode(h) != HAL_OK)
        {
          return CAN_HW_RES(OS_IO_ERROR);
        }
    }

  /* Rule #7: enable Transmitter Delay Compensation for >= 2 Mbps BRS links */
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

  /* Enable internal 16-bit SOF timestamp counter */
  (void)HAL_FDCAN_ConfigTimestampCounter(h, FDCAN_TIMESTAMP_PRESC_1);
  (void)HAL_FDCAN_EnableTimestampCounter(h, FDCAN_TIMESTAMP_INTERNAL);

  /* Rule #8: route all active interrupts to single IT0 line (ILS = 0) */
  if (HAL_FDCAN_ConfigInterruptLines(h, STM32H7_FDCAN_IT0_MASK,
                                     FDCAN_INTERRUPT_LINE0) != HAL_OK)
    {
      return CAN_HW_RES(OS_IO_ERROR);
    }

  /* Clear stale interrupt flags before arming */
  h->Instance->IR = FDCAN_IR_MASK;
  port->tx_in_flight_mask = 0u;
  port->active_mode = mode;

  return fdcan_apply_global_filter(port, &port->global_filter);
}

/* Rule #4: Safe clamped read of one RxFIFO0 element directly from Message RAM.
 * Avoids ST HAL HAL_FDCAN_GetRxMessage() L3093 Classic CAN DLC > 8 OOB read.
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
  bool is_rtr;
  bool is_fd;
  bool is_brs;
  bool is_esi;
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
  is_rtr = (w0 & FDCAN_RXE_R0_RTR) != 0u;
  is_esi = (w0 & FDCAN_RXE_R0_ESI) != 0u;
  is_fd  = (w1 & FDCAN_RXE_R1_FDF) != 0u;
  is_brs = (w1 & FDCAN_RXE_R1_BRS) != 0u;
  dlc    = (uint8_t)((w1 & FDCAN_RXE_R1_DLC_M) >> FDCAN_RXE_R1_DLC_S);

  /* Clamp Classic CAN DLC > 8 to 8 bytes and never exceed configured slot size */
  len = os_can_dlc_to_len(dlc, is_fd);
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
  if (is_rtr && !is_fd)
    {
      out_frame->flags |= OS_CAN_FRAME_RTR;
    }
  if (is_fd)
    {
      out_frame->flags |= OS_CAN_FRAME_FD;
      if (is_brs)
        {
          out_frame->flags |= OS_CAN_FRAME_BRS;
        }
    }
  if (is_esi)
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

  /* Acknowledge Rx FIFO 0 get index */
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

      os_can_backend_notify_rx(port->family_dev, &port->isr_rx_frame);
      drained++;
    }

  return drained;
}

static void fdcan_it0_isr(os_irq_listener *listener)
{
  stm32h7_fdcan_port *port =
      OS_CONTAINER_OF(listener, stm32h7_fdcan_port, it0_irq_listener);
  FDCAN_GlobalTypeDef *inst;
  uint32_t ir;
  uint32_t active;
  uint32_t tx_completed = 0u;
  uint32_t events = 0u;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (!port->started)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  inst = port->hal.Instance;
  ir = inst->IR;
  active = ir & inst->IE;
  if (active == 0u)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  /* Write-1-to-clear active interrupt flags */
  inst->IR = active;

  if ((active & FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST) != 0u)
    {
      events |= OS_CAN_EV_RX_OVERRUN;
    }

  if ((active & (FDCAN_FLAG_TX_COMPLETE | FDCAN_FLAG_TX_FIFO_EMPTY)) != 0u)
    {
      uint32_t done_mask = port->tx_in_flight_mask &
                           (inst->TXBTO | (~inst->TXBRP & port->tx_all_mask));
      port->tx_in_flight_mask &= ~done_mask;
      tx_completed = popcount32(done_mask);
      if (tx_completed == 0u && (active & FDCAN_FLAG_TX_COMPLETE) != 0u)
        {
          tx_completed = 1u;
        }
    }

  if ((active & (FDCAN_FLAG_ERROR_WARNING |
                 FDCAN_FLAG_ERROR_PASSIVE |
                 FDCAN_FLAG_BUS_OFF)) != 0u)
    {
      uint32_t psr = inst->PSR;
      if ((active & FDCAN_FLAG_ERROR_WARNING) != 0u &&
          (psr & FDCAN_PSR_EW) != 0u)
        {
          events |= OS_CAN_EV_ERROR_WARNING;
        }
      if ((active & FDCAN_FLAG_ERROR_PASSIVE) != 0u &&
          (psr & FDCAN_PSR_EP) != 0u)
        {
          events |= OS_CAN_EV_ERROR_PASSIVE;
        }
      if ((active & FDCAN_FLAG_BUS_OFF) != 0u &&
          (psr & FDCAN_PSR_BO) != 0u)
        {
          events |= OS_CAN_EV_BUS_OFF;
        }
    }

  spin_unlock_irqrestore(&port->lock, flags);

  /* Drain hardware RxFIFO0 outside port->lock so notify_rx never nests locks */
  if ((active & FDCAN_FLAG_RX_FIFO0_NEW_MESSAGE) != 0u)
    {
      (void)fdcan_drain_rx_fifo0(port);
    }

  if (tx_completed > 0u || (active & FDCAN_FLAG_TX_FIFO_EMPTY) != 0u)
    {
      os_can_backend_notify_tx_space(port->family_dev, tx_completed);
    }

  if (events != 0u)
    {
      os_can_backend_notify_event(port->family_dev, events);
    }
}

static os_result fdcan_open(os_can_backend *hw,
                            os_can_frame **out_rx_ring,
                            uint32_t *out_rx_ring_frames)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);
  os_result rc;
  os_can_mode initial_mode;

  if (out_rx_ring == NULL || out_rx_ring_frames == NULL)
    {
      return CAN_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (port->opened)
    {
      return CAN_HW_RES(OS_BUSY);
    }

  /* Rule #1: refcounted clock enable only, NEVER assert FDCANRST */
  rc = os_device_clock_enable(port->dev);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  /* Default to accept-all into RxFIFO0 so freshly opened buses work out-of-box */
  port->global_filter.non_matching_std  = OS_CAN_NON_MATCH_ACCEPT;
  port->global_filter.non_matching_ext  = OS_CAN_NON_MATCH_ACCEPT;
  port->global_filter.reject_remote_std = false;
  port->global_filter.reject_remote_ext = false;
  port->filters_saved = false;

  initial_mode = port->fam_cfg != NULL ?
                 port->fam_cfg->initial_mode : OS_CAN_MODE_NORMAL;

  rc = fdcan_configure_hw(port, initial_mode);
  if (rc.code != OS_OK)
    {
      os_device_clock_disable(port->dev);
      return rc;
    }

  {
    irqstate_t flags = spin_lock_irqsave(&port->lock);
    port->opened = true;
    port->started = false;
    port->abort_gen = 0u;
    spin_unlock_irqrestore(&port->lock, flags);
  }
  *out_rx_ring = port->hw_cfg->rx_ring_buf;
  *out_rx_ring_frames = port->hw_cfg->rx_ring_frames;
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

  /* P1-3 strict launch sequence: ActivateNotification -> HAL_FDCAN_Start
   * -> publish started=true under lock -> unmask NVIC last so any latched
   * first-frame RF0N fires immediately into an armed ISR.
   */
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

  flags = spin_lock_irqsave(&port->lock);
  port->started = true;
  spin_unlock_irqrestore(&port->lock, flags);

  if (port->hw_cfg->transport_mode == OS_TRANSPORT_IRQ)
    {
      rc = os_device_irq_enable(port->dev);
      if (rc.code != OS_OK)
        {
          (void)fdcan_quiesce_started(port);
          (void)HAL_FDCAN_DeactivateNotification(&port->hal,
                                                 STM32H7_FDCAN_IT0_MASK);
          (void)HAL_FDCAN_Stop(&port->hal);
          return rc;
        }
    }

  return OS_RESULT_OK;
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

  (void)fdcan_quiesce_started(port);

  (void)HAL_FDCAN_DeactivateNotification(&port->hal, STM32H7_FDCAN_IT0_MASK);
  (void)HAL_FDCAN_AbortTxRequest(&port->hal, port->tx_all_mask);
  if (port->hal.State == HAL_FDCAN_STATE_BUSY)
    {
      (void)HAL_FDCAN_Stop(&port->hal);
    }

  /* Rule #1: release refcounted clock gate only; keep probed slot for reopen */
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

  if (is_fd && port->hw_cfg->frame_format == FDCAN_FRAME_CLASSIC)
    {
      return CAN_HW_ERR(OS_UNSUPPORTED, OS_CAN_ERR_FD_UNSUPPORTED);
    }

  if (is_brs && (!is_fd || port->hw_cfg->frame_format != FDCAN_FRAME_FD_BRS))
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
  hdr.MessageMarker       = 0u;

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

  if ((port->hal.Instance->PSR & FDCAN_PSR_BO) != 0u)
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
  uint32_t pending;
  uint32_t aborted = 0u;

  flags = spin_lock_irqsave(&port->lock);
  port->abort_gen++;
  if (!port->started)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      if (out_aborted != NULL)
        {
          *out_aborted = 0u;
        }
      return OS_RESULT_OK;
    }

  pending = port->hal.Instance->TXBRP & port->tx_all_mask;
  if (pending != 0u)
    {
      aborted = popcount32(pending);
      (void)HAL_FDCAN_AbortTxRequest(&port->hal, pending);
    }
  port->tx_in_flight_mask = 0u;
  spin_unlock_irqrestore(&port->lock, flags);

  if (out_aborted != NULL)
    {
      *out_aborted = aborted;
    }
  return OS_RESULT_OK;
}

static os_result fdcan_poll_rx(os_can_backend *hw)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);
  irqstate_t flags;
  uint32_t events = 0u;
  uint32_t tx_completed = 0u;
  bool notify_tx = false;

  /* P0-1 & P1-5: serialize multi-thread Poll callers over isr_rx_frame */
  nxmutex_lock(&port->poll_lock);

  flags = spin_lock_irqsave(&port->lock);
  if (!port->started)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      nxmutex_unlock(&port->poll_lock);
      return OS_RESULT_OK;
    }

  {
    FDCAN_GlobalTypeDef *inst = port->hal.Instance;
    uint32_t ir = inst->IR;
    uint32_t handled = ir & (FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST |
                             FDCAN_FLAG_TX_COMPLETE |
                             FDCAN_FLAG_TX_FIFO_EMPTY |
                             FDCAN_FLAG_ERROR_WARNING |
                             FDCAN_FLAG_ERROR_PASSIVE |
                             FDCAN_FLAG_BUS_OFF);
    if (handled != 0u)
      {
        inst->IR = handled;

        if ((handled & FDCAN_FLAG_RX_FIFO0_MESSAGE_LOST) != 0u)
          {
            events |= OS_CAN_EV_RX_OVERRUN;
          }

        if ((handled & (FDCAN_FLAG_TX_COMPLETE | FDCAN_FLAG_TX_FIFO_EMPTY)) != 0u)
          {
            uint32_t done = port->tx_in_flight_mask &
                            (inst->TXBTO | (~inst->TXBRP & port->tx_all_mask));
            port->tx_in_flight_mask &= ~done;
            tx_completed = popcount32(done);
            if (tx_completed == 0u && (handled & FDCAN_FLAG_TX_COMPLETE) != 0u)
              {
                tx_completed = 1u;
              }
            notify_tx = true;
          }

        if ((handled & (FDCAN_FLAG_ERROR_WARNING |
                        FDCAN_FLAG_ERROR_PASSIVE |
                        FDCAN_FLAG_BUS_OFF)) != 0u)
          {
            uint32_t psr = inst->PSR;
            if ((handled & FDCAN_FLAG_ERROR_WARNING) != 0u &&
                (psr & FDCAN_PSR_EW) != 0u)
              {
                events |= OS_CAN_EV_ERROR_WARNING;
              }
            if ((handled & FDCAN_FLAG_ERROR_PASSIVE) != 0u &&
                (psr & FDCAN_PSR_EP) != 0u)
              {
                events |= OS_CAN_EV_ERROR_PASSIVE;
              }
            if ((handled & FDCAN_FLAG_BUS_OFF) != 0u &&
                (psr & FDCAN_PSR_BO) != 0u)
              {
                events |= OS_CAN_EV_BUS_OFF;
              }
          }
      }
  }
  spin_unlock_irqrestore(&port->lock, flags);

  (void)fdcan_drain_rx_fifo0(port);

  nxmutex_unlock(&port->poll_lock);

  if (notify_tx)
    {
      os_can_backend_notify_tx_space(port->family_dev, tx_completed);
    }

  if (events != 0u)
    {
      os_can_backend_notify_event(port->family_dev, events);
    }

  return OS_RESULT_OK;
}

static os_result fdcan_set_filters(os_can_backend *hw,
                                   const os_can_filter *filters,
                                   uint32_t count,
                                   const os_can_global_filter *global_policy)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);
  const struct stm32h7_fdcan_driver_config *cfg = port->hw_cfg;
  uint32_t std_idx = 0u;
  uint32_t ext_idx = 0u;
  uint32_t i;
  bool was_started;
  os_result rc = OS_RESULT_OK;

  if (!port->opened)
    {
      return CAN_HW_RES(OS_UNAVAILABLE);
    }

  if (count > 0u && filters == NULL)
    {
      return CAN_HW_RES(OS_INVALID_ARGUMENT);
    }

  /* Pre-validate counts before pausing hardware */
  for (i = 0u; i < count; i++)
    {
      if (filters[i].id_type == OS_CAN_ID_STD)
        {
          std_idx++;
        }
      else if (filters[i].id_type == OS_CAN_ID_EXT)
        {
          ext_idx++;
        }
      else
        {
          return CAN_HW_RES(OS_INVALID_ARGUMENT);
        }
    }

  if (std_idx > cfg->std_filters || ext_idx > cfg->ext_filters)
    {
      return CAN_HW_ERR(OS_NO_MEMORY, OS_CAN_ERR_FILTER_CAPACITY);
    }

  was_started = fdcan_quiesce_started(port);
  if (was_started)
    {
      (void)HAL_FDCAN_DeactivateNotification(&port->hal, STM32H7_FDCAN_IT0_MASK);
      (void)HAL_FDCAN_Stop(&port->hal);
    }

  if (global_policy != NULL)
    {
      rc = fdcan_apply_global_filter(port, global_policy);
    }

  std_idx = 0u;
  ext_idx = 0u;
  for (i = 0u; rc.code == OS_OK && i < count; i++)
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

      switch (filters[i].kind)
        {
          case OS_CAN_FILTER_RANGE:
            f.FilterType = FDCAN_FILTER_RANGE;
            break;
          case OS_CAN_FILTER_DUAL:
            f.FilterType = FDCAN_FILTER_DUAL;
            break;
          case OS_CAN_FILTER_MASK:
          default:
            f.FilterType = FDCAN_FILTER_MASK;
            break;
        }

      f.FilterConfig = filters[i].action == OS_CAN_FILTER_REJECT ?
                       FDCAN_FILTER_REJECT : FDCAN_FILTER_TO_RXFIFO0;
      f.FilterID1    = filters[i].id1;
      f.FilterID2    = filters[i].id2;

      if (HAL_FDCAN_ConfigFilter(&port->hal, &f) != HAL_OK)
        {
          rc = CAN_HW_RES(OS_IO_ERROR);
          break;
        }
    }

  /* Explicitly disable all remaining unused filter slots to prevent ghost hits */
  for (; rc.code == OS_OK && std_idx < cfg->std_filters; std_idx++)
    {
      FDCAN_FilterTypeDef dis;

      memset(&dis, 0, sizeof(dis));
      dis.IdType       = FDCAN_STANDARD_ID;
      dis.FilterIndex  = std_idx;
      dis.FilterType   = FDCAN_FILTER_MASK;
      dis.FilterConfig = FDCAN_FILTER_DISABLE;
      (void)HAL_FDCAN_ConfigFilter(&port->hal, &dis);
    }

  for (; rc.code == OS_OK && ext_idx < cfg->ext_filters; ext_idx++)
    {
      FDCAN_FilterTypeDef dis;

      memset(&dis, 0, sizeof(dis));
      dis.IdType       = FDCAN_EXTENDED_ID;
      dis.FilterIndex  = ext_idx;
      dis.FilterType   = FDCAN_FILTER_MASK;
      dis.FilterConfig = FDCAN_FILTER_DISABLE;
      (void)HAL_FDCAN_ConfigFilter(&port->hal, &dis);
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

static os_result fdcan_set_mode(os_can_backend *hw, os_can_mode mode)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);
  bool was_started;
  os_result rc;

  if (!port->opened)
    {
      return CAN_HW_RES(OS_UNAVAILABLE);
    }

  if (mode > OS_CAN_MODE_EXTERNAL_LOOPBACK)
    {
      return CAN_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (port->active_mode == mode)
    {
      return OS_RESULT_OK;
    }

  /* P0-2: quiesce IRQ + lock-protected started=false before HAL Stop/memset/Init */
  was_started = fdcan_quiesce_started(port);
  if (was_started)
    {
      (void)HAL_FDCAN_DeactivateNotification(&port->hal, STM32H7_FDCAN_IT0_MASK);
      (void)HAL_FDCAN_AbortTxRequest(&port->hal, port->tx_all_mask);
      (void)HAL_FDCAN_Stop(&port->hal);
    }

  /* Preserve programmed hardware filters across HAL_FDCAN_Init() RAM flush */
  fdcan_snapshot_filter_ram(port);

  rc = fdcan_configure_hw(port, mode);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  fdcan_restore_filter_ram(port);

  if (was_started)
    {
      rc = fdcan_start(hw);
    }

  return rc;
}

/* Rule #6 & P1-4: Explicit Bus-Off recovery sequence with timeout parking
 * and HAL_FDCAN_Stop() failure recovery (zero FDCANRST).
 */
static os_result fdcan_recover_bus_off(os_can_backend *hw, os_deadline deadline)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);
  FDCAN_GlobalTypeDef *inst = port->hw_cfg->instance;
  HAL_StatusTypeDef stop_st = HAL_OK;
  uint32_t start_abort_gen;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (!port->opened)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return CAN_HW_RES(OS_UNAVAILABLE);
    }
  start_abort_gen = port->abort_gen;
  spin_unlock_irqrestore(&port->lock, flags);

  (void)fdcan_quiesce_started(port);

  (void)HAL_FDCAN_DeactivateNotification(&port->hal, STM32H7_FDCAN_IT0_MASK);
  (void)HAL_FDCAN_AbortTxRequest(&port->hal, port->tx_all_mask);
  if (port->hal.State == HAL_FDCAN_STATE_BUSY)
    {
      stop_st = HAL_FDCAN_Stop(&port->hal);
    }

  /* P1-4: rebuild HAL to READY if Stop() failed or state diverged */
  if (stop_st != HAL_OK || port->hal.State != HAL_FDCAN_STATE_READY)
    {
      os_result reinit_rc;

      fdcan_snapshot_filter_ram(port);
      reinit_rc = fdcan_configure_hw(port, port->active_mode);
      if (reinit_rc.code != OS_OK)
        {
          return reinit_rc;
        }
      fdcan_restore_filter_ram(port);
    }

  inst->IR = FDCAN_IR_MASK;

  /* P1-3: arm notifications before HAL_FDCAN_Start(), unmask NVIC only after recovery */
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

  /* Wait for Bosch M_CAN 128 x 11 recessive bits recovery (INIT==0 && BO==0) */
  while (((inst->CCCR & FDCAN_CCCR_INIT) != 0u) ||
         ((inst->PSR & FDCAN_PSR_BO) != 0u))
    {
      bool aborted;
      uint32_t sleep_us = 200u;

      flags = spin_lock_irqsave(&port->lock);
      aborted = !port->opened || (port->abort_gen != start_abort_gen);
      spin_unlock_irqrestore(&port->lock, flags);

      if (aborted || os_typed_deadline_expired(deadline))
        {
          /* P1-4: park controller back in INIT=1 on cancel/timeout so it never self-recovers */
          if (port->hw_cfg->transport_mode == OS_TRANSPORT_IRQ)
            {
              (void)HAL_FDCAN_DeactivateNotification(&port->hal,
                                                     STM32H7_FDCAN_IT0_MASK);
            }
          (void)HAL_FDCAN_Stop(&port->hal);
          return aborted ? CAN_HW_RES(OS_CANCELLED)
                         : CAN_HW_ERR(OS_TIMEOUT, OS_CAN_ERR_BUS_OFF);
        }

      if (deadline.monotonic_ns != UINT64_MAX)
        {
          uint64_t now_ns = os_typed_now_ns();
          if (now_ns >= deadline.monotonic_ns)
            {
              continue;
            }
          {
            uint64_t rem_us = (deadline.monotonic_ns - now_ns + UINT64_C(999)) /
                              UINT64_C(1000);
            if (rem_us < (uint64_t)sleep_us)
              {
                sleep_us = (uint32_t)rem_us;
              }
          }
        }

      os_typed_sleep_us(sleep_us);
    }

  flags = spin_lock_irqsave(&port->lock);
  if (!port->opened || port->abort_gen != start_abort_gen)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      if (port->hw_cfg->transport_mode == OS_TRANSPORT_IRQ)
        {
          (void)HAL_FDCAN_DeactivateNotification(&port->hal,
                                                 STM32H7_FDCAN_IT0_MASK);
        }
      (void)HAL_FDCAN_Stop(&port->hal);
      return CAN_HW_RES(OS_CANCELLED);
    }
  port->started = true;
  spin_unlock_irqrestore(&port->lock, flags);

  if (port->hw_cfg->transport_mode == OS_TRANSPORT_IRQ)
    {
      os_result irq_rc = os_device_irq_enable(port->dev);
      if (irq_rc.code != OS_OK)
        {
          (void)fdcan_quiesce_started(port);
          (void)HAL_FDCAN_DeactivateNotification(&port->hal,
                                                 STM32H7_FDCAN_IT0_MASK);
          (void)HAL_FDCAN_Stop(&port->hal);
          return irq_rc;
        }
    }

  return OS_RESULT_OK;
}

static os_result fdcan_get_hw_state(os_can_backend *hw, os_can_hw_state *out)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);
  FDCAN_ProtocolStatusTypeDef psr;
  FDCAN_ErrorCountersTypeDef ecr;
  os_can_mode mode_snapshot;
  irqstate_t flags;

  if (out == NULL)
    {
      return CAN_HW_RES(OS_INVALID_ARGUMENT);
    }

  memset(out, 0, sizeof(*out));
  memset(&psr, 0, sizeof(psr));
  memset(&ecr, 0, sizeof(ecr));

  /* P0-2: guard port->hal MMIO reads under port->lock + port->started */
  flags = spin_lock_irqsave(&port->lock);
  if (!port->started)
    {
      out->bus_state = OS_CAN_STATE_STOPPED;
      out->mode      = port->opened ? port->active_mode :
                       (port->fam_cfg != NULL ?
                        port->fam_cfg->initial_mode : OS_CAN_MODE_NORMAL);
      spin_unlock_irqrestore(&port->lock, flags);
      return OS_RESULT_OK;
    }

  (void)HAL_FDCAN_GetProtocolStatus(&port->hal, &psr);
  (void)HAL_FDCAN_GetErrorCounters(&port->hal, &ecr);
  mode_snapshot = port->active_mode;
  spin_unlock_irqrestore(&port->lock, flags);

  if (psr.BusOff != 0u)
    {
      out->bus_state = OS_CAN_STATE_BUS_OFF;
    }
  else if (psr.ErrorPassive != 0u)
    {
      out->bus_state = OS_CAN_STATE_ERROR_PASSIVE;
    }
  else if (psr.Warning != 0u)
    {
      out->bus_state = OS_CAN_STATE_ERROR_WARNING;
    }
  else
    {
      out->bus_state = OS_CAN_STATE_ERROR_ACTIVE;
    }

  out->mode            = mode_snapshot;
  out->tec             = (uint8_t)ecr.TxErrorCnt;
  out->rec             = (uint8_t)ecr.RxErrorCnt;
  out->last_error_code = map_hal_lec(psr.LastErrorCode);
  out->data_last_error = map_hal_lec(psr.DataLastErrorCode);
  out->tdc_value       = (uint8_t)(psr.TDCvalue & 0x7Fu);
  return OS_RESULT_OK;
}

static os_result fdcan_shutdown(os_can_backend *hw)
{
  stm32h7_fdcan_port *port = OS_CONTAINER_OF(hw, stm32h7_fdcan_port, backend);

  if (port->opened)
    {
      (void)fdcan_close(hw, OS_DEADLINE_IMMEDIATE);
    }

  /* P1-1: pin release is owned by boot.c; detach IRQ & destroy mutex here */
  if (port->irq_attached)
    {
      const struct stm32h7_irq_config *irq_cfg = stm32h7_find_irq_config(port->dev, 0u);
      if (irq_cfg != NULL)
        {
          stm32h7_irq_detach(irq_cfg->irqn);
        }
      port->irq_attached = false;
    }

  if (port->poll_lock_init)
    {
      nxmutex_destroy(&port->poll_lock);
      port->poll_lock_init = false;
    }

  fdcan_free_saved_filters(port);
  fdcan_unlink_port(port);
  port->in_use = false;
  return OS_RESULT_OK;
}

/* P0-1: separate IRQ (poll_rx=NULL) and Poll ops tables */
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

static os_result stm32h7_fdcan_probe(const os_device_desc *dev,
                                     const struct stm32h7_fdcan_driver_config *cfg)
{
  stm32h7_fdcan_port *port;
  stm32h7_fdcan_port **pp;
  uint32_t exp_elmt;
  uint32_t elem_words;
  uint32_t computed_words;
  uint32_t start_w;
  uint32_t end_w;
  os_result rc;

  if (dev == NULL || cfg == NULL || cfg->instance == NULL ||
      cfg->rx_ring_buf == NULL || cfg->rx_ring_frames < 2u ||
      cfg->instance_number < 1u ||
      cfg->instance_number > STM32H7_MAX_FDCAN_PORTS)
    {
      return CAN_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return CAN_HW_RES(OS_UNAVAILABLE);
    }

  /* P1-2 Gate 6: untrusted DTB strict instance, enum, timing & RAM validation */
  if (cfg->instance != expected_fdcan_instance(cfg->instance_number))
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

  if (cfg->frame_format != FDCAN_FRAME_CLASSIC &&
      cfg->frame_format != FDCAN_FRAME_FD_NO_BRS &&
      cfg->frame_format != FDCAN_FRAME_FD_BRS)
    {
      return CAN_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (cfg->tx_fifo_queue_mode != FDCAN_TX_FIFO_OPERATION &&
      cfg->tx_fifo_queue_mode != FDCAN_TX_QUEUE_OPERATION)
    {
      return CAN_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (cfg->nominal_prescaler < 1u || cfg->nominal_prescaler > 512u ||
      cfg->nominal_tseg1 < 1u || cfg->nominal_tseg1 > 256u ||
      cfg->nominal_tseg2 < 1u || cfg->nominal_tseg2 > 128u ||
      cfg->nominal_sjw < 1u || cfg->nominal_sjw > 128u)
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

  if (cfg->tdc_offset > 127u || cfg->tdc_filter > 127u)
    {
      return CAN_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (cfg->std_filters > STM32H7_FDCAN_MAX_STD_FILT ||
      cfg->ext_filters > STM32H7_FDCAN_MAX_EXT_FILT ||
      cfg->hw_rx_fifo0_depth == 0u ||
      cfg->hw_rx_fifo0_depth > STM32H7_FDCAN_MAX_RXFIFO0 ||
      cfg->hw_tx_fifo_depth == 0u ||
      cfg->hw_tx_fifo_depth > STM32H7_FDCAN_MAX_TXFIFO)
    {
      return CAN_HW_RES(OS_CONFIG_CONFLICT);
    }

  /* Rule #2 & P1-2: overflow-free Message RAM ceiling (<= 2559W) & overlap check */
  elem_words = map_elmt_words(cfg->max_payload_bytes);
  computed_words = (uint32_t)cfg->std_filters * 1u +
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

  start_w = (uint32_t)cfg->msg_ram_offset;
  end_w = start_w + (uint32_t)cfg->msg_ram_words;

  port = (stm32h7_fdcan_port *)dev->drv_priv;
  if (port->in_use)
    {
      return CAN_HW_RES(OS_ALREADY_EXISTS);
    }

  /* Prune stale/reset nodes and check duplicate instance & RAM overlap */
  pp = &g_fdcan_port_head;
  while (*pp != NULL)
    {
      stm32h7_fdcan_port *other = *pp;
      if (!other->in_use || other == port || other->hw_cfg == NULL)
        {
          *pp = other->next;
          continue;
        }

      if (other->hw_cfg->instance_number == cfg->instance_number)
        {
          return CAN_HW_RES(OS_ALREADY_EXISTS);
        }

      {
        uint32_t other_start = (uint32_t)other->hw_cfg->msg_ram_offset;
        uint32_t other_end = other_start +
                             (uint32_t)other->hw_cfg->msg_ram_words;
        if (start_w < other_end && other_start < end_w)
          {
            return CAN_HW_RES(OS_CONFIG_CONFLICT);
          }
      }

      pp = &other->next;
    }

  if (stm32h7_fdcan_clock_hz() == 0u)
    {
      return CAN_HW_RES(OS_UNAVAILABLE);
    }

  if (port->poll_lock_init)
    {
      nxmutex_destroy(&port->poll_lock);
      port->poll_lock_init = false;
    }
  fdcan_free_saved_filters(port);

  memset(port, 0, sizeof(*port));
  port->backend.ops             = cfg->transport_mode == OS_TRANSPORT_POLL ?
                                  &g_stm32h7_fdcan_ops_poll :
                                  &g_stm32h7_fdcan_ops_irq;
  port->it0_irq_listener.on_irq = fdcan_it0_isr;
  port->dev                     = dev;
  port->hw_cfg                  = cfg;
  port->fam_cfg                 = (const os_can_family_config_t *)dev->family_config;
  port->lock                    = SP_UNLOCKED;
  port->rx_elmt_words           = elem_words;
  port->tx_all_mask             = cfg->hw_tx_fifo_depth >= 32u ?
                                  UINT32_C(0xFFFFFFFF) :
                                  ((UINT32_C(1) << cfg->hw_tx_fifo_depth) - 1u);
  nxmutex_init(&port->poll_lock);
  port->poll_lock_init          = true;

  if (cfg->std_filters > 0u)
    {
      port->saved_std_ram = (uint32_t *)kmm_zalloc(
          (size_t)cfg->std_filters * sizeof(uint32_t));
      if (port->saved_std_ram == NULL)
        {
          nxmutex_destroy(&port->poll_lock);
          memset(port, 0, sizeof(*port));
          return CAN_HW_RES(OS_NO_MEMORY);
        }
    }

  if (cfg->ext_filters > 0u)
    {
      port->saved_ext_ram = (uint32_t *)kmm_zalloc(
          (size_t)cfg->ext_filters * 2u * sizeof(uint32_t));
      if (port->saved_ext_ram == NULL)
        {
          fdcan_free_saved_filters(port);
          nxmutex_destroy(&port->poll_lock);
          memset(port, 0, sizeof(*port));
          return CAN_HW_RES(OS_NO_MEMORY);
        }
    }

  /* P1-1: pin_apply is owned by boot.c (session-parked CAN family) */
  if (cfg->transport_mode == OS_TRANSPORT_IRQ)
    {
      rc = os_device_irq_attach(dev, 0u, &port->it0_irq_listener);
      if (rc.code != OS_OK)
        {
          fdcan_free_saved_filters(port);
          nxmutex_destroy(&port->poll_lock);
          memset(port, 0, sizeof(*port));
          return rc;
        }
      port->irq_attached = true;
    }

  port->family_dev = os_can_backend_register(dev, &port->backend);
  if (port->family_dev == NULL)
    {
      /* P1-1: detach IRQ & destroy mutex on registration failure */
      if (port->irq_attached)
        {
          const struct stm32h7_irq_config *irq_cfg = stm32h7_find_irq_config(dev, 0u);
          if (irq_cfg != NULL)
            {
              stm32h7_irq_detach(irq_cfg->irqn);
            }
        }
      fdcan_free_saved_filters(port);
      nxmutex_destroy(&port->poll_lock);
      memset(port, 0, sizeof(*port));
      return CAN_HW_RES(OS_NO_MEMORY);
    }

  port->in_use = true;
  port->next = g_fdcan_port_head;
  g_fdcan_port_head = port;
  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_fdcan_driver,
                    struct stm32h7_fdcan_driver_config,
                    stm32h7_fdcan_priv_storage,
                    stm32h7_fdcan_probe);
