/* STM32H7 family HAL/LL three-tier (Poll / Irq / Dma) Typed UART driver */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/uart.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#ifdef CONFIG_OS_DMA
#  include <arch/chip/stm32h7_dma.h>
#endif
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_rcc.h>
#include <arch/chip/stm32h7_uart.h>
#include <arch/chip/stm32h7_uart_early.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7_uart_baud.h>
#include <stm32h7xx_ll_usart.h>

#include "stm32h7_bus_irq_map.h"
#ifdef CONFIG_OS_DMA
#  include "stm32h7_dma_stop_latch.h"
#endif
#include "stm32h7_res_helpers.h"

#define STM32H7_RX_IRQ_BATCH       32u
#define STM32H7_RX_IRQ_MAX_BATCHES 4u /* 128 B cap per ISR invocation */
#define STM32H7_UART_BAUD_ERR_DEN  50u /* <= 2% baudrate error */
#define UART_TX_STOP_BIT           UINT8_C(0x01)
#define UART_RES(c)                ((os_result){ (c), OS_DOMAIN_UART, 0u, 0u })

_Static_assert(UART_PRESCALER_DIV1 == 0u && UART_PRESCALER_DIV256 == 11u,
               "stm32h7_uart_baud prescaler codes must match HAL UART_PRESCALER_DIV*");

typedef enum uart_rx_state
{
  UART_RX_IDLE       = 0u,
  UART_RX_IRQ        = 1u,
  UART_RX_DMA        = 2u,
  UART_RX_DMA_FROZEN = 3u
} uart_rx_state;

typedef enum uart_tx_state
{
  UART_TX_IDLE        = 0u,
  UART_TX_IRQ         = 1u,
  UART_TX_DMA_MORE    = 2u, /* Intermediate DMA chunk active */
  UART_TX_DMA_LAST    = 3u, /* Final DMA chunk active */
  UART_TX_DMA_WAIT_TC = 4u, /* Final DMA chunk finished; awaiting UART TC */
  UART_TX_STOPPING    = 5u  /* TX DMA drain in progress */
} uart_tx_state;

typedef struct stm32h7_uart_port
{
  os_uart_backend                          backend;
  os_irq_listener                          irq_listener;
#ifdef CONFIG_OS_DMA
  stm32h7_dma_listener                     rx_dma_listener;
  stm32h7_dma_listener                     tx_dma_listener;
  os_dma_token                             rx_dma_tok;
  os_dma_token                             tx_dma_tok;
  stm32h7_dma_stop_latch_t                 tx_stop_latch;
  uint32_t                                 tx_stop_len;
  uint32_t                                 rx_frozen_idx;
#endif
  const os_device_desc                    *dev;
  const struct stm32h7_uart_driver_config *hw_cfg;
  UART_HandleTypeDef                       hal;
  spinlock_t                               lock;
  uint32_t                                 rx_ring_bytes;
  const uint8_t                           *tx_buf;
  uint32_t                                 tx_len;
  uint32_t                                 tx_sent;
  uart_rx_state                            rx_state;
  uart_tx_state                            tx_state;
  uint8_t                                  data_bits;
  bool                                     has_rx_dma;
  bool                                     has_tx_dma;
  bool                                     configured;
} stm32h7_uart_port;

_Static_assert(sizeof(stm32h7_uart_port) <= sizeof(stm32h7_uart_priv_storage),
               "stm32h7_uart_priv_storage too small");
_Static_assert(_Alignof(stm32h7_uart_port) <= _Alignof(stm32h7_uart_priv_storage),
               "stm32h7_uart_priv_storage alignment insufficient");

static inline os_uart_port *uart_owner(const stm32h7_uart_port *port)
{
  return __atomic_load_n(&port->backend.owner, __ATOMIC_ACQUIRE);
}

static bool has_rx_errors(UART_HandleTypeDef *huart)
{
  return __HAL_UART_GET_FLAG(huart, UART_FLAG_PE) ||
         __HAL_UART_GET_FLAG(huart, UART_FLAG_FE) ||
         __HAL_UART_GET_FLAG(huart, UART_FLAG_NE) ||
         __HAL_UART_GET_FLAG(huart, UART_FLAG_ORE);
}

static void clear_rx_errors(UART_HandleTypeDef *huart)
{
  __HAL_UART_CLEAR_FLAG(huart,
                        UART_CLEAR_PEF | UART_CLEAR_FEF |
                        UART_CLEAR_NEF | UART_CLEAR_OREF);
}

static void disable_rx_irqs(UART_HandleTypeDef *huart)
{
  __HAL_UART_DISABLE_IT(huart, UART_IT_RXFT);
  __HAL_UART_DISABLE_IT(huart, UART_IT_RXNE);
  __HAL_UART_DISABLE_IT(huart, UART_IT_IDLE);
  __HAL_UART_DISABLE_IT(huart, UART_IT_PE);
  __HAL_UART_DISABLE_IT(huart, UART_IT_ERR);
}

static void disable_tx_irqs(UART_HandleTypeDef *huart)
{
  __HAL_UART_DISABLE_IT(huart, UART_IT_TXFT);
  __HAL_UART_DISABLE_IT(huart, UART_IT_TXE);
  __HAL_UART_DISABLE_IT(huart, UART_IT_TC);
}

static bool uart_poll_check_stop(os_deadline deadline,
                                 const volatile bool *abort_flag,
                                 os_result *out_rc)
{
  if (abort_flag != NULL && *abort_flag)
    {
      *out_rc = UART_RES(OS_CANCELLED);
      return true;
    }

  if (os_typed_deadline_expired(deadline))
    {
      *out_rc = UART_RES(OS_TIMEOUT);
      return true;
    }

  return false;
}

static HAL_StatusTypeDef wait_uart_te_re_ack(UART_HandleTypeDef *huart)
{
  uint32_t start = HAL_GetTick();
  bool need_te = (huart->Init.Mode & UART_MODE_TX) != 0u;
  bool need_re = (huart->Init.Mode & UART_MODE_RX) != 0u;

  while ((need_te && !LL_USART_IsActiveFlag_TEACK(huart->Instance)) ||
         (need_re && !LL_USART_IsActiveFlag_REACK(huart->Instance)))
    {
      if ((HAL_GetTick() - start) > 20u)
        {
          return HAL_TIMEOUT;
        }
    }

  return HAL_OK;
}

#ifdef CONFIG_OS_DMA
static uint32_t uart_ndtr_to_write_index(uint32_t ndtr, uint32_t ring_bytes)
{
  if (ring_bytes == 0u || ndtr == 0u || ndtr > ring_bytes)
    {
      return 0u;
    }

  return (ring_bytes - ndtr) % ring_bytes;
}

static void on_rx_dma_event(stm32h7_dma_listener *dma_self, uint32_t events)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(dma_self, stm32h7_uart_port, rx_dma_listener);
  os_uart_port *owner;
  uint32_t rx_flags = 0u;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (stm32h7_dma_is_event_stale(&port->rx_dma_tok))
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  if (port->rx_state != UART_RX_DMA)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  owner = uart_owner(port);
  if ((events & STM32H7_DMA_EV_ERROR) != 0u)
    {
      uint32_t ndtr = stm32h7_dma_get_ndtr(&port->rx_dma_tok);

      LL_USART_DisableDMAReq_RX(port->hal.Instance);
      disable_rx_irqs(&port->hal);
      clear_rx_errors(&port->hal);
      __HAL_UART_CLEAR_IDLEFLAG(&port->hal);
      port->rx_frozen_idx =
          uart_ndtr_to_write_index(ndtr, port->rx_ring_bytes);
      port->rx_state = UART_RX_DMA_FROZEN;
      rx_flags |= OS_UART_RX_ERROR | OS_UART_RX_DROPPED;
    }

  spin_unlock_irqrestore(&port->lock, flags);

  if (owner != NULL)
    {
      os_uart_backend_rx_event(owner, rx_flags);
    }
}

static void on_tx_dma_event(stm32h7_dma_listener *dma_self, uint32_t events)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(dma_self, stm32h7_uart_port, tx_dma_listener);
  os_uart_port *owner = NULL;
  bool done_notify = false;
  bool err_notify = false;
  uint32_t err_sent = 0u;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (stm32h7_dma_is_event_stale(&port->tx_dma_tok))
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  if ((events & (STM32H7_DMA_EV_ERROR | STM32H7_DMA_EV_TC)) == 0u)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  if (port->tx_state == UART_TX_STOPPING)
    {
      if (stm32h7_dma_stop_latch_complete_bit(&port->tx_stop_latch,
                                              UART_TX_STOP_BIT))
        {
          bool notify = port->tx_stop_latch.notify;
          uint32_t stop_len = port->tx_stop_len;
          uint32_t rem = stm32h7_dma_get_ndtr(&port->tx_dma_tok);

          err_sent = (stm32h7_dma_is_faulted(&port->tx_dma_tok) ||
                      rem > stop_len) ? 0u : (stop_len - rem);
          __HAL_UART_CLEAR_FLAG(&port->hal, UART_CLEAR_TCF);
          port->tx_state = UART_TX_IDLE;
          owner = uart_owner(port);
          err_notify = notify;
        }

      spin_unlock_irqrestore(&port->lock, flags);
      if (err_notify && owner != NULL)
        {
          os_uart_backend_tx_error(owner, err_sent);
        }
      return;
    }

  if (port->tx_state != UART_TX_DMA_MORE &&
      port->tx_state != UART_TX_DMA_LAST)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  LL_USART_DisableDMAReq_TX(port->hal.Instance);

  if ((events & STM32H7_DMA_EV_ERROR) != 0u)
    {
      os_dma_token tx_snap = port->tx_dma_tok;
      uint32_t stop_len = port->tx_len;

      disable_tx_irqs(&port->hal);
      port->tx_stop_len = stop_len;
      stm32h7_dma_stop_latch_begin(&port->tx_stop_latch, true);
      port->tx_state = UART_TX_STOPPING;
      spin_unlock_irqrestore(&port->lock, flags);

      err_sent = stm32h7_dma_stop_sync(&tx_snap, stop_len);

      flags = spin_lock_irqsave(&port->lock);
      if (port->tx_state == UART_TX_STOPPING)
        {
          if (stm32h7_dma_is_drain_pending(&tx_snap))
            {
              stm32h7_dma_stop_latch_arm(&port->tx_stop_latch,
                                         UART_TX_STOP_BIT);
            }
          else
            {
              bool notify = port->tx_stop_latch.notify;

              if (stm32h7_dma_is_faulted(&tx_snap))
                {
                  err_sent = 0u;
                }
              __HAL_UART_CLEAR_FLAG(&port->hal, UART_CLEAR_TCF);
              port->tx_state = UART_TX_IDLE;
              owner = uart_owner(port);
              err_notify = notify;
            }
        }
      spin_unlock_irqrestore(&port->lock, flags);

      if (err_notify && owner != NULL)
        {
          os_uart_backend_tx_error(owner, err_sent);
        }
      return;
    }

  owner = uart_owner(port);
  if (port->tx_state == UART_TX_DMA_MORE)
    {
      /* Intermediate chunk: notify family runtime immediately for next chunk */
      port->tx_state = UART_TX_IDLE;
      done_notify = true;
    }
  else if (__HAL_UART_GET_FLAG(&port->hal, UART_FLAG_TC))
    {
      __HAL_UART_CLEAR_FLAG(&port->hal, UART_CLEAR_TCF);
      port->tx_state = UART_TX_IDLE;
      done_notify = true;
    }
  else
    {
      port->tx_state = UART_TX_DMA_WAIT_TC;
      __HAL_UART_ENABLE_IT(&port->hal, UART_IT_TC);
    }

  spin_unlock_irqrestore(&port->lock, flags);

  if (done_notify && owner != NULL)
    {
      os_uart_backend_tx_done(owner);
    }
}
#endif /* CONFIG_OS_DMA */

typedef struct uart_rx_irq_batch
{
  uint8_t  data[STM32H7_RX_IRQ_BATCH];
  uint32_t pushed;
  uint32_t flags;
  bool     notify_dma;
  bool     notify_cpu;
  bool     was_dma;
} uart_rx_irq_batch;

static void uart_irq_handle_rx_locked(stm32h7_uart_port *port,
                                      uart_rx_irq_batch *batch)
{
  UART_HandleTypeDef *huart = &port->hal;

  if (port->rx_state == UART_RX_DMA)
    {
      batch->was_dma = true;
      if (has_rx_errors(huart))
        {
          clear_rx_errors(huart);
          batch->flags |= OS_UART_RX_ERROR;
          batch->notify_dma = true;
        }
      if (__HAL_UART_GET_IT_SOURCE(huart, UART_IT_IDLE) != RESET &&
          __HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE))
        {
          __HAL_UART_CLEAR_IDLEFLAG(huart);
          batch->flags |= OS_UART_RX_IDLE_END;
          batch->notify_dma = true;
        }
      return;
    }

  if (port->rx_state != UART_RX_IRQ)
    {
      return;
    }

  while (batch->pushed < STM32H7_RX_IRQ_BATCH)
    {
      bool err = has_rx_errors(huart);
      bool has_byte =
          LL_USART_IsActiveFlag_RXNE_RXFNE(huart->Instance) != 0u;
      if (!err && !has_byte)
        {
          break;
        }
      if (err)
        {
          clear_rx_errors(huart);
          batch->flags |= OS_UART_RX_ERROR;
          batch->notify_cpu = true;
        }
      if (has_byte)
        {
          uint8_t b = LL_USART_ReceiveData8(huart->Instance);
          if (port->data_bits == 7u)
            {
              b &= 0x7Fu;
            }
          batch->data[batch->pushed++] = b;
          batch->notify_cpu = true;
        }
    }

  if (__HAL_UART_GET_IT_SOURCE(huart, UART_IT_IDLE) != RESET &&
      __HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE) &&
      !LL_USART_IsActiveFlag_RXNE_RXFNE(huart->Instance))
    {
      __HAL_UART_CLEAR_IDLEFLAG(huart);
      batch->flags |= OS_UART_RX_IDLE_END;
      batch->notify_cpu = true;
    }
}

static bool uart_irq_handle_tx_locked(stm32h7_uart_port *port)
{
  UART_HandleTypeDef *huart = &port->hal;

  if (port->tx_state == UART_TX_IRQ && port->tx_sent < port->tx_len)
    {
      bool tx_ready = port->hw_cfg->enable_fifo ?
        (__HAL_UART_GET_IT_SOURCE(huart, UART_IT_TXFT) != RESET &&
         __HAL_UART_GET_FLAG(huart, UART_FLAG_TXFT)) :
        (__HAL_UART_GET_IT_SOURCE(huart, UART_IT_TXE) != RESET &&
         __HAL_UART_GET_FLAG(huart, UART_FLAG_TXE));

      if (tx_ready)
        {
          while (port->tx_sent < port->tx_len &&
                 LL_USART_IsActiveFlag_TXE_TXFNF(huart->Instance))
            {
              LL_USART_TransmitData8(huart->Instance,
                                     port->tx_buf[port->tx_sent++]);
            }

          if (port->tx_sent >= port->tx_len)
            {
              __HAL_UART_DISABLE_IT(huart, UART_IT_TXFT);
              __HAL_UART_DISABLE_IT(huart, UART_IT_TXE);
              __HAL_UART_ENABLE_IT(huart, UART_IT_TC);
            }
        }
    }

  if ((port->tx_state == UART_TX_IRQ ||
       port->tx_state == UART_TX_DMA_WAIT_TC) &&
      __HAL_UART_GET_IT_SOURCE(huart, UART_IT_TC) != RESET &&
      __HAL_UART_GET_FLAG(huart, UART_FLAG_TC))
    {
      __HAL_UART_DISABLE_IT(huart, UART_IT_TC);
      __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_TCF);
      port->tx_state = UART_TX_IDLE;
      return true;
    }

  return false;
}

static void on_uart_irq(os_irq_listener *irq_self)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(irq_self, stm32h7_uart_port, irq_listener);
  os_uart_port *family_port = NULL;
  bool notify_tx_done = false;
  uint32_t round;

  if (port->hal.Instance == NULL)
    {
      return;
    }

  /* Cap CPU RX draining to 4 x 32 B = 128 B per ISR to bound single-ISR
   * latency and equal-priority starvation. Note: on ARMv7-M NVIC, level-
   * triggered RXNE/RXFT still tail-chains before lower-priority IRQs until
   * drained or masked.
   */
  for (round = 0u; round < STM32H7_RX_IRQ_MAX_BATCHES; round++)
    {
      uart_rx_irq_batch batch;
      irqstate_t flags;

      batch.pushed     = 0u;
      batch.flags      = 0u;
      batch.notify_dma = false;
      batch.notify_cpu = false;
      batch.was_dma    = false;

      flags = spin_lock_irqsave(&port->lock);
      family_port = uart_owner(port);
      uart_irq_handle_rx_locked(port, &batch);
      if (uart_irq_handle_tx_locked(port))
        {
          notify_tx_done = true;
        }
      spin_unlock_irqrestore(&port->lock, flags);

      if (family_port != NULL)
        {
          if (batch.notify_dma)
            {
              os_uart_backend_rx_event(family_port, batch.flags);
            }
          else if (batch.notify_cpu)
            {
              os_uart_backend_rx_push(family_port, batch.data,
                                      batch.pushed, batch.flags);
            }
        }

      if (batch.pushed < STM32H7_RX_IRQ_BATCH || batch.was_dma)
        {
          break;
        }
    }

  if (notify_tx_done && family_port != NULL)
    {
      os_uart_backend_tx_done(family_port);
    }
}

static void uart_get_rcc_bus(const stm32h7_uart_port *port,
                             uint8_t *out_bus_group,
                             uint32_t *out_bus_periph)
{
  const struct stm32h7_rcc_config *rcfg;

  *out_bus_group  = 0u;
  *out_bus_periph = 0u;

  if (port == NULL)
    {
      return;
    }

  rcfg = stm32h7_find_rcc_config(port->dev);
  if (rcfg != NULL)
    {
      *out_bus_group  = (uint8_t)rcfg->bus_group;
      *out_bus_periph = rcfg->ll_bus_periph;
    }
}

static os_result uart_solve_line_params(const stm32h7_uart_port *port,
                                        const os_uart_line *line,
                                        uint32_t *out_presc,
                                        uint32_t *out_real_baud,
                                        uint32_t *out_word_len)
{
  bool is_lpuart = IS_LPUART_INSTANCE(port->hw_cfg->instance);
  uint64_t ker_hz64 = 0u;

  if ((line->data_bits != 7u && line->data_bits != 8u) ||
      line->parity > OS_UART_PARITY_ODD ||
      (line->stop_half_bits != 2u &&
       line->stop_half_bits != 3u &&
       line->stop_half_bits != 4u))
    {
      return UART_RES(OS_UNSUPPORTED);
    }

  if (is_lpuart && line->stop_half_bits == 3u)
    {
      return UART_RES(OS_UNSUPPORTED);
    }

  if (os_device_clock_rate_hz(port->dev, 0u, &ker_hz64).code != OS_OK ||
      ker_hz64 == 0u || ker_hz64 > UINT32_MAX)
    {
      return UART_RES(OS_UNSUPPORTED);
    }

  if (!stm32h7_uart_solve_baud((uint32_t)ker_hz64, line->baudrate, is_lpuart,
                               STM32H7_UART_BAUD_ERR_DEN,
                               out_presc, out_real_baud))
    {
      return UART_RES(OS_UNSUPPORTED);
    }

  if (line->parity == OS_UART_PARITY_NONE)
    {
      *out_word_len = line->data_bits == 7u ? UART_WORDLENGTH_7B :
                                              UART_WORDLENGTH_8B;
    }
  else
    {
      *out_word_len = line->data_bits == 7u ? UART_WORDLENGTH_8B :
                                              UART_WORDLENGTH_9B;
    }

  return OS_RESULT_OK;
}

static HAL_StatusTypeDef uart_apply_hal_config(stm32h7_uart_port *port)
{
  HAL_StatusTypeDef hal_rc = HAL_UART_Init(&port->hal);

  if (hal_rc != HAL_OK)
    {
      return hal_rc;
    }

  if (port->hw_cfg->enable_fifo)
    {
      hal_rc = HAL_UARTEx_SetTxFifoThreshold(&port->hal,
                                             UART_TXFIFO_THRESHOLD_7_8);
      if (hal_rc == HAL_OK)
        {
          hal_rc = HAL_UARTEx_SetRxFifoThreshold(&port->hal,
                                                 UART_RXFIFO_THRESHOLD_3_4);
        }
      if (hal_rc == HAL_OK)
        {
          hal_rc = HAL_UARTEx_EnableFifoMode(&port->hal);
        }
    }
  else
    {
      hal_rc = HAL_UARTEx_DisableFifoMode(&port->hal);
    }

  if (hal_rc == HAL_OK)
    {
      hal_rc = wait_uart_te_re_ack(&port->hal);
    }

  if (hal_rc != HAL_OK)
    {
      (void)HAL_UART_DeInit(&port->hal);
    }

  return hal_rc;
}

static os_result uart_configure(os_uart_backend *hw,
                                const os_uart_line *line,
                                os_uart_line *actual)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(hw, stm32h7_uart_port, backend);
  const os_uart_family_config_t *fam_cfg =
      (port->dev != NULL) ?
      (const os_uart_family_config_t *)(uintptr_t)port->dev->family_config :
      NULL;
  uint32_t clock_prescaler = UART_PRESCALER_DIV1;
  uint32_t real_baud = 0u;
  uint32_t word_len = UART_WORDLENGTH_8B;
  uint8_t bus_group = 0u;
  uint32_t bus_periph = 0u;
  os_result rc;
  irqstate_t flags;

  if (line == NULL || actual == NULL)
    {
      return UART_RES(OS_INVALID_ARGUMENT);
    }

  rc = uart_solve_line_params(port, line, &clock_prescaler,
                              &real_baud, &word_len);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  flags = spin_lock_irqsave(&port->lock);
  if (port->tx_state != UART_TX_IDLE || port->rx_state != UART_RX_IDLE)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return UART_RES(OS_BUSY);
    }

#ifdef CONFIG_OS_DMA
  {
    os_status_code dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok,
                                                    &port->tx_dma_tok);
    if (dma_st != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return UART_RES(dma_st);
      }
  }
#endif

  port->configured = false;
  memset(&port->hal.Init, 0, sizeof(port->hal.Init));
  memset(&port->hal.AdvancedInit, 0, sizeof(port->hal.AdvancedInit));
  port->hal.Instance            = port->hw_cfg->instance;
  port->hal.Init.BaudRate       = line->baudrate;
  port->hal.Init.WordLength     = word_len;
  port->hal.Init.StopBits       = line->stop_half_bits == 2u ? UART_STOPBITS_1 :
                                  line->stop_half_bits == 3u ? UART_STOPBITS_1_5 :
                                                               UART_STOPBITS_2;
  port->hal.Init.Parity         = line->parity == OS_UART_PARITY_NONE ?
                                  UART_PARITY_NONE :
                                  line->parity == OS_UART_PARITY_EVEN ?
                                  UART_PARITY_EVEN : UART_PARITY_ODD;
  port->hal.Init.Mode           =
      (fam_cfg != NULL && fam_cfg->rx_mode == OS_UART_RX_DISABLED) ?
      UART_MODE_TX : UART_MODE_TX_RX;
  port->hal.Init.HwFlowCtl      = UART_HWCONTROL_NONE;
  port->hal.Init.OverSampling   = UART_OVERSAMPLING_16;
  port->hal.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  port->hal.Init.ClockPrescaler = clock_prescaler;
  spin_unlock_irqrestore(&port->lock, flags);

  stm32h7_early_uart_release((uintptr_t)port->hw_cfg->instance);

  if (uart_apply_hal_config(port) != HAL_OK)
    {
      stm32h7_early_uart_notify_driver_active(
          (uintptr_t)port->hw_cfg->instance, 0u, 0u, 0u, false, false);
      return UART_RES(OS_IO_ERROR);
    }

  flags = spin_lock_irqsave(&port->lock);
  port->data_bits = line->data_bits;
  port->configured = true;
  *actual = *line;
  actual->baudrate = real_baud;
  spin_unlock_irqrestore(&port->lock, flags);

  uart_get_rcc_bus(port, &bus_group, &bus_periph);
  stm32h7_early_uart_notify_driver_active(
      (uintptr_t)port->hw_cfg->instance,
      real_baud,
      bus_group,
      bus_periph,
      port->dev != NULL && os_platform_chosen_console() == port->dev,
      true);
  return OS_RESULT_OK;
}

static os_result uart_rx_poll(os_uart_backend *hw,
                              uint8_t *buf,
                              uint32_t cap,
                              os_deadline deadline,
                              const volatile bool *abort_flag,
                              os_uart_rx_info *out)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(hw, stm32h7_uart_port, backend);
  USART_TypeDef *inst;
  uint8_t data_bits;
  uint32_t read_count = 0u;
  uint32_t rx_flags = 0u;
  os_result stop_rc = OS_RESULT_OK;
  irqstate_t flags;

  if (out != NULL)
    {
      memset(out, 0, sizeof(*out));
    }

  if (buf == NULL || cap == 0u || out == NULL)
    {
      return UART_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&port->lock);
  if (!port->configured || port->hal.Instance == NULL)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return UART_RES(OS_INVALID_CONTEXT);
    }

#ifdef CONFIG_OS_DMA
  {
    os_status_code dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok,
                                                    &port->tx_dma_tok);
    if (dma_st != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return UART_RES(dma_st);
      }
  }
#endif

  inst = port->hal.Instance;
  data_bits = port->data_bits;
  spin_unlock_irqrestore(&port->lock, flags);

  if ((!LL_USART_IsActiveFlag_RXNE_RXFNE(inst) ||
       LL_USART_IsActiveFlag_BUSY(inst)) &&
      LL_USART_IsActiveFlag_IDLE(inst))
    {
      LL_USART_ClearFlag_IDLE(inst);
    }

  while (read_count < cap)
    {
      if (has_rx_errors(&port->hal))
        {
          clear_rx_errors(&port->hal);
          rx_flags |= OS_UART_RX_ERROR;
        }

      if (LL_USART_IsActiveFlag_RXNE_RXFNE(inst))
        {
          uint8_t b = LL_USART_ReceiveData8(inst);
          if (data_bits == 7u)
            {
              b &= 0x7Fu;
            }
          buf[read_count++] = b;
          continue;
        }

      if (LL_USART_IsActiveFlag_BUSY(inst))
        {
          if (LL_USART_IsActiveFlag_IDLE(inst))
            {
              LL_USART_ClearFlag_IDLE(inst);
            }
        }
      else if (read_count > 0u && LL_USART_IsActiveFlag_IDLE(inst))
        {
          LL_USART_ClearFlag_IDLE(inst);
          if (!LL_USART_IsActiveFlag_RXNE_RXFNE(inst))
            {
              rx_flags |= OS_UART_RX_IDLE_END;
              break;
            }
          continue;
        }

      if (uart_poll_check_stop(deadline, abort_flag, &stop_rc))
        {
          if (stop_rc.code == OS_TIMEOUT && read_count > 0u)
            {
              break;
            }
          out->bytes_read = read_count;
          out->flags = rx_flags;
          return stop_rc;
        }
    }

  out->bytes_read = read_count;
  out->flags = rx_flags;
  return OS_RESULT_OK;
}

static os_result uart_rx_start_irq(os_uart_backend *hw)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(hw, stm32h7_uart_port, backend);
  irqstate_t flags = spin_lock_irqsave(&port->lock);

  if (!port->configured || port->rx_state != UART_RX_IDLE)
    {
      bool was_cfg = port->configured;
      spin_unlock_irqrestore(&port->lock, flags);
      return UART_RES(was_cfg ? OS_BUSY : OS_INVALID_CONTEXT);
    }

#ifdef CONFIG_OS_DMA
  {
    os_status_code dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok,
                                                    &port->tx_dma_tok);
    if (dma_st != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return UART_RES(dma_st);
      }
  }
#endif

  clear_rx_errors(&port->hal);
  __HAL_UART_CLEAR_IDLEFLAG(&port->hal);
  port->rx_ring_bytes = 0u;
  port->rx_state = UART_RX_IRQ;

  __HAL_UART_ENABLE_IT(&port->hal,
                       port->hw_cfg->enable_fifo ? UART_IT_RXFT : UART_IT_RXNE);
  __HAL_UART_ENABLE_IT(&port->hal, UART_IT_IDLE);
  if (port->hal.Init.Parity != UART_PARITY_NONE)
    {
      __HAL_UART_ENABLE_IT(&port->hal, UART_IT_PE);
    }
  __HAL_UART_ENABLE_IT(&port->hal, UART_IT_ERR);

  spin_unlock_irqrestore(&port->lock, flags);
  return OS_RESULT_OK;
}

#ifdef CONFIG_OS_DMA
static os_result uart_rx_start_dma(os_uart_backend *hw,
                                   uintptr_t aligned_ring_addr,
                                   uint32_t ring_bytes)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(hw, stm32h7_uart_port, backend);
  os_dma_token rx_tok;
  os_result tok_rc = OS_RESULT_OK;
  uintptr_t rdr;
  irqstate_t flags;
  os_result rc;

  if (aligned_ring_addr == 0u || ring_bytes == 0u || ring_bytes > UINT16_MAX)
    {
      return UART_RES(OS_INVALID_ARGUMENT);
    }

  memset(&rx_tok, 0, sizeof(rx_tok));
  if (port->has_rx_dma)
    {
      tok_rc = os_device_dma_token(port->dev, 0u, &rx_tok);
    }

  flags = spin_lock_irqsave(&port->lock);
  if (!port->configured || port->rx_state != UART_RX_IDLE)
    {
      bool was_cfg = port->configured;
      spin_unlock_irqrestore(&port->lock, flags);
      return UART_RES(was_cfg ? OS_BUSY : OS_INVALID_CONTEXT);
    }

  if (!port->has_rx_dma)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return UART_RES(OS_UNSUPPORTED);
    }

  {
    os_status_code dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok,
                                                    &port->tx_dma_tok);
    if (dma_st != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return UART_RES(dma_st);
      }
  }

  if (tok_rc.code != OS_OK)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return tok_rc;
    }

  port->rx_dma_tok = rx_tok;
  {
    os_status_code dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok,
                                                    &port->tx_dma_tok);
    if (dma_st != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return UART_RES(dma_st);
      }
  }

  clear_rx_errors(&port->hal);
  __HAL_UART_CLEAR_IDLEFLAG(&port->hal);
  rdr = LL_USART_DMA_GetRegAddr(port->hal.Instance,
                                LL_USART_DMA_REG_DATA_RECEIVE);
  rc = stm32h7_dma_start_circular_rx(&port->rx_dma_tok, rdr,
                                     aligned_ring_addr, ring_bytes,
                                     &port->rx_dma_listener);
  if (rc.code != OS_OK)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return rc;
    }

  port->rx_ring_bytes = ring_bytes;
  port->rx_frozen_idx = 0u;
  port->rx_state = UART_RX_DMA;
  __HAL_UART_ENABLE_IT(&port->hal, UART_IT_IDLE);
  if (port->hal.Init.Parity != UART_PARITY_NONE)
    {
      __HAL_UART_ENABLE_IT(&port->hal, UART_IT_PE);
    }
  __HAL_UART_ENABLE_IT(&port->hal, UART_IT_ERR);
  LL_USART_EnableDMAReq_RX(port->hal.Instance);
  spin_unlock_irqrestore(&port->lock, flags);
  return OS_RESULT_OK;
}

static uint32_t uart_rx_write_index(os_uart_backend *hw)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(hw, stm32h7_uart_port, backend);
  uint32_t ring_bytes;
  uint32_t ndtr;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (port->rx_state == UART_RX_DMA_FROZEN)
    {
      uint32_t frozen = port->rx_frozen_idx;
      spin_unlock_irqrestore(&port->lock, flags);
      return frozen;
    }

  if (port->rx_state != UART_RX_DMA || port->rx_ring_bytes == 0u)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return 0u;
    }

  ring_bytes = port->rx_ring_bytes;
  ndtr = stm32h7_dma_get_ndtr(&port->rx_dma_tok);
  spin_unlock_irqrestore(&port->lock, flags);

  return uart_ndtr_to_write_index(ndtr, ring_bytes);
}
#endif /* CONFIG_OS_DMA */

static os_result uart_rx_stop(os_uart_backend *hw)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(hw, stm32h7_uart_port, backend);
#ifdef CONFIG_OS_DMA
  os_dma_token rx_snap;
  os_status_code dma_st;
#endif
  uart_rx_state prev_state;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  prev_state = port->rx_state;
#ifdef CONFIG_OS_DMA
  rx_snap = port->rx_dma_tok;
#endif

  if (prev_state == UART_RX_IRQ)
    {
      disable_rx_irqs(&port->hal);
      LL_USART_DisableDMAReq_RX(port->hal.Instance);
      port->rx_ring_bytes = 0u;
#ifdef CONFIG_OS_DMA
      port->rx_frozen_idx = 0u;
#endif
      port->rx_state = UART_RX_IDLE;
      spin_unlock_irqrestore(&port->lock, flags);
#ifdef CONFIG_OS_DMA
      dma_st = stm32h7_dma_pair_status(&rx_snap, NULL);
      return (dma_st != OS_OK) ? UART_RES(dma_st) : OS_RESULT_OK;
#else
      return OS_RESULT_OK;
#endif
    }

#ifdef CONFIG_OS_DMA
  if (prev_state == UART_RX_DMA || prev_state == UART_RX_DMA_FROZEN)
    {
      disable_rx_irqs(&port->hal);
      LL_USART_DisableDMAReq_RX(port->hal.Instance);
      if (prev_state == UART_RX_DMA)
        {
          uint32_t ndtr = stm32h7_dma_get_ndtr(&port->rx_dma_tok);
          port->rx_frozen_idx =
              uart_ndtr_to_write_index(ndtr, port->rx_ring_bytes);
        }
      port->rx_state = UART_RX_DMA_FROZEN;
      spin_unlock_irqrestore(&port->lock, flags);

      (void)stm32h7_dma_stop_sync(&rx_snap, 0u);

      flags = spin_lock_irqsave(&port->lock);
      dma_st = stm32h7_dma_pair_status(&rx_snap, NULL);
      if (dma_st == OS_OK && port->rx_state == UART_RX_DMA_FROZEN)
        {
          port->rx_state      = UART_RX_IDLE;
          port->rx_ring_bytes = 0u;
          port->rx_frozen_idx = 0u;
        }
      spin_unlock_irqrestore(&port->lock, flags);
      return (dma_st != OS_OK) ? UART_RES(dma_st) : OS_RESULT_OK;
    }
#endif

  spin_unlock_irqrestore(&port->lock, flags);
#ifdef CONFIG_OS_DMA
  if (rx_snap.provider != NULL && stm32h7_dma_is_drain_pending(&rx_snap))
    {
      (void)stm32h7_dma_stop_sync(&rx_snap, 0u);
    }

  dma_st = stm32h7_dma_pair_status(&rx_snap, NULL);
  return (dma_st != OS_OK) ? UART_RES(dma_st) : OS_RESULT_OK;
#else
  return OS_RESULT_OK;
#endif
}

static os_result uart_tx_poll(os_uart_backend *hw,
                              const uint8_t *buf,
                              uint32_t len,
                              os_deadline deadline,
                              const volatile bool *abort_flag,
                              uint32_t *out_sent)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(hw, stm32h7_uart_port, backend);
  USART_TypeDef *inst;
  os_result stop_rc = OS_RESULT_OK;
  irqstate_t flags;
  uint32_t i;

  if (out_sent != NULL)
    {
      *out_sent = 0u;
    }

  if (out_sent == NULL || (len > 0u && buf == NULL))
    {
      return UART_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&port->lock);
  if (!port->configured || port->hal.Instance == NULL)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return UART_RES(OS_INVALID_CONTEXT);
    }

#ifdef CONFIG_OS_DMA
  {
    os_status_code dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok,
                                                    &port->tx_dma_tok);
    if (dma_st != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return UART_RES(dma_st);
      }
  }
#endif

  inst = port->hal.Instance;
  spin_unlock_irqrestore(&port->lock, flags);

  if (len == 0u)
    {
      return OS_RESULT_OK;
    }

  LL_USART_ClearFlag_TC(inst);

  /* Do NOT flush TX FIFO on timeout/cancel: bytes already
   * written to TDR/TXFIFO are accounted in *out_sent and allowed to finish
   * shifting out instead of being silently discarded mid-FIFO.
   */
  for (i = 0u; i < len; i++)
    {
      while (!LL_USART_IsActiveFlag_TXE_TXFNF(inst))
        {
          if (uart_poll_check_stop(deadline, abort_flag, &stop_rc))
            {
              *out_sent = i;
              return stop_rc;
            }
        }
      LL_USART_TransmitData8(inst, buf[i]);
    }

  while (!LL_USART_IsActiveFlag_TC(inst))
    {
      if (uart_poll_check_stop(deadline, abort_flag, &stop_rc))
        {
          *out_sent = len;
          return stop_rc;
        }
    }

  *out_sent = len;
  return OS_RESULT_OK;
}

static os_result uart_tx_irq(os_uart_backend *hw,
                             const uint8_t *buf,
                             uint32_t len)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(hw, stm32h7_uart_port, backend);
  irqstate_t flags;

  if (buf == NULL || len == 0u)
    {
      return UART_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&port->lock);
  if (!port->configured || port->tx_state != UART_TX_IDLE)
    {
      bool was_cfg = port->configured;
      spin_unlock_irqrestore(&port->lock, flags);
      return UART_RES(was_cfg ? OS_BUSY : OS_INVALID_CONTEXT);
    }

#ifdef CONFIG_OS_DMA
  {
    os_status_code dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok,
                                                    &port->tx_dma_tok);
    if (dma_st != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return UART_RES(dma_st);
      }
  }
#endif

  port->tx_buf = buf;
  port->tx_len = len;
  port->tx_sent = 0u;
  port->tx_state = UART_TX_IRQ;
  __HAL_UART_CLEAR_FLAG(&port->hal, UART_CLEAR_TCF);

  while (port->tx_sent < port->tx_len &&
         LL_USART_IsActiveFlag_TXE_TXFNF(port->hal.Instance))
    {
      LL_USART_TransmitData8(port->hal.Instance,
                             port->tx_buf[port->tx_sent++]);
    }

  if (port->tx_sent >= port->tx_len)
    {
      __HAL_UART_ENABLE_IT(&port->hal, UART_IT_TC);
    }
  else
    {
      __HAL_UART_ENABLE_IT(&port->hal,
                           port->hw_cfg->enable_fifo ? UART_IT_TXFT : UART_IT_TXE);
    }
  spin_unlock_irqrestore(&port->lock, flags);
  return OS_RESULT_OK;
}

#ifdef CONFIG_OS_DMA
static os_result uart_tx_dma(os_uart_backend *hw,
                             uintptr_t safe_dma_addr,
                             uint32_t len,
                             bool is_last_chunk)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(hw, stm32h7_uart_port, backend);
  os_dma_token tx_tok;
  os_result tok_rc = OS_RESULT_OK;
  uintptr_t tdr;
  irqstate_t flags;
  os_result rc;

  if (safe_dma_addr == 0u || len == 0u || len > UINT16_MAX)
    {
      return UART_RES(OS_INVALID_ARGUMENT);
    }

  memset(&tx_tok, 0, sizeof(tx_tok));
  if (port->has_tx_dma)
    {
      uint32_t tx_dma_idx = port->has_rx_dma ? 1u : 0u;
      tok_rc = os_device_dma_token(port->dev, tx_dma_idx, &tx_tok);
    }

  flags = spin_lock_irqsave(&port->lock);
  if (!port->configured || port->tx_state != UART_TX_IDLE)
    {
      bool was_cfg = port->configured;
      spin_unlock_irqrestore(&port->lock, flags);
      return UART_RES(was_cfg ? OS_BUSY : OS_INVALID_CONTEXT);
    }

  if (!port->has_tx_dma)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return UART_RES(OS_UNSUPPORTED);
    }

  {
    os_status_code dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok,
                                                    &port->tx_dma_tok);
    if (dma_st != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return UART_RES(dma_st);
      }
  }

  if (tok_rc.code != OS_OK)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return tok_rc;
    }

  port->tx_dma_tok = tx_tok;
  {
    os_status_code dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok,
                                                    &port->tx_dma_tok);
    if (dma_st != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return UART_RES(dma_st);
      }
  }

  port->tx_buf = NULL;
  port->tx_len = len;
  port->tx_sent = 0u;
  __HAL_UART_CLEAR_FLAG(&port->hal, UART_CLEAR_TCF);

  tdr = LL_USART_DMA_GetRegAddr(port->hal.Instance,
                                LL_USART_DMA_REG_DATA_TRANSMIT);
  rc = stm32h7_dma_start_oneshot(&port->tx_dma_tok, true, true,
                                 tdr, safe_dma_addr, len,
                                 &port->tx_dma_listener);
  if (rc.code != OS_OK)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return rc;
    }

  port->tx_state = is_last_chunk ? UART_TX_DMA_LAST : UART_TX_DMA_MORE;
  LL_USART_EnableDMAReq_TX(port->hal.Instance);
  spin_unlock_irqrestore(&port->lock, flags);
  return OS_RESULT_OK;
}
#endif /* CONFIG_OS_DMA */

static uint32_t uart_tx_abort(os_uart_backend *hw)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(hw, stm32h7_uart_port, backend);
  uart_tx_state prev_state;
  uint32_t partial = 0u;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  prev_state = port->tx_state;
  if (prev_state == UART_TX_IDLE)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return 0u;
    }

  if (prev_state == UART_TX_IRQ || prev_state == UART_TX_DMA_WAIT_TC)
    {
      disable_tx_irqs(&port->hal);
      LL_USART_DisableDMAReq_TX(port->hal.Instance);
      partial = (prev_state == UART_TX_DMA_WAIT_TC) ? port->tx_len :
                                                      port->tx_sent;
      __HAL_UART_CLEAR_FLAG(&port->hal, UART_CLEAR_TCF);
      port->tx_state = UART_TX_IDLE;
      spin_unlock_irqrestore(&port->lock, flags);
      return partial;
    }

#ifdef CONFIG_OS_DMA
  if (prev_state == UART_TX_DMA_MORE || prev_state == UART_TX_DMA_LAST)
    {
      os_dma_token tx_snap = port->tx_dma_tok;
      uint32_t step_len = port->tx_len;

      disable_tx_irqs(&port->hal);
      LL_USART_DisableDMAReq_TX(port->hal.Instance);
      port->tx_stop_len = step_len;
      stm32h7_dma_stop_latch_begin(&port->tx_stop_latch, false);
      port->tx_state = UART_TX_STOPPING;
      spin_unlock_irqrestore(&port->lock, flags);

      partial = stm32h7_dma_stop_sync(&tx_snap, step_len);

      flags = spin_lock_irqsave(&port->lock);
      if (port->tx_state == UART_TX_STOPPING)
        {
          if (stm32h7_dma_is_drain_pending(&tx_snap))
            {
              stm32h7_dma_stop_latch_arm(&port->tx_stop_latch,
                                         UART_TX_STOP_BIT);
              partial = 0u;
            }
          else
            {
              if (stm32h7_dma_is_faulted(&tx_snap))
                {
                  partial = 0u;
                }
              __HAL_UART_CLEAR_FLAG(&port->hal, UART_CLEAR_TCF);
              port->tx_state = UART_TX_IDLE;
            }
        }
      spin_unlock_irqrestore(&port->lock, flags);
      return partial;
    }

  if (prev_state == UART_TX_STOPPING)
    {
      stm32h7_dma_stop_latch_suppress(&port->tx_stop_latch);
      if (!up_interrupt_context())
        {
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
          os_deadline dl = OS_DEADLINE_MS(20u);

          while (port->tx_state == UART_TX_STOPPING &&
                 !os_typed_deadline_expired(dl))
            {
              spin_unlock_irqrestore(&port->lock, flags);
              os_typed_sleep_us(100u);
              flags = spin_lock_irqsave(&port->lock);
            }
#endif
          if (port->tx_state == UART_TX_STOPPING &&
              stm32h7_dma_stop_latch_is_armed(&port->tx_stop_latch))
            {
              uint8_t snap_mask = port->tx_stop_latch.pending_mask;
              uint16_t snap_gen = port->tx_stop_latch.gen;
              os_dma_token snap_tx = port->tx_dma_tok;

              spin_unlock_irqrestore(&port->lock, flags);
              if ((snap_mask & UART_TX_STOP_BIT) != 0u)
                {
                  (void)stm32h7_dma_stop_sync(&snap_tx, 0u);
                }

              flags = spin_lock_irqsave(&port->lock);
              if (port->tx_state == UART_TX_STOPPING &&
                  stm32h7_dma_stop_latch_is_armed(&port->tx_stop_latch) &&
                  port->tx_stop_latch.gen == snap_gen)
                {
                  if ((snap_mask & UART_TX_STOP_BIT) != 0u &&
                      !stm32h7_dma_is_drain_pending(&snap_tx))
                    {
                      if (stm32h7_dma_stop_latch_complete_bit(
                              &port->tx_stop_latch, UART_TX_STOP_BIT))
                        {
                          __HAL_UART_CLEAR_FLAG(&port->hal, UART_CLEAR_TCF);
                          port->tx_state = UART_TX_IDLE;
                        }
                    }
                }
            }
        }
      spin_unlock_irqrestore(&port->lock, flags);
      return 0u;
    }
#endif /* CONFIG_OS_DMA */

  spin_unlock_irqrestore(&port->lock, flags);
  return 0u;
}

static os_result uart_shutdown(os_uart_backend *hw)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(hw, stm32h7_uart_port, backend);
  bool was_configured;
  irqstate_t flags;

  (void)uart_rx_stop(hw);
  (void)uart_tx_abort(hw);

#ifdef CONFIG_OS_DMA
  {
    os_dma_token rx_snap;
    os_dma_token tx_snap;
    bool was_stopping;
    uint16_t snap_gen = 0u;

    flags = spin_lock_irqsave(&port->lock);
    rx_snap      = port->rx_dma_tok;
    tx_snap      = port->tx_dma_tok;
    was_stopping = (port->tx_state == UART_TX_STOPPING);
    if (was_stopping)
      {
        stm32h7_dma_stop_latch_suppress(&port->tx_stop_latch);
        snap_gen = port->tx_stop_latch.gen;
      }
    spin_unlock_irqrestore(&port->lock, flags);

    if (rx_snap.provider != NULL)
      {
        (void)stm32h7_dma_stop_sync(&rx_snap, 0u);
      }
    if (tx_snap.provider != NULL)
      {
        (void)stm32h7_dma_stop_sync(&tx_snap, 0u);
      }

    flags = spin_lock_irqsave(&port->lock);
    if (was_stopping &&
        port->tx_state == UART_TX_STOPPING &&
        stm32h7_dma_stop_latch_is_armed(&port->tx_stop_latch) &&
        port->tx_stop_latch.gen == snap_gen)
      {
        uint8_t cur_mask = port->tx_stop_latch.pending_mask;

        if ((cur_mask & UART_TX_STOP_BIT) != 0u &&
            tx_snap.provider != NULL &&
            !stm32h7_dma_is_drain_pending(&tx_snap))
          {
            if (stm32h7_dma_stop_latch_complete_bit(&port->tx_stop_latch,
                                                    UART_TX_STOP_BIT))
              {
                __HAL_UART_CLEAR_FLAG(&port->hal, UART_CLEAR_TCF);
                port->tx_state = UART_TX_IDLE;
              }
          }
      }

    if (port->tx_state == UART_TX_STOPPING ||
        (port->rx_state != UART_RX_IDLE &&
         port->rx_state != UART_RX_DMA_FROZEN) ||
        stm32h7_dma_pair_status(&rx_snap, &tx_snap) != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return UART_RES(OS_BUSY);
      }

    memset(&port->rx_dma_tok, 0, sizeof(port->rx_dma_tok));
    memset(&port->tx_dma_tok, 0, sizeof(port->tx_dma_tok));
    port->rx_state      = UART_RX_IDLE;
    port->rx_ring_bytes = 0u;
    port->rx_frozen_idx = 0u;
    was_configured      = port->configured;
    port->configured    = false;
    spin_unlock_irqrestore(&port->lock, flags);
  }
#else
  flags = spin_lock_irqsave(&port->lock);
  was_configured = port->configured;
  port->configured = false;
  spin_unlock_irqrestore(&port->lock, flags);
#endif

  if (port->hw_cfg != NULL && port->hw_cfg->instance != NULL)
    {
      stm32h7_early_uart_notify_driver_active(
          (uintptr_t)port->hw_cfg->instance, 0u, 0u, 0u, false, false);
    }

  if (was_configured && port->hal.Instance != NULL)
    {
      (void)HAL_UART_DeInit(&port->hal);
    }

  return OS_RESULT_OK;
}

static const os_uart_backend_ops g_stm32h7_uart_ops =
{
  .configure      = uart_configure,
  .tx_poll        = uart_tx_poll,
  .tx_irq         = uart_tx_irq,
#ifdef CONFIG_OS_DMA
  .tx_dma         = uart_tx_dma,
#else
  .tx_dma         = NULL,
#endif
  .tx_abort       = uart_tx_abort,
  .rx_poll        = uart_rx_poll,
  .rx_start_irq   = uart_rx_start_irq,
#ifdef CONFIG_OS_DMA
  .rx_start_dma   = uart_rx_start_dma,
  .rx_write_index = uart_rx_write_index,
#else
  .rx_start_dma   = NULL,
  .rx_write_index = NULL,
#endif
  .rx_stop        = uart_rx_stop,
  .shutdown       = uart_shutdown
};

static os_result uart_validate_probe_resources(
    const os_device_desc *dev,
    const struct stm32h7_uart_driver_config *hw_cfg,
    bool want_rx_dma,
    bool want_tx_dma,
    bool needs_irq)
{
  if (needs_irq)
    {
      IRQn_Type expected_irqn;
      if (stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 1u ||
          !stm32h7_periph_expected_irqn((uintptr_t)hw_cfg->instance,
                                        &expected_irqn, NULL) ||
          !stm32h7_probe_check_irq(dev, 0u, expected_irqn))
        {
          return UART_RES(OS_CONFIG_CONFLICT);
        }
    }
  else if (stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 0u)
    {
      return UART_RES(OS_CONFIG_CONFLICT);
    }

#ifdef CONFIG_OS_DMA
  {
    uint64_t dma_mask = IS_LPUART_INSTANCE(hw_cfg->instance) ?
        (UINT64_C(1) << STM32H7_BDMA_MASTER_ID) :
        ((UINT64_C(1) << STM32H7_DMA1_MASTER_ID) |
         (UINT64_C(1) << STM32H7_DMA2_MASTER_ID));

    if (want_rx_dma && want_tx_dma)
      {
        if (!stm32h7_validate_duplex_dma(dev, dma_mask, dma_mask, NULL, NULL))
          {
            return UART_RES(OS_CONFIG_CONFLICT);
          }
      }
    else if (want_rx_dma || want_tx_dma)
      {
        if (!stm32h7_validate_dma_route(dev, 0u, dma_mask, NULL))
          {
            return UART_RES(OS_CONFIG_CONFLICT);
          }
      }
  }
#else
  if (want_tx_dma || want_rx_dma)
    {
      return UART_RES(OS_UNSUPPORTED);
    }
#endif

  return OS_RESULT_OK;
}

static os_result stm32h7_uart_probe(
    const os_device_desc *dev,
    const struct stm32h7_uart_driver_config *hw_cfg)
{
  const os_uart_family_config_t *fam_cfg;
  stm32h7_uart_port *port;
  uint64_t ker_hz64 = 0u;
  bool want_rx_dma;
  bool want_tx_dma;
  bool needs_irq;
  bool irq_attached = false;
  os_result rc;

  if (dev == NULL || hw_cfg == NULL || hw_cfg->instance == NULL ||
      (!IS_UART_INSTANCE(hw_cfg->instance) &&
       !IS_LPUART_INSTANCE(hw_cfg->instance)))
    {
      return UART_RES(OS_INVALID_ARGUMENT);
    }

  if (os_device_clock_rate_hz(dev, 0u, &ker_hz64).code != OS_OK ||
      ker_hz64 == 0u)
    {
      return UART_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return UART_RES(OS_UNAVAILABLE);
    }

  fam_cfg = (const os_uart_family_config_t *)(uintptr_t)dev->family_config;
  if (dev->family != OS_FAMILY_UART || fam_cfg == NULL)
    {
      return UART_RES(OS_CONFIG_CONFLICT);
    }

  want_rx_dma = (fam_cfg->rx_mode != OS_UART_RX_DISABLED &&
                 fam_cfg->dma.rx_mode == OS_TRANSPORT_DMA);
  want_tx_dma = (fam_cfg->dma.tx_mode == OS_TRANSPORT_DMA);
  needs_irq = fam_cfg->dma.tx_mode != OS_TRANSPORT_POLL ||
              (fam_cfg->rx_mode != OS_UART_RX_DISABLED &&
               fam_cfg->dma.rx_mode != OS_TRANSPORT_POLL);

  rc = uart_validate_probe_resources(dev, hw_cfg, want_rx_dma,
                                     want_tx_dma, needs_irq);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  port = (stm32h7_uart_port *)dev->drv_priv;
  memset(port, 0, sizeof(*port));
  spin_lock_init(&port->lock);
  port->backend.ops         = &g_stm32h7_uart_ops;
  port->irq_listener.on_irq = on_uart_irq;
#ifdef CONFIG_OS_DMA
  port->rx_dma_listener.on_dma_event = on_rx_dma_event;
  port->tx_dma_listener.on_dma_event = on_tx_dma_event;
#endif
  port->has_rx_dma          = want_rx_dma;
  port->has_tx_dma          = want_tx_dma;
  port->dev                 = dev;
  port->hw_cfg              = hw_cfg;
  port->hal.Instance        = hw_cfg->instance;

  disable_rx_irqs(&port->hal);
  disable_tx_irqs(&port->hal);

  if (needs_irq)
    {
      rc = os_device_irq_attach(dev, 0u, &port->irq_listener);
      if (rc.code != OS_OK)
        {
          memset(port, 0, sizeof(*port));
          return rc;
        }
      irq_attached = true;
    }

  rc = os_uart_register_device(dev, &port->backend);
  if (rc.code != OS_OK)
    {
      if (irq_attached)
        {
          (void)os_device_irq_detach(dev, 0u);
        }
      memset(port, 0, sizeof(*port));
      return rc;
    }

  return OS_RESULT_OK;
}

static uintptr_t stm32h7_uart_exclusive_mmio(
    const struct stm32h7_uart_driver_config *cfg)
{
  return (uintptr_t)cfg->instance;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_uart_driver,
                       struct stm32h7_uart_driver_config,
                       stm32h7_uart_priv_storage,
                       stm32h7_uart_probe,
                       0u,
                       1u,
                       stm32h7_uart_exclusive_mmio);
