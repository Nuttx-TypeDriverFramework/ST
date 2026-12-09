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
#include <stm32h7xx_ll_usart.h>

#include "stm32h7_res_helpers.h"

#define STM32H7_RX_IRQ_BATCH   32u
#define UART_RES(c)            ((os_result){ (c), OS_DOMAIN_UART, 0u, 0u })

typedef struct stm32h7_uart_port
{
  os_uart_backend                          backend;
  os_irq_listener                          irq_listener;
#ifdef CONFIG_OS_DMA
  stm32h7_dma_listener                     rx_dma_listener;
  stm32h7_dma_listener                     tx_dma_listener;
  os_dma_token                             rx_dma_tok;
  os_dma_token                             tx_dma_tok;
#endif
  const os_device_desc                    *dev;
  const struct stm32h7_uart_driver_config *hw_cfg;
  os_uart_port                            *family_port;
  UART_HandleTypeDef                       hal;
  spinlock_t                               lock;
  uint32_t                                 rx_ring_bytes;
  const uint8_t                           *tx_buf;
  uint32_t                                 tx_len;
  uint32_t                                 tx_sent;
  uint32_t                                 tx_step_len;
  uint8_t                                  data_bits;
  bool                                     active_rx_dma;
  bool                                     active_tx_dma;
  bool                                     has_rx_dma;
  bool                                     has_tx_dma;
  bool                                     tx_is_last_chunk;
  bool                                     tx_dma_done;
  bool                                     configured;
  bool                                     rx_running;
  bool                                     tx_running;
  bool                                     in_use;
} stm32h7_uart_port;

_Static_assert(sizeof(stm32h7_uart_port) <= sizeof(stm32h7_uart_priv_storage),
               "stm32h7_uart_priv_storage too small");
_Static_assert(_Alignof(stm32h7_uart_port) <= _Alignof(stm32h7_uart_priv_storage),
               "stm32h7_uart_priv_storage alignment insufficient");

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
static void on_rx_dma_event(stm32h7_dma_listener *dma_self, uint32_t events)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(dma_self, stm32h7_uart_port, rx_dma_listener);
  os_uart_port *family_port;
  uint32_t rx_flags = 0u;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (!port->rx_running || !port->active_rx_dma)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  family_port = port->family_port;
  spin_unlock_irqrestore(&port->lock, flags);

  if ((events & STM32H7_DMA_EV_ERROR) != 0u)
    {
      rx_flags |= OS_UART_RX_ERROR;
    }

  if (family_port != NULL)
    {
      os_uart_backend_rx_event(family_port, rx_flags);
    }
}

static void on_tx_dma_event(stm32h7_dma_listener *dma_self, uint32_t events)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(dma_self, stm32h7_uart_port, tx_dma_listener);
  bool done_notify = false;
  bool err_notify = false;
  uint32_t err_step_len = 0u;
  uint32_t err_sent = 0u;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (!port->tx_running || !port->active_tx_dma)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  LL_USART_DisableDMAReq_TX(port->hal.Instance);
  port->tx_dma_done = true;

  if ((events & STM32H7_DMA_EV_ERROR) != 0u)
    {
      err_step_len = port->tx_step_len;
      port->tx_running = false;
      port->active_tx_dma = false;
      err_notify = true;
    }
  else if (!port->tx_is_last_chunk)
    {
      /* Intermediate DMA chunk: notify family runtime immediately to feed next chunk */
      port->tx_running = false;
      done_notify = true;
    }
  else if (__HAL_UART_GET_FLAG(&port->hal, UART_FLAG_TC))
    {
      __HAL_UART_CLEAR_FLAG(&port->hal, UART_CLEAR_TCF);
      port->tx_running = false;
      done_notify = true;
    }
  else
    {
      __HAL_UART_ENABLE_IT(&port->hal, UART_IT_TC);
    }

  spin_unlock_irqrestore(&port->lock, flags);

  if (err_notify)
    {
      /* Drain DMA outside spinlock before waking caller (tx_running is false) */
      err_sent = stm32h7_dma_stop_sync(&port->tx_dma_tok, err_step_len);
    }

  if (port->family_port != NULL)
    {
      if (err_notify)
        {
          os_uart_backend_tx_error(port->family_port, err_sent);
        }
      else if (done_notify)
        {
          os_uart_backend_tx_done(port->family_port);
        }
    }
}
#endif /* CONFIG_OS_DMA */

static void on_uart_irq(os_irq_listener *irq_self)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(irq_self, stm32h7_uart_port, irq_listener);
  UART_HandleTypeDef *huart = &port->hal;
  bool notify_tx_done = false;
  irqstate_t flags;

  if (huart->Instance == NULL)
    {
      return;
    }

  for (;;)
    {
      uint8_t rx_batch[STM32H7_RX_IRQ_BATCH];
      uint32_t pushed = 0u;
      uint32_t rx_flags = 0u;
      bool notify_rx_dma = false;
      bool notify_rx_cpu = false;
      bool active_rx_dma_snap = false;

      flags = spin_lock_irqsave(&port->lock);

      if (port->rx_running)
        {
          active_rx_dma_snap = port->active_rx_dma;
          if (active_rx_dma_snap)
            {
              bool err = has_rx_errors(huart);
              bool idle = __HAL_UART_GET_IT_SOURCE(huart, UART_IT_IDLE) != RESET &&
                          __HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE);
              if (err)
                {
                  clear_rx_errors(huart);
                  rx_flags |= OS_UART_RX_ERROR;
                  notify_rx_dma = true;
                }
              if (idle)
                {
                  __HAL_UART_CLEAR_IDLEFLAG(huart);
                  rx_flags |= OS_UART_RX_IDLE_END;
                  notify_rx_dma = true;
                }
            }
          else
            {
              while (pushed < STM32H7_RX_IRQ_BATCH)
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
                      rx_flags |= OS_UART_RX_ERROR;
                      notify_rx_cpu = true;
                    }
                  if (has_byte)
                    {
                      uint8_t b = LL_USART_ReceiveData8(huart->Instance);
                      if (port->data_bits == 7u)
                        {
                          b &= 0x7Fu;
                        }
                      rx_batch[pushed++] = b;
                      notify_rx_cpu = true;
                    }
                }

              if (__HAL_UART_GET_IT_SOURCE(huart, UART_IT_IDLE) != RESET &&
                  __HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE) &&
                  !LL_USART_IsActiveFlag_RXNE_RXFNE(huart->Instance))
                {
                  __HAL_UART_CLEAR_IDLEFLAG(huart);
                  rx_flags |= OS_UART_RX_IDLE_END;
                  notify_rx_cpu = true;
                }
            }
        }

      if (port->tx_running && !port->active_tx_dma &&
          port->tx_sent < port->tx_len)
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

      if (port->tx_running &&
          __HAL_UART_GET_IT_SOURCE(huart, UART_IT_TC) != RESET &&
          __HAL_UART_GET_FLAG(huart, UART_FLAG_TC))
        {
          __HAL_UART_DISABLE_IT(huart, UART_IT_TC);
          __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_TCF);
          port->tx_running = false;
          notify_tx_done = true;
        }

      spin_unlock_irqrestore(&port->lock, flags);

      if (port->family_port != NULL)
        {
          if (notify_rx_dma)
            {
              os_uart_backend_rx_event(port->family_port, rx_flags);
            }
          else if (notify_rx_cpu)
            {
              os_uart_backend_rx_push(port->family_port, rx_batch,
                                      pushed, rx_flags);
            }
        }

      if (pushed < STM32H7_RX_IRQ_BATCH || active_rx_dma_snap)
        {
          break;
        }
    }

  if (notify_tx_done && port->family_port != NULL)
    {
      os_uart_backend_tx_done(port->family_port);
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
  uint64_t ker_hz64 = 0u;
  uint32_t ker_hz;
  uint32_t div;
  uint32_t real_baud = 0u;
  uint32_t err_baud;
  uint32_t word_len;
  HAL_StatusTypeDef hal_rc;
  irqstate_t flags;

  if (line == NULL || actual == NULL)
    {
      return UART_RES(OS_INVALID_ARGUMENT);
    }

  const bool is_lpuart = IS_LPUART_INSTANCE(port->hw_cfg->instance);
  uint32_t clock_prescaler = UART_PRESCALER_DIV1;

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
  ker_hz = (uint32_t)ker_hz64;
  if (line->baudrate == 0u)
    {
      return UART_RES(OS_UNSUPPORTED);
    }

  if (is_lpuart)
    {
      static const struct
      {
        uint32_t hal_presc;
        uint16_t div_factor;
      } k_lpuart_presc[] =
      {
        { UART_PRESCALER_DIV1,   1u   },
        { UART_PRESCALER_DIV2,   2u   },
        { UART_PRESCALER_DIV4,   4u   },
        { UART_PRESCALER_DIV6,   6u   },
        { UART_PRESCALER_DIV8,   8u   },
        { UART_PRESCALER_DIV10,  10u  },
        { UART_PRESCALER_DIV12,  12u  },
        { UART_PRESCALER_DIV16,  16u  },
        { UART_PRESCALER_DIV32,  32u  },
        { UART_PRESCALER_DIV64,  64u  },
        { UART_PRESCALER_DIV128, 128u },
        { UART_PRESCALER_DIV256, 256u }
      };
      bool found = false;
      uint32_t idx;

      for (idx = 0u;
           idx < (uint32_t)(sizeof(k_lpuart_presc) / sizeof(k_lpuart_presc[0]));
           idx++)
        {
          uint32_t ker_pres = ker_hz / k_lpuart_presc[idx].div_factor;
          uint64_t brr;
          uint64_t real_b;
          uint64_t err_b;

          if ((uint64_t)ker_pres < UINT64_C(3) * line->baudrate ||
              (uint64_t)ker_pres > UINT64_C(4096) * line->baudrate)
            {
              continue;
            }

          brr = (UINT64_C(256) * ker_pres + (uint64_t)(line->baudrate / 2u)) /
                line->baudrate;
          if (brr < UINT64_C(0x300) || brr > UINT64_C(0xFFFFF))
            {
              continue;
            }

          real_b = (UINT64_C(256) * ker_pres + brr / 2u) / brr;
          err_b = real_b > line->baudrate ?
                  (real_b - line->baudrate) :
                  (line->baudrate - real_b);
          if (err_b * 50u <= line->baudrate)
            {
              clock_prescaler = k_lpuart_presc[idx].hal_presc;
              real_baud = (uint32_t)real_b;
              found = true;
              break;
            }
        }

      if (!found)
        {
          return UART_RES(OS_UNSUPPORTED);
        }
    }
  else
    {
      if (UINT64_C(16) * line->baudrate > ker_hz ||
          UINT64_C(65535) * line->baudrate < ker_hz)
        {
          return UART_RES(OS_UNSUPPORTED);
        }

      div = (ker_hz + line->baudrate / 2u) / line->baudrate;
      real_baud = (ker_hz + div / 2u) / div;
      err_baud = real_baud > line->baudrate ?
                 (real_baud - line->baudrate) :
                 (line->baudrate - real_baud);
      if ((uint64_t)err_baud * 50u > line->baudrate)
        {
          return UART_RES(OS_UNSUPPORTED);
        }
    }

  if (line->parity == OS_UART_PARITY_NONE)
    {
      word_len = line->data_bits == 7u ? UART_WORDLENGTH_7B :
                                         UART_WORDLENGTH_8B;
    }
  else
    {
      word_len = line->data_bits == 7u ? UART_WORDLENGTH_8B :
                                         UART_WORDLENGTH_9B;
    }

  flags = spin_lock_irqsave(&port->lock);
  if (port->tx_running || port->rx_running)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return UART_RES(OS_BUSY);
    }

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

  hal_rc = HAL_UART_Init(&port->hal);
  if (hal_rc == HAL_OK)
    {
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
    }

  if (hal_rc != HAL_OK)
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

  {
    uint8_t bus_group = 0u;
    uint32_t bus_periph = 0u;
    uart_get_rcc_bus(port, &bus_group, &bus_periph);
    stm32h7_early_uart_notify_driver_active(
        (uintptr_t)port->hw_cfg->instance,
        real_baud,
        bus_group,
        bus_periph,
        port->dev != NULL && os_platform_chosen_console() == port->dev,
        true);
  }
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
  USART_TypeDef *inst = port->hal.Instance;
  uint32_t read_count = 0u;
  uint32_t rx_flags = 0u;

  if (out != NULL)
    {
      memset(out, 0, sizeof(*out));
    }

  if (buf == NULL || cap == 0u || out == NULL)
    {
      return UART_RES(OS_INVALID_ARGUMENT);
    }

  if (!port->configured || inst == NULL)
    {
      return UART_RES(OS_INVALID_CONTEXT);
    }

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
          if (port->data_bits == 7u)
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

      if (abort_flag != NULL && *abort_flag)
        {
          out->bytes_read = read_count;
          out->flags = rx_flags;
          return UART_RES(OS_CANCELLED);
        }

      if (os_typed_deadline_expired(deadline))
        {
          if (read_count > 0u)
            {
              break;
            }
          out->bytes_read = 0u;
          out->flags = rx_flags;
          return UART_RES(OS_TIMEOUT);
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

  if (!port->configured || port->rx_running)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return UART_RES(port->configured ? OS_BUSY : OS_INVALID_CONTEXT);
    }

  clear_rx_errors(&port->hal);
  __HAL_UART_CLEAR_IDLEFLAG(&port->hal);
  port->rx_ring_bytes = 0u;
  port->active_rx_dma = false;
  port->rx_running = true;

  if (port->hw_cfg->enable_fifo)
    {
      __HAL_UART_ENABLE_IT(&port->hal, UART_IT_RXFT);
    }
  else
    {
      __HAL_UART_ENABLE_IT(&port->hal, UART_IT_RXNE);
    }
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
  uintptr_t rdr;
  irqstate_t flags;
  os_result rc;

  if (aligned_ring_addr == 0u || ring_bytes == 0u || ring_bytes > UINT16_MAX)
    {
      return UART_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&port->lock);
  if (!port->configured || port->rx_running)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return UART_RES(port->configured ? OS_BUSY : OS_INVALID_CONTEXT);
    }

  if (!port->has_rx_dma)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return UART_RES(OS_UNSUPPORTED);
    }

  rc = os_device_dma_token(port->dev, 0u, &port->rx_dma_tok);
  if (rc.code != OS_OK)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return rc;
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
  port->active_rx_dma = true;
  port->rx_running = true;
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
  if (!port->rx_running || !port->active_rx_dma || port->rx_ring_bytes == 0u)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return 0u;
    }

  ring_bytes = port->rx_ring_bytes;
  ndtr = stm32h7_dma_get_ndtr(&port->rx_dma_tok);
  spin_unlock_irqrestore(&port->lock, flags);

  if (ndtr == 0u || ndtr > ring_bytes)
    {
      return 0u;
    }

  return (ring_bytes - ndtr) % ring_bytes;
}
#endif /* CONFIG_OS_DMA */

static os_result uart_rx_stop(os_uart_backend *hw)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(hw, stm32h7_uart_port, backend);
  bool had_dma = false;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (!port->rx_running)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return OS_RESULT_OK;
    }

  disable_rx_irqs(&port->hal);
  LL_USART_DisableDMAReq_RX(port->hal.Instance);
  had_dma = port->active_rx_dma;
  port->rx_running = false;
  port->active_rx_dma = false;
  port->rx_ring_bytes = 0u;
  spin_unlock_irqrestore(&port->lock, flags);

#ifdef CONFIG_OS_DMA
  if (had_dma)
    {
      (void)stm32h7_dma_stop_sync(&port->rx_dma_tok, 0u);
    }
#else
  (void)had_dma;
#endif

  return OS_RESULT_OK;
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
  USART_TypeDef *inst = port->hal.Instance;
  uint32_t i;

  if (out_sent != NULL)
    {
      *out_sent = 0u;
    }

  if (out_sent == NULL || (len > 0u && buf == NULL))
    {
      return UART_RES(OS_INVALID_ARGUMENT);
    }

  if (!port->configured || inst == NULL)
    {
      return UART_RES(OS_INVALID_CONTEXT);
    }

  if (len == 0u)
    {
      return OS_RESULT_OK;
    }

  LL_USART_ClearFlag_TC(inst);

  for (i = 0u; i < len; i++)
    {
      while (!LL_USART_IsActiveFlag_TXE_TXFNF(inst))
        {
          if (abort_flag != NULL && *abort_flag)
            {
              __HAL_UART_SEND_REQ(&port->hal, UART_TXDATA_FLUSH_REQUEST);
              __HAL_UART_CLEAR_FLAG(&port->hal, UART_CLEAR_TCF);
              *out_sent = i;
              return UART_RES(OS_CANCELLED);
            }
          if (os_typed_deadline_expired(deadline))
            {
              __HAL_UART_SEND_REQ(&port->hal, UART_TXDATA_FLUSH_REQUEST);
              __HAL_UART_CLEAR_FLAG(&port->hal, UART_CLEAR_TCF);
              *out_sent = i;
              return UART_RES(OS_TIMEOUT);
            }
        }
      LL_USART_TransmitData8(inst, buf[i]);
    }

  while (!LL_USART_IsActiveFlag_TC(inst))
    {
      if (abort_flag != NULL && *abort_flag)
        {
          __HAL_UART_SEND_REQ(&port->hal, UART_TXDATA_FLUSH_REQUEST);
          __HAL_UART_CLEAR_FLAG(&port->hal, UART_CLEAR_TCF);
          *out_sent = len;
          return UART_RES(OS_CANCELLED);
        }
      if (os_typed_deadline_expired(deadline))
        {
          __HAL_UART_SEND_REQ(&port->hal, UART_TXDATA_FLUSH_REQUEST);
          __HAL_UART_CLEAR_FLAG(&port->hal, UART_CLEAR_TCF);
          *out_sent = len;
          return UART_RES(OS_TIMEOUT);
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
  if (!port->configured || port->tx_running)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return UART_RES(port->configured ? OS_BUSY : OS_INVALID_CONTEXT);
    }

  port->tx_buf = buf;
  port->tx_len = len;
  port->tx_sent = 0u;
  port->tx_step_len = len;
  port->active_tx_dma = false;
  port->tx_is_last_chunk = true;
  port->tx_dma_done = false;
  port->tx_running = true;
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
  else if (port->hw_cfg->enable_fifo)
    {
      __HAL_UART_ENABLE_IT(&port->hal, UART_IT_TXFT);
    }
  else
    {
      __HAL_UART_ENABLE_IT(&port->hal, UART_IT_TXE);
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
  uint32_t tx_dma_idx;
  uintptr_t tdr;
  irqstate_t flags;
  os_result rc;

  if (safe_dma_addr == 0u || len == 0u || len > UINT16_MAX)
    {
      return UART_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&port->lock);
  if (!port->configured || port->tx_running)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return UART_RES(port->configured ? OS_BUSY : OS_INVALID_CONTEXT);
    }

  if (!port->has_tx_dma)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return UART_RES(OS_UNSUPPORTED);
    }

  tx_dma_idx = port->has_rx_dma ? 1u : 0u;
  rc = os_device_dma_token(port->dev, tx_dma_idx, &port->tx_dma_tok);
  if (rc.code != OS_OK)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return rc;
    }

  port->tx_buf = NULL;
  port->tx_len = len;
  port->tx_sent = 0u;
  port->tx_step_len = len;
  port->tx_is_last_chunk = is_last_chunk;
  port->tx_dma_done = false;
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

  port->active_tx_dma = true;
  port->tx_running = true;
  LL_USART_EnableDMAReq_TX(port->hal.Instance);
  spin_unlock_irqrestore(&port->lock, flags);
  return OS_RESULT_OK;
}
#endif /* CONFIG_OS_DMA */

static uint32_t uart_tx_abort(os_uart_backend *hw)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(hw, stm32h7_uart_port, backend);
  uint32_t partial = 0u;
  bool was_dma = false;
  bool dma_already_done = false;
  uint32_t step_len = 0u;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (!port->tx_running)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return 0u;
    }

  __HAL_UART_DISABLE_IT(&port->hal, UART_IT_TXFT);
  __HAL_UART_DISABLE_IT(&port->hal, UART_IT_TXE);
  __HAL_UART_DISABLE_IT(&port->hal, UART_IT_TC);
  LL_USART_DisableDMAReq_TX(port->hal.Instance);
  was_dma = port->active_tx_dma;
  dma_already_done = port->tx_dma_done;
  step_len = port->tx_step_len;
  partial = port->tx_sent;
  port->tx_running = false;
  port->active_tx_dma = false;
  spin_unlock_irqrestore(&port->lock, flags);

#ifdef CONFIG_OS_DMA
  if (was_dma)
    {
      partial = dma_already_done ?
                step_len :
                stm32h7_dma_stop_sync(&port->tx_dma_tok, step_len);
    }
#else
  (void)was_dma;
  (void)dma_already_done;
  (void)step_len;
#endif

  flags = spin_lock_irqsave(&port->lock);
  __HAL_UART_SEND_REQ(&port->hal, UART_TXDATA_FLUSH_REQUEST);
  __HAL_UART_CLEAR_FLAG(&port->hal, UART_CLEAR_TCF);
  spin_unlock_irqrestore(&port->lock, flags);
  return partial;
}

static os_result uart_shutdown(os_uart_backend *hw)
{
  stm32h7_uart_port *port =
      OS_CONTAINER_OF(hw, stm32h7_uart_port, backend);
  bool was_configured;
  irqstate_t flags;

  (void)uart_rx_stop(hw);
  (void)uart_tx_abort(hw);

  flags = spin_lock_irqsave(&port->lock);
  was_configured = port->configured;
  port->configured = false;
  spin_unlock_irqrestore(&port->lock, flags);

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

static os_result stm32h7_uart_probe(
    const os_device_desc *dev,
    const struct stm32h7_uart_driver_config *hw_cfg)
{
  const os_uart_family_config_t *fam_cfg;
  stm32h7_uart_port *port;
  os_uart_port *fport;
  uint64_t ker_hz64 = 0u;
  bool want_rx_dma = false;
  bool want_tx_dma = false;
  bool needs_irq;
  bool irq_attached = false;
  os_result rc;

  if (dev == NULL || hw_cfg == NULL || hw_cfg->instance == NULL)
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
  if (fam_cfg == NULL)
    {
      return UART_RES(OS_CONFIG_CONFLICT);
    }

  want_rx_dma = (fam_cfg->rx_mode != OS_UART_RX_DISABLED &&
                 fam_cfg->dma.rx_mode == OS_TRANSPORT_DMA);
  want_tx_dma = (fam_cfg->dma.tx_mode == OS_TRANSPORT_DMA);

#ifdef CONFIG_OS_DMA
  {
    uint32_t needed_dma = (want_rx_dma ? 1u : 0u) + (want_tx_dma ? 1u : 0u);
    if (stm32h7_count_resources(dev, OS_RESOURCE_DMA) < needed_dma)
      {
        return UART_RES(OS_CONFIG_CONFLICT);
      }
  }
#else
  if (want_tx_dma || want_rx_dma)
    {
      return UART_RES(OS_UNSUPPORTED);
    }
#endif

  port = (stm32h7_uart_port *)dev->drv_priv;
  memset(port, 0, sizeof(*port));
  port->lock                = SP_UNLOCKED;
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
  __HAL_UART_DISABLE_IT(&port->hal, UART_IT_TXFT);
  __HAL_UART_DISABLE_IT(&port->hal, UART_IT_TXE);
  __HAL_UART_DISABLE_IT(&port->hal, UART_IT_TC);

  needs_irq = fam_cfg->dma.tx_mode != OS_TRANSPORT_POLL ||
              (fam_cfg->rx_mode != OS_UART_RX_DISABLED &&
               fam_cfg->dma.rx_mode != OS_TRANSPORT_POLL);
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

  fport = os_uart_backend_register(dev, &port->backend);
  if (fport == NULL)
    {
      /* H9: Roll back attached NVIC handler if family registration fails */
      if (irq_attached)
        {
          const struct stm32h7_irq_config *irq_cfg =
              stm32h7_find_irq_config(dev, 0u);
          if (irq_cfg != NULL)
            {
              stm32h7_irq_detach(irq_cfg->irqn);
            }
        }
      memset(port, 0, sizeof(*port));
      return UART_RES(OS_CONFIG_CONFLICT);
    }

  port->family_port = fport;
  port->in_use = true;
  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_uart_driver,
                    struct stm32h7_uart_driver_config,
                    stm32h7_uart_priv_storage,
                    stm32h7_uart_probe);
