/* STM32H7 family HAL/LL three-tier (Poll / Irq / Dma) Typed I2C master driver */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/i2c.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/i2c.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#ifdef CONFIG_OS_DMA
#  include <arch/chip/stm32h7_dma.h>
#endif
#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_i2c.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_rcc.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_i2c.h>

#include "stm32h7_res_helpers.h"

#define STM32H7_MAX_I2C_PORTS    5u
#define STM32H7_I2C_MAX_NBYTES   255u
#define STM32H7_I2C_MAX_DMA_LEN  65535u
#define I2C_HW_RES(c)            ((os_result){ (c), OS_DOMAIN_I2C, 0u, 0u })
#define I2C_HW_ERR(c, d)         ((os_result){ (c), OS_DOMAIN_I2C, 0u, (uint32_t)(d) })

typedef struct stm32h7_i2c_port
{
  os_i2c_backend                          backend;
  os_irq_listener                         ev_irq_listener;
  os_irq_listener                         er_irq_listener;
#ifdef CONFIG_OS_DMA
  stm32h7_dma_listener                    rx_dma_listener;
  stm32h7_dma_listener                    tx_dma_listener;
  os_dma_token                            rx_dma_tok;
  os_dma_token                            tx_dma_tok;
  bool                                    dma_done;
  bool                                    i2c_hw_done;
#endif
  const os_device_desc                   *dev;
  const struct stm32h7_i2c_driver_config *hw_cfg;
  os_i2c_bus                             *family_bus;
  stm32h7_pin_spec                        scl_pin;
  stm32h7_pin_spec                        sda_pin;
  I2C_HandleTypeDef                       hal;
  spinlock_t                              lock;

  /* Active step state (protected by port->lock) */
  os_i2c_step_desc                        step;
  const uint8_t                          *tx_buf;
  uint8_t                                *rx_buf;
  uint32_t                                xfer_idx;
  uint32_t                                hw_programmed;
  os_result                               nack_result;
  bool                                    nack_pending;
  bool                                    dma_stopping;
  bool                                    active_is_dma;
  bool                                    xfer_active;
  bool                                    hw_initialized;
  bool                                    in_use;
} stm32h7_i2c_port;

_Static_assert(sizeof(stm32h7_i2c_port) <= sizeof(stm32h7_i2c_priv_storage),
               "stm32h7_i2c_priv_storage too small");
_Static_assert(_Alignof(stm32h7_i2c_port) <= _Alignof(stm32h7_i2c_priv_storage),
               "stm32h7_i2c_priv_storage alignment insufficient");

static void wait_tcr_cleared(I2C_TypeDef *i2cx)
{
  uint32_t guard = 2048u;

  while (LL_I2C_IsActiveFlag_TCR(i2cx) && --guard > 0u)
    {
      __NOP();
    }
}

static void wait_tc_cleared(I2C_TypeDef *i2cx)
{
  uint32_t guard = 2048u;

  while (LL_I2C_IsActiveFlag_TC(i2cx) && --guard > 0u)
    {
      __NOP();
    }
}

static void wait_cr2_flag_cleared(I2C_TypeDef *i2cx, uint32_t step_flags)
{
  if ((step_flags & OS_I2C_STEP_START) == 0u)
    {
      wait_tcr_cleared(i2cx);
    }
  else
    {
      wait_tc_cleared(i2cx);
    }
}

static bool step_needs_tc_irq(const os_i2c_step_desc *step)
{
  return step->len > STM32H7_I2C_MAX_NBYTES ||
         (step->step_flags & OS_I2C_STEP_RELOAD) != 0u ||
         (step->step_flags & OS_I2C_STEP_STOP) == 0u;
}

static void flush_txdr(I2C_TypeDef *i2cx)
{
  if (LL_I2C_IsActiveFlag_TXIS(i2cx))
    {
      LL_I2C_TransmitData8(i2cx, 0u);
    }

  if (!LL_I2C_IsActiveFlag_TXE(i2cx))
    {
      LL_I2C_ClearFlag_TXE(i2cx);
    }
}

static void disable_all_i2c_irqs(I2C_TypeDef *i2cx)
{
  LL_I2C_DisableIT_TX(i2cx);
  LL_I2C_DisableIT_RX(i2cx);
  LL_I2C_DisableIT_NACK(i2cx);
  LL_I2C_DisableIT_STOP(i2cx);
  LL_I2C_DisableIT_TC(i2cx);
  LL_I2C_DisableIT_ERR(i2cx);
}

static void clear_all_i2c_flags(I2C_TypeDef *i2cx)
{
  LL_I2C_ClearFlag_NACK(i2cx);
  LL_I2C_ClearFlag_STOP(i2cx);
  LL_I2C_ClearFlag_BERR(i2cx);
  LL_I2C_ClearFlag_ARLO(i2cx);
  LL_I2C_ClearFlag_OVR(i2cx);
  flush_txdr(i2cx);
}

static void drain_irq_rx_locked(stm32h7_i2c_port *port, I2C_TypeDef *i2cx)
{
  while (!port->active_is_dma &&
         !port->nack_pending &&
         port->step.dir == OS_I2C_DIR_READ &&
         LL_I2C_IsActiveFlag_RXNE(i2cx) &&
         port->xfer_idx < port->step.len)
    {
      uint8_t b = LL_I2C_ReceiveData8(i2cx);
      if (port->rx_buf != NULL)
        {
          port->rx_buf[port->xfer_idx] = b;
        }
      port->xfer_idx++;
    }
}

static uint32_t compute_fmp_mask(const stm32h7_i2c_port *port)
{
  const struct stm32h7_i2c_driver_config *cfg = port->hw_cfg;
  uint32_t mask = 0u;

  switch (cfg->instance_number)
    {
      case 1u:
        mask |= I2C_FASTMODEPLUS_I2C1;
        break;
      case 2u:
        mask |= I2C_FASTMODEPLUS_I2C2;
        break;
      case 3u:
        mask |= I2C_FASTMODEPLUS_I2C3;
        break;
      case 4u:
        mask |= I2C_FASTMODEPLUS_I2C4;
        break;
#if defined(I2C5) && defined(SYSCFG_PMCR_I2C5_FMP)
      case 5u:
        mask |= I2C_FASTMODEPLUS_I2C5;
        break;
#endif
      default:
        break;
    }

  /* PB6..PB9 carry individual SYSCFG_PMCR_I2C_PBx_FMP bits */
  const stm32h7_pin_spec pins[2] = { port->scl_pin, port->sda_pin };
  uint32_t i;

  for (i = 0u; i < 2u; i++)
    {
      if (stm32h7_pin_port(pins[i]) == 1u)
        {
          switch (stm32h7_pin_line(pins[i]))
            {
              case 6u: mask |= I2C_FASTMODEPLUS_PB6; break;
              case 7u: mask |= I2C_FASTMODEPLUS_PB7; break;
              case 8u: mask |= I2C_FASTMODEPLUS_PB8; break;
              case 9u: mask |= I2C_FASTMODEPLUS_PB9; break;
              default: break;
            }
        }
    }

  return mask;
}

static os_result init_i2c_controller(stm32h7_i2c_port *port, bool acquire_dma)
{
  const struct stm32h7_i2c_driver_config *cfg = port->hw_cfg;
  const os_i2c_family_config_t *fam_cfg =
      (const os_i2c_family_config_t *)(uintptr_t)port->dev->family_config;
  uint32_t fmp_mask;

  memset(&port->hal, 0, sizeof(port->hal));
  port->hal.Instance              = cfg->instance;
  port->hal.Init.Timing           = cfg->timingr;
  port->hal.Init.OwnAddress1      = 0u;
  port->hal.Init.AddressingMode   = I2C_ADDRESSINGMODE_7BIT;
  port->hal.Init.DualAddressMode  = I2C_DUALADDRESS_DISABLE;
  port->hal.Init.OwnAddress2      = 0u;
  port->hal.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  port->hal.Init.GeneralCallMode  = I2C_GENERALCALL_DISABLE;
  port->hal.Init.NoStretchMode    = I2C_NOSTRETCH_DISABLE;

  if (HAL_I2C_Init(&port->hal) != HAL_OK)
    {
      return I2C_HW_RES(OS_IO_ERROR);
    }

  if (HAL_I2CEx_ConfigAnalogFilter(
          &port->hal,
          cfg->analog_filter ? I2C_ANALOGFILTER_ENABLE :
                               I2C_ANALOGFILTER_DISABLE) != HAL_OK)
    {
      return I2C_HW_RES(OS_IO_ERROR);
    }

  if (HAL_I2CEx_ConfigDigitalFilter(&port->hal, cfg->dnf) != HAL_OK)
    {
      return I2C_HW_RES(OS_IO_ERROR);
    }

  fmp_mask = compute_fmp_mask(port);
  if (fmp_mask != 0u)
    {
      stm32h7_syscfg_i2c_fast_mode_plus(fmp_mask, cfg->fm_plus);
    }

  disable_all_i2c_irqs(cfg->instance);
  LL_I2C_DisableDMAReq_TX(cfg->instance);
  LL_I2C_DisableDMAReq_RX(cfg->instance);
  clear_all_i2c_flags(cfg->instance);

#ifdef CONFIG_OS_DMA
  if (acquire_dma &&
      fam_cfg != NULL &&
      fam_cfg->dma.tx_mode == OS_TRANSPORT_DMA &&
      fam_cfg->dma.rx_mode == OS_TRANSPORT_DMA)
    {
      os_result res = os_device_dma_token(port->dev, 0u, &port->rx_dma_tok);
      if (res.code != OS_OK)
        {
          return res;
        }
      res = os_device_dma_token(port->dev, 1u, &port->tx_dma_tok);
      if (res.code != OS_OK)
        {
          return res;
        }
    }
#else
  (void)acquire_dma;
  (void)fam_cfg;
#endif

  port->hw_initialized = true;
  return OS_RESULT_OK;
}

static os_result ensure_hw_ready(stm32h7_i2c_port *port)
{
  if (port->hw_initialized)
    {
      if (!LL_I2C_IsEnabled(port->hw_cfg->instance))
        {
          LL_I2C_Enable(port->hw_cfg->instance);
        }
      return OS_RESULT_OK;
    }

  return init_i2c_controller(port, true);
}

static uint32_t choose_chunk_end_mode(uint32_t programmed_after,
                                      uint32_t total_len,
                                      uint32_t step_flags)
{
  if (programmed_after < total_len ||
      (step_flags & OS_I2C_STEP_RELOAD) != 0u)
    {
      return LL_I2C_MODE_RELOAD;
    }

  if ((step_flags & OS_I2C_STEP_STOP) != 0u)
    {
      return LL_I2C_MODE_AUTOEND;
    }

  return LL_I2C_MODE_SOFTEND;
}

static uint32_t choose_start_request(const os_i2c_step_desc *step)
{
  if ((step->step_flags & OS_I2C_STEP_START) == 0u)
    {
      return LL_I2C_GENERATE_NOSTARTSTOP;
    }

  return step->dir == OS_I2C_DIR_READ ?
         LL_I2C_GENERATE_START_READ :
         LL_I2C_GENERATE_START_WRITE;
}

static os_i2c_error_detail classify_nack_detail(I2C_TypeDef *i2cx,
                                                const os_i2c_step_desc *step,
                                                uint32_t bytes_fed)
{
  if ((step->step_flags & OS_I2C_STEP_START) == 0u)
    {
      return OS_I2C_ERR_NACK_DATA;
    }

  if (step->len == 0u || step->dir == OS_I2C_DIR_READ)
    {
      return OS_I2C_ERR_NACK_ADDR;
    }

  /* WRITE with START: if no byte was pushed or byte 0 is still sitting
   * un-shifted inside TXDR (TXE == 0), the NACK occurred during SLA+W.
   */
  if (bytes_fed == 0u ||
      (bytes_fed == 1u && !LL_I2C_IsActiveFlag_TXE(i2cx)))
    {
      return OS_I2C_ERR_NACK_ADDR;
    }

  return OS_I2C_ERR_NACK_DATA;
}

static os_i2c_error_detail read_and_clear_hw_error(I2C_TypeDef *i2cx)
{
  if (LL_I2C_IsActiveFlag_ARLO(i2cx))
    {
      LL_I2C_ClearFlag_ARLO(i2cx);
      return OS_I2C_ERR_ARBITRATION_LOST;
    }
  if (LL_I2C_IsActiveFlag_BERR(i2cx))
    {
      LL_I2C_ClearFlag_BERR(i2cx);
      return OS_I2C_ERR_BUS_ERROR;
    }
  if (LL_I2C_IsActiveFlag_OVR(i2cx))
    {
      LL_I2C_ClearFlag_OVR(i2cx);
      return OS_I2C_ERR_OVERRUN;
    }

  return OS_I2C_ERR_NONE;
}

#ifdef CONFIG_OS_DMA
static void stop_i2c_dma_unlocked(stm32h7_i2c_port *port,
                                  os_i2c_msg_dir dir,
                                  uint32_t len)
{
  if (dir == OS_I2C_DIR_WRITE)
    {
      (void)stm32h7_dma_stop_sync(&port->tx_dma_tok, len);
    }
  else
    {
      (void)stm32h7_dma_stop_sync(&port->rx_dma_tok, len);
    }
}
#endif

static void finish_async_locked(stm32h7_i2c_port *port,
                                I2C_TypeDef *i2cx)
{
  disable_all_i2c_irqs(i2cx);
#ifdef CONFIG_OS_DMA
  if (port->active_is_dma)
    {
      LL_I2C_DisableDMAReq_TX(i2cx);
      LL_I2C_DisableDMAReq_RX(i2cx);
      port->dma_done = false;
      port->i2c_hw_done = false;
    }
#endif
  port->xfer_active = false;
  port->active_is_dma = false;
  port->nack_pending = false;
  port->dma_stopping = false;
}

#ifdef CONFIG_OS_DMA
static void handle_i2c_dma_event(stm32h7_i2c_port *port,
                                 bool is_rx,
                                 uint32_t events)
{
  I2C_TypeDef *i2cx = port->hw_cfg->instance;
  os_result finish_status = OS_RESULT_OK;
  bool notify = false;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (!port->xfer_active || !port->active_is_dma || port->nack_pending)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  if ((is_rx && port->step.dir != OS_I2C_DIR_READ) ||
      (!is_rx && port->step.dir != OS_I2C_DIR_WRITE))
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  if ((events & STM32H7_DMA_EV_ERROR) != 0u)
    {
      os_i2c_msg_dir dma_dir = port->step.dir;
      uint32_t dma_len = port->step.len;

      finish_async_locked(port, i2cx);
      clear_all_i2c_flags(i2cx);
      finish_status = I2C_HW_ERR(OS_IO_ERROR, OS_I2C_ERR_DMA);
      notify = true;
      spin_unlock_irqrestore(&port->lock, flags);

      stop_i2c_dma_unlocked(port, dma_dir, dma_len);

      if (notify && port->family_bus != NULL)
        {
          os_i2c_backend_step_done(port->family_bus, finish_status);
        }
      return;
    }

  if ((events & STM32H7_DMA_EV_TC) == 0u)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  port->dma_done = true;
  if (is_rx)
    {
      LL_I2C_DisableDMAReq_RX(i2cx);
    }
  else
    {
      LL_I2C_DisableDMAReq_TX(i2cx);
    }

  /* Strict termination contract: complete only when BOTH DMA TC and the
   * I2C wire event (STOPF / TC / final TCR) have been observed.
   */
  if (port->i2c_hw_done)
    {
      finish_async_locked(port, i2cx);
      finish_status = OS_RESULT_OK;
      notify = true;
    }
  spin_unlock_irqrestore(&port->lock, flags);

  if (notify && port->family_bus != NULL)
    {
      os_i2c_backend_step_done(port->family_bus, finish_status);
    }
}

static void on_i2c_rx_dma_event(stm32h7_dma_listener *self, uint32_t events)
{
  stm32h7_i2c_port *port =
      OS_CONTAINER_OF(self, stm32h7_i2c_port, rx_dma_listener);
  handle_i2c_dma_event(port, true, events);
}

static void on_i2c_tx_dma_event(stm32h7_dma_listener *self, uint32_t events)
{
  stm32h7_i2c_port *port =
      OS_CONTAINER_OF(self, stm32h7_i2c_port, tx_dma_listener);
  handle_i2c_dma_event(port, false, events);
}
#endif /* CONFIG_OS_DMA */

static void stm32h7_i2c_ev_isr(os_irq_listener *self)
{
  stm32h7_i2c_port *port =
      OS_CONTAINER_OF(self, stm32h7_i2c_port, ev_irq_listener);
  I2C_TypeDef *i2cx = port->hw_cfg->instance;
  os_result finish_status = OS_RESULT_OK;
  bool notify = false;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (!port->xfer_active)
    {
      disable_all_i2c_irqs(i2cx);
      clear_all_i2c_flags(i2cx);
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  /* 1. NACK handling (flush stale TXDR byte & wait for auto-STOPF) */
  if (!port->nack_pending && LL_I2C_IsActiveFlag_NACK(i2cx))
    {
      uint32_t bytes_fed = port->xfer_idx;
      os_i2c_error_detail detail;
#ifdef CONFIG_OS_DMA
      bool stop_dma = port->active_is_dma;
      os_i2c_msg_dir dma_dir = port->step.dir;
      uint32_t dma_len = port->step.len;

      if (stop_dma && dma_dir == OS_I2C_DIR_WRITE)
        {
          uint32_t ndtr = stm32h7_dma_get_ndtr(&port->tx_dma_tok);
          bytes_fed = ndtr <= dma_len ? (dma_len - ndtr) : 0u;
        }
#endif

      detail = classify_nack_detail(i2cx, &port->step, bytes_fed);
      port->nack_result = I2C_HW_ERR(OS_IO_ERROR, detail);

#ifdef CONFIG_OS_DMA
      if (stop_dma)
        {
          /* Mask I2C IRQs/DMA reqs and guard er_isr via dma_stopping so DMA
           * drains synchronously outside the spinlock without blocking IRQs.
           */
          disable_all_i2c_irqs(i2cx);
          LL_I2C_DisableDMAReq_TX(i2cx);
          LL_I2C_DisableDMAReq_RX(i2cx);
          port->active_is_dma = false;
          port->dma_done = false;
          port->i2c_hw_done = false;
          port->nack_pending = true;
          port->dma_stopping = true;
          spin_unlock_irqrestore(&port->lock, flags);

          stop_i2c_dma_unlocked(port, dma_dir, dma_len);

          flags = spin_lock_irqsave(&port->lock);
          port->dma_stopping = false;
        }
#endif

      /* Two-step flush (TXIS then TXE) after DMA is quiesced, then clear NACKF */
      flush_txdr(i2cx);
      LL_I2C_ClearFlag_NACK(i2cx);

      if (LL_I2C_IsActiveFlag_STOP(i2cx) ||
          read_and_clear_hw_error(i2cx) != OS_I2C_ERR_NONE)
        {
          LL_I2C_ClearFlag_STOP(i2cx);
          finish_async_locked(port, i2cx);
          clear_all_i2c_flags(i2cx);
          finish_status = port->nack_result;
          notify = true;
        }
      else
        {
          /* Keep STOP + ERR enabled while hardware completes auto-STOP */
          LL_I2C_DisableIT_TX(i2cx);
          LL_I2C_DisableIT_RX(i2cx);
          LL_I2C_DisableIT_TC(i2cx);
          LL_I2C_DisableIT_NACK(i2cx);
          port->nack_pending = true;
          LL_I2C_EnableIT_STOP(i2cx);
          LL_I2C_EnableIT_ERR(i2cx);
        }

      spin_unlock_irqrestore(&port->lock, flags);
      if (notify && port->family_bus != NULL)
        {
          os_i2c_backend_step_done(port->family_bus, finish_status);
        }
      return;
    }

  /* 2. STOPF completion (normal AUTOEND or deferred NACK auto-STOP) */
  if (LL_I2C_IsActiveFlag_STOP(i2cx))
    {
      /* Drain any last RXNE byte in IRQ mode before completing */
      drain_irq_rx_locked(port, i2cx);

      LL_I2C_ClearFlag_STOP(i2cx);

      if (port->nack_pending)
        {
          finish_status = port->nack_result;
          finish_async_locked(port, i2cx);
          notify = true;
        }
#ifdef CONFIG_OS_DMA
      else if (port->active_is_dma)
        {
          port->i2c_hw_done = true;
          LL_I2C_DisableIT_STOP(i2cx);
          LL_I2C_DisableIT_TC(i2cx);
          if (port->dma_done)
            {
              finish_async_locked(port, i2cx);
              finish_status = OS_RESULT_OK;
              notify = true;
            }
        }
#endif
      else
        {
          finish_async_locked(port, i2cx);
          finish_status = OS_RESULT_OK;
          notify = true;
        }

      spin_unlock_irqrestore(&port->lock, flags);
      if (notify && port->family_bus != NULL)
        {
          os_i2c_backend_step_done(port->family_bus, finish_status);
        }
      return;
    }

  if (port->nack_pending)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  /* 3. IRQ-mode byte transfer (TXIS / RXNE) */
  if (!port->active_is_dma)
    {
      if (port->step.dir == OS_I2C_DIR_WRITE &&
          LL_I2C_IsActiveFlag_TXIS(i2cx))
        {
          if (port->xfer_idx < port->step.len)
            {
              uint8_t b = port->tx_buf != NULL ?
                          port->tx_buf[port->xfer_idx] : 0u;
              LL_I2C_TransmitData8(i2cx, b);
              port->xfer_idx++;
            }
          else
            {
              LL_I2C_DisableIT_TX(i2cx);
            }
        }
      else if (port->step.dir == OS_I2C_DIR_READ &&
               LL_I2C_IsActiveFlag_RXNE(i2cx))
        {
          uint8_t b = LL_I2C_ReceiveData8(i2cx);
          if (port->xfer_idx < port->step.len)
            {
              if (port->rx_buf != NULL)
                {
                  port->rx_buf[port->xfer_idx] = b;
                }
              port->xfer_idx++;
            }
        }
    }

  /* 4. 255-byte CR2.NBYTES reload relay (ISR.TCR) */
  if (LL_I2C_IsActiveFlag_TCR(i2cx))
    {
      if (port->hw_programmed < port->step.len)
        {
          uint32_t rem = port->step.len - port->hw_programmed;
          uint32_t chunk = rem > STM32H7_I2C_MAX_NBYTES ?
                           STM32H7_I2C_MAX_NBYTES : rem;
          uint32_t next_prog = port->hw_programmed + chunk;
          uint32_t end_mode = choose_chunk_end_mode(next_prog,
                                                    port->step.len,
                                                    port->step.step_flags);

          port->hw_programmed = next_prog;
          LL_I2C_HandleTransfer(i2cx,
                                (uint32_t)port->step.addr << 1u,
                                LL_I2C_ADDRSLAVE_7BIT,
                                chunk,
                                end_mode,
                                LL_I2C_GENERATE_NOSTARTSTOP);
          wait_tcr_cleared(i2cx);
          if (next_prog >= port->step.len && end_mode == LL_I2C_MODE_AUTOEND)
            {
              LL_I2C_DisableIT_TC(i2cx);
            }
        }
      else if ((port->step.step_flags & OS_I2C_STEP_RELOAD) != 0u)
        {
          /* Step ended in RELOAD mode for seamless NO_START / next DMA chunk:
           * drain any trailing RXNE byte, keep TCR asserted (SCL stretched low),
           * and mask TCIE until next step reloads NBYTES.
           */
          drain_irq_rx_locked(port, i2cx);
#ifdef CONFIG_OS_DMA
          if (port->active_is_dma)
            {
              port->i2c_hw_done = true;
              LL_I2C_DisableIT_TC(i2cx);
              if (port->dma_done)
                {
                  finish_async_locked(port, i2cx);
                  finish_status = OS_RESULT_OK;
                  notify = true;
                }
            }
          else
#endif
            {
              finish_async_locked(port, i2cx);
              finish_status = OS_RESULT_OK;
              notify = true;
            }
        }
    }
  /* 5. SOFTEND completion (ISR.TC before Repeated-START) */
  else if (((port->step.step_flags & (OS_I2C_STEP_STOP | OS_I2C_STEP_RELOAD)) == 0u) &&
           LL_I2C_IsActiveFlag_TC(i2cx))
    {
      drain_irq_rx_locked(port, i2cx);
#ifdef CONFIG_OS_DMA
      if (port->active_is_dma)
        {
          port->i2c_hw_done = true;
          LL_I2C_DisableIT_TC(i2cx);
          if (port->dma_done)
            {
              finish_async_locked(port, i2cx);
              finish_status = OS_RESULT_OK;
              notify = true;
            }
        }
      else
#endif
        {
          finish_async_locked(port, i2cx);
          finish_status = OS_RESULT_OK;
          notify = true;
        }
    }

  spin_unlock_irqrestore(&port->lock, flags);

  if (notify && port->family_bus != NULL)
    {
      os_i2c_backend_step_done(port->family_bus, finish_status);
    }
}

static void stm32h7_i2c_er_isr(os_irq_listener *self)
{
  stm32h7_i2c_port *port =
      OS_CONTAINER_OF(self, stm32h7_i2c_port, er_irq_listener);
  I2C_TypeDef *i2cx = port->hw_cfg->instance;
  os_i2c_error_detail detail;
  os_result finish_status;
  bool notify = false;
#ifdef CONFIG_OS_DMA
  bool was_dma = false;
  os_i2c_msg_dir dma_dir = OS_I2C_DIR_WRITE;
  uint32_t dma_len = 0u;
#endif
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (port->dma_stopping)
    {
      /* NACK handler is draining DMA outside lock and will observe HW errors */
      LL_I2C_DisableIT_ERR(i2cx);
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  detail = read_and_clear_hw_error(i2cx);
  if (!port->xfer_active)
    {
      disable_all_i2c_irqs(i2cx);
      clear_all_i2c_flags(i2cx);
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  if (detail == OS_I2C_ERR_NONE)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

#ifdef CONFIG_OS_DMA
  was_dma = port->active_is_dma;
  dma_dir = port->step.dir;
  dma_len = port->step.len;
#endif
  finish_async_locked(port, i2cx);
  clear_all_i2c_flags(i2cx);
  finish_status = I2C_HW_ERR(OS_IO_ERROR, detail);
  notify = true;
  spin_unlock_irqrestore(&port->lock, flags);

#ifdef CONFIG_OS_DMA
  if (was_dma)
    {
      stop_i2c_dma_unlocked(port, dma_dir, dma_len);
    }
#endif

  if (notify && port->family_bus != NULL)
    {
      os_i2c_backend_step_done(port->family_bus, finish_status);
    }
}

static os_result stm32h7_i2c_step_poll(os_i2c_backend *hw,
                                       const os_i2c_step_desc *step,
                                       const uint8_t *tx_buf,
                                       uint8_t *rx_buf,
                                       os_deadline deadline,
                                       const volatile bool *abort_flag)
{
  stm32h7_i2c_port *port = OS_CONTAINER_OF(hw, stm32h7_i2c_port, backend);
  I2C_TypeDef *i2cx = port->hw_cfg->instance;
  os_result res;
  uint32_t idx = 0u;
  uint32_t programmed;
  uint32_t first_chunk;
  uint32_t end_mode;
  uint32_t req;
  irqstate_t flags;

  if (step == NULL)
    {
      return I2C_HW_RES(OS_INVALID_ARGUMENT);
    }

  res = ensure_hw_ready(port);
  if (res.code != OS_OK)
    {
      return res;
    }

  flags = spin_lock_irqsave(&port->lock);
  if (port->xfer_active)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return I2C_HW_RES(OS_BUSY);
    }
  port->active_is_dma = false;
  port->xfer_active = true;
  port->nack_pending = false;
  spin_unlock_irqrestore(&port->lock, flags);

  disable_all_i2c_irqs(i2cx);
  LL_I2C_DisableDMAReq_TX(i2cx);
  LL_I2C_DisableDMAReq_RX(i2cx);
  if ((step->step_flags & OS_I2C_STEP_START) != 0u)
    {
      clear_all_i2c_flags(i2cx);
    }

  first_chunk = step->len > STM32H7_I2C_MAX_NBYTES ?
                STM32H7_I2C_MAX_NBYTES : step->len;
  programmed = first_chunk;
  end_mode = choose_chunk_end_mode(programmed, step->len, step->step_flags);
  req = choose_start_request(step);

  LL_I2C_HandleTransfer(i2cx,
                        (uint32_t)step->addr << 1u,
                        LL_I2C_ADDRSLAVE_7BIT,
                        first_chunk,
                        end_mode,
                        req);
  wait_cr2_flag_cleared(i2cx, step->step_flags);

  res = OS_RESULT_OK;
  for (;;)
    {
      os_i2c_error_detail hw_err = read_and_clear_hw_error(i2cx);
      if (hw_err != OS_I2C_ERR_NONE)
        {
          flush_txdr(i2cx);
          res = I2C_HW_ERR(OS_IO_ERROR, hw_err);
          break;
        }

      if (LL_I2C_IsActiveFlag_NACK(i2cx))
        {
          os_i2c_error_detail detail = classify_nack_detail(i2cx, step, idx);
          uint32_t stop_guard = 100000u;

          flush_txdr(i2cx);
          LL_I2C_ClearFlag_NACK(i2cx);
          while (!LL_I2C_IsActiveFlag_STOP(i2cx) && --stop_guard > 0u)
            {
              if (os_typed_deadline_expired(deadline))
                {
                  break;
                }
            }
          LL_I2C_ClearFlag_STOP(i2cx);
          res = I2C_HW_ERR(OS_IO_ERROR, detail);
          break;
        }

      if (step->dir == OS_I2C_DIR_WRITE)
        {
          if (idx < step->len && LL_I2C_IsActiveFlag_TXIS(i2cx))
            {
              LL_I2C_TransmitData8(i2cx, tx_buf != NULL ? tx_buf[idx] : 0u);
              idx++;
              continue;
            }
        }
      else
        {
          if (idx < step->len && LL_I2C_IsActiveFlag_RXNE(i2cx))
            {
              uint8_t b = LL_I2C_ReceiveData8(i2cx);
              if (rx_buf != NULL)
                {
                  rx_buf[idx] = b;
                }
              idx++;
              continue;
            }
        }

      if (LL_I2C_IsActiveFlag_TCR(i2cx))
        {
          if (programmed < step->len)
            {
              uint32_t rem = step->len - programmed;
              uint32_t chunk = rem > STM32H7_I2C_MAX_NBYTES ?
                               STM32H7_I2C_MAX_NBYTES : rem;
              programmed += chunk;
              end_mode = choose_chunk_end_mode(programmed,
                                               step->len,
                                               step->step_flags);
              LL_I2C_HandleTransfer(i2cx,
                                    (uint32_t)step->addr << 1u,
                                    LL_I2C_ADDRSLAVE_7BIT,
                                    chunk,
                                    end_mode,
                                    LL_I2C_GENERATE_NOSTARTSTOP);
              wait_tcr_cleared(i2cx);
              continue;
            }
          else if ((step->step_flags & OS_I2C_STEP_RELOAD) != 0u)
            {
              /* RELOAD step complete: drain trailing RXNE, keep TCR asserted */
              if (step->dir == OS_I2C_DIR_READ)
                {
                  while (idx < step->len && LL_I2C_IsActiveFlag_RXNE(i2cx))
                    {
                      uint8_t b = LL_I2C_ReceiveData8(i2cx);
                      if (rx_buf != NULL)
                        {
                          rx_buf[idx] = b;
                        }
                      idx++;
                    }
                }
              res = OS_RESULT_OK;
              break;
            }
        }

      if ((step->step_flags & OS_I2C_STEP_STOP) != 0u &&
          (step->step_flags & OS_I2C_STEP_RELOAD) == 0u)
        {
          if (LL_I2C_IsActiveFlag_STOP(i2cx))
            {
              if (step->dir == OS_I2C_DIR_READ)
                {
                  while (idx < step->len && LL_I2C_IsActiveFlag_RXNE(i2cx))
                    {
                      uint8_t b = LL_I2C_ReceiveData8(i2cx);
                      if (rx_buf != NULL)
                        {
                          rx_buf[idx] = b;
                        }
                      idx++;
                    }
                }
              LL_I2C_ClearFlag_STOP(i2cx);
              res = OS_RESULT_OK;
              break;
            }
        }
      else if ((step->step_flags & OS_I2C_STEP_RELOAD) == 0u)
        {
          if (LL_I2C_IsActiveFlag_TC(i2cx))
            {
              if (step->dir == OS_I2C_DIR_READ)
                {
                  while (idx < step->len && LL_I2C_IsActiveFlag_RXNE(i2cx))
                    {
                      uint8_t b = LL_I2C_ReceiveData8(i2cx);
                      if (rx_buf != NULL)
                        {
                          rx_buf[idx] = b;
                        }
                      idx++;
                    }
                }
              res = OS_RESULT_OK;
              break;
            }
        }

      if (abort_flag != NULL && *abort_flag)
        {
          res = I2C_HW_RES(OS_CANCELLED);
          break;
        }

      if (os_typed_deadline_expired(deadline))
        {
          res = I2C_HW_RES(OS_TIMEOUT);
          break;
        }
    }

  flags = spin_lock_irqsave(&port->lock);
  port->xfer_active = false;
  port->active_is_dma = false;
  spin_unlock_irqrestore(&port->lock, flags);
  return res;
}

static os_result stm32h7_i2c_step_irq(os_i2c_backend *hw,
                                      const os_i2c_step_desc *step,
                                      const uint8_t *tx_buf,
                                      uint8_t *rx_buf)
{
  stm32h7_i2c_port *port = OS_CONTAINER_OF(hw, stm32h7_i2c_port, backend);
  I2C_TypeDef *i2cx = port->hw_cfg->instance;
  os_result res;
  uint32_t first_chunk;
  uint32_t end_mode;
  uint32_t req;
  irqstate_t flags;

  if (step == NULL)
    {
      return I2C_HW_RES(OS_INVALID_ARGUMENT);
    }

  res = ensure_hw_ready(port);
  if (res.code != OS_OK)
    {
      return res;
    }

  flags = spin_lock_irqsave(&port->lock);
  if (port->xfer_active)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return I2C_HW_RES(OS_BUSY);
    }

  first_chunk = step->len > STM32H7_I2C_MAX_NBYTES ?
                STM32H7_I2C_MAX_NBYTES : step->len;
  end_mode = choose_chunk_end_mode(first_chunk, step->len, step->step_flags);
  req = choose_start_request(step);

  port->step          = *step;
  port->tx_buf        = tx_buf;
  port->rx_buf        = rx_buf;
  port->xfer_idx      = 0u;
  port->hw_programmed = first_chunk;
  port->nack_pending  = false;
  port->nack_result   = OS_RESULT_OK;
  port->active_is_dma = false;
  port->xfer_active   = true;

  disable_all_i2c_irqs(i2cx);
  LL_I2C_DisableDMAReq_TX(i2cx);
  LL_I2C_DisableDMAReq_RX(i2cx);
  if ((step->step_flags & OS_I2C_STEP_START) != 0u)
    {
      clear_all_i2c_flags(i2cx);
    }

  LL_I2C_HandleTransfer(i2cx,
                        (uint32_t)step->addr << 1u,
                        LL_I2C_ADDRSLAVE_7BIT,
                        first_chunk,
                        end_mode,
                        req);
  wait_cr2_flag_cleared(i2cx, step->step_flags);

  LL_I2C_EnableIT_ERR(i2cx);
  LL_I2C_EnableIT_NACK(i2cx);
  LL_I2C_EnableIT_STOP(i2cx);
  if (step_needs_tc_irq(step))
    {
      LL_I2C_EnableIT_TC(i2cx);
    }
  if (step->len > 0u)
    {
      if (step->dir == OS_I2C_DIR_WRITE)
        {
          LL_I2C_EnableIT_TX(i2cx);
        }
      else
        {
          LL_I2C_EnableIT_RX(i2cx);
        }
    }

  spin_unlock_irqrestore(&port->lock, flags);
  return OS_RESULT_OK;
}

#ifdef CONFIG_OS_DMA
static os_result stm32h7_i2c_step_dma(os_i2c_backend *hw,
                                      const os_i2c_step_desc *step,
                                      uintptr_t safe_dma_addr)
{
  stm32h7_i2c_port *port = OS_CONTAINER_OF(hw, stm32h7_i2c_port, backend);
  I2C_TypeDef *i2cx = port->hw_cfg->instance;
  os_result res;
  uint32_t first_chunk;
  uint32_t end_mode;
  uint32_t req;
  irqstate_t flags;

  if (step == NULL || step->len == 0u ||
      step->len > STM32H7_I2C_MAX_DMA_LEN || safe_dma_addr == 0u)
    {
      return I2C_HW_RES(OS_INVALID_ARGUMENT);
    }

  res = ensure_hw_ready(port);
  if (res.code != OS_OK)
    {
      return res;
    }

  flags = spin_lock_irqsave(&port->lock);
  if (port->xfer_active)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return I2C_HW_RES(OS_BUSY);
    }

  disable_all_i2c_irqs(i2cx);
  LL_I2C_DisableDMAReq_TX(i2cx);
  LL_I2C_DisableDMAReq_RX(i2cx);
  if ((step->step_flags & OS_I2C_STEP_START) != 0u)
    {
      clear_all_i2c_flags(i2cx);
    }

  first_chunk = step->len > STM32H7_I2C_MAX_NBYTES ?
                STM32H7_I2C_MAX_NBYTES : step->len;
  end_mode = choose_chunk_end_mode(first_chunk, step->len, step->step_flags);
  req = choose_start_request(step);

  port->step          = *step;
  port->tx_buf        = NULL;
  port->rx_buf        = NULL;
  port->xfer_idx      = 0u;
  port->hw_programmed = first_chunk;
  port->nack_pending  = false;
  port->nack_result   = OS_RESULT_OK;
  port->dma_done      = false;
  port->i2c_hw_done   = false;
  port->active_is_dma = true;
  port->xfer_active   = true;

  if (step->dir == OS_I2C_DIR_WRITE)
    {
      res = stm32h7_dma_start_oneshot(
          &port->tx_dma_tok,
          true,
          true,
          (uintptr_t)LL_I2C_DMA_GetRegAddr(i2cx, LL_I2C_DMA_REG_DATA_TRANSMIT),
          safe_dma_addr,
          step->len,
          &port->tx_dma_listener);
    }
  else
    {
      res = stm32h7_dma_start_oneshot(
          &port->rx_dma_tok,
          false,
          true,
          (uintptr_t)LL_I2C_DMA_GetRegAddr(i2cx, LL_I2C_DMA_REG_DATA_RECEIVE),
          safe_dma_addr,
          step->len,
          &port->rx_dma_listener);
    }

  if (res.code != OS_OK)
    {
      port->xfer_active = false;
      port->active_is_dma = false;
      spin_unlock_irqrestore(&port->lock, flags);
      return res;
    }

  if (step->dir == OS_I2C_DIR_WRITE)
    {
      LL_I2C_EnableDMAReq_TX(i2cx);
    }
  else
    {
      LL_I2C_EnableDMAReq_RX(i2cx);
    }

  /* Program CR2 first, wait for stale TCR/TC to clear across i2c_ker_ck
   * clock domain, and enable I2C interrupts LAST (no TCIE for <=255B AUTOEND).
   */
  LL_I2C_HandleTransfer(i2cx,
                        (uint32_t)step->addr << 1u,
                        LL_I2C_ADDRSLAVE_7BIT,
                        first_chunk,
                        end_mode,
                        req);
  wait_cr2_flag_cleared(i2cx, step->step_flags);

  LL_I2C_EnableIT_ERR(i2cx);
  LL_I2C_EnableIT_NACK(i2cx);
  LL_I2C_EnableIT_STOP(i2cx);
  if (step_needs_tc_irq(step))
    {
      LL_I2C_EnableIT_TC(i2cx);
    }

  spin_unlock_irqrestore(&port->lock, flags);
  return OS_RESULT_OK;
}
#endif /* CONFIG_OS_DMA */

static void stm32h7_i2c_abort(os_i2c_backend *hw)
{
  stm32h7_i2c_port *port = OS_CONTAINER_OF(hw, stm32h7_i2c_port, backend);
  I2C_TypeDef *i2cx = port->hw_cfg->instance;
#ifdef CONFIG_OS_DMA
  bool was_dma = false;
  os_i2c_msg_dir dma_dir = OS_I2C_DIR_WRITE;
  uint32_t dma_len = 0u;
#endif
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  disable_all_i2c_irqs(i2cx);
  LL_I2C_DisableDMAReq_TX(i2cx);
  LL_I2C_DisableDMAReq_RX(i2cx);
#ifdef CONFIG_OS_DMA
  was_dma = port->active_is_dma;
  dma_dir = port->step.dir;
  dma_len = port->step.len;
  port->dma_done = false;
  port->i2c_hw_done = false;
#endif
  port->xfer_active = false;
  port->active_is_dma = false;
  port->nack_pending = false;
  port->dma_stopping = false;
  spin_unlock_irqrestore(&port->lock, flags);

#ifdef CONFIG_OS_DMA
  if (was_dma)
    {
      stop_i2c_dma_unlocked(port, dma_dir, dma_len);
    }
#endif

  flags = spin_lock_irqsave(&port->lock);
  clear_all_i2c_flags(i2cx);

  /* RM0433 / RM0468: clearing PE=0 for >= 3 APB cycles resets I2C state machine */
  LL_I2C_Disable(i2cx);
  (void)LL_I2C_IsEnabled(i2cx);
  (void)LL_I2C_IsEnabled(i2cx);
  (void)LL_I2C_IsEnabled(i2cx);
  if (port->hw_initialized)
    {
      LL_I2C_Enable(i2cx);
    }
  spin_unlock_irqrestore(&port->lock, flags);
}

static bool stm32h7_i2c_is_bus_busy(os_i2c_backend *hw)
{
  stm32h7_i2c_port *port = OS_CONTAINER_OF(hw, stm32h7_i2c_port, backend);
  I2C_TypeDef *i2cx = port->hw_cfg->instance;
  bool scl_hi = true;
  bool sda_hi = true;

  /* Strictly read-only: never mutate/re-init controller here.
   * Check ISR.BUSY only when peripheral is initialized; GPIO input buffer
   * sampling of SCL/SDA works reliably even while PE=0.
   */
  if (port->hw_initialized && LL_I2C_IsActiveFlag_BUSY(i2cx))
    {
      return true;
    }

  if (stm32h7_gpio_read_claimed_pin(stm32h7_pin_port(port->scl_pin),
                                    stm32h7_pin_line(port->scl_pin),
                                    &scl_hi).code == OS_OK && !scl_hi)
    {
      return true;
    }

  if (stm32h7_gpio_read_claimed_pin(stm32h7_pin_port(port->sda_pin),
                                    stm32h7_pin_line(port->sda_pin),
                                    &sda_hi).code == OS_OK && !sda_hi)
    {
      return true;
    }

  return false;
}

static os_result stm32h7_i2c_recover_bus(os_i2c_backend *hw,
                                         os_deadline deadline)
{
  stm32h7_i2c_port *port = OS_CONTAINER_OF(hw, stm32h7_i2c_port, backend);
  const struct stm32h7_i2c_driver_config *cfg = port->hw_cfg;
  const struct stm32h7_rcc_config *rcc_cfg = stm32h7_find_rcc_config(port->dev);
  uint8_t scl_port = stm32h7_pin_port(port->scl_pin);
  uint8_t scl_line = stm32h7_pin_line(port->scl_pin);
  uint8_t sda_port = stm32h7_pin_port(port->sda_pin);
  uint8_t sda_line = stm32h7_pin_line(port->sda_pin);
  stm32h7_pin_spec scl_od = stm32h7_pin_spec_reconfig(
      port->scl_pin, STM32H7_PIN_MODE_OUTPUT_OD, 0u, true);
  stm32h7_pin_spec sda_od = stm32h7_pin_spec_reconfig(
      port->sda_pin, STM32H7_PIN_MODE_OUTPUT_OD, 0u, true);
  bool sda_hi = false;
  bool scl_hi = false;
  uint32_t pulse;
  os_result res;

  if (os_typed_deadline_expired(deadline))
    {
      return I2C_HW_RES(OS_TIMEOUT);
    }

  /* 1. Quiesce DMA/IRQs and disable I2C peripheral */
  stm32h7_i2c_abort(hw);
  LL_I2C_Disable(cfg->instance);

  /* 2. Switch SCL & SDA to GPIO OUTPUT_OD pre-latched HIGH (released) */
  res = stm32h7_gpio_reconfigure_claimed_pin(scl_od);
  if (res.code != OS_OK)
    {
      goto restore_af;
    }
  res = stm32h7_gpio_reconfigure_claimed_pin(sda_od);
  if (res.code != OS_OK)
    {
      goto restore_af;
    }

  up_udelay(5u);

  /* 3. UM10204 §3.1.16: emit up to 9 SCL clocks (<=100 kHz, full 5us half-periods),
   * early-exit once SDA is released HIGH (~110us worst-case total).
   */
  for (pulse = 0u; pulse < 9u; pulse++)
    {
      if (stm32h7_gpio_read_claimed_pin(sda_port,
                                        sda_line,
                                        &sda_hi).code == OS_OK && sda_hi)
        {
          break;
        }

      (void)stm32h7_gpio_write_claimed_pin(scl_port, scl_line, false);
      up_udelay(5u);
      (void)stm32h7_gpio_write_claimed_pin(scl_port, scl_line, true);
      up_udelay(5u);
    }

  /* 4. Clean STOP sequence without spurious START:
   * SCL=LOW -> 5us -> SDA=LOW -> 5us -> SCL=HIGH -> 5us -> SDA=HIGH -> 5us
   */
  (void)stm32h7_gpio_write_claimed_pin(scl_port, scl_line, false);
  up_udelay(5u);
  (void)stm32h7_gpio_write_claimed_pin(sda_port, sda_line, false);
  up_udelay(5u);
  (void)stm32h7_gpio_write_claimed_pin(scl_port, scl_line, true);
  up_udelay(5u);
  (void)stm32h7_gpio_write_claimed_pin(sda_port, sda_line, true);
  up_udelay(5u);

  (void)stm32h7_gpio_read_claimed_pin(scl_port, scl_line, &scl_hi);
  (void)stm32h7_gpio_read_claimed_pin(sda_port, sda_line, &sda_hi);

restore_af:
  /* 5. Restore SCL/SDA back to AF_OD, pulse this I2C's APB reset, re-init HAL */
  (void)stm32h7_gpio_reconfigure_claimed_pin(port->scl_pin);
  (void)stm32h7_gpio_reconfigure_claimed_pin(port->sda_pin);

  if (rcc_cfg != NULL)
    {
      (void)stm32h7_ll_bus_clock_control((uint8_t)rcc_cfg->bus_group,
                                         rcc_cfg->ll_bus_periph,
                                         true,
                                         true);
    }

  port->hw_initialized = false;
  res = init_i2c_controller(port, true);
  if (res.code != OS_OK)
    {
      return res;
    }

  if (!scl_hi || !sda_hi || LL_I2C_IsActiveFlag_BUSY(cfg->instance))
    {
      return I2C_HW_ERR(OS_IO_ERROR, OS_I2C_ERR_BUS_STUCK);
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_i2c_shutdown(os_i2c_backend *hw)
{
  stm32h7_i2c_port *port = OS_CONTAINER_OF(hw, stm32h7_i2c_port, backend);
  I2C_TypeDef *i2cx = port->hw_cfg->instance;

  /* Session-level quiesce ONLY: stop DMA/IRQs and disable PE, while keeping
   * the probed slot (port->in_use) and IRQ attachments intact for re-open.
   */
  stm32h7_i2c_abort(hw);
  LL_I2C_Disable(i2cx);
  port->hw_initialized = false;
  return OS_RESULT_OK;
}

static const os_i2c_backend_ops g_stm32h7_i2c_ops =
{
  .step_poll   = stm32h7_i2c_step_poll,
  .step_irq    = stm32h7_i2c_step_irq,
#ifdef CONFIG_OS_DMA
  .step_dma    = stm32h7_i2c_step_dma,
#else
  .step_dma    = NULL,
#endif
  .recover_bus = stm32h7_i2c_recover_bus,
  .is_bus_busy = stm32h7_i2c_is_bus_busy,
  .abort       = stm32h7_i2c_abort,
  .shutdown    = stm32h7_i2c_shutdown
};

static os_result stm32h7_i2c_probe(
    const os_device_desc *dev,
    const struct stm32h7_i2c_driver_config *cfg)
{
  const os_i2c_family_config_t *fam_cfg;
  const struct stm32h7_gpio_config *pin_cfg;
  stm32h7_i2c_port *port;
  bool ev_attached = false;
  bool er_attached = false;
  os_result res;

  if (dev == NULL || cfg == NULL || cfg->instance == NULL ||
      cfg->instance_number < 1u || cfg->instance_number > STM32H7_MAX_I2C_PORTS ||
      cfg->dnf > 15u)
    {
      return I2C_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return I2C_HW_RES(OS_UNAVAILABLE);
    }

  fam_cfg = (const os_i2c_family_config_t *)(uintptr_t)dev->family_config;
  pin_cfg = stm32h7_find_gpio_config(dev);
  if (fam_cfg == NULL || pin_cfg == NULL || pin_cfg->pins == NULL ||
      pin_cfg->pin_count < 2u ||
      !stm32h7_pin_spec_valid(pin_cfg->pins[0]) ||
      !stm32h7_pin_spec_valid(pin_cfg->pins[1]))
    {
      return I2C_HW_RES(OS_CONFIG_CONFLICT);
    }

  port = (stm32h7_i2c_port *)dev->drv_priv;
  memset(port, 0, sizeof(*port));
  port->in_use                 = true;
  port->dev                    = dev;
  port->hw_cfg                 = cfg;
  port->scl_pin                = pin_cfg->pins[0];
  port->sda_pin                = pin_cfg->pins[1];
  port->hal.Instance           = cfg->instance;
  port->backend.ops            = &g_stm32h7_i2c_ops;
  port->ev_irq_listener.on_irq = stm32h7_i2c_ev_isr;
  port->er_irq_listener.on_irq = stm32h7_i2c_er_isr;
  spin_lock_init(&port->lock);

  if (fam_cfg->dma.tx_mode > OS_TRANSPORT_DMA ||
      fam_cfg->dma.rx_mode > OS_TRANSPORT_DMA ||
      fam_cfg->dma.tx_mode != fam_cfg->dma.rx_mode)
    {
      memset(port, 0, sizeof(*port));
      return I2C_HW_RES(OS_CONFIG_CONFLICT);
    }

#ifdef CONFIG_OS_DMA
  port->rx_dma_listener.on_dma_event = on_i2c_rx_dma_event;
  port->tx_dma_listener.on_dma_event = on_i2c_tx_dma_event;
  if (fam_cfg->dma.tx_mode == OS_TRANSPORT_DMA ||
      fam_cfg->dma.rx_mode == OS_TRANSPORT_DMA)
    {
      if (stm32h7_count_resources(dev, OS_RESOURCE_DMA) < 2u)
        {
          memset(port, 0, sizeof(*port));
          return I2C_HW_RES(OS_CONFIG_CONFLICT);
        }
    }
#else
  if (fam_cfg->dma.tx_mode == OS_TRANSPORT_DMA ||
      fam_cfg->dma.rx_mode == OS_TRANSPORT_DMA)
    {
      memset(port, 0, sizeof(*port));
      return I2C_HW_RES(OS_UNSUPPORTED);
    }
#endif

  res = init_i2c_controller(port, false);
  if (res.code != OS_OK)
    {
      memset(port, 0, sizeof(*port));
      return res;
    }

  /* Leave peripheral cleanly disabled until first os_i2c_open() */
  LL_I2C_Disable(cfg->instance);
  port->hw_initialized = false;

  if (fam_cfg->dma.tx_mode != OS_TRANSPORT_POLL ||
      fam_cfg->dma.rx_mode != OS_TRANSPORT_POLL)
    {
      res = os_device_irq_attach(dev, 0u, &port->ev_irq_listener);
      if (res.code != OS_OK)
        {
          memset(port, 0, sizeof(*port));
          return res;
        }
      ev_attached = true;

      res = os_device_irq_attach(dev, 1u, &port->er_irq_listener);
      if (res.code != OS_OK)
        {
          const struct stm32h7_irq_config *ev_cfg =
              stm32h7_find_irq_config(dev, 0u);
          if (ev_cfg != NULL)
            {
              stm32h7_irq_detach(ev_cfg->irqn);
            }
          memset(port, 0, sizeof(*port));
          return res;
        }
      er_attached = true;
    }

  port->family_bus = os_i2c_backend_register(dev, &port->backend);
  if (port->family_bus == NULL)
    {
      if (er_attached)
        {
          const struct stm32h7_irq_config *er_cfg =
              stm32h7_find_irq_config(dev, 1u);
          if (er_cfg != NULL)
            {
              stm32h7_irq_detach(er_cfg->irqn);
            }
        }
      if (ev_attached)
        {
          const struct stm32h7_irq_config *ev_cfg =
              stm32h7_find_irq_config(dev, 0u);
          if (ev_cfg != NULL)
            {
              stm32h7_irq_detach(ev_cfg->irqn);
            }
        }
      memset(port, 0, sizeof(*port));
      return I2C_HW_RES(OS_CONFIG_CONFLICT);
    }

  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_i2c_driver,
                    struct stm32h7_i2c_driver_config,
                    stm32h7_i2c_priv_storage,
                    stm32h7_i2c_probe);
