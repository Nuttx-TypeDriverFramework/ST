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
#include <arch/chip/stm32h7_clock.h>
#ifdef CONFIG_OS_DMA
#  include <arch/chip/stm32h7_dma.h>
#endif
#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_i2c.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_rcc.h>
#include <arch/chip/stm32h7_syscfg.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7_dwt_wait.h>
#include <stm32h7xx_ll_i2c.h>

#include "stm32h7_bus_irq_map.h"
#ifdef CONFIG_OS_DMA
#  include "stm32h7_dma_stop_latch.h"
#endif
#include "stm32h7_res_helpers.h"

#define STM32H7_I2C_MAX_NBYTES   255u
#define STM32H7_I2C_MAX_DMA_LEN  65535u
#define I2C_STOP_RX_BIT          UINT8_C(0x01)
#define I2C_STOP_TX_BIT          UINT8_C(0x02)
#define I2C_HW_RES(c)            ((os_result){ (c), OS_DOMAIN_I2C, 0u, 0u })
#define I2C_HW_ERR(c, d)         ((os_result){ (c), OS_DOMAIN_I2C, 0u, (uint32_t)(d) })

typedef enum i2c_step_phase
{
  I2C_PHASE_IDLE           = 0u,
  I2C_PHASE_POLL           = 1u,
  I2C_PHASE_IRQ            = 2u,
  I2C_PHASE_DMA_BOTH       = 3u, /* Awaiting both DMA TC and I2C wire event */
  I2C_PHASE_DMA_WAIT_WIRE  = 4u, /* DMA TC done; awaiting STOPF / TCR / TC */
  I2C_PHASE_DMA_WAIT_DMA   = 5u, /* Wire event done; awaiting DMA TC */
  I2C_PHASE_DMA_STOPPING   = 6u, /* Unified DMA drain state (abort/error/NACK) */
  I2C_PHASE_NACK_WAIT_STOP = 7u  /* NACKF handled; awaiting auto-STOPF */
} i2c_step_phase;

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
  os_result                               stop_status;
  stm32h7_dma_stop_latch_t                stop_latch;
#endif
  const os_device_desc                   *dev;
  const struct stm32h7_i2c_driver_config *hw_cfg;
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
  i2c_step_phase                          phase;
  bool                                    hw_initialized;
#ifdef CONFIG_OS_DMA
  bool                                    stop_wait_nack_stop;
#endif
} stm32h7_i2c_port;

_Static_assert(sizeof(stm32h7_i2c_port) <= sizeof(stm32h7_i2c_priv_storage),
               "stm32h7_i2c_priv_storage too small");
_Static_assert(_Alignof(stm32h7_i2c_port) <= _Alignof(stm32h7_i2c_priv_storage),
               "stm32h7_i2c_priv_storage alignment insufficient");

static inline os_i2c_bus *i2c_owner(const stm32h7_i2c_port *port)
{
  return __atomic_load_n(&port->backend.owner, __ATOMIC_ACQUIRE);
}

#ifdef CONFIG_OS_DMA
static bool i2c_phase_is_dma(i2c_step_phase phase)
{
  return phase == I2C_PHASE_DMA_BOTH ||
         phase == I2C_PHASE_DMA_WAIT_WIRE ||
         phase == I2C_PHASE_DMA_WAIT_DMA;
}
#endif

static I2C_TypeDef *expected_i2c_instance(uint32_t instance_number)
{
  switch (instance_number)
    {
      case 1u: return I2C1;
      case 2u: return I2C2;
      case 3u: return I2C3;
      case 4u: return I2C4;
#ifdef I2C5
      case 5u: return I2C5;
#endif
      default: return NULL;
    }
}

static void wait_isr_flag_cleared(const I2C_TypeDef *i2cx, bool is_tcr)
{
  stm32h7_dwt_wait_t wait;

  stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(), 100u, 2048u);
  while ((is_tcr ? LL_I2C_IsActiveFlag_TCR(i2cx) :
                   LL_I2C_IsActiveFlag_TC(i2cx)) != 0u)
    {
      if (stm32h7_dwt_wait_expired(&wait))
        {
          break;
        }
    }
}

static void wait_cr2_flag_cleared(const I2C_TypeDef *i2cx, uint32_t step_flags)
{
  wait_isr_flag_cleared(i2cx, (step_flags & OS_I2C_STEP_START) == 0u);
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

static void i2c_drain_rxne(I2C_TypeDef *i2cx,
                           uint8_t *rx_buf,
                           uint32_t total_len,
                           uint32_t *io_idx)
{
  while (*io_idx < total_len && LL_I2C_IsActiveFlag_RXNE(i2cx))
    {
      uint8_t b = LL_I2C_ReceiveData8(i2cx);
      if (rx_buf != NULL)
        {
          rx_buf[*io_idx] = b;
        }
      (*io_idx)++;
    }
}

static void drain_irq_rx_locked(stm32h7_i2c_port *port, I2C_TypeDef *i2cx)
{
  if (port->phase == I2C_PHASE_IRQ && port->step.dir == OS_I2C_DIR_READ)
    {
      i2c_drain_rxne(i2cx, port->rx_buf, port->step.len, &port->xfer_idx);
    }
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

static uint32_t i2c_launch_step_cr2(I2C_TypeDef *i2cx,
                                    const os_i2c_step_desc *step)
{
  uint32_t first_chunk = step->len > STM32H7_I2C_MAX_NBYTES ?
                         STM32H7_I2C_MAX_NBYTES : step->len;
  uint32_t end_mode = choose_chunk_end_mode(first_chunk, step->len,
                                            step->step_flags);
  uint32_t req = choose_start_request(step);

  LL_I2C_HandleTransfer(i2cx,
                        (uint32_t)step->addr << 1u,
                        LL_I2C_ADDRSLAVE_7BIT,
                        first_chunk,
                        end_mode,
                        req);
  wait_cr2_flag_cleared(i2cx, step->step_flags);
  return first_chunk;
}

static uint32_t i2c_reload_next_chunk(I2C_TypeDef *i2cx,
                                      const os_i2c_step_desc *step,
                                      uint32_t *io_programmed)
{
  uint32_t rem = step->len - *io_programmed;
  uint32_t chunk = rem > STM32H7_I2C_MAX_NBYTES ? STM32H7_I2C_MAX_NBYTES : rem;
  uint32_t next_prog = *io_programmed + chunk;
  uint32_t end_mode = choose_chunk_end_mode(next_prog, step->len,
                                            step->step_flags);

  *io_programmed = next_prog;
  LL_I2C_HandleTransfer(i2cx,
                        (uint32_t)step->addr << 1u,
                        LL_I2C_ADDRSLAVE_7BIT,
                        chunk,
                        end_mode,
                        LL_I2C_GENERATE_NOSTARTSTOP);
  wait_isr_flag_cleared(i2cx, true);
  return end_mode;
}

static void i2c_enable_common_irqs(I2C_TypeDef *i2cx,
                                   const os_i2c_step_desc *step)
{
  LL_I2C_EnableIT_ERR(i2cx);
  LL_I2C_EnableIT_NACK(i2cx);
  LL_I2C_EnableIT_STOP(i2cx);
  if (step_needs_tc_irq(step))
    {
      LL_I2C_EnableIT_TC(i2cx);
    }
}

static uint32_t compute_fmp_mask(const stm32h7_i2c_port *port)
{
  const struct stm32h7_i2c_driver_config *cfg = port->hw_cfg;
  const stm32h7_pin_spec pins[2] = { port->scl_pin, port->sda_pin };
  uint32_t mask = 0u;
  uint32_t i;

  switch (cfg->instance_number)
    {
      case 1u: mask |= I2C_FASTMODEPLUS_I2C1; break;
      case 2u: mask |= I2C_FASTMODEPLUS_I2C2; break;
      case 3u: mask |= I2C_FASTMODEPLUS_I2C3; break;
      case 4u: mask |= I2C_FASTMODEPLUS_I2C4; break;
#if defined(I2C5) && defined(SYSCFG_PMCR_I2C5_FMP)
      case 5u: mask |= I2C_FASTMODEPLUS_I2C5; break;
#endif
      default: break;
    }

  /* PB6..PB9 carry individual SYSCFG_PMCR_I2C_PBx_FMP bits */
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
      (port->dev != NULL) ?
      (const os_i2c_family_config_t *)(uintptr_t)port->dev->family_config :
      NULL;
  irqstate_t flags;
#ifdef CONFIG_OS_DMA
  bool want_dma = false;
  os_dma_token rx_tok;
  os_dma_token tx_tok;
  os_result tok_rc = OS_RESULT_OK;
#endif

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

  if (HAL_I2C_Init(&port->hal) != HAL_OK ||
      HAL_I2CEx_ConfigAnalogFilter(
          &port->hal,
          cfg->analog_filter ? I2C_ANALOGFILTER_ENABLE :
                               I2C_ANALOGFILTER_DISABLE) != HAL_OK ||
      HAL_I2CEx_ConfigDigitalFilter(&port->hal, cfg->dnf) != HAL_OK)
    {
      return I2C_HW_RES(OS_IO_ERROR);
    }

  disable_all_i2c_irqs(cfg->instance);
  LL_I2C_DisableDMAReq_TX(cfg->instance);
  LL_I2C_DisableDMAReq_RX(cfg->instance);
  clear_all_i2c_flags(cfg->instance);

#ifdef CONFIG_OS_DMA
  memset(&rx_tok, 0, sizeof(rx_tok));
  memset(&tx_tok, 0, sizeof(tx_tok));
  if (acquire_dma &&
      fam_cfg != NULL &&
      fam_cfg->dma.tx_mode == OS_TRANSPORT_DMA &&
      fam_cfg->dma.rx_mode == OS_TRANSPORT_DMA)
    {
      want_dma = true;
      tok_rc = stm32h7_acquire_duplex_dma(port->dev, &rx_tok, &tx_tok);
    }
#else
  (void)acquire_dma;
  (void)fam_cfg;
#endif

  flags = spin_lock_irqsave(&port->lock);
#ifdef CONFIG_OS_DMA
  {
    os_status_code dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok,
                                                    &port->tx_dma_tok);
    if (dma_st != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return I2C_HW_RES(dma_st);
      }

    if (want_dma)
      {
        if (tok_rc.code != OS_OK)
          {
            spin_unlock_irqrestore(&port->lock, flags);
            return tok_rc;
          }

        port->rx_dma_tok = rx_tok;
        port->tx_dma_tok = tx_tok;
        dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok, &port->tx_dma_tok);
        if (dma_st != OS_OK)
          {
            spin_unlock_irqrestore(&port->lock, flags);
            return I2C_HW_RES(dma_st);
          }
      }
  }
#endif
  port->hw_initialized = true;
  spin_unlock_irqrestore(&port->lock, flags);
  return OS_RESULT_OK;
}

static os_result i2c_step_enter_locked(stm32h7_i2c_port *port,
                                       irqstate_t *out_flags)
{
  I2C_TypeDef *i2cx = port->hw_cfg->instance;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (port->phase != I2C_PHASE_IDLE)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return I2C_HW_RES(OS_BUSY);
    }

#ifdef CONFIG_OS_DMA
  {
    os_status_code dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok,
                                                    &port->tx_dma_tok);
    if (dma_st != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return I2C_HW_RES(dma_st);
      }
  }
#endif

  if (!port->hw_initialized)
    {
      os_result init_res;

      spin_unlock_irqrestore(&port->lock, flags);
      init_res = init_i2c_controller(port, true);
      if (init_res.code != OS_OK)
        {
          return init_res;
        }

      flags = spin_lock_irqsave(&port->lock);
      if (port->phase != I2C_PHASE_IDLE)
        {
          spin_unlock_irqrestore(&port->lock, flags);
          return I2C_HW_RES(OS_BUSY);
        }

#ifdef CONFIG_OS_DMA
      {
        os_status_code dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok,
                                                        &port->tx_dma_tok);
        if (dma_st != OS_OK)
          {
            spin_unlock_irqrestore(&port->lock, flags);
            return I2C_HW_RES(dma_st);
          }
      }
#endif
    }

  if (!LL_I2C_IsEnabled(i2cx))
    {
      LL_I2C_Enable(i2cx);
    }

  *out_flags = flags;
  return OS_RESULT_OK;
}

static os_i2c_error_detail classify_nack_detail(uint32_t isr_snap,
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

  /* WRITE with START: if no byte was pushed or byte 0 is still un-shifted
   * inside TXDR (TXE == 0), the NACK occurred during SLA+W.
   */
  if (bytes_fed == 0u || (bytes_fed == 1u && (isr_snap & I2C_ISR_TXE) == 0u))
    {
      return OS_I2C_ERR_NACK_ADDR;
    }

  return OS_I2C_ERR_NACK_DATA;
}

static os_i2c_error_detail decode_and_clear_hw_error(I2C_TypeDef *i2cx,
                                                     uint32_t isr_snap)
{
  if ((isr_snap & I2C_ISR_ARLO) != 0u)
    {
      LL_I2C_ClearFlag_ARLO(i2cx);
      return OS_I2C_ERR_ARBITRATION_LOST;
    }
  if ((isr_snap & I2C_ISR_BERR) != 0u)
    {
      LL_I2C_ClearFlag_BERR(i2cx);
      return OS_I2C_ERR_BUS_ERROR;
    }
  if ((isr_snap & I2C_ISR_OVR) != 0u)
    {
      LL_I2C_ClearFlag_OVR(i2cx);
      return OS_I2C_ERR_OVERRUN;
    }

  return OS_I2C_ERR_NONE;
}

static void finish_async_locked(stm32h7_i2c_port *port, I2C_TypeDef *i2cx)
{
  disable_all_i2c_irqs(i2cx);
#ifdef CONFIG_OS_DMA
  if (i2c_phase_is_dma(port->phase))
    {
      LL_I2C_DisableDMAReq_TX(i2cx);
      LL_I2C_DisableDMAReq_RX(i2cx);
    }
#endif
  port->phase = I2C_PHASE_IDLE;
}

static void i2c_finish_stopping_idle_locked(stm32h7_i2c_port *port)
{
  I2C_TypeDef *i2cx = port->hw_cfg->instance;

  disable_all_i2c_irqs(i2cx);
  LL_I2C_DisableDMAReq_TX(i2cx);
  LL_I2C_DisableDMAReq_RX(i2cx);
  port->phase = I2C_PHASE_IDLE;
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
}

static bool i2c_finish_nack_after_dma_locked(stm32h7_i2c_port *port,
                                             os_i2c_bus **out_bus,
                                             os_result *out_res)
{
  I2C_TypeDef *i2cx = port->hw_cfg->instance;
  uint32_t post_isr;
  bool notify = false;

  *out_bus = NULL;
  *out_res = port->nack_result;

  flush_txdr(i2cx);
  LL_I2C_ClearFlag_NACK(i2cx);

  post_isr = READ_REG(i2cx->ISR);
  if ((post_isr & I2C_ISR_STOPF) != 0u ||
      decode_and_clear_hw_error(i2cx, post_isr) != OS_I2C_ERR_NONE)
    {
      LL_I2C_ClearFlag_STOP(i2cx);
      finish_async_locked(port, i2cx);
      clear_all_i2c_flags(i2cx);
      *out_bus = i2c_owner(port);
      notify   = true;
    }
  else
    {
      LL_I2C_DisableIT_TX(i2cx);
      LL_I2C_DisableIT_RX(i2cx);
      LL_I2C_DisableIT_TC(i2cx);
      LL_I2C_DisableIT_NACK(i2cx);
      port->phase = I2C_PHASE_NACK_WAIT_STOP;
      LL_I2C_EnableIT_STOP(i2cx);
      LL_I2C_EnableIT_ERR(i2cx);
    }

  return notify;
}

#ifdef CONFIG_OS_DMA
static void stop_i2c_dma_unlocked(os_i2c_msg_dir dir,
                                  const os_dma_token *rx_snap,
                                  const os_dma_token *tx_snap,
                                  uint32_t len)
{
  if (dir == OS_I2C_DIR_WRITE)
    {
      (void)stm32h7_dma_stop_sync(tx_snap, len);
    }
  else
    {
      (void)stm32h7_dma_stop_sync(rx_snap, len);
    }
}

static void i2c_dma_stop_begin_locked(stm32h7_i2c_port *port,
                                      bool notify,
                                      os_result status,
                                      bool wait_nack_stop,
                                      os_i2c_msg_dir *out_dir,
                                      uint32_t *out_len,
                                      os_dma_token *out_rx_snap,
                                      os_dma_token *out_tx_snap)
{
  I2C_TypeDef *i2cx = port->hw_cfg->instance;

  disable_all_i2c_irqs(i2cx);
  LL_I2C_DisableDMAReq_TX(i2cx);
  LL_I2C_DisableDMAReq_RX(i2cx);
  *out_dir                  = port->step.dir;
  *out_len                  = port->step.len;
  *out_rx_snap              = port->rx_dma_tok;
  *out_tx_snap              = port->tx_dma_tok;
  port->stop_status         = status;
  port->stop_wait_nack_stop = wait_nack_stop;
  stm32h7_dma_stop_latch_begin(&port->stop_latch, notify);
  port->phase               = I2C_PHASE_DMA_STOPPING;
}

static void i2c_dma_stop_run_unlocked(stm32h7_i2c_port *port,
                                      os_i2c_msg_dir dir,
                                      uint32_t len,
                                      const os_dma_token *rx_snap,
                                      const os_dma_token *tx_snap)
{
  const os_dma_token *active_snap =
      (dir == OS_I2C_DIR_WRITE) ? tx_snap : rx_snap;
  uint8_t active_bit =
      (dir == OS_I2C_DIR_WRITE) ? I2C_STOP_TX_BIT : I2C_STOP_RX_BIT;
  os_i2c_bus *bus = NULL;
  os_result done_res = OS_RESULT_OK;
  bool do_notify = false;
  irqstate_t flags;

  stop_i2c_dma_unlocked(dir, rx_snap, tx_snap, len);

  flags = spin_lock_irqsave(&port->lock);
  if (port->phase == I2C_PHASE_DMA_STOPPING)
    {
      if (stm32h7_dma_is_drain_pending(active_snap))
        {
          stm32h7_dma_stop_latch_arm(&port->stop_latch, active_bit);
        }

      if (!stm32h7_dma_stop_latch_is_armed(&port->stop_latch))
        {
          bool want_notify = port->stop_latch.notify;

          if (port->stop_wait_nack_stop)
            {
              port->stop_wait_nack_stop = false;
              do_notify = i2c_finish_nack_after_dma_locked(
                              port, &bus, &done_res) && want_notify;
            }
          else
            {
              done_res  = port->stop_status;
              bus       = want_notify ? i2c_owner(port) : NULL;
              do_notify = want_notify;
              i2c_finish_stopping_idle_locked(port);
            }
        }
    }
  spin_unlock_irqrestore(&port->lock, flags);

  if (do_notify && bus != NULL)
    {
      os_i2c_backend_step_done(bus, done_res);
    }
}
#endif /* CONFIG_OS_DMA */

/* Shared DMA/IRQ wire-completion rendezvous for STOPF, final TCR, and TC. */
static bool i2c_complete_hw_wire_locked(stm32h7_i2c_port *port,
                                        I2C_TypeDef *i2cx,
                                        bool is_stop)
{
#ifdef CONFIG_OS_DMA
  if (port->phase == I2C_PHASE_DMA_WAIT_DMA)
    {
      return false;
    }
  if (port->phase == I2C_PHASE_DMA_BOTH)
    {
      if (is_stop)
        {
          LL_I2C_DisableIT_STOP(i2cx);
        }
      LL_I2C_DisableIT_TC(i2cx);
      port->phase = I2C_PHASE_DMA_WAIT_DMA;
      return false;
    }
#else
  (void)is_stop;
#endif

  finish_async_locked(port, i2cx);
  return true;
}

#ifdef CONFIG_OS_DMA
static void handle_i2c_dma_event(stm32h7_i2c_port *port,
                                 bool is_rx,
                                 uint32_t events)
{
  I2C_TypeDef *i2cx = port->hw_cfg->instance;
  os_i2c_bus *bus = NULL;
  bool notify = false;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (stm32h7_dma_is_event_stale(is_rx ? &port->rx_dma_tok
                                       : &port->tx_dma_tok))
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  if (port->phase == I2C_PHASE_DMA_STOPPING)
    {
      uint8_t bit = is_rx ? I2C_STOP_RX_BIT : I2C_STOP_TX_BIT;
      if ((events & (STM32H7_DMA_EV_ERROR | STM32H7_DMA_EV_TC)) != 0u &&
          stm32h7_dma_stop_latch_complete_bit(&port->stop_latch, bit))
        {
          bool want_notify = port->stop_latch.notify;
          os_result done_res = OS_RESULT_OK;

          if (port->stop_wait_nack_stop)
            {
              port->stop_wait_nack_stop = false;
              notify = i2c_finish_nack_after_dma_locked(
                           port, &bus, &done_res) && want_notify;
            }
          else
            {
              done_res = port->stop_status;
              bus      = want_notify ? i2c_owner(port) : NULL;
              notify   = want_notify;
              i2c_finish_stopping_idle_locked(port);
            }

          spin_unlock_irqrestore(&port->lock, flags);
          if (notify && bus != NULL)
            {
              os_i2c_backend_step_done(bus, done_res);
            }
          return;
        }

      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  if (port->phase != I2C_PHASE_DMA_BOTH &&
      port->phase != I2C_PHASE_DMA_WAIT_DMA)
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
      os_i2c_msg_dir dma_dir;
      uint32_t dma_len;
      os_dma_token rx_snap;
      os_dma_token tx_snap;

      i2c_dma_stop_begin_locked(port, true,
                                I2C_HW_ERR(OS_IO_ERROR, OS_I2C_ERR_DMA),
                                false, &dma_dir, &dma_len,
                                &rx_snap, &tx_snap);
      spin_unlock_irqrestore(&port->lock, flags);
      i2c_dma_stop_run_unlocked(port, dma_dir, dma_len, &rx_snap, &tx_snap);
      return;
    }

  if ((events & STM32H7_DMA_EV_TC) == 0u)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  if (is_rx)
    {
      LL_I2C_DisableDMAReq_RX(i2cx);
    }
  else
    {
      LL_I2C_DisableDMAReq_TX(i2cx);
    }

  if (port->phase == I2C_PHASE_DMA_WAIT_DMA)
    {
      finish_async_locked(port, i2cx);
      bus    = i2c_owner(port);
      notify = true;
    }
  else
    {
      port->phase = I2C_PHASE_DMA_WAIT_WIRE;
    }
  spin_unlock_irqrestore(&port->lock, flags);

  if (notify && bus != NULL)
    {
      os_i2c_backend_step_done(bus, OS_RESULT_OK);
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

static void i2c_ev_handle_nack(stm32h7_i2c_port *port,
                               uint32_t isr_snap,
                               irqstate_t flags)
{
  os_i2c_bus *bus = NULL;
  uint32_t bytes_fed = port->xfer_idx;
  os_result nack_res;
  bool notify = false;
#ifdef CONFIG_OS_DMA
  bool stop_dma = i2c_phase_is_dma(port->phase);

  if (stop_dma && port->step.dir == OS_I2C_DIR_WRITE)
    {
      uint32_t ndtr = stm32h7_dma_get_ndtr(&port->tx_dma_tok);
      bytes_fed = ndtr <= port->step.len ? (port->step.len - ndtr) : 0u;
    }
#endif

  nack_res = I2C_HW_ERR(OS_IO_ERROR,
                        classify_nack_detail(isr_snap, &port->step, bytes_fed));
  port->nack_result = nack_res;

#ifdef CONFIG_OS_DMA
  if (stop_dma)
    {
      os_i2c_msg_dir dma_dir;
      uint32_t dma_len;
      os_dma_token rx_snap;
      os_dma_token tx_snap;

      i2c_dma_stop_begin_locked(port, true, nack_res, true,
                                &dma_dir, &dma_len, &rx_snap, &tx_snap);
      spin_unlock_irqrestore(&port->lock, flags);
      i2c_dma_stop_run_unlocked(port, dma_dir, dma_len, &rx_snap, &tx_snap);
      return;
    }
#endif

  notify = i2c_finish_nack_after_dma_locked(port, &bus, &nack_res);
  spin_unlock_irqrestore(&port->lock, flags);
  if (notify && bus != NULL)
    {
      os_i2c_backend_step_done(bus, nack_res);
    }
}

static bool i2c_ev_handle_data_and_tc_locked(stm32h7_i2c_port *port,
                                             I2C_TypeDef *i2cx,
                                             uint32_t isr_snap)
{
  if (port->phase == I2C_PHASE_IRQ)
    {
      if (port->step.dir == OS_I2C_DIR_WRITE &&
          (isr_snap & I2C_ISR_TXIS) != 0u)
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
               (isr_snap & I2C_ISR_RXNE) != 0u)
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

  if ((isr_snap & I2C_ISR_TCR) != 0u)
    {
      if (port->hw_programmed < port->step.len)
        {
          uint32_t end_mode = i2c_reload_next_chunk(i2cx, &port->step,
                                                    &port->hw_programmed);
          if (port->hw_programmed >= port->step.len &&
              end_mode == LL_I2C_MODE_AUTOEND)
            {
              LL_I2C_DisableIT_TC(i2cx);
            }
          return false;
        }
      if ((port->step.step_flags & OS_I2C_STEP_RELOAD) != 0u)
        {
          drain_irq_rx_locked(port, i2cx);
          return i2c_complete_hw_wire_locked(port, i2cx, false);
        }
      return false;
    }

  if (((port->step.step_flags & (OS_I2C_STEP_STOP | OS_I2C_STEP_RELOAD)) == 0u) &&
      (isr_snap & I2C_ISR_TC) != 0u)
    {
      drain_irq_rx_locked(port, i2cx);
      return i2c_complete_hw_wire_locked(port, i2cx, false);
    }

  return false;
}

static void i2c_abort_on_hw_error(stm32h7_i2c_port *port,
                                  os_i2c_error_detail detail,
                                  irqstate_t flags)
{
  I2C_TypeDef *i2cx = port->hw_cfg->instance;
  os_i2c_bus *bus;

#ifdef CONFIG_OS_DMA
  if (i2c_phase_is_dma(port->phase))
    {
      os_i2c_msg_dir dma_dir;
      uint32_t dma_len;
      os_dma_token rx_snap;
      os_dma_token tx_snap;

      i2c_dma_stop_begin_locked(port, true,
                                I2C_HW_ERR(OS_IO_ERROR, detail), false,
                                &dma_dir, &dma_len, &rx_snap, &tx_snap);
      spin_unlock_irqrestore(&port->lock, flags);
      i2c_dma_stop_run_unlocked(port, dma_dir, dma_len, &rx_snap, &tx_snap);
      return;
    }
#endif

  bus = i2c_owner(port);
  finish_async_locked(port, i2cx);
  clear_all_i2c_flags(i2cx);
  spin_unlock_irqrestore(&port->lock, flags);

  if (bus != NULL)
    {
      os_i2c_backend_step_done(bus, I2C_HW_ERR(OS_IO_ERROR, detail));
    }
}

static void stm32h7_i2c_ev_isr(os_irq_listener *self)
{
  stm32h7_i2c_port *port =
      OS_CONTAINER_OF(self, stm32h7_i2c_port, ev_irq_listener);
  I2C_TypeDef *i2cx = port->hw_cfg->instance;
  os_i2c_bus *bus;
  os_result finish_status = OS_RESULT_OK;
  os_i2c_error_detail hw_err;
  uint32_t isr_snap;
  bool notify = false;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (port->phase == I2C_PHASE_POLL ||
      port->phase == I2C_PHASE_DMA_STOPPING)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  if (port->phase == I2C_PHASE_IDLE)
    {
      disable_all_i2c_irqs(i2cx);
      clear_all_i2c_flags(i2cx);
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  /* Single atomic I2C->ISR snapshot (RM0468 §49.4.12): NACK / HW errors MUST
   * be inspected from the exact same snapshot before STOPF / TCR / TC so a
   * concurrent NACK + auto-STOP can never complete with OS_OK.
   */
  isr_snap = READ_REG(i2cx->ISR);
  bus = i2c_owner(port);

  hw_err = decode_and_clear_hw_error(i2cx, isr_snap);
  if (hw_err != OS_I2C_ERR_NONE)
    {
      i2c_abort_on_hw_error(port, hw_err, flags);
      return;
    }

  if (port->phase != I2C_PHASE_NACK_WAIT_STOP &&
      (isr_snap & I2C_ISR_NACKF) != 0u)
    {
      i2c_ev_handle_nack(port, isr_snap, flags);
      return;
    }

  if ((isr_snap & I2C_ISR_STOPF) != 0u)
    {
      drain_irq_rx_locked(port, i2cx);
      LL_I2C_ClearFlag_STOP(i2cx);
      if (port->phase == I2C_PHASE_NACK_WAIT_STOP)
        {
          finish_status = port->nack_result;
          finish_async_locked(port, i2cx);
          notify = true;
        }
      else
        {
          notify = i2c_complete_hw_wire_locked(port, i2cx, true);
        }
    }
  else if (port->phase != I2C_PHASE_NACK_WAIT_STOP)
    {
      notify = i2c_ev_handle_data_and_tc_locked(port, i2cx, isr_snap);
    }

  spin_unlock_irqrestore(&port->lock, flags);
  if (notify && bus != NULL)
    {
      os_i2c_backend_step_done(bus, finish_status);
    }
}

static void stm32h7_i2c_er_isr(os_irq_listener *self)
{
  stm32h7_i2c_port *port =
      OS_CONTAINER_OF(self, stm32h7_i2c_port, er_irq_listener);
  I2C_TypeDef *i2cx = port->hw_cfg->instance;
  os_i2c_error_detail detail;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (port->phase == I2C_PHASE_POLL ||
      port->phase == I2C_PHASE_DMA_STOPPING)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  detail = decode_and_clear_hw_error(i2cx, READ_REG(i2cx->ISR));
  if (port->phase == I2C_PHASE_IDLE)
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

  i2c_abort_on_hw_error(port, detail, flags);
}

static os_result i2c_poll_handle_nack(I2C_TypeDef *i2cx,
                                      uint32_t isr_snap,
                                      const os_i2c_step_desc *step,
                                      uint32_t idx,
                                      os_deadline deadline)
{
  os_i2c_error_detail detail = classify_nack_detail(isr_snap, step, idx);
  stm32h7_dwt_wait_t wait;

  flush_txdr(i2cx);
  LL_I2C_ClearFlag_NACK(i2cx);
  stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(), 2000u, 100000u);
  while (!LL_I2C_IsActiveFlag_STOP(i2cx))
    {
      if (os_typed_deadline_expired(deadline) || stm32h7_dwt_wait_expired(&wait))
        {
          break;
        }
    }
  LL_I2C_ClearFlag_STOP(i2cx);
  return I2C_HW_ERR(OS_IO_ERROR, detail);
}

static bool i2c_poll_step_once(I2C_TypeDef *i2cx,
                               const os_i2c_step_desc *step,
                               const uint8_t *tx_buf,
                               uint8_t *rx_buf,
                               os_deadline deadline,
                               uint32_t *io_idx,
                               uint32_t *io_programmed,
                               os_result *out_res)
{
  /* Single atomic I2C->ISR snapshot (RM0468 §49.4.12): check errors & NACKF
   * BEFORE STOPF / TCR / TC so preemption cannot hide NACK behind auto-STOPF.
   */
  uint32_t isr_snap = READ_REG(i2cx->ISR);
  os_i2c_error_detail hw_err = decode_and_clear_hw_error(i2cx, isr_snap);

  if (hw_err != OS_I2C_ERR_NONE)
    {
      flush_txdr(i2cx);
      *out_res = I2C_HW_ERR(OS_IO_ERROR, hw_err);
      return true;
    }

  if ((isr_snap & I2C_ISR_NACKF) != 0u)
    {
      *out_res = i2c_poll_handle_nack(i2cx, isr_snap, step, *io_idx, deadline);
      return true;
    }

  if (step->dir == OS_I2C_DIR_WRITE && *io_idx < step->len &&
      (isr_snap & I2C_ISR_TXIS) != 0u)
    {
      LL_I2C_TransmitData8(i2cx, tx_buf != NULL ? tx_buf[*io_idx] : 0u);
      (*io_idx)++;
      return false;
    }

  if (step->dir == OS_I2C_DIR_READ && *io_idx < step->len &&
      (isr_snap & I2C_ISR_RXNE) != 0u)
    {
      uint8_t b = LL_I2C_ReceiveData8(i2cx);
      if (rx_buf != NULL)
        {
          rx_buf[*io_idx] = b;
        }
      (*io_idx)++;
      return false;
    }

  if ((isr_snap & I2C_ISR_TCR) != 0u)
    {
      if (*io_programmed < step->len)
        {
          (void)i2c_reload_next_chunk(i2cx, step, io_programmed);
          return false;
        }
      if ((step->step_flags & OS_I2C_STEP_RELOAD) != 0u)
        {
          if (step->dir == OS_I2C_DIR_READ)
            {
              i2c_drain_rxne(i2cx, rx_buf, step->len, io_idx);
            }
          *out_res = OS_RESULT_OK;
          return true;
        }
    }

  if ((step->step_flags & OS_I2C_STEP_RELOAD) == 0u)
    {
      bool want_stop = (step->step_flags & OS_I2C_STEP_STOP) != 0u;
      if ((want_stop && (isr_snap & I2C_ISR_STOPF) != 0u) ||
          (!want_stop && (isr_snap & I2C_ISR_TC) != 0u))
        {
          if (step->dir == OS_I2C_DIR_READ)
            {
              i2c_drain_rxne(i2cx, rx_buf, step->len, io_idx);
            }
          if (want_stop)
            {
              LL_I2C_ClearFlag_STOP(i2cx);
            }
          *out_res = OS_RESULT_OK;
          return true;
        }
    }

  return false;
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
  uint32_t idx = 0u;
  uint32_t programmed;
  os_result res;
  irqstate_t flags;

  if (step == NULL)
    {
      return I2C_HW_RES(OS_INVALID_ARGUMENT);
    }

  res = i2c_step_enter_locked(port, &flags);
  if (res.code != OS_OK)
    {
      return res;
    }

  disable_all_i2c_irqs(i2cx);
  LL_I2C_DisableDMAReq_TX(i2cx);
  LL_I2C_DisableDMAReq_RX(i2cx);
  __DSB();
  port->phase = I2C_PHASE_POLL;
  spin_unlock_irqrestore(&port->lock, flags);

  if ((step->step_flags & OS_I2C_STEP_START) != 0u)
    {
      clear_all_i2c_flags(i2cx);
    }

  programmed = i2c_launch_step_cr2(i2cx, step);
  res = OS_RESULT_OK;

  for (;;)
    {
      uint32_t prev_idx = idx;
      uint32_t prev_prog = programmed;

      if (i2c_poll_step_once(i2cx, step, tx_buf, rx_buf, deadline,
                             &idx, &programmed, &res))
        {
          break;
        }

      if (idx == prev_idx && programmed == prev_prog)
        {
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
    }

  flags = spin_lock_irqsave(&port->lock);
  port->phase = I2C_PHASE_IDLE;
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
  irqstate_t flags;

  if (step == NULL)
    {
      return I2C_HW_RES(OS_INVALID_ARGUMENT);
    }

  res = i2c_step_enter_locked(port, &flags);
  if (res.code != OS_OK)
    {
      return res;
    }

  disable_all_i2c_irqs(i2cx);
  LL_I2C_DisableDMAReq_TX(i2cx);
  LL_I2C_DisableDMAReq_RX(i2cx);
  if ((step->step_flags & OS_I2C_STEP_START) != 0u)
    {
      clear_all_i2c_flags(i2cx);
    }

  port->step        = *step;
  port->tx_buf      = tx_buf;
  port->rx_buf      = rx_buf;
  port->xfer_idx    = 0u;
  port->nack_result = OS_RESULT_OK;
  port->phase       = I2C_PHASE_IRQ;

  port->hw_programmed = i2c_launch_step_cr2(i2cx, step);
  i2c_enable_common_irqs(i2cx, step);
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
  bool is_write;
  os_result res;
  irqstate_t flags;

  if (step == NULL || step->len == 0u ||
      step->len > STM32H7_I2C_MAX_DMA_LEN || safe_dma_addr == 0u)
    {
      return I2C_HW_RES(OS_INVALID_ARGUMENT);
    }

  is_write = (step->dir == OS_I2C_DIR_WRITE);

  res = i2c_step_enter_locked(port, &flags);
  if (res.code != OS_OK)
    {
      return res;
    }

  disable_all_i2c_irqs(i2cx);
  LL_I2C_DisableDMAReq_TX(i2cx);
  LL_I2C_DisableDMAReq_RX(i2cx);
  if ((step->step_flags & OS_I2C_STEP_START) != 0u)
    {
      clear_all_i2c_flags(i2cx);
    }

  port->step        = *step;
  port->tx_buf      = NULL;
  port->rx_buf      = NULL;
  port->xfer_idx    = 0u;
  port->nack_result = OS_RESULT_OK;
  port->phase       = I2C_PHASE_DMA_BOTH;

  res = stm32h7_dma_start_oneshot(
      is_write ? &port->tx_dma_tok : &port->rx_dma_tok,
      is_write,
      true,
      (uintptr_t)LL_I2C_DMA_GetRegAddr(
          i2cx,
          is_write ? LL_I2C_DMA_REG_DATA_TRANSMIT :
                     LL_I2C_DMA_REG_DATA_RECEIVE),
      safe_dma_addr,
      step->len,
      is_write ? &port->tx_dma_listener : &port->rx_dma_listener);
  if (res.code != OS_OK)
    {
      port->phase = I2C_PHASE_IDLE;
      spin_unlock_irqrestore(&port->lock, flags);
      return res;
    }

  if (is_write)
    {
      LL_I2C_EnableDMAReq_TX(i2cx);
    }
  else
    {
      LL_I2C_EnableDMAReq_RX(i2cx);
    }

  port->hw_programmed = i2c_launch_step_cr2(i2cx, step);
  i2c_enable_common_irqs(i2cx, step);
  spin_unlock_irqrestore(&port->lock, flags);
  return OS_RESULT_OK;
}
#endif /* CONFIG_OS_DMA */

static void stm32h7_i2c_abort(os_i2c_backend *hw)
{
  stm32h7_i2c_port *port = OS_CONTAINER_OF(hw, stm32h7_i2c_port, backend);
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);

#ifdef CONFIG_OS_DMA
  if (i2c_phase_is_dma(port->phase))
    {
      os_i2c_msg_dir dma_dir;
      uint32_t dma_len;
      os_dma_token rx_snap;
      os_dma_token tx_snap;

      i2c_dma_stop_begin_locked(port, false, OS_RESULT_OK, false,
                                &dma_dir, &dma_len, &rx_snap, &tx_snap);
      spin_unlock_irqrestore(&port->lock, flags);
      i2c_dma_stop_run_unlocked(port, dma_dir, dma_len, &rx_snap, &tx_snap);
      return;
    }

  if (port->phase == I2C_PHASE_DMA_STOPPING)
    {
      stm32h7_dma_stop_latch_suppress(&port->stop_latch);
      port->stop_wait_nack_stop = false;
      if (!up_interrupt_context())
        {
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
          os_deadline dl = OS_DEADLINE_MS(20u);

          while (port->phase == I2C_PHASE_DMA_STOPPING &&
                 !os_typed_deadline_expired(dl))
            {
              spin_unlock_irqrestore(&port->lock, flags);
              os_typed_sleep_us(100u);
              flags = spin_lock_irqsave(&port->lock);
            }
#endif
          if (port->phase == I2C_PHASE_DMA_STOPPING &&
              stm32h7_dma_stop_latch_is_armed(&port->stop_latch))
            {
              uint8_t snap_mask = port->stop_latch.pending_mask;
              uint16_t snap_gen = port->stop_latch.gen;
              os_dma_token rx_snap = port->rx_dma_tok;
              os_dma_token tx_snap = port->tx_dma_tok;

              spin_unlock_irqrestore(&port->lock, flags);
              if ((snap_mask & I2C_STOP_TX_BIT) != 0u)
                {
                  (void)stm32h7_dma_stop_sync(&tx_snap, 0u);
                }
              if ((snap_mask & I2C_STOP_RX_BIT) != 0u)
                {
                  (void)stm32h7_dma_stop_sync(&rx_snap, 0u);
                }

              flags = spin_lock_irqsave(&port->lock);
              if (port->phase == I2C_PHASE_DMA_STOPPING &&
                  stm32h7_dma_stop_latch_is_armed(&port->stop_latch) &&
                  port->stop_latch.gen == snap_gen)
                {
                  if ((snap_mask & I2C_STOP_RX_BIT) != 0u &&
                      !stm32h7_dma_is_drain_pending(&rx_snap))
                    {
                      (void)stm32h7_dma_stop_latch_complete_bit(
                          &port->stop_latch, I2C_STOP_RX_BIT);
                    }
                  if ((snap_mask & I2C_STOP_TX_BIT) != 0u &&
                      !stm32h7_dma_is_drain_pending(&tx_snap))
                    {
                      (void)stm32h7_dma_stop_latch_complete_bit(
                          &port->stop_latch, I2C_STOP_TX_BIT);
                    }
                  if (!stm32h7_dma_stop_latch_is_armed(&port->stop_latch))
                    {
                      i2c_finish_stopping_idle_locked(port);
                    }
                }
            }
        }
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }
#endif /* CONFIG_OS_DMA */

  i2c_finish_stopping_idle_locked(port);
  spin_unlock_irqrestore(&port->lock, flags);
}

static bool stm32h7_i2c_is_bus_busy(os_i2c_backend *hw)
{
  stm32h7_i2c_port *port = OS_CONTAINER_OF(hw, stm32h7_i2c_port, backend);
  I2C_TypeDef *i2cx = port->hw_cfg->instance;
  bool hw_busy;
  bool scl_hi = true;
  bool sda_hi = true;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  hw_busy = port->hw_initialized && (LL_I2C_IsActiveFlag_BUSY(i2cx) != 0u);
  spin_unlock_irqrestore(&port->lock, flags);

  if (hw_busy)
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

static os_result i2c_bitbang_9clocks_stop(uint8_t scl_port, uint8_t scl_line,
                                          uint8_t sda_port, uint8_t sda_line,
                                          os_deadline deadline,
                                          const volatile bool *abort_flag,
                                          bool *out_scl_hi, bool *out_sda_hi)
{
  bool sda_hi = false;
  uint32_t pulse;

  up_udelay(5u);

  /* UM10204 §3.1.16: emit up to 9 SCL clocks (<= 100 kHz, 5 us half-periods) */
  for (pulse = 0u; pulse < 9u; pulse++)
    {
      if (abort_flag != NULL && __atomic_load_n(abort_flag, __ATOMIC_ACQUIRE))
        {
          return I2C_HW_RES(OS_CANCELLED);
        }
      if (os_typed_deadline_expired(deadline))
        {
          return I2C_HW_RES(OS_TIMEOUT);
        }
      if (stm32h7_gpio_read_claimed_pin(sda_port, sda_line,
                                        &sda_hi).code == OS_OK && sda_hi)
        {
          break;
        }
      (void)stm32h7_gpio_write_claimed_pin(scl_port, scl_line, false);
      up_udelay(5u);
      (void)stm32h7_gpio_write_claimed_pin(scl_port, scl_line, true);
      up_udelay(5u);
    }

  if (abort_flag != NULL && __atomic_load_n(abort_flag, __ATOMIC_ACQUIRE))
    {
      return I2C_HW_RES(OS_CANCELLED);
    }
  if (os_typed_deadline_expired(deadline))
    {
      return I2C_HW_RES(OS_TIMEOUT);
    }

  /* Clean STOP without spurious START */
  (void)stm32h7_gpio_write_claimed_pin(scl_port, scl_line, false);
  up_udelay(5u);
  (void)stm32h7_gpio_write_claimed_pin(sda_port, sda_line, false);
  up_udelay(5u);
  (void)stm32h7_gpio_write_claimed_pin(scl_port, scl_line, true);
  up_udelay(5u);
  (void)stm32h7_gpio_write_claimed_pin(sda_port, sda_line, true);
  up_udelay(5u);

  (void)stm32h7_gpio_read_claimed_pin(scl_port, scl_line, out_scl_hi);
  (void)stm32h7_gpio_read_claimed_pin(sda_port, sda_line, out_sda_hi);
  return OS_RESULT_OK;
}

static os_result stm32h7_i2c_recover_bus(os_i2c_backend *hw,
                                         os_deadline deadline,
                                         const volatile bool *abort_flag)
{
  stm32h7_i2c_port *port = OS_CONTAINER_OF(hw, stm32h7_i2c_port, backend);
  const struct stm32h7_i2c_driver_config *cfg = port->hw_cfg;
  const struct stm32h7_rcc_config *rcc_cfg = stm32h7_find_rcc_config(port->dev);
  stm32h7_pin_spec scl_od = stm32h7_pin_spec_reconfig(
      port->scl_pin, STM32H7_PIN_MODE_OUTPUT_OD, 0u, true);
  stm32h7_pin_spec sda_od = stm32h7_pin_spec_reconfig(
      port->sda_pin, STM32H7_PIN_MODE_OUTPUT_OD, 0u, true);
  bool scl_hi = false;
  bool sda_hi = false;
  os_result gpio_res;
  os_result bitbang_res = OS_RESULT_OK;
  os_result restore_res;
  os_result init_res;
  irqstate_t flags;

  if (abort_flag != NULL && __atomic_load_n(abort_flag, __ATOMIC_ACQUIRE))
    {
      return I2C_HW_RES(OS_CANCELLED);
    }

  if (os_typed_deadline_expired(deadline))
    {
      return I2C_HW_RES(OS_TIMEOUT);
    }

  stm32h7_i2c_abort(hw);

  flags = spin_lock_irqsave(&port->lock);
  if (port->phase != I2C_PHASE_IDLE)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return I2C_HW_RES(OS_BUSY);
    }

#ifdef CONFIG_OS_DMA
  {
    os_status_code dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok,
                                                    &port->tx_dma_tok);
    if (dma_st != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return I2C_HW_RES(dma_st);
      }
  }
#endif

  port->hw_initialized = false;
  LL_I2C_Disable(cfg->instance);
  spin_unlock_irqrestore(&port->lock, flags);

  gpio_res = stm32h7_gpio_reconfigure_claimed_pin(scl_od);
  if (gpio_res.code == OS_OK)
    {
      gpio_res = stm32h7_gpio_reconfigure_claimed_pin(sda_od);
    }

  if (gpio_res.code == OS_OK)
    {
      bitbang_res = i2c_bitbang_9clocks_stop(stm32h7_pin_port(port->scl_pin),
                                             stm32h7_pin_line(port->scl_pin),
                                             stm32h7_pin_port(port->sda_pin),
                                             stm32h7_pin_line(port->sda_pin),
                                             deadline, abort_flag,
                                             &scl_hi, &sda_hi);
    }

  /* Single epilogue: always restore AF muxes, clear hw_initialized locked,
   * pulse RCC reset, and re-initialize controller.
   */
  restore_res = stm32h7_gpio_reconfigure_claimed_pin(port->scl_pin);
  if (gpio_res.code == OS_OK)
    {
      gpio_res = restore_res;
    }
  restore_res = stm32h7_gpio_reconfigure_claimed_pin(port->sda_pin);
  if (gpio_res.code == OS_OK)
    {
      gpio_res = restore_res;
    }

  flags = spin_lock_irqsave(&port->lock);
  port->hw_initialized = false;
  spin_unlock_irqrestore(&port->lock, flags);

  if (rcc_cfg != NULL)
    {
      (void)stm32h7_ll_bus_clock_control((uint8_t)rcc_cfg->bus_group,
                                         rcc_cfg->ll_bus_periph,
                                         true, true);
    }

  init_res = init_i2c_controller(port, true);
  if (bitbang_res.code != OS_OK)
    {
      return bitbang_res;
    }

  if (init_res.code != OS_OK)
    {
      return init_res;
    }

  if (gpio_res.code != OS_OK)
    {
      return gpio_res;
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
  irqstate_t flags;

  stm32h7_i2c_abort(hw);

#ifdef CONFIG_OS_DMA
  {
    os_dma_token rx_snap;
    os_dma_token tx_snap;
    bool was_stopping;
    uint16_t snap_gen = 0u;

    flags = spin_lock_irqsave(&port->lock);
    rx_snap      = port->rx_dma_tok;
    tx_snap      = port->tx_dma_tok;
    was_stopping = (port->phase == I2C_PHASE_DMA_STOPPING);
    if (was_stopping)
      {
        stm32h7_dma_stop_latch_suppress(&port->stop_latch);
        port->stop_wait_nack_stop = false;
        snap_gen = port->stop_latch.gen;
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
        port->phase == I2C_PHASE_DMA_STOPPING &&
        stm32h7_dma_stop_latch_is_armed(&port->stop_latch) &&
        port->stop_latch.gen == snap_gen)
      {
        uint8_t cur_mask = port->stop_latch.pending_mask;

        if ((cur_mask & I2C_STOP_RX_BIT) != 0u &&
            rx_snap.provider != NULL &&
            !stm32h7_dma_is_drain_pending(&rx_snap))
          {
            (void)stm32h7_dma_stop_latch_complete_bit(&port->stop_latch,
                                                      I2C_STOP_RX_BIT);
          }
        if ((cur_mask & I2C_STOP_TX_BIT) != 0u &&
            tx_snap.provider != NULL &&
            !stm32h7_dma_is_drain_pending(&tx_snap))
          {
            (void)stm32h7_dma_stop_latch_complete_bit(&port->stop_latch,
                                                      I2C_STOP_TX_BIT);
          }
        if (!stm32h7_dma_stop_latch_is_armed(&port->stop_latch))
          {
            i2c_finish_stopping_idle_locked(port);
          }
      }

    if (port->phase == I2C_PHASE_DMA_STOPPING ||
        stm32h7_dma_pair_status(&rx_snap, &tx_snap) != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return I2C_HW_RES(OS_BUSY);
      }

    memset(&port->rx_dma_tok, 0, sizeof(port->rx_dma_tok));
    memset(&port->tx_dma_tok, 0, sizeof(port->tx_dma_tok));
    LL_I2C_Disable(i2cx);
    port->hw_initialized = false;
    spin_unlock_irqrestore(&port->lock, flags);
  }
#else
  flags = spin_lock_irqsave(&port->lock);
  LL_I2C_Disable(i2cx);
  port->hw_initialized = false;
  spin_unlock_irqrestore(&port->lock, flags);
#endif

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

static os_result i2c_validate_probe_resources(
    const os_device_desc *dev,
    const struct stm32h7_i2c_driver_config *cfg,
    const os_i2c_family_config_t *fam_cfg)
{
  if (fam_cfg->dma.tx_mode > OS_TRANSPORT_DMA ||
      fam_cfg->dma.rx_mode > OS_TRANSPORT_DMA ||
      fam_cfg->dma.tx_mode != fam_cfg->dma.rx_mode)
    {
      return I2C_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (fam_cfg->dma.tx_mode != OS_TRANSPORT_POLL)
    {
      IRQn_Type ev_irqn;
      IRQn_Type er_irqn;
      if (stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 2u ||
          !stm32h7_periph_expected_irqn((uintptr_t)cfg->instance,
                                        &ev_irqn, &er_irqn) ||
          !stm32h7_probe_check_irq(dev, 0u, ev_irqn) ||
          !stm32h7_probe_check_irq(dev, 1u, er_irqn))
        {
          return I2C_HW_RES(OS_CONFIG_CONFLICT);
        }
    }
  else if (stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 0u)
    {
      return I2C_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (fam_cfg->dma.tx_mode == OS_TRANSPORT_DMA)
    {
#ifdef CONFIG_OS_DMA
      uint64_t dma_mask = (cfg->instance_number == 4u) ?
          (UINT64_C(1) << STM32H7_BDMA_MASTER_ID) :
          ((UINT64_C(1) << STM32H7_DMA1_MASTER_ID) |
           (UINT64_C(1) << STM32H7_DMA2_MASTER_ID));
      if (!stm32h7_validate_duplex_dma(dev, dma_mask, dma_mask, NULL, NULL))
        {
          return I2C_HW_RES(OS_CONFIG_CONFLICT);
        }
#else
      return I2C_HW_RES(OS_UNSUPPORTED);
#endif
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_i2c_probe(
    const os_device_desc *dev,
    const struct stm32h7_i2c_driver_config *cfg)
{
  const os_i2c_family_config_t *fam_cfg;
  const struct stm32h7_gpio_config *pin_cfg;
  I2C_TypeDef *expected_inst;
  stm32h7_i2c_port *port;
  uint32_t fmp_mask = 0u;
  bool ev_attached = false;
  bool er_attached = false;
  os_result res;

  if (dev == NULL || cfg == NULL || cfg->instance == NULL || cfg->dnf > 15u)
    {
      return I2C_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (cfg->timingr == 0u)
    {
      return I2C_HW_RES(OS_CONFIG_CONFLICT);
    }

  expected_inst = expected_i2c_instance(cfg->instance_number);
  if (expected_inst == NULL || cfg->instance != expected_inst)
    {
      return I2C_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return I2C_HW_RES(OS_UNAVAILABLE);
    }

  fam_cfg = (const os_i2c_family_config_t *)(uintptr_t)dev->family_config;
  pin_cfg = stm32h7_find_gpio_config(dev);
  if (dev->family != OS_FAMILY_I2C || fam_cfg == NULL ||
      pin_cfg == NULL || pin_cfg->pins == NULL || pin_cfg->pin_count < 2u ||
      !stm32h7_pin_spec_valid(pin_cfg->pins[0]) ||
      !stm32h7_pin_spec_valid(pin_cfg->pins[1]))
    {
      return I2C_HW_RES(OS_CONFIG_CONFLICT);
    }

  res = i2c_validate_probe_resources(dev, cfg, fam_cfg);
  if (res.code != OS_OK)
    {
      return res;
    }

  port = (stm32h7_i2c_port *)dev->drv_priv;
  memset(port, 0, sizeof(*port));
  port->dev                    = dev;
  port->hw_cfg                 = cfg;
  port->scl_pin                = pin_cfg->pins[0];
  port->sda_pin                = pin_cfg->pins[1];
  port->hal.Instance           = cfg->instance;
  port->backend.ops            = &g_stm32h7_i2c_ops;
  port->ev_irq_listener.on_irq = stm32h7_i2c_ev_isr;
  port->er_irq_listener.on_irq = stm32h7_i2c_er_isr;
  spin_lock_init(&port->lock);
#ifdef CONFIG_OS_DMA
  port->rx_dma_listener.on_dma_event = on_i2c_rx_dma_event;
  port->tx_dma_listener.on_dma_event = on_i2c_tx_dma_event;
#endif

  res = init_i2c_controller(port, false);
  if (res.code != OS_OK)
    {
      goto fail;
    }

  /* Leave peripheral cleanly disabled until first os_i2c_open() */
  {
    irqstate_t flags = spin_lock_irqsave(&port->lock);
    LL_I2C_Disable(cfg->instance);
    port->hw_initialized = false;
    spin_unlock_irqrestore(&port->lock, flags);
  }

  if (fam_cfg->dma.tx_mode != OS_TRANSPORT_POLL)
    {
      res = os_device_irq_attach(dev, 0u, &port->ev_irq_listener);
      if (res.code != OS_OK)
        {
          goto fail;
        }
      ev_attached = true;

      res = os_device_irq_attach(dev, 1u, &port->er_irq_listener);
      if (res.code != OS_OK)
        {
          goto fail;
        }
      er_attached = true;
    }

  /* Program immutable Fast-Mode Plus bits once during single-threaded probe so
   * runtime I2C re-init/recovery never contends on SYSCFG->PMCR with HAL_ETH.
   */
  fmp_mask = compute_fmp_mask(port);
  if (fmp_mask != 0u)
    {
      stm32h7_syscfg_i2c_fast_mode_plus(fmp_mask, cfg->fm_plus);
    }

  res = os_i2c_register_device(dev, &port->backend);
  if (res.code != OS_OK)
    {
      goto fail;
    }

  return OS_RESULT_OK;

fail:
  if (fmp_mask != 0u && cfg->fm_plus)
    {
      stm32h7_syscfg_i2c_fast_mode_plus(fmp_mask, false);
    }
  if (er_attached)
    {
      (void)os_device_irq_detach(dev, 1u);
    }
  if (ev_attached)
    {
      (void)os_device_irq_detach(dev, 0u);
    }
  memset(port, 0, sizeof(*port));
  return res;
}

static uintptr_t stm32h7_i2c_exclusive_mmio(
    const struct stm32h7_i2c_driver_config *cfg)
{
  return (uintptr_t)cfg->instance;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_i2c_driver,
                       struct stm32h7_i2c_driver_config,
                       stm32h7_i2c_priv_storage,
                       stm32h7_i2c_probe,
                       0u,
                       2u,
                       stm32h7_i2c_exclusive_mmio);
