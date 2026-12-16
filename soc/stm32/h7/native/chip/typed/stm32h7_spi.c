/* STM32H7 family HAL/LL three-tier (Poll / Irq / Dma) Typed SPI master driver */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/spi.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_clock.h>
#ifdef CONFIG_OS_DMA
#  include <arch/chip/stm32h7_dma.h>
#endif
#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_spi.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7_dwt_wait.h>
#include <stm32h7xx_ll_spi.h>

#include "stm32h7_bus_irq_map.h"
#ifdef CONFIG_OS_DMA
#  include "stm32h7_dma_stop_latch.h"
#endif
#include "stm32h7_res_helpers.h"

#define STM32H7_SPI_MAX_TSIZE 32768u
#define SPI_STOP_RX_BIT       UINT8_C(0x01)
#define SPI_STOP_TX_BIT       UINT8_C(0x02)
#define SPI_HW_RES(c)         ((os_result){ (c), OS_DOMAIN_SPI, 0u, 0u })

enum spi_xfer_phase
{
  SPI_XFER_IDLE = 0,
  SPI_XFER_POLL,
  SPI_XFER_IRQ,
  SPI_XFER_STOPPING,
  SPI_XFER_DMA_BOTH,
  SPI_XFER_DMA_WAIT_TX,
  SPI_XFER_DMA_WAIT_RX,
  SPI_XFER_DMA_WAIT_EOT
};

typedef struct stm32h7_spi_port
{
  os_spi_backend                          backend;
  os_irq_listener                         irq_listener;
#ifdef CONFIG_OS_DMA
  stm32h7_dma_listener                    rx_dma_listener;
  stm32h7_dma_listener                    tx_dma_listener;
  os_dma_token                            rx_dma_tok;
  os_dma_token                            tx_dma_tok;
  os_result                               stop_status;
  stm32h7_dma_stop_latch_t                stop_latch;
#endif
  const os_device_desc                   *dev;
  const struct stm32h7_spi_driver_config *hw_cfg;
  SPI_HandleTypeDef                       hal;
  spinlock_t                              lock;
  const uint8_t                          *tx_buf;
  uint8_t                                *rx_buf;
  uint32_t                                actual_hz;
  uint32_t                                xfer_len;
  uint32_t                                xfer_done;
  uint32_t                                step_len;
  uint32_t                                irq_tx_idx;
  uint32_t                                irq_rx_idx;
  enum spi_xfer_phase                     phase;
  bool                                    configured;
} stm32h7_spi_port;

_Static_assert(sizeof(stm32h7_spi_port) <= sizeof(stm32h7_spi_priv_storage),
               "stm32h7_spi_priv_storage too small");
_Static_assert(_Alignof(stm32h7_spi_port) <= _Alignof(stm32h7_spi_priv_storage),
               "stm32h7_spi_priv_storage alignment insufficient");

static inline os_spi_bus *spi_owner(const stm32h7_spi_port *port)
{
  return __atomic_load_n(&port->backend.owner, __ATOMIC_ACQUIRE);
}

static void clear_all_spi_flags(SPI_TypeDef *spix)
{
  LL_SPI_ClearFlag_EOT(spix);
  LL_SPI_ClearFlag_TXTF(spix);
  LL_SPI_ClearFlag_UDR(spix);
  LL_SPI_ClearFlag_OVR(spix);
  LL_SPI_ClearFlag_CRCERR(spix);
  LL_SPI_ClearFlag_MODF(spix);
  LL_SPI_ClearFlag_FRE(spix);
  LL_SPI_ClearFlag_TSER(spix);
  LL_SPI_ClearFlag_SUSP(spix);
}

static void disable_all_spi_irqs(SPI_TypeDef *spix)
{
  LL_SPI_DisableIT_RXP(spix);
  LL_SPI_DisableIT_TXP(spix);
  LL_SPI_DisableIT_DXP(spix);
  LL_SPI_DisableIT_EOT(spix);
  LL_SPI_DisableIT_TXTF(spix);
  LL_SPI_DisableIT_UDR(spix);
  LL_SPI_DisableIT_OVR(spix);
  LL_SPI_DisableIT_FRE(spix);
  LL_SPI_DisableIT_MODF(spix);
}

static void enable_spi_error_irqs(SPI_TypeDef *spix)
{
  LL_SPI_EnableIT_OVR(spix);
  LL_SPI_EnableIT_UDR(spix);
  LL_SPI_EnableIT_FRE(spix);
  LL_SPI_EnableIT_MODF(spix);
}

static bool spi_has_error_flags(const SPI_TypeDef *spix, bool *out_modf)
{
  bool modf = LL_SPI_IsActiveFlag_MODF(spix) != 0u;

  if (out_modf != NULL)
    {
      *out_modf = modf;
    }

  return modf ||
         LL_SPI_IsActiveFlag_OVR(spix) != 0u ||
         LL_SPI_IsActiveFlag_UDR(spix) != 0u ||
         LL_SPI_IsActiveFlag_FRE(spix) != 0u;
}

static uint32_t spi_suspend_timeout_us(uint32_t actual_hz)
{
  uint64_t two_frames_us;

  if (actual_hz == 0u)
    {
      return 2000u;
    }

  two_frames_us = (UINT64_C(16000000) + (uint64_t)actual_hz - UINT64_C(1)) /
                  (uint64_t)actual_hz;
  if (two_frames_us < 16u)
    {
      return 16u;
    }

  if (two_frames_us > 2000u)
    {
      return 2000u;
    }

  return (uint32_t)two_frames_us;
}

/* RM0468 §52.4.9: suspend any running master transaction before clearing SPE. */
static void spi_suspend_and_disable_hw(SPI_TypeDef *spix, uint32_t actual_hz)
{
  if (LL_SPI_IsActiveMasterTransfer(spix) != 0u)
    {
      stm32h7_dwt_wait_t wait;

      LL_SPI_SuspendMasterTransfer(spix);
      stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                             spi_suspend_timeout_us(actual_hz), 4096u);
      while (LL_SPI_IsActiveFlag_SUSP(spix) == 0u &&
             LL_SPI_IsActiveFlag_EOT(spix) == 0u &&
             LL_SPI_IsActiveMasterTransfer(spix) != 0u)
        {
          if (stm32h7_dwt_wait_expired(&wait))
            {
              break;
            }
        }
      LL_SPI_ClearFlag_SUSP(spix);
    }

  LL_SPI_Disable(spix);
}

static bool choose_baud_prescaler(uint32_t kernel_hz,
                                  uint32_t target_hz,
                                  uint32_t *out_mbr,
                                  uint32_t *out_actual_hz)
{
  static const struct
  {
    uint32_t div;
    uint32_t hal_mbr;
  } k_table[8] =
  {
    { 2u,   SPI_BAUDRATEPRESCALER_2   },
    { 4u,   SPI_BAUDRATEPRESCALER_4   },
    { 8u,   SPI_BAUDRATEPRESCALER_8   },
    { 16u,  SPI_BAUDRATEPRESCALER_16  },
    { 32u,  SPI_BAUDRATEPRESCALER_32  },
    { 64u,  SPI_BAUDRATEPRESCALER_64  },
    { 128u, SPI_BAUDRATEPRESCALER_128 },
    { 256u, SPI_BAUDRATEPRESCALER_256 }
  };
  uint32_t i;

  if (kernel_hz == 0u || target_hz == 0u)
    {
      return false;
    }

  for (i = 0u; i < 8u; i++)
    {
      if ((uint64_t)kernel_hz <= (uint64_t)target_hz * (uint64_t)k_table[i].div)
        {
          if (out_mbr != NULL)
            {
              *out_mbr = k_table[i].hal_mbr;
            }
          if (out_actual_hz != NULL)
            {
              *out_actual_hz = kernel_hz / k_table[i].div;
            }
          return true;
        }
    }

  return false;
}

#ifdef CONFIG_OS_DMA
static inline bool spi_phase_is_dma(enum spi_xfer_phase phase)
{
  return phase == SPI_XFER_DMA_BOTH ||
         phase == SPI_XFER_DMA_WAIT_TX ||
         phase == SPI_XFER_DMA_WAIT_RX ||
         phase == SPI_XFER_DMA_WAIT_EOT;
}

static void spi_finish_dma_eot_locked(stm32h7_spi_port *port,
                                      SPI_TypeDef *spix,
                                      os_spi_bus **out_bus)
{
  disable_all_spi_irqs(spix);
  LL_SPI_Disable(spix);
  LL_SPI_DisableDMAReq_TX(spix);
  LL_SPI_DisableDMAReq_RX(spix);
  clear_all_spi_flags(spix);
  port->phase = SPI_XFER_IDLE;
  *out_bus = spi_owner(port);
}

static void spi_finalize_stopping_idle_locked(stm32h7_spi_port *port)
{
  SPI_TypeDef *spix = port->hal.Instance;

  disable_all_spi_irqs(spix);
  spi_suspend_and_disable_hw(spix, port->actual_hz);
  LL_SPI_DisableDMAReq_TX(spix);
  LL_SPI_DisableDMAReq_RX(spix);
  clear_all_spi_flags(spix);
  port->phase = SPI_XFER_IDLE;
}

static void spi_disarm_dma_locked(stm32h7_spi_port *port,
                                  bool notify,
                                  os_result status,
                                  uint32_t *out_step_len,
                                  os_dma_token *out_rx_snap,
                                  os_dma_token *out_tx_snap)
{
  SPI_TypeDef *spix = port->hal.Instance;

  disable_all_spi_irqs(spix);
  *out_step_len     = port->step_len;
  *out_rx_snap      = port->rx_dma_tok;
  *out_tx_snap      = port->tx_dma_tok;
  port->stop_status = status;
  stm32h7_dma_stop_latch_begin(&port->stop_latch, notify);
  port->phase       = SPI_XFER_STOPPING;
}

static void spi_drain_dma_and_disable(stm32h7_spi_port *port,
                                      uint32_t step_len,
                                      const os_dma_token *rx_snap,
                                      const os_dma_token *tx_snap)
{
  os_spi_bus *bus = NULL;
  os_result status = OS_RESULT_OK;
  bool notify = false;
  irqstate_t flags;

  /* Drain both DMA streams outside spinlock (phase == SPI_XFER_STOPPING) */
  (void)stm32h7_dma_stop_sync(tx_snap, step_len);
  (void)stm32h7_dma_stop_sync(rx_snap, step_len);

  flags = spin_lock_irqsave(&port->lock);
  if (port->phase == SPI_XFER_STOPPING)
    {
      if (stm32h7_dma_is_drain_pending(rx_snap))
        {
          stm32h7_dma_stop_latch_arm(&port->stop_latch, SPI_STOP_RX_BIT);
        }
      if (stm32h7_dma_is_drain_pending(tx_snap))
        {
          stm32h7_dma_stop_latch_arm(&port->stop_latch, SPI_STOP_TX_BIT);
        }

      if (!stm32h7_dma_stop_latch_is_armed(&port->stop_latch))
        {
          notify = port->stop_latch.notify;
          status = port->stop_status;
          bus    = spi_owner(port);
          spi_finalize_stopping_idle_locked(port);
        }
    }
  spin_unlock_irqrestore(&port->lock, flags);

  if (notify && bus != NULL)
    {
      os_spi_backend_transfer_done(bus, status);
    }
}

static void handle_dma_step_progress(stm32h7_spi_port *port,
                                     bool is_rx,
                                     uint32_t events)
{
  SPI_TypeDef *spix;
  os_spi_bus *bus = NULL;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (stm32h7_dma_is_event_stale(is_rx ? &port->rx_dma_tok
                                       : &port->tx_dma_tok))
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  if (port->phase == SPI_XFER_STOPPING)
    {
      uint8_t bit = is_rx ? SPI_STOP_RX_BIT : SPI_STOP_TX_BIT;
      if ((events & (STM32H7_DMA_EV_ERROR | STM32H7_DMA_EV_TC)) != 0u &&
          stm32h7_dma_stop_latch_complete_bit(&port->stop_latch, bit))
        {
          bool notify = port->stop_latch.notify;
          os_result status = port->stop_status;

          spi_finalize_stopping_idle_locked(port);
          bus = notify ? spi_owner(port) : NULL;
          spin_unlock_irqrestore(&port->lock, flags);
          if (bus != NULL)
            {
              os_spi_backend_transfer_done(bus, status);
            }
          return;
        }

      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  if (!spi_phase_is_dma(port->phase))
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  if ((events & STM32H7_DMA_EV_ERROR) != 0u)
    {
      os_dma_token rx_snap;
      os_dma_token tx_snap;
      uint32_t step_len;

      spi_disarm_dma_locked(port, true, SPI_HW_RES(OS_IO_ERROR),
                            &step_len, &rx_snap, &tx_snap);
      spin_unlock_irqrestore(&port->lock, flags);
      spi_drain_dma_and_disable(port, step_len, &rx_snap, &tx_snap);
      return;
    }

  if ((events & STM32H7_DMA_EV_TC) == 0u)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  switch (port->phase)
    {
      case SPI_XFER_DMA_BOTH:
        port->phase = is_rx ? SPI_XFER_DMA_WAIT_TX : SPI_XFER_DMA_WAIT_RX;
        spin_unlock_irqrestore(&port->lock, flags);
        return;
      case SPI_XFER_DMA_WAIT_TX:
        if (is_rx)
          {
            spin_unlock_irqrestore(&port->lock, flags);
            return;
          }
        break;
      case SPI_XFER_DMA_WAIT_RX:
        if (!is_rx)
          {
            spin_unlock_irqrestore(&port->lock, flags);
            return;
          }
        break;
      default:
        spin_unlock_irqrestore(&port->lock, flags);
        return;
    }

  spix = port->hal.Instance;

  /* RM0468 §52.4.9 / §52.4.12 & ST HAL SPI_DMATransmitReceiveCplt:
   * Wait for SPI_SR_EOT before clearing SPE or CFG1.*DMAEN so the final
   * SCK trailing edge completes cleanly in CPHA=0 modes.
   */
  if (LL_SPI_IsActiveFlag_EOT(spix))
    {
      spi_finish_dma_eot_locked(port, spix, &bus);
    }
  else
    {
      port->phase = SPI_XFER_DMA_WAIT_EOT;
      LL_SPI_EnableIT_EOT(spix);
      enable_spi_error_irqs(spix);
    }
  spin_unlock_irqrestore(&port->lock, flags);

  if (bus != NULL)
    {
      os_spi_backend_transfer_done(bus, OS_RESULT_OK);
    }
}

static void on_spi_rx_dma_event(stm32h7_dma_listener *self, uint32_t events)
{
  stm32h7_spi_port *port =
      OS_CONTAINER_OF(self, stm32h7_spi_port, rx_dma_listener);
  handle_dma_step_progress(port, true, events);
}

static void on_spi_tx_dma_event(stm32h7_dma_listener *self, uint32_t events)
{
  stm32h7_spi_port *port =
      OS_CONTAINER_OF(self, stm32h7_spi_port, tx_dma_listener);
  handle_dma_step_progress(port, false, events);
}
#endif /* CONFIG_OS_DMA */

static void start_next_irq_chunk_locked(stm32h7_spi_port *port)
{
  SPI_TypeDef *spix = port->hal.Instance;
  uint32_t rem = port->xfer_len - port->irq_rx_idx;
  uint32_t chunk = rem > STM32H7_SPI_MAX_TSIZE ? STM32H7_SPI_MAX_TSIZE : rem;
  uint32_t primed = 0u;

  port->step_len = chunk;

  LL_SPI_Disable(spix);
  disable_all_spi_irqs(spix);
  clear_all_spi_flags(spix);
  LL_SPI_SetTransferSize(spix, chunk);
  LL_SPI_Enable(spix);

  while (primed < chunk && primed < 8u && LL_SPI_IsActiveFlag_TXP(spix))
    {
      uint8_t b = port->tx_buf != NULL ? port->tx_buf[port->irq_tx_idx] : 0xFFu;
      LL_SPI_TransmitData8(spix, b);
      port->irq_tx_idx++;
      primed++;
    }

  LL_SPI_EnableIT_RXP(spix);
  if (port->irq_tx_idx < (port->irq_rx_idx + chunk) &&
      (port->irq_tx_idx - port->irq_rx_idx) < 8u)
    {
      LL_SPI_EnableIT_TXP(spix);
    }
  else
    {
      LL_SPI_DisableIT_TXP(spix);
    }
  LL_SPI_EnableIT_EOT(spix);
  enable_spi_error_irqs(spix);
  LL_SPI_StartMasterTransfer(spix);
}

#ifdef CONFIG_OS_DMA
static void spi_irq_handle_dma(stm32h7_spi_port *port, irqstate_t flags)
{
  SPI_TypeDef *spix = port->hal.Instance;
  os_spi_bus *bus = NULL;
  bool modf = false;

  if (spi_has_error_flags(spix, &modf))
    {
      os_dma_token rx_snap;
      os_dma_token tx_snap;
      uint32_t step_len;

      if (modf)
        {
          /* RM0468 §52.4.14: MODF forces SPI into slave mode; require reconfig */
          port->configured = false;
        }
      spi_disarm_dma_locked(port, true, SPI_HW_RES(OS_IO_ERROR),
                            &step_len, &rx_snap, &tx_snap);
      spin_unlock_irqrestore(&port->lock, flags);
      spi_drain_dma_and_disable(port, step_len, &rx_snap, &tx_snap);
      return;
    }

  if (port->phase == SPI_XFER_DMA_WAIT_EOT && LL_SPI_IsActiveFlag_EOT(spix))
    {
      spi_finish_dma_eot_locked(port, spix, &bus);
    }
  else
    {
      LL_SPI_DisableIT_RXP(spix);
      LL_SPI_DisableIT_TXP(spix);
      LL_SPI_DisableIT_DXP(spix);
      LL_SPI_DisableIT_TXTF(spix);
      if (port->phase != SPI_XFER_DMA_WAIT_EOT)
        {
          LL_SPI_DisableIT_EOT(spix);
        }
      LL_SPI_ClearFlag_TXTF(spix);
      LL_SPI_ClearFlag_SUSP(spix);
    }

  spin_unlock_irqrestore(&port->lock, flags);
  if (bus != NULL)
    {
      os_spi_backend_transfer_done(bus, OS_RESULT_OK);
    }
}
#endif /* CONFIG_OS_DMA */

static void spi_irq_handle_cpu(stm32h7_spi_port *port, irqstate_t flags)
{
  SPI_TypeDef *spix = port->hal.Instance;
  os_spi_bus *bus = spi_owner(port);
  os_result finish_status = OS_RESULT_OK;
  bool notify_bus = false;
  bool modf = false;
  uint32_t chunk_target;

  if (spi_has_error_flags(spix, &modf))
    {
      if (modf)
        {
          port->configured = false;
        }
      disable_all_spi_irqs(spix);
      spi_suspend_and_disable_hw(spix, port->actual_hz);
      clear_all_spi_flags(spix);
      port->phase = SPI_XFER_IDLE;
      spin_unlock_irqrestore(&port->lock, flags);
      if (bus != NULL)
        {
          os_spi_backend_transfer_done(bus, SPI_HW_RES(OS_IO_ERROR));
        }
      return;
    }

  while (LL_SPI_IsActiveFlag_RXP(spix) && port->irq_rx_idx < port->xfer_len)
    {
      uint8_t rx_byte = LL_SPI_ReceiveData8(spix);
      if (port->rx_buf != NULL)
        {
          port->rx_buf[port->irq_rx_idx] = rx_byte;
        }
      port->irq_rx_idx++;
    }

  chunk_target = port->xfer_done + port->step_len;
  while (port->irq_tx_idx < chunk_target &&
         (port->irq_tx_idx - port->irq_rx_idx) < 8u &&
         LL_SPI_IsActiveFlag_TXP(spix))
    {
      uint8_t tx_byte =
          port->tx_buf != NULL ? port->tx_buf[port->irq_tx_idx] : 0xFFu;
      LL_SPI_TransmitData8(spix, tx_byte);
      port->irq_tx_idx++;
    }

  if (port->irq_tx_idx >= chunk_target ||
      (port->irq_tx_idx - port->irq_rx_idx) >= 8u)
    {
      LL_SPI_DisableIT_TXP(spix);
    }
  else
    {
      LL_SPI_EnableIT_TXP(spix);
    }

  if (port->irq_rx_idx >= chunk_target && LL_SPI_IsActiveFlag_EOT(spix))
    {
      disable_all_spi_irqs(spix);
      LL_SPI_Disable(spix);
      clear_all_spi_flags(spix);
      port->xfer_done = port->irq_rx_idx;

      if (port->xfer_done < port->xfer_len)
        {
          start_next_irq_chunk_locked(port);
        }
      else
        {
          port->phase = SPI_XFER_IDLE;
          notify_bus = true;
        }
    }

  spin_unlock_irqrestore(&port->lock, flags);
  if (notify_bus && bus != NULL)
    {
      os_spi_backend_transfer_done(bus, finish_status);
    }
}

static void stm32h7_spi_irq_handler(os_irq_listener *self)
{
  stm32h7_spi_port *port =
      OS_CONTAINER_OF(self, stm32h7_spi_port, irq_listener);
  SPI_TypeDef *spix;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  spix = port->hal.Instance;
  switch (port->phase)
    {
      case SPI_XFER_IDLE:
        disable_all_spi_irqs(spix);
        clear_all_spi_flags(spix);
        spin_unlock_irqrestore(&port->lock, flags);
        return;

      case SPI_XFER_POLL:
      case SPI_XFER_STOPPING:
        disable_all_spi_irqs(spix);
        spin_unlock_irqrestore(&port->lock, flags);
        return;

      case SPI_XFER_IRQ:
        spi_irq_handle_cpu(port, flags);
        return;

#ifdef CONFIG_OS_DMA
      case SPI_XFER_DMA_BOTH:
      case SPI_XFER_DMA_WAIT_TX:
      case SPI_XFER_DMA_WAIT_RX:
      case SPI_XFER_DMA_WAIT_EOT:
        spi_irq_handle_dma(port, flags);
        return;
#endif

      default:
        disable_all_spi_irqs(spix);
        spin_unlock_irqrestore(&port->lock, flags);
        return;
    }
}

static void spi_fill_hal_init(stm32h7_spi_port *port,
                              const os_spi_slave_config *slave,
                              uint32_t mbr)
{
  memset(&port->hal, 0, sizeof(port->hal));
  port->hal.Instance = port->hw_cfg->instance;
  port->hal.Init.Mode = SPI_MODE_MASTER;
  port->hal.Init.Direction = SPI_DIRECTION_2LINES;
  port->hal.Init.DataSize = SPI_DATASIZE_8BIT;
  port->hal.Init.CLKPolarity =
      (slave->mode == OS_SPI_MODE_2 || slave->mode == OS_SPI_MODE_3) ?
      SPI_POLARITY_HIGH : SPI_POLARITY_LOW;
  port->hal.Init.CLKPhase =
      (slave->mode == OS_SPI_MODE_1 || slave->mode == OS_SPI_MODE_3) ?
      SPI_PHASE_2EDGE : SPI_PHASE_1EDGE;
  port->hal.Init.NSS = SPI_NSS_SOFT;
  port->hal.Init.BaudRatePrescaler = mbr;
  port->hal.Init.FirstBit =
      slave->lsb_first ? SPI_FIRSTBIT_LSB : SPI_FIRSTBIT_MSB;
  port->hal.Init.TIMode = SPI_TIMODE_DISABLE;
  port->hal.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  port->hal.Init.CRCPolynomial = 7u;
  port->hal.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
  port->hal.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  port->hal.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  port->hal.Init.TxCRCInitializationPattern =
      SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  port->hal.Init.RxCRCInitializationPattern =
      SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  port->hal.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  port->hal.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  port->hal.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  port->hal.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_ENABLE;
  port->hal.Init.IOSwap = SPI_IO_SWAP_DISABLE;
}

static os_result stm32h7_spi_configure(os_spi_backend *hw,
                                       const os_spi_slave_config *slave,
                                       uint32_t *out_actual_hz)
{
  stm32h7_spi_port *port = OS_CONTAINER_OF(hw, stm32h7_spi_port, backend);
  const os_spi_family_config_t *fam_cfg;
  uint64_t kernel_hz64 = 0u;
  uint32_t target_hz;
  uint32_t actual_hz = 0u;
  uint32_t mbr = 0u;
  irqstate_t flags;
#ifdef CONFIG_OS_DMA
  bool want_dma = false;
  os_dma_token rx_tok;
  os_dma_token tx_tok;
  os_result tok_rc = OS_RESULT_OK;
#endif

  if (slave == NULL)
    {
      return SPI_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (slave->bits_per_word != 8u)
    {
      return SPI_HW_RES(OS_UNSUPPORTED);
    }

  fam_cfg = (port->dev != NULL) ?
      (const os_spi_family_config_t *)(uintptr_t)port->dev->family_config :
      NULL;
  target_hz = slave->max_hz;
  if (fam_cfg != NULL && fam_cfg->max_hz != 0u && target_hz > fam_cfg->max_hz)
    {
      target_hz = fam_cfg->max_hz;
    }

  if (os_device_clock_rate_hz(port->dev, 0u, &kernel_hz64).code != OS_OK ||
      kernel_hz64 == 0u || kernel_hz64 > UINT32_MAX)
    {
      return SPI_HW_RES(OS_UNAVAILABLE);
    }

  if (!choose_baud_prescaler((uint32_t)kernel_hz64, target_hz,
                             &mbr, &actual_hz))
    {
      return SPI_HW_RES(OS_UNSUPPORTED);
    }

  SPI_TypeDef *spix = port->hw_cfg->instance;

  flags = spin_lock_irqsave(&port->lock);
  if (port->phase != SPI_XFER_IDLE)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SPI_HW_RES(OS_BUSY);
    }

#ifdef CONFIG_OS_DMA
  {
    os_status_code dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok,
                                                    &port->tx_dma_tok);
    if (dma_st != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return SPI_HW_RES(dma_st);
      }
  }
#endif

  port->configured = false;
  spi_suspend_and_disable_hw(spix, port->actual_hz);
  disable_all_spi_irqs(spix);
  clear_all_spi_flags(spix);
  spi_fill_hal_init(port, slave, mbr);
  spin_unlock_irqrestore(&port->lock, flags);

  if (HAL_SPI_Init(&port->hal) != HAL_OK)
    {
      return SPI_HW_RES(OS_IO_ERROR);
    }

  LL_SPI_Disable(spix);
  LL_SPI_SetFIFOThreshold(spix, LL_SPI_FIFO_TH_01DATA);
  clear_all_spi_flags(spix);

#ifdef CONFIG_OS_DMA
  memset(&rx_tok, 0, sizeof(rx_tok));
  memset(&tx_tok, 0, sizeof(tx_tok));
  if (fam_cfg != NULL &&
      fam_cfg->dma.tx_mode == OS_TRANSPORT_DMA &&
      fam_cfg->dma.rx_mode == OS_TRANSPORT_DMA)
    {
      want_dma = true;
      tok_rc = stm32h7_acquire_duplex_dma(port->dev, &rx_tok, &tx_tok);
    }
#endif

  flags = spin_lock_irqsave(&port->lock);
  if (port->phase != SPI_XFER_IDLE)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SPI_HW_RES(OS_BUSY);
    }

#ifdef CONFIG_OS_DMA
  {
    os_status_code dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok,
                                                    &port->tx_dma_tok);
    if (dma_st != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return SPI_HW_RES(dma_st);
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
            return SPI_HW_RES(dma_st);
          }
      }
  }
#endif

  port->actual_hz  = actual_hz;
  port->configured = true;
  spin_unlock_irqrestore(&port->lock, flags);

  if (out_actual_hz != NULL)
    {
      *out_actual_hz = actual_hz;
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_spi_set_cs(os_spi_backend *hw,
                                    uint32_t cs_id,
                                    bool active)
{
  stm32h7_spi_cs_pin cs;

  (void)hw;
  if (cs_id == OS_SPI_CS_NONE)
    {
      return OS_RESULT_OK;
    }

  cs = stm32h7_spi_cs_decode(cs_id);
  return stm32h7_gpio_write_claimed_pin(
      cs.port_index, cs.line, (active == cs.active_high));
}

static os_result spi_poll_chunk(SPI_TypeDef *spix,
                                const uint8_t *tx_buf,
                                uint8_t *rx_buf,
                                uint32_t chunk,
                                os_deadline deadline,
                                const volatile bool *abort_flag,
                                bool *out_modf)
{
  uint32_t tx_idx = 0u;
  uint32_t rx_idx = 0u;

  LL_SPI_Disable(spix);
  LL_SPI_DisableDMAReq_TX(spix);
  LL_SPI_DisableDMAReq_RX(spix);
  disable_all_spi_irqs(spix);
  clear_all_spi_flags(spix);
  LL_SPI_SetTransferSize(spix, chunk);
  LL_SPI_Enable(spix);
  LL_SPI_StartMasterTransfer(spix);

  while (rx_idx < chunk)
    {
      bool progressed = false;

      if (spi_has_error_flags(spix, out_modf))
        {
          return SPI_HW_RES(OS_IO_ERROR);
        }

      while (LL_SPI_IsActiveFlag_RXP(spix) && rx_idx < chunk)
        {
          uint8_t rx_byte = LL_SPI_ReceiveData8(spix);
          if (rx_buf != NULL)
            {
              rx_buf[rx_idx] = rx_byte;
            }
          rx_idx++;
          progressed = true;
        }

      /* Cap in-flight TX lead to < 8 bytes (SPI4/5/6 FIFO depth = 8 B) */
      while (tx_idx < chunk &&
             (tx_idx - rx_idx) < 8u &&
             LL_SPI_IsActiveFlag_TXP(spix))
        {
          uint8_t tx_byte = tx_buf != NULL ? tx_buf[tx_idx] : 0xFFu;
          LL_SPI_TransmitData8(spix, tx_byte);
          tx_idx++;
          progressed = true;
        }

      if (!progressed)
        {
          if (abort_flag != NULL && *abort_flag)
            {
              return SPI_HW_RES(OS_CANCELLED);
            }
          if (os_typed_deadline_expired(deadline))
            {
              return SPI_HW_RES(OS_TIMEOUT);
            }
        }
    }

  while (!LL_SPI_IsActiveFlag_EOT(spix))
    {
      if (spi_has_error_flags(spix, out_modf))
        {
          return SPI_HW_RES(OS_IO_ERROR);
        }
      if (abort_flag != NULL && *abort_flag)
        {
          return SPI_HW_RES(OS_CANCELLED);
        }
      if (os_typed_deadline_expired(deadline))
        {
          return SPI_HW_RES(OS_TIMEOUT);
        }
    }

  LL_SPI_Disable(spix);
  clear_all_spi_flags(spix);
  return OS_RESULT_OK;
}

static os_result stm32h7_spi_xfer_poll(os_spi_backend *hw,
                                       const uint8_t *tx_buf,
                                       uint8_t *rx_buf,
                                       uint32_t len,
                                       os_deadline deadline,
                                       const volatile bool *abort_flag)
{
  stm32h7_spi_port *port = OS_CONTAINER_OF(hw, stm32h7_spi_port, backend);
  SPI_TypeDef *spix;
  uint32_t offset = 0u;
  os_result res = OS_RESULT_OK;
  bool modf = false;
  irqstate_t flags;

  if (len == 0u || (tx_buf == NULL && rx_buf == NULL))
    {
      return SPI_HW_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&port->lock);
  spix = port->hal.Instance;
  if (!port->configured || spix == NULL)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SPI_HW_RES(OS_INVALID_CONTEXT);
    }
  if (port->phase != SPI_XFER_IDLE)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SPI_HW_RES(OS_BUSY);
    }
#ifdef CONFIG_OS_DMA
  {
    os_status_code dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok,
                                                    &port->tx_dma_tok);
    if (dma_st != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return SPI_HW_RES(dma_st);
      }
  }
#endif
  port->phase = SPI_XFER_POLL;
  spin_unlock_irqrestore(&port->lock, flags);

  while (offset < len)
    {
      uint32_t rem = len - offset;
      uint32_t chunk = rem > STM32H7_SPI_MAX_TSIZE ? STM32H7_SPI_MAX_TSIZE : rem;

      res = spi_poll_chunk(spix,
                           tx_buf != NULL ? tx_buf + offset : NULL,
                           rx_buf != NULL ? rx_buf + offset : NULL,
                           chunk, deadline, abort_flag, &modf);
      if (res.code != OS_OK)
        {
          break;
        }
      offset += chunk;
    }

  flags = spin_lock_irqsave(&port->lock);
  if (modf)
    {
      port->configured = false;
    }
  spi_suspend_and_disable_hw(spix, port->actual_hz);
  clear_all_spi_flags(spix);
  port->phase = SPI_XFER_IDLE;
  spin_unlock_irqrestore(&port->lock, flags);
  return res;
}

static os_result stm32h7_spi_xfer_irq(os_spi_backend *hw,
                                      const uint8_t *tx_buf,
                                      uint8_t *rx_buf,
                                      uint32_t len)
{
  stm32h7_spi_port *port = OS_CONTAINER_OF(hw, stm32h7_spi_port, backend);
  irqstate_t flags;

  if (len == 0u || (tx_buf == NULL && rx_buf == NULL))
    {
      return SPI_HW_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&port->lock);
  if (!port->configured || port->hal.Instance == NULL)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SPI_HW_RES(OS_INVALID_CONTEXT);
    }
  if (port->phase != SPI_XFER_IDLE)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SPI_HW_RES(OS_BUSY);
    }
#ifdef CONFIG_OS_DMA
  {
    os_status_code dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok,
                                                    &port->tx_dma_tok);
    if (dma_st != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return SPI_HW_RES(dma_st);
      }
  }
#endif

  port->tx_buf = tx_buf;
  port->rx_buf = rx_buf;
  port->xfer_len = len;
  port->xfer_done = 0u;
  port->irq_tx_idx = 0u;
  port->irq_rx_idx = 0u;
  port->phase = SPI_XFER_IRQ;

  start_next_irq_chunk_locked(port);
  spin_unlock_irqrestore(&port->lock, flags);
  return OS_RESULT_OK;
}

#ifdef CONFIG_OS_DMA
static os_result stm32h7_spi_xfer_dma(os_spi_backend *hw,
                                      uintptr_t tx_dma_addr,
                                      bool tx_inc,
                                      uintptr_t rx_dma_addr,
                                      bool rx_inc,
                                      uint32_t len,
                                      bool is_last_chunk)
{
  stm32h7_spi_port *port = OS_CONTAINER_OF(hw, stm32h7_spi_port, backend);
  SPI_TypeDef *spix;
  irqstate_t flags;
  os_result res;

  (void)is_last_chunk;

  if (len == 0u || len > STM32H7_SPI_MAX_TSIZE ||
      tx_dma_addr == 0u || rx_dma_addr == 0u)
    {
      return SPI_HW_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&port->lock);
  spix = port->hal.Instance;
  if (!port->configured || spix == NULL)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SPI_HW_RES(OS_INVALID_CONTEXT);
    }
  if (port->phase != SPI_XFER_IDLE)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SPI_HW_RES(OS_BUSY);
    }

  {
    os_status_code dma_st = stm32h7_dma_pair_status(&port->rx_dma_tok,
                                                    &port->tx_dma_tok);
    if (dma_st != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return SPI_HW_RES(dma_st);
      }
  }

  port->step_len = len;

  /* RM0468 §52.4.12 exact order: SPE=0 -> RXDMAEN & RX stream -> TX stream &
   * TXDMAEN -> TSIZE -> SPE=1 -> CSTART=1.
   */
  LL_SPI_Disable(spix);
  LL_SPI_DisableDMAReq_TX(spix);
  LL_SPI_DisableDMAReq_RX(spix);
  disable_all_spi_irqs(spix);
  clear_all_spi_flags(spix);

  LL_SPI_EnableDMAReq_RX(spix);
  res = stm32h7_dma_start_oneshot(
      &port->rx_dma_tok, false, rx_inc,
      (uintptr_t)LL_SPI_DMA_GetRxRegAddr(spix),
      rx_dma_addr, len, &port->rx_dma_listener);
  if (res.code != OS_OK)
    {
      LL_SPI_DisableDMAReq_RX(spix);
      spin_unlock_irqrestore(&port->lock, flags);
      return res;
    }

  res = stm32h7_dma_start_oneshot(
      &port->tx_dma_tok, true, tx_inc,
      (uintptr_t)LL_SPI_DMA_GetTxRegAddr(spix),
      tx_dma_addr, len, &port->tx_dma_listener);
  if (res.code != OS_OK)
    {
      os_dma_token rx_snap = port->rx_dma_tok;

      LL_SPI_DisableDMAReq_RX(spix);
      port->stop_status = OS_RESULT_OK;
      stm32h7_dma_stop_latch_begin(&port->stop_latch, false);
      port->phase = SPI_XFER_STOPPING;
      spin_unlock_irqrestore(&port->lock, flags);

      (void)stm32h7_dma_stop_sync(&rx_snap, len);

      flags = spin_lock_irqsave(&port->lock);
      if (port->phase == SPI_XFER_STOPPING)
        {
          if (stm32h7_dma_is_drain_pending(&rx_snap))
            {
              stm32h7_dma_stop_latch_arm(&port->stop_latch, SPI_STOP_RX_BIT);
            }
          else
            {
              spi_finalize_stopping_idle_locked(port);
            }
        }
      spin_unlock_irqrestore(&port->lock, flags);
      return res;
    }

  port->phase = SPI_XFER_DMA_BOTH;
  enable_spi_error_irqs(spix);
  LL_SPI_EnableDMAReq_TX(spix);
  LL_SPI_SetTransferSize(spix, len);
  LL_SPI_Enable(spix);
  LL_SPI_StartMasterTransfer(spix);
  spin_unlock_irqrestore(&port->lock, flags);
  return OS_RESULT_OK;
}
#endif /* CONFIG_OS_DMA */

static void stm32h7_spi_abort(os_spi_backend *hw)
{
  stm32h7_spi_port *port = OS_CONTAINER_OF(hw, stm32h7_spi_port, backend);
  SPI_TypeDef *spix;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  spix = port->hal.Instance;
  if (port->phase == SPI_XFER_IDLE)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

#ifdef CONFIG_OS_DMA
  if (spi_phase_is_dma(port->phase))
    {
      os_dma_token rx_snap;
      os_dma_token tx_snap;
      uint32_t step_len;

      spi_disarm_dma_locked(port, false, OS_RESULT_OK,
                            &step_len, &rx_snap, &tx_snap);
      spin_unlock_irqrestore(&port->lock, flags);
      spi_drain_dma_and_disable(port, step_len, &rx_snap, &tx_snap);
      return;
    }

  if (port->phase == SPI_XFER_STOPPING)
    {
      stm32h7_dma_stop_latch_suppress(&port->stop_latch);
      if (!up_interrupt_context())
        {
#if defined(__NuttX__) && defined(CONFIG_SCHED_HPWORK)
          os_deadline dl = OS_DEADLINE_MS(20u);

          while (port->phase == SPI_XFER_STOPPING &&
                 !os_typed_deadline_expired(dl))
            {
              spin_unlock_irqrestore(&port->lock, flags);
              os_typed_sleep_us(100u);
              flags = spin_lock_irqsave(&port->lock);
            }
#endif
          if (port->phase == SPI_XFER_STOPPING &&
              stm32h7_dma_stop_latch_is_armed(&port->stop_latch))
            {
              uint8_t snap_mask = port->stop_latch.pending_mask;
              uint16_t snap_gen = port->stop_latch.gen;
              os_dma_token rx_snap = port->rx_dma_tok;
              os_dma_token tx_snap = port->tx_dma_tok;

              spin_unlock_irqrestore(&port->lock, flags);
              if ((snap_mask & SPI_STOP_TX_BIT) != 0u)
                {
                  (void)stm32h7_dma_stop_sync(&tx_snap, 0u);
                }
              if ((snap_mask & SPI_STOP_RX_BIT) != 0u)
                {
                  (void)stm32h7_dma_stop_sync(&rx_snap, 0u);
                }

              flags = spin_lock_irqsave(&port->lock);
              if (port->phase == SPI_XFER_STOPPING &&
                  stm32h7_dma_stop_latch_is_armed(&port->stop_latch) &&
                  port->stop_latch.gen == snap_gen)
                {
                  if ((snap_mask & SPI_STOP_RX_BIT) != 0u &&
                      !stm32h7_dma_is_drain_pending(&rx_snap))
                    {
                      (void)stm32h7_dma_stop_latch_complete_bit(
                          &port->stop_latch, SPI_STOP_RX_BIT);
                    }
                  if ((snap_mask & SPI_STOP_TX_BIT) != 0u &&
                      !stm32h7_dma_is_drain_pending(&tx_snap))
                    {
                      (void)stm32h7_dma_stop_latch_complete_bit(
                          &port->stop_latch, SPI_STOP_TX_BIT);
                    }
                  if (!stm32h7_dma_stop_latch_is_armed(&port->stop_latch))
                    {
                      spi_finalize_stopping_idle_locked(port);
                    }
                }
            }
        }
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }
#endif /* CONFIG_OS_DMA */

  disable_all_spi_irqs(spix);
  port->phase = SPI_XFER_IDLE;
  spi_suspend_and_disable_hw(spix, port->actual_hz);
  clear_all_spi_flags(spix);
  spin_unlock_irqrestore(&port->lock, flags);
}

static os_result stm32h7_spi_shutdown(os_spi_backend *hw)
{
  stm32h7_spi_port *port = OS_CONTAINER_OF(hw, stm32h7_spi_port, backend);
  bool was_configured;
  irqstate_t flags;

  stm32h7_spi_abort(hw);

#ifdef CONFIG_OS_DMA
  {
    os_dma_token rx_snap;
    os_dma_token tx_snap;
    bool was_stopping;
    uint16_t snap_gen = 0u;

    flags = spin_lock_irqsave(&port->lock);
    rx_snap      = port->rx_dma_tok;
    tx_snap      = port->tx_dma_tok;
    was_stopping = (port->phase == SPI_XFER_STOPPING);
    if (was_stopping)
      {
        stm32h7_dma_stop_latch_suppress(&port->stop_latch);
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
        port->phase == SPI_XFER_STOPPING &&
        stm32h7_dma_stop_latch_is_armed(&port->stop_latch) &&
        port->stop_latch.gen == snap_gen)
      {
        uint8_t cur_mask = port->stop_latch.pending_mask;

        if ((cur_mask & SPI_STOP_RX_BIT) != 0u &&
            rx_snap.provider != NULL &&
            !stm32h7_dma_is_drain_pending(&rx_snap))
          {
            (void)stm32h7_dma_stop_latch_complete_bit(&port->stop_latch,
                                                      SPI_STOP_RX_BIT);
          }
        if ((cur_mask & SPI_STOP_TX_BIT) != 0u &&
            tx_snap.provider != NULL &&
            !stm32h7_dma_is_drain_pending(&tx_snap))
          {
            (void)stm32h7_dma_stop_latch_complete_bit(&port->stop_latch,
                                                      SPI_STOP_TX_BIT);
          }
        if (!stm32h7_dma_stop_latch_is_armed(&port->stop_latch))
          {
            spi_finalize_stopping_idle_locked(port);
          }
      }

    if (port->phase == SPI_XFER_STOPPING ||
        stm32h7_dma_pair_status(&rx_snap, &tx_snap) != OS_OK)
      {
        spin_unlock_irqrestore(&port->lock, flags);
        return SPI_HW_RES(OS_BUSY);
      }

    memset(&port->rx_dma_tok, 0, sizeof(port->rx_dma_tok));
    memset(&port->tx_dma_tok, 0, sizeof(port->tx_dma_tok));
    was_configured   = port->configured;
    port->configured = false;
    port->actual_hz  = 0u;
    spin_unlock_irqrestore(&port->lock, flags);
  }
#else
  flags = spin_lock_irqsave(&port->lock);
  was_configured   = port->configured;
  port->configured = false;
  port->actual_hz  = 0u;
  spin_unlock_irqrestore(&port->lock, flags);
#endif

  if (was_configured)
    {
      (void)HAL_SPI_DeInit(&port->hal);
    }

  return OS_RESULT_OK;
}

static const os_spi_backend_ops g_stm32h7_spi_ops =
{
  .configure = stm32h7_spi_configure,
  .set_cs    = stm32h7_spi_set_cs,
  .xfer_poll = stm32h7_spi_xfer_poll,
  .xfer_irq  = stm32h7_spi_xfer_irq,
#ifdef CONFIG_OS_DMA
  .xfer_dma  = stm32h7_spi_xfer_dma,
#else
  .xfer_dma  = NULL,
#endif
  .abort     = stm32h7_spi_abort,
  .shutdown  = stm32h7_spi_shutdown
};

static os_result spi_validate_probe_resources(
    const os_device_desc *dev,
    const struct stm32h7_spi_driver_config *cfg,
    const os_spi_family_config_t *fam_cfg)
{
  if (fam_cfg->dma.tx_mode > OS_TRANSPORT_DMA ||
      fam_cfg->dma.rx_mode > OS_TRANSPORT_DMA ||
      fam_cfg->dma.tx_mode != fam_cfg->dma.rx_mode)
    {
      return SPI_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (fam_cfg->dma.tx_mode != OS_TRANSPORT_POLL)
    {
      IRQn_Type expected_irqn;
      if (stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 1u ||
          !stm32h7_periph_expected_irqn((uintptr_t)cfg->instance,
                                        &expected_irqn, NULL) ||
          !stm32h7_probe_check_irq(dev, 0u, expected_irqn))
        {
          return SPI_HW_RES(OS_CONFIG_CONFLICT);
        }
    }
  else if (stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 0u)
    {
      return SPI_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (fam_cfg->dma.tx_mode == OS_TRANSPORT_DMA)
    {
#ifdef CONFIG_OS_DMA
      uint64_t dma_mask =
#  ifdef SPI6
          (cfg->instance == SPI6) ?
          (UINT64_C(1) << STM32H7_BDMA_MASTER_ID) :
#  endif
          ((UINT64_C(1) << STM32H7_DMA1_MASTER_ID) |
           (UINT64_C(1) << STM32H7_DMA2_MASTER_ID));

      if (!stm32h7_validate_duplex_dma(dev, dma_mask, dma_mask, NULL, NULL))
        {
          return SPI_HW_RES(OS_CONFIG_CONFLICT);
        }
#else
      return SPI_HW_RES(OS_UNSUPPORTED);
#endif
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_spi_probe(
    const os_device_desc *dev,
    const struct stm32h7_spi_driver_config *cfg)
{
  const os_spi_family_config_t *fam_cfg;
  stm32h7_spi_port *port;
  bool irq_attached = false;
  os_result res;

  if (dev == NULL || cfg == NULL || cfg->instance == NULL ||
      !IS_SPI_ALL_INSTANCE(cfg->instance))
    {
      return SPI_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return SPI_HW_RES(OS_UNAVAILABLE);
    }

  fam_cfg = (const os_spi_family_config_t *)(uintptr_t)dev->family_config;
  if (dev->family != OS_FAMILY_SPI || fam_cfg == NULL)
    {
      return SPI_HW_RES(OS_CONFIG_CONFLICT);
    }

  res = spi_validate_probe_resources(dev, cfg, fam_cfg);
  if (res.code != OS_OK)
    {
      return res;
    }

  port = (stm32h7_spi_port *)dev->drv_priv;
  memset(port, 0, sizeof(*port));
  port->dev                 = dev;
  port->hw_cfg              = cfg;
  port->hal.Instance        = cfg->instance;
  port->backend.ops         = &g_stm32h7_spi_ops;
  port->irq_listener.on_irq = stm32h7_spi_irq_handler;
  spin_lock_init(&port->lock);
#ifdef CONFIG_OS_DMA
  port->rx_dma_listener.on_dma_event = on_spi_rx_dma_event;
  port->tx_dma_listener.on_dma_event = on_spi_tx_dma_event;
#endif

  if (fam_cfg->dma.tx_mode != OS_TRANSPORT_POLL)
    {
      res = os_device_irq_attach(dev, 0u, &port->irq_listener);
      if (res.code != OS_OK)
        {
          memset(port, 0, sizeof(*port));
          return res;
        }
      irq_attached = true;
    }

  res = os_spi_register_device(dev, &port->backend);
  if (res.code != OS_OK)
    {
      if (irq_attached)
        {
          (void)os_device_irq_detach(dev, 0u);
        }
      memset(port, 0, sizeof(*port));
      return res;
    }

  return OS_RESULT_OK;
}

static uintptr_t stm32h7_spi_exclusive_mmio(
    const struct stm32h7_spi_driver_config *cfg)
{
  return (uintptr_t)cfg->instance;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_spi_driver,
                       struct stm32h7_spi_driver_config,
                       stm32h7_spi_priv_storage,
                       stm32h7_spi_probe,
                       0u,
                       1u,
                       stm32h7_spi_exclusive_mmio);
