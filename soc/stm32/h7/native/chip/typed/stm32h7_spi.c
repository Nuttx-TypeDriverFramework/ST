/* STM32H7 family HAL/LL three-tier (Poll / Irq / Dma) Typed SPI master driver */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/spi.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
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
#include <stm32h7xx_ll_spi.h>

#include "stm32h7_res_helpers.h"

#define STM32H7_SPI_MAX_TSIZE 32768u
#define SPI_HW_RES(c)         ((os_result){ (c), OS_DOMAIN_SPI, 0u, 0u })

typedef struct stm32h7_spi_port
{
  os_spi_backend                          backend;
  os_irq_listener                         irq_listener;
#ifdef CONFIG_OS_DMA
  stm32h7_dma_listener                    rx_dma_listener;
  stm32h7_dma_listener                    tx_dma_listener;
  os_dma_token                            rx_dma_tok;
  os_dma_token                            tx_dma_tok;
  bool                                    rx_dma_done;
  bool                                    tx_dma_done;
  bool                                    dma_waiting_eot;
#endif
  const os_device_desc                   *dev;
  const struct stm32h7_spi_driver_config *hw_cfg;
  os_spi_bus                             *family_bus;
  SPI_HandleTypeDef                       hal;
  spinlock_t                              lock;
  const uint8_t                          *tx_buf;
  uint8_t                                *rx_buf;
  uint32_t                                xfer_len;
  uint32_t                                xfer_done;
  uint32_t                                step_len;
  uint32_t                                irq_tx_idx;
  uint32_t                                irq_rx_idx;
  bool                                    active_is_dma;
  bool                                    xfer_active;
  bool                                    configured;
  bool                                    in_use;
} stm32h7_spi_port;

_Static_assert(sizeof(stm32h7_spi_port) <= sizeof(stm32h7_spi_priv_storage),
               "stm32h7_spi_priv_storage too small");
_Static_assert(_Alignof(stm32h7_spi_port) <= _Alignof(stm32h7_spi_priv_storage),
               "stm32h7_spi_priv_storage alignment insufficient");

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

static uint32_t choose_baud_prescaler(uint32_t kernel_hz,
                                      uint32_t target_hz,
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

  for (i = 0u; i < 8u; i++)
    {
      uint32_t actual = kernel_hz / k_table[i].div;
      if (actual <= target_hz || i == 7u)
        {
          if (out_actual_hz != NULL)
            {
              *out_actual_hz = actual;
            }
          return k_table[i].hal_mbr;
        }
    }

  if (out_actual_hz != NULL)
    {
      *out_actual_hz = kernel_hz / 256u;
    }
  return SPI_BAUDRATEPRESCALER_256;
}

#ifdef CONFIG_OS_DMA
static void handle_dma_step_progress(stm32h7_spi_port *port,
                                     bool is_rx,
                                     uint32_t events)
{
  SPI_TypeDef *spix = port->hal.Instance;
  os_result finish_status = OS_RESULT_OK;
  bool notify_bus = false;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (!port->xfer_active || !port->active_is_dma)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  if ((events & STM32H7_DMA_EV_ERROR) != 0u)
    {
      uint32_t step_len = port->step_len;

      disable_all_spi_irqs(spix);
      LL_SPI_DisableDMAReq_TX(spix);
      LL_SPI_DisableDMAReq_RX(spix);
      port->xfer_active = false;
      port->active_is_dma = false;
      port->dma_waiting_eot = false;
      finish_status = SPI_HW_RES(OS_IO_ERROR);
      notify_bus = true;
      spin_unlock_irqrestore(&port->lock, flags);

      /* Drain both DMA streams outside spinlock before disabling SPI & notifying */
      (void)stm32h7_dma_stop_sync(&port->tx_dma_tok, step_len);
      (void)stm32h7_dma_stop_sync(&port->rx_dma_tok, step_len);

      flags = spin_lock_irqsave(&port->lock);
      LL_SPI_Disable(spix);
      clear_all_spi_flags(spix);
      spin_unlock_irqrestore(&port->lock, flags);

      if (notify_bus && port->family_bus != NULL)
        {
          os_spi_backend_transfer_done(port->family_bus, finish_status);
        }
      return;
    }

  if ((events & STM32H7_DMA_EV_TC) == 0u)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  if (is_rx)
    {
      port->rx_dma_done = true;
    }
  else
    {
      port->tx_dma_done = true;
    }

  if (!port->rx_dma_done || !port->tx_dma_done)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  LL_SPI_DisableDMAReq_TX(spix);
  LL_SPI_DisableDMAReq_RX(spix);

  /* RM0468 §52.4.9 / §52.4.12 & ST HAL SPI_DMATransmitReceiveCplt:
   * Wait for SPI_SR_EOT before clearing SPE or deasserting CS so the final
   * SCK trailing edge completes cleanly in CPHA=0 modes.
   */
  if (LL_SPI_IsActiveFlag_EOT(spix))
    {
      disable_all_spi_irqs(spix);
      LL_SPI_Disable(spix);
      clear_all_spi_flags(spix);
      port->xfer_active = false;
      port->active_is_dma = false;
      port->dma_waiting_eot = false;
      notify_bus = true;
    }
  else
    {
      port->dma_waiting_eot = true;
      LL_SPI_EnableIT_EOT(spix);
      LL_SPI_EnableIT_OVR(spix);
      LL_SPI_EnableIT_UDR(spix);
      LL_SPI_EnableIT_FRE(spix);
      LL_SPI_EnableIT_MODF(spix);
    }
  spin_unlock_irqrestore(&port->lock, flags);

  if (notify_bus && port->family_bus != NULL)
    {
      os_spi_backend_transfer_done(port->family_bus, OS_RESULT_OK);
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
  LL_SPI_EnableIT_OVR(spix);
  LL_SPI_EnableIT_UDR(spix);
  LL_SPI_EnableIT_FRE(spix);
  LL_SPI_EnableIT_MODF(spix);
  LL_SPI_StartMasterTransfer(spix);
}

static void stm32h7_spi_irq_handler(os_irq_listener *self)
{
  stm32h7_spi_port *port =
      OS_CONTAINER_OF(self, stm32h7_spi_port, irq_listener);
  SPI_TypeDef *spix = port->hal.Instance;
  os_result finish_status = OS_RESULT_OK;
  bool notify_bus = false;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (!port->xfer_active)
    {
      disable_all_spi_irqs(spix);
      clear_all_spi_flags(spix);
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

#ifdef CONFIG_OS_DMA
  if (port->active_is_dma)
    {
      if (LL_SPI_IsActiveFlag_OVR(spix) ||
          LL_SPI_IsActiveFlag_UDR(spix) ||
          LL_SPI_IsActiveFlag_FRE(spix) ||
          LL_SPI_IsActiveFlag_MODF(spix))
        {
          uint32_t step_len = port->step_len;

          disable_all_spi_irqs(spix);
          LL_SPI_DisableDMAReq_TX(spix);
          LL_SPI_DisableDMAReq_RX(spix);
          port->xfer_active = false;
          port->active_is_dma = false;
          port->dma_waiting_eot = false;
          finish_status = SPI_HW_RES(OS_IO_ERROR);
          spin_unlock_irqrestore(&port->lock, flags);

          /* Drain DMA outside spinlock (xfer_active == false blocks stale ISRs) */
          (void)stm32h7_dma_stop_sync(&port->tx_dma_tok, step_len);
          (void)stm32h7_dma_stop_sync(&port->rx_dma_tok, step_len);

          flags = spin_lock_irqsave(&port->lock);
          LL_SPI_Disable(spix);
          clear_all_spi_flags(spix);
          spin_unlock_irqrestore(&port->lock, flags);

          if (port->family_bus != NULL)
            {
              os_spi_backend_transfer_done(port->family_bus, finish_status);
            }
          return;
        }
      else if (port->dma_waiting_eot && LL_SPI_IsActiveFlag_EOT(spix))
        {
          disable_all_spi_irqs(spix);
          LL_SPI_Disable(spix);
          clear_all_spi_flags(spix);
          port->xfer_active = false;
          port->active_is_dma = false;
          port->dma_waiting_eot = false;
          finish_status = OS_RESULT_OK;
          notify_bus = true;
        }
      else
        {
          LL_SPI_DisableIT_RXP(spix);
          LL_SPI_DisableIT_TXP(spix);
          LL_SPI_DisableIT_DXP(spix);
          LL_SPI_DisableIT_TXTF(spix);
          if (!port->dma_waiting_eot)
            {
              LL_SPI_DisableIT_EOT(spix);
            }
          LL_SPI_ClearFlag_TXTF(spix);
          LL_SPI_ClearFlag_SUSP(spix);
        }

      spin_unlock_irqrestore(&port->lock, flags);
      if (notify_bus && port->family_bus != NULL)
        {
          os_spi_backend_transfer_done(port->family_bus, finish_status);
        }
      return;
    }
#endif

  if (LL_SPI_IsActiveFlag_OVR(spix) ||
      LL_SPI_IsActiveFlag_UDR(spix) ||
      LL_SPI_IsActiveFlag_FRE(spix) ||
      LL_SPI_IsActiveFlag_MODF(spix))
    {
      disable_all_spi_irqs(spix);
      LL_SPI_Disable(spix);
      clear_all_spi_flags(spix);
      port->xfer_active = false;
      finish_status = SPI_HW_RES(OS_IO_ERROR);
      notify_bus = true;
      spin_unlock_irqrestore(&port->lock, flags);

      if (notify_bus && port->family_bus != NULL)
        {
          os_spi_backend_transfer_done(port->family_bus, finish_status);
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

  uint32_t chunk_target = port->xfer_done + port->step_len;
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
          port->xfer_active = false;
          finish_status = OS_RESULT_OK;
          notify_bus = true;
        }
    }

  spin_unlock_irqrestore(&port->lock, flags);

  if (notify_bus && port->family_bus != NULL)
    {
      os_spi_backend_transfer_done(port->family_bus, finish_status);
    }
}

static os_result stm32h7_spi_configure(os_spi_backend *hw,
                                       const os_spi_slave_config *slave,
                                       uint32_t *out_actual_hz)
{
  stm32h7_spi_port *port = OS_CONTAINER_OF(hw, stm32h7_spi_port, backend);
  const os_spi_family_config_t *fam_cfg;
  uint64_t kernel_hz64 = 0u;
  uint32_t kernel_hz;
  uint32_t target_hz;
  uint32_t actual_hz = 0u;
  uint32_t mbr;

  if (slave == NULL)
    {
      return SPI_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (slave->bits_per_word != 8u)
    {
      return SPI_HW_RES(OS_UNSUPPORTED);
    }

  fam_cfg = (const os_spi_family_config_t *)(uintptr_t)port->dev->family_config;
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
  kernel_hz = (uint32_t)kernel_hz64;

  mbr = choose_baud_prescaler(kernel_hz, target_hz, &actual_hz);

  LL_SPI_Disable(port->hal.Instance);
  disable_all_spi_irqs(port->hal.Instance);
  clear_all_spi_flags(port->hal.Instance);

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

  if (HAL_SPI_Init(&port->hal) != HAL_OK)
    {
      return SPI_HW_RES(OS_IO_ERROR);
    }

  LL_SPI_Disable(port->hal.Instance);
  LL_SPI_SetFIFOThreshold(port->hal.Instance, LL_SPI_FIFO_TH_01DATA);
  clear_all_spi_flags(port->hal.Instance);

#ifdef CONFIG_OS_DMA
  if (fam_cfg != NULL &&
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
#endif

  port->configured = true;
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
  uint32_t port_index;
  uint32_t line;
  bool active_high;

  (void)hw;
  if (cs_id == OS_SPI_CS_NONE)
    {
      return OS_RESULT_OK;
    }

  port_index = (cs_id >> 8) & 0xFFu;
  line = cs_id & 0xFFu;
  active_high = (cs_id & 0x10000u) != 0u;

  return stm32h7_gpio_write_claimed_pin(
      port_index, line, (active == active_high));
}

static os_result stm32h7_spi_xfer_poll(os_spi_backend *hw,
                                       const uint8_t *tx_buf,
                                       uint8_t *rx_buf,
                                       uint32_t len,
                                       os_deadline deadline,
                                       const volatile bool *abort_flag)
{
  stm32h7_spi_port *port = OS_CONTAINER_OF(hw, stm32h7_spi_port, backend);
  SPI_TypeDef *spix = port->hal.Instance;
  uint32_t offset = 0u;
  os_result res = OS_RESULT_OK;
  irqstate_t flags;

  if (len == 0u || (tx_buf == NULL && rx_buf == NULL))
    {
      return SPI_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (!port->configured || spix == NULL)
    {
      return SPI_HW_RES(OS_INVALID_CONTEXT);
    }

  flags = spin_lock_irqsave(&port->lock);
  if (port->xfer_active)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SPI_HW_RES(OS_BUSY);
    }
  port->active_is_dma = false;
  port->xfer_active = true;
  spin_unlock_irqrestore(&port->lock, flags);

  while (offset < len)
    {
      uint32_t rem = len - offset;
      uint32_t chunk = rem > STM32H7_SPI_MAX_TSIZE ? STM32H7_SPI_MAX_TSIZE : rem;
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

          if (LL_SPI_IsActiveFlag_OVR(spix) ||
              LL_SPI_IsActiveFlag_UDR(spix) ||
              LL_SPI_IsActiveFlag_FRE(spix) ||
              LL_SPI_IsActiveFlag_MODF(spix))
            {
              res = SPI_HW_RES(OS_IO_ERROR);
              goto cleanup;
            }

          while (LL_SPI_IsActiveFlag_RXP(spix) && rx_idx < chunk)
            {
              uint8_t rx_byte = LL_SPI_ReceiveData8(spix);
              if (rx_buf != NULL)
                {
                  rx_buf[offset + rx_idx] = rx_byte;
                }
              rx_idx++;
              progressed = true;
            }

          /* Cap in-flight TX lead to < 8 bytes (SPI4/5/6 FIFO depth = 8B) so
           * preemption by ISRs or higher-priority threads never causes OVR.
           */
          while (tx_idx < chunk &&
                 (tx_idx - rx_idx) < 8u &&
                 LL_SPI_IsActiveFlag_TXP(spix))
            {
              uint8_t tx_byte =
                  tx_buf != NULL ? tx_buf[offset + tx_idx] : 0xFFu;
              LL_SPI_TransmitData8(spix, tx_byte);
              tx_idx++;
              progressed = true;
            }

          if (!progressed)
            {
              if (abort_flag != NULL && *abort_flag)
                {
                  res = SPI_HW_RES(OS_CANCELLED);
                  goto cleanup;
                }
              if (os_typed_deadline_expired(deadline))
                {
                  res = SPI_HW_RES(OS_TIMEOUT);
                  goto cleanup;
                }
            }
        }

      while (!LL_SPI_IsActiveFlag_EOT(spix))
        {
          if (LL_SPI_IsActiveFlag_OVR(spix) ||
              LL_SPI_IsActiveFlag_UDR(spix) ||
              LL_SPI_IsActiveFlag_FRE(spix) ||
              LL_SPI_IsActiveFlag_MODF(spix))
            {
              res = SPI_HW_RES(OS_IO_ERROR);
              goto cleanup;
            }
          if (abort_flag != NULL && *abort_flag)
            {
              res = SPI_HW_RES(OS_CANCELLED);
              goto cleanup;
            }
          if (os_typed_deadline_expired(deadline))
            {
              res = SPI_HW_RES(OS_TIMEOUT);
              goto cleanup;
            }
        }

      LL_SPI_Disable(spix);
      clear_all_spi_flags(spix);
      offset += chunk;
    }

cleanup:
  flags = spin_lock_irqsave(&port->lock);
  LL_SPI_Disable(spix);
  clear_all_spi_flags(spix);
  port->xfer_active = false;
  port->active_is_dma = false;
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

  if (!port->configured || len == 0u || (tx_buf == NULL && rx_buf == NULL))
    {
      return SPI_HW_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&port->lock);
  if (port->xfer_active)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SPI_HW_RES(OS_BUSY);
    }

  port->tx_buf = tx_buf;
  port->rx_buf = rx_buf;
  port->xfer_len = len;
  port->xfer_done = 0u;
  port->irq_tx_idx = 0u;
  port->irq_rx_idx = 0u;
  port->active_is_dma = false;
  port->xfer_active = true;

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
  SPI_TypeDef *spix = port->hal.Instance;
  irqstate_t flags;
  os_result res;

  (void)is_last_chunk;

  if (!port->configured || len == 0u || len > STM32H7_SPI_MAX_TSIZE ||
      tx_dma_addr == 0u || rx_dma_addr == 0u)
    {
      return SPI_HW_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&port->lock);
  if (port->xfer_active)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SPI_HW_RES(OS_BUSY);
    }

  port->step_len = len;
  port->rx_dma_done = false;
  port->tx_dma_done = false;
  port->dma_waiting_eot = false;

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
      &port->rx_dma_tok,
      false,
      rx_inc,
      (uintptr_t)LL_SPI_DMA_GetRxRegAddr(spix),
      rx_dma_addr,
      len,
      &port->rx_dma_listener);
  if (res.code != OS_OK)
    {
      LL_SPI_DisableDMAReq_RX(spix);
      spin_unlock_irqrestore(&port->lock, flags);
      return res;
    }

  res = stm32h7_dma_start_oneshot(
      &port->tx_dma_tok,
      true,
      tx_inc,
      (uintptr_t)LL_SPI_DMA_GetTxRegAddr(spix),
      tx_dma_addr,
      len,
      &port->tx_dma_listener);
  if (res.code != OS_OK)
    {
      LL_SPI_DisableDMAReq_RX(spix);
      spin_unlock_irqrestore(&port->lock, flags);
      (void)stm32h7_dma_stop_sync(&port->rx_dma_tok, len);
      return res;
    }

  port->active_is_dma = true;
  port->xfer_active = true;
  LL_SPI_EnableIT_OVR(spix);
  LL_SPI_EnableIT_UDR(spix);
  LL_SPI_EnableIT_FRE(spix);
  LL_SPI_EnableIT_MODF(spix);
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
  SPI_TypeDef *spix = port->hal.Instance;
  bool was_dma = false;
  uint32_t step_len = 0u;
  irqstate_t flags;

  flags = spin_lock_irqsave(&port->lock);
  if (!port->xfer_active)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }

  disable_all_spi_irqs(spix);
#ifdef CONFIG_OS_DMA
  was_dma = port->active_is_dma;
  step_len = port->step_len;
  if (was_dma)
    {
      LL_SPI_DisableDMAReq_TX(spix);
      LL_SPI_DisableDMAReq_RX(spix);
      port->dma_waiting_eot = false;
    }
#endif
  port->xfer_active = false;
  port->active_is_dma = false;
  spin_unlock_irqrestore(&port->lock, flags);

#ifdef CONFIG_OS_DMA
  if (was_dma)
    {
      (void)stm32h7_dma_stop_sync(&port->tx_dma_tok, step_len);
      (void)stm32h7_dma_stop_sync(&port->rx_dma_tok, step_len);
    }
#else
  (void)was_dma;
  (void)step_len;
#endif

  flags = spin_lock_irqsave(&port->lock);
  LL_SPI_Disable(spix);
  clear_all_spi_flags(spix);
  spin_unlock_irqrestore(&port->lock, flags);
}

static os_result stm32h7_spi_shutdown(os_spi_backend *hw)
{
  stm32h7_spi_port *port = OS_CONTAINER_OF(hw, stm32h7_spi_port, backend);

  stm32h7_spi_abort(hw);
  if (port->configured)
    {
      (void)HAL_SPI_DeInit(&port->hal);
      port->configured = false;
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

static os_result stm32h7_spi_probe(
    const os_device_desc *dev,
    const struct stm32h7_spi_driver_config *cfg)
{
  const os_spi_family_config_t *fam_cfg;
  stm32h7_spi_port *port;
  bool irq_attached = false;
  os_result res;

  if (dev == NULL || cfg == NULL || cfg->instance == NULL)
    {
      return SPI_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return SPI_HW_RES(OS_UNAVAILABLE);
    }

  fam_cfg = (const os_spi_family_config_t *)(uintptr_t)dev->family_config;
  if (fam_cfg == NULL)
    {
      return SPI_HW_RES(OS_CONFIG_CONFLICT);
    }

  port = (stm32h7_spi_port *)dev->drv_priv;
  memset(port, 0, sizeof(*port));
  port->in_use              = true;
  port->dev                 = dev;
  port->hw_cfg              = cfg;
  port->hal.Instance        = cfg->instance;
  port->backend.ops         = &g_stm32h7_spi_ops;
  port->irq_listener.on_irq = stm32h7_spi_irq_handler;
  spin_lock_init(&port->lock);

  if (fam_cfg->dma.tx_mode > OS_TRANSPORT_DMA ||
      fam_cfg->dma.rx_mode > OS_TRANSPORT_DMA ||
      fam_cfg->dma.tx_mode != fam_cfg->dma.rx_mode)
    {
      memset(port, 0, sizeof(*port));
      return SPI_HW_RES(OS_CONFIG_CONFLICT);
    }

#ifdef CONFIG_OS_DMA
  port->rx_dma_listener.on_dma_event = on_spi_rx_dma_event;
  port->tx_dma_listener.on_dma_event = on_spi_tx_dma_event;
  if (fam_cfg->dma.tx_mode == OS_TRANSPORT_DMA ||
      fam_cfg->dma.rx_mode == OS_TRANSPORT_DMA)
    {
      if (stm32h7_count_resources(dev, OS_RESOURCE_DMA) < 2u)
        {
          memset(port, 0, sizeof(*port));
          return SPI_HW_RES(OS_CONFIG_CONFLICT);
        }
    }
#else
  if (fam_cfg->dma.tx_mode == OS_TRANSPORT_DMA ||
      fam_cfg->dma.rx_mode == OS_TRANSPORT_DMA)
    {
      memset(port, 0, sizeof(*port));
      return SPI_HW_RES(OS_UNSUPPORTED);
    }
#endif

  if (fam_cfg->dma.tx_mode != OS_TRANSPORT_POLL ||
      fam_cfg->dma.rx_mode != OS_TRANSPORT_POLL)
    {
      res = os_device_irq_attach(dev, 0u, &port->irq_listener);
      if (res.code != OS_OK)
        {
          memset(port, 0, sizeof(*port));
          return res;
        }
      irq_attached = true;
    }

  port->family_bus = os_spi_backend_register(dev, &port->backend);
  if (port->family_bus == NULL)
    {
      /* H9: roll back IRQ attach on probe failure */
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
      return SPI_HW_RES(OS_CONFIG_CONFLICT);
    }

  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_spi_driver,
                    struct stm32h7_spi_driver_config,
                    stm32h7_spi_priv_storage,
                    stm32h7_spi_probe);
