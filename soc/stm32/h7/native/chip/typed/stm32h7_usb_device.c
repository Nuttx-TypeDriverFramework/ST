/* STM32H7 USB OTG Device Backend Driver (ST LL Plan A, Zero HAL_PCD_IRQHandler)
 *
 * Serialization contract (usb_dev v3 Invariant I5, backend/usb_dev.h):
 *  - Controller & endpoint hooks (set_address through ep_abort) are invoked by
 *    usb_dev.c while holding its IRQ-safe controller spinlock (masking
 *    on_usb_irq() on UP Cortex-M7). Host multi-thread mock tests MUST serialize
 *    on_usb_irq() with backend calls.
 *  - start() and stop() run unlocked in task context under usb_dev lifecycle
 *    serialization (stop() runs after bus_ref drains to zero).
 */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/typed/backend/usb_dev.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#include <nuttx/typed/usb_spec.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_usb_device.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7_dwt_wait.h>
#include <stm32h7xx_ll_usb.h>

#include "stm32h7_bus_irq_map.h"
#include "stm32h7_res_helpers.h"

#define STM32H7_USB_MAX_EPS          9u
#define STM32H7_USB_FIFO_WORDS_MAX   1024u
#define STM32H7_USB_DMA_RESERVE      18u
#define STM32H7_USB_MIN_TX_FIFO      16u
#define STM32H7_USB_MIN_RX_FIFO      16u
#define STM32H7_USB_CLK_MIN_HZ       UINT64_C(47880000)
#define STM32H7_USB_CLK_MAX_HZ       UINT64_C(48120000)
#define STM32H7_USB33_TIMEOUT_MS     50u
#define STM32H7_USB_EPINT_CLEAR_ALL  UINT32_C(0xFB7F)
#define STM32H7_USB_XFRSIZ_MAX       UINT32_C(0x7FFFF)
#define STM32H7_USB_PKTCNT_MAX       1023u

#define USB_HW_RES(c)                ((os_result){ (c), OS_DOMAIN_USB, 0u, 0u })

_Static_assert(USB_OTG_ULPI_PHY == 1U, "USB_OTG_ULPI_PHY mismatch");
_Static_assert(USB_OTG_EMBEDDED_PHY == 2U, "USB_OTG_EMBEDDED_PHY mismatch");
_Static_assert(USBD_HS_SPEED == 0U, "USBD_HS_SPEED mismatch");
_Static_assert(USBD_FS_SPEED == 2U, "USBD_FS_SPEED mismatch");

typedef struct stm32h7_usb_device_port
{
  os_usb_udc_backend                             hw;
  os_irq_listener                                irq_listener;
  const os_device_desc                          *dev;
  const struct stm32h7_usb_device_driver_config *hw_cfg;
  USB_OTG_GlobalTypeDef                         *usb;
  USB_OTG_EPTypeDef                              in_ep[STM32H7_USB_MAX_EPS];
  USB_OTG_EPTypeDef                              out_ep[STM32H7_USB_MAX_EPS];
  uint8_t                                       *zlp_tx_heap;
  uint8_t                                       *zlp_rx_heap;
  uintptr_t                                      zlp_tx_dma;
  uintptr_t                                      zlp_rx_dma;
  uint32_t                                       hclk_hz;
  uint32_t                                       abort_timeout_count;
  uint32_t                                       ahberr_count;
  uint8_t                                        slave_setup[8];
  bool                                           irq_attached;
  bool                                           started;
  bool                                           hw_faulted;
  bool                                           zlp_leaked;
} stm32h7_usb_device_port;

_Static_assert(sizeof(stm32h7_usb_device_port) <=
               sizeof(stm32h7_usb_device_priv_storage),
               "stm32h7_usb_device_priv_storage too small");
_Static_assert(_Alignof(stm32h7_usb_device_port) <=
               _Alignof(stm32h7_usb_device_priv_storage),
               "stm32h7_usb_device_priv_storage alignment insufficient");

#define STM32H7_USB_ZLP_TX_DUMMY_BYTES 32u
#define STM32H7_USB_ZLP_RX_DUMMY_BYTES 1024u

#ifdef CONFIG_OS_DMA
/* 32B-aligned static dummy buffers for DMA-mode ZLP transfers.
 * Validated in start() via os_dma_resolve_range(STM32H7_USB_OTG_DMA_MASTER_ID);
 * if .bss resides in DMA-unreachable memory (e.g. DTCM), start() falls back to
 * os_dma_alloc() and frees in stop() / start() rollback.
 */
_Alignas(32) static uint8_t g_usb_zlp_tx_dummy[STM32H7_USB_ZLP_TX_DUMMY_BYTES];
_Alignas(32) static uint8_t g_usb_zlp_rx_dummy[STM32H7_USB_ZLP_RX_DUMMY_BYTES];
#endif

static inline os_usb_dev_port *usb_owner(const stm32h7_usb_device_port *priv)
{
  return __atomic_load_n(&priv->hw.owner, __ATOMIC_ACQUIRE);
}

static inline bool usb_is_started(const stm32h7_usb_device_port *priv)
{
  return __atomic_load_n(&priv->started, __ATOMIC_ACQUIRE);
}

static inline void usb_set_started(stm32h7_usb_device_port *priv, bool started)
{
  __atomic_store_n(&priv->started, started, __ATOMIC_RELEASE);
}

static inline bool usb_is_faulted(const stm32h7_usb_device_port *priv)
{
  return __atomic_load_n(&priv->hw_faulted, __ATOMIC_ACQUIRE);
}

static inline void usb_set_faulted(stm32h7_usb_device_port *priv, bool faulted)
{
  __atomic_store_n(&priv->hw_faulted, faulted, __ATOMIC_RELEASE);
}

static inline stm32h7_usb_device_port *port_from_hw(os_usb_udc_backend *hw)
{
  return hw != NULL ? OS_CONTAINER_OF(hw, stm32h7_usb_device_port, hw) : NULL;
}

static inline bool dwc2_xfer_fits_hw(uint8_t epnum,
                                     uint32_t len,
                                     uint32_t mps,
                                     bool is_out)
{
  uint32_t pktcnt;

  if (epnum == 0u || len == 0u)
    {
      return true;
    }

  if (mps == 0u || len > STM32H7_USB_XFRSIZ_MAX)
    {
      return false;
    }

  pktcnt = (len + mps - 1u) / mps;
  if (pktcnt > STM32H7_USB_PKTCNT_MAX)
    {
      return false;
    }

  return !(is_out && (pktcnt * mps) > STM32H7_USB_XFRSIZ_MAX);
}

static inline uint8_t map_os_ep_type(os_usb_ep_type type)
{
  switch (type)
    {
      case OS_USB_EP_TYPE_CONTROL:     return EP_TYPE_CTRL;
      case OS_USB_EP_TYPE_ISOCHRONOUS: return EP_TYPE_ISOC;
      case OS_USB_EP_TYPE_BULK:        return EP_TYPE_BULK;
      case OS_USB_EP_TYPE_INTERRUPT:   return EP_TYPE_INTR;
      default:                         return EP_TYPE_BULK;
    }
}

static inline os_usb_speed map_ll_speed(uint8_t ll_speed)
{
  return (ll_speed == USBD_HS_SPEED) ? OS_USB_SPEED_HIGH : OS_USB_SPEED_FULL;
}

static bool usb_wait_ahbidl_dwt(const stm32h7_usb_device_port *priv,
                                uint32_t timeout_us)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  stm32h7_dwt_wait_t wait;

  stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                         timeout_us, 16384u);
  while (READ_BIT(usb->GRSTCTL, USB_OTG_GRSTCTL_AHBIDL) == 0u &&
         !stm32h7_dwt_wait_expired(&wait))
    {
      __NOP();
    }

  return READ_BIT(usb->GRSTCTL, USB_OTG_GRSTCTL_AHBIDL) != 0u;
}

static bool usb_flush_tx_fifo_dwt(stm32h7_usb_device_port *priv, uint32_t num)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  stm32h7_dwt_wait_t wait;

  if (!usb_wait_ahbidl_dwt(priv, 2000u))
    {
      return false;
    }

  WRITE_REG(usb->GRSTCTL,
            USB_OTG_GRSTCTL_TXFFLSH |
            ((num & UINT32_C(0x1F)) << USB_OTG_GRSTCTL_TXFNUM_Pos));
  stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                         2000u, 8192u);
  while (READ_BIT(usb->GRSTCTL, USB_OTG_GRSTCTL_TXFFLSH) != 0u &&
         !stm32h7_dwt_wait_expired(&wait))
    {
      __NOP();
    }

  return READ_BIT(usb->GRSTCTL, USB_OTG_GRSTCTL_TXFFLSH) == 0u;
}

static bool usb_flush_rx_fifo_dwt(stm32h7_usb_device_port *priv)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  stm32h7_dwt_wait_t wait;

  if (!usb_wait_ahbidl_dwt(priv, 2000u))
    {
      return false;
    }

  WRITE_REG(usb->GRSTCTL, USB_OTG_GRSTCTL_RXFFLSH);
  stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                         2000u, 8192u);
  while (READ_BIT(usb->GRSTCTL, USB_OTG_GRSTCTL_RXFFLSH) != 0u &&
         !stm32h7_dwt_wait_expired(&wait))
    {
      __NOP();
    }

  return READ_BIT(usb->GRSTCTL, USB_OTG_GRSTCTL_RXFFLSH) == 0u;
}

static void usb_isolate_hw_fault(stm32h7_usb_device_port *priv)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  uintptr_t USBx_BASE = (uintptr_t)usb;

  __atomic_fetch_add(&priv->abort_timeout_count, 1u, __ATOMIC_RELAXED);

  if (usb_wait_ahbidl_dwt(priv, 5000u))
    {
      stm32h7_dwt_wait_t wait;

      WRITE_REG(usb->GRSTCTL, USB_OTG_GRSTCTL_CSRST);
      stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                             2000u, 8192u);
      while (READ_BIT(usb->GRSTCTL, USB_OTG_GRSTCTL_CSRST) != 0u &&
             !stm32h7_dwt_wait_expired(&wait))
        {
          __NOP();
        }

      /* Wait >= 3 PHY cycles (~63 ns at 48 MHz) after CSRST clears */
      stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                             1u, 64u);
      while (!stm32h7_dwt_wait_expired(&wait))
        {
          __NOP();
        }
    }

  (void)USB_DisableGlobalInt(usb);
  SET_BIT(USBx_DEVICE->DCTL, USB_OTG_DCTL_SDIS);
  usb_set_faulted(priv, true);
}

static void reset_ep_state(stm32h7_usb_device_port *priv)
{
  uint8_t i;

  memset(priv->in_ep, 0, sizeof(priv->in_ep));
  memset(priv->out_ep, 0, sizeof(priv->out_ep));

  for (i = 0u; i < priv->hw_cfg->dev_endpoints; i++)
    {
      priv->in_ep[i].is_in       = 1u;
      priv->in_ep[i].num         = i;
      priv->in_ep[i].tx_fifo_num = i;
      priv->in_ep[i].type        = (i == 0u) ? EP_TYPE_CTRL : EP_TYPE_BULK;
      priv->in_ep[i].maxpacket   = (i == 0u) ? USB_OTG_MAX_EP0_SIZE : 0u;

      priv->out_ep[i].is_in       = 0u;
      priv->out_ep[i].num         = i;
      priv->out_ep[i].tx_fifo_num = 0u;
      priv->out_ep[i].type        = (i == 0u) ? EP_TYPE_CTRL : EP_TYPE_BULK;
      priv->out_ep[i].maxpacket   = (i == 0u) ? USB_OTG_MAX_EP0_SIZE : 0u;
    }
}

#ifdef CONFIG_OS_DMA
static void usb_release_zlp_buffers(stm32h7_usb_device_port *priv)
{
  if (priv->zlp_tx_heap != NULL)
    {
      (void)os_dma_free(priv->zlp_tx_heap);
      priv->zlp_tx_heap = NULL;
    }
  if (priv->zlp_rx_heap != NULL)
    {
      (void)os_dma_free(priv->zlp_rx_heap);
      priv->zlp_rx_heap = NULL;
    }
  priv->zlp_tx_dma = 0u;
  priv->zlp_rx_dma = 0u;
}

static os_result usb_resolve_or_alloc_zlp(uint8_t *static_buf,
                                          size_t len,
                                          uint8_t req_access,
                                          bool clean_zero,
                                          uint8_t **out_heap,
                                          uintptr_t *out_dma)
{
  uint8_t *buf;
  uint8_t *heap_buf = NULL;
  uintptr_t dma_addr = 0u;
  os_result rc;

  rc = os_dma_resolve_range(STM32H7_USB_OTG_DMA_MASTER_ID,
                            (uintptr_t)static_buf, len,
                            req_access, &dma_addr);
  if (rc.code == OS_OK && stm32h7_addr_fits_u32(dma_addr, len))
    {
      buf = static_buf;
    }
  else
    {
      rc = os_dma_alloc(STM32H7_USB_OTG_DMA_MASTER_ID,
                        OS_DMA_ALLOC_FAST,
                        len,
                        STM32H7_DCACHE_LINE_BYTES,
                        &heap_buf,
                        &dma_addr);
      if (rc.code != OS_OK)
        {
          *out_heap = NULL;
          *out_dma  = 0u;
          return rc;
        }
      buf = heap_buf;
    }

  if (clean_zero)
    {
      memset(buf, 0, len);
      rc = os_dma_sync_range((uintptr_t)buf, len, OS_DMA_SYNC_CLEAN);
    }
  else
    {
      rc = os_dma_sync_range((uintptr_t)buf, len, OS_DMA_SYNC_INVALIDATE);
    }

  if (rc.code != OS_OK)
    {
      if (heap_buf != NULL)
        {
          (void)os_dma_free(heap_buf);
        }
      *out_heap = NULL;
      *out_dma  = 0u;
      return rc;
    }

  *out_heap = heap_buf;
  *out_dma  = dma_addr;
  return OS_RESULT_OK;
}

static os_result usb_prepare_zlp_buffers(stm32h7_usb_device_port *priv)
{
  os_result rc;

  usb_release_zlp_buffers(priv);

  rc = usb_resolve_or_alloc_zlp(g_usb_zlp_tx_dummy, sizeof(g_usb_zlp_tx_dummy),
                                OS_MEMORY_ACCESS_READ, true,
                                &priv->zlp_tx_heap, &priv->zlp_tx_dma);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  rc = usb_resolve_or_alloc_zlp(g_usb_zlp_rx_dummy, sizeof(g_usb_zlp_rx_dummy),
                                OS_MEMORY_ACCESS_WRITE, false,
                                &priv->zlp_rx_heap, &priv->zlp_rx_dma);
  if (rc.code != OS_OK)
    {
      usb_release_zlp_buffers(priv);
      return rc;
    }

  return OS_RESULT_OK;
}
#else
static void usb_release_zlp_buffers(stm32h7_usb_device_port *priv)
{
  priv->zlp_tx_heap = NULL;
  priv->zlp_rx_heap = NULL;
  priv->zlp_tx_dma  = 0u;
  priv->zlp_rx_dma  = 0u;
}

static os_result usb_prepare_zlp_buffers(stm32h7_usb_device_port *priv)
{
  usb_release_zlp_buffers(priv);
  return USB_HW_RES(OS_CONFIG_CONFLICT);
}
#endif

static os_result wait_usb33_voltage_ready(void)
{
  uint32_t start_tick = HAL_GetTick();

  /* VDD33USB is externally supplied: enable voltage detector ONLY. */
  HAL_PWREx_EnableUSBVoltageDetector();

  while (__HAL_PWR_GET_FLAG(PWR_FLAG_USB33RDY) == 0u)
    {
      if ((HAL_GetTick() - start_tick) >= STM32H7_USB33_TIMEOUT_MS)
        {
          return USB_HW_RES(OS_TIMEOUT);
        }
    }

  return OS_RESULT_OK;
}

static void usb_select_crs_sync(
    const struct stm32h7_usb_device_driver_config *cfg)
{
  uint32_t sync_src = RCC_CRS_SYNC_SOURCE_USB1;

  if (cfg->phy_itface != USB_OTG_EMBEDDED_PHY ||
      __HAL_RCC_GET_USB_SOURCE() != RCC_USBCLKSOURCE_HSI48)
    {
      return;
    }

#ifdef USB2_OTG_FS
  if (cfg->instance == USB2_OTG_FS)
    {
      sync_src = RCC_CRS_SYNC_SOURCE_USB2;
    }
#endif
  stm32h7_clock_select_usb_crs_sync(sync_src);
}

static void usb_program_fifos(USB_OTG_GlobalTypeDef *usb,
                              const struct stm32h7_usb_device_driver_config *cfg)
{
  uint32_t tx_offset = cfg->rx_fifo_words;
  uint32_t i;

  /* Direct DWC2 FIFO SRAM sizing avoids a 1,256 B dummy PCD_HandleTypeDef */
  WRITE_REG(usb->GRXFSIZ, tx_offset);
  for (i = 0u; i < cfg->tx_fifo_count; i++)
    {
      uint32_t fifo_words = cfg->tx_fifo_words[i];
      uint32_t reg_val = (fifo_words << 16) | tx_offset;

      if (i == 0u)
        {
          WRITE_REG(usb->DIEPTXF0_HNPTXFSIZ, reg_val);
        }
      else
        {
          WRITE_REG(usb->DIEPTXF[i - 1u], reg_val);
        }
      tx_offset += fifo_words;
    }
}

/* =========================================================================
 * os_usb_udc_backend_ops Implementation (ST LL Plan A)
 * ========================================================================= */

static os_result stm32h7_usb_start(os_usb_udc_backend *hw,
                                   uintptr_t setup_dma_addr)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  const struct stm32h7_usb_device_driver_config *cfg;
  USB_OTG_GlobalTypeDef *usb;
  USB_OTG_CfgTypeDef ll_cfg;
  os_result res;

  if (priv == NULL || priv->hw_cfg == NULL || priv->usb == NULL)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (priv->zlp_leaked)
    {
      return USB_HW_RES(OS_IO_ERROR);
    }

  cfg = priv->hw_cfg;
  usb = priv->usb;

  if (cfg->dma_enable && setup_dma_addr == 0u)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (cfg->dma_enable)
    {
      res = usb_prepare_zlp_buffers(priv);
      if (res.code != OS_OK)
        {
          return res;
        }
    }

  if (cfg->phy_itface == USB_OTG_EMBEDDED_PHY)
    {
      res = wait_usb33_voltage_ready();
      if (res.code != OS_OK)
        {
          goto fail;
        }
    }

  memset(&ll_cfg, 0, sizeof(ll_cfg));
  ll_cfg.dev_endpoints       = cfg->dev_endpoints;
  ll_cfg.dma_enable          = cfg->dma_enable ? 1u : 0u;
  ll_cfg.speed               = cfg->speed;
  ll_cfg.ep0_mps             = USB_OTG_MAX_EP0_SIZE;
  ll_cfg.phy_itface          = cfg->phy_itface;
  ll_cfg.vbus_sensing_enable = cfg->vbus_sensing_enable ? 1u : 0u;

  (void)USB_DisableGlobalInt(usb);
  if (USB_CoreInit(usb, ll_cfg) != HAL_OK ||
      USB_SetCurrentMode(usb, USB_DEVICE_MODE) != HAL_OK ||
      USB_DevInit(usb, ll_cfg) != HAL_OK)
    {
      res = USB_HW_RES(OS_IO_ERROR);
      goto fail;
    }

  priv->hclk_hz = HAL_RCC_GetHCLKFreq();
  usb_set_faulted(priv, false);

  if (!cfg->dma_enable)
    {
      SET_BIT(usb->GAHBCFG, USB_OTG_GAHBCFG_TXFELVL);
    }

  USB_MASK_INTERRUPT(usb,
                     USB_OTG_GINTMSK_IISOIXFRM | USB_OTG_GINTMSK_PXFRM_IISOOXFRM);
  usb_program_fifos(usb, cfg);

  reset_ep_state(priv);
  (void)USB_ActivateEndpoint(usb, &priv->in_ep[0]);
  (void)USB_ActivateEndpoint(usb, &priv->out_ep[0]);
  if (!cfg->dma_enable)
    {
      (void)USB_EP0_OutStart(usb, 0u, NULL);
    }

  if (!priv->irq_attached)
    {
      res = os_device_irq_attach(priv->dev, 0u, &priv->irq_listener);
      if (res.code != OS_OK)
        {
          res = USB_HW_RES(res.code);
          goto fail;
        }
      priv->irq_attached = true;
    }

  usb_set_started(priv, true);
  usb_select_crs_sync(cfg);
  (void)USB_DevConnect(usb);
  (void)USB_EnableGlobalInt(usb);
  return OS_RESULT_OK;

fail:
  usb_release_zlp_buffers(priv);
  return res;
}

static void stm32h7_usb_stop(os_usb_udc_backend *hw)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  USB_OTG_GlobalTypeDef *usb;
  uintptr_t USBx_BASE;
  uint32_t ep_cnt;
  uint32_t i;
  bool ahbidl_ok;

  if (priv == NULL || priv->usb == NULL)
    {
      return;
    }

  usb       = priv->usb;
  USBx_BASE = (uintptr_t)usb;
  ep_cnt    = (priv->hw_cfg != NULL &&
               priv->hw_cfg->dev_endpoints <= STM32H7_USB_MAX_EPS)
                ? priv->hw_cfg->dev_endpoints
                : STM32H7_USB_MAX_EPS;

  /* Run disconnect/flush unlocked (usb_dev.c guarantees bus_ref == 0). */
  usb_set_started(priv, false);
  (void)USB_DisableGlobalInt(usb);

  if (priv->irq_attached)
    {
      os_device_irq_disable(priv->dev);
      (void)os_device_irq_detach(priv->dev, 0u);
      priv->irq_attached = false;
    }

  (void)USB_DevDisconnect(usb);

  /* Explicit DWC2 mask/clear without unbounded LL FIFO flushes */
  WRITE_REG(usb->GINTMSK, 0u);
  WRITE_REG(USBx_DEVICE->DIEPMSK, 0u);
  WRITE_REG(USBx_DEVICE->DOEPMSK, 0u);
  WRITE_REG(USBx_DEVICE->DAINTMSK, 0u);
  WRITE_REG(USBx_DEVICE->DIEPEMPMSK, 0u);
  for (i = 0u; i < ep_cnt; i++)
    {
      CLEAR_IN_EP_INTR(i, STM32H7_USB_EPINT_CLEAR_ALL);
      CLEAR_OUT_EP_INTR(i, STM32H7_USB_EPINT_CLEAR_ALL);
    }

  /* Wait DWT-bounded for AHB master idle before clearing DMAEN or flushing */
  ahbidl_ok = usb_wait_ahbidl_dwt(priv, 5000u);
  if (ahbidl_ok)
    {
      CLEAR_BIT(usb->GAHBCFG, USB_OTG_GAHBCFG_DMAEN);
      if (!usb_is_faulted(priv))
        {
          (void)usb_flush_rx_fifo_dwt(priv);
          (void)usb_flush_tx_fifo_dwt(priv, 0x10u);
        }
    }

  if (priv->hw_cfg != NULL && priv->hw_cfg->dma_enable && !ahbidl_ok)
    {
      priv->zlp_leaked = true;
    }
  else if (!priv->zlp_leaked)
    {
      usb_release_zlp_buffers(priv);
    }
}

static os_result stm32h7_usb_set_address(os_usb_udc_backend *hw, uint8_t addr)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);

  if (priv == NULL || priv->usb == NULL || addr > 127u)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (usb_is_faulted(priv))
    {
      return USB_HW_RES(OS_IO_ERROR);
    }

  return USB_SetDevAddress(priv->usb, addr) == HAL_OK
           ? OS_RESULT_OK
           : USB_HW_RES(OS_IO_ERROR);
}

static os_result stm32h7_usb_ep0_arm_setup(os_usb_udc_backend *hw,
                                           uintptr_t setup_dma_addr)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  uintptr_t USBx_BASE;
  uint32_t doepctl0;
  uint32_t doepint0;
  uint32_t doeptsiz0;
  bool stupcnt_full;

  if (priv == NULL || priv->usb == NULL || priv->hw_cfg == NULL)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (usb_is_faulted(priv))
    {
      return USB_HW_RES(OS_IO_ERROR);
    }

  if (priv->hw_cfg->dma_enable && setup_dma_addr == 0u)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  priv->out_ep[0].xfer_buff  = NULL;
  priv->out_ep[0].xfer_len   = 0u;
  priv->out_ep[0].xfer_size  = 0u;
  priv->out_ep[0].xfer_count = 0u;

  USBx_BASE = (uintptr_t)priv->usb;
  doepctl0  = READ_REG(USBx_OUTEP(0u)->DOEPCTL);
  doepint0  = READ_REG(USBx_OUTEP(0u)->DOEPINT);
  doeptsiz0 = READ_REG(USBx_OUTEP(0u)->DOEPTSIZ);

  /* Never rewind DOEPTSIZ0 / DOEPDMA0 while a new SETUP is already pending. */
  if ((doepctl0 & USB_OTG_DOEPCTL_EPENA) != 0u &&
      (doepint0 & (USB_OTG_DOEPINT_STPKTRX | USB_OTG_DOEPINT_STUP)) != 0u)
    {
      return OS_RESULT_OK;
    }

  stupcnt_full = (doeptsiz0 & USB_OTG_DOEPTSIZ_STUPCNT) ==
                 (3u << USB_OTG_DOEPTSIZ_STUPCNT_Pos);

  /* On STM32H7 (GSNPSID > 3.00a), ST LL USB_EP0_OutStart() silently skips
   * reloading STUPCNT whenever EPENA == 1. Program DOEPTSIZ0 directly in both
   * DMA and Slave modes (only setting EPENA|USBAEP in DMA mode).
   */
  if (priv->hw_cfg->dma_enable)
    {
      uint32_t dma_addr32 = (uint32_t)setup_dma_addr;
      uint32_t doepdma0   = READ_REG(USBx_OUTEP(0u)->DOEPDMA);

      if ((doepctl0 & USB_OTG_DOEPCTL_EPENA) == 0u ||
          doepdma0 != dma_addr32 ||
          !stupcnt_full)
        {
          WRITE_REG(USBx_OUTEP(0u)->DOEPTSIZ,
                    (USB_OTG_DOEPTSIZ_PKTCNT & (1u << 19)) |
                    (3u * 8u) |
                    USB_OTG_DOEPTSIZ_STUPCNT);
          WRITE_REG(USBx_OUTEP(0u)->DOEPDMA, dma_addr32);
          SET_BIT(USBx_OUTEP(0u)->DOEPCTL,
                  USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_USBAEP);
        }
    }
  else
    {
      WRITE_REG(USBx_OUTEP(0u)->DOEPTSIZ,
                (USB_OTG_DOEPTSIZ_PKTCNT & (1u << 19)) |
                (3u * 8u) |
                USB_OTG_DOEPTSIZ_STUPCNT);
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_usb_ep_open(os_usb_udc_backend *hw,
                                     uint8_t ep_addr,
                                     os_usb_ep_type type,
                                     uint16_t mps)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  uint8_t epnum = os_usb_ep_num(ep_addr);
  bool is_in = os_usb_ep_is_in(ep_addr);
  uint8_t ll_speed;
  bool is_hs;
  uint16_t max_mps;
  USB_OTG_EPTypeDef *ep;
  HAL_StatusTypeDef st;

  if (priv == NULL || priv->usb == NULL || priv->hw_cfg == NULL ||
      epnum == 0u || epnum >= priv->hw_cfg->dev_endpoints || mps == 0u)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (usb_is_faulted(priv))
    {
      return USB_HW_RES(OS_IO_ERROR);
    }

  if (type == OS_USB_EP_TYPE_CONTROL)
    {
      return USB_HW_RES(OS_UNSUPPORTED);
    }

  ll_speed = USB_GetDevSpeed(priv->usb);
  if (ll_speed != USBD_HS_SPEED && ll_speed != USBD_FS_SPEED)
    {
      return USB_HW_RES(OS_UNSUPPORTED);
    }

  is_hs = (priv->hw_cfg->speed == USBD_HS_SPEED) &&
          (ll_speed == USBD_HS_SPEED);
  switch (type)
    {
      case OS_USB_EP_TYPE_BULK:
        max_mps = is_hs ? 512u : 64u;
        break;
      case OS_USB_EP_TYPE_INTERRUPT:
        max_mps = is_hs ? 1024u : 64u;
        break;
      case OS_USB_EP_TYPE_ISOCHRONOUS:
        max_mps = is_hs ? 1024u : 1023u;
        break;
      default:
        return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (mps > max_mps)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (is_in && ((uint32_t)epnum >= priv->hw_cfg->tx_fifo_count ||
                (((uint32_t)mps + 3u) / 4u) > priv->hw_cfg->tx_fifo_words[epnum]))
    {
      return USB_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (!is_in && (((uint32_t)mps + 3u) / 4u) > priv->hw_cfg->rx_fifo_words)
    {
      return USB_HW_RES(OS_CONFIG_CONFLICT);
    }

  ep = is_in ? &priv->in_ep[epnum] : &priv->out_ep[epnum];
  ep->num         = epnum;
  ep->is_in       = is_in ? 1u : 0u;
  ep->is_stall    = 0u;
  ep->type        = map_os_ep_type(type);
  ep->maxpacket   = mps;
  ep->tx_fifo_num = is_in ? epnum : 0u;
  ep->xfer_buff   = NULL;
  ep->xfer_len    = 0u;
  ep->xfer_count  = 0u;
  ep->xfer_size   = 0u;
  ep->dma_addr    = 0u;

  /* Clear any sticky hardware STALL bit before activating endpoint */
  (void)USB_EPClearStall(priv->usb, ep);
  st = USB_ActivateEndpoint(priv->usb, ep);
  return st == HAL_OK ? OS_RESULT_OK : USB_HW_RES(OS_IO_ERROR);
}

static void stm32h7_usb_ep_close(os_usb_udc_backend *hw, uint8_t ep_addr)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  uint8_t epnum = os_usb_ep_num(ep_addr);
  bool is_in = os_usb_ep_is_in(ep_addr);
  USB_OTG_EPTypeDef *ep;

  if (priv == NULL || priv->usb == NULL || priv->hw_cfg == NULL ||
      epnum == 0u || epnum >= priv->hw_cfg->dev_endpoints)
    {
      return;
    }

  ep = is_in ? &priv->in_ep[epnum] : &priv->out_ep[epnum];
  /* Populate num/is_in before LL calls so even a zeroed slot never hits EP0 */
  ep->num   = epnum;
  ep->is_in = is_in ? 1u : 0u;
  if (!usb_is_faulted(priv))
    {
      (void)USB_EPClearStall(priv->usb, ep);
      (void)USB_DeactivateEndpoint(priv->usb, ep);
    }
  ep->is_stall   = 0u;
  ep->maxpacket  = 0u;
  ep->xfer_buff  = NULL;
  ep->xfer_len   = 0u;
  ep->xfer_count = 0u;
  ep->xfer_size  = 0u;
  ep->dma_addr   = 0u;
}

static os_result stm32h7_usb_ep_stall(os_usb_udc_backend *hw,
                                      uint8_t ep_addr,
                                      bool stall)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  uint8_t epnum = os_usb_ep_num(ep_addr);
  bool is_in = os_usb_ep_is_in(ep_addr);
  USB_OTG_EPTypeDef *ep;
  HAL_StatusTypeDef st;

  if (priv == NULL || priv->usb == NULL || priv->hw_cfg == NULL ||
      epnum >= priv->hw_cfg->dev_endpoints)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (usb_is_faulted(priv))
    {
      return USB_HW_RES(OS_IO_ERROR);
    }

  ep = is_in ? &priv->in_ep[epnum] : &priv->out_ep[epnum];
  ep->num      = epnum;
  ep->is_in    = is_in ? 1u : 0u;
  ep->is_stall = stall ? 1u : 0u;
  st = stall ? USB_EPSetStall(priv->usb, ep) : USB_EPClearStall(priv->usb, ep);
  return st == HAL_OK ? OS_RESULT_OK : USB_HW_RES(OS_IO_ERROR);
}

static bool stm32h7_usb_ep_is_stalled(os_usb_udc_backend *hw, uint8_t ep_addr)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  uint8_t epnum = os_usb_ep_num(ep_addr);
  bool is_in = os_usb_ep_is_in(ep_addr);

  if (priv == NULL || priv->hw_cfg == NULL ||
      epnum >= priv->hw_cfg->dev_endpoints)
    {
      return false;
    }

  if (usb_is_started(priv) && !usb_is_faulted(priv) && priv->usb != NULL)
    {
      uintptr_t USBx_BASE = (uintptr_t)priv->usb;
      return is_in
               ? (READ_BIT(USBx_INEP(epnum)->DIEPCTL, USB_OTG_DIEPCTL_STALL) != 0u)
               : (READ_BIT(USBx_OUTEP(epnum)->DOEPCTL, USB_OTG_DOEPCTL_STALL) != 0u);
    }

  return is_in ? (priv->in_ep[epnum].is_stall != 0u)
               : (priv->out_ep[epnum].is_stall != 0u);
}

static os_result usb_ep_submit(os_usb_udc_backend *hw,
                               uint8_t ep_addr,
                               bool is_in,
                               bool use_dma,
                               uintptr_t buf_or_dma,
                               uint32_t len)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  uint8_t epnum = os_usb_ep_num(ep_addr);
  USB_OTG_EPTypeDef *ep;
  uintptr_t USBx_BASE;
  HAL_StatusTypeDef st;

  if (priv == NULL || priv->usb == NULL || priv->hw_cfg == NULL ||
      priv->hw_cfg->dma_enable != use_dma ||
      os_usb_ep_is_in(ep_addr) != is_in ||
      epnum >= priv->hw_cfg->dev_endpoints ||
      (len > 0u && buf_or_dma == 0u))
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (usb_is_faulted(priv))
    {
      return USB_HW_RES(OS_IO_ERROR);
    }

  ep = is_in ? &priv->in_ep[epnum] : &priv->out_ep[epnum];
  if (!usb_is_started(priv) || ep->maxpacket == 0u)
    {
      return USB_HW_RES(OS_DISCONNECTED);
    }

  USBx_BASE = (uintptr_t)priv->usb;
  if (epnum >= 1u)
    {
      bool active = is_in
          ? (READ_BIT(USBx_INEP(epnum)->DIEPCTL, USB_OTG_DIEPCTL_EPENA) != 0u)
          : (READ_BIT(USBx_OUTEP(epnum)->DOEPCTL, USB_OTG_DOEPCTL_EPENA) != 0u);
      if (active)
        {
          return USB_HW_RES(OS_BUSY);
        }
    }

  if (use_dma && !is_in)
    {
      if (len == 0u && ep->maxpacket > STM32H7_USB_ZLP_RX_DUMMY_BYTES)
        {
          return USB_HW_RES(OS_INVALID_ARGUMENT);
        }
      if (epnum != 0u && len > 0u && (len % ep->maxpacket) != 0u)
        {
          return USB_HW_RES(OS_INVALID_ARGUMENT);
        }
    }

  if (!dwc2_xfer_fits_hw(epnum, len, ep->maxpacket, !is_in))
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (use_dma)
    {
      uintptr_t dma_addr = (len == 0u)
                             ? (is_in ? priv->zlp_tx_dma : priv->zlp_rx_dma)
                             : buf_or_dma;
      if (dma_addr == 0u)
        {
          return USB_HW_RES(OS_UNAVAILABLE);
        }
      /* ST LL USB_EPStartXfer reads dma_addr (IN) vs xfer_buff (OUT) */
      ep->dma_addr  = (uint32_t)dma_addr;
      ep->xfer_buff = (uint8_t *)dma_addr;
    }
  else
    {
      ep->dma_addr  = 0u;
      ep->xfer_buff = (uint8_t *)buf_or_dma;
    }

  ep->xfer_len   = len;
  ep->xfer_count = 0u;
  if (!is_in)
    {
      ep->xfer_size = (len == 0u) ? ep->maxpacket : len;
    }

  st = USB_EPStartXfer(priv->usb, ep, use_dma ? 1u : 0u);
  if (!is_in)
    {
      /* Restore caller max_len (ST LL overwrites ep->xfer_len = 64 on EP0) */
      ep->xfer_len = len;
    }
  else if (!use_dma && ep->type == EP_TYPE_ISOC && st == HAL_OK)
    {
      ep->xfer_count = len;
    }

  return st == HAL_OK ? OS_RESULT_OK : USB_HW_RES(OS_IO_ERROR);
}

static os_result stm32h7_usb_ep_tx_irq(os_usb_udc_backend *hw,
                                       uint8_t ep_in,
                                       const uint8_t *buf,
                                       uint32_t len)
{
  return usb_ep_submit(hw, ep_in, true, false, (uintptr_t)buf, len);
}

static os_result stm32h7_usb_ep_rx_irq(os_usb_udc_backend *hw,
                                       uint8_t ep_out,
                                       uint8_t *buf,
                                       uint32_t max_len)
{
  return usb_ep_submit(hw, ep_out, false, false, (uintptr_t)buf, max_len);
}

static os_result stm32h7_usb_ep_tx_dma(os_usb_udc_backend *hw,
                                       uint8_t ep_in,
                                       uintptr_t safe_dma_addr,
                                       uint32_t len)
{
  return usb_ep_submit(hw, ep_in, true, true, safe_dma_addr, len);
}

static os_result stm32h7_usb_ep_rx_dma(os_usb_udc_backend *hw,
                                       uint8_t ep_out,
                                       uintptr_t safe_dma_addr,
                                       uint32_t max_len)
{
  return usb_ep_submit(hw, ep_out, false, true, safe_dma_addr, max_len);
}

static void pop_one_rxflvl(stm32h7_usb_device_port *priv);

static bool usb_set_in_nak_and_wait_dwt(stm32h7_usb_device_port *priv,
                                        uint8_t epnum)
{
  uintptr_t USBx_BASE = (uintptr_t)priv->usb;
  stm32h7_dwt_wait_t wait;

  SET_BIT(USBx_INEP(epnum)->DIEPCTL, USB_OTG_DIEPCTL_SNAK);
  stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                         2000u, 8192u);
  while (READ_BIT(USBx_INEP(epnum)->DIEPINT, USB_OTG_DIEPINT_INEPNE) == 0u &&
         !stm32h7_dwt_wait_expired(&wait))
    {
      __NOP();
    }

  if (READ_BIT(USBx_INEP(epnum)->DIEPINT, USB_OTG_DIEPINT_INEPNE) == 0u)
    {
      return false;
    }

  CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_INEPNE);
  return true;
}

static bool usb_disable_in_ep_dwt(stm32h7_usb_device_port *priv, uint8_t epnum)
{
  uintptr_t USBx_BASE = (uintptr_t)priv->usb;
  stm32h7_dwt_wait_t wait;

  SET_BIT(USBx_INEP(epnum)->DIEPCTL,
          USB_OTG_DIEPCTL_EPDIS | USB_OTG_DIEPCTL_SNAK);
  stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                         2000u, 8192u);
  while (READ_BIT(USBx_INEP(epnum)->DIEPCTL, USB_OTG_DIEPCTL_EPENA) != 0u &&
         READ_BIT(USBx_INEP(epnum)->DIEPINT, USB_OTG_DIEPINT_EPDISD) == 0u &&
         !stm32h7_dwt_wait_expired(&wait))
    {
      __NOP();
    }

  if (READ_BIT(USBx_INEP(epnum)->DIEPCTL, USB_OTG_DIEPCTL_EPENA) != 0u &&
      READ_BIT(USBx_INEP(epnum)->DIEPINT, USB_OTG_DIEPINT_EPDISD) == 0u)
    {
      return false;
    }

  CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_EPDISD);
  return true;
}

static void usb_drain_rxflvl_if_slave(stm32h7_usb_device_port *priv)
{
  if (!priv->hw_cfg->dma_enable &&
      READ_BIT(priv->usb->GINTSTS, USB_OTG_GINTSTS_RXFLVL) != 0u)
    {
      pop_one_rxflvl(priv);
    }
}

static void usb_abort_out_ep_nonzero(stm32h7_usb_device_port *priv,
                                     uint8_t epnum,
                                     USB_OTG_EPTypeDef *ep)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  uintptr_t USBx_BASE = (uintptr_t)usb;
  stm32h7_dwt_wait_t wait;

  if (READ_BIT(USBx_OUTEP(epnum)->DOEPCTL, USB_OTG_DOEPCTL_EPENA) != 0u)
    {
      ep->xfer_buff  = NULL;
      ep->xfer_len   = 0u;
      ep->xfer_count = 0u;
      ep->xfer_size  = 0u;
      ep->dma_addr   = 0u;

      SET_BIT(USBx_DEVICE->DCTL, USB_OTG_DCTL_SGONAK);
      stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                             2000u, 8192u);
      while (READ_BIT(usb->GINTSTS, USB_OTG_GINTSTS_BOUTNAKEFF) == 0u &&
             !stm32h7_dwt_wait_expired(&wait))
        {
          usb_drain_rxflvl_if_slave(priv);
        }

      if (READ_BIT(usb->GINTSTS, USB_OTG_GINTSTS_BOUTNAKEFF) == 0u)
        {
          SET_BIT(USBx_OUTEP(epnum)->DOEPCTL, USB_OTG_DOEPCTL_SNAK);
          usb_isolate_hw_fault(priv);
          return;
        }

      if (READ_BIT(USBx_OUTEP(epnum)->DOEPCTL, USB_OTG_DOEPCTL_EPENA) != 0u)
        {
          SET_BIT(USBx_OUTEP(epnum)->DOEPCTL,
                  USB_OTG_DOEPCTL_EPDIS | USB_OTG_DOEPCTL_SNAK);
          stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                                 2000u, 8192u);
          while (READ_BIT(USBx_OUTEP(epnum)->DOEPCTL, USB_OTG_DOEPCTL_EPENA) != 0u &&
                 READ_BIT(USBx_OUTEP(epnum)->DOEPINT, USB_OTG_DOEPINT_EPDISD) == 0u &&
                 !stm32h7_dwt_wait_expired(&wait))
            {
              usb_drain_rxflvl_if_slave(priv);
            }

          if (READ_BIT(USBx_OUTEP(epnum)->DOEPCTL, USB_OTG_DOEPCTL_EPENA) != 0u &&
              READ_BIT(USBx_OUTEP(epnum)->DOEPINT, USB_OTG_DOEPINT_EPDISD) == 0u)
            {
              usb_isolate_hw_fault(priv);
              return;
            }
          CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_EPDISD);
        }
      else
        {
          SET_BIT(USBx_OUTEP(epnum)->DOEPCTL, USB_OTG_DOEPCTL_SNAK);
        }

      SET_BIT(USBx_DEVICE->DCTL, USB_OTG_DCTL_CGONAK);
    }

  CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_XFRC);
}

static void stm32h7_usb_ep_abort(os_usb_udc_backend *hw, uint8_t ep_addr)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  uint8_t epnum = os_usb_ep_num(ep_addr);
  bool is_in = os_usb_ep_is_in(ep_addr);
  USB_OTG_GlobalTypeDef *usb;
  uintptr_t USBx_BASE;
  USB_OTG_EPTypeDef *ep;

  if (priv == NULL || priv->usb == NULL || priv->hw_cfg == NULL ||
      epnum >= priv->hw_cfg->dev_endpoints)
    {
      return;
    }

  usb       = priv->usb;
  USBx_BASE = (uintptr_t)usb;
  ep        = is_in ? &priv->in_ep[epnum] : &priv->out_ep[epnum];

  if (usb_is_faulted(priv))
    {
      ep->xfer_buff  = NULL;
      ep->xfer_len   = 0u;
      ep->xfer_count = 0u;
      ep->xfer_size  = 0u;
      ep->dma_addr   = 0u;
      return;
    }

  if (is_in)
    {
      bool ok;

      CLEAR_BIT(USBx_DEVICE->DIEPEMPMSK, UINT32_C(1) << epnum);
      if (epnum == 0u)
        {
          ok = usb_set_in_nak_and_wait_dwt(priv, 0u) &&
               usb_flush_tx_fifo_dwt(priv, 0u);
        }
      else if (READ_BIT(USBx_INEP(epnum)->DIEPCTL, USB_OTG_DIEPCTL_EPENA) != 0u)
        {
          ok = usb_set_in_nak_and_wait_dwt(priv, epnum) &&
               usb_disable_in_ep_dwt(priv, epnum) &&
               usb_flush_tx_fifo_dwt(priv, (uint32_t)epnum);
        }
      else
        {
          ok = usb_flush_tx_fifo_dwt(priv, (uint32_t)epnum);
        }

      if (!ok)
        {
          usb_isolate_hw_fault(priv);
        }
      else
        {
          CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_XFRC);
        }
    }
  else if (epnum == 0u)
    {
      SET_BIT(USBx_OUTEP(0u)->DOEPCTL, USB_OTG_DOEPCTL_SNAK);
      CLEAR_OUT_EP_INTR(0u, USB_OTG_DOEPINT_XFRC);
    }
  else
    {
      usb_abort_out_ep_nonzero(priv, epnum, ep);
    }

  ep->xfer_buff  = NULL;
  ep->xfer_len   = 0u;
  ep->xfer_count = 0u;
  ep->xfer_size  = 0u;
  ep->dma_addr   = 0u;
}

static const os_usb_udc_backend_ops g_stm32h7_usb_ops_dma =
{
  .start         = stm32h7_usb_start,
  .stop          = stm32h7_usb_stop,
  .set_address   = stm32h7_usb_set_address,
  .ep0_arm_setup = stm32h7_usb_ep0_arm_setup,
  .ep_open       = stm32h7_usb_ep_open,
  .ep_close      = stm32h7_usb_ep_close,
  .ep_stall      = stm32h7_usb_ep_stall,
  .ep_is_stalled = stm32h7_usb_ep_is_stalled,
  .ep_tx_irq     = NULL,
  .ep_rx_irq     = NULL,
  .ep_tx_dma     = stm32h7_usb_ep_tx_dma,
  .ep_rx_dma     = stm32h7_usb_ep_rx_dma,
  .ep_abort      = stm32h7_usb_ep_abort
};

static const os_usb_udc_backend_ops g_stm32h7_usb_ops_irq =
{
  .start         = stm32h7_usb_start,
  .stop          = stm32h7_usb_stop,
  .set_address   = stm32h7_usb_set_address,
  .ep0_arm_setup = stm32h7_usb_ep0_arm_setup,
  .ep_open       = stm32h7_usb_ep_open,
  .ep_close      = stm32h7_usb_ep_close,
  .ep_stall      = stm32h7_usb_ep_stall,
  .ep_is_stalled = stm32h7_usb_ep_is_stalled,
  .ep_tx_irq     = stm32h7_usb_ep_tx_irq,
  .ep_rx_irq     = stm32h7_usb_ep_rx_irq,
  .ep_tx_dma     = NULL,
  .ep_rx_dma     = NULL,
  .ep_abort      = stm32h7_usb_ep_abort
};

/* =========================================================================
 * Unified ST LL DWC2 Interrupt Service Routine (Zero HAL_PCD_IRQHandler)
 * ========================================================================= */

static void usb_handle_ahberr(stm32h7_usb_device_port *priv, uint8_t ep_addr)
{
  uintptr_t USBx_BASE = (uintptr_t)priv->usb;
  uint8_t epnum = os_usb_ep_num(ep_addr);
  bool is_in = os_usb_ep_is_in(ep_addr);
  os_usb_dev_port *owner = usb_owner(priv);

  if (is_in)
    {
      CLEAR_BIT(USBx_DEVICE->DAINTMSK, UINT32_C(1) << epnum);
      SET_BIT(USBx_INEP(epnum)->DIEPCTL, USB_OTG_DIEPCTL_SNAK);
    }
  else
    {
      CLEAR_BIT(USBx_DEVICE->DAINTMSK, UINT32_C(1) << (16u + epnum));
      SET_BIT(USBx_OUTEP(epnum)->DOEPCTL, USB_OTG_DOEPCTL_SNAK);
    }

  __atomic_fetch_add(&priv->ahberr_count, 1u, __ATOMIC_RELAXED);
  if (owner != NULL)
    {
      os_usb_udc_on_disconnect(owner);
    }
}

static void drain_rxfifo_bytes(const USB_OTG_GlobalTypeDef *usb, uint32_t bcnt)
{
  uint8_t discard[64];

  while (bcnt > 0u)
    {
      uint16_t step = (bcnt > sizeof(discard)) ? (uint16_t)sizeof(discard)
                                               : (uint16_t)bcnt;
      (void)USB_ReadPacket(usb, discard, step);
      bcnt -= step;
    }
}

static void pop_one_rxflvl(stm32h7_usb_device_port *priv)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  uint32_t grxstsp = READ_REG(usb->GRXSTSP);
  uint32_t epnum   = grxstsp & USB_OTG_GRXSTSP_EPNUM;
  uint32_t bcnt    = (grxstsp & USB_OTG_GRXSTSP_BCNT) >> USB_OTG_GRXSTSP_BCNT_Pos;
  uint32_t pktsts  = (grxstsp & USB_OTG_GRXSTSP_PKTSTS) >> USB_OTG_GRXSTSP_PKTSTS_Pos;

  if (epnum < priv->hw_cfg->dev_endpoints)
    {
      USB_OTG_EPTypeDef *ep = &priv->out_ep[epnum];

      if (pktsts == STS_DATA_UPDT && bcnt > 0u)
        {
          if (ep->xfer_buff != NULL &&
              ep->xfer_count <= ep->xfer_len &&
              bcnt <= (ep->xfer_len - ep->xfer_count))
            {
              (void)USB_ReadPacket(usb, ep->xfer_buff, (uint16_t)bcnt);
              ep->xfer_buff  += bcnt;
              ep->xfer_count += bcnt;
            }
          else
            {
              drain_rxfifo_bytes(usb, bcnt);
            }
        }
      else if (pktsts == STS_SETUP_UPDT)
        {
          if (bcnt >= 8u)
            {
              (void)USB_ReadPacket(usb, priv->slave_setup, 8u);
              if (bcnt > 8u)
                {
                  drain_rxfifo_bytes(usb, bcnt - 8u);
                }
            }
          else if (bcnt > 0u)
            {
              drain_rxfifo_bytes(usb, bcnt);
            }
        }
    }
  else if ((pktsts == STS_DATA_UPDT || pktsts == STS_SETUP_UPDT) && bcnt > 0u)
    {
      drain_rxfifo_bytes(usb, bcnt);
    }
}

static void handle_rxflvl_irq(stm32h7_usb_device_port *priv)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;

  USB_MASK_INTERRUPT(usb, USB_OTG_GINTSTS_RXFLVL);
  pop_one_rxflvl(priv);
  USB_UNMASK_INTERRUPT(usb, USB_OTG_GINTSTS_RXFLVL);
}

static void write_empty_tx_fifo(stm32h7_usb_device_port *priv, uint32_t epnum)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  uintptr_t USBx_BASE = (uintptr_t)usb;
  USB_OTG_EPTypeDef *ep = &priv->in_ep[epnum];

  while (ep->xfer_len > 0u && ep->xfer_count < ep->xfer_len)
    {
      uint32_t len = ep->xfer_len - ep->xfer_count;
      uint32_t len32b;
      uint32_t avail;

      if (len > ep->maxpacket && ep->maxpacket > 0u)
        {
          len = ep->maxpacket;
        }

      len32b = (len + 3u) / 4u;
      avail  = READ_REG(USBx_INEP(epnum)->DTXFSTS) & USB_OTG_DTXFSTS_INEPTFSAV;
      if (avail < len32b)
        {
          break;
        }

      (void)USB_WritePacket(usb, ep->xfer_buff, (uint8_t)epnum,
                            (uint16_t)len, 0u);
      ep->xfer_buff  += len;
      ep->xfer_count += len;
    }

  if (ep->xfer_count >= ep->xfer_len)
    {
      CLEAR_BIT(USBx_DEVICE->DIEPEMPMSK, UINT32_C(1) << (epnum & EP_ADDR_MSK));
    }
}

static void handle_oep_xfrc(stm32h7_usb_device_port *priv,
                            uint32_t epnum,
                            bool use_dma)
{
  uintptr_t USBx_BASE = (uintptr_t)priv->usb;
  uint32_t raw_doepint = READ_REG(USBx_OUTEP(epnum)->DOEPINT);

  CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_XFRC);
  if ((raw_doepint & USB_OTG_DOEPINT_STPKTRX) != 0u)
    {
      CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_STPKTRX);
      return;
    }

  if (use_dma && (raw_doepint & USB_OTG_DOEPINT_STUP) != 0u)
    {
      return;
    }

  if ((raw_doepint & USB_OTG_DOEPINT_OTEPSPR) != 0u)
    {
      CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_OTEPSPR);
    }

  {
    USB_OTG_EPTypeDef *ep = &priv->out_ep[epnum];
    uint32_t xferred;

    if (use_dma)
      {
        uint32_t rem = READ_REG(USBx_OUTEP(epnum)->DOEPTSIZ) &
                       USB_OTG_DOEPTSIZ_XFRSIZ;
        if (ep->xfer_len == 0u)
          {
            xferred = 0u;
          }
        else
          {
            xferred = (ep->xfer_size >= rem) ? (ep->xfer_size - rem) : 0u;
            if (xferred > ep->xfer_len)
              {
                xferred = ep->xfer_len;
              }
          }
        ep->xfer_count = xferred;
      }
    else
      {
        xferred = ep->xfer_count;
      }

    {
      os_usb_dev_port *owner = usb_owner(priv);
      if (owner != NULL)
        {
          os_usb_udc_on_ep_out_done(owner,
                                    os_usb_ep_addr_out((uint8_t)epnum),
                                    xferred);
        }
    }
  }
}

static void handle_oep_setup(stm32h7_usb_device_port *priv,
                             uint32_t epnum,
                             bool use_dma)
{
  uintptr_t USBx_BASE = (uintptr_t)priv->usb;
  uint32_t doepdma = use_dma ? READ_REG(USBx_OUTEP(0u)->DOEPDMA) : 0u;
  uint32_t raw_doepint = READ_REG(USBx_OUTEP(epnum)->DOEPINT);
  os_usb_dev_port *owner = usb_owner(priv);

  CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_STUP);
  if ((raw_doepint & USB_OTG_DOEPINT_STPKTRX) != 0u)
    {
      CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_STPKTRX);
    }

  if (epnum == 0u)
    {
      priv->in_ep[0].is_stall  = 0u;
      priv->out_ep[0].is_stall = 0u;
    }

  if (owner == NULL)
    {
      return;
    }

  if (use_dma)
    {
      uintptr_t setup_bus_addr =
          (priv->hw_cfg->dma_enable && doepdma >= 8u)
            ? (uintptr_t)(doepdma - 8u)
            : (uintptr_t)0u;
      os_usb_udc_on_setup_dma(owner, setup_bus_addr);
    }
  else
    {
      os_usb_udc_on_setup(owner, priv->slave_setup);
    }
}

static bool handle_oepint_irq(stm32h7_usb_device_port *priv)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  uintptr_t USBx_BASE = (uintptr_t)usb;
  uint32_t ep_intr = USB_ReadDevAllOutEpInterrupt(usb);
  uint32_t epnum = 0u;
  bool use_dma = priv->hw_cfg->dma_enable;

  while (ep_intr != 0u && epnum < priv->hw_cfg->dev_endpoints)
    {
      if ((ep_intr & 1u) != 0u)
        {
          uint32_t epint = USB_ReadDevOutEPInterrupt(usb, (uint8_t)epnum);

          if ((epint & USB_OTG_DOEPINT_AHBERR) != 0u)
            {
              CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_AHBERR);
              usb_handle_ahberr(priv, os_usb_ep_addr_out((uint8_t)epnum));
              return true;
            }
          if ((epint & USB_OTG_DOEPINT_XFRC) != 0u)
            {
              handle_oep_xfrc(priv, epnum, use_dma);
              if (usb_is_faulted(priv))
                {
                  return true;
                }
            }
          if ((epint & USB_OTG_DOEPINT_STUP) != 0u)
            {
              handle_oep_setup(priv, epnum, use_dma);
              if (usb_is_faulted(priv))
                {
                  return true;
                }
            }
          if ((epint & USB_OTG_DOEPINT_EPDISD) != 0u)
            {
              if (READ_BIT(usb->GINTSTS, USB_OTG_GINTSTS_BOUTNAKEFF) != 0u)
                {
                  SET_BIT(USBx_DEVICE->DCTL, USB_OTG_DCTL_CGONAK);
                }
              CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_EPDISD);
            }
          if ((epint & (USB_OTG_DOEPINT_OTEPDIS |
                        USB_OTG_DOEPINT_OTEPSPR |
                        USB_OTG_DOEPINT_NAK)) != 0u)
            {
              CLEAR_OUT_EP_INTR(epnum,
                                epint & (USB_OTG_DOEPINT_OTEPDIS |
                                         USB_OTG_DOEPINT_OTEPSPR |
                                         USB_OTG_DOEPINT_NAK));
            }
        }
      epnum++;
      ep_intr >>= 1u;
    }
  return false;
}

static bool handle_iepint_irq(stm32h7_usb_device_port *priv)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  uintptr_t USBx_BASE = (uintptr_t)usb;
  uint32_t ep_intr = USB_ReadDevAllInEpInterrupt(usb);
  uint32_t epnum = 0u;
  bool use_dma = priv->hw_cfg->dma_enable;

  while (ep_intr != 0u && epnum < priv->hw_cfg->dev_endpoints)
    {
      if ((ep_intr & 1u) != 0u)
        {
          uint32_t epint = USB_ReadDevInEPInterrupt(usb, (uint8_t)epnum);

          if ((epint & USB_OTG_DIEPINT_AHBERR) != 0u)
            {
              CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_AHBERR);
              usb_handle_ahberr(priv, os_usb_ep_addr_in((uint8_t)epnum));
              return true;
            }
          if ((epint & USB_OTG_DIEPINT_XFRC) != 0u)
            {
              os_usb_dev_port *owner = usb_owner(priv);
              uint32_t xferred;
              CLEAR_BIT(USBx_DEVICE->DIEPEMPMSK,
                        UINT32_C(1) << (epnum & EP_ADDR_MSK));
              CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_XFRC);
              xferred = use_dma ? priv->in_ep[epnum].xfer_len
                                : priv->in_ep[epnum].xfer_count;
              if (owner != NULL)
                {
                  os_usb_udc_on_ep_in_done(owner,
                                           os_usb_ep_addr_in((uint8_t)epnum),
                                           xferred);
                }
              if (usb_is_faulted(priv))
                {
                  return true;
                }
            }
          if ((epint & USB_OTG_DIEPINT_EPDISD) != 0u)
            {
              if (!usb_flush_tx_fifo_dwt(priv, epnum))
                {
                  usb_isolate_hw_fault(priv);
                  return true;
                }
              CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_EPDISD);
            }
          if ((epint & (USB_OTG_DIEPINT_TOC |
                        USB_OTG_DIEPINT_ITTXFE |
                        USB_OTG_DIEPINT_INEPNE)) != 0u)
            {
              CLEAR_IN_EP_INTR(epnum,
                               epint & (USB_OTG_DIEPINT_TOC |
                                        USB_OTG_DIEPINT_ITTXFE |
                                        USB_OTG_DIEPINT_INEPNE));
            }
          if (!use_dma && (epint & USB_OTG_DIEPINT_TXFE) != 0u)
            {
              write_empty_tx_fifo(priv, epnum);
            }
        }
      epnum++;
      ep_intr >>= 1u;
    }
  return false;
}

static bool handle_usbrst_irq(stm32h7_usb_device_port *priv)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  uintptr_t USBx_BASE = (uintptr_t)usb;
  uint32_t i;

  (void)USB_DeActivateRemoteWakeup(usb);
  WRITE_REG(USBx_DEVICE->DIEPEMPMSK, 0u);
  if (!usb_flush_tx_fifo_dwt(priv, 0x10u))
    {
      usb_isolate_hw_fault(priv);
      return true;
    }

  for (i = 0u; i < priv->hw_cfg->dev_endpoints; i++)
    {
      CLEAR_IN_EP_INTR(i, STM32H7_USB_EPINT_CLEAR_ALL);
      CLEAR_OUT_EP_INTR(i, STM32H7_USB_EPINT_CLEAR_ALL);
      CLEAR_BIT(USBx_INEP(i)->DIEPCTL, USB_OTG_DIEPCTL_STALL);
      CLEAR_BIT(USBx_OUTEP(i)->DOEPCTL, USB_OTG_DOEPCTL_STALL);
      SET_BIT(USBx_OUTEP(i)->DOEPCTL, USB_OTG_DOEPCTL_SNAK);
      priv->in_ep[i].is_stall  = 0u;
      priv->out_ep[i].is_stall = 0u;
    }

  SET_BIT(USBx_DEVICE->DAINTMSK, UINT32_C(0x10001));
  SET_BIT(USBx_DEVICE->DOEPMSK,
          USB_OTG_DOEPMSK_STUPM | USB_OTG_DOEPMSK_XFRCM |
          USB_OTG_DOEPMSK_EPDM  | USB_OTG_DOEPMSK_OTEPSPRM);
  SET_BIT(USBx_DEVICE->DIEPMSK,
          USB_OTG_DIEPMSK_TOM | USB_OTG_DIEPMSK_XFRCM | USB_OTG_DIEPMSK_EPDM);
  if (priv->hw_cfg->dma_enable)
    {
      SET_BIT(USBx_DEVICE->DOEPMSK, USB_OTG_DOEPMSK_AHBERRM);
#ifdef USB_OTG_DIEPMSK_AHBERRM
      SET_BIT(USBx_DEVICE->DIEPMSK, USB_OTG_DIEPMSK_AHBERRM);
#else
      SET_BIT(USBx_DEVICE->DIEPMSK, USB_OTG_DIEPINT_AHBERR);
#endif
    }

  (void)USB_SetDevAddress(usb, 0u);
  if (!priv->hw_cfg->dma_enable)
    {
      (void)USB_EP0_OutStart(usb, 0u, NULL);
    }

  USB_ClearInterrupts(usb, USB_OTG_GINTSTS_USBRST);
  return false;
}

static void handle_enumdne_irq(stm32h7_usb_device_port *priv)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  os_usb_dev_port *owner = usb_owner(priv);
  uint8_t ll_speed;

  (void)USB_ActivateSetup(usb);
  ll_speed = USB_GetDevSpeed(usb);
  (void)USB_SetTurnaroundTime(usb, priv->hclk_hz, ll_speed);
  USB_ClearInterrupts(usb, USB_OTG_GINTSTS_ENUMDNE);
  if (owner != NULL)
    {
      os_usb_udc_on_reset(owner, map_ll_speed(ll_speed));
    }
}

static void on_usb_irq(os_irq_listener *listener)
{
  stm32h7_usb_device_port *priv;
  USB_OTG_GlobalTypeDef *usb;
  uintptr_t USBx_BASE;
  uint32_t gintsts;

  if (listener == NULL)
    {
      return;
    }

  priv = OS_CONTAINER_OF(listener, stm32h7_usb_device_port, irq_listener);
  if (!usb_is_started(priv) || usb_is_faulted(priv) ||
      priv->usb == NULL || usb_owner(priv) == NULL)
    {
      return;
    }

  usb       = priv->usb;
  USBx_BASE = (uintptr_t)usb;
  if (USB_GetMode(usb) != USB_OTG_MODE_DEVICE)
    {
      return;
    }

  gintsts = USB_ReadInterrupts(usb);
  if (gintsts == 0u)
    {
      return;
    }

  if ((gintsts & USB_OTG_GINTSTS_MMIS) != 0u)
    {
      USB_ClearInterrupts(usb, USB_OTG_GINTSTS_MMIS);
    }
  if ((gintsts & USB_OTG_GINTSTS_USBRST) != 0u && handle_usbrst_irq(priv))
    {
      return;
    }
  if (!priv->hw_cfg->dma_enable && (gintsts & USB_OTG_GINTSTS_RXFLVL) != 0u)
    {
      handle_rxflvl_irq(priv);
    }
  if ((gintsts & USB_OTG_GINTSTS_IEPINT) != 0u && handle_iepint_irq(priv))
    {
      return;
    }
  if ((gintsts & USB_OTG_GINTSTS_OEPINT) != 0u && handle_oepint_irq(priv))
    {
      return;
    }
  if ((gintsts & USB_OTG_GINTSTS_WKUINT) != 0u)
    {
      os_usb_dev_port *owner = usb_owner(priv);
      (void)USB_DeActivateRemoteWakeup(usb);
      USB_ClearInterrupts(usb, USB_OTG_GINTSTS_WKUINT);
      if (owner != NULL)
        {
          os_usb_udc_on_resume(owner);
        }
      if (usb_is_faulted(priv))
        {
          return;
        }
    }
  if ((gintsts & USB_OTG_GINTSTS_USBSUSP) != 0u)
    {
      bool susp = (READ_BIT(USBx_DEVICE->DSTS, USB_OTG_DSTS_SUSPSTS) != 0u);
      USB_ClearInterrupts(usb, USB_OTG_GINTSTS_USBSUSP);
      if (susp)
        {
          os_usb_dev_port *owner = usb_owner(priv);
          if (owner != NULL)
            {
              os_usb_udc_on_suspend(owner);
            }
          if (usb_is_faulted(priv))
            {
              return;
            }
        }
    }
  if ((gintsts & USB_OTG_GINTSTS_ENUMDNE) != 0u)
    {
      handle_enumdne_irq(priv);
      if (usb_is_faulted(priv))
        {
          return;
        }
    }
  if ((gintsts & USB_OTG_GINTSTS_SRQINT) != 0u)
    {
      USB_ClearInterrupts(usb, USB_OTG_GINTSTS_SRQINT);
    }
  if ((gintsts & USB_OTG_GINTSTS_OTGINT) != 0u)
    {
      uint32_t gotgint = READ_REG(usb->GOTGINT);
      WRITE_REG(usb->GOTGINT, gotgint);
      if ((gotgint & USB_OTG_GOTGINT_SEDET) != 0u)
        {
          os_usb_dev_port *owner = usb_owner(priv);
          if (owner != NULL)
            {
              os_usb_udc_on_disconnect(owner);
            }
        }
    }
}

/* =========================================================================
 * Typed Driver Probe (Park Soft-Disconnected Until os_usb_dev_connect())
 * ========================================================================= */

static os_result validate_hw_config(
    const struct stm32h7_usb_device_driver_config *cfg)
{
  uint32_t total_words;
  uint32_t max_words;
  uint32_t i;

  if (cfg == NULL || cfg->instance == NULL || !IS_PCD_ALL_INSTANCE(cfg->instance))
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if ((cfg->phy_itface != USB_OTG_EMBEDDED_PHY &&
       cfg->phy_itface != USB_OTG_ULPI_PHY) ||
      (cfg->speed != USBD_FS_SPEED && cfg->speed != USBD_HS_SPEED))
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (cfg->phy_itface == USB_OTG_EMBEDDED_PHY && cfg->speed == USBD_HS_SPEED)
    {
      return USB_HW_RES(OS_CONFIG_CONFLICT);
    }

#ifdef USB_OTG_FS
  if (cfg->instance == USB_OTG_FS && cfg->phy_itface == USB_OTG_ULPI_PHY)
    {
      return USB_HW_RES(OS_CONFIG_CONFLICT);
    }
#endif

#ifndef CONFIG_OS_DMA
  if (cfg->dma_enable)
    {
      return USB_HW_RES(OS_CONFIG_CONFLICT);
    }
#endif

  if (cfg->dev_endpoints < 2u || cfg->dev_endpoints > STM32H7_USB_MAX_EPS ||
      cfg->tx_fifo_words == NULL || cfg->tx_fifo_count == 0u ||
      cfg->tx_fifo_count > cfg->dev_endpoints ||
      cfg->rx_fifo_words < STM32H7_USB_MIN_RX_FIFO)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  total_words = cfg->rx_fifo_words;
  for (i = 0u; i < cfg->tx_fifo_count; i++)
    {
      if (cfg->tx_fifo_words[i] < STM32H7_USB_MIN_TX_FIFO)
        {
          return USB_HW_RES(OS_CONFIG_CONFLICT);
        }
      total_words += cfg->tx_fifo_words[i];
    }

  max_words = cfg->dma_enable
                ? (STM32H7_USB_FIFO_WORDS_MAX - STM32H7_USB_DMA_RESERVE)
                : STM32H7_USB_FIFO_WORDS_MAX;
  if (total_words > max_words)
    {
      return USB_HW_RES(OS_CONFIG_CONFLICT);
    }

  return OS_RESULT_OK;
}

static os_result validate_family_config(
    const os_device_desc *dev,
    const struct stm32h7_usb_device_driver_config *cfg)
{
  const os_usb_dev_family_config_t *fam_cfg =
      (const os_usb_dev_family_config_t *)(uintptr_t)dev->family_config;
  IRQn_Type expected_irqn;

  if (dev->family != OS_FAMILY_USB_DEV || fam_cfg == NULL)
    {
      return USB_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (fam_cfg->dma.tx_mode != fam_cfg->dma.rx_mode ||
      (fam_cfg->dma.tx_mode != OS_TRANSPORT_IRQ &&
       fam_cfg->dma.tx_mode != OS_TRANSPORT_DMA) ||
      ((fam_cfg->dma.tx_mode == OS_TRANSPORT_DMA) != cfg->dma_enable))
    {
      return USB_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (fam_cfg->hs_capable != (cfg->speed == USBD_HS_SPEED) ||
      fam_cfg->max_endpoints < 2u ||
      fam_cfg->max_endpoints > cfg->dev_endpoints)
    {
      return USB_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (!stm32h7_periph_expected_irqn((uintptr_t)cfg->instance,
                                    &expected_irqn, NULL) ||
      !stm32h7_probe_check_irq(dev, 0u, expected_irqn))
    {
      return USB_HW_RES(OS_CONFIG_CONFLICT);
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_usb_device_probe(
    const os_device_desc *dev,
    const struct stm32h7_usb_device_driver_config *cfg)
{
  stm32h7_usb_device_port *priv;
  os_result res;

  if (dev == NULL || cfg == NULL)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return USB_HW_RES(OS_UNAVAILABLE);
    }

  res = validate_hw_config(cfg);
  if (res.code != OS_OK)
    {
      return res;
    }

  res = validate_family_config(dev, cfg);
  if (res.code != OS_OK)
    {
      return res;
    }

  if (cfg->phy_itface == USB_OTG_EMBEDDED_PHY)
    {
      uint64_t usb_hz = 0u;

      res = os_device_clock_rate_hz(dev, 0u, &usb_hz);
      if (res.code != OS_OK)
        {
          return USB_HW_RES(res.code);
        }
      if (usb_hz < STM32H7_USB_CLK_MIN_HZ || usb_hz > STM32H7_USB_CLK_MAX_HZ)
        {
          return USB_HW_RES(OS_CONFIG_CONFLICT);
        }
    }

  priv = (stm32h7_usb_device_port *)dev->drv_priv;
  memset(priv, 0, sizeof(*priv));
  priv->hw.ops                    = cfg->dma_enable ? &g_stm32h7_usb_ops_dma
                                                    : &g_stm32h7_usb_ops_irq;
  priv->hw.min_setup_slots        = 3u;
  priv->hw.set_address_pre_status = true;
  priv->irq_listener.on_irq       = on_usb_irq;
  priv->dev                       = dev;
  priv->hw_cfg                    = cfg;
  priv->usb                       = cfg->instance;
  reset_ep_state(priv);

  res = os_usb_dev_register_device(dev, &priv->hw);
  if (res.code != OS_OK)
    {
      memset(priv, 0, sizeof(*priv));
      return res;
    }

  if (usb_owner(priv) == NULL)
    {
      memset(priv, 0, sizeof(*priv));
      return USB_HW_RES(OS_UNAVAILABLE);
    }

  usb_select_crs_sync(cfg);
  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_usb_device_driver,
                    struct stm32h7_usb_device_driver_config,
                    stm32h7_usb_device_priv_storage,
                    stm32h7_usb_device_probe);
