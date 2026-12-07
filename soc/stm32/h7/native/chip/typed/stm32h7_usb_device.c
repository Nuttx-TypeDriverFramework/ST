/* STM32H7 USB OTG Device Backend Driver (ST LL Plan A, Zero HAL_PCD_IRQHandler) */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/usb_dev.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#include <nuttx/typed/usb_spec.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_usb_device.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_usb.h>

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
#define STM32H7_USB_ABORT_POLL_MAX   10000u
#define STM32H7_USB_XFRSIZ_MAX       UINT32_C(0x7FFFF)
#define STM32H7_USB_PKTCNT_MAX       1023u

#define USB_HW_RES(c)                ((os_result){ (c), OS_DOMAIN_USB, 0u, 0u })

_Static_assert(USB_OTG_ULPI_PHY == 1U, "USB_OTG_ULPI_PHY mismatch");
_Static_assert(USB_OTG_EMBEDDED_PHY == 2U, "USB_OTG_EMBEDDED_PHY mismatch");
_Static_assert(USBD_HS_SPEED == 0U, "USBD_HS_SPEED mismatch");
_Static_assert(USBD_FS_SPEED == 2U, "USBD_FS_SPEED mismatch");

typedef struct stm32h7_usb_device_port
{
  os_usb_udc_backend                         hw;
  os_irq_listener                            irq_listener;
  const os_device_desc                      *dev;
  const struct stm32h7_usb_device_hw_config *hw_cfg;
  os_usb_dev_port                           *port;
  USB_OTG_GlobalTypeDef                     *usb;
  spinlock_t                                 lock;
  USB_OTG_EPTypeDef                          in_ep[STM32H7_USB_MAX_EPS];
  USB_OTG_EPTypeDef                          out_ep[STM32H7_USB_MAX_EPS];
  uint8_t                                    slave_setup[8];
  uintptr_t                                  setup_dma_addr;
  uint32_t                                   last_setup_dma_addr;
  uint32_t                                   ahberr_count;
  IRQn_Type                                  attached_irqn;
  uint8_t                                    active_ll_speed;
  bool                                       irq_attached;
  bool                                       started;
  bool                                       in_use;
} stm32h7_usb_device_port;

_Static_assert(sizeof(stm32h7_usb_device_port) <=
               sizeof(stm32h7_usb_device_priv_storage),
               "stm32h7_usb_device_priv_storage too small");
_Static_assert(_Alignof(stm32h7_usb_device_port) <=
               _Alignof(stm32h7_usb_device_priv_storage),
               "stm32h7_usb_device_priv_storage alignment insufficient");

/* 32B-aligned AXI SRAM dummy buffers for DMA-mode ZLP transfers.
 * Multi-OTG concurrency safety:
 * - g_usb_zlp_tx_dummy is a permanently all-zero 32B buffer (never written
 *   after .bss zero-init); multiple OTG DMA masters may safely read it
 *   concurrently as a valid AXI SRAM address for 0-byte TX ZLPs.
 * - g_usb_zlp_rx_dummy is a 32B-aligned 512B (HS Bulk MPS) discard sink used
 *   solely to absorb unexpected payload on 0-byte RX ZLPs without overwriting
 *   setup_dma_buf or adjacent cache lines; CPU never reads or cleans/invalidates
 *   its contents, so concurrent DMA writes across OTG instances are harmless.
 */
_Alignas(32) static uint8_t g_usb_zlp_tx_dummy[32];
_Alignas(32) static uint8_t g_usb_zlp_rx_dummy[512];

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

  if (is_out && (pktcnt * mps) > STM32H7_USB_XFRSIZ_MAX)
    {
      return false;
    }

  return true;
}

static inline stm32h7_usb_device_port *port_from_hw(os_usb_udc_backend *hw)
{
  return hw != NULL ? OS_CONTAINER_OF(hw, stm32h7_usb_device_port, hw) : NULL;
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
  if (ll_speed == USBD_HS_SPEED)
    {
      return OS_USB_SPEED_HIGH;
    }

  if (ll_speed == USBD_FS_SPEED)
    {
      return OS_USB_SPEED_FULL;
    }

  return OS_USB_SPEED_FULL;
}

static void reset_ep_state(stm32h7_usb_device_port *priv)
{
  uint8_t i;

  memset(priv->in_ep, 0, sizeof(priv->in_ep));
  memset(priv->out_ep, 0, sizeof(priv->out_ep));

  for (i = 0u; i < priv->hw_cfg->dev_endpoints; i++)
    {
      priv->in_ep[i].is_in = 1u;
      priv->in_ep[i].num = i;
      priv->in_ep[i].tx_fifo_num = i;
      priv->in_ep[i].type = (i == 0u) ? EP_TYPE_CTRL : EP_TYPE_BULK;
      priv->in_ep[i].maxpacket = (i == 0u) ? USB_OTG_MAX_EP0_SIZE : 0u;

      priv->out_ep[i].is_in = 0u;
      priv->out_ep[i].num = i;
      priv->out_ep[i].tx_fifo_num = 0u;
      priv->out_ep[i].type = (i == 0u) ? EP_TYPE_CTRL : EP_TYPE_BULK;
      priv->out_ep[i].maxpacket = (i == 0u) ? USB_OTG_MAX_EP0_SIZE : 0u;
    }
}

static os_result wait_usb33_voltage_ready(void)
{
  uint32_t start_tick = HAL_GetTick();

  /* VDD33USB is fed externally from +3.3V rail: enable voltage detector ONLY.
   * NEVER invoke HAL_PWREx_EnableUSBReg() on externally-supplied VDD33USB!
   */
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

/* =========================================================================
 * os_usb_udc_backend_ops Implementation (ST LL Plan A)
 * ========================================================================= */

static os_result stm32h7_usb_start(os_usb_udc_backend *hw,
                                   uintptr_t setup_dma_addr)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  const struct stm32h7_usb_device_hw_config *cfg;
  USB_OTG_GlobalTypeDef *usb;
  USB_OTG_CfgTypeDef ll_cfg;
  uint32_t i;
  os_result res;

  if (priv == NULL || priv->hw_cfg == NULL || priv->usb == NULL)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  cfg = priv->hw_cfg;
  usb = priv->usb;

  if (cfg->dma_enable && setup_dma_addr == 0u)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (cfg->phy_itface == USB_OTG_EMBEDDED_PHY)
    {
      res = wait_usb33_voltage_ready();
      if (res.code != OS_OK)
        {
          return res;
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

  if (USB_CoreInit(usb, ll_cfg) != HAL_OK)
    {
      return USB_HW_RES(OS_IO_ERROR);
    }

  if (USB_SetCurrentMode(usb, USB_DEVICE_MODE) != HAL_OK)
    {
      return USB_HW_RES(OS_IO_ERROR);
    }

  if (USB_DevInit(usb, ll_cfg) != HAL_OK)
    {
      return USB_HW_RES(OS_IO_ERROR);
    }

  /* In Slave/FIFO mode set TXFELVL=1 (completely empty; omitted by ll_usb.h)
   * to prevent TXFE IRQ storms on 1x MPS TxFIFOs; also mask unhandled ISO
   * incomplete interrupts.
   */
  if (!cfg->dma_enable)
    {
      SET_BIT(usb->GAHBCFG, USB_OTG_GAHBCFG_TXFELVL);
    }

  USB_MASK_INTERRUPT(usb,
                     USB_OTG_GINTMSK_IISOIXFRM | USB_OTG_GINTMSK_PXFRM_IISOOXFRM);

  /* Program DWC2 Packet FIFO SRAM directly (Rx first, then Tx 0..N-1).
   * Semantically identical to HAL_PCDEx_SetRxFiFo / HAL_PCDEx_SetTxFiFo
   * without reserving a 1,256-byte dummy PCD_HandleTypeDef in .bss.
   */
  {
    uint32_t tx_offset = cfg->rx_fifo_words;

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

  reset_ep_state(priv);
  priv->setup_dma_addr = setup_dma_addr;
  priv->last_setup_dma_addr = 0u;
  priv->ahberr_count = 0u;
  priv->active_ll_speed = cfg->speed;

  (void)USB_ActivateEndpoint(usb, &priv->in_ep[0]);
  (void)USB_ActivateEndpoint(usb, &priv->out_ep[0]);
  /* In Slave mode arm EP0 OUT immediately; in DMA mode defer first SETUP
   * arming to ENUMDNE -> os_usb_udc_on_reset() -> stm32h7_usb_ep0_arm_setup()
   * so DOEPCTL0.EPENA is never pre-latched before USBRST/ENUMDNE.
   */
  if (!cfg->dma_enable)
    {
      (void)USB_EP0_OutStart(usb, 0u, NULL);
    }

  if (!priv->irq_attached)
    {
      res = os_device_irq_attach(priv->dev, 0u, &priv->irq_listener);
      if (res.code != OS_OK)
        {
          return USB_HW_RES(res.code);
        }
      priv->irq_attached = true;
    }

  priv->started = true;
  (void)USB_DevConnect(usb);
  (void)USB_EnableGlobalInt(usb);
  return OS_RESULT_OK;
}

static void stm32h7_usb_stop(os_usb_udc_backend *hw)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  irqstate_t flags;
  bool detach_irq;
  IRQn_Type irqn;

  if (priv == NULL || priv->usb == NULL)
    {
      return;
    }

  flags = spin_lock_irqsave(&priv->lock);
  priv->started = false;
  priv->setup_dma_addr = 0u;
  priv->last_setup_dma_addr = 0u;
  detach_irq = priv->irq_attached;
  irqn = priv->attached_irqn;
  priv->irq_attached = false;
  (void)USB_DisableGlobalInt(priv->usb);
  (void)USB_DevDisconnect(priv->usb);
  (void)USB_StopDevice(priv->usb);
  spin_unlock_irqrestore(&priv->lock, flags);

  if (detach_irq)
    {
      stm32h7_irq_detach(irqn);
    }
}

static os_result stm32h7_usb_set_address(os_usb_udc_backend *hw, uint8_t addr)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);

  if (priv == NULL || priv->usb == NULL || addr > 127u)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  return USB_SetDevAddress(priv->usb, addr) == HAL_OK
           ? OS_RESULT_OK
           : USB_HW_RES(OS_IO_ERROR);
}

static os_result stm32h7_usb_ep0_arm_setup(os_usb_udc_backend *hw,
                                           uintptr_t setup_dma_addr)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  irqstate_t flags;
  HAL_StatusTypeDef st = HAL_OK;

  if (priv == NULL || priv->usb == NULL || priv->hw_cfg == NULL)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (priv->hw_cfg->dma_enable && setup_dma_addr == 0u)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&priv->lock);
  priv->setup_dma_addr = setup_dma_addr;
  if (priv->hw_cfg->dma_enable)
    {
      uint32_t USBx_BASE = (uint32_t)(uintptr_t)priv->usb;
      uint32_t dma_addr32 = (uint32_t)setup_dma_addr;
      uint32_t doepctl0 = READ_REG(USBx_OUTEP(0u)->DOEPCTL);
      uint32_t doepint0 = READ_REG(USBx_OUTEP(0u)->DOEPINT);
      uint32_t doepdma0 = READ_REG(USBx_OUTEP(0u)->DOEPDMA);
      uint32_t doeptsiz0 = READ_REG(USBx_OUTEP(0u)->DOEPTSIZ);

      /* Never rewind DOEPTSIZ0 / DOEPDMA0 when EP0 OUT is still enabled and a
       * new SETUP packet has already been latched or is pending in DOEPINT0.
       */
      if ((doepctl0 & USB_OTG_DOEPCTL_EPENA) != 0u &&
          (doepint0 & (USB_OTG_DOEPINT_STPKTRX | USB_OTG_DOEPINT_STUP)) != 0u)
        {
          spin_unlock_irqrestore(&priv->lock, flags);
          return OS_RESULT_OK;
        }

      priv->last_setup_dma_addr = dma_addr32;

      /* On STM32H7 (GSNPSID > 3.00a), ST LL USB_EP0_OutStart() silently
       * returns HAL_OK whenever DOEPCTL0.EPENA == 1 without reloading DOEPDMA0
       * or DOEPTSIZ0.STUPCNT. Skip reload ONLY when EP0 OUT is already armed
       * with the exact target setup_dma_addr and full STUPCNT == 3.
       */
      if ((doepctl0 & USB_OTG_DOEPCTL_EPENA) == 0u ||
          doepdma0 != dma_addr32 ||
          (doeptsiz0 & USB_OTG_DOEPTSIZ_STUPCNT) !=
            (3u << USB_OTG_DOEPTSIZ_STUPCNT_Pos))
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
      st = USB_EP0_OutStart(priv->usb, 0u, NULL);
    }
  spin_unlock_irqrestore(&priv->lock, flags);

  return st == HAL_OK ? OS_RESULT_OK : USB_HW_RES(OS_IO_ERROR);
}

static os_result stm32h7_usb_ep_open(os_usb_udc_backend *hw,
                                     uint8_t ep_addr,
                                     os_usb_ep_type type,
                                     uint16_t mps)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  uint8_t epnum = os_usb_ep_num(ep_addr);
  bool is_in = os_usb_ep_is_in(ep_addr);
  USB_OTG_EPTypeDef *ep;
  irqstate_t flags;
  HAL_StatusTypeDef st;

  if (priv == NULL || priv->usb == NULL || priv->hw_cfg == NULL ||
      epnum >= priv->hw_cfg->dev_endpoints || mps == 0u)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (is_in && ((uint32_t)epnum >= priv->hw_cfg->tx_fifo_count ||
                (((uint32_t)mps + 3u) / 4u) > priv->hw_cfg->tx_fifo_words[epnum]))
    {
      return USB_HW_RES(OS_CONFIG_CONFLICT);
    }

  flags = spin_lock_irqsave(&priv->lock);
  ep = is_in ? &priv->in_ep[epnum] : &priv->out_ep[epnum];
  ep->num = epnum;
  ep->is_in = is_in ? 1u : 0u;
  ep->is_stall = 0u;
  ep->type = map_os_ep_type(type);
  ep->maxpacket = mps;
  ep->tx_fifo_num = is_in ? epnum : 0u;
  ep->xfer_buff = NULL;
  ep->xfer_len = 0u;
  ep->xfer_count = 0u;
  ep->xfer_size = 0u;
  ep->dma_addr = 0u;
  st = USB_ActivateEndpoint(priv->usb, ep);
  spin_unlock_irqrestore(&priv->lock, flags);

  return st == HAL_OK ? OS_RESULT_OK : USB_HW_RES(OS_IO_ERROR);
}

static void stm32h7_usb_ep_close(os_usb_udc_backend *hw, uint8_t ep_addr)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  uint8_t epnum = os_usb_ep_num(ep_addr);
  bool is_in = os_usb_ep_is_in(ep_addr);
  USB_OTG_EPTypeDef *ep;
  irqstate_t flags;

  if (priv == NULL || priv->usb == NULL || priv->hw_cfg == NULL ||
      epnum == 0u || epnum >= priv->hw_cfg->dev_endpoints)
    {
      return;
    }

  flags = spin_lock_irqsave(&priv->lock);
  ep = is_in ? &priv->in_ep[epnum] : &priv->out_ep[epnum];
  (void)USB_DeactivateEndpoint(priv->usb, ep);
  ep->is_stall = 0u;
  ep->maxpacket = 0u;
  ep->xfer_buff = NULL;
  ep->xfer_len = 0u;
  ep->xfer_count = 0u;
  ep->dma_addr = 0u;
  spin_unlock_irqrestore(&priv->lock, flags);
}

static os_result stm32h7_usb_ep_stall(os_usb_udc_backend *hw,
                                      uint8_t ep_addr,
                                      bool stall)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  uint8_t epnum = os_usb_ep_num(ep_addr);
  bool is_in = os_usb_ep_is_in(ep_addr);
  USB_OTG_EPTypeDef *ep;
  irqstate_t flags;
  HAL_StatusTypeDef st;

  if (priv == NULL || priv->usb == NULL || priv->hw_cfg == NULL ||
      epnum >= priv->hw_cfg->dev_endpoints)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&priv->lock);
  ep = is_in ? &priv->in_ep[epnum] : &priv->out_ep[epnum];
  if (stall)
    {
      ep->is_stall = 1u;
      st = USB_EPSetStall(priv->usb, ep);
    }
  else
    {
      ep->is_stall = 0u;
      st = USB_EPClearStall(priv->usb, ep);
    }
  spin_unlock_irqrestore(&priv->lock, flags);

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

  if (priv->started && priv->usb != NULL)
    {
      uint32_t USBx_BASE = (uint32_t)(uintptr_t)priv->usb;

      return is_in
               ? (READ_BIT(USBx_INEP(epnum)->DIEPCTL, USB_OTG_DIEPCTL_STALL) != 0u)
               : (READ_BIT(USBx_OUTEP(epnum)->DOEPCTL, USB_OTG_DOEPCTL_STALL) != 0u);
    }

  return is_in ? (priv->in_ep[epnum].is_stall != 0u)
               : (priv->out_ep[epnum].is_stall != 0u);
}

static os_result stm32h7_usb_ep_tx_irq(os_usb_udc_backend *hw,
                                       uint8_t ep_in,
                                       const uint8_t *buf,
                                       uint32_t len)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  uint8_t epnum = os_usb_ep_num(ep_in);
  USB_OTG_EPTypeDef *ep;
  irqstate_t flags;
  HAL_StatusTypeDef st;

  if (priv == NULL || priv->usb == NULL || priv->hw_cfg == NULL ||
      priv->hw_cfg->dma_enable ||
      !os_usb_ep_is_in(ep_in) || epnum >= priv->hw_cfg->dev_endpoints ||
      (len > 0u && buf == NULL))
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&priv->lock);
  ep = &priv->in_ep[epnum];
  if (!priv->started || ep->maxpacket == 0u)
    {
      spin_unlock_irqrestore(&priv->lock, flags);
      return USB_HW_RES(OS_DISCONNECTED);
    }

  if (!dwc2_xfer_fits_hw(epnum, len, ep->maxpacket, false))
    {
      spin_unlock_irqrestore(&priv->lock, flags);
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  ep->xfer_buff = (uint8_t *)(uintptr_t)buf;
  ep->xfer_len = len;
  ep->xfer_count = 0u;
  ep->dma_addr = 0u;
  st = USB_EPStartXfer(priv->usb, ep, 0u);
  if (!priv->hw_cfg->dma_enable && ep->type == EP_TYPE_ISOC && st == HAL_OK)
    {
      ep->xfer_count = len;
    }
  spin_unlock_irqrestore(&priv->lock, flags);

  return st == HAL_OK ? OS_RESULT_OK : USB_HW_RES(OS_IO_ERROR);
}

static os_result stm32h7_usb_ep_rx_irq(os_usb_udc_backend *hw,
                                       uint8_t ep_out,
                                       uint8_t *buf,
                                       uint32_t max_len)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  uint8_t epnum = os_usb_ep_num(ep_out);
  USB_OTG_EPTypeDef *ep;
  irqstate_t flags;
  HAL_StatusTypeDef st;

  if (priv == NULL || priv->usb == NULL || priv->hw_cfg == NULL ||
      priv->hw_cfg->dma_enable ||
      os_usb_ep_is_in(ep_out) || epnum >= priv->hw_cfg->dev_endpoints ||
      (max_len > 0u && buf == NULL))
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&priv->lock);
  ep = &priv->out_ep[epnum];
  if (!priv->started || ep->maxpacket == 0u)
    {
      spin_unlock_irqrestore(&priv->lock, flags);
      return USB_HW_RES(OS_DISCONNECTED);
    }

  if (!dwc2_xfer_fits_hw(epnum, max_len, ep->maxpacket, true))
    {
      spin_unlock_irqrestore(&priv->lock, flags);
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  ep->xfer_buff = buf;
  ep->xfer_len = max_len;
  ep->xfer_size = (max_len == 0u) ? ep->maxpacket : max_len;
  ep->xfer_count = 0u;
  ep->dma_addr = 0u;
  st = USB_EPStartXfer(priv->usb, ep, 0u);
  /* Restore caller max_len (stm32h7xx_ll_usb.c overwrites ep->xfer_len = 64
   * on EP0, which would bypass handle_rxflvl_irq's buffer bounds check).
   */
  ep->xfer_len = max_len;
  spin_unlock_irqrestore(&priv->lock, flags);

  return st == HAL_OK ? OS_RESULT_OK : USB_HW_RES(OS_IO_ERROR);
}

static os_result stm32h7_usb_ep_tx_dma(os_usb_udc_backend *hw,
                                       uint8_t ep_in,
                                       uintptr_t safe_dma_addr,
                                       uint32_t len)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  uint8_t epnum = os_usb_ep_num(ep_in);
  USB_OTG_EPTypeDef *ep;
  uintptr_t dma_addr;
  irqstate_t flags;
  HAL_StatusTypeDef st;

  if (priv == NULL || priv->usb == NULL || priv->hw_cfg == NULL ||
      !priv->hw_cfg->dma_enable ||
      !os_usb_ep_is_in(ep_in) || epnum >= priv->hw_cfg->dev_endpoints ||
      (len > 0u && safe_dma_addr == 0u))
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&priv->lock);
  ep = &priv->in_ep[epnum];
  if (!priv->started || ep->maxpacket == 0u)
    {
      spin_unlock_irqrestore(&priv->lock, flags);
      return USB_HW_RES(OS_DISCONNECTED);
    }

  if (!dwc2_xfer_fits_hw(epnum, len, ep->maxpacket, false))
    {
      spin_unlock_irqrestore(&priv->lock, flags);
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  dma_addr = (len == 0u) ? (uintptr_t)g_usb_zlp_tx_dummy : safe_dma_addr;

  /* ST LL USB_EPStartXfer asymmetry guard: IN reads dma_addr, OUT reads xfer_buff.
   * Always dual-write a valid AXI SRAM address into both fields (even for ZLP).
   */
  ep->dma_addr = (uint32_t)dma_addr;
  ep->xfer_buff = (uint8_t *)dma_addr;
  ep->xfer_len = len;
  ep->xfer_count = 0u;
  st = USB_EPStartXfer(priv->usb, ep, 1u);
  spin_unlock_irqrestore(&priv->lock, flags);

  return st == HAL_OK ? OS_RESULT_OK : USB_HW_RES(OS_IO_ERROR);
}

static os_result stm32h7_usb_ep_rx_dma(os_usb_udc_backend *hw,
                                       uint8_t ep_out,
                                       uintptr_t safe_dma_addr,
                                       uint32_t max_len)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  uint8_t epnum = os_usb_ep_num(ep_out);
  USB_OTG_EPTypeDef *ep;
  uintptr_t dma_addr;
  irqstate_t flags;
  HAL_StatusTypeDef st;

  if (priv == NULL || priv->usb == NULL || priv->hw_cfg == NULL ||
      !priv->hw_cfg->dma_enable ||
      os_usb_ep_is_in(ep_out) || epnum >= priv->hw_cfg->dev_endpoints ||
      (max_len > 0u && safe_dma_addr == 0u))
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&priv->lock);
  ep = &priv->out_ep[epnum];
  if (!priv->started || ep->maxpacket == 0u)
    {
      spin_unlock_irqrestore(&priv->lock, flags);
      return USB_HW_RES(OS_DISCONNECTED);
    }

  if (max_len == 0u && ep->maxpacket > (uint32_t)sizeof(g_usb_zlp_rx_dummy))
    {
      spin_unlock_irqrestore(&priv->lock, flags);
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (epnum != 0u && max_len > 0u && (max_len % ep->maxpacket) != 0u)
    {
      spin_unlock_irqrestore(&priv->lock, flags);
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (!dwc2_xfer_fits_hw(epnum, max_len, ep->maxpacket, true))
    {
      spin_unlock_irqrestore(&priv->lock, flags);
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  dma_addr = (max_len == 0u) ? (uintptr_t)g_usb_zlp_rx_dummy : safe_dma_addr;

  /* ST LL USB_EPStartXfer asymmetry guard: dual-write a valid AXI SRAM address
   * into both fields (even for ZLP so DOEPDMA never remains 0 or points into
   * the 32B setup_dma_buf).
   */
  ep->dma_addr = (uint32_t)dma_addr;
  ep->xfer_buff = (uint8_t *)dma_addr;
  ep->xfer_len = max_len;
  ep->xfer_size = (max_len == 0u) ? ep->maxpacket : max_len;
  ep->xfer_count = 0u;
  st = USB_EPStartXfer(priv->usb, ep, 1u);
  ep->xfer_len = max_len;
  spin_unlock_irqrestore(&priv->lock, flags);

  return st == HAL_OK ? OS_RESULT_OK : USB_HW_RES(OS_IO_ERROR);
}

static void pop_one_rxflvl_locked(stm32h7_usb_device_port *priv);

static void stm32h7_usb_ep_abort(os_usb_udc_backend *hw, uint8_t ep_addr)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  uint8_t epnum = os_usb_ep_num(ep_addr);
  bool is_in = os_usb_ep_is_in(ep_addr);
  USB_OTG_GlobalTypeDef *usb;
  uint32_t USBx_BASE;
  USB_OTG_EPTypeDef *ep;
  irqstate_t flags;

  if (priv == NULL || priv->usb == NULL || priv->hw_cfg == NULL ||
      epnum >= priv->hw_cfg->dev_endpoints)
    {
      return;
    }

  usb = priv->usb;
  USBx_BASE = (uint32_t)(uintptr_t)usb;

  flags = spin_lock_irqsave(&priv->lock);
  ep = is_in ? &priv->in_ep[epnum] : &priv->out_ep[epnum];
  if (epnum == 0u)
    {
      /* EP0 never calls USB_EPStopXfer (RM0468: EP0 has no EPDIS flow). */
      if (is_in)
        {
          uint32_t poll = 0u;

          CLEAR_BIT(USBx_DEVICE->DIEPEMPMSK, UINT32_C(1));
          SET_BIT(USBx_INEP(0u)->DIEPCTL, USB_OTG_DIEPCTL_SNAK);
          while (READ_BIT(USBx_INEP(0u)->DIEPINT,
                          USB_OTG_DIEPINT_INEPNE) == 0u &&
                 poll < STM32H7_USB_ABORT_POLL_MAX)
            {
              poll++;
            }
          CLEAR_IN_EP_INTR(0u, USB_OTG_DIEPINT_INEPNE);
          (void)USB_FlushTxFifo(usb, 0u);
          CLEAR_IN_EP_INTR(0u, USB_OTG_DIEPINT_XFRC);
        }
      else
        {
          SET_BIT(USBx_OUTEP(0u)->DOEPCTL, USB_OTG_DOEPCTL_SNAK);
          CLEAR_OUT_EP_INTR(0u, USB_OTG_DOEPINT_XFRC);
        }
    }
  else if (is_in)
    {
      CLEAR_BIT(USBx_DEVICE->DIEPEMPMSK, UINT32_C(1) << epnum);
      if (READ_BIT(USBx_INEP(epnum)->DIEPCTL, USB_OTG_DIEPCTL_EPENA) != 0u)
        {
          /* RM0468 §57.17.6 non-EP0 IN disable sequence: SNAK -> poll INEPNE ->
           * EPDIS (USB_EPStopXfer) -> FlushTxFifo -> clear EPDISD.
           */
          uint32_t poll = 0u;

          SET_BIT(USBx_INEP(epnum)->DIEPCTL, USB_OTG_DIEPCTL_SNAK);
          while (READ_BIT(USBx_INEP(epnum)->DIEPINT,
                          USB_OTG_DIEPINT_INEPNE) == 0u &&
                 poll < STM32H7_USB_ABORT_POLL_MAX)
            {
              poll++;
            }
          CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_INEPNE);
          (void)USB_EPStopXfer(usb, ep);
          (void)USB_FlushTxFifo(usb, (uint32_t)epnum);
          CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_EPDISD);
        }
      else
        {
          (void)USB_FlushTxFifo(usb, (uint32_t)epnum);
        }
      CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_XFRC);
    }
  else
    {
      if (READ_BIT(USBx_OUTEP(epnum)->DOEPCTL, USB_OTG_DOEPCTL_EPENA) != 0u)
        {
          /* RM0468 non-EP0 OUT disable sequence: SGONAK -> wait BOUTNAKEFF ->
           * EPDIS|SNAK -> wait !EPENA/EPDISD -> clear EPDISD -> CGONAK.
           * In Slave (FIFO) mode, pending RxFIFO packets block BOUTNAKEFF
           * from asserting while IRQs are masked; clear this EP's buffer and
           * drain GINTSTS.RXFLVL entries inside the poll loop.
           */
          uint32_t poll = 0u;

          ep->xfer_buff = NULL;
          ep->xfer_len = 0u;
          ep->xfer_count = 0u;
          ep->dma_addr = 0u;

          SET_BIT(USBx_DEVICE->DCTL, USB_OTG_DCTL_SGONAK);
          while (READ_BIT(usb->GINTSTS, USB_OTG_GINTSTS_BOUTNAKEFF) == 0u &&
                 poll < STM32H7_USB_ABORT_POLL_MAX)
            {
              if (!priv->hw_cfg->dma_enable &&
                  READ_BIT(usb->GINTSTS, USB_OTG_GINTSTS_RXFLVL) != 0u)
                {
                  pop_one_rxflvl_locked(priv);
                }
              poll++;
            }

          if (READ_BIT(USBx_OUTEP(epnum)->DOEPCTL, USB_OTG_DOEPCTL_EPENA) != 0u)
            {
              SET_BIT(USBx_OUTEP(epnum)->DOEPCTL,
                      USB_OTG_DOEPCTL_EPDIS | USB_OTG_DOEPCTL_SNAK);

              poll = 0u;
              while (READ_BIT(USBx_OUTEP(epnum)->DOEPCTL, USB_OTG_DOEPCTL_EPENA) != 0u &&
                     READ_BIT(USBx_OUTEP(epnum)->DOEPINT, USB_OTG_DOEPINT_EPDISD) == 0u &&
                     poll < STM32H7_USB_ABORT_POLL_MAX)
                {
                  if (!priv->hw_cfg->dma_enable &&
                      READ_BIT(usb->GINTSTS, USB_OTG_GINTSTS_RXFLVL) != 0u)
                    {
                      pop_one_rxflvl_locked(priv);
                    }
                  poll++;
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

  ep->xfer_buff = NULL;
  ep->xfer_len = 0u;
  ep->xfer_count = 0u;
  ep->dma_addr = 0u;
  spin_unlock_irqrestore(&priv->lock, flags);
}

static const os_usb_udc_backend_ops g_stm32h7_usb_ops =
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
  .ep_tx_dma     = stm32h7_usb_ep_tx_dma,
  .ep_rx_dma     = stm32h7_usb_ep_rx_dma,
  .ep_abort      = stm32h7_usb_ep_abort
};

/* =========================================================================
 * Unified ST LL DWC2 Interrupt Service Routine (Zero HAL_PCD_IRQHandler)
 * ========================================================================= */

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

static void pop_one_rxflvl_locked(stm32h7_usb_device_port *priv)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  uint32_t grxstsp;
  uint32_t epnum;
  uint32_t bcnt;
  uint32_t pktsts;

  grxstsp = READ_REG(usb->GRXSTSP);
  epnum   = grxstsp & USB_OTG_GRXSTSP_EPNUM;
  bcnt    = (grxstsp & USB_OTG_GRXSTSP_BCNT) >> USB_OTG_GRXSTSP_BCNT_Pos;
  pktsts  = (grxstsp & USB_OTG_GRXSTSP_PKTSTS) >> USB_OTG_GRXSTSP_PKTSTS_Pos;

  if (epnum < priv->hw_cfg->dev_endpoints)
    {
      USB_OTG_EPTypeDef *ep = &priv->out_ep[epnum];

      if (pktsts == STS_DATA_UPDT)
        {
          if (bcnt > 0u)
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
  pop_one_rxflvl_locked(priv);
  USB_UNMASK_INTERRUPT(usb, USB_OTG_GINTSTS_RXFLVL);
}

static void write_empty_tx_fifo(stm32h7_usb_device_port *priv, uint32_t epnum)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  uint32_t USBx_BASE = (uint32_t)(uintptr_t)usb;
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
      avail = READ_REG(USBx_INEP(epnum)->DTXFSTS) & USB_OTG_DTXFSTS_INEPTFSAV;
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

static void handle_oepint_irq(stm32h7_usb_device_port *priv)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  uint32_t USBx_BASE = (uint32_t)(uintptr_t)usb;
  uint32_t ep_intr = USB_ReadDevAllOutEpInterrupt(usb);
  uint32_t epnum = 0u;
  bool use_dma = priv->hw_cfg->dma_enable;

  while (ep_intr != 0u && epnum < priv->hw_cfg->dev_endpoints)
    {
      if ((ep_intr & 1u) != 0u)
        {
          uint32_t epint = USB_ReadDevOutEPInterrupt(usb, (uint8_t)epnum);

          if ((epint & USB_OTG_DOEPINT_XFRC) != 0u)
            {
              uint32_t raw_doepint = READ_REG(USBx_OUTEP(epnum)->DOEPINT);

              CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_XFRC);

              if ((raw_doepint & USB_OTG_DOEPINT_STPKTRX) != 0u)
                {
                  CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_STPKTRX);
                }
              else if (!(use_dma && (raw_doepint & USB_OTG_DOEPINT_STUP) != 0u))
                {
                  USB_OTG_EPTypeDef *ep = &priv->out_ep[epnum];
                  uint32_t xferred;

                  if ((raw_doepint & USB_OTG_DOEPINT_OTEPSPR) != 0u)
                    {
                      CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_OTEPSPR);
                    }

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
                          xferred = (ep->xfer_size >= rem)
                                      ? (ep->xfer_size - rem)
                                      : 0u;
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

                  os_usb_udc_on_ep_out_done(priv->port,
                                            os_usb_ep_addr_out((uint8_t)epnum),
                                            xferred);
                }
            }

          if ((epint & USB_OTG_DOEPINT_STUP) != 0u)
            {
              uint32_t raw_doepint = READ_REG(USBx_OUTEP(epnum)->DOEPINT);
              const uint8_t *setup_hint = NULL;

              CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_STUP);
              if ((raw_doepint & USB_OTG_DOEPINT_STPKTRX) != 0u)
                {
                  CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_STPKTRX);
                }

              /* DWC2 hardware automatically clears EP0 STALL on new SETUP;
               * sync software stall mirrors before notifying usb_dev.c.
               */
              if (epnum == 0u)
                {
                  priv->in_ep[0].is_stall = 0u;
                  priv->out_ep[0].is_stall = 0u;
                }

              if (use_dma)
                {
                  uint32_t doepdma = READ_REG(USBx_OUTEP(0u)->DOEPDMA);
                  if (doepdma >= 8u)
                    {
                      setup_hint = (const uint8_t *)(uintptr_t)(doepdma - 8u);
                    }
                }
              else
                {
                  setup_hint = priv->slave_setup;
                }

              /* Kernel usb_dev.c completes setup_dma_buf (and any preempted
               * EP0 DATA_OUT) cache invalidation in DMA mode, selects the exact
               * 8B SETUP slot from setup_hint, and calls ep0_arm_setup().
               */
              os_usb_udc_on_setup(priv->port, setup_hint);
            }

          if ((epint & USB_OTG_DOEPINT_AHBERR) != 0u)
            {
              priv->ahberr_count++;
              CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_AHBERR);
            }

          if ((epint & USB_OTG_DOEPINT_OTEPDIS) != 0u)
            {
              CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_OTEPDIS);
            }

          if ((epint & USB_OTG_DOEPINT_EPDISD) != 0u)
            {
              if (READ_BIT(usb->GINTSTS, USB_OTG_GINTSTS_BOUTNAKEFF) != 0u)
                {
                  SET_BIT(USBx_DEVICE->DCTL, USB_OTG_DCTL_CGONAK);
                }
              CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_EPDISD);
            }

          if ((epint & USB_OTG_DOEPINT_OTEPSPR) != 0u)
            {
              CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_OTEPSPR);
            }

          if ((epint & USB_OTG_DOEPINT_NAK) != 0u)
            {
              CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_NAK);
            }
        }

      epnum++;
      ep_intr >>= 1u;
    }
}

static void handle_iepint_irq(stm32h7_usb_device_port *priv)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  uint32_t USBx_BASE = (uint32_t)(uintptr_t)usb;
  uint32_t ep_intr = USB_ReadDevAllInEpInterrupt(usb);
  uint32_t epnum = 0u;
  bool use_dma = priv->hw_cfg->dma_enable;

  while (ep_intr != 0u && epnum < priv->hw_cfg->dev_endpoints)
    {
      if ((ep_intr & 1u) != 0u)
        {
          uint32_t epint = USB_ReadDevInEPInterrupt(usb, (uint8_t)epnum);

          if ((epint & USB_OTG_DIEPINT_XFRC) != 0u)
            {
              uint32_t xferred;

              CLEAR_BIT(USBx_DEVICE->DIEPEMPMSK,
                        UINT32_C(1) << (epnum & EP_ADDR_MSK));
              CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_XFRC);

              xferred = use_dma ? priv->in_ep[epnum].xfer_len
                                : priv->in_ep[epnum].xfer_count;
              os_usb_udc_on_ep_in_done(priv->port,
                                       os_usb_ep_addr_in((uint8_t)epnum),
                                       xferred);
            }

          if ((epint & USB_OTG_DIEPINT_TOC) != 0u)
            {
              CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_TOC);
            }

          if ((epint & USB_OTG_DIEPINT_ITTXFE) != 0u)
            {
              CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_ITTXFE);
            }

          if ((epint & USB_OTG_DIEPINT_INEPNE) != 0u)
            {
              CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_INEPNE);
            }

          if ((epint & USB_OTG_DIEPINT_EPDISD) != 0u)
            {
              (void)USB_FlushTxFifo(usb, epnum);
              CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_EPDISD);
            }

          if ((epint & USB_OTG_DIEPINT_AHBERR) != 0u)
            {
              priv->ahberr_count++;
              CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_AHBERR);
            }

          if (!use_dma && (epint & USB_OTG_DIEPINT_TXFE) != 0u)
            {
              write_empty_tx_fifo(priv, epnum);
            }
        }

      epnum++;
      ep_intr >>= 1u;
    }
}

static void handle_usbrst_irq(stm32h7_usb_device_port *priv)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  uint32_t USBx_BASE = (uint32_t)(uintptr_t)usb;
  uint32_t i;

  (void)USB_DeActivateRemoteWakeup(usb);
  WRITE_REG(USBx_DEVICE->DIEPEMPMSK, 0u);
  (void)USB_FlushTxFifo(usb, 0x10u);

  for (i = 0u; i < priv->hw_cfg->dev_endpoints; i++)
    {
      CLEAR_IN_EP_INTR(i, STM32H7_USB_EPINT_CLEAR_ALL);
      CLEAR_OUT_EP_INTR(i, STM32H7_USB_EPINT_CLEAR_ALL);
      CLEAR_BIT(USBx_INEP(i)->DIEPCTL, USB_OTG_DIEPCTL_STALL);
      CLEAR_BIT(USBx_OUTEP(i)->DOEPCTL, USB_OTG_DOEPCTL_STALL);
      SET_BIT(USBx_OUTEP(i)->DOEPCTL, USB_OTG_DOEPCTL_SNAK);
      priv->in_ep[i].is_stall = 0u;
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
  priv->last_setup_dma_addr = 0u;

  (void)USB_SetDevAddress(usb, 0u);
  /* In Slave mode arm EP0 SETUP now; in DMA mode defer to handle_enumdne_irq()
   * -> os_usb_udc_on_reset() -> ep0_arm_setup() so DOEPCTL0.EPENA is never set
   * with a stale setup_dma_addr.
   */
  if (!priv->hw_cfg->dma_enable)
    {
      (void)USB_EP0_OutStart(usb, 0u, NULL);
    }

  USB_ClearInterrupts(usb, USB_OTG_GINTSTS_USBRST);
}

static void handle_enumdne_irq(stm32h7_usb_device_port *priv)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  uint8_t ll_speed;

  (void)USB_ActivateSetup(usb);
  ll_speed = USB_GetDevSpeed(usb);
  priv->active_ll_speed = ll_speed;
  (void)USB_SetTurnaroundTime(usb, HAL_RCC_GetHCLKFreq(), ll_speed);

  USB_ClearInterrupts(usb, USB_OTG_GINTSTS_ENUMDNE);

  /* Notify usb_dev.c with negotiated speed; it resets functions and calls
   * ep0_arm_setup() with a fresh cache-prepared setup_dma_addr.
   */
  os_usb_udc_on_reset(priv->port, map_ll_speed(ll_speed));
}

static void on_usb_irq(os_irq_listener *listener)
{
  stm32h7_usb_device_port *priv;
  USB_OTG_GlobalTypeDef *usb;
  uint32_t USBx_BASE;
  uint32_t gintsts;

  if (listener == NULL)
    {
      return;
    }

  priv = OS_CONTAINER_OF(listener, stm32h7_usb_device_port, irq_listener);
  if (!priv->started || priv->usb == NULL || priv->port == NULL)
    {
      return;
    }

  usb = priv->usb;
  USBx_BASE = (uint32_t)(uintptr_t)usb;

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

  if (!priv->hw_cfg->dma_enable && (gintsts & USB_OTG_GINTSTS_RXFLVL) != 0u)
    {
      handle_rxflvl_irq(priv);
    }

  if ((gintsts & USB_OTG_GINTSTS_IEPINT) != 0u)
    {
      handle_iepint_irq(priv);
    }

  if ((gintsts & USB_OTG_GINTSTS_OEPINT) != 0u)
    {
      handle_oepint_irq(priv);
    }

  if ((gintsts & USB_OTG_GINTSTS_WKUINT) != 0u)
    {
      (void)USB_DeActivateRemoteWakeup(usb);
      USB_ClearInterrupts(usb, USB_OTG_GINTSTS_WKUINT);
      os_usb_udc_on_resume(priv->port);
    }

  if ((gintsts & USB_OTG_GINTSTS_USBSUSP) != 0u)
    {
      if (READ_BIT(USBx_DEVICE->DSTS, USB_OTG_DSTS_SUSPSTS) != 0u)
        {
          os_usb_udc_on_suspend(priv->port);
        }
      USB_ClearInterrupts(usb, USB_OTG_GINTSTS_USBSUSP);
    }

  if ((gintsts & USB_OTG_GINTSTS_USBRST) != 0u)
    {
      handle_usbrst_irq(priv);
    }

  if ((gintsts & USB_OTG_GINTSTS_ENUMDNE) != 0u)
    {
      handle_enumdne_irq(priv);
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
          os_usb_udc_on_disconnect(priv->port);
        }
    }

  /* ARM AN321 §4.2: drain posted DWC2 interrupt clears before IRQ exit. */
  __DSB();
}

/* =========================================================================
 * Typed Driver Probe (Park Soft-Disconnected Until os_usb_dev_connect())
 * ========================================================================= */

static os_result validate_hw_config(const struct stm32h7_usb_device_hw_config *cfg)
{
  uint32_t total_words;
  uint32_t max_words;
  uint32_t i;

  if (cfg == NULL || cfg->instance == NULL || !IS_PCD_ALL_INSTANCE(cfg->instance))
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (cfg->phy_itface != USB_OTG_EMBEDDED_PHY &&
      cfg->phy_itface != USB_OTG_ULPI_PHY)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (cfg->dev_endpoints < 2u || cfg->dev_endpoints > STM32H7_USB_MAX_EPS)
    {
      return USB_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (cfg->tx_fifo_words == NULL ||
      cfg->tx_fifo_count == 0u ||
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

static os_result stm32h7_usb_device_probe(
    const os_device_desc *dev,
    const struct stm32h7_usb_device_hw_config *cfg)
{
  const struct stm32h7_irq_config *irq_cfg;
  stm32h7_usb_device_port *priv;
  os_usb_dev_port *port;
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

  irq_cfg = stm32h7_find_irq_config(dev, 0u);
  if (irq_cfg == NULL)
    {
      return USB_HW_RES(OS_NOT_FOUND);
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
  priv->hw.ops = &g_stm32h7_usb_ops;
  priv->irq_listener.on_irq = on_usb_irq;
  priv->dev = dev;
  priv->hw_cfg = cfg;
  priv->usb = cfg->instance;
  priv->attached_irqn = irq_cfg->irqn;
  spin_lock_init(&priv->lock);
  reset_ep_state(priv);

  port = os_usb_udc_register(dev, &priv->hw);
  if (port == NULL)
    {
      memset(priv, 0, sizeof(*priv));
      return USB_HW_RES(OS_CONFIG_CONFLICT);
    }

  priv->port = port;
  priv->in_use = true;

  /* Remain soft-disconnected and parked (clocks gated, IRQ unattached/masked)
   * until os_usb_dev_connect() invokes stm32h7_usb_start().
   */
  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_usb_device_driver,
                    struct stm32h7_usb_device_hw_config,
                    stm32h7_usb_device_priv_storage,
                    stm32h7_usb_device_probe);
