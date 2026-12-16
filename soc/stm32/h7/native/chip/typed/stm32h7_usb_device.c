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
#define STM32H7_USB_TXFIFO_FLUSH_ALL UINT32_C(0x10)
#define STM32H7_USB_DAINT_EP0_BOTH   UINT32_C(0x10001)
#define STM32H7_USB_SETUP_SLOTS      3u

#define USB_HW_RES(c)                ((os_result){ (c), OS_DOMAIN_USB, 0u, 0u })

static inline os_result usb_hw_res(os_status_code c)
{
  return (c == OS_OK) ? OS_RESULT_OK : USB_HW_RES(c);
}

_Static_assert(USB_OTG_ULPI_PHY == 1U, "USB_OTG_ULPI_PHY mismatch");
_Static_assert(USB_OTG_EMBEDDED_PHY == 2U, "USB_OTG_EMBEDDED_PHY mismatch");
_Static_assert(USBD_HS_SPEED == 0U, "USBD_HS_SPEED mismatch");
_Static_assert(USBD_FS_SPEED == 2U, "USBD_FS_SPEED mismatch");
_Static_assert(USB_OTG_DIEPCTL_EPENA == USB_OTG_DOEPCTL_EPENA,
               "EPENA bit mismatch between IN and OUT");
_Static_assert(USB_OTG_DIEPCTL_EPDIS == USB_OTG_DOEPCTL_EPDIS,
               "EPDIS bit mismatch between IN and OUT");
_Static_assert(USB_OTG_DIEPCTL_STALL == USB_OTG_DOEPCTL_STALL,
               "STALL bit mismatch between IN and OUT");
_Static_assert(USB_OTG_DIEPCTL_SD0PID_SEVNFRM == USB_OTG_DOEPCTL_SD0PID_SEVNFRM,
               "SD0PID_SEVNFRM bit mismatch between IN and OUT");
_Static_assert(USB_OTG_DIEPCTL_USBAEP == USB_OTG_DOEPCTL_USBAEP,
               "USBAEP bit mismatch between IN and OUT");
_Static_assert(USB_OTG_DIEPCTL_MPSIZ == USB_OTG_DOEPCTL_MPSIZ,
               "MPSIZ bit mismatch between IN and OUT");
_Static_assert(USB_OTG_DIEPCTL_EPTYP == USB_OTG_DOEPCTL_EPTYP,
               "EPTYP bit mismatch between IN and OUT");
_Static_assert(OS_USB_EP_TYPE_CONTROL == EP_TYPE_CTRL &&
               OS_USB_EP_TYPE_ISOCHRONOUS == EP_TYPE_ISOC &&
               OS_USB_EP_TYPE_BULK == EP_TYPE_BULK &&
               OS_USB_EP_TYPE_INTERRUPT == EP_TYPE_INTR,
               "os_usb_ep_type must match DWC2 EP_TYPE_*");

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
  uint32_t                                       hw_fault_count;
  uint32_t                                       ahberr_count;
  IRQn_Type                                      irqn;
  uint8_t                                        slave_setup[OS_USB_SETUP_PKT_BYTES];
  bool                                           irq_attached;
  bool                                           started;
  bool                                           hw_faulted;
  bool                                           fault_notified;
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
 * TX dummy is immutable zero-initialized .rodata (safe for concurrent H743
 * dual-port reads with zero memset() in start()); RX dummy is in .bss.
 * Both are validated via os_dma_resolve_range(STM32H7_USB_OTG_DMA_MASTER_ID)
 * with os_dma_alloc() fallback when unreachable.
 */
_Alignas(STM32H7_DCACHE_LINE_BYTES)
static const uint8_t g_usb_zlp_tx_dummy[STM32H7_USB_ZLP_TX_DUMMY_BYTES];
_Alignas(STM32H7_DCACHE_LINE_BYTES)
static uint8_t       g_usb_zlp_rx_dummy[STM32H7_USB_ZLP_RX_DUMMY_BYTES];
#endif

static bool usb_dma_range_valid(uintptr_t addr, size_t len)
{
  return addr != 0u && stm32h7_addr_fits_u32(addr, len);
}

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

static inline uint32_t dwc2_xfer_pktcnt(uint8_t epnum,
                                        uint8_t ep_type,
                                        uint32_t len,
                                        uint32_t mps,
                                        bool is_out)
{
  uint32_t pktcnt;

  if (len == 0u)
    {
      return 1u;
    }

  if (mps == 0u || len > STM32H7_USB_XFRSIZ_MAX)
    {
      return 0u;
    }

  if (epnum == 0u)
    {
      return (len <= mps) ? 1u : 0u;
    }

  pktcnt = (len + mps - 1u) / mps;
  if (pktcnt > STM32H7_USB_PKTCNT_MAX ||
      (ep_type == EP_TYPE_ISOC && pktcnt > 3u) ||
      (is_out && (pktcnt * mps) > STM32H7_USB_XFRSIZ_MAX))
    {
      return 0u;
    }

  return pktcnt;
}

static inline uint32_t dwc2_ep0_setup_tsiz(void)
{
  return (UINT32_C(1) << USB_OTG_DOEPTSIZ_PKTCNT_Pos) |
         (STM32H7_USB_SETUP_SLOTS * OS_USB_SETUP_PKT_BYTES) |
         (STM32H7_USB_SETUP_SLOTS << USB_OTG_DOEPTSIZ_STUPCNT_Pos);
}

static inline volatile uint32_t *dwc2_epctl(USB_OTG_GlobalTypeDef *usb,
                                            uint8_t epnum,
                                            bool is_in)
{
  uintptr_t USBx_BASE = (uintptr_t)usb;

  return is_in ? &USBx_INEP(epnum)->DIEPCTL : &USBx_OUTEP(epnum)->DOEPCTL;
}

static void usb_clear_all_ep_intrs(const stm32h7_usb_device_port *priv,
                                   uint32_t ep_cnt)
{
  uintptr_t USBx_BASE = (uintptr_t)priv->usb;
  uint32_t i;

  for (i = 0u; i < ep_cnt; i++)
    {
      CLEAR_IN_EP_INTR(i, STM32H7_USB_EPINT_CLEAR_ALL);
      CLEAR_OUT_EP_INTR(i, STM32H7_USB_EPINT_CLEAR_ALL);
    }
}

/* Modify DIEPCTLx/DOEPCTLx without echoing RW1S EPENA (or EPDIS unless set). */
static void dwc2_modify_epctl(volatile uint32_t *reg,
                              uint32_t clear_mask,
                              uint32_t set_mask)
{
  uint32_t guard = USB_OTG_DIEPCTL_EPENA |
                   (((set_mask & USB_OTG_DIEPCTL_EPDIS) == 0u)
                      ? USB_OTG_DIEPCTL_EPDIS
                      : 0u);

  WRITE_REG(*reg, (READ_REG(*reg) & ~(guard | clear_mask)) | set_mask);
}

static void pop_one_rxflvl(stm32h7_usb_device_port *priv);

typedef enum usb_poll_mode
{
  USB_POLL_CLR_2MS       = 0x0u,
  USB_POLL_SET_5MS       = 0x3u, /* bit0: want_set, bit1: 5 ms */
  USB_POLL_CLR_DRAIN_2MS = 0x4u, /* bit2: drain slave RXFLVL */
  USB_POLL_SET_DRAIN_2MS = 0x5u, /* bit0: want_set, bit2: drain */
  USB_POLL_DELAY_1US     = 0x8u  /* bit3: 1 us quiet DWT delay (no AHB reads) */
} usb_poll_mode;

static bool usb_poll_reg_dwt(stm32h7_usb_device_port *priv,
                             volatile uint32_t *reg,
                             uint32_t mask,
                             usb_poll_mode mode)
{
  uint32_t timeout_us = ((mode & 0x2u) != 0u) ? 5000u
                        : (((mode & 0x8u) != 0u) ? 1u : 2000u);
  bool want_set = (mode & 0x1u) != 0u;
  bool drain_rx = (mode & 0x4u) != 0u;
  stm32h7_dwt_wait_t wait;
  bool expired = false;

  stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                         timeout_us, 8192u);
  for (;;)
    {
      if (mask != 0u && (((READ_REG(*reg) & mask) != 0u) == want_set))
        {
          return true;
        }
      if (expired)
        {
          return mask == 0u;
        }
      expired = stm32h7_dwt_wait_expired(&wait);
      if (drain_rx)
        {
          if (!priv->hw_cfg->dma_enable &&
              READ_BIT(priv->usb->GINTSTS, USB_OTG_GINTSTS_RXFLVL) != 0u)
            {
              pop_one_rxflvl(priv);
            }
        }
      else
        {
          __NOP();
        }
    }
}

static inline void stm32h7_usb_pend_irq(const stm32h7_usb_device_port *priv)
{
  NVIC_SetPendingIRQ(priv->irqn);
  /* ARM AN321 s4.3: ensure NVIC ISPR write completes before lock release. */
  __DSB();
}

static inline void usb_notify_disconnect(stm32h7_usb_device_port *priv)
{
  os_usb_dev_port *owner = usb_owner(priv);

  if (owner != NULL)
    {
      os_usb_udc_on_disconnect(owner);
    }
}

static void usb_notify_fault_disconnect_once(stm32h7_usb_device_port *priv)
{
  if (usb_is_faulted(priv) &&
      !__atomic_exchange_n(&priv->fault_notified, true, __ATOMIC_ACQ_REL))
    {
      usb_notify_disconnect(priv);
    }
}

static inline os_usb_speed map_ll_speed(uint8_t ll_speed)
{
  return (ll_speed == USBD_HS_SPEED) ? OS_USB_SPEED_HIGH : OS_USB_SPEED_FULL;
}

static inline bool usb_wait_ahbidl_dwt(stm32h7_usb_device_port *priv)
{
  return usb_poll_reg_dwt(priv, &priv->usb->GRSTCTL,
                          USB_OTG_GRSTCTL_AHBIDL, USB_POLL_SET_5MS);
}

static bool usb_grstctl_op_dwt(stm32h7_usb_device_port *priv,
                               uint32_t write_val)
{
  uint32_t poll_bit = write_val & (USB_OTG_GRSTCTL_CSRST |
                                   USB_OTG_GRSTCTL_RXFFLSH |
                                   USB_OTG_GRSTCTL_TXFFLSH);

  if (!usb_wait_ahbidl_dwt(priv))
    {
      return false;
    }

  WRITE_REG(priv->usb->GRSTCTL, write_val);
  return usb_poll_reg_dwt(priv, &priv->usb->GRSTCTL, poll_bit, USB_POLL_CLR_2MS);
}

static inline bool usb_flush_tx_fifo_dwt(stm32h7_usb_device_port *priv,
                                         uint32_t num)
{
  return usb_grstctl_op_dwt(
      priv,
      USB_OTG_GRSTCTL_TXFFLSH |
        ((num & UINT32_C(0x1F)) << USB_OTG_GRSTCTL_TXFNUM_Pos));
}

static inline bool usb_flush_rx_fifo_dwt(stm32h7_usb_device_port *priv)
{
  return usb_grstctl_op_dwt(priv, USB_OTG_GRSTCTL_RXFFLSH);
}

static bool usb_flush_fifos_dwt(stm32h7_usb_device_port *priv, bool flush_tx)
{
  bool ok = usb_flush_rx_fifo_dwt(priv);

  if (flush_tx)
    {
      ok = ok && usb_flush_tx_fifo_dwt(priv, STM32H7_USB_TXFIFO_FLUSH_ALL);
    }
  return ok;
}

static void usb_isolate_hw_fault(stm32h7_usb_device_port *priv)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  uintptr_t USBx_BASE = (uintptr_t)usb;
  bool embedded_phy = (priv->hw_cfg != NULL &&
                       priv->hw_cfg->phy_itface == USB_OTG_EMBEDDED_PHY);
  uint32_t pass;

  __atomic_fetch_add(&priv->hw_fault_count, 1u, __ATOMIC_RELAXED);

  /* Pass 0: quiesce pull-up & embedded FS PHY BEFORE CSRST (no D+ glitch).
   * Pass 1: re-assert isolation + forced device mode AFTER CSRST.
   */
  for (pass = 0u; pass < 2u; pass++)
    {
      (void)USB_DisableGlobalInt(usb);
      if (pass != 0u)
        {
          SET_BIT(usb->GUSBCFG, USB_OTG_GUSBCFG_FDMOD);
        }
      SET_BIT(USBx_DEVICE->DCTL, USB_OTG_DCTL_SDIS);
      if (embedded_phy)
        {
          CLEAR_BIT(usb->GCCFG, USB_OTG_GCCFG_PWRDWN | USB_OTG_GCCFG_VBDEN);
        }

      if (pass == 0u &&
          usb_grstctl_op_dwt(priv, USB_OTG_GRSTCTL_CSRST))
        {
          /* Wait >= 1 us (>= 3 PHY cycles at 48 MHz) quietly with zero AHB reads */
          (void)usb_poll_reg_dwt(priv, NULL, 0u, USB_POLL_DELAY_1US);
        }
    }

  usb_set_faulted(priv, true);
  if (priv->irq_attached &&
      !__atomic_load_n(&priv->fault_notified, __ATOMIC_ACQUIRE))
    {
      stm32h7_usb_pend_irq(priv);
    }
}

static void usb_reset_ep_xfer(USB_OTG_EPTypeDef *ep)
{
  ep->xfer_buff  = NULL;
  ep->xfer_len   = 0u;
  ep->xfer_count = 0u;
  ep->xfer_size  = 0u;
  ep->dma_addr   = 0u;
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
      priv->out_ep[i].num        = i;
      if (i != 0u)
        {
          priv->in_ep[i].type  = EP_TYPE_BULK;
          priv->out_ep[i].type = EP_TYPE_BULK;
        }
    }
  priv->in_ep[0].maxpacket  = USB_OTG_MAX_EP0_SIZE;
  priv->out_ep[0].maxpacket = USB_OTG_MAX_EP0_SIZE;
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

static os_status_code usb_resolve_or_alloc_zlp(const uint8_t *static_buf,
                                              size_t len,
                                              uint8_t req_access,
                                              bool clean_zero,
                                              uint8_t **out_heap,
                                              uintptr_t *out_dma)
{
  uintptr_t sync_addr;
  uint8_t *heap_buf = NULL;
  uintptr_t dma_addr = 0u;
  os_result rc;

  *out_heap = NULL;
  *out_dma  = 0u;

  rc = os_dma_resolve_range(STM32H7_USB_OTG_DMA_MASTER_ID,
                            (uintptr_t)static_buf, len,
                            req_access, &dma_addr);
  if (rc.code == OS_OK && usb_dma_range_valid(dma_addr, len))
    {
      sync_addr = (uintptr_t)static_buf;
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
          return rc.code;
        }
      if (!usb_dma_range_valid(dma_addr, len))
        {
          (void)os_dma_free(heap_buf);
          return OS_UNAVAILABLE;
        }
      if (clean_zero)
        {
          memset(heap_buf, 0, len);
        }
      sync_addr = (uintptr_t)heap_buf;
    }

  rc = os_dma_sync_range(sync_addr, len,
                         clean_zero ? OS_DMA_SYNC_CLEAN : OS_DMA_SYNC_INVALIDATE);
  if (rc.code != OS_OK)
    {
      if (heap_buf != NULL)
        {
          (void)os_dma_free(heap_buf);
        }
      return rc.code;
    }

  *out_heap = heap_buf;
  *out_dma  = dma_addr;
  return OS_OK;
}

static os_status_code usb_prepare_zlp_buffers(stm32h7_usb_device_port *priv)
{
  os_status_code err;

  usb_release_zlp_buffers(priv);

  err = usb_resolve_or_alloc_zlp(g_usb_zlp_tx_dummy, sizeof(g_usb_zlp_tx_dummy),
                                 OS_MEMORY_ACCESS_READ, true,
                                 &priv->zlp_tx_heap, &priv->zlp_tx_dma);
  if (err != OS_OK)
    {
      return err;
    }

  err = usb_resolve_or_alloc_zlp(g_usb_zlp_rx_dummy, sizeof(g_usb_zlp_rx_dummy),
                                 OS_MEMORY_ACCESS_WRITE, false,
                                 &priv->zlp_rx_heap, &priv->zlp_rx_dma);
  if (err != OS_OK)
    {
      usb_release_zlp_buffers(priv);
      return err;
    }

  return OS_OK;
}
#else
static void usb_release_zlp_buffers(stm32h7_usb_device_port *priv)
{
  priv->zlp_tx_heap = NULL;
  priv->zlp_rx_heap = NULL;
  priv->zlp_tx_dma  = 0u;
  priv->zlp_rx_dma  = 0u;
}

static os_status_code usb_prepare_zlp_buffers(stm32h7_usb_device_port *priv)
{
  usb_release_zlp_buffers(priv);
  return OS_CONFIG_CONFLICT;
}
#endif

static os_status_code wait_usb33_voltage_ready(void)
{
  uint32_t start_tick = HAL_GetTick();

  /* VDD33USB is externally supplied: enable voltage detector ONLY. */
  HAL_PWREx_EnableUSBVoltageDetector();

  while (__HAL_PWR_GET_FLAG(PWR_FLAG_USB33RDY) == 0u)
    {
      if ((HAL_GetTick() - start_tick) >= STM32H7_USB33_TIMEOUT_MS)
        {
          return OS_TIMEOUT;
        }
    }

  return OS_OK;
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
      uint32_t reg_val = (fifo_words << USB_OTG_DIEPTXF_INEPTXFD_Pos) | tx_offset;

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

static bool usb_quiesce_in_ep_dwt(stm32h7_usb_device_port *priv,
                                  uint8_t epnum,
                                  bool clear_stall);

static void usb_quiesce_hw(stm32h7_usb_device_port *priv,
                           bool clear_ep_ints,
                           bool flush_fifos)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  uintptr_t USBx_BASE = (uintptr_t)usb;
  uint32_t ep_cnt = (priv->hw_cfg != NULL &&
                     priv->hw_cfg->dev_endpoints <= STM32H7_USB_MAX_EPS)
                      ? priv->hw_cfg->dev_endpoints
                      : STM32H7_USB_MAX_EPS;
  bool ahbidl_ok;

  (void)USB_DisableGlobalInt(usb);
  if (priv->irq_attached)
    {
      os_device_irq_disable(priv->dev);
      (void)os_device_irq_detach(priv->dev, 0u);
      priv->irq_attached = false;
    }

  (void)USB_DevDisconnect(usb);

  WRITE_REG(usb->GINTMSK, 0u);
  WRITE_REG(USBx_DEVICE->DIEPMSK, 0u);
  WRITE_REG(USBx_DEVICE->DOEPMSK, 0u);
  WRITE_REG(USBx_DEVICE->DAINTMSK, 0u);
  WRITE_REG(USBx_DEVICE->DIEPEMPMSK, 0u);

  {
    bool dma_was_enabled =
        (READ_BIT(usb->GAHBCFG, USB_OTG_GAHBCFG_DMAEN) != 0u);

    ahbidl_ok = usb_wait_ahbidl_dwt(priv);
    if (ahbidl_ok)
      {
        CLEAR_BIT(usb->GAHBCFG, USB_OTG_GAHBCFG_DMAEN);
        if (flush_fifos && !usb_is_faulted(priv))
          {
            bool in_ok = true;
            uint32_t i;

            for (i = 0u; i < ep_cnt; i++)
              {
                if (!usb_quiesce_in_ep_dwt(priv, (uint8_t)i, false))
                  {
                    in_ok = false;
                  }
              }
            (void)usb_flush_fifos_dwt(priv, in_ok);
          }
      }

    if (clear_ep_ints)
      {
        usb_clear_all_ep_intrs(priv, ep_cnt);
      }

    if (priv->hw_cfg != NULL &&
        priv->hw_cfg->phy_itface == USB_OTG_EMBEDDED_PHY)
      {
        CLEAR_BIT(usb->GCCFG, USB_OTG_GCCFG_PWRDWN | USB_OTG_GCCFG_VBDEN);
      }

    if (dma_was_enabled && !ahbidl_ok)
      {
        priv->zlp_leaked = true;
      }
    else if (!priv->zlp_leaked)
      {
        usb_release_zlp_buffers(priv);
      }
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
  bool hw_touched = false;
  os_status_code err = OS_OK;

  if (priv == NULL || priv->hw_cfg == NULL || priv->usb == NULL)
    {
      err = OS_INVALID_ARGUMENT;
      goto out;
    }

  if (priv->zlp_leaked)
    {
      err = OS_IO_ERROR;
      goto out;
    }

  cfg = priv->hw_cfg;
  usb = priv->usb;

  if (cfg->dma_enable)
    {
      if (!usb_dma_range_valid(setup_dma_addr,
                               STM32H7_USB_SETUP_SLOTS * OS_USB_SETUP_PKT_BYTES))
        {
          err = OS_INVALID_ARGUMENT;
          goto out;
        }
      err = usb_prepare_zlp_buffers(priv);
      if (err != OS_OK)
        {
          goto out;
        }
    }

  if (cfg->phy_itface == USB_OTG_EMBEDDED_PHY)
    {
      err = wait_usb33_voltage_ready();
      if (err != OS_OK)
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

  hw_touched = true;
  (void)USB_DisableGlobalInt(usb);
  /* Clear PWRDWN & VBDEN before USB_CoreInit() (VBDEN survives CSRST and
   * would otherwise pull D+ high during USB_SetCurrentMode()'s 10 ms delay).
   */
  CLEAR_BIT(usb->GCCFG, USB_OTG_GCCFG_PWRDWN | USB_OTG_GCCFG_VBDEN);
  if (USB_CoreInit(usb, ll_cfg) != HAL_OK ||
      USB_SetCurrentMode(usb, USB_DEVICE_MODE) != HAL_OK)
    {
      goto fail_io;
    }

  /* Keep pull-up disconnected before and after USB_DevInit() (even under HW
   * VBUS sensing) until FIFOs and IRQ listener are fully armed.
   */
  (void)USB_DevDisconnect(usb);
  if (USB_DevInit(usb, ll_cfg) != HAL_OK)
    {
      goto fail_io;
    }
  (void)USB_DevDisconnect(usb);

  priv->hclk_hz = HAL_RCC_GetHCLKFreq();
  usb_set_faulted(priv, false);
  __atomic_store_n(&priv->fault_notified, false, __ATOMIC_RELEASE);

  if (!cfg->dma_enable)
    {
      SET_BIT(usb->GAHBCFG, USB_OTG_GAHBCFG_TXFELVL);
    }

  USB_MASK_INTERRUPT(usb,
                     USB_OTG_GINTMSK_IISOIXFRM | USB_OTG_GINTMSK_PXFRM_IISOOXFRM);
  usb_program_fifos(usb, cfg);
  if (!usb_flush_fifos_dwt(priv, true))
    {
      goto fail_io;
    }

  reset_ep_state(priv);
  (void)USB_ActivateEndpoint(usb, &priv->in_ep[0]);
  (void)USB_ActivateEndpoint(usb, &priv->out_ep[0]);
  if (!cfg->dma_enable)
    {
      uintptr_t USBx_BASE = (uintptr_t)usb;
      WRITE_REG(USBx_OUTEP(0u)->DOEPTSIZ, dwc2_ep0_setup_tsiz());
    }

  if (!priv->irq_attached)
    {
      err = os_device_irq_attach(priv->dev, 0u, &priv->irq_listener).code;
      if (err != OS_OK)
        {
          goto fail;
        }
      priv->irq_attached = true;
    }

  /* Leave NVIC disabled here: usb_dev.c owns os_device_irq_enable() after
   * transitioning STARTING -> CONNECTED so early IRQs never fire prematurely.
   */
  usb_set_started(priv, true);
  usb_select_crs_sync(cfg);
  (void)USB_DevConnect(usb);
  (void)USB_EnableGlobalInt(usb);
  goto out;

fail_io:
  err = OS_IO_ERROR;
fail:
  if (hw_touched)
    {
      usb_quiesce_hw(priv, false, false);
    }
  else
    {
      usb_release_zlp_buffers(priv);
    }
out:
  return usb_hw_res(err);
}

static void stm32h7_usb_stop(os_usb_udc_backend *hw)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);

  if (priv == NULL || priv->usb == NULL)
    {
      return;
    }

  /* Run disconnect/flush unlocked (usb_dev.c guarantees bus_ref == 0). */
  usb_set_started(priv, false);
  usb_quiesce_hw(priv, true, true);
}

static os_result stm32h7_usb_set_address(os_usb_udc_backend *hw, uint8_t addr)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  os_status_code err;

  if (priv == NULL || priv->usb == NULL || addr > 127u)
    {
      err = OS_INVALID_ARGUMENT;
    }
  else if (usb_is_faulted(priv))
    {
      err = OS_IO_ERROR;
    }
  else
    {
      err = (USB_SetDevAddress(priv->usb, addr) == HAL_OK) ? OS_OK : OS_IO_ERROR;
    }

  return usb_hw_res(err);
}

static os_result stm32h7_usb_ep0_arm_setup(os_usb_udc_backend *hw,
                                           uintptr_t setup_dma_addr)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  uintptr_t USBx_BASE;
  USB_OTG_OUTEndpointTypeDef *outep0;
  uint32_t doepctl0;
  uint32_t doepint0;
  uint32_t doeptsiz0;
  os_status_code err = OS_OK;

  if (priv == NULL || priv->usb == NULL || priv->hw_cfg == NULL ||
      (priv->hw_cfg->dma_enable &&
       !usb_dma_range_valid(setup_dma_addr,
                            STM32H7_USB_SETUP_SLOTS * OS_USB_SETUP_PKT_BYTES)))
    {
      err = OS_INVALID_ARGUMENT;
      goto out;
    }

  if (usb_is_faulted(priv))
    {
      err = OS_IO_ERROR;
      goto out;
    }

  usb_reset_ep_xfer(&priv->out_ep[0]);

  USBx_BASE = (uintptr_t)priv->usb;
  outep0    = USBx_OUTEP(0u);
  doepctl0  = READ_REG(outep0->DOEPCTL);
  doepint0  = READ_REG(outep0->DOEPINT);
  doeptsiz0 = READ_REG(outep0->DOEPTSIZ);

  /* Never rewind DOEPTSIZ0 / DOEPDMA0 while a new SETUP is already pending
   * (even if HW cleared DOEPCTL0.EPENA == 0 upon receiving SETUP).
   */
  if ((doepint0 & (USB_OTG_DOEPINT_STPKTRX | USB_OTG_DOEPINT_STUP)) != 0u)
    {
      goto out;
    }

  /* On STM32H7 (GSNPSID > 3.00a), ST LL USB_EP0_OutStart() skips reloading
   * STUPCNT whenever EPENA == 1. In DMA mode keep an active SETUP window in
   * [sbase, sbase + 24) untouched while STUPCNT > 0 to avoid clobbering
   * back-to-back SETUP DMA writes; reprogram only when idle, exhausted, or
   * pointed outside the SETUP ring.
   */
  if (priv->hw_cfg->dma_enable)
    {
      uint32_t sbase    = (uint32_t)setup_dma_addr;
      uint32_t doepdma0 = READ_REG(outep0->DOEPDMA);
      uint32_t stupcnt  = (doeptsiz0 & USB_OTG_DOEPTSIZ_STUPCNT) >>
                          USB_OTG_DOEPTSIZ_STUPCNT_Pos;

      if ((doepctl0 & USB_OTG_DOEPCTL_EPENA) != 0u &&
          stupcnt > 0u &&
          doepdma0 >= sbase &&
          (doepdma0 - sbase) <
            (STM32H7_USB_SETUP_SLOTS * OS_USB_SETUP_PKT_BYTES))
        {
          goto out;
        }

      WRITE_REG(outep0->DOEPTSIZ, dwc2_ep0_setup_tsiz());
      WRITE_REG(outep0->DOEPDMA, sbase);
      dwc2_modify_epctl(&outep0->DOEPCTL, 0u,
                        USB_OTG_DOEPCTL_EPENA | USB_OTG_DOEPCTL_USBAEP);
    }
  else
    {
      WRITE_REG(outep0->DOEPTSIZ, dwc2_ep0_setup_tsiz());
    }

out:
  return usb_hw_res(err);
}

static bool usb_disable_in_ep_dwt(stm32h7_usb_device_port *priv,
                                  uint8_t epnum,
                                  uint32_t extra_ctl_bit);

static void stm32h7_usb_ep_abort(os_usb_udc_backend *hw, uint8_t ep_addr);

static void usb_clear_ep_intr_and_empmsk(const stm32h7_usb_device_port *priv,
                                         uint8_t epnum,
                                         bool is_in)
{
  uintptr_t USBx_BASE = (uintptr_t)priv->usb;

  if (is_in)
    {
      CLEAR_BIT(USBx_DEVICE->DIEPEMPMSK, UINT32_C(1) << epnum);
      CLEAR_IN_EP_INTR(epnum, STM32H7_USB_EPINT_CLEAR_ALL);
    }
  else
    {
      CLEAR_OUT_EP_INTR(epnum, STM32H7_USB_EPINT_CLEAR_ALL);
    }
}

static USB_OTG_EPTypeDef *usb_lookup_ep(stm32h7_usb_device_port *priv,
                                        uint8_t ep_addr,
                                        bool allow_ep0)
{
  uint8_t epnum = os_usb_ep_num(ep_addr);

  if (priv == NULL || priv->usb == NULL || priv->hw_cfg == NULL ||
      epnum >= priv->hw_cfg->dev_endpoints || (!allow_ep0 && epnum == 0u))
    {
      return NULL;
    }

  return os_usb_ep_is_in(ep_addr) ? &priv->in_ep[epnum]
                                  : &priv->out_ep[epnum];
}

static os_result stm32h7_usb_ep_open(os_usb_udc_backend *hw,
                                     uint8_t ep_addr,
                                     os_usb_ep_type type,
                                     uint16_t mps)
{
  static const uint16_t k_max_mps[2][3] =
  {
    { 1023u,  64u,   64u }, /* FS: ISOC, BULK, INTR */
    { 1024u, 512u, 1024u }  /* HS: ISOC, BULK, INTR */
  };
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  USB_OTG_EPTypeDef *ep = usb_lookup_ep(priv, ep_addr, false);
  uint8_t epnum = os_usb_ep_num(ep_addr);
  bool is_in = os_usb_ep_is_in(ep_addr);
  uint8_t ll_speed;
  bool is_hs;
  uint32_t fifo_words;
  os_status_code err;

  if (ep == NULL || mps == 0u)
    {
      err = OS_INVALID_ARGUMENT;
      goto done;
    }

  if (usb_is_faulted(priv))
    {
      err = OS_IO_ERROR;
      goto done;
    }

  if (type == OS_USB_EP_TYPE_CONTROL)
    {
      err = OS_UNSUPPORTED;
      goto done;
    }

  if ((uint32_t)type > (uint32_t)OS_USB_EP_TYPE_INTERRUPT)
    {
      err = OS_INVALID_ARGUMENT;
      goto done;
    }

  ll_speed = USB_GetDevSpeed(priv->usb);
  if (ll_speed != USBD_HS_SPEED && ll_speed != USBD_FS_SPEED)
    {
      err = OS_UNSUPPORTED;
      goto done;
    }

  is_hs = (priv->hw_cfg->speed == USBD_HS_SPEED) &&
          (ll_speed == USBD_HS_SPEED);
  if (mps > k_max_mps[is_hs ? 1u : 0u][(uint32_t)type - 1u])
    {
      err = OS_INVALID_ARGUMENT;
      goto done;
    }

  fifo_words = is_in
                 ? (((uint32_t)epnum < priv->hw_cfg->tx_fifo_count)
                      ? priv->hw_cfg->tx_fifo_words[epnum]
                      : 0u)
                 : priv->hw_cfg->rx_fifo_words;
  if ((((uint32_t)mps + 3u) / 4u) > fifo_words)
    {
      err = OS_CONFIG_CONFLICT;
      goto done;
    }

  ep->num         = epnum;
  ep->is_in       = is_in ? 1u : 0u;
  ep->is_stall    = 0u;
  ep->type        = (uint8_t)type;
  ep->maxpacket   = mps;
  ep->tx_fifo_num = is_in ? epnum : 0u;
  usb_reset_ep_xfer(ep);

  /* Clear any sticky hardware STALL and stale interrupts before activating */
  dwc2_modify_epctl(dwc2_epctl(priv->usb, epnum, is_in),
                    USB_OTG_DIEPCTL_STALL, 0u);
  usb_clear_ep_intr_and_empmsk(priv, epnum, is_in);
  err = (USB_ActivateEndpoint(priv->usb, ep) == HAL_OK) ? OS_OK : OS_IO_ERROR;

done:
  return usb_hw_res(err);
}

static void stm32h7_usb_ep_close(os_usb_udc_backend *hw, uint8_t ep_addr)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  USB_OTG_EPTypeDef *ep = usb_lookup_ep(priv, ep_addr, false);
  uint8_t epnum = os_usb_ep_num(ep_addr);
  bool is_in = os_usb_ep_is_in(ep_addr);

  if (ep == NULL)
    {
      return;
    }

  if (!usb_is_faulted(priv))
    {
      uintptr_t USBx_BASE = (uintptr_t)priv->usb;
      volatile uint32_t *ctl = dwc2_epctl(priv->usb, epnum, is_in);

      if (READ_BIT(*ctl, USB_OTG_DIEPCTL_EPENA) != 0u)
        {
          stm32h7_usb_ep_abort(hw, ep_addr);
        }

      if (!usb_is_faulted(priv))
        {
          uint32_t daint_bit = is_in ? (UINT32_C(1) << epnum)
                                     : (UINT32_C(1) << (16u + epnum));
          uint32_t clr = USB_OTG_DIEPCTL_USBAEP | USB_OTG_DIEPCTL_MPSIZ |
                         USB_OTG_DIEPCTL_EPTYP  | USB_OTG_DIEPCTL_STALL |
                         (is_in ? USB_OTG_DIEPCTL_TXFNUM : 0u);

          CLEAR_BIT(USBx_DEVICE->DAINTMSK, daint_bit);
          dwc2_modify_epctl(ctl, clr, 0u);
          usb_clear_ep_intr_and_empmsk(priv, epnum, is_in);
        }
    }
  ep->is_stall  = 0u;
  ep->maxpacket = 0u;
  usb_reset_ep_xfer(ep);
}

static os_result stm32h7_usb_ep_stall(os_usb_udc_backend *hw,
                                      uint8_t ep_addr,
                                      bool stall)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  USB_OTG_EPTypeDef *ep = usb_lookup_ep(priv, ep_addr, true);
  uint8_t epnum = os_usb_ep_num(ep_addr);
  bool is_in = os_usb_ep_is_in(ep_addr);
  os_status_code err;

  if (ep == NULL)
    {
      err = OS_INVALID_ARGUMENT;
    }
  else if (usb_is_faulted(priv))
    {
      err = OS_IO_ERROR;
    }
  else
    {
      uintptr_t USBx_BASE = (uintptr_t)priv->usb;
      volatile uint32_t *ctl = dwc2_epctl(priv->usb, epnum, is_in);
      uint32_t clr = 0u;
      uint32_t set = 0u;
      bool write_ctl = true;

      err = OS_OK;
      if (stall)
        {
          if (is_in && epnum != 0u &&
              READ_BIT(*ctl, USB_OTG_DIEPCTL_EPENA) != 0u)
            {
              CLEAR_BIT(USBx_DEVICE->DIEPEMPMSK, UINT32_C(1) << epnum);
              usb_reset_ep_xfer(ep);
              /* RM0433 s57.17.6: active non-EP0 IN EP must set EPDIS with STALL. */
              if (!usb_disable_in_ep_dwt(priv, epnum, USB_OTG_DIEPCTL_STALL) ||
                  !usb_flush_tx_fifo_dwt(priv, (uint32_t)epnum))
                {
                  goto fail_fault;
                }
              CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_XFRC);
              write_ctl = false;
            }
          else
            {
              set = USB_OTG_DIEPCTL_STALL;
            }
        }
      else
        {
          if (is_in && epnum != 0u &&
              READ_BIT(*ctl, USB_OTG_DIEPCTL_EPENA) == 0u &&
              READ_BIT(USBx_INEP(epnum)->DIEPINT, USB_OTG_DIEPINT_EPDISD) != 0u)
            {
              if (!usb_flush_tx_fifo_dwt(priv, (uint32_t)epnum))
                {
                  goto fail_fault;
                }
              CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_EPDISD);
            }
          clr = USB_OTG_DIEPCTL_STALL;
          if (epnum != 0u &&
              (ep->type == EP_TYPE_BULK || ep->type == EP_TYPE_INTR))
            {
              set = USB_OTG_DIEPCTL_SD0PID_SEVNFRM;
            }
        }
      ep->is_stall = stall ? 1u : 0u;
      if (write_ctl)
        {
          dwc2_modify_epctl(ctl, clr, set);
        }
    }

done:
  return usb_hw_res(err);

fail_fault:
  usb_isolate_hw_fault(priv);
  err = OS_IO_ERROR;
  goto done;
}

static bool stm32h7_usb_ep_is_stalled(os_usb_udc_backend *hw, uint8_t ep_addr)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  USB_OTG_EPTypeDef *ep = usb_lookup_ep(priv, ep_addr, true);

  if (ep == NULL)
    {
      return false;
    }

  if (usb_is_started(priv) && !usb_is_faulted(priv))
    {
      return READ_BIT(*dwc2_epctl(priv->usb, os_usb_ep_num(ep_addr),
                                  os_usb_ep_is_in(ep_addr)),
                      USB_OTG_DIEPCTL_STALL) != 0u;
    }

  return ep->is_stall != 0u;
}

#define USB_SUBMIT_IN_FLAG  UINT32_C(0x100)
#define USB_SUBMIT_DMA_FLAG UINT32_C(0x200)

static os_result usb_ep_submit(os_usb_udc_backend *hw,
                               uint32_t ep_flags,
                               uintptr_t buf_or_dma,
                               uint32_t len)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  uint8_t ep_addr = (uint8_t)(ep_flags & UINT32_C(0xFF));
  bool is_in      = (ep_flags & USB_SUBMIT_IN_FLAG) != 0u;
  bool use_dma    = (ep_flags & USB_SUBMIT_DMA_FLAG) != 0u;
  uint8_t epnum   = os_usb_ep_num(ep_addr);
  USB_OTG_EPTypeDef *ep = usb_lookup_ep(priv, ep_addr, true);
  uintptr_t USBx_BASE;
  uint32_t pktcnt;
  os_status_code err = OS_OK;
  HAL_StatusTypeDef st;

  if (ep == NULL ||
      priv->hw_cfg->dma_enable != use_dma ||
      os_usb_ep_is_in(ep_addr) != is_in ||
      (len > 0u && buf_or_dma == 0u))
    {
      err = OS_INVALID_ARGUMENT;
      goto done;
    }

  if (usb_is_faulted(priv))
    {
      err = OS_IO_ERROR;
      goto done;
    }

  if (!usb_is_started(priv) || ep->maxpacket == 0u)
    {
      err = OS_DISCONNECTED;
      goto done;
    }

  USBx_BASE = (uintptr_t)priv->usb;
  if (epnum >= 1u &&
      READ_BIT(*dwc2_epctl(priv->usb, epnum, is_in), USB_OTG_DIEPCTL_EPENA) != 0u)
    {
      err = OS_BUSY;
      goto done;
    }

  pktcnt = dwc2_xfer_pktcnt(epnum, ep->type, len, ep->maxpacket, !is_in);
  if (pktcnt == 0u)
    {
      err = OS_INVALID_ARGUMENT;
      goto done;
    }

  if (use_dma)
    {
      size_t dma_span = (!is_in && epnum == 0u) ? (size_t)ep->maxpacket
                                                : (size_t)len;

      if ((!is_in && ((len == 0u && ep->maxpacket > STM32H7_USB_ZLP_RX_DUMMY_BYTES) ||
                      (epnum != 0u && len > 0u && (len % ep->maxpacket) != 0u))) ||
          (len > 0u && !usb_dma_range_valid(buf_or_dma, dma_span)))
        {
          err = OS_INVALID_ARGUMENT;
          goto done;
        }
    }
  else if (is_in && ep->type == EP_TYPE_ISOC &&
           ((uint32_t)epnum >= priv->hw_cfg->tx_fifo_count ||
            len > ((uint32_t)priv->hw_cfg->tx_fifo_words[epnum] * 4u)))
    {
      err = OS_INVALID_ARGUMENT;
      goto done;
    }

  /* Pending EP0 SETUP supersedes Status/Data OUT (DMA & Slave); do not clobber EP0 OUT. */
  if (epnum == 0u && !is_in &&
      READ_BIT(USBx_OUTEP(0u)->DOEPINT,
               USB_OTG_DOEPINT_STUP | USB_OTG_DOEPINT_STPKTRX) != 0u)
    {
      goto done;
    }

  if (use_dma)
    {
      uintptr_t dma_addr = (len == 0u)
                             ? (is_in ? priv->zlp_tx_dma : priv->zlp_rx_dma)
                             : buf_or_dma;
      if (dma_addr == 0u)
        {
          err = OS_UNAVAILABLE;
          goto done;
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

  /* Keep STUPCNT > 0 before USB_EPStartXfer() sets EPENA on EP0 OUT so a
   * preemptive SETUP during DATA_OUT/STATUS_OUT is never dropped (DMA & Slave).
   */
  if (epnum == 0u && !is_in)
    {
      SET_BIT(USBx_OUTEP(0u)->DOEPTSIZ,
              STM32H7_USB_SETUP_SLOTS << USB_OTG_DOEPTSIZ_STUPCNT_Pos);
    }

  ep->xfer_len   = len;
  ep->xfer_count = 0u;
  if (!is_in)
    {
      ep->xfer_size = (len == 0u) ? ep->maxpacket : len;
    }
  else if (epnum != 0u && ep->type == EP_TYPE_ISOC)
    {
      USB_OTG_INEndpointTypeDef *inep = USBx_INEP(epnum);

      if (!use_dma)
        {
          /* Direct Slave ISOC IN arming avoids ST LL USB_EPStartXfer()'s
           * post-EPENA bare RMW on DIEPCTL parity bits (ll_usb.c:818-837).
           */
          uint32_t parity = ((READ_REG(USBx_DEVICE->DSTS) &
                              (UINT32_C(1) << USB_OTG_DSTS_FNSOF_Pos)) == 0u)
                              ? USB_OTG_DIEPCTL_SODDFRM
                              : USB_OTG_DIEPCTL_SD0PID_SEVNFRM;

          WRITE_REG(inep->DIEPTSIZ,
                    (pktcnt << USB_OTG_DIEPTSIZ_MULCNT_Pos) |
                    (pktcnt << USB_OTG_DIEPTSIZ_PKTCNT_Pos) | len);
          dwc2_modify_epctl(&inep->DIEPCTL, 0u,
                            USB_OTG_DIEPCTL_CNAK | USB_OTG_DIEPCTL_EPENA | parity);
          if (len > 0u)
            {
              (void)USB_WritePacket(priv->usb, ep->xfer_buff, epnum,
                                    (uint16_t)len, 0u);
              ep->xfer_count = len;
            }
          goto done;
        }
      if (len == 0u)
        {
          /* ST LL USB_EPStartXfer() leaves DIEPTSIZ.MULCNT untouched on ZLP */
          MODIFY_REG(inep->DIEPTSIZ, USB_OTG_DIEPTSIZ_MULCNT,
                     UINT32_C(1) << USB_OTG_DIEPTSIZ_MULCNT_Pos);
        }
    }

  st = USB_EPStartXfer(priv->usb, ep, use_dma ? 1u : 0u);
  if (!is_in)
    {
      /* Restore caller max_len (ST LL overwrites ep->xfer_len = 64 on EP0) */
      ep->xfer_len = len;
    }

  if (st != HAL_OK)
    {
      err = OS_IO_ERROR;
    }

done:
  return usb_hw_res(err);
}

static os_result stm32h7_usb_ep_tx_irq(os_usb_udc_backend *hw,
                                       uint8_t ep_in,
                                       const uint8_t *buf,
                                       uint32_t len)
{
  return usb_ep_submit(hw, (uint32_t)ep_in | USB_SUBMIT_IN_FLAG,
                       (uintptr_t)buf, len);
}

static os_result stm32h7_usb_ep_rx_irq(os_usb_udc_backend *hw,
                                       uint8_t ep_out,
                                       uint8_t *buf,
                                       uint32_t max_len)
{
  return usb_ep_submit(hw, (uint32_t)ep_out, (uintptr_t)buf, max_len);
}

static os_result stm32h7_usb_ep_tx_dma(os_usb_udc_backend *hw,
                                       uint8_t ep_in,
                                       uintptr_t safe_dma_addr,
                                       uint32_t len)
{
  return usb_ep_submit(hw,
                       (uint32_t)ep_in | USB_SUBMIT_IN_FLAG | USB_SUBMIT_DMA_FLAG,
                       safe_dma_addr, len);
}

static os_result stm32h7_usb_ep_rx_dma(os_usb_udc_backend *hw,
                                       uint8_t ep_out,
                                       uintptr_t safe_dma_addr,
                                       uint32_t max_len)
{
  return usb_ep_submit(hw, (uint32_t)ep_out | USB_SUBMIT_DMA_FLAG,
                       safe_dma_addr, max_len);
}

static inline bool usb_in_nak_done(const USB_OTG_INEndpointTypeDef *inep)
{
  uint32_t ctl = READ_REG(inep->DIEPCTL);

  return (ctl & USB_OTG_DIEPCTL_NAKSTS) != 0u ||
         (ctl & USB_OTG_DIEPCTL_EPENA) == 0u ||
         READ_BIT(inep->DIEPINT, USB_OTG_DIEPINT_INEPNE) != 0u;
}

static bool usb_set_in_nak_and_wait_dwt(stm32h7_usb_device_port *priv,
                                        uint8_t epnum)
{
  uintptr_t USBx_BASE = (uintptr_t)priv->usb;
  USB_OTG_INEndpointTypeDef *inep = USBx_INEP(epnum);
  stm32h7_dwt_wait_t wait;

  /* DWC2 (RM0433 s57.17.6): writing SNAK when NAKSTS is already 1 or when
   * EPENA == 0 does not assert DIEPINT.INEPNE. Fast-path when already NAK.
   */
  if (READ_BIT(inep->DIEPCTL, USB_OTG_DIEPCTL_NAKSTS) == 0u)
    {
      bool expired = false;

      CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_INEPNE);
      dwc2_modify_epctl(&inep->DIEPCTL, 0u, USB_OTG_DIEPCTL_SNAK);
      stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(), 2000u, 8192u);
      while (!usb_in_nak_done(inep))
        {
          if (expired)
            {
              return false;
            }
          expired = stm32h7_dwt_wait_expired(&wait);
          __NOP();
        }
    }

  CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_INEPNE);
  return true;
}

static bool usb_disable_in_ep_dwt(stm32h7_usb_device_port *priv,
                                  uint8_t epnum,
                                  uint32_t extra_ctl_bit)
{
  uintptr_t USBx_BASE = (uintptr_t)priv->usb;
  USB_OTG_INEndpointTypeDef *inep = USBx_INEP(epnum);

  CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_EPDISD);
  dwc2_modify_epctl(&inep->DIEPCTL, 0u, USB_OTG_DIEPCTL_EPDIS | extra_ctl_bit);
  if (!usb_poll_reg_dwt(priv, &inep->DIEPCTL, USB_OTG_DIEPCTL_EPENA,
                        USB_POLL_CLR_2MS))
    {
      return false;
    }

  CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_EPDISD);
  return true;
}

static bool usb_abort_out_ep_nonzero(stm32h7_usb_device_port *priv,
                                     uint8_t epnum)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  uintptr_t USBx_BASE = (uintptr_t)usb;
  USB_OTG_OUTEndpointTypeDef *outep = USBx_OUTEP(epnum);

  if (READ_BIT(outep->DOEPCTL, USB_OTG_DOEPCTL_EPENA) == 0u)
    {
      return true;
    }

  SET_BIT(USBx_DEVICE->DCTL, USB_OTG_DCTL_SGONAK);
  if (!usb_poll_reg_dwt(priv, &usb->GINTSTS,
                        USB_OTG_GINTSTS_BOUTNAKEFF,
                        USB_POLL_SET_DRAIN_2MS))
    {
      dwc2_modify_epctl(&outep->DOEPCTL, 0u, USB_OTG_DOEPCTL_SNAK);
      return false;
    }

  if (READ_BIT(outep->DOEPCTL, USB_OTG_DOEPCTL_EPENA) != 0u)
    {
      CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_EPDISD);
      dwc2_modify_epctl(&outep->DOEPCTL, 0u,
                        USB_OTG_DOEPCTL_EPDIS | USB_OTG_DOEPCTL_SNAK);
      if (!usb_poll_reg_dwt(priv, &outep->DOEPCTL,
                            USB_OTG_DOEPCTL_EPENA,
                            USB_POLL_CLR_DRAIN_2MS))
        {
          return false;
        }
      CLEAR_OUT_EP_INTR(epnum, USB_OTG_DOEPINT_EPDISD);
    }
  else
    {
      dwc2_modify_epctl(&outep->DOEPCTL, 0u, USB_OTG_DOEPCTL_SNAK);
    }

  SET_BIT(USBx_DEVICE->DCTL, USB_OTG_DCTL_CGONAK);
  return true;
}

static bool usb_quiesce_in_ep_dwt(stm32h7_usb_device_port *priv,
                                  uint8_t epnum,
                                  bool clear_stall)
{
  uintptr_t USBx_BASE = (uintptr_t)priv->usb;
  USB_OTG_INEndpointTypeDef *inep = USBx_INEP(epnum);

  if (clear_stall)
    {
      dwc2_modify_epctl(&inep->DIEPCTL, USB_OTG_DIEPCTL_STALL, 0u);
    }

  if (READ_BIT(inep->DIEPCTL, USB_OTG_DIEPCTL_EPENA) != 0u)
    {
      if (!usb_set_in_nak_and_wait_dwt(priv, epnum))
        {
          return false;
        }
      if (epnum != 0u &&
          READ_BIT(inep->DIEPCTL, USB_OTG_DIEPCTL_EPENA) != 0u)
        {
          return usb_disable_in_ep_dwt(priv, epnum, USB_OTG_DIEPCTL_SNAK);
        }
    }
  else if (epnum == 0u)
    {
      dwc2_modify_epctl(&inep->DIEPCTL, 0u, USB_OTG_DIEPCTL_SNAK);
      CLEAR_IN_EP_INTR(0u, USB_OTG_DIEPINT_INEPNE);
    }

  return true;
}

static void stm32h7_usb_ep_abort(os_usb_udc_backend *hw, uint8_t ep_addr)
{
  stm32h7_usb_device_port *priv = port_from_hw(hw);
  USB_OTG_EPTypeDef *ep = usb_lookup_ep(priv, ep_addr, true);
  uint8_t epnum = os_usb_ep_num(ep_addr);
  bool is_in = os_usb_ep_is_in(ep_addr);
  uintptr_t USBx_BASE;

  if (ep == NULL)
    {
      return;
    }

  USBx_BASE = (uintptr_t)priv->usb;
  usb_reset_ep_xfer(ep);

  if (usb_is_faulted(priv))
    {
      return;
    }

  {
    bool ok = true;

    if (is_in)
      {
        CLEAR_BIT(USBx_DEVICE->DIEPEMPMSK, UINT32_C(1) << epnum);
        ok = usb_quiesce_in_ep_dwt(priv, epnum, false) &&
             usb_flush_tx_fifo_dwt(priv, (uint32_t)epnum);
        if (ok)
          {
            CLEAR_IN_EP_INTR(epnum,
                             USB_OTG_DIEPINT_XFRC | USB_OTG_DIEPINT_EPDISD);
          }
      }
    else
      {
        if (epnum == 0u)
          {
            dwc2_modify_epctl(&USBx_OUTEP(0u)->DOEPCTL, 0u,
                              USB_OTG_DOEPCTL_SNAK);
          }
        else
          {
            ok = usb_abort_out_ep_nonzero(priv, epnum);
          }
        if (ok)
          {
            CLEAR_OUT_EP_INTR(epnum,
                              USB_OTG_DOEPINT_XFRC | USB_OTG_DOEPINT_EPDISD);
          }
      }

    if (!ok)
      {
        usb_isolate_hw_fault(priv);
      }
  }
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

static void usb_handle_ahberr(stm32h7_usb_device_port *priv)
{
  __atomic_fetch_add(&priv->ahberr_count, 1u, __ATOMIC_RELAXED);
  usb_isolate_hw_fault(priv);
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
              if (ep->xfer_size != 0u)
                {
                  ep->xfer_count = (UINT32_MAX - ep->xfer_count < bcnt)
                                     ? UINT32_MAX
                                     : (ep->xfer_count + bcnt);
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
      CLEAR_BIT(USBx_DEVICE->DIEPEMPMSK, UINT32_C(1) << epnum);
    }
}

static void handle_oep_xfrc(stm32h7_usb_device_port *priv,
                            os_usb_dev_port *owner,
                            uint32_t epnum,
                            bool use_dma)
{
  uintptr_t USBx_BASE = (uintptr_t)priv->usb;
  USB_OTG_OUTEndpointTypeDef *outep = USBx_OUTEP(epnum);
  uint32_t raw_doepint = READ_REG(outep->DOEPINT);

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
        uint32_t rem = READ_REG(outep->DOEPTSIZ) & USB_OTG_DOEPTSIZ_XFRSIZ;
        xferred = (ep->xfer_size >= rem) ? (ep->xfer_size - rem) : 0u;
        ep->xfer_count = xferred;
      }
    else
      {
        xferred = ep->xfer_count;
      }

    usb_reset_ep_xfer(ep);
    os_usb_udc_on_ep_out_done(owner, os_usb_ep_addr_out((uint8_t)epnum), xferred);
  }
}

static void handle_oep_setup(stm32h7_usb_device_port *priv,
                             os_usb_dev_port *owner,
                             uint32_t epnum,
                             bool use_dma)
{
  uintptr_t USBx_BASE = (uintptr_t)priv->usb;
  USB_OTG_OUTEndpointTypeDef *outep = USBx_OUTEP(epnum);
  uint32_t doepdma = use_dma ? READ_REG(USBx_OUTEP(0u)->DOEPDMA) : 0u;
  uint32_t raw_doepint = READ_REG(outep->DOEPINT);

  CLEAR_OUT_EP_INTR(epnum,
                    USB_OTG_DOEPINT_STUP |
                      (raw_doepint & USB_OTG_DOEPINT_STPKTRX));

  if (epnum == 0u)
    {
      priv->in_ep[0].is_stall  = 0u;
      priv->out_ep[0].is_stall = 0u;
    }

  if (use_dma)
    {
      uintptr_t setup_bus_addr =
          (doepdma >= OS_USB_SETUP_PKT_BYTES)
            ? (uintptr_t)(doepdma - OS_USB_SETUP_PKT_BYTES)
            : (uintptr_t)0u;
      os_usb_udc_on_setup_dma(owner, setup_bus_addr);
    }
  else
    {
      os_usb_udc_on_setup(owner, priv->slave_setup);
    }
}

static bool handle_oepint_irq(stm32h7_usb_device_port *priv,
                              os_usb_dev_port *owner)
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
              usb_handle_ahberr(priv);
              return true;
            }
          if ((epint & USB_OTG_DOEPINT_XFRC) != 0u)
            {
              handle_oep_xfrc(priv, owner, epnum, use_dma);
              if (usb_is_faulted(priv))
                {
                  return true;
                }
            }
          if ((epint & USB_OTG_DOEPINT_STUP) != 0u)
            {
              handle_oep_setup(priv, owner, epnum, use_dma);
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

static bool handle_iepint_irq(stm32h7_usb_device_port *priv,
                              os_usb_dev_port *owner)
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
              usb_handle_ahberr(priv);
              return true;
            }
          if ((epint & USB_OTG_DIEPINT_XFRC) != 0u)
            {
              uint32_t xferred;
              CLEAR_BIT(USBx_DEVICE->DIEPEMPMSK, UINT32_C(1) << epnum);
              CLEAR_IN_EP_INTR(epnum, USB_OTG_DIEPINT_XFRC);
              xferred = use_dma ? priv->in_ep[epnum].xfer_len
                                : priv->in_ep[epnum].xfer_count;
              usb_reset_ep_xfer(&priv->in_ep[epnum]);
              os_usb_udc_on_ep_in_done(owner,
                                       os_usb_ep_addr_in((uint8_t)epnum),
                                       xferred);
              if (usb_is_faulted(priv))
                {
                  return true;
                }
            }
          if ((epint & USB_OTG_DIEPINT_EPDISD) != 0u)
            {
              if (READ_BIT(USBx_INEP(epnum)->DIEPCTL, USB_OTG_DIEPCTL_EPENA) == 0u)
                {
                  CLEAR_BIT(USBx_DEVICE->DIEPEMPMSK, UINT32_C(1) << epnum);
                  epint &= ~USB_OTG_DIEPINT_TXFE;
                  if (!usb_flush_tx_fifo_dwt(priv, epnum))
                    {
                      usb_isolate_hw_fault(priv);
                      return true;
                    }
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
  /* RM0433 s57.17.6: mask non-EP0 IRQs and quiesce active IN EPs BEFORE flush. */
  WRITE_REG(USBx_DEVICE->DAINTMSK, STM32H7_USB_DAINT_EP0_BOTH);
  WRITE_REG(USBx_DEVICE->DIEPEMPMSK, 0u);

  for (i = 0u; i < priv->hw_cfg->dev_endpoints; i++)
    {
      dwc2_modify_epctl(&USBx_OUTEP(i)->DOEPCTL,
                        USB_OTG_DOEPCTL_STALL, USB_OTG_DOEPCTL_SNAK);
      priv->in_ep[i].is_stall  = 0u;
      priv->out_ep[i].is_stall = 0u;
      usb_reset_ep_xfer(&priv->in_ep[i]);
      usb_reset_ep_xfer(&priv->out_ep[i]);
      if (!usb_quiesce_in_ep_dwt(priv, (uint8_t)i, true))
        {
          goto fail_fault;
        }
    }

  if (!usb_flush_fifos_dwt(priv, true))
    {
      goto fail_fault;
    }

  usb_clear_all_ep_intrs(priv, priv->hw_cfg->dev_endpoints);

  WRITE_REG(USBx_DEVICE->DOEPMSK,
            USB_OTG_DOEPMSK_STUPM | USB_OTG_DOEPMSK_XFRCM |
            USB_OTG_DOEPMSK_EPDM  | USB_OTG_DOEPMSK_OTEPSPRM |
            (priv->hw_cfg->dma_enable ? USB_OTG_DOEPMSK_AHBERRM : 0u));
  WRITE_REG(USBx_DEVICE->DIEPMSK,
            USB_OTG_DIEPMSK_TOM | USB_OTG_DIEPMSK_XFRCM | USB_OTG_DIEPMSK_EPDM |
            (priv->hw_cfg->dma_enable ? USB_OTG_DIEPINT_AHBERR : 0u));

  (void)USB_SetDevAddress(usb, 0u);
  WRITE_REG(USBx_OUTEP(0u)->DOEPTSIZ,
            priv->hw_cfg->dma_enable ? 0u : dwc2_ep0_setup_tsiz());

  USB_ClearInterrupts(usb, USB_OTG_GINTSTS_USBRST |
                           USB_OTG_GINTSTS_USBSUSP |
                           USB_OTG_GINTSTS_WKUINT);
  return false;

fail_fault:
  usb_isolate_hw_fault(priv);
  return true;
}

static void handle_enumdne_irq(stm32h7_usb_device_port *priv,
                               os_usb_dev_port *owner)
{
  USB_OTG_GlobalTypeDef *usb = priv->usb;
  uintptr_t USBx_BASE = (uintptr_t)usb;
  uint8_t ll_speed;

  dwc2_modify_epctl(&USBx_INEP(0u)->DIEPCTL, USB_OTG_DIEPCTL_MPSIZ, 0u);
  SET_BIT(USBx_DEVICE->DCTL, USB_OTG_DCTL_CGINAK);
  ll_speed = USB_GetDevSpeed(usb);
  (void)USB_SetTurnaroundTime(usb, priv->hclk_hz, ll_speed);
  USB_ClearInterrupts(usb, USB_OTG_GINTSTS_ENUMDNE);
  os_usb_udc_on_reset(owner, map_ll_speed(ll_speed));
}

static void on_usb_irq(os_irq_listener *listener)
{
  stm32h7_usb_device_port *priv;
  os_usb_dev_port *owner;
  USB_OTG_GlobalTypeDef *usb;
  uintptr_t USBx_BASE;
  uint32_t gintsts;

  if (listener == NULL)
    {
      return;
    }

  priv  = OS_CONTAINER_OF(listener, stm32h7_usb_device_port, irq_listener);
  owner = usb_owner(priv);
  if (!usb_is_started(priv) || priv->usb == NULL || owner == NULL)
    {
      return;
    }

  if (usb_is_faulted(priv))
    {
      goto out_check_fault;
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
  if ((gintsts & USB_OTG_GINTSTS_USBRST) != 0u)
    {
      if (handle_usbrst_irq(priv))
        {
          goto out_check_fault;
        }
      /* Discard stale pre-reset endpoint/FIFO/power bits; keep ENUMDNE/OTGINT. */
      gintsts &= (USB_OTG_GINTSTS_ENUMDNE | USB_OTG_GINTSTS_OTGINT);
    }
  if (!priv->hw_cfg->dma_enable && (gintsts & USB_OTG_GINTSTS_RXFLVL) != 0u)
    {
      handle_rxflvl_irq(priv);
    }
  if ((gintsts & USB_OTG_GINTSTS_IEPINT) != 0u && handle_iepint_irq(priv, owner))
    {
      goto out_check_fault;
    }
  if ((gintsts & USB_OTG_GINTSTS_OEPINT) != 0u && handle_oepint_irq(priv, owner))
    {
      goto out_check_fault;
    }
  if ((gintsts & USB_OTG_GINTSTS_WKUINT) != 0u)
    {
      (void)USB_DeActivateRemoteWakeup(usb);
      USB_ClearInterrupts(usb, USB_OTG_GINTSTS_WKUINT);
      os_usb_udc_on_resume(owner);
      if (usb_is_faulted(priv))
        {
          goto out_check_fault;
        }
    }
  if ((gintsts & USB_OTG_GINTSTS_USBSUSP) != 0u)
    {
      bool susp = (READ_BIT(USBx_DEVICE->DSTS, USB_OTG_DSTS_SUSPSTS) != 0u);
      USB_ClearInterrupts(usb, USB_OTG_GINTSTS_USBSUSP);
      if (susp)
        {
          os_usb_udc_on_suspend(owner);
          if (usb_is_faulted(priv))
            {
              goto out_check_fault;
            }
        }
    }
  if ((gintsts & USB_OTG_GINTSTS_ENUMDNE) != 0u)
    {
      handle_enumdne_irq(priv, owner);
      if (usb_is_faulted(priv))
        {
          goto out_check_fault;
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
          os_usb_udc_on_disconnect(owner);
          if (usb_is_faulted(priv))
            {
              __atomic_store_n(&priv->fault_notified, true, __ATOMIC_RELEASE);
            }
        }
    }

out_check_fault:
  usb_notify_fault_disconnect_once(priv);
}

/* =========================================================================
 * Typed Driver Probe (Park Soft-Disconnected Until os_usb_dev_connect())
 * ========================================================================= */

static os_status_code validate_hw_config(
    const struct stm32h7_usb_device_driver_config *cfg)
{
  uint32_t total_words;
  uint32_t max_words;
  uint32_t i;

  if (!IS_PCD_ALL_INSTANCE(cfg->instance))
    {
      return OS_INVALID_ARGUMENT;
    }

  if ((cfg->phy_itface != USB_OTG_EMBEDDED_PHY &&
       cfg->phy_itface != USB_OTG_ULPI_PHY) ||
      (cfg->speed != USBD_FS_SPEED && cfg->speed != USBD_HS_SPEED))
    {
      return OS_INVALID_ARGUMENT;
    }

  if (cfg->phy_itface == USB_OTG_EMBEDDED_PHY && cfg->speed == USBD_HS_SPEED)
    {
      return OS_CONFIG_CONFLICT;
    }

#ifdef USB_OTG_FS
  if (cfg->instance == USB_OTG_FS && cfg->phy_itface == USB_OTG_ULPI_PHY)
    {
      return OS_CONFIG_CONFLICT;
    }
#endif

#ifndef CONFIG_OS_DMA
  if (cfg->dma_enable)
    {
      return OS_CONFIG_CONFLICT;
    }
#endif

  if (cfg->dev_endpoints < 2u || cfg->dev_endpoints > STM32H7_USB_MAX_EPS ||
      cfg->tx_fifo_words == NULL || cfg->tx_fifo_count == 0u ||
      cfg->tx_fifo_count > cfg->dev_endpoints ||
      cfg->rx_fifo_words < STM32H7_USB_MIN_RX_FIFO)
    {
      return OS_INVALID_ARGUMENT;
    }

  total_words = cfg->rx_fifo_words;
  for (i = 0u; i < cfg->tx_fifo_count; i++)
    {
      if (cfg->tx_fifo_words[i] < STM32H7_USB_MIN_TX_FIFO)
        {
          return OS_CONFIG_CONFLICT;
        }
      total_words += cfg->tx_fifo_words[i];
    }

  max_words = cfg->dma_enable
                ? (STM32H7_USB_FIFO_WORDS_MAX - STM32H7_USB_DMA_RESERVE)
                : STM32H7_USB_FIFO_WORDS_MAX;
  if (total_words > max_words)
    {
      return OS_CONFIG_CONFLICT;
    }

  return OS_OK;
}

static os_status_code validate_family_config(
    const os_device_desc *dev,
    const struct stm32h7_usb_device_driver_config *cfg,
    IRQn_Type *out_irqn)
{
  const os_usb_dev_family_config_t *fam_cfg =
      (const os_usb_dev_family_config_t *)(uintptr_t)dev->family_config;
  IRQn_Type expected_irqn;

  if (dev->family != OS_FAMILY_USB_DEV || fam_cfg == NULL)
    {
      return OS_CONFIG_CONFLICT;
    }

  {
    os_transport_mode expected_mode =
        cfg->dma_enable ? OS_TRANSPORT_DMA : OS_TRANSPORT_IRQ;

    if (fam_cfg->dma.tx_mode != expected_mode ||
        fam_cfg->dma.rx_mode != expected_mode)
      {
        return OS_CONFIG_CONFLICT;
      }
  }

  if (fam_cfg->hs_capable != (cfg->speed == USBD_HS_SPEED) ||
      fam_cfg->max_endpoints < 2u ||
      fam_cfg->max_endpoints > cfg->dev_endpoints)
    {
      return OS_CONFIG_CONFLICT;
    }

  if (stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 1u ||
      !stm32h7_periph_expected_irqn((uintptr_t)cfg->instance,
                                    &expected_irqn, NULL) ||
      !stm32h7_probe_check_irq(dev, 0u, expected_irqn))
    {
      return OS_CONFIG_CONFLICT;
    }

  *out_irqn = expected_irqn;
  return OS_OK;
}

static os_result stm32h7_usb_device_probe(
    const os_device_desc *dev,
    const struct stm32h7_usb_device_driver_config *cfg)
{
  stm32h7_usb_device_port *priv;
  IRQn_Type expected_irqn;
  os_status_code err;
  os_result res;

  if (dev == NULL || cfg == NULL)
    {
      err = OS_INVALID_ARGUMENT;
      goto fail_err;
    }

  if (dev->drv_priv == 0u)
    {
      err = OS_UNAVAILABLE;
      goto fail_err;
    }

  err = validate_hw_config(cfg);
  if (err == OS_OK)
    {
      err = validate_family_config(dev, cfg, &expected_irqn);
    }
  if (err != OS_OK)
    {
      goto fail_err;
    }

  if (cfg->phy_itface == USB_OTG_EMBEDDED_PHY)
    {
      uint64_t usb_hz = 0u;

      err = os_device_clock_rate_hz(dev, 0u, &usb_hz).code;
      if (err != OS_OK)
        {
          goto fail_err;
        }
      if (usb_hz < STM32H7_USB_CLK_MIN_HZ || usb_hz > STM32H7_USB_CLK_MAX_HZ)
        {
          err = OS_CONFIG_CONFLICT;
          goto fail_err;
        }
    }

  priv = (stm32h7_usb_device_port *)dev->drv_priv;
  memset(priv, 0, sizeof(*priv));
  priv->hw.ops                    = cfg->dma_enable ? &g_stm32h7_usb_ops_dma
                                                    : &g_stm32h7_usb_ops_irq;
  priv->hw.min_setup_slots        = STM32H7_USB_SETUP_SLOTS;
  priv->hw.set_address_pre_status = true;
  priv->irq_listener.on_irq       = on_usb_irq;
  priv->dev                       = dev;
  priv->hw_cfg                    = cfg;
  priv->usb                       = cfg->instance;
  priv->irqn                      = expected_irqn;
  reset_ep_state(priv);

  res = os_usb_dev_register_device(dev, &priv->hw);
  if (res.code != OS_OK || usb_owner(priv) == NULL)
    {
      memset(priv, 0, sizeof(*priv));
      return (res.code != OS_OK) ? res : usb_hw_res(OS_UNAVAILABLE);
    }

  usb_select_crs_sync(cfg);
  return OS_RESULT_OK;

fail_err:
  return usb_hw_res(err);
}

static uintptr_t stm32h7_usb_device_exclusive_mmio(
    const struct stm32h7_usb_device_driver_config *cfg)
{
  return (uintptr_t)cfg->instance;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_usb_device_driver,
                       struct stm32h7_usb_device_driver_config,
                       stm32h7_usb_device_priv_storage,
                       stm32h7_usb_device_probe,
                       0u,
                       1u,
                       stm32h7_usb_device_exclusive_mmio);
