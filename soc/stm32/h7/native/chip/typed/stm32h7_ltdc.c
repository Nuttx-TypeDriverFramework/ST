/* STM32H7 Typed LTDC Display Controller Driver (OS_FAMILY_DISPLAY = 17u)
 *
 * Silicon & Architecture Contract (designs/display-ltdc.md):
 *  - Control plane uses HAL_LTDC_Init() for timing/polarity/BCCR, followed by
 *    direct 10-register Layer 1 CMSIS-LL setup (WHPCR, WVPCR, PFCR, CACR=0xFF,
 *    DCCR=0, BFCR=CA, CFBAR, CFBLR=(stride<<16)|(active_bytes+7), CFBLNR, CR).
 *    Avoids HAL_LTDC_ConfigLayer* stride/IMR mismatches and eliminates any
 *    LTDC_LayerCfgTypeDef shadow copy.
 *  - XRGB8888 (and all Phase 1 opaque single-layer formats) force BF1 = CA and
 *    CACR = 0xFF so undefined alpha bytes never blend transparent.
 *  - Data plane submit_scanout() writes LxCFBAR + LTDC->SRCR = LTDC_SRCR_VBR
 *    ONLY (NEVER IMR during active scanout, NEVER HAL_LTDC_SetAddress/IRQ).
 *  - Elevates GPV->AXI_INI6_READ_QOS = 0x0Fu (LTDC AXI initiator #6 on RM0433 /
 *    RM0468) and enables SYSCFG I/O compensation for 28-pin VeryHigh RGB lines.
 *  - Supports Gate 1 single-firmware multi-panel derived boards via safe runtime
 *    PLL3R divider reprogramming when DTB pll3r_div differs from boot default.
 *  - Zero static g_*[MAX_N] pools (OS_DRIVER_WITH_PRIV); zero large stack temps.
 */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/display.h>
#include <nuttx/typed/backend/sync.h>
#include <nuttx/typed/display.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/surface.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_ltdc.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_rcc.h>

#define STM32H7_LTDC_FB_ALIGN_BYTES   UINT16_C(64)
#define STM32H7_LTDC_MAX_HSW          UINT32_C(4096)
#define STM32H7_LTDC_MAX_VSH          UINT32_C(2048)
#define STM32H7_LTDC_MAX_H_ACCUM      UINT32_C(4095)
#define STM32H7_LTDC_MAX_V_ACCUM      UINT32_C(2047)
#define STM32H7_LTDC_MAX_CFBP         UINT32_C(8191)
#define STM32H7_LTDC_MAX_CFBLL        UINT32_C(8191)
#define STM32H7_LTDC_MAX_CFBLNR       UINT32_C(2047)
#define STM32H7_LTDC_MAX_PLL3R        UINT32_C(128)
#define STM32H7_LTDC_AXI_QOS_MAX      UINT32_C(0x0F)
#define STM32H7_LTDC_PLL3_SPIN_LIMIT  UINT32_C(1000000)
#define STM32H7_LTDC_AXI_DRAIN_US     UINT32_C(100)

#define LTDC_ICR_ALL \
  (LTDC_ICR_CLIF | LTDC_ICR_CFUIF | LTDC_ICR_CTERRIF | LTDC_ICR_CRRIF)
#define LTDC_RES(c) ((os_result){ (c), OS_DOMAIN_DISPLAY, 0u, 0u })

typedef struct stm32h7_ltdc_state
{
  os_display_backend                       backend;
  os_irq_listener                          irq_listener;
  os_irq_listener                          er_irq_listener;
  const os_device_desc                    *dev;
  const struct stm32h7_ltdc_driver_config *cfg;
  LTDC_HandleTypeDef                       hltdc;
  sem_t                                    stop_reload_sem;
  spinlock_t                               lock;
  volatile bool                            stopping;
  volatile bool                            stop_reload_done;
  volatile bool                            fu_throttled;
  bool                                     probed;
  bool                                     clock_enabled;
  bool                                     scanning;
  bool                                     layer_enabled;
} stm32h7_ltdc_state;

_Static_assert(sizeof(stm32h7_ltdc_state) <= sizeof(stm32h7_ltdc_priv_storage),
               "stm32h7_ltdc_priv_storage too small for stm32h7_ltdc_state");
_Static_assert(_Alignof(stm32h7_ltdc_state) <= _Alignof(stm32h7_ltdc_priv_storage),
               "stm32h7_ltdc_priv_storage alignment insufficient");

static bool ltdc_map_pixel_format(os_pixel_format fmt,
                                  uint32_t *out_hal_fmt)
{
  switch (fmt)
    {
      case OS_PIXEL_FMT_RGB565:
        *out_hal_fmt = LTDC_PIXEL_FORMAT_RGB565;
        return true;
      case OS_PIXEL_FMT_RGB888:
        *out_hal_fmt = LTDC_PIXEL_FORMAT_RGB888;
        return true;
      case OS_PIXEL_FMT_XRGB8888:
      case OS_PIXEL_FMT_ARGB8888:
        *out_hal_fmt = LTDC_PIXEL_FORMAT_ARGB8888;
        return true;
      default:
        return false;
    }
}

static uint32_t ltdc_supported_formats_for_width(uint16_t width)
{
  static const os_pixel_format k_fmts[] =
  {
    OS_PIXEL_FMT_RGB565,
    OS_PIXEL_FMT_RGB888,
    OS_PIXEL_FMT_XRGB8888,
    OS_PIXEL_FMT_ARGB8888
  };
  uint32_t mask = 0u;
  uint32_t i;

  for (i = 0u; i < (uint32_t)(sizeof(k_fmts) / sizeof(k_fmts[0])); i++)
    {
      uint32_t active_bytes = (uint32_t)width * os_pixel_format_bpp(k_fmts[i]);
      uint32_t cfbll = active_bytes + 7u;
      uint32_t cfbp = (active_bytes + (STM32H7_LTDC_FB_ALIGN_BYTES - 1u)) &
                      ~(uint32_t)(STM32H7_LTDC_FB_ALIGN_BYTES - 1u);

      if (cfbp <= STM32H7_LTDC_MAX_CFBP && cfbll <= STM32H7_LTDC_MAX_CFBLL)
        {
          mask |= OS_PIXEL_FMT_BIT(k_fmts[i]);
        }
    }

  return mask;
}

typedef struct ltdc_timings
{
  uint32_t ahbp;
  uint32_t avbp;
  uint32_t aaw;
  uint32_t aah;
  uint32_t total_w;
  uint32_t total_h;
} ltdc_timings;

static void ltdc_compute_timings(const struct stm32h7_ltdc_driver_config *cfg,
                                 ltdc_timings *out)
{
  out->ahbp    = (uint32_t)cfg->hsw + (uint32_t)cfg->hbp - 1u;
  out->avbp    = (uint32_t)cfg->vsh + (uint32_t)cfg->vbp - 1u;
  out->aaw     = out->ahbp + (uint32_t)cfg->width;
  out->aah     = out->avbp + (uint32_t)cfg->height;
  out->total_w = out->aaw + (uint32_t)cfg->hfp;
  out->total_h = out->aah + (uint32_t)cfg->vfp;
}

static void ltdc_park_regs(stm32h7_ltdc_state *st)
{
  LTDC_TypeDef *ltdc = st->cfg->instance;

  ltdc->IER = 0u;
  ltdc->GCR &= ~(uint32_t)LTDC_GCR_LTDCEN;
  LTDC_LAYER(&st->hltdc, LTDC_LAYER_1)->CR &= ~(uint32_t)LTDC_LxCR_LEN;
  LTDC_LAYER(&st->hltdc, LTDC_LAYER_2)->CR &= ~(uint32_t)LTDC_LxCR_LEN;
  ltdc->ICR = LTDC_ICR_ALL;
}

static bool ltdc_wait_pll3_ready(bool expect_ready)
{
  uint32_t spin = STM32H7_LTDC_PLL3_SPIN_LIMIT;

  while ((LL_RCC_PLL3_IsReady() != 0u) != expect_ready)
    {
      if (--spin == 0u)
        {
          return false;
        }
    }

  return true;
}

/* Safely reprogram PLL3R divider if a derived-board DTB requests a different
 * pixel clock divider on the shared firmware PLL3 VCO3. Fast no-op when PLL3
 * is already locked with matching R divider and DIVR3EN enabled.
 */
static os_result ensure_pll3r_configured(
    const struct stm32h7_ltdc_driver_config *cfg)
{
  uint32_t target_r;

  if (cfg->pll3r_div == 0u)
    {
      return (LL_RCC_PLL3_IsReady() != 0u && LL_RCC_PLL3R_IsEnabled() != 0u)
               ? OS_RESULT_OK
               : LTDC_RES(OS_CONFIG_CONFLICT);
    }

  if (cfg->pll3r_div > STM32H7_LTDC_MAX_PLL3R)
    {
      return LTDC_RES(OS_INVALID_ARGUMENT);
    }

  if (LL_RCC_PLL3_GetM() == 0u)
    {
      return LTDC_RES(OS_CONFIG_CONFLICT);
    }

  target_r = (uint32_t)cfg->pll3r_div;
  if (LL_RCC_PLL3_IsReady() != 0u &&
      LL_RCC_PLL3R_IsEnabled() != 0u &&
      LL_RCC_PLL3_GetR() == target_r)
    {
      return OS_RESULT_OK;
    }

  /* Refuse to stop shared PLL3 when PLL3P or PLL3Q outputs (e.g., USB 48 MHz,
   * SPI, SAI, ADC) are currently active, so reprogramming PLL3R never glitches
   * or crashes live peripherals sharing VCO3.
   */
  if ((RCC->PLLCFGR & (RCC_PLLCFGR_DIVP3EN | RCC_PLLCFGR_DIVQ3EN)) != 0u)
    {
      return LTDC_RES(OS_CONFIG_CONFLICT);
    }

  /* RM0433/RM0468: PLL3DIVR and PLLCFGR.DIVR3EN require PLL3 disabled */
  LL_RCC_PLL3_Disable();
  if (!ltdc_wait_pll3_ready(false))
    {
      return LTDC_RES(OS_TIMEOUT);
    }

  LL_RCC_PLL3_SetR(target_r);
  LL_RCC_PLL3R_Enable();
  LL_RCC_PLL3_Enable();
  return ltdc_wait_pll3_ready(true) ? OS_RESULT_OK : LTDC_RES(OS_TIMEOUT);
}

static uint32_t resolve_pixel_clock_hz(
    const struct stm32h7_ltdc_driver_config *cfg)
{
  PLL3_ClocksTypeDef pll3;

  if (cfg->pixel_clock_hz != 0u)
    {
      return cfg->pixel_clock_hz;
    }

  memset(&pll3, 0, sizeof(pll3));
  HAL_RCCEx_GetPLL3ClockFreq(&pll3);
  return pll3.PLL3_R_Frequency;
}

static uint32_t compute_refresh_mhz(
    const struct stm32h7_ltdc_driver_config *cfg,
    uint32_t pclk_hz)
{
  uint64_t total_w = (uint64_t)cfg->hsw + (uint64_t)cfg->hbp +
                     (uint64_t)cfg->width + (uint64_t)cfg->hfp;
  uint64_t total_h = (uint64_t)cfg->vsh + (uint64_t)cfg->vbp +
                     (uint64_t)cfg->height + (uint64_t)cfg->vfp;
  uint64_t frame_px = total_w * total_h;

  if (frame_px == 0u || pclk_hz == 0u)
    {
      return 0u;
    }

  return (uint32_t)(((uint64_t)pclk_hz * 1000ULL) / frame_px);
}

static os_result validate_fb_hw_limits(const stm32h7_ltdc_state *st,
                                       const os_surface *fb,
                                       uintptr_t dma_addr,
                                       uint32_t *out_bpp,
                                       uint32_t *out_hal_fmt)
{
  uint32_t bpp;
  uint32_t hal_fmt = 0u;
  uint32_t active_bytes;
  uint32_t cfbll;

  if (fb == NULL || fb->width == 0u || fb->height == 0u ||
      fb->width > st->cfg->width || fb->height > st->cfg->height ||
      fb->height > STM32H7_LTDC_MAX_CFBLNR)
    {
      return LTDC_RES(OS_INVALID_ARGUMENT);
    }

  bpp = os_pixel_format_bpp(fb->format);
  if (bpp == 0u || !ltdc_map_pixel_format(fb->format, &hal_fmt))
    {
      return LTDC_RES(OS_UNSUPPORTED);
    }

  if (dma_addr == 0u || dma_addr > (uintptr_t)UINT32_MAX)
    {
      return LTDC_RES(OS_DMA_UNREACHABLE);
    }

  if ((dma_addr % (uintptr_t)STM32H7_LTDC_FB_ALIGN_BYTES) != 0u ||
      (fb->stride_bytes % (uint32_t)STM32H7_LTDC_FB_ALIGN_BYTES) != 0u)
    {
      return LTDC_RES(OS_ALIGNMENT_ERROR);
    }

  active_bytes = (uint32_t)fb->width * bpp;
  cfbll = active_bytes + 7u;
  if (fb->stride_bytes < active_bytes ||
      fb->stride_bytes > STM32H7_LTDC_MAX_CFBP ||
      cfbll > STM32H7_LTDC_MAX_CFBLL)
    {
      return LTDC_RES(OS_INVALID_ARGUMENT);
    }

  if (out_bpp != NULL)
    {
      *out_bpp = bpp;
    }

  if (out_hal_fmt != NULL)
    {
      *out_hal_fmt = hal_fmt;
    }

  return OS_RESULT_OK;
}

/* Direct Layer 1 CMSIS-LL register setup without triggering shadow reload:
 *  - Programs WHPCR/WVPCR from BPCR back porch, PFCR, opaque CACR=0xFF /
 *    DCCR=0 / BFCR=CA (so XRGB8888 top byte X never turns transparent),
 *    CFBAR, 64B-aligned CFBLR=(stride<<16)|(active_bytes+7), CFBLNR, and LEN.
 *  - Caller commits via IMR (while LTDCEN == 0) or VBR (during scanout).
 */
static os_result ltdc_configure_layer1_noreload(stm32h7_ltdc_state *st,
                                                const os_surface *fb,
                                                uintptr_t dma_addr)
{
  uint32_t bpp = 0u;
  uint32_t hal_fmt = 0u;
  uint32_t ahbp;
  uint32_t avbp;
  uint32_t cfbll;
  LTDC_TypeDef *ltdc = st->cfg->instance;
  LTDC_Layer_TypeDef *l1 = LTDC_LAYER(&st->hltdc, LTDC_LAYER_1);
  os_result rc;

  rc = validate_fb_hw_limits(st, fb, dma_addr, &bpp, &hal_fmt);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  ahbp = (ltdc->BPCR & LTDC_BPCR_AHBP_Msk) >> LTDC_BPCR_AHBP_Pos;
  avbp = (ltdc->BPCR & LTDC_BPCR_AVBP_Msk) >> LTDC_BPCR_AVBP_Pos;
  cfbll = ((uint32_t)fb->width * bpp) + 7u;

  l1->WHPCR  = ((ahbp + 1u) & LTDC_LxWHPCR_WHSTPOS_Msk) |
               (((ahbp + (uint32_t)fb->width) << LTDC_LxWHPCR_WHSPPOS_Pos) &
                LTDC_LxWHPCR_WHSPPOS_Msk);
  l1->WVPCR  = ((avbp + 1u) & LTDC_LxWVPCR_WVSTPOS_Msk) |
               (((avbp + (uint32_t)fb->height) << LTDC_LxWVPCR_WVSPPOS_Pos) &
                LTDC_LxWVPCR_WVSPPOS_Msk);
  l1->PFCR   = hal_fmt;
  l1->CACR   = 0xFFu;
  l1->DCCR   = 0u;
  l1->BFCR   = LTDC_BLENDING_FACTOR1_CA | LTDC_BLENDING_FACTOR2_CA;
  l1->CFBAR  = (uint32_t)dma_addr;
  l1->CFBLR  = (((uint32_t)fb->stride_bytes << LTDC_LxCFBLR_CFBP_Pos) &
                LTDC_LxCFBLR_CFBP_Msk) |
               ((cfbll << LTDC_LxCFBLR_CFBLL_Pos) & LTDC_LxCFBLR_CFBLL_Msk);
  l1->CFBLNR = ((uint32_t)fb->height << LTDC_LxCFBLNR_CFBLNBR_Pos) &
               LTDC_LxCFBLNR_CFBLNBR_Msk;
  l1->CR     = LTDC_LxCR_LEN;

  st->layer_enabled = true;
  return OS_RESULT_OK;
}

/* =========================================================================
 * Interrupt Service Routines (LTDC_IRQn = 88, LTDC_ER_IRQn = 89)
 * =========================================================================
 */

static void stm32h7_ltdc_isr(os_irq_listener *listener)
{
  stm32h7_ltdc_state *st =
      OS_CONTAINER_OF(listener, stm32h7_ltdc_state, irq_listener);
  LTDC_TypeDef *ltdc = st->cfg->instance;
  uint32_t active = ltdc->ISR & ltdc->IER;

  if ((active & LTDC_ISR_RRIF) != 0u)
    {
      ltdc->ICR = LTDC_ICR_CRRIF;
      if (st->stopping)
        {
          st->stop_reload_done = true;
          nxsem_post(&st->stop_reload_sem);
        }
      else
        {
          os_display_backend_on_reload_done(&st->backend);
        }
    }

  if ((active & LTDC_ISR_LIF) != 0u)
    {
      ltdc->ICR = LTDC_ICR_CLIF;
      if (st->fu_throttled)
        {
          st->fu_throttled = false;
          ltdc->ICR = LTDC_ICR_CFUIF;
          ltdc->IER |= LTDC_IER_FUIE;
        }
      if (!st->stopping)
        {
          os_display_backend_on_vsync(&st->backend);
        }
    }
}

static void stm32h7_ltdc_er_isr(os_irq_listener *listener)
{
  stm32h7_ltdc_state *st =
      OS_CONTAINER_OF(listener, stm32h7_ltdc_state, er_irq_listener);
  LTDC_TypeDef *ltdc = st->cfg->instance;
  uint32_t active = ltdc->ISR & ltdc->IER;
  bool underrun = (active & LTDC_ISR_FUIF) != 0u;
  bool tx_err = (active & LTDC_ISR_TERRIF) != 0u;

  if (underrun)
    {
      ltdc->ICR = LTDC_ICR_CFUIF;
      /* Frame-throttle FIFO underrun IRQ until next LIF to avoid IRQ storm */
      ltdc->IER &= ~LTDC_IER_FUIE;
      st->fu_throttled = true;
    }

  if (tx_err)
    {
      LTDC_Layer_TypeDef *l1 = LTDC_LAYER(&st->hltdc, LTDC_LAYER_1);
      LTDC_Layer_TypeDef *l2 = LTDC_LAYER(&st->hltdc, LTDC_LAYER_2);
      irqstate_t flags;

      flags = spin_lock_irqsave(&st->lock);
      ltdc->ICR = LTDC_ICR_CTERRIF;
      ltdc->IER &= ~(LTDC_IER_TERRIE | LTDC_IER_FUIE | LTDC_IER_LIE |
                     LTDC_IER_RRIE);
      l1->CR &= ~(uint32_t)LTDC_LxCR_LEN;
      l2->CR &= ~(uint32_t)LTDC_LxCR_LEN;
      ltdc->SRCR = LTDC_SRCR_IMR;
      ltdc->GCR &= ~(uint32_t)LTDC_GCR_LTDCEN;
      __DSB();

      st->layer_enabled = false;
      st->scanning = false;
      spin_unlock_irqrestore(&st->lock, flags);
    }

  if ((underrun || tx_err) && !st->stopping)
    {
      os_display_backend_on_error(&st->backend, underrun, tx_err);
    }
}

/* =========================================================================
 * Backend Operations (os_display_backend_ops)
 * =========================================================================
 */

static os_result stm32h7_ltdc_session_open(os_display_backend *backend)
{
  stm32h7_ltdc_state *st =
      OS_CONTAINER_OF(backend, stm32h7_ltdc_state, backend);

  if (!st->probed)
    {
      return LTDC_RES(OS_UNAVAILABLE);
    }

  st->stopping = false;
  st->stop_reload_done = false;
  st->fu_throttled = false;
  return OS_RESULT_OK;
}

static os_result stm32h7_ltdc_stop_scanout(os_display_backend *backend,
                                           os_deadline deadline)
{
  stm32h7_ltdc_state *st =
      OS_CONTAINER_OF(backend, stm32h7_ltdc_state, backend);
  LTDC_TypeDef *ltdc = st->cfg->instance;
  LTDC_Layer_TypeDef *l1 = LTDC_LAYER(&st->hltdc, LTDC_LAYER_1);
  LTDC_Layer_TypeDef *l2 = LTDC_LAYER(&st->hltdc, LTDC_LAYER_2);
  irqstate_t flags;
  bool should_vbr_stop;
  bool graceful_vbr = false;

  /* Drain any stale semaphore count before arming graceful VBR stop */
  os_typed_sem_drain(&st->stop_reload_sem);

  /* Guard stopping/scanning/clock_enabled under st->lock and arm graceful VBR
   * stop with IER masked and stale ICR cleared BEFORE enabling RRIE.
   */
  flags = spin_lock_irqsave(&st->lock);
  st->stopping = true;
  st->scanning = false;
  if (!st->clock_enabled)
    {
      st->layer_enabled = false;
      st->fu_throttled = false;
      st->stopping = false;
      spin_unlock_irqrestore(&st->lock, flags);
      return OS_RESULT_OK;
    }

  should_vbr_stop = ((ltdc->GCR & LTDC_GCR_LTDCEN) != 0u) &&
                    st->layer_enabled &&
                    !os_typed_deadline_expired(deadline);
  if (should_vbr_stop)
    {
      ltdc->IER = 0u;
      __DSB();
      ltdc->ICR = LTDC_ICR_ALL;
      l1->CR &= ~(uint32_t)LTDC_LxCR_LEN;
      l2->CR &= ~(uint32_t)LTDC_LxCR_LEN;
      st->stop_reload_done = false;
      ltdc->SRCR = LTDC_SRCR_VBR;
      __DSB();
      ltdc->IER = LTDC_IER_RRIE;
    }
  spin_unlock_irqrestore(&st->lock, flags);

  /* Wait for graceful layer disable at vertical blanking if actively scanning */
  if (should_vbr_stop)
    {
      if (up_interrupt_context())
        {
          while (!st->stop_reload_done && (ltdc->SRCR & LTDC_SRCR_VBR) != 0u)
            {
              if (os_typed_deadline_expired(deadline))
                {
                  break;
                }
              up_udelay(50u);
            }
        }
      else
        {
          while (!st->stop_reload_done && (ltdc->SRCR & LTDC_SRCR_VBR) != 0u)
            {
              os_result wrc = os_typed_sem_wait_deadline(&st->stop_reload_sem,
                                                         deadline,
                                                         OS_DOMAIN_DISPLAY);
              if (wrc.code == OS_TIMEOUT || wrc.code == OS_INVALID_CONTEXT)
                {
                  break;
                }
              if (wrc.code != OS_OK && os_typed_deadline_expired(deadline))
                {
                  break;
                }
            }
        }

      graceful_vbr = st->stop_reload_done ||
                     ((ltdc->SRCR & LTDC_SRCR_VBR) == 0u);
    }

  /* Mask NVIC & peripheral interrupts before final stop */
  os_device_irq_disable(st->dev);

  flags = spin_lock_irqsave(&st->lock);
  ltdc->IER = 0u;
  if (!graceful_vbr)
    {
      l1->CR &= ~(uint32_t)LTDC_LxCR_LEN;
      l2->CR &= ~(uint32_t)LTDC_LxCR_LEN;
      ltdc->SRCR = LTDC_SRCR_IMR;
    }
  ltdc->GCR &= ~(uint32_t)LTDC_GCR_LTDCEN;
  __DSB();
  spin_unlock_irqrestore(&st->lock, flags);

  /* Allow any in-flight 64B AXI read burst from SDRAM to retire cleanly */
  up_udelay(STM32H7_LTDC_AXI_DRAIN_US);

  flags = spin_lock_irqsave(&st->lock);
  ltdc->ICR = LTDC_ICR_ALL;
  /* Clear clock_enabled under st->lock BEFORE disabling APB3 clock */
  st->clock_enabled = false;
  st->scanning = false;
  st->layer_enabled = false;
  st->fu_throttled = false;
  st->stopping = false;
  spin_unlock_irqrestore(&st->lock, flags);

  os_device_clock_disable(st->dev);
  return OS_RESULT_OK;
}

static void stm32h7_ltdc_session_close(os_display_backend *backend)
{
  stm32h7_ltdc_state *st =
      OS_CONTAINER_OF(backend, stm32h7_ltdc_state, backend);

  if (st->clock_enabled || st->scanning)
    {
      (void)stm32h7_ltdc_stop_scanout(backend, OS_DEADLINE_IMMEDIATE);
    }
}

static os_result stm32h7_ltdc_start_scanout(os_display_backend *backend,
                                            const os_surface *initial_fb,
                                            uintptr_t initial_dma_addr,
                                            uint32_t default_bg_rgb888)
{
  stm32h7_ltdc_state *st =
      OS_CONTAINER_OF(backend, stm32h7_ltdc_state, backend);
  const struct stm32h7_ltdc_driver_config *cfg = st->cfg;
  LTDC_TypeDef *ltdc = cfg->instance;
  LTDC_Layer_TypeDef *l1 = LTDC_LAYER(&st->hltdc, LTDC_LAYER_1);
  LTDC_Layer_TypeDef *l2 = LTDC_LAYER(&st->hltdc, LTDC_LAYER_2);
  ltdc_timings tm;
  irqstate_t flags;
  os_result rc;

  if (!st->probed)
    {
      return LTDC_RES(OS_UNAVAILABLE);
    }

  if (initial_fb != NULL)
    {
      OS_TRY(validate_fb_hw_limits(st, initial_fb, initial_dma_addr,
                                   NULL, NULL));
    }

  OS_TRY(ensure_pll3r_configured(cfg));

  if (!st->clock_enabled)
    {
      OS_TRY(os_device_clock_enable(st->dev));
      flags = spin_lock_irqsave(&st->lock);
      st->clock_enabled = true;
      spin_unlock_irqrestore(&st->lock, flags);
    }

  GPV->AXI_INI6_READ_QOS = STM32H7_LTDC_AXI_QOS_MAX;
  os_device_irq_disable(st->dev);
  ltdc_park_regs(st);
  ltdc_compute_timings(cfg, &tm);

  st->hltdc.Instance                = ltdc;
  st->hltdc.State                   = HAL_LTDC_STATE_RESET;
  st->hltdc.Init.HSPolarity         = cfg->hsync_polarity != 0u ?
                                        LTDC_HSPOLARITY_AH : LTDC_HSPOLARITY_AL;
  st->hltdc.Init.VSPolarity         = cfg->vsync_polarity != 0u ?
                                        LTDC_VSPOLARITY_AH : LTDC_VSPOLARITY_AL;
  st->hltdc.Init.DEPolarity         = cfg->de_polarity != 0u ?
                                        LTDC_DEPOLARITY_AH : LTDC_DEPOLARITY_AL;
  st->hltdc.Init.PCPolarity         = cfg->pclk_edge != 0u ?
                                        LTDC_PCPOLARITY_IIPC : LTDC_PCPOLARITY_IPC;
  st->hltdc.Init.HorizontalSync     = (uint32_t)cfg->hsw - 1u;
  st->hltdc.Init.VerticalSync       = (uint32_t)cfg->vsh - 1u;
  st->hltdc.Init.AccumulatedHBP     = tm.ahbp;
  st->hltdc.Init.AccumulatedVBP     = tm.avbp;
  st->hltdc.Init.AccumulatedActiveW = tm.aaw;
  st->hltdc.Init.AccumulatedActiveH = tm.aah;
  st->hltdc.Init.TotalWidth         = tm.total_w;
  st->hltdc.Init.TotalHeigh         = tm.total_h;
  st->hltdc.Init.Backcolor.Red      = (uint8_t)((default_bg_rgb888 >> 16u) & 0xFFu);
  st->hltdc.Init.Backcolor.Green    = (uint8_t)((default_bg_rgb888 >> 8u) & 0xFFu);
  st->hltdc.Init.Backcolor.Blue     = (uint8_t)(default_bg_rgb888 & 0xFFu);

  if (HAL_LTDC_Init(&st->hltdc) != HAL_OK)
    {
      rc = LTDC_RES(OS_IO_ERROR);
      goto err_clock_off;
    }

  /* Pause LTDCEN immediately so Layer 1 + LIPCR load cleanly before frame 0 */
  __HAL_LTDC_DISABLE(&st->hltdc);
  ltdc->IER = 0u;
  l2->CR = 0u;

  if (initial_fb != NULL)
    {
      rc = ltdc_configure_layer1_noreload(st, initial_fb, initial_dma_addr);
      if (rc.code != OS_OK)
        {
          goto err_clock_off;
        }
    }
  else
    {
      l1->CR &= ~(uint32_t)LTDC_LxCR_LEN;
      st->layer_enabled = false;
    }

  /* Safe IMR while LTDCEN == 0 to latch initial Layer 1 / blanking state */
  ltdc->SRCR = LTDC_SRCR_IMR;

  /* Line interrupt at active-end + 1 (first VFP line; <= TOTALH since vfp >= 1) */
  ltdc->LIPCR = (tm.aah + 1u) & LTDC_LIPCR_LIPOS_Msk;

  st->stopping = false;
  st->stop_reload_done = false;
  st->fu_throttled = false;

  ltdc->ICR = LTDC_ICR_ALL;
  ltdc->IER = LTDC_IER_LIE | LTDC_IER_RRIE | LTDC_IER_FUIE | LTDC_IER_TERRIE;

  rc = os_device_irq_enable(st->dev);
  if (rc.code != OS_OK)
    {
      goto err_clock_off;
    }

  flags = spin_lock_irqsave(&st->lock);
  st->scanning = true;
  __HAL_LTDC_ENABLE(&st->hltdc);
  __DSB();
  spin_unlock_irqrestore(&st->lock, flags);
  return OS_RESULT_OK;

err_clock_off:
  flags = spin_lock_irqsave(&st->lock);
  ltdc->IER = 0u;
  ltdc->GCR &= ~(uint32_t)LTDC_GCR_LTDCEN;
  st->layer_enabled = false;
  st->scanning = false;
  st->clock_enabled = false;
  spin_unlock_irqrestore(&st->lock, flags);
  os_device_clock_disable(st->dev);
  return rc;
}

static os_result stm32h7_ltdc_submit_scanout(os_display_backend *backend,
                                             const os_surface *fb,
                                             uintptr_t dma_addr)
{
  stm32h7_ltdc_state *st =
      OS_CONTAINER_OF(backend, stm32h7_ltdc_state, backend);
  LTDC_TypeDef *ltdc = st->cfg->instance;
  LTDC_Layer_TypeDef *l1 = LTDC_LAYER(&st->hltdc, LTDC_LAYER_1);
  irqstate_t flags;
  os_result rc;

  /* Guard register writes against concurrent stop_scanout / clock gating */
  flags = spin_lock_irqsave(&st->lock);
  if (st->stopping || !st->scanning || !st->clock_enabled)
    {
      spin_unlock_irqrestore(&st->lock, flags);
      return LTDC_RES(OS_UNAVAILABLE);
    }

  if (!st->layer_enabled)
    {
      /* First frame after power-on with initial_fb == NULL: configure Layer 1
       * directly via CMSIS-LL, then commit via VBR.
       */
      rc = ltdc_configure_layer1_noreload(st, fb, dma_addr);
      if (rc.code != OS_OK)
        {
          spin_unlock_irqrestore(&st->lock, flags);
          return rc;
        }
    }
  else
    {
      rc = validate_fb_hw_limits(st, fb, dma_addr, NULL, NULL);
      if (rc.code != OS_OK)
        {
          spin_unlock_irqrestore(&st->lock, flags);
          return rc;
        }

      /* Fast-path CMSIS-LL shadow address update (< 500 ns) */
      l1->CFBAR = (uint32_t)dma_addr;
    }

  /* Commit exclusively via vertical blanking reload (NEVER IMR during scanout!) */
  ltdc->ICR = LTDC_ICR_CRRIF;
  ltdc->IER |= LTDC_IER_RRIE;
  ltdc->SRCR = LTDC_SRCR_VBR;
  __DSB();
  spin_unlock_irqrestore(&st->lock, flags);
  return OS_RESULT_OK;
}

static const os_display_backend_ops g_stm32h7_ltdc_ops =
{
  .session_open   = stm32h7_ltdc_session_open,
  .session_close  = stm32h7_ltdc_session_close,
  .start_scanout  = stm32h7_ltdc_start_scanout,
  .stop_scanout   = stm32h7_ltdc_stop_scanout,
  .submit_scanout = stm32h7_ltdc_submit_scanout
};

/* =========================================================================
 * Driver Probe & Registration
 * =========================================================================
 */

static os_result validate_hw_config(
    const struct stm32h7_ltdc_driver_config *cfg)
{
  ltdc_timings tm;
  uint32_t bpp;
  uint32_t active_bytes;
  uint32_t cfbp;
  uint32_t cfbll;

  if (cfg == NULL || cfg->instance != LTDC ||
      cfg->width == 0u || cfg->height == 0u ||
      cfg->hsw == 0u || cfg->hsw > STM32H7_LTDC_MAX_HSW ||
      cfg->vsh == 0u || cfg->vsh > STM32H7_LTDC_MAX_VSH ||
      cfg->vfp == 0u ||
      cfg->height > STM32H7_LTDC_MAX_CFBLNR ||
      cfg->pll3r_div > STM32H7_LTDC_MAX_PLL3R ||
      cfg->hsync_polarity > 1u || cfg->vsync_polarity > 1u ||
      cfg->de_polarity > 1u || cfg->pclk_edge > 1u ||
      cfg->dma_master_id == 0u || cfg->dma_master_id >= 64u)
    {
      return LTDC_RES(OS_CONFIG_CONFLICT);
    }

  ltdc_compute_timings(cfg, &tm);
  if (tm.ahbp > STM32H7_LTDC_MAX_H_ACCUM ||
      tm.aaw > STM32H7_LTDC_MAX_H_ACCUM ||
      tm.total_w > STM32H7_LTDC_MAX_H_ACCUM ||
      tm.avbp > STM32H7_LTDC_MAX_V_ACCUM ||
      tm.aah > STM32H7_LTDC_MAX_V_ACCUM ||
      tm.total_h > STM32H7_LTDC_MAX_V_ACCUM)
    {
      return LTDC_RES(OS_CONFIG_CONFLICT);
    }

  bpp = os_pixel_format_bpp((os_pixel_format)cfg->default_format);
  if (bpp == 0u)
    {
      return LTDC_RES(OS_CONFIG_CONFLICT);
    }

  active_bytes = (uint32_t)cfg->width * bpp;
  cfbll = active_bytes + 7u;
  cfbp = (active_bytes + (STM32H7_LTDC_FB_ALIGN_BYTES - 1u)) &
         ~(uint32_t)(STM32H7_LTDC_FB_ALIGN_BYTES - 1u);
  if (cfbp > STM32H7_LTDC_MAX_CFBP || cfbll > STM32H7_LTDC_MAX_CFBLL)
    {
      return LTDC_RES(OS_CONFIG_CONFLICT);
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_ltdc_probe(
    const os_device_desc *dev,
    const struct stm32h7_ltdc_driver_config *cfg)
{
  stm32h7_ltdc_state *st;
  uint32_t pclk_hz;
  uint32_t supported_fmts;
  os_result rc;

  if (dev == NULL || cfg == NULL || dev->family != OS_FAMILY_DISPLAY ||
      dev->family_config == NULL)
    {
      return LTDC_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return LTDC_RES(OS_UNAVAILABLE);
    }

  OS_TRY(validate_hw_config(cfg));

  supported_fmts = ltdc_supported_formats_for_width(cfg->width);
  if ((supported_fmts &
       OS_PIXEL_FMT_BIT((os_pixel_format)cfg->default_format)) == 0u)
    {
      return LTDC_RES(OS_CONFIG_CONFLICT);
    }

  st = (stm32h7_ltdc_state *)(uintptr_t)dev->drv_priv;
  memset(st, 0, sizeof(*st));
  if (nxsem_init(&st->stop_reload_sem, 0, 0) < 0)
    {
      return LTDC_RES(OS_NO_MEMORY);
    }
  st->lock                   = SP_UNLOCKED;
  st->dev                    = dev;
  st->cfg                    = cfg;
  st->hltdc.Instance         = cfg->instance;
  st->irq_listener.on_irq    = stm32h7_ltdc_isr;
  st->er_irq_listener.on_irq = stm32h7_ltdc_er_isr;

  /* 1. SYSCFG I/O compensation (28 VeryHigh RGB pins) + max LTDC AXI QoS */
  stm32h7_enable_io_compensation();
  GPV->AXI_INI6_READ_QOS = STM32H7_LTDC_AXI_QOS_MAX;

  /* 2. Park LTDC registers cleanly while boot.c Phase A holds APB3 clock on */
  ltdc_park_regs(st);

  /* 3. Program/verify runtime PLL3R divider for this board's DTB panel */
  rc = ensure_pll3r_configured(cfg);
  if (rc.code != OS_OK)
    {
      goto err_clear;
    }

  /* 4. Attach LTDC_IRQn (88) and LTDC_ER_IRQn (89), kept masked until power ON */
  rc = os_device_irq_attach(dev, 0u, &st->irq_listener);
  if (rc.code != OS_OK)
    {
      goto err_clear;
    }

  rc = os_device_irq_attach(dev, 1u, &st->er_irq_listener);
  if (rc.code != OS_OK)
    {
      goto err_detach_ev;
    }

  /* 5. Publish immutable hardware info and register backend with OS_FAMILY_DISPLAY */
  pclk_hz = resolve_pixel_clock_hz(cfg);
  st->backend.ops                    = &g_stm32h7_ltdc_ops;
  st->backend.dma_master_id          = (uint8_t)cfg->dma_master_id;
  st->backend.info.width             = cfg->width;
  st->backend.info.height            = cfg->height;
  st->backend.info.pixel_clock_hz    = pclk_hz;
  st->backend.info.refresh_mhz       = compute_refresh_mhz(cfg, pclk_hz);
  st->backend.info.default_format    = (os_pixel_format)cfg->default_format;
  st->backend.info.supported_formats = supported_fmts;
  st->backend.info.caps              = OS_DISPLAY_CAP_HW_SCANOUT |
                                       OS_DISPLAY_CAP_VSYNC |
                                       OS_DISPLAY_CAP_DIRTY_RECT;
  st->backend.info.fb_align_bytes    = STM32H7_LTDC_FB_ALIGN_BYTES;
  st->backend.info.max_layers        = 2u;

  rc = os_display_register_device(dev, &st->backend);
  if (rc.code != OS_OK)
    {
      (void)os_device_irq_detach(dev, 1u);
      goto err_detach_ev;
    }

  st->probed = true;
  return OS_RESULT_OK;

err_detach_ev:
  (void)os_device_irq_detach(dev, 0u);
err_clear:
  nxsem_destroy(&st->stop_reload_sem);
  memset(st, 0, sizeof(*st));
  return rc;
}

OS_DRIVER_WITH_PRIV(stm32h7_ltdc_driver,
                    struct stm32h7_ltdc_driver_config,
                    stm32h7_ltdc_priv_storage,
                    stm32h7_ltdc_probe);
