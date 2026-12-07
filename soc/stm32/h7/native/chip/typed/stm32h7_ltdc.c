/* STM32H7 Typed LTDC Display Controller Driver (OS_FAMILY_DISPLAY = 17u)
 *
 * Silicon & Architecture Contract (designs/display-ltdc.md,
 * designs/display-overlay.md):
 *  - HAL-first dual-layer hardware overlay backend using official ST
 *    HAL_LTDC_Init(), HAL_LTDC_ConfigLayer_NoReload(),
 *    HAL_LTDC_ConfigColorKeying_NoReload(), HAL_LTDC_ProgramLineEvent(),
 *    HAL_LTDC_Reload(), and __HAL_LTDC_* / LL_RCC_PLL3* APIs.
 *  - Unavoidable RM0433 silicon-level supplements (SKILL.md §6):
 *    1. Shadow-register non-RMW writes to LTDC_LxCR & LTDC_LxCFBLR: in STM32H7
 *       LTDC silicon, writes to shadowed layer registers target the preload
 *       shadow bank while reads return the CURRENTLY ACTIVE (previously
 *       reloaded) bank. Calling RMW _NoReload helpers (SetPitch/Enable/Disable
 *       ColorKeying/CLUT) after HAL_LTDC_ConfigLayer_NoReload() reads stale
 *       active LEN=0/CFBLL=0 and wipes out newly staged LEN=1/CFBLL bits; all
 *       post-config CFBLR stride overrides (including stride_bytes % bpp != 0)
 *       and CR updates MUST therefore use full-register WRITE_REG() with 0 RMW.
 *    2. GPV->AXI_INI6_READ_QOS = 0x0Fu (no ST HAL/LL GPV wrapper; prevents
 *       dual-layer SDRAM FIFO underrun).
 *  - Two-phase all-or-nothing submit_layers(): validates every layer in the
 *    batch before mutating any hardware shadow register, commits once via
 *    HAL_LTDC_Reload(LTDC_RELOAD_VERTICAL_BLANKING), and never invokes
 *    os_display_backend_on_error() re-entrantly under display session.lock.
 *  - Tracks pending_layer_mask -> layer_enabled_mask on RRIF so stop_scanout()
 *    never misses an in-flight VBR reload (including async L1 disable).
 *  - Zero static g_*[MAX_N] pools (OS_DRIVER_WITH_PRIV); small stack frames.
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

#define LTDC_IT_ALL \
  (LTDC_IT_LI | LTDC_IT_FU | LTDC_IT_TE | LTDC_IT_RR)
#define LTDC_FLAG_ALL \
  (LTDC_FLAG_LI | LTDC_FLAG_FU | LTDC_FLAG_TE | LTDC_FLAG_RR)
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
  uint32_t                                 default_bg_rgb888;
  volatile bool                            stopping;
  volatile bool                            stop_reload_done;
  volatile bool                            fu_throttled;
  bool                                     probed;
  bool                                     clock_enabled;
  bool                                     scanning;
  uint8_t                                  layer_enabled_mask;
  uint8_t                                  pending_layer_mask;
} stm32h7_ltdc_state;

_Static_assert(sizeof(stm32h7_ltdc_state) <= sizeof(stm32h7_ltdc_priv_storage),
               "stm32h7_ltdc_priv_storage too small for stm32h7_ltdc_state");
_Static_assert(_Alignof(stm32h7_ltdc_state) <= _Alignof(stm32h7_ltdc_priv_storage),
               "stm32h7_ltdc_priv_storage alignment insufficient");

typedef struct ltdc_layer_resolved
{
  uint32_t bpp;
  uint32_t hal_fmt;
  uint32_t bf1;
  uint32_t bf2;
  uint32_t dccr_rgb888;
  uint8_t  alpha;
  uint8_t  alpha0;
} ltdc_layer_resolved;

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
      case OS_PIXEL_FMT_ARGB1555:
        *out_hal_fmt = LTDC_PIXEL_FORMAT_ARGB1555;
        return true;
      case OS_PIXEL_FMT_ARGB4444:
        *out_hal_fmt = LTDC_PIXEL_FORMAT_ARGB4444;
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
    OS_PIXEL_FMT_ARGB8888,
    OS_PIXEL_FMT_ARGB1555,
    OS_PIXEL_FMT_ARGB4444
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
  __HAL_LTDC_DISABLE_IT(&st->hltdc, LTDC_IT_ALL);
  __HAL_LTDC_DISABLE(&st->hltdc);
  WRITE_REG(LTDC_LAYER(&st->hltdc, LTDC_LAYER_1)->CR, 0u);
  WRITE_REG(LTDC_LAYER(&st->hltdc, LTDC_LAYER_2)->CR, 0u);
  __HAL_LTDC_CLEAR_FLAG(&st->hltdc, LTDC_FLAG_ALL);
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
  if (LL_RCC_PLL3P_IsEnabled() != 0u || LL_RCC_PLL3Q_IsEnabled() != 0u)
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

/* Single source of truth for STM32H7 LTDC hardware layer constraints and
 * blend-factor mapping (designs/display-overlay.md §4.3).
 * Used both by thread-context validate_layer() and Pass-1 pre-validation in
 * start_scanout() / submit_layers().
 */
static os_result ltdc_resolve_layer_hw(const stm32h7_ltdc_state *st,
                                       const os_display_layer_hw *layer,
                                       ltdc_layer_resolved *out)
{
  const os_surface *fb;
  uint32_t bpp;
  uint32_t hal_fmt = 0u;
  uint32_t active_bytes;
  uint32_t cfbll;
  bool full_screen;
  ltdc_layer_resolved res;

  if (layer == NULL)
    {
      return LTDC_RES(OS_INVALID_ARGUMENT);
    }

  if (layer->layer_index >= 1u && st->cfg->max_layers <= 1u)
    {
      return LTDC_RES(OS_UNSUPPORTED);
    }

  if (layer->layer_index >= st->cfg->max_layers ||
      layer->layer_index >= MAX_LAYER)
    {
      return LTDC_RES(OS_INVALID_ARGUMENT);
    }

  if (layer->surface == NULL)
    {
      if (layer->layer_index == 0u)
        {
          return LTDC_RES(OS_INVALID_ARGUMENT);
        }

      if (out != NULL)
        {
          memset(out, 0, sizeof(*out));
        }

      return OS_RESULT_OK;
    }

  fb = layer->surface;
  if (fb->width == 0u || fb->height == 0u ||
      fb->height > STM32H7_LTDC_MAX_CFBLNR ||
      layer->dst.width == 0u || layer->dst.height == 0u)
    {
      return LTDC_RES(OS_INVALID_ARGUMENT);
    }

  if (layer->dst.width != fb->width || layer->dst.height != fb->height)
    {
      return LTDC_RES(OS_UNSUPPORTED);
    }

  if ((uint32_t)layer->dst.x + (uint32_t)layer->dst.width >
        (uint32_t)st->cfg->width ||
      (uint32_t)layer->dst.y + (uint32_t)layer->dst.height >
        (uint32_t)st->cfg->height)
    {
      return LTDC_RES(OS_INVALID_ARGUMENT);
    }

  bpp = os_pixel_format_bpp(fb->format);
  if (bpp == 0u || !ltdc_map_pixel_format(fb->format, &hal_fmt))
    {
      return LTDC_RES(OS_UNSUPPORTED);
    }

  if (layer->dma_addr == 0u || layer->dma_addr > (uintptr_t)UINT32_MAX)
    {
      return LTDC_RES(OS_DMA_UNREACHABLE);
    }

  if ((layer->dma_addr % (uintptr_t)STM32H7_LTDC_FB_ALIGN_BYTES) != 0u ||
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

  if (layer->blend > OS_DISPLAY_BLEND_CONST_ALPHA)
    {
      return LTDC_RES(OS_INVALID_ARGUMENT);
    }

  if (layer->color_key_enable)
    {
      if (layer->color_key_rgb888 > 0x00FFFFFFu)
        {
          return LTDC_RES(OS_INVALID_ARGUMENT);
        }

      if (st->cfg->max_layers < 2u)
        {
          return LTDC_RES(OS_UNSUPPORTED);
        }
    }

  res.bpp         = bpp;
  res.hal_fmt     = hal_fmt;
  res.alpha0      = 0u;
  res.dccr_rgb888 = 0u;

  if (layer->layer_index == 0u)
    {
      if (layer->dst.x != 0u || layer->dst.y != 0u ||
          layer->blend != OS_DISPLAY_BLEND_PIXEL_ALPHA ||
          layer->color_key_enable)
        {
          return LTDC_RES(OS_UNSUPPORTED);
        }

      res.bf1         = LTDC_BLENDING_FACTOR1_CA;
      res.bf2         = LTDC_BLENDING_FACTOR2_CA;
      res.alpha       = 0xFFu;
      res.dccr_rgb888 = st->default_bg_rgb888;
    }
  else
    {
      full_screen = (layer->dst.x == 0u && layer->dst.y == 0u &&
                     layer->dst.width == st->cfg->width &&
                     layer->dst.height == st->cfg->height);

      if (fb->format == OS_PIXEL_FMT_RGB565 ||
          fb->format == OS_PIXEL_FMT_RGB888)
        {
          res.bf1   = LTDC_BLENDING_FACTOR1_PAxCA;
          res.bf2   = LTDC_BLENDING_FACTOR2_PAxCA;
          res.alpha = (layer->blend == OS_DISPLAY_BLEND_PIXEL_ALPHA)
                        ? 0xFFu
                        : layer->opacity;
        }
      else if (fb->format == OS_PIXEL_FMT_XRGB8888)
        {
          /* LTDC lacks native XRGB format: ignoring undefined X requires BF=CA,
           * which cannot preserve Alpha0=0 outside a sub-window or color key.
           */
          if (!full_screen || layer->color_key_enable)
            {
              return LTDC_RES(OS_UNSUPPORTED);
            }

          res.bf1   = LTDC_BLENDING_FACTOR1_CA;
          res.bf2   = LTDC_BLENDING_FACTOR2_CA;
          res.alpha = (layer->blend == OS_DISPLAY_BLEND_PIXEL_ALPHA)
                        ? 0xFFu
                        : layer->opacity;
        }
      else
        {
          /* ARGB8888 / ARGB1555 / ARGB4444 */
          if (layer->blend == OS_DISPLAY_BLEND_CONST_ALPHA)
            {
              if (!full_screen || layer->color_key_enable)
                {
                  return LTDC_RES(OS_UNSUPPORTED);
                }

              res.bf1   = LTDC_BLENDING_FACTOR1_CA;
              res.bf2   = LTDC_BLENDING_FACTOR2_CA;
              res.alpha = layer->opacity;
            }
          else
            {
              res.bf1   = LTDC_BLENDING_FACTOR1_PAxCA;
              res.bf2   = LTDC_BLENDING_FACTOR2_PAxCA;
              res.alpha = (layer->blend == OS_DISPLAY_BLEND_PIXEL_ALPHA)
                            ? 0xFFu
                            : layer->opacity;
            }
        }
    }

  if (out != NULL)
    {
      *out = res;
    }

  return OS_RESULT_OK;
}

/* Program one LTDC layer's shadow registers without triggering reload.
 * Uses a 52-byte stack-local LTDC_LayerCfgTypeDef (never aliases
 * &st->hltdc.LayerCfg[idx]) and official ST HAL_*_NoReload() APIs.
 */
static os_result ltdc_apply_layer_noreload(stm32h7_ltdc_state *st,
                                           const os_display_layer_hw *layer)
{
  uint32_t hal_layer;
  ltdc_layer_resolved resolved;
  LTDC_LayerCfgTypeDef cfg;
  const os_surface *fb;
  uint32_t active_bytes;
  os_result rc;

  rc = ltdc_resolve_layer_hw(st, layer, &resolved);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  hal_layer = (layer->layer_index == 0u) ? LTDC_LAYER_1 : LTDC_LAYER_2;

  if (layer->surface == NULL)
    {
      /* RM0433 shadow-RMW rule: single non-RMW write clears LEN|COLKEN|CLUTEN */
      WRITE_REG(LTDC_LAYER(&st->hltdc, hal_layer)->CR, 0u);
      return OS_RESULT_OK;
    }

  fb = layer->surface;
  memset(&cfg, 0, sizeof(cfg));
  cfg.WindowX0        = (uint32_t)layer->dst.x;
  cfg.WindowX1        = (uint32_t)layer->dst.x + (uint32_t)layer->dst.width;
  cfg.WindowY0        = (uint32_t)layer->dst.y;
  cfg.WindowY1        = (uint32_t)layer->dst.y + (uint32_t)layer->dst.height;
  cfg.PixelFormat     = resolved.hal_fmt;
  cfg.Alpha           = (uint32_t)resolved.alpha;
  cfg.Alpha0          = (uint32_t)resolved.alpha0;
  cfg.BlendingFactor1 = resolved.bf1;
  cfg.BlendingFactor2 = resolved.bf2;
  cfg.FBStartAdress   = (uint32_t)layer->dma_addr;
  cfg.ImageWidth      = (uint32_t)fb->width;
  cfg.ImageHeight     = (uint32_t)fb->height;
  cfg.Backcolor.Red   = (uint8_t)((resolved.dccr_rgb888 >> 16u) & 0xFFu);
  cfg.Backcolor.Green = (uint8_t)((resolved.dccr_rgb888 >> 8u) & 0xFFu);
  cfg.Backcolor.Blue  = (uint8_t)(resolved.dccr_rgb888 & 0xFFu);

  if (HAL_LTDC_ConfigLayer_NoReload(&st->hltdc, &cfg, hal_layer) != HAL_OK)
    {
      return LTDC_RES(OS_IO_ERROR);
    }

  /* RM0433 shadow-RMW rule: reads from shadowed CFBLR return the active bank,
   * not the value just staged by HAL_LTDC_ConfigLayer_NoReload(). Write the
   * complete CFBP|CFBLL word in one non-RMW WRITE_REG when stride differs.
   */
  active_bytes = (uint32_t)fb->width * resolved.bpp;
  if (fb->stride_bytes != active_bytes)
    {
      uint32_t cfbll = active_bytes + 7u;

      WRITE_REG(LTDC_LAYER(&st->hltdc, hal_layer)->CFBLR,
                (((uint32_t)fb->stride_bytes << LTDC_LxCFBLR_CFBP_Pos) &
                 LTDC_LxCFBLR_CFBP_Msk) |
                ((cfbll << LTDC_LxCFBLR_CFBLL_Pos) &
                 LTDC_LxCFBLR_CFBLL_Msk));
    }

  if (layer->color_key_enable)
    {
      if (HAL_LTDC_ConfigColorKeying_NoReload(
              &st->hltdc,
              layer->color_key_rgb888 & 0x00FFFFFFu,
              hal_layer) != HAL_OK)
        {
          return LTDC_RES(OS_IO_ERROR);
        }
    }

  /* RM0433 shadow-RMW rule: NEVER RMW LxCR via HAL_*ColorKeying_NoReload after
   * ConfigLayer_NoReload() — reading active LxCR==0 would wipe out LEN=1!
   * Write the complete LxCR (LEN | optional COLKEN, CLUTEN=0) atomically.
   */
  WRITE_REG(LTDC_LAYER(&st->hltdc, hal_layer)->CR,
            (uint32_t)LTDC_LxCR_LEN |
            (layer->color_key_enable ? (uint32_t)LTDC_LxCR_COLKEN : 0u));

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
  bool handled = false;

  if (__HAL_LTDC_GET_FLAG(&st->hltdc, LTDC_FLAG_RR) != 0u &&
      __HAL_LTDC_GET_IT_SOURCE(&st->hltdc, LTDC_IT_RR) != 0u)
    {
      irqstate_t flags;
      bool is_stopping;

      __HAL_LTDC_CLEAR_FLAG(&st->hltdc, LTDC_FLAG_RR);
      handled = true;

      flags = spin_lock_irqsave(&st->lock);
      st->layer_enabled_mask = st->pending_layer_mask;
      is_stopping = st->stopping;
      if (is_stopping)
        {
          st->stop_reload_done = true;
        }
      spin_unlock_irqrestore(&st->lock, flags);

      if (is_stopping)
        {
          nxsem_post(&st->stop_reload_sem);
        }
      else
        {
          os_display_backend_on_reload_done(&st->backend);
        }
    }

  if (__HAL_LTDC_GET_FLAG(&st->hltdc, LTDC_FLAG_LI) != 0u &&
      __HAL_LTDC_GET_IT_SOURCE(&st->hltdc, LTDC_IT_LI) != 0u)
    {
      irqstate_t flags;
      bool is_stopping;

      __HAL_LTDC_CLEAR_FLAG(&st->hltdc, LTDC_FLAG_LI);
      handled = true;

      flags = spin_lock_irqsave(&st->lock);
      is_stopping = st->stopping;
      if (st->fu_throttled)
        {
          st->fu_throttled = false;
          if (!st->stopping && st->scanning)
            {
              __HAL_LTDC_CLEAR_FLAG(&st->hltdc, LTDC_FLAG_FU);
              __HAL_LTDC_ENABLE_IT(&st->hltdc, LTDC_IT_FU);
            }
        }
      spin_unlock_irqrestore(&st->lock, flags);

      if (!is_stopping)
        {
          os_display_backend_on_vsync(&st->backend);
        }
    }

  if (handled)
    {
      /* Drain APB3 ICR write buffer before ISR exit to prevent spurious re-entry */
      __DSB();
    }
}

static void stm32h7_ltdc_er_isr(os_irq_listener *listener)
{
  stm32h7_ltdc_state *st =
      OS_CONTAINER_OF(listener, stm32h7_ltdc_state, er_irq_listener);
  irqstate_t flags;
  bool underrun;
  bool tx_err;
  bool is_stopping;

  flags = spin_lock_irqsave(&st->lock);
  underrun =
      (__HAL_LTDC_GET_FLAG(&st->hltdc, LTDC_FLAG_FU) != 0u) &&
      (__HAL_LTDC_GET_IT_SOURCE(&st->hltdc, LTDC_IT_FU) != 0u);
  tx_err =
      (__HAL_LTDC_GET_FLAG(&st->hltdc, LTDC_FLAG_TE) != 0u) &&
      (__HAL_LTDC_GET_IT_SOURCE(&st->hltdc, LTDC_IT_TE) != 0u);

  if (underrun)
    {
      __HAL_LTDC_CLEAR_FLAG(&st->hltdc, LTDC_FLAG_FU);
      /* Frame-throttle FIFO underrun IRQ until next LIF to avoid IRQ storm */
      __HAL_LTDC_DISABLE_IT(&st->hltdc, LTDC_IT_FU);
      st->fu_throttled = true;
    }

  if (tx_err)
    {
      __HAL_LTDC_CLEAR_FLAG(&st->hltdc, LTDC_FLAG_TE);
      __HAL_LTDC_DISABLE_IT(&st->hltdc, LTDC_IT_ALL);
      WRITE_REG(LTDC_LAYER(&st->hltdc, LTDC_LAYER_1)->CR, 0u);
      WRITE_REG(LTDC_LAYER(&st->hltdc, LTDC_LAYER_2)->CR, 0u);
      __HAL_LTDC_RELOAD_IMMEDIATE_CONFIG(&st->hltdc);
      __HAL_LTDC_DISABLE(&st->hltdc);

      st->layer_enabled_mask = 0u;
      st->pending_layer_mask = 0u;
      st->fu_throttled = false;
      st->scanning = false;
    }

  if (underrun || tx_err)
    {
      __DSB();
    }

  is_stopping = st->stopping;
  spin_unlock_irqrestore(&st->lock, flags);

  if ((underrun || tx_err) && !is_stopping)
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
      st->layer_enabled_mask = 0u;
      st->pending_layer_mask = 0u;
      st->fu_throttled = false;
      st->stopping = false;
      spin_unlock_irqrestore(&st->lock, flags);
      return OS_RESULT_OK;
    }

  should_vbr_stop = (READ_BIT(ltdc->GCR, LTDC_GCR_LTDCEN) != 0u) &&
                    ((st->layer_enabled_mask != 0u) ||
                     (st->pending_layer_mask != 0u) ||
                     (READ_BIT(ltdc->SRCR, LTDC_SRCR_VBR) != 0u)) &&
                    !os_typed_deadline_expired(deadline);
  if (should_vbr_stop)
    {
      __HAL_LTDC_DISABLE_IT(&st->hltdc, LTDC_IT_ALL);
      __DSB();
      __HAL_LTDC_CLEAR_FLAG(&st->hltdc, LTDC_FLAG_ALL);
      WRITE_REG(LTDC_LAYER(&st->hltdc, LTDC_LAYER_1)->CR, 0u);
      WRITE_REG(LTDC_LAYER(&st->hltdc, LTDC_LAYER_2)->CR, 0u);
      st->pending_layer_mask = 0u;
      st->stop_reload_done = false;
      if (HAL_LTDC_Reload(&st->hltdc, LTDC_RELOAD_VERTICAL_BLANKING) != HAL_OK)
        {
          should_vbr_stop = false;
        }
      __DSB();
    }
  spin_unlock_irqrestore(&st->lock, flags);

  /* Wait for graceful layer disable at vertical blanking if actively scanning */
  if (should_vbr_stop)
    {
      if (up_interrupt_context())
        {
          while (!st->stop_reload_done &&
                 READ_BIT(ltdc->SRCR, LTDC_SRCR_VBR) != 0u)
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
          while (!st->stop_reload_done &&
                 READ_BIT(ltdc->SRCR, LTDC_SRCR_VBR) != 0u)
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
                     (READ_BIT(ltdc->SRCR, LTDC_SRCR_VBR) == 0u);
    }

  /* Mask NVIC & peripheral interrupts before final stop */
  os_device_irq_disable(st->dev);

  flags = spin_lock_irqsave(&st->lock);
  __HAL_LTDC_DISABLE_IT(&st->hltdc, LTDC_IT_ALL);
  if (!graceful_vbr)
    {
      WRITE_REG(LTDC_LAYER(&st->hltdc, LTDC_LAYER_1)->CR, 0u);
      WRITE_REG(LTDC_LAYER(&st->hltdc, LTDC_LAYER_2)->CR, 0u);
      __HAL_LTDC_RELOAD_IMMEDIATE_CONFIG(&st->hltdc);
    }
  __HAL_LTDC_DISABLE(&st->hltdc);
  __DSB();
  spin_unlock_irqrestore(&st->lock, flags);

  /* Allow any in-flight 64B AXI read burst from SDRAM to retire cleanly */
  up_udelay(STM32H7_LTDC_AXI_DRAIN_US);

  flags = spin_lock_irqsave(&st->lock);
  __HAL_LTDC_CLEAR_FLAG(&st->hltdc, LTDC_FLAG_ALL);
  /* Clear clock_enabled under st->lock BEFORE disabling APB3 clock */
  st->clock_enabled = false;
  st->scanning = false;
  st->layer_enabled_mask = 0u;
  st->pending_layer_mask = 0u;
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

static os_result stm32h7_ltdc_validate_layer(os_display_backend *backend,
                                             const os_display_layer_hw *layer)
{
  const stm32h7_ltdc_state *st =
      OS_CONTAINER_OF(backend, stm32h7_ltdc_state, backend);

  if (!st->probed)
    {
      return LTDC_RES(OS_UNAVAILABLE);
    }

  return ltdc_resolve_layer_hw(st, layer, NULL);
}

static os_result stm32h7_ltdc_start_scanout(
    os_display_backend *backend,
    const os_display_layer_hw *initial_layers,
    uint32_t layer_count,
    uint32_t default_bg_rgb888)
{
  stm32h7_ltdc_state *st =
      OS_CONTAINER_OF(backend, stm32h7_ltdc_state, backend);
  const struct stm32h7_ltdc_driver_config *cfg = st->cfg;
  LTDC_TypeDef *ltdc = cfg->instance;
  ltdc_timings tm;
  irqstate_t flags;
  uint32_t i;
  uint32_t hal_layer;
  uint8_t seen_mask = 0u;
  uint8_t active_mask = 0u;
  os_result rc;

  if (!st->probed)
    {
      return LTDC_RES(OS_UNAVAILABLE);
    }

  if ((layer_count > 0u && initial_layers == NULL) ||
      layer_count > (uint32_t)cfg->max_layers)
    {
      return LTDC_RES(OS_INVALID_ARGUMENT);
    }

  /* Pass 1: Pre-validate all initial layers before touching hardware */
  for (i = 0u; i < layer_count; i++)
    {
      OS_TRY(ltdc_resolve_layer_hw(st, &initial_layers[i], NULL));
      if ((seen_mask & (uint8_t)(1u << initial_layers[i].layer_index)) != 0u)
        {
          return LTDC_RES(OS_INVALID_ARGUMENT);
        }
      seen_mask |= (uint8_t)(1u << initial_layers[i].layer_index);
    }

  OS_TRY(ensure_pll3r_configured(cfg));

  if (!st->clock_enabled)
    {
      OS_TRY(os_device_clock_enable(st->dev));
      flags = spin_lock_irqsave(&st->lock);
      st->clock_enabled = true;
      spin_unlock_irqrestore(&st->lock, flags);
    }

  /* Unavoidable supplement #2: Max LTDC AXI read QoS (no ST HAL/LL wrapper) */
  GPV->AXI_INI6_READ_QOS = STM32H7_LTDC_AXI_QOS_MAX;
  os_device_irq_disable(st->dev);
  ltdc_park_regs(st);
  ltdc_compute_timings(cfg, &tm);

  st->default_bg_rgb888 = default_bg_rgb888 & 0x00FFFFFFu;

  st->hltdc.Instance                = ltdc;
  __HAL_LTDC_RESET_HANDLE_STATE(&st->hltdc);
  st->hltdc.Lock                    = HAL_UNLOCKED;
  st->hltdc.ErrorCode               = HAL_LTDC_ERROR_NONE;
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
  st->hltdc.Init.Backcolor.Red      = (uint8_t)((st->default_bg_rgb888 >> 16u) & 0xFFu);
  st->hltdc.Init.Backcolor.Green    = (uint8_t)((st->default_bg_rgb888 >> 8u) & 0xFFu);
  st->hltdc.Init.Backcolor.Blue     = (uint8_t)(st->default_bg_rgb888 & 0xFFu);

  if (HAL_LTDC_Init(&st->hltdc) != HAL_OK)
    {
      rc = LTDC_RES(OS_IO_ERROR);
      goto err_clock_off;
    }

  /* Pause LTDCEN immediately so layers + LIPCR load cleanly before frame 0 */
  __HAL_LTDC_DISABLE(&st->hltdc);
  __HAL_LTDC_DISABLE_IT(&st->hltdc, LTDC_IT_ALL);

  /* Clear cold/warm-restart residual state on all hardware layers without RMW */
  for (hal_layer = LTDC_LAYER_1; hal_layer < MAX_LAYER; hal_layer++)
    {
      WRITE_REG(LTDC_LAYER(&st->hltdc, hal_layer)->CR, 0u);
    }

  /* Pass 2: Apply preloaded initial layers without reload */
  for (i = 0u; i < layer_count; i++)
    {
      rc = ltdc_apply_layer_noreload(st, &initial_layers[i]);
      if (rc.code != OS_OK)
        {
          goto err_clock_off;
        }
      if (initial_layers[i].surface != NULL)
        {
          active_mask |= (uint8_t)(1u << initial_layers[i].layer_index);
        }
    }

  /* Safe IMR while LTDCEN == 0 to latch initial layer / blanking state */
  __HAL_LTDC_RELOAD_IMMEDIATE_CONFIG(&st->hltdc);

  /* Line interrupt at active-end + 1 (first VFP line; <= TOTALH since vfp >= 1) */
  if (HAL_LTDC_ProgramLineEvent(&st->hltdc, tm.aah + 1u) != HAL_OK)
    {
      rc = LTDC_RES(OS_IO_ERROR);
      goto err_clock_off;
    }

  st->stopping = false;
  st->stop_reload_done = false;
  st->fu_throttled = false;
  st->layer_enabled_mask = active_mask;
  st->pending_layer_mask = active_mask;

  __HAL_LTDC_CLEAR_FLAG(&st->hltdc, LTDC_FLAG_ALL);
  __HAL_LTDC_ENABLE_IT(&st->hltdc, LTDC_IT_ALL);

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
  __HAL_LTDC_DISABLE_IT(&st->hltdc, LTDC_IT_ALL);
  __HAL_LTDC_DISABLE(&st->hltdc);
  st->layer_enabled_mask = 0u;
  st->pending_layer_mask = 0u;
  st->scanning = false;
  st->clock_enabled = false;
  spin_unlock_irqrestore(&st->lock, flags);
  os_device_clock_disable(st->dev);
  return rc;
}

static os_result stm32h7_ltdc_submit_layers(os_display_backend *backend,
                                            const os_display_layer_hw *layers,
                                            uint32_t layer_count)
{
  stm32h7_ltdc_state *st =
      OS_CONTAINER_OF(backend, stm32h7_ltdc_state, backend);
  irqstate_t flags;
  uint32_t i;
  uint8_t seen_mask = 0u;
  uint8_t next_mask;
  os_result rc;

  if (layers == NULL || layer_count == 0u ||
      layer_count > (uint32_t)st->cfg->max_layers)
    {
      return LTDC_RES(OS_INVALID_ARGUMENT);
    }

  /* Guard register writes against concurrent stop_scanout / clock gating */
  flags = spin_lock_irqsave(&st->lock);
  if (st->stopping || !st->scanning || !st->clock_enabled)
    {
      spin_unlock_irqrestore(&st->lock, flags);
      return LTDC_RES(OS_UNAVAILABLE);
    }

  /* Pass 1: Pre-validate ALL layers BEFORE mutating any shadow register */
  for (i = 0u; i < layer_count; i++)
    {
      rc = ltdc_resolve_layer_hw(st, &layers[i], NULL);
      if (rc.code != OS_OK)
        {
          spin_unlock_irqrestore(&st->lock, flags);
          return rc;
        }
      if ((seen_mask & (uint8_t)(1u << layers[i].layer_index)) != 0u)
        {
          spin_unlock_irqrestore(&st->lock, flags);
          return LTDC_RES(OS_INVALID_ARGUMENT);
        }
      seen_mask |= (uint8_t)(1u << layers[i].layer_index);
    }

  /* Pass 2: Program all touched layers without immediate reload.
   * NOTE: NEVER call os_display_backend_on_error() synchronously here because
   * display.c already holds session.lock; return OS_IO_ERROR directly instead.
   */
  next_mask = st->pending_layer_mask;
  for (i = 0u; i < layer_count; i++)
    {
      rc = ltdc_apply_layer_noreload(st, &layers[i]);
      if (rc.code != OS_OK)
        {
          spin_unlock_irqrestore(&st->lock, flags);
          return rc;
        }
      if (layers[i].surface != NULL)
        {
          next_mask |= (uint8_t)(1u << layers[i].layer_index);
        }
      else
        {
          next_mask &= (uint8_t)~(1u << layers[i].layer_index);
        }
    }

  /* Commit exclusively via vertical blanking reload (NEVER IMR during scanout!) */
  __HAL_LTDC_CLEAR_FLAG(&st->hltdc, LTDC_FLAG_RR);
  if (HAL_LTDC_Reload(&st->hltdc, LTDC_RELOAD_VERTICAL_BLANKING) != HAL_OK)
    {
      spin_unlock_irqrestore(&st->lock, flags);
      return LTDC_RES(OS_IO_ERROR);
    }

  /* Keep disabled layers marked in layer_enabled_mask until RRIF confirms
   * hardware reload completion so stop_scanout() always drains in-flight VBR.
   */
  st->pending_layer_mask = next_mask;
  st->layer_enabled_mask |= next_mask;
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
  .validate_layer = stm32h7_ltdc_validate_layer,
  .submit_layers  = stm32h7_ltdc_submit_layers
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
      cfg->max_layers == 0u || cfg->max_layers > MAX_LAYER ||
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
  if (cfg->max_layers >= 2u)
    {
      st->backend.info.caps |= OS_DISPLAY_CAP_OVERLAY |
                               OS_DISPLAY_CAP_COLOR_KEY;
    }
  st->backend.info.fb_align_bytes    = STM32H7_LTDC_FB_ALIGN_BYTES;
  st->backend.info.max_layers        = cfg->max_layers;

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
