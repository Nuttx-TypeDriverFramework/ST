/* STM32H7 Typed DMA2D (Chrom-ART v2) 2D Graphics Accelerator Driver
 * (OS_FAMILY_GFX2D = 18u, OS_DOMAIN_GFX2D = 20u)
 *
 * Silicon & Architecture Contract (designs/gfx2d.md §5):
 *  - Shared identically by STM32H743 (RM0433 Rev V) and STM32H723 (RM0468)
 *    with zero sub-series #ifdefs.
 *  - 100% ST official HAL_DMA2D_* APIs, official __HAL_DMA2D_* macros, and
 *    read-only inline LL_DMA2D_Get* probe helpers (zero raw register writes).
 *  - Always programs DMA2D_LOM_BYTES so byte-granular line offsets (including
 *    64 B padded RGB888 strides where stride % 3 != 0) execute natively.
 *  - Probe verifies Chrom-ART v2 capabilities (LOM byte mode, MODE[2] fixed
 *    FG blend, and 16-bit 0xFFFF line offset) fail-closed before registration.
 *  - AXI INI5 stays at hardware reset QoS 0 (strictly below LTDC INI6 = 15),
 *    optionally throttled via declarative AMTCR dead_time_cycles (0..255).
 *  - Faulted session_close() invokes locked stm32h7_ll_bus_clock_control()
 *    pulse-reset FIRST so HAL_DMA2D_DeInit() never re-stalls for 1000 ms.
 *  - Strict lock hierarchy: family priv->lock < st->lock (released before
 *    calling os_gfx2d_backend_on_done()).
 *  - Zero static g_*[MAX_N] pools (OS_DRIVER_WITH_PRIV); zero large stack
 *    temporaries (Init and LayerCfg fields written in-place).
 */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/gfx2d.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/gfx2d.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/surface.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_dma2d.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_dma2d.h>

#define STM32H7_DMA2D_MAX_WIDTH       UINT16_C(16383)
#define STM32H7_DMA2D_MAX_HEIGHT      UINT16_C(65535)
#define STM32H7_DMA2D_MAX_LINE_OFFSET UINT32_C(65535)

#define STM32H7_DMA2D_ALL_FLAGS \
  (DMA2D_FLAG_TC | DMA2D_FLAG_TE | DMA2D_FLAG_CE | \
   DMA2D_FLAG_CTC | DMA2D_FLAG_CAE | DMA2D_FLAG_TW)

#define STM32H7_DMA2D_XFER_ITS \
  (DMA2D_IT_TC | DMA2D_IT_TE | DMA2D_IT_CE)

#define STM32H7_DMA2D_DST_FORMATS \
  (OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_RGB565) | \
   OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_RGB888) | \
   OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_XRGB8888) | \
   OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_ARGB8888) | \
   OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_ARGB1555) | \
   OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_ARGB4444) | \
   OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_BGR888) | \
   OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_XBGR8888) | \
   OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_ABGR8888))

#define STM32H7_DMA2D_SRC_FORMATS \
  (STM32H7_DMA2D_DST_FORMATS | OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_A8))

#define STM32H7_DMA2D_CAPS \
  (OS_GFX2D_CAP_FILL | \
   OS_GFX2D_CAP_FILL_BLEND | \
   OS_GFX2D_CAP_BLIT | \
   OS_GFX2D_CAP_PFC | \
   OS_GFX2D_CAP_BLEND | \
   OS_GFX2D_CAP_BLEND_BG | \
   OS_GFX2D_CAP_MASK_BLEND | \
   OS_GFX2D_CAP_ALPHA_MOD | \
   OS_GFX2D_CAP_BYTE_STRIDE)

typedef struct stm32h7_dma2d_state
{
  os_gfx2d_backend                          backend;
  os_irq_listener                           irq_listener;
  const os_device_desc                     *dev;
  const struct stm32h7_dma2d_driver_config *cfg;
  DMA2D_HandleTypeDef                       hdma2d;
  spinlock_t                                lock;
  bool                                      clock_enabled;
  bool                                      hw_active;
  bool                                      faulted;
} stm32h7_dma2d_state;

_Static_assert(sizeof(stm32h7_dma2d_state) <= sizeof(stm32h7_dma2d_priv_storage),
               "stm32h7_dma2d_priv_storage too small for stm32h7_dma2d_state");
_Static_assert(_Alignof(stm32h7_dma2d_state) <= _Alignof(stm32h7_dma2d_priv_storage),
               "stm32h7_dma2d_priv_storage alignment insufficient");

static inline os_result dma2d_res(uint16_t code)
{
  return (os_result){ code, OS_DOMAIN_GFX2D, 0u, 0u };
}

static inline os_result dma2d_err(uint16_t code, os_gfx2d_error_detail detail)
{
  return (os_result){ code, OS_DOMAIN_GFX2D, 0u, (uint32_t)detail };
}

static inline bool dma2d_addr_fits_u32(uintptr_t addr)
{
#if UINTPTR_MAX > UINT32_MAX
  return addr <= (uintptr_t)UINT32_MAX;
#else
  (void)addr;
  return true;
#endif
}

static inline bool dma2d_is_xrgb(os_pixel_format fmt)
{
  return fmt == OS_PIXEL_FMT_XRGB8888 || fmt == OS_PIXEL_FMT_XBGR8888;
}

static inline uint32_t dma2d_rb_swap(os_pixel_format fmt)
{
  return os_pixel_format_is_bgr(fmt) ? DMA2D_RB_SWAP : DMA2D_RB_REGULAR;
}

static bool dma2d_map_output_format(os_pixel_format fmt, uint32_t *out_cm)
{
  switch (fmt)
    {
      case OS_PIXEL_FMT_RGB565:
        *out_cm = DMA2D_OUTPUT_RGB565;
        return true;
      case OS_PIXEL_FMT_RGB888:
      case OS_PIXEL_FMT_BGR888:
        *out_cm = DMA2D_OUTPUT_RGB888;
        return true;
      case OS_PIXEL_FMT_XRGB8888:
      case OS_PIXEL_FMT_ARGB8888:
      case OS_PIXEL_FMT_XBGR8888:
      case OS_PIXEL_FMT_ABGR8888:
        *out_cm = DMA2D_OUTPUT_ARGB8888;
        return true;
      case OS_PIXEL_FMT_ARGB1555:
        *out_cm = DMA2D_OUTPUT_ARGB1555;
        return true;
      case OS_PIXEL_FMT_ARGB4444:
        *out_cm = DMA2D_OUTPUT_ARGB4444;
        return true;
      default:
        return false;
    }
}

static bool dma2d_map_input_color_format(os_pixel_format fmt, uint32_t *out_cm)
{
  switch (fmt)
    {
      case OS_PIXEL_FMT_RGB565:
        *out_cm = DMA2D_INPUT_RGB565;
        return true;
      case OS_PIXEL_FMT_RGB888:
      case OS_PIXEL_FMT_BGR888:
        *out_cm = DMA2D_INPUT_RGB888;
        return true;
      case OS_PIXEL_FMT_XRGB8888:
      case OS_PIXEL_FMT_ARGB8888:
      case OS_PIXEL_FMT_XBGR8888:
      case OS_PIXEL_FMT_ABGR8888:
        *out_cm = DMA2D_INPUT_ARGB8888;
        return true;
      case OS_PIXEL_FMT_ARGB1555:
        *out_cm = DMA2D_INPUT_ARGB1555;
        return true;
      case OS_PIXEL_FMT_ARGB4444:
        *out_cm = DMA2D_INPUT_ARGB4444;
        return true;
      default:
        return false;
    }
}

static bool dma2d_calc_line_offset(uint32_t stride_bytes,
                                   uint16_t width,
                                   os_pixel_format fmt,
                                   uint32_t *out_offset)
{
  uint32_t bpp = os_pixel_format_bpp(fmt);
  uint32_t row_bytes;
  uint32_t offset;

  if (bpp == 0u)
    {
      return false;
    }

  row_bytes = (uint32_t)width * bpp;
  if (stride_bytes < row_bytes)
    {
      return false;
    }

  offset = stride_bytes - row_bytes;
  if (offset > STM32H7_DMA2D_MAX_LINE_OFFSET)
    {
      return false;
    }

  *out_offset = offset;
  return true;
}

/* R2M bypasses the output PFC (OPFCCR.RBS is ignored in R2M per RM0433
 * §16.7.12): force X=0xFF for XRGB/XBGR and pre-swap R[23:16] <-> B[7:0]
 * for BGR formats before passing canonical 0xAARRGGBB into HAL_DMA2D_Start_IT.
 */
static uint32_t dma2d_pack_r2m_color(uint32_t color_argb8888,
                                     os_pixel_format dst_fmt)
{
  uint32_t c = color_argb8888;

  if (dma2d_is_xrgb(dst_fmt))
    {
      c |= UINT32_C(0xFF000000);
    }

  if (os_pixel_format_is_bgr(dst_fmt))
    {
      uint32_t r = (c >> 16u) & UINT32_C(0xFF);
      uint32_t b = c & UINT32_C(0xFF);
      c = (c & UINT32_C(0xFF00FF00)) | (b << 16u) | r;
    }

  return c;
}

static void dma2d_set_init_fields(DMA2D_HandleTypeDef *hdma2d,
                                  uint32_t mode,
                                  uint32_t color_mode,
                                  uint32_t output_offset,
                                  uint32_t rb_swap)
{
  hdma2d->Init.Mode           = mode;
  hdma2d->Init.ColorMode      = color_mode;
  hdma2d->Init.OutputOffset   = output_offset;
  hdma2d->Init.AlphaInverted  = DMA2D_REGULAR_ALPHA;
  hdma2d->Init.RedBlueSwap    = rb_swap;
  hdma2d->Init.BytesSwap      = DMA2D_BYTES_REGULAR;
  hdma2d->Init.LineOffsetMode = DMA2D_LOM_BYTES;
}

static void dma2d_cfg_raw_layer(DMA2D_LayerCfgTypeDef *layer,
                                uint32_t input_cm,
                                uint32_t input_offset)
{
  layer->InputOffset       = input_offset;
  layer->InputColorMode    = input_cm;
  layer->AlphaMode         = DMA2D_NO_MODIF_ALPHA;
  layer->InputAlpha        = UINT32_C(0x00);
  layer->AlphaInverted     = DMA2D_REGULAR_ALPHA;
  layer->RedBlueSwap       = DMA2D_RB_REGULAR;
  layer->ChromaSubSampling = DMA2D_NO_CSS;
}

static void dma2d_cfg_fixed_layer(DMA2D_LayerCfgTypeDef *layer,
                                  uint32_t alpha_u8)
{
  layer->InputOffset       = 0u;
  layer->InputColorMode    = DMA2D_INPUT_ARGB8888;
  layer->AlphaMode         = DMA2D_REPLACE_ALPHA;
  layer->InputAlpha        = alpha_u8 & UINT32_C(0xFF);
  layer->AlphaInverted     = DMA2D_REGULAR_ALPHA;
  layer->RedBlueSwap       = DMA2D_RB_REGULAR;
  layer->ChromaSubSampling = DMA2D_NO_CSS;
}

static void dma2d_cfg_color_layer(DMA2D_LayerCfgTypeDef *layer,
                                  os_pixel_format fmt,
                                  uint32_t input_cm,
                                  uint32_t input_offset,
                                  os_gfx2d_alpha_mode alpha_mode,
                                  uint8_t alpha,
                                  bool dst_is_xrgb)
{
  layer->InputOffset       = input_offset;
  layer->InputColorMode    = input_cm;
  layer->AlphaInverted     = DMA2D_REGULAR_ALPHA;
  layer->RedBlueSwap       = dma2d_rb_swap(fmt);
  layer->ChromaSubSampling = DMA2D_NO_CSS;

  if (dst_is_xrgb)
    {
      /* Check first so every PFC write into XRGB/XBGR normalizes X=0xFF. */
      layer->AlphaMode  = DMA2D_REPLACE_ALPHA;
      layer->InputAlpha = UINT32_C(0xFF);
    }
  else if (!os_pixel_format_has_alpha(fmt))
    {
      /* Opaque inputs (including XRGB/XBGR) must never use COMBINE_ALPHA so
       * undefined X bytes (e.g. 0x00) cannot multiply the pixel transparent.
       */
      layer->AlphaMode  = DMA2D_REPLACE_ALPHA;
      layer->InputAlpha = (alpha_mode == OS_GFX2D_ALPHA_PASSTHROUGH)
                            ? UINT32_C(0xFF)
                            : (uint32_t)alpha;
    }
  else if (alpha_mode == OS_GFX2D_ALPHA_REPLACE)
    {
      layer->AlphaMode  = DMA2D_REPLACE_ALPHA;
      layer->InputAlpha = (uint32_t)alpha;
    }
  else if (alpha_mode == OS_GFX2D_ALPHA_MULTIPLY)
    {
      layer->AlphaMode  = DMA2D_COMBINE_ALPHA;
      layer->InputAlpha = (uint32_t)alpha;
    }
  else
    {
      layer->AlphaMode  = DMA2D_NO_MODIF_ALPHA;
      layer->InputAlpha = UINT32_C(0x00);
    }
}

/* For DMA2D_INPUT_A8, HAL_DMA2D_ConfigLayer() encodes InputAlpha as 32-bit
 * 0xAARRGGBB (ALPHA in [31:24], ink RGB in [23:0] -> FGCOLR).
 */
static void dma2d_cfg_mask_layer(DMA2D_LayerCfgTypeDef *layer,
                                 uint32_t input_offset,
                                 uint32_t color_argb8888)
{
  uint32_t alpha_u8 = (color_argb8888 >> 24u) & UINT32_C(0xFF);

  layer->InputOffset       = input_offset;
  layer->InputColorMode    = DMA2D_INPUT_A8;
  layer->AlphaMode         = (alpha_u8 == UINT32_C(0xFF))
                               ? DMA2D_NO_MODIF_ALPHA
                               : DMA2D_COMBINE_ALPHA;
  layer->InputAlpha        = color_argb8888;
  layer->AlphaInverted     = DMA2D_REGULAR_ALPHA;
  layer->RedBlueSwap       = DMA2D_RB_REGULAR;
  layer->ChromaSubSampling = DMA2D_NO_CSS;
}

static void stm32h7_dma2d_on_hal_cplt(DMA2D_HandleTypeDef *hdma2d)
{
  stm32h7_dma2d_state *st =
      OS_CONTAINER_OF(hdma2d, stm32h7_dma2d_state, hdma2d);
  irqstate_t flags;
  bool notify;

  flags = spin_lock_irqsave(&st->lock);
  notify = st->hw_active;
  if (notify)
    {
      st->hw_active = false;
      __HAL_DMA2D_DISABLE_IT(hdma2d, STM32H7_DMA2D_XFER_ITS);
      __HAL_DMA2D_CLEAR_FLAG(hdma2d, STM32H7_DMA2D_ALL_FLAGS);
    }
  spin_unlock_irqrestore(&st->lock, flags);

  if (notify)
    {
      os_gfx2d_backend_on_done(&st->backend, OS_RESULT_OK);
    }
}

static void stm32h7_dma2d_on_hal_error(DMA2D_HandleTypeDef *hdma2d)
{
  stm32h7_dma2d_state *st =
      OS_CONTAINER_OF(hdma2d, stm32h7_dma2d_state, hdma2d);
  irqstate_t flags;
  os_gfx2d_error_detail detail = OS_GFX2D_ERR_BUS_ERROR;
  bool notify;

  flags = spin_lock_irqsave(&st->lock);
  notify = st->hw_active;
  if (notify)
    {
      uint32_t hal_err = HAL_DMA2D_GetError(hdma2d);
      st->hw_active = false;
      __HAL_DMA2D_DISABLE_IT(hdma2d, STM32H7_DMA2D_XFER_ITS);
      __HAL_DMA2D_CLEAR_FLAG(hdma2d, STM32H7_DMA2D_ALL_FLAGS);
      if ((hal_err & HAL_DMA2D_ERROR_CE) != 0u &&
          (hal_err & HAL_DMA2D_ERROR_TE) == 0u)
        {
          detail = OS_GFX2D_ERR_CONFIG_ERROR;
        }
    }
  spin_unlock_irqrestore(&st->lock, flags);

  if (notify)
    {
      os_gfx2d_backend_on_done(&st->backend, dma2d_err(OS_IO_ERROR, detail));
    }
}

static void stm32h7_dma2d_isr(os_irq_listener *listener)
{
  stm32h7_dma2d_state *st =
      OS_CONTAINER_OF(listener, stm32h7_dma2d_state, irq_listener);

  if (!st->clock_enabled)
    {
      return;
    }

  HAL_DMA2D_IRQHandler(&st->hdma2d);
  /* ARM AN321 §4.2: ensure posted IFCR write completes before IRQ exit. */
  __DSB();
}

static os_result stm32h7_dma2d_session_open(os_gfx2d_backend *backend)
{
  stm32h7_dma2d_state *st =
      OS_CONTAINER_OF(backend, stm32h7_dma2d_state, backend);
  HAL_StatusTypeDef hal_rc;
  os_result rc;
  irqstate_t flags;

  if (st->clock_enabled)
    {
      return OS_RESULT_OK;
    }

  OS_TRY(os_device_clock_enable(st->dev));

  flags = spin_lock_irqsave(&st->lock);
  st->clock_enabled = true;
  st->hw_active     = false;
  st->faulted       = false;
  spin_unlock_irqrestore(&st->lock, flags);

  __HAL_DMA2D_RESET_HANDLE_STATE(&st->hdma2d);
  dma2d_set_init_fields(&st->hdma2d,
                        DMA2D_M2M,
                        DMA2D_OUTPUT_ARGB8888,
                        0u,
                        DMA2D_RB_REGULAR);
  hal_rc = HAL_DMA2D_Init(&st->hdma2d);
  if (hal_rc != HAL_OK)
    {
      rc = dma2d_res(OS_IO_ERROR);
      goto err_rollback;
    }

  st->hdma2d.XferCpltCallback  = stm32h7_dma2d_on_hal_cplt;
  st->hdma2d.XferErrorCallback = stm32h7_dma2d_on_hal_error;

  /* Unconditionally program AMTCR so dead-time state is deterministic across
   * sessions and post-fault RCC resets.
   */
  if (st->cfg->dead_time_cycles > 0u)
    {
      if (HAL_DMA2D_ConfigDeadTime(&st->hdma2d,
                                   st->cfg->dead_time_cycles) != HAL_OK ||
          HAL_DMA2D_EnableDeadTime(&st->hdma2d) != HAL_OK)
        {
          rc = dma2d_res(OS_IO_ERROR);
          goto err_rollback;
        }
    }
  else
    {
      if (HAL_DMA2D_ConfigDeadTime(&st->hdma2d, 0u) != HAL_OK ||
          HAL_DMA2D_DisableDeadTime(&st->hdma2d) != HAL_OK)
        {
          rc = dma2d_res(OS_IO_ERROR);
          goto err_rollback;
        }
    }

  __HAL_DMA2D_CLEAR_FLAG(&st->hdma2d, STM32H7_DMA2D_ALL_FLAGS);
  rc = os_device_irq_enable(st->dev);
  if (rc.code != OS_OK)
    {
      goto err_rollback;
    }

  return OS_RESULT_OK;

err_rollback:
  (void)HAL_DMA2D_DeInit(&st->hdma2d);
  os_device_clock_disable(st->dev);
  flags = spin_lock_irqsave(&st->lock);
  st->clock_enabled = false;
  st->hw_active     = false;
  spin_unlock_irqrestore(&st->lock, flags);
  return rc;
}

static void stm32h7_dma2d_session_close(os_gfx2d_backend *backend)
{
  stm32h7_dma2d_state *st =
      OS_CONTAINER_OF(backend, stm32h7_dma2d_state, backend);
  irqstate_t flags;
  bool was_faulted;

  if (!st->clock_enabled)
    {
      return;
    }

  os_device_irq_disable(st->dev);

  flags = spin_lock_irqsave(&st->lock);
  st->hw_active = false;
  was_faulted   = st->faulted;
  st->faulted   = false;
  spin_unlock_irqrestore(&st->lock, flags);

  if (was_faulted)
    {
      /* Pulse-reset via the chip-wide locked RCC helper BEFORE DeInit so a
       * latched CR.START bit is cleared immediately without triggering a
       * second 1000 ms HAL_DMA2D_Abort() stall inside HAL_DMA2D_DeInit().
       */
      (void)stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_AHB3_GRP1,
                                         LL_AHB3_GRP1_PERIPH_DMA2D,
                                         true, true);
      __DSB();
    }

  (void)HAL_DMA2D_DeInit(&st->hdma2d);
  os_device_clock_disable(st->dev);

  flags = spin_lock_irqsave(&st->lock);
  st->clock_enabled = false;
  spin_unlock_irqrestore(&st->lock, flags);
}

static os_result dma2d_prep_input(uintptr_t addr,
                                  uint32_t stride_bytes,
                                  uint16_t width,
                                  os_pixel_format fmt,
                                  bool expect_a8,
                                  uint32_t *out_cm,
                                  uint32_t *out_off)
{
  if (!dma2d_addr_fits_u32(addr))
    {
      return dma2d_err(OS_INVALID_ARGUMENT, OS_GFX2D_ERR_INVALID_GEOMETRY);
    }

  if (expect_a8)
    {
      if (fmt != OS_PIXEL_FMT_A8)
        {
          return dma2d_err(OS_UNSUPPORTED, OS_GFX2D_ERR_FORMAT_MISMATCH);
        }
      *out_cm = DMA2D_INPUT_A8;
    }
  else if (!dma2d_map_input_color_format(fmt, out_cm))
    {
      return dma2d_err(OS_UNSUPPORTED, OS_GFX2D_ERR_FORMAT_MISMATCH);
    }

  if (!dma2d_calc_line_offset(stride_bytes, width, fmt, out_off))
    {
      return dma2d_err(OS_INVALID_ARGUMENT, OS_GFX2D_ERR_STRIDE_OVERFLOW);
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_dma2d_start(os_gfx2d_backend *backend,
                                     const os_gfx2d_hw_op *op)
{
  stm32h7_dma2d_state *st =
      OS_CONTAINER_OF(backend, stm32h7_dma2d_state, backend);
  os_pixel_format dst_fmt;
  os_pixel_format fg_fmt;
  os_pixel_format bg_fmt;
  uint32_t dst_cm = 0u;
  uint32_t fg_cm = 0u;
  uint32_t bg_cm = 0u;
  uint32_t dst_off = 0u;
  uint32_t fg_off = 0u;
  uint32_t bg_off = 0u;
  uint32_t color_alpha;
  uint32_t mode = DMA2D_R2M;
  uint32_t out_rb_swap = DMA2D_RB_REGULAR;
  uint32_t src1 = 0u;
  uint32_t src2 = 0u;
  bool cfg_fg = false;
  bool cfg_bg = false;
  bool use_blend = false;
  HAL_StatusTypeDef hal_rc;
  irqstate_t flags;

  if (op == NULL ||
      op->width == 0u || op->width > STM32H7_DMA2D_MAX_WIDTH ||
      op->height == 0u ||
      !dma2d_addr_fits_u32(op->dst_addr))
    {
      return dma2d_err(OS_INVALID_ARGUMENT, OS_GFX2D_ERR_INVALID_GEOMETRY);
    }

  dst_fmt = (os_pixel_format)op->dst_format;
  fg_fmt  = (os_pixel_format)op->fg_format;
  bg_fmt  = (os_pixel_format)op->bg_format;
  if (!dma2d_map_output_format(dst_fmt, &dst_cm))
    {
      return dma2d_err(OS_UNSUPPORTED, OS_GFX2D_ERR_FORMAT_MISMATCH);
    }

  if (!dma2d_calc_line_offset(op->dst_stride_bytes, op->width, dst_fmt,
                              &dst_off))
    {
      return dma2d_err(OS_INVALID_ARGUMENT, OS_GFX2D_ERR_STRIDE_OVERFLOW);
    }

  color_alpha = (op->color_argb8888 >> 24u) & UINT32_C(0xFF);

  switch ((os_gfx2d_op)op->op)
    {
      case OS_GFX2D_OP_FILL:
        src1 = dma2d_pack_r2m_color(op->color_argb8888, dst_fmt);
        break;

      case OS_GFX2D_OP_FILL_BLEND:
        if (color_alpha == UINT32_C(0xFF))
          {
            /* Fast path: opaque SrcOver equals R2M with zero BG read BW. */
            src1 = dma2d_pack_r2m_color(op->color_argb8888, dst_fmt);
          }
        else
          {
            OS_TRY(dma2d_prep_input(op->bg_addr, op->bg_stride_bytes,
                                    op->width, bg_fmt, false,
                                    &bg_cm, &bg_off));
            mode        = DMA2D_M2M_BLEND_FG;
            out_rb_swap = dma2d_rb_swap(dst_fmt);
            cfg_fg      = true;
            cfg_bg      = true;
            use_blend   = true;
            src1        = op->color_argb8888 & UINT32_C(0x00FFFFFF);
            src2        = (uint32_t)op->bg_addr;
          }
        break;

      case OS_GFX2D_OP_BLIT:
        if (op->fg_alpha_mode > (uint8_t)OS_GFX2D_ALPHA_MULTIPLY)
          {
            return dma2d_err(OS_INVALID_ARGUMENT,
                             OS_GFX2D_ERR_CONFIG_ERROR);
          }
        OS_TRY(dma2d_prep_input(op->fg_addr, op->fg_stride_bytes,
                                op->width, fg_fmt, false,
                                &fg_cm, &fg_off));
        cfg_fg = true;
        src1   = (uint32_t)op->fg_addr;
        if (fg_fmt == dst_fmt &&
            op->fg_alpha_mode == (uint8_t)OS_GFX2D_ALPHA_PASSTHROUGH)
          {
            mode        = DMA2D_M2M;
            out_rb_swap = DMA2D_RB_REGULAR;
          }
        else
          {
            mode        = DMA2D_M2M_PFC;
            out_rb_swap = dma2d_rb_swap(dst_fmt);
          }
        break;

      case OS_GFX2D_OP_BLEND:
        if (op->fg_alpha_mode > (uint8_t)OS_GFX2D_ALPHA_MULTIPLY)
          {
            return dma2d_err(OS_INVALID_ARGUMENT,
                             OS_GFX2D_ERR_CONFIG_ERROR);
          }
        OS_TRY(dma2d_prep_input(op->fg_addr, op->fg_stride_bytes,
                                op->width, fg_fmt, false,
                                &fg_cm, &fg_off));
        OS_TRY(dma2d_prep_input(op->bg_addr, op->bg_stride_bytes,
                                op->width, bg_fmt, false,
                                &bg_cm, &bg_off));
        mode        = DMA2D_M2M_BLEND;
        out_rb_swap = dma2d_rb_swap(dst_fmt);
        cfg_fg      = true;
        cfg_bg      = true;
        use_blend   = true;
        src1        = (uint32_t)op->fg_addr;
        src2        = (uint32_t)op->bg_addr;
        break;

      case OS_GFX2D_OP_BLEND_BG:
        if (op->fg_alpha_mode > (uint8_t)OS_GFX2D_ALPHA_MULTIPLY)
          {
            return dma2d_err(OS_INVALID_ARGUMENT,
                             OS_GFX2D_ERR_CONFIG_ERROR);
          }
        OS_TRY(dma2d_prep_input(op->fg_addr, op->fg_stride_bytes,
                                op->width, fg_fmt, false,
                                &fg_cm, &fg_off));
        mode        = DMA2D_M2M_BLEND_BG;
        out_rb_swap = dma2d_rb_swap(dst_fmt);
        cfg_fg      = true;
        cfg_bg      = true;
        use_blend   = true;
        src1        = (uint32_t)op->fg_addr;
        src2        = op->color_argb8888 & UINT32_C(0x00FFFFFF);
        break;

      case OS_GFX2D_OP_MASK_BLEND:
        OS_TRY(dma2d_prep_input(op->fg_addr, op->fg_stride_bytes,
                                op->width, fg_fmt, true,
                                &fg_cm, &fg_off));
        OS_TRY(dma2d_prep_input(op->bg_addr, op->bg_stride_bytes,
                                op->width, bg_fmt, false,
                                &bg_cm, &bg_off));
        mode        = DMA2D_M2M_BLEND;
        out_rb_swap = dma2d_rb_swap(dst_fmt);
        cfg_fg      = true;
        cfg_bg      = true;
        use_blend   = true;
        src1        = (uint32_t)op->fg_addr;
        src2        = (uint32_t)op->bg_addr;
        break;

      default:
        return dma2d_err(OS_INVALID_ARGUMENT, OS_GFX2D_ERR_INVALID_OP);
    }

  flags = spin_lock_irqsave(&st->lock);
  if (!st->clock_enabled)
    {
      spin_unlock_irqrestore(&st->lock, flags);
      return dma2d_res(OS_UNAVAILABLE);
    }

  if (st->faulted)
    {
      spin_unlock_irqrestore(&st->lock, flags);
      return dma2d_err(OS_IO_ERROR, OS_GFX2D_ERR_ABORT_TIMEOUT);
    }

  if (st->hw_active)
    {
      spin_unlock_irqrestore(&st->lock, flags);
      return dma2d_res(OS_BUSY);
    }

  dma2d_set_init_fields(&st->hdma2d, mode, dst_cm, dst_off, out_rb_swap);
  hal_rc = HAL_DMA2D_Init(&st->hdma2d);

  if (hal_rc == HAL_OK && cfg_fg)
    {
      DMA2D_LayerCfgTypeDef *fg =
          &st->hdma2d.LayerCfg[DMA2D_FOREGROUND_LAYER];

      if (mode == DMA2D_M2M)
        {
          dma2d_cfg_raw_layer(fg, fg_cm, fg_off);
        }
      else if (mode == DMA2D_M2M_BLEND_FG)
        {
          dma2d_cfg_fixed_layer(fg, color_alpha);
        }
      else if ((os_gfx2d_op)op->op == OS_GFX2D_OP_MASK_BLEND)
        {
          dma2d_cfg_mask_layer(fg, fg_off, op->color_argb8888);
        }
      else
        {
          bool pfc_to_xrgb = (mode == DMA2D_M2M_PFC) && dma2d_is_xrgb(dst_fmt);
          dma2d_cfg_color_layer(fg, fg_fmt, fg_cm, fg_off,
                                (os_gfx2d_alpha_mode)op->fg_alpha_mode,
                                op->fg_alpha, pfc_to_xrgb);
        }

      hal_rc = HAL_DMA2D_ConfigLayer(&st->hdma2d, DMA2D_FOREGROUND_LAYER);
    }

  if (hal_rc == HAL_OK && cfg_bg)
    {
      DMA2D_LayerCfgTypeDef *bg =
          &st->hdma2d.LayerCfg[DMA2D_BACKGROUND_LAYER];

      if (mode == DMA2D_M2M_BLEND_BG)
        {
          dma2d_cfg_fixed_layer(bg, color_alpha);
        }
      else
        {
          dma2d_cfg_color_layer(bg, bg_fmt, bg_cm, bg_off,
                                OS_GFX2D_ALPHA_PASSTHROUGH,
                                UINT8_C(0xFF), false);
        }

      hal_rc = HAL_DMA2D_ConfigLayer(&st->hdma2d, DMA2D_BACKGROUND_LAYER);
    }

  if (hal_rc != HAL_OK)
    {
      spin_unlock_irqrestore(&st->lock, flags);
      return dma2d_err(OS_IO_ERROR, OS_GFX2D_ERR_CONFIG_ERROR);
    }

  __HAL_DMA2D_CLEAR_FLAG(&st->hdma2d, STM32H7_DMA2D_ALL_FLAGS);
  st->hw_active = true;
  hal_rc = use_blend
             ? HAL_DMA2D_BlendingStart_IT(&st->hdma2d,
                                          src1,
                                          src2,
                                          (uint32_t)op->dst_addr,
                                          (uint32_t)op->width,
                                          (uint32_t)op->height)
             : HAL_DMA2D_Start_IT(&st->hdma2d,
                                  src1,
                                  (uint32_t)op->dst_addr,
                                  (uint32_t)op->width,
                                  (uint32_t)op->height);
  if (hal_rc != HAL_OK)
    {
      st->hw_active = false;
      __HAL_DMA2D_DISABLE_IT(&st->hdma2d, STM32H7_DMA2D_XFER_ITS);
      __HAL_DMA2D_CLEAR_FLAG(&st->hdma2d, STM32H7_DMA2D_ALL_FLAGS);
      spin_unlock_irqrestore(&st->lock, flags);
      return dma2d_err(OS_IO_ERROR, OS_GFX2D_ERR_CONFIG_ERROR);
    }

  spin_unlock_irqrestore(&st->lock, flags);
  return dma2d_res(OS_PENDING);
}

static os_result stm32h7_dma2d_abort_hw(os_gfx2d_backend *backend)
{
  stm32h7_dma2d_state *st =
      OS_CONTAINER_OF(backend, stm32h7_dma2d_state, backend);
  HAL_StatusTypeDef hal_rc;
  irqstate_t flags;

  flags = spin_lock_irqsave(&st->lock);
  if (!st->clock_enabled)
    {
      st->hw_active = false;
      spin_unlock_irqrestore(&st->lock, flags);
      return OS_RESULT_OK;
    }

  st->hw_active = false;
  __HAL_DMA2D_DISABLE_IT(&st->hdma2d, STM32H7_DMA2D_XFER_ITS);
  spin_unlock_irqrestore(&st->lock, flags);

  /* Thread context only, no spinlock held, IRQs enabled (polls <= 1000 ms). */
  hal_rc = HAL_DMA2D_Abort(&st->hdma2d);
  __HAL_DMA2D_CLEAR_FLAG(&st->hdma2d, STM32H7_DMA2D_ALL_FLAGS);
  __DSB();

  if (hal_rc != HAL_OK)
    {
      flags = spin_lock_irqsave(&st->lock);
      st->faulted   = true;
      st->hw_active = false;
      spin_unlock_irqrestore(&st->lock, flags);
      return (hal_rc == HAL_TIMEOUT)
               ? dma2d_err(OS_TIMEOUT, OS_GFX2D_ERR_ABORT_TIMEOUT)
               : dma2d_res(OS_IO_ERROR);
    }

  return OS_RESULT_OK;
}

static const os_gfx2d_backend_ops g_stm32h7_dma2d_ops =
{
  .session_open  = stm32h7_dma2d_session_open,
  .session_close = stm32h7_dma2d_session_close,
  .start         = stm32h7_dma2d_start,
  .abort_hw      = stm32h7_dma2d_abort_hw
};

/* Fail-closed Chrom-ART v2 probe: rejects pre-Rev-V silicon lacking byte line
 * offset mode (CR.LOM), MODE[2] fixed-color FG blend, or 16-bit 0xFFFF LO.
 */
static os_result stm32h7_dma2d_probe_silicon(stm32h7_dma2d_state *st)
{
  DMA2D_TypeDef *inst = st->cfg->instance;
  HAL_StatusTypeDef hal_rc;
  bool rev_v_ok = false;

  OS_TRY(os_device_clock_enable(st->dev));

  __HAL_DMA2D_RESET_HANDLE_STATE(&st->hdma2d);
  dma2d_set_init_fields(&st->hdma2d,
                        DMA2D_M2M_BLEND_FG,
                        DMA2D_OUTPUT_ARGB8888,
                        STM32H7_DMA2D_MAX_LINE_OFFSET,
                        DMA2D_RB_REGULAR);
  hal_rc = HAL_DMA2D_Init(&st->hdma2d);
  if (hal_rc == HAL_OK)
    {
      rev_v_ok =
        (LL_DMA2D_GetLineOffsetMode(inst) == LL_DMA2D_LINE_OFFSET_BYTES) &&
        (LL_DMA2D_GetMode(inst) == LL_DMA2D_MODE_M2M_BLEND_FIXED_COLOR_FG) &&
        (LL_DMA2D_GetLineOffset(inst) == STM32H7_DMA2D_MAX_LINE_OFFSET);
    }

  (void)HAL_DMA2D_DeInit(&st->hdma2d);
  os_device_clock_disable(st->dev);

  if (hal_rc != HAL_OK)
    {
      return dma2d_res(OS_IO_ERROR);
    }

  return rev_v_ok ? OS_RESULT_OK : dma2d_res(OS_UNSUPPORTED);
}

static os_result stm32h7_dma2d_probe(
    const os_device_desc *dev,
    const struct stm32h7_dma2d_driver_config *cfg)
{
  stm32h7_dma2d_state *st;
  uint64_t hz = 0u;
  os_result rc;

  if (dev == NULL || cfg == NULL || dev->family != OS_FAMILY_GFX2D ||
      dev->family_config == NULL)
    {
      return dma2d_res(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return dma2d_res(OS_UNAVAILABLE);
    }

  if (cfg->instance != DMA2D ||
      cfg->dma_master_id != STM32H7_DMA2D_MASTER_ID ||
      cfg->dma_master_id >= 64u)
    {
      return dma2d_res(OS_CONFIG_CONFLICT);
    }

  st = (stm32h7_dma2d_state *)(uintptr_t)dev->drv_priv;
  memset(st, 0, sizeof(*st));
  st->lock                = SP_UNLOCKED;
  st->dev                 = dev;
  st->cfg                 = cfg;
  /* Must assign Instance before any HAL_DMA2D_* call. */
  st->hdma2d.Instance     = cfg->instance;
  st->irq_listener.on_irq = stm32h7_dma2d_isr;

  rc = stm32h7_dma2d_probe_silicon(st);
  if (rc.code != OS_OK)
    {
      memset(st, 0, sizeof(*st));
      return rc;
    }

  st->hdma2d.XferCpltCallback  = stm32h7_dma2d_on_hal_cplt;
  st->hdma2d.XferErrorCallback = stm32h7_dma2d_on_hal_error;

  /* Keep AXI INI5 at hardware reset QoS 0 (below LTDC INI6 = 15). */
  if (os_device_clock_rate_hz(dev, 0u, &hz).code != OS_OK || hz == 0u)
    {
      hz = (uint64_t)HAL_RCC_GetHCLKFreq();
    }

  rc = os_device_irq_attach(dev, 0u, &st->irq_listener);
  if (rc.code != OS_OK)
    {
      memset(st, 0, sizeof(*st));
      return rc;
    }

  st->backend.ops                        = &g_stm32h7_dma2d_ops;
  st->backend.dma_master_id              = (uint8_t)cfg->dma_master_id;
  st->backend.info.caps                  = STM32H7_DMA2D_CAPS;
  st->backend.info.supported_src_formats = STM32H7_DMA2D_SRC_FORMATS;
  st->backend.info.supported_dst_formats = STM32H7_DMA2D_DST_FORMATS;
  st->backend.info.clock_hz              = (hz > (uint64_t)UINT32_MAX)
                                             ? UINT32_MAX
                                             : (uint32_t)hz;
  st->backend.info.max_line_offset_bytes = STM32H7_DMA2D_MAX_LINE_OFFSET;
  st->backend.info.max_width             = STM32H7_DMA2D_MAX_WIDTH;
  st->backend.info.max_height            = STM32H7_DMA2D_MAX_HEIGHT;
  st->backend.info.surface_align_bytes   = 1u;
  st->backend.info.src_align_bytes       = 1u;

  rc = os_gfx2d_register_device(dev, &st->backend);
  if (rc.code != OS_OK)
    {
      (void)os_device_irq_detach(dev, 0u);
      memset(st, 0, sizeof(*st));
      return rc;
    }

  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_dma2d_driver,
                    struct stm32h7_dma2d_driver_config,
                    stm32h7_dma2d_priv_storage,
                    stm32h7_dma2d_probe);
