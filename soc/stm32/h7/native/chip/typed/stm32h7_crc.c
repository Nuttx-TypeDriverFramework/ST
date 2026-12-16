/* STM32H7 Typed Hardware CRC Accelerator Driver
 * (OS_FAMILY_CRC = 23u, OS_DOMAIN_CRC = 16u)
 *
 * Silicon & Architecture Contract (designs/crc.md §4):
 *  - Shared identically by STM32H743 (RM0433) and STM32H723 (RM0468) with
 *    zero sub-series #ifdefs (CRC_BASE = 0x58024C00, AHB4 CRCEN bit 19).
 *  - 100% ST official HAL_CRC_* APIs & __HAL_CRC_* macros (zero raw register
 *    writes).
 *  - REV_OUT Invariant: OutputDataInversionMode is ALWAYS kept at
 *    CRC_OUTPUTDATA_INVERSION_DISABLE so DR/INIT/stream->state share the
 *    canonical un-reflected LFSR domain; os_crc_stream_finish() applies
 *    reflect_out & xor_out in O(1) lock-free.
 *  - Defense-in-depth guards against ST HAL stm32h7xx_hal_crc_ex.c:92,111
 *    bit-31 skip bug by validating (poly & 1u) != 0 && (poly & ~mask) == 0
 *    and masking init_state &= mask prior to every HAL call.
 *  - Zero static g_*[MAX_N] pools (OS_DRIVER_WITH_PRIV); zero large stack
 *    temporaries (hcrc.Init written in-place).
 */
#include <nuttx/config.h>
#include <nuttx/typed/backend/crc.h>
#include <nuttx/typed/crc.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_crc.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "stm32h7_res_helpers.h"
#include <stm32h7_cmsis.h>

#define STM32H7_CRC_WIDTH_MASK \
  (OS_CRC_WIDTH_BIT(7) | \
   OS_CRC_WIDTH_BIT(8) | \
   OS_CRC_WIDTH_BIT(16) | \
   OS_CRC_WIDTH_BIT(32))

#define STM32H7_CRC_CAPS \
  (OS_CRC_CAP_CUSTOM_POLY | \
   OS_CRC_CAP_CUSTOM_INIT | \
   OS_CRC_CAP_REFLECT_IN)

typedef struct stm32h7_crc_state
{
  os_crc_backend        backend;
  const os_device_desc *dev;
  CRC_HandleTypeDef     hcrc;
  uint32_t              last_poly;
  uint32_t              last_state;
  uint8_t               last_width;
  bool                  last_reflect_in;
  bool                  clock_enabled;
  bool                  hw_configured;
} stm32h7_crc_state;

_Static_assert(sizeof(stm32h7_crc_state) <= sizeof(stm32h7_crc_priv_storage),
               "stm32h7_crc_priv_storage too small for stm32h7_crc_state");
_Static_assert(_Alignof(stm32h7_crc_state) <= _Alignof(stm32h7_crc_priv_storage),
               "stm32h7_crc_priv_storage alignment insufficient");

static inline os_result crc_res(uint16_t code)
{
  return (os_result){ code, OS_DOMAIN_CRC, 0u, 0u };
}

static inline os_result crc_err(uint16_t code, os_crc_error_detail detail)
{
  return (os_result){ code, OS_DOMAIN_CRC, 0u, (uint32_t)detail };
}

#if defined(__has_builtin)
#  if __has_builtin(__builtin_bitreverse32)
#    define STM32H7_CRC_HAS_BUILTIN_BITREV 1
#  else
#    define STM32H7_CRC_HAS_BUILTIN_BITREV 0
#  endif
#else
#  define STM32H7_CRC_HAS_BUILTIN_BITREV 0
#endif

static inline uint32_t stm32h7_crc_bitrev32(uint32_t x)
{
#if defined(__arm__) || defined(__thumb__)
  return __RBIT(x);
#elif STM32H7_CRC_HAS_BUILTIN_BITREV
  return __builtin_bitreverse32(x);
#else
  x = ((x & UINT32_C(0x55555555)) << 1u) | ((x >> 1u) & UINT32_C(0x55555555));
  x = ((x & UINT32_C(0x33333333)) << 2u) | ((x >> 2u) & UINT32_C(0x33333333));
  x = ((x & UINT32_C(0x0F0F0F0F)) << 4u) | ((x >> 4u) & UINT32_C(0x0F0F0F0F));
  x = ((x & UINT32_C(0x00FF00FF)) << 8u) | ((x >> 8u) & UINT32_C(0x00FF00FF));
  return (x << 16u) | (x >> 16u);
#endif
}

static bool stm32h7_crc_map_width(uint8_t width_bits,
                                  uint32_t *out_poly_len,
                                  uint32_t *out_mask)
{
  switch (width_bits)
    {
      case 32u:
        *out_poly_len = CRC_POLYLENGTH_32B;
        *out_mask     = UINT32_MAX;
        return true;

      case 16u:
        *out_poly_len = CRC_POLYLENGTH_16B;
        *out_mask     = UINT32_C(0xFFFF);
        return true;

      case 8u:
        *out_poly_len = CRC_POLYLENGTH_8B;
        *out_mask     = UINT32_C(0xFF);
        return true;

      case 7u:
        *out_poly_len = CRC_POLYLENGTH_7B;
        *out_mask     = UINT32_C(0x7F);
        return true;

      default:
        return false;
    }
}

/* Shared handle init keeping REV_OUT strictly DISABLE (canonical LFSR domain). */
static HAL_StatusTypeDef crc_apply_init(CRC_HandleTypeDef *hcrc,
                                        uint32_t poly,
                                        uint32_t poly_len,
                                        uint32_t init_state,
                                        bool reflect_in)
{
  hcrc->Init.DefaultPolynomialUse    = DEFAULT_POLYNOMIAL_DISABLE;
  hcrc->Init.DefaultInitValueUse     = DEFAULT_INIT_VALUE_DISABLE;
  hcrc->Init.GeneratingPolynomial    = poly;
  hcrc->Init.CRCLength               = poly_len;
  hcrc->Init.InitValue               = init_state;
  hcrc->Init.InputDataInversionMode  = reflect_in
                                         ? CRC_INPUTDATA_INVERSION_BYTE
                                         : CRC_INPUTDATA_INVERSION_NONE;
  hcrc->Init.OutputDataInversionMode = CRC_OUTPUTDATA_INVERSION_DISABLE;
  hcrc->InputDataFormat              = CRC_INPUTDATA_FORMAT_BYTES;
  return HAL_CRC_Init(hcrc);
}

static os_result stm32h7_crc_session_open(os_crc_backend *backend)
{
  stm32h7_crc_state *st =
      OS_CONTAINER_OF(backend, stm32h7_crc_state, backend);

  OS_TRY(os_device_clock_enable(st->dev));
  st->clock_enabled        = true;
  st->hw_configured        = false;
  __HAL_CRC_RESET_HANDLE_STATE(&st->hcrc);
  st->hcrc.InputDataFormat = CRC_INPUTDATA_FORMAT_BYTES;
  return OS_RESULT_OK;
}

static void stm32h7_crc_session_close(os_crc_backend *backend)
{
  stm32h7_crc_state *st =
      OS_CONTAINER_OF(backend, stm32h7_crc_state, backend);

  if (st->clock_enabled)
    {
      (void)HAL_CRC_DeInit(&st->hcrc);
      os_device_clock_disable(st->dev);
      st->clock_enabled = false;
      st->hw_configured = false;
    }
}

static os_result stm32h7_crc_accumulate(os_crc_backend *backend,
                                        const os_crc_config *cfg,
                                        uint32_t init_state,
                                        const uint8_t *data,
                                        size_t len,
                                        uint32_t *out_state)
{
  stm32h7_crc_state *st;
  uint32_t poly_len = 0u;
  uint32_t mask = 0u;
  uint32_t dr;
  bool same_poly;

  if (backend == NULL || cfg == NULL || data == NULL ||
      len == 0u || len > (size_t)UINT32_MAX || out_state == NULL)
    {
      return crc_res(OS_INVALID_ARGUMENT);
    }

  st = OS_CONTAINER_OF(backend, stm32h7_crc_state, backend);
  if (!st->clock_enabled)
    {
      return crc_res(OS_UNAVAILABLE);
    }

  if (!stm32h7_crc_map_width(cfg->width_bits, &poly_len, &mask))
    {
      return crc_err(OS_UNSUPPORTED, OS_CRC_ERR_UNSUPPORTED_FEATURE);
    }

  /* Guard against ST HAL stm32h7xx_hal_crc_ex.c:92,111 bit-31 skip bug */
  if ((cfg->poly & 1u) == 0u)
    {
      return crc_err(OS_INVALID_ARGUMENT, OS_CRC_ERR_EVEN_POLY);
    }

  if ((cfg->poly & ~mask) != 0u)
    {
      return crc_err(OS_INVALID_ARGUMENT, OS_CRC_ERR_POLY_RANGE);
    }

  init_state &= mask;
  same_poly = st->hw_configured &&
              st->last_width == cfg->width_bits &&
              st->last_poly == cfg->poly &&
              st->last_reflect_in == cfg->reflect_in;

  if (same_poly && st->last_state == init_state)
    {
      /* Tier 1: same stream contiguous slice — zero register reconfig/reset */
      dr = HAL_CRC_Accumulate(&st->hcrc,
                              (uint32_t *)(uintptr_t)data,
                              (uint32_t)len);
    }
  else if (same_poly)
    {
      /* Tier 2: same polynomial/width/REV_IN, switched stream init state */
      st->hcrc.Init.InitValue = init_state;
      __HAL_CRC_INITIALCRCVALUE_CONFIG(&st->hcrc, init_state);
      dr = HAL_CRC_Calculate(&st->hcrc,
                             (uint32_t *)(uintptr_t)data,
                             (uint32_t)len);
    }
  else
    {
      /* Tier 3: reconfigure polynomial / width / REV_IN */
      if (crc_apply_init(&st->hcrc, cfg->poly, poly_len,
                         init_state, cfg->reflect_in) != HAL_OK)
        {
          __HAL_CRC_RESET_HANDLE_STATE(&st->hcrc);
          st->hw_configured = false;
          return crc_err(OS_IO_ERROR, OS_CRC_ERR_HW_FAILURE);
        }

      /* Always HAL_CRC_Calculate so CR.RESET loads INIT after CR changes */
      dr = HAL_CRC_Calculate(&st->hcrc,
                             (uint32_t *)(uintptr_t)data,
                             (uint32_t)len);
      st->last_width      = cfg->width_bits;
      st->last_poly       = cfg->poly;
      st->last_reflect_in = cfg->reflect_in;
      st->hw_configured   = true;
    }

  dr &= mask;
  st->last_state = dr;
  *out_state     = dr;
  return OS_RESULT_OK;
}

static const os_crc_backend_ops g_stm32h7_crc_ops =
{
  .session_open  = stm32h7_crc_session_open,
  .session_close = stm32h7_crc_session_close,
  .accumulate    = stm32h7_crc_accumulate
};

static os_result stm32h7_crc_probe_silicon(stm32h7_crc_state *st)
{
  static const uint8_t k_check[9] =
  {
    '1', '2', '3', '4', '5', '6', '7', '8', '9'
  };
  HAL_StatusTypeDef hal_rc;
  bool self_test_ok = false;

  OS_TRY(os_device_clock_enable(st->dev));

  __HAL_CRC_RESET_HANDLE_STATE(&st->hcrc);
  hal_rc = crc_apply_init(&st->hcrc, DEFAULT_CRC32_POLY, CRC_POLYLENGTH_32B,
                          DEFAULT_CRC_INITVALUE, true);
  if (hal_rc == HAL_OK)
    {
      uint32_t dr = HAL_CRC_Calculate(&st->hcrc,
                                      (uint32_t *)(uintptr_t)k_check,
                                      (uint32_t)sizeof(k_check));
      uint32_t crc32 = stm32h7_crc_bitrev32(dr) ^ UINT32_C(0xFFFFFFFF);
      self_test_ok = (crc32 == UINT32_C(0xCBF43926));
    }
  else
    {
      __HAL_CRC_RESET_HANDLE_STATE(&st->hcrc);
    }

  (void)HAL_CRC_DeInit(&st->hcrc);
  os_device_clock_disable(st->dev);

  if (hal_rc != HAL_OK || !self_test_ok)
    {
      return crc_err(OS_IO_ERROR, OS_CRC_ERR_HW_FAILURE);
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_crc_probe(
    const os_device_desc *dev,
    const struct stm32h7_crc_driver_config *cfg)
{
  stm32h7_crc_state *st;
  os_result rc;

  if (dev == NULL || cfg == NULL || dev->family != OS_FAMILY_CRC ||
      dev->family_config == NULL)
    {
      return crc_res(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return crc_res(OS_UNAVAILABLE);
    }

  if (cfg->instance != CRC)
    {
      return crc_res(OS_CONFIG_CONFLICT);
    }

  st = (stm32h7_crc_state *)(uintptr_t)dev->drv_priv;
  memset(st, 0, sizeof(*st));
  st->dev           = dev;
  /* Must assign Instance before any HAL_CRC_* call. */
  st->hcrc.Instance = cfg->instance;

  rc = stm32h7_crc_probe_silicon(st);
  if (rc.code != OS_OK)
    {
      memset(st, 0, sizeof(*st));
      return rc;
    }

  st->backend.ops               = &g_stm32h7_crc_ops;
  st->backend.info.width_mask   = STM32H7_CRC_WIDTH_MASK;
  st->backend.info.caps         = STM32H7_CRC_CAPS;
  st->backend.info.default_poly = DEFAULT_CRC32_POLY;
  st->backend.info.default_init = DEFAULT_CRC_INITVALUE;
  st->backend.info.clock_hz     = stm32h7_clock_rate_or_hclk_u32(dev);

  rc = os_crc_register_device(dev, &st->backend);
  if (rc.code != OS_OK)
    {
      memset(st, 0, sizeof(*st));
      return rc;
    }

  return OS_RESULT_OK;
}

static uintptr_t stm32h7_crc_exclusive_mmio(
    const struct stm32h7_crc_driver_config *cfg)
{
  return (uintptr_t)cfg->instance;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_crc_driver,
                       struct stm32h7_crc_driver_config,
                       stm32h7_crc_priv_storage,
                       stm32h7_crc_probe,
                       0u,
                       0u,
                       stm32h7_crc_exclusive_mmio);
