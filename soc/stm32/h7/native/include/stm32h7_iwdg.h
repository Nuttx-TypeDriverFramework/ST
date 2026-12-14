#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_IWDG_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_IWDG_H

#ifdef USE_HAL_DRIVER
#  include <arch/chip/stm32h7_variant.h>
#endif

#include <nuttx/typed/driver.h>
#include "stm32h7_wdt_timing.h"

#ifdef __cplusplus
extern "C" {
#endif

#define STM32H7_IWDG_LSI_TOLERANCE_PPM UINT32_C(70000)
#define STM32H7_IWDG_MAX_TICKS         UINT64_C(4096)
#define STM32H7_IWDG_WINDOW_OFF        UINT32_C(0x0FFF)
#define STM32H7_IWDG_PRESCALER_COUNT   7u

typedef struct stm32h7_iwdg_reg_plan
{
  uint32_t prescaler_div; /* 4, 8, 16, 32, 64, 128, or 256 */
  uint32_t reload;        /* IWDG_RLR value [0..0x0FFF] */
  uint32_t window;        /* IWDG_WINR value [0..0x0FFF], 0x0FFF = disabled */
  uint8_t  prescaler_idx; /* Index 0..6 mapping to IWDG_PRESCALER_4..256 */
} stm32h7_iwdg_reg_plan;

static inline const stm32h7_wdt_timing_spec *stm32h7_iwdg_timing_spec(void)
{
  static const uint32_t k_divs[STM32H7_IWDG_PRESCALER_COUNT] =
  {
    4u, 8u, 16u, 32u, 64u, 128u, 256u
  };
  static const stm32h7_wdt_timing_spec k_spec =
  {
    .divs                = k_divs,
    .div_count           = STM32H7_IWDG_PRESCALER_COUNT,
    .supports_pretimeout = false,
    .base_div            = UINT64_C(1),
    .min_ticks           = UINT64_C(1),
    .max_ticks           = STM32H7_IWDG_MAX_TICKS,
    .reload_base         = UINT32_C(0),
    .window_off          = STM32H7_IWDG_WINDOW_OFF
  };
  return &k_spec;
}

static inline bool stm32h7_iwdg_calc_bounds(uint32_t lsi_hz,
                                            uint32_t *out_min_us,
                                            uint32_t *out_max_us)
{
  return stm32h7_wdt_calc_bounds(stm32h7_iwdg_timing_spec(), lsi_hz,
                                 out_min_us, out_max_us);
}

static inline os_result stm32h7_iwdg_solve_timing(
    uint32_t lsi_hz,
    const os_wdt_config *cfg,
    stm32h7_iwdg_reg_plan *out_reg,
    os_wdt_hw_timing *out_timing)
{
  stm32h7_wdt_solved_reg solved;
  os_result rc;

  if (out_reg == NULL)
    {
      return stm32h7_wdt_err(OS_INVALID_ARGUMENT, (os_wdt_error_detail)0u);
    }

  rc = stm32h7_wdt_solve_timing(stm32h7_iwdg_timing_spec(), lsi_hz,
                                cfg, &solved, out_timing);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  out_reg->prescaler_idx = solved.prescaler_idx;
  out_reg->prescaler_div = solved.prescaler_div;
  out_reg->reload        = solved.reload_or_counter;
  out_reg->window        = solved.window;
  return OS_RESULT_OK;
}

#ifdef USE_HAL_DRIVER

struct stm32h7_iwdg_driver_config
{
  IWDG_TypeDef *instance;        /* IWDG1_BASE (0x58004800, CIntKind.UIntPtr) */
  bool          freeze_on_debug; /* Freeze counter on core debug halt */
};

typedef struct stm32h7_iwdg_priv_storage
{
  _Alignas(8) uint8_t opaque[96]; /* Guarded by _Static_assert in stm32h7_iwdg.c */
} stm32h7_iwdg_priv_storage;

OS_DRIVER_DECLARE(stm32h7_iwdg_driver, struct stm32h7_iwdg_driver_config);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_IWDG_H */
