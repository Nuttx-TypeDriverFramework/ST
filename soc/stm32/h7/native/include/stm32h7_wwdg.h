#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_WWDG_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_WWDG_H

#ifdef USE_HAL_DRIVER
#  include <arch/chip/stm32h7_variant.h>
#endif

#include <nuttx/typed/driver.h>
#include "stm32h7_wdt_timing.h"

#ifdef __cplusplus
extern "C" {
#endif

#define STM32H7_WWDG_BASE_DIV        UINT64_C(4096)
#define STM32H7_WWDG_MIN_TICKS       UINT64_C(2)
#define STM32H7_WWDG_MAX_TICKS       UINT64_C(64)
#define STM32H7_WWDG_COUNTER_BASE    UINT32_C(0x3F)
#define STM32H7_WWDG_WINDOW_OFF      UINT32_C(0x7F)
#define STM32H7_WWDG_PRESCALER_COUNT 8u

typedef struct stm32h7_wwdg_reg_plan
{
  uint32_t prescaler_div; /* 1, 2, 4, 8, 16, 32, 64, or 128 */
  uint32_t counter;       /* WWDG_CR.T value [0x41..0x7F] */
  uint32_t window;        /* WWDG_CFR.W value [0x40..0x7F], 0x7F = disabled */
  uint8_t  prescaler_idx; /* Index 0..7 mapping to WWDG_PRESCALER_1..128 */
  bool     ewi_enable;    /* True to arm Early Wakeup Interrupt */
} stm32h7_wwdg_reg_plan;

static inline const stm32h7_wdt_timing_spec *stm32h7_wwdg_timing_spec(void)
{
  static const uint32_t k_divs[STM32H7_WWDG_PRESCALER_COUNT] =
  {
    1u, 2u, 4u, 8u, 16u, 32u, 64u, 128u
  };
  static const stm32h7_wdt_timing_spec k_spec =
  {
    .divs                = k_divs,
    .div_count           = STM32H7_WWDG_PRESCALER_COUNT,
    .supports_pretimeout = true,
    .base_div            = STM32H7_WWDG_BASE_DIV,
    .min_ticks           = STM32H7_WWDG_MIN_TICKS,
    .max_ticks           = STM32H7_WWDG_MAX_TICKS,
    .reload_base         = STM32H7_WWDG_COUNTER_BASE + UINT32_C(1),
    .window_off          = STM32H7_WWDG_WINDOW_OFF
  };
  return &k_spec;
}

static inline bool stm32h7_wwdg_calc_bounds(uint32_t pclk3_hz,
                                            uint32_t *out_min_us,
                                            uint32_t *out_max_us)
{
  return stm32h7_wdt_calc_bounds(stm32h7_wwdg_timing_spec(), pclk3_hz,
                                 out_min_us, out_max_us);
}

static inline os_result stm32h7_wwdg_solve_timing(
    uint32_t pclk3_hz,
    const os_wdt_config *cfg,
    stm32h7_wwdg_reg_plan *out_reg,
    os_wdt_hw_timing *out_timing)
{
  stm32h7_wdt_solved_reg solved;
  os_result rc;

  if (out_reg == NULL)
    {
      return stm32h7_wdt_err(OS_INVALID_ARGUMENT, (os_wdt_error_detail)0u);
    }

  rc = stm32h7_wdt_solve_timing(stm32h7_wwdg_timing_spec(), pclk3_hz,
                                cfg, &solved, out_timing);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  out_reg->prescaler_idx = solved.prescaler_idx;
  out_reg->prescaler_div = solved.prescaler_div;
  out_reg->counter       = solved.reload_or_counter;
  out_reg->window        = solved.window;
  out_reg->ewi_enable    = solved.ewi_enable;
  return OS_RESULT_OK;
}

#ifdef USE_HAL_DRIVER

struct stm32h7_wwdg_driver_config
{
  WWDG_TypeDef *instance;        /* WWDG1_BASE (0x50003000, CIntKind.UIntPtr) */
  bool          freeze_on_debug; /* Freeze counter on core debug halt */
};

typedef struct stm32h7_wwdg_priv_storage
{
  _Alignas(8) uint8_t opaque[112]; /* Guarded by _Static_assert in stm32h7_wwdg.c */
} stm32h7_wwdg_priv_storage;

OS_DRIVER_DECLARE(stm32h7_wwdg_driver, struct stm32h7_wwdg_driver_config);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_WWDG_H */
