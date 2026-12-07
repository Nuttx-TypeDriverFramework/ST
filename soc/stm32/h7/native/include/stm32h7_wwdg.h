#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_WWDG_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_WWDG_H

#ifdef USE_HAL_DRIVER
#  include <arch/chip/stm32h7_variant.h>
#endif

#include <nuttx/typed/backend/wdt.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/types.h>
#include <nuttx/typed/wdt.h>
#include <stdbool.h>
#include <stdint.h>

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

static inline bool stm32h7_wwdg_calc_bounds(uint32_t pclk3_hz,
                                            uint32_t *out_min_us,
                                            uint32_t *out_max_us)
{
  uint64_t min_u64;
  uint64_t max_u64;

  if (pclk3_hz == 0u || out_min_us == NULL || out_max_us == NULL)
    {
      return false;
    }

  min_u64 = (STM32H7_WWDG_MIN_TICKS * STM32H7_WWDG_BASE_DIV *
             UINT64_C(1000000)) / (uint64_t)pclk3_hz;
  if (min_u64 == 0u)
    {
      min_u64 = 1u;
    }

  max_u64 = (STM32H7_WWDG_MAX_TICKS * STM32H7_WWDG_BASE_DIV *
             UINT64_C(128) * UINT64_C(1000000)) / (uint64_t)pclk3_hz;
  if (max_u64 > (uint64_t)UINT32_MAX)
    {
      max_u64 = (uint64_t)UINT32_MAX;
    }

  if (min_u64 > max_u64)
    {
      return false;
    }

  *out_min_us = (uint32_t)min_u64;
  *out_max_us = (uint32_t)max_u64;
  return true;
}

static inline os_result stm32h7_wwdg_solve_timing(
  uint32_t pclk3_hz,
  const os_wdt_config *cfg,
  stm32h7_wwdg_reg_plan *out_reg,
  os_wdt_hw_timing *out_timing)
{
  static const uint32_t k_divs[STM32H7_WWDG_PRESCALER_COUNT] =
  {
    1u, 2u, 4u, 8u, 16u, 32u, 64u, 128u
  };
  uint32_t min_us = 0u;
  uint32_t max_us = 0u;
  uint8_t idx;

  if (cfg == NULL || out_reg == NULL || out_timing == NULL ||
      !stm32h7_wwdg_calc_bounds(pclk3_hz, &min_us, &max_us))
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_WDT, 0u, 0u };
    }

  if (cfg->timeout_us == 0u ||
      cfg->timeout_us < min_us ||
      cfg->timeout_us > max_us)
    {
      return (os_result)
      {
        OS_INVALID_ARGUMENT,
        OS_DOMAIN_WDT,
        0u,
        (uint32_t)OS_WDT_ERR_TIMEOUT_RANGE
      };
    }

  if (cfg->window_min_us >= cfg->timeout_us)
    {
      return (os_result)
      {
        OS_INVALID_ARGUMENT,
        OS_DOMAIN_WDT,
        0u,
        (uint32_t)OS_WDT_ERR_WINDOW_INVALID
      };
    }

  if (cfg->pretimeout_us >= cfg->timeout_us)
    {
      return (os_result)
      {
        OS_INVALID_ARGUMENT,
        OS_DOMAIN_WDT,
        0u,
        (uint32_t)OS_WDT_ERR_PRETIMEOUT_UNSUP
      };
    }

  for (idx = 0u; idx < STM32H7_WWDG_PRESCALER_COUNT; idx++)
    {
      uint64_t denom = STM32H7_WWDG_BASE_DIV * (uint64_t)k_divs[idx] *
                       UINT64_C(1000000);
      uint64_t num = (uint64_t)cfg->timeout_us * (uint64_t)pclk3_hz;
      uint64_t ticks = (num + denom - UINT64_C(1)) / denom;
      uint32_t tick_us;
      uint32_t counter;
      uint32_t window;
      uint32_t actual_win_us;

      if (ticks < STM32H7_WWDG_MIN_TICKS)
        {
          ticks = STM32H7_WWDG_MIN_TICKS;
        }

      if (ticks > STM32H7_WWDG_MAX_TICKS)
        {
          continue;
        }

      tick_us = (uint32_t)(denom / (uint64_t)pclk3_hz);
      if (cfg->pretimeout_us > 0u && tick_us < cfg->pretimeout_us)
        {
          continue;
        }

      counter = STM32H7_WWDG_COUNTER_BASE + (uint32_t)ticks;

      if (cfg->window_min_us == 0u)
        {
          window = STM32H7_WWDG_WINDOW_OFF;
          actual_win_us = 0u;
        }
      else
        {
          uint64_t prohibit_ticks =
            ((uint64_t)cfg->window_min_us * (uint64_t)pclk3_hz) / denom;

          if (prohibit_ticks < UINT64_C(1) || prohibit_ticks >= ticks)
            {
              return (os_result)
              {
                OS_INVALID_ARGUMENT,
                OS_DOMAIN_WDT,
                0u,
                (uint32_t)OS_WDT_ERR_WINDOW_INVALID
              };
            }

          window = counter - (uint32_t)prohibit_ticks;
          actual_win_us =
            (uint32_t)((prohibit_ticks * denom) / (uint64_t)pclk3_hz);
        }

      out_reg->prescaler_idx = idx;
      out_reg->prescaler_div = k_divs[idx];
      out_reg->counter = counter;
      out_reg->window = window;
      out_reg->ewi_enable = (cfg->pretimeout_us > 0u);

      out_timing->actual_timeout_us =
        (uint32_t)((ticks * denom) / (uint64_t)pclk3_hz);
      out_timing->actual_window_min_us = actual_win_us;
      out_timing->actual_pretimeout_us =
        (cfg->pretimeout_us > 0u) ? tick_us : 0u;
      return OS_RESULT_OK;
    }

  if (cfg->pretimeout_us > 0u)
    {
      return (os_result)
      {
        OS_INVALID_ARGUMENT,
        OS_DOMAIN_WDT,
        0u,
        (uint32_t)OS_WDT_ERR_PRETIMEOUT_UNSUP
      };
    }

  return (os_result)
  {
    OS_INVALID_ARGUMENT,
    OS_DOMAIN_WDT,
    0u,
    (uint32_t)OS_WDT_ERR_TIMEOUT_RANGE
  };
}

#ifdef USE_HAL_DRIVER

struct stm32h7_wwdg_driver_config
{
  WWDG_TypeDef *instance;        /* WWDG1_BASE (0x50003000, CIntKind.UIntPtr) */
  bool          freeze_on_debug; /* Freeze counter on core debug halt */
};

typedef struct stm32h7_wwdg_driver_config stm32h7_wwdg_driver_config_t;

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
