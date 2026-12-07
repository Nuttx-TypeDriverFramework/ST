#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_IWDG_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_IWDG_H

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

#define STM32H7_IWDG_LSI_NOMINAL_HZ    UINT32_C(32000)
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

static inline bool stm32h7_iwdg_calc_bounds(uint32_t lsi_hz,
                                            uint32_t *out_min_us,
                                            uint32_t *out_max_us)
{
  uint64_t min_u64;
  uint64_t max_u64;

  if (lsi_hz == 0u || out_min_us == NULL || out_max_us == NULL)
    {
      return false;
    }

  min_u64 = (UINT64_C(4) * UINT64_C(1000000)) / (uint64_t)lsi_hz;
  if (min_u64 == 0u)
    {
      min_u64 = 1u;
    }

  max_u64 = (STM32H7_IWDG_MAX_TICKS * UINT64_C(256) * UINT64_C(1000000)) /
            (uint64_t)lsi_hz;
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

static inline os_result stm32h7_iwdg_solve_timing(
  uint32_t lsi_hz,
  const os_wdt_config *cfg,
  stm32h7_iwdg_reg_plan *out_reg,
  os_wdt_hw_timing *out_timing)
{
  static const uint32_t k_divs[STM32H7_IWDG_PRESCALER_COUNT] =
  {
    4u, 8u, 16u, 32u, 64u, 128u, 256u
  };
  uint32_t min_us = 0u;
  uint32_t max_us = 0u;
  uint8_t idx;

  if (cfg == NULL || out_reg == NULL || out_timing == NULL ||
      !stm32h7_iwdg_calc_bounds(lsi_hz, &min_us, &max_us))
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_WDT, 0u, 0u };
    }

  if (cfg->pretimeout_us > 0u)
    {
      return (os_result)
      {
        OS_UNSUPPORTED,
        OS_DOMAIN_WDT,
        0u,
        (uint32_t)OS_WDT_ERR_PRETIMEOUT_UNSUP
      };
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

  for (idx = 0u; idx < STM32H7_IWDG_PRESCALER_COUNT; idx++)
    {
      uint64_t denom = (uint64_t)k_divs[idx] * UINT64_C(1000000);
      uint64_t num = (uint64_t)cfg->timeout_us * (uint64_t)lsi_hz;
      uint64_t ticks = (num + denom - UINT64_C(1)) / denom;
      uint32_t rlr;
      uint32_t winr;
      uint32_t actual_win_us;

      if (ticks > STM32H7_IWDG_MAX_TICKS)
        {
          continue;
        }

      rlr = (uint32_t)(ticks - UINT64_C(1));

      if (cfg->window_min_us == 0u)
        {
          winr = STM32H7_IWDG_WINDOW_OFF;
          actual_win_us = 0u;
        }
      else
        {
          uint64_t prohibit_ticks =
            ((uint64_t)cfg->window_min_us * (uint64_t)lsi_hz) / denom;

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

          winr = rlr - (uint32_t)prohibit_ticks;
          actual_win_us =
            (uint32_t)((prohibit_ticks * denom) / (uint64_t)lsi_hz);
        }

      out_reg->prescaler_idx = idx;
      out_reg->prescaler_div = k_divs[idx];
      out_reg->reload = rlr;
      out_reg->window = winr;

      out_timing->actual_timeout_us =
        (uint32_t)((ticks * denom) / (uint64_t)lsi_hz);
      out_timing->actual_window_min_us = actual_win_us;
      out_timing->actual_pretimeout_us = 0u;
      return OS_RESULT_OK;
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

struct stm32h7_iwdg_driver_config
{
  IWDG_TypeDef *instance;        /* IWDG1_BASE (0x58004800, CIntKind.UIntPtr) */
  bool          freeze_on_debug; /* Freeze counter on core debug halt */
};

typedef struct stm32h7_iwdg_driver_config stm32h7_iwdg_driver_config_t;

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
