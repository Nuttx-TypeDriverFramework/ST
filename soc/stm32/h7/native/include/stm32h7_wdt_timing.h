/* Shared USE_HAL_DRIVER-free STM32H7 watchdog timing solver (IWDG & WWDG) */
#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_WDT_TIMING_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_WDT_TIMING_H

#include <nuttx/typed/backend/wdt.h>
#include <nuttx/typed/types.h>
#include <nuttx/typed/wdt.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct stm32h7_wdt_timing_spec
{
  const uint32_t *divs;
  uint8_t         div_count;
  bool            supports_pretimeout;
  uint64_t        base_div;
  uint64_t        min_ticks;
  uint64_t        max_ticks;
  uint32_t        reload_base; /* Value corresponding to 1 tick (0 IWDG, 0x40 WWDG) */
  uint32_t        window_off;  /* Window register value meaning window disabled */
} stm32h7_wdt_timing_spec;

typedef struct stm32h7_wdt_solved_reg
{
  uint32_t prescaler_div;
  uint32_t reload_or_counter;
  uint32_t window;
  uint8_t  prescaler_idx;
  bool     ewi_enable;
} stm32h7_wdt_solved_reg;

static inline uint32_t stm32h7_wdt_clamp_u32(uint64_t val)
{
  return (val > (uint64_t)UINT32_MAX) ? UINT32_MAX : (uint32_t)val;
}

static inline os_result stm32h7_wdt_err(uint16_t code,
                                        os_wdt_error_detail detail)
{
  return (os_result){ code, OS_DOMAIN_WDT, 0u, (uint32_t)detail };
}

static inline bool stm32h7_wdt_calc_bounds(const stm32h7_wdt_timing_spec *spec,
                                           uint32_t clk_hz,
                                           uint32_t *out_min_us,
                                           uint32_t *out_max_us)
{
  uint64_t min_u64;
  uint64_t max_u64;

  if (spec == NULL || spec->divs == NULL || spec->div_count == 0u ||
      clk_hz == 0u || out_min_us == NULL || out_max_us == NULL)
    {
      return false;
    }

  min_u64 = (spec->min_ticks * spec->base_div * (uint64_t)spec->divs[0] *
             UINT64_C(1000000)) / (uint64_t)clk_hz;
  if (min_u64 == 0u)
    {
      min_u64 = 1u;
    }

  max_u64 = (spec->max_ticks * spec->base_div *
             (uint64_t)spec->divs[spec->div_count - 1u] *
             UINT64_C(1000000)) / (uint64_t)clk_hz;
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

static inline os_result stm32h7_wdt_solve_timing(
    const stm32h7_wdt_timing_spec *spec,
    uint32_t clk_hz,
    const os_wdt_config *cfg,
    stm32h7_wdt_solved_reg *out_reg,
    os_wdt_hw_timing *out_timing)
{
  uint32_t min_us = 0u;
  uint32_t max_us = 0u;
  uint8_t idx;

  if (spec == NULL || cfg == NULL || out_reg == NULL || out_timing == NULL ||
      !stm32h7_wdt_calc_bounds(spec, clk_hz, &min_us, &max_us))
    {
      return stm32h7_wdt_err(OS_INVALID_ARGUMENT, (os_wdt_error_detail)0u);
    }

  if (!spec->supports_pretimeout && cfg->pretimeout_us > 0u)
    {
      return stm32h7_wdt_err(OS_UNSUPPORTED, OS_WDT_ERR_PRETIMEOUT_UNSUP);
    }

  if (cfg->timeout_us == 0u ||
      cfg->timeout_us < min_us ||
      cfg->timeout_us > max_us)
    {
      return stm32h7_wdt_err(OS_INVALID_ARGUMENT, OS_WDT_ERR_TIMEOUT_RANGE);
    }

  if (cfg->window_min_us >= cfg->timeout_us)
    {
      return stm32h7_wdt_err(OS_INVALID_ARGUMENT, OS_WDT_ERR_WINDOW_INVALID);
    }

  if (spec->supports_pretimeout && cfg->pretimeout_us >= cfg->timeout_us)
    {
      return stm32h7_wdt_err(OS_INVALID_ARGUMENT, OS_WDT_ERR_PRETIMEOUT_UNSUP);
    }

  for (idx = 0u; idx < spec->div_count; idx++)
    {
      uint64_t denom = spec->base_div * (uint64_t)spec->divs[idx] *
                       UINT64_C(1000000);
      uint64_t num = (uint64_t)cfg->timeout_us * (uint64_t)clk_hz;
      uint64_t ticks = (num / denom) +
                       (((num % denom) != 0u) ? UINT64_C(1) : UINT64_C(0));
      uint64_t tick_us64;
      uint32_t reg_val;
      uint32_t win_val;
      uint32_t actual_win_us;

      if (ticks < spec->min_ticks)
        {
          ticks = spec->min_ticks;
        }
      if (ticks > spec->max_ticks)
        {
          continue;
        }

      tick_us64 = denom / (uint64_t)clk_hz;
      if (spec->supports_pretimeout && cfg->pretimeout_us > 0u &&
          tick_us64 < (uint64_t)cfg->pretimeout_us)
        {
          continue;
        }

      reg_val = spec->reload_base + (uint32_t)(ticks - UINT64_C(1));

      if (cfg->window_min_us == 0u)
        {
          win_val       = spec->window_off;
          actual_win_us = 0u;
        }
      else
        {
          uint64_t prohibit_ticks =
              ((uint64_t)cfg->window_min_us * (uint64_t)clk_hz) / denom;

          if (prohibit_ticks < UINT64_C(1) || prohibit_ticks >= ticks)
            {
              return stm32h7_wdt_err(OS_INVALID_ARGUMENT,
                                     OS_WDT_ERR_WINDOW_INVALID);
            }

          win_val       = reg_val - (uint32_t)prohibit_ticks;
          actual_win_us = stm32h7_wdt_clamp_u32(
              (prohibit_ticks * denom) / (uint64_t)clk_hz);
        }

      out_reg->prescaler_idx     = idx;
      out_reg->prescaler_div     = spec->divs[idx];
      out_reg->reload_or_counter = reg_val;
      out_reg->window            = win_val;
      out_reg->ewi_enable        = spec->supports_pretimeout &&
                                   (cfg->pretimeout_us > 0u);

      out_timing->actual_timeout_us =
          stm32h7_wdt_clamp_u32((ticks * denom) / (uint64_t)clk_hz);
      out_timing->actual_window_min_us = actual_win_us;
      out_timing->actual_pretimeout_us =
          out_reg->ewi_enable ? stm32h7_wdt_clamp_u32(tick_us64) : 0u;
      return OS_RESULT_OK;
    }

  if (spec->supports_pretimeout && cfg->pretimeout_us > 0u)
    {
      return stm32h7_wdt_err(OS_INVALID_ARGUMENT, OS_WDT_ERR_PRETIMEOUT_UNSUP);
    }

  return stm32h7_wdt_err(OS_INVALID_ARGUMENT, OS_WDT_ERR_TIMEOUT_RANGE);
}

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_WDT_TIMING_H */
