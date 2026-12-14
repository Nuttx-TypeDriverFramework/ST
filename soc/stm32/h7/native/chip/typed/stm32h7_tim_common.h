/* Shared STM32H7 timer instance/channel lookup & overflow-safe integer math.
 *
 * Consumed by stm32h7_tim.c, stm32h7_timer.c, and stm32h7_pwm.c.
 * Zero untyped pointers, zero dynamic allocation, pure integer arithmetic.
 */
#ifndef __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_TIM_COMMON_H
#define __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_TIM_COMMON_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef USE_HAL_DRIVER
#  include <stm32h7_cmsis.h>
#  include <stm32h7xx_ll_tim.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define STM32H7_TIM_NS_PER_SEC         UINT64_C(1000000000)
#define STM32H7_TIM_PPM_MAX            UINT32_C(1000000)
#define STM32H7_TIM_PWM_ARR_MAX_16BIT  UINT32_C(65534)
#define STM32H7_TIM_PWM_ARR_MAX_32BIT  UINT32_C(0xFFFFFFFE)
#define STM32H7_TIM_FULL_ARR_16BIT     UINT32_C(0xFFFF)
#define STM32H7_TIM_FULL_ARR_32BIT     UINT32_C(0xFFFFFFFF)

#ifdef USE_HAL_DRIVER

static inline TIM_TypeDef *stm32h7_tim_instance_for_number(uint32_t num)
{
  switch (num)
    {
#ifdef TIM1
      case 1u:  return TIM1;
#endif
#ifdef TIM2
      case 2u:  return TIM2;
#endif
#ifdef TIM3
      case 3u:  return TIM3;
#endif
#ifdef TIM4
      case 4u:  return TIM4;
#endif
#ifdef TIM5
      case 5u:  return TIM5;
#endif
#ifdef TIM6
      case 6u:  return TIM6;
#endif
#ifdef TIM7
      case 7u:  return TIM7;
#endif
#ifdef TIM8
      case 8u:  return TIM8;
#endif
#ifdef TIM12
      case 12u: return TIM12;
#endif
#ifdef TIM13
      case 13u: return TIM13;
#endif
#ifdef TIM14
      case 14u: return TIM14;
#endif
#ifdef TIM15
      case 15u: return TIM15;
#endif
#ifdef TIM16
      case 16u: return TIM16;
#endif
#ifdef TIM17
      case 17u: return TIM17;
#endif
#ifdef TIM23
      case 23u: return TIM23;
#endif
#ifdef TIM24
      case 24u: return TIM24;
#endif
      default:  return NULL;
    }
}

/* Explicit UP-counting mode guard.
 * Works around ST STM32H723/H73x CMSIS T2 defect where
 * IS_TIM_COUNTER_MODE_SELECT_INSTANCE() omits 32-bit TIM23 and TIM24.
 */
static inline void stm32h7_tim_set_up_mode(TIM_TypeDef *inst, bool is_32bit)
{
  if ((IS_TIM_COUNTER_MODE_SELECT_INSTANCE(inst) != 0) || is_32bit)
    {
      LL_TIM_SetCounterMode(inst, LL_TIM_COUNTERMODE_UP);
    }
}

static inline uint32_t stm32h7_tim_ll_channel(uint8_t ch)
{
  static const uint32_t k_ll_channels[4] =
  {
    LL_TIM_CHANNEL_CH1,
    LL_TIM_CHANNEL_CH2,
    LL_TIM_CHANNEL_CH3,
    LL_TIM_CHANNEL_CH4
  };

  return (ch >= 1u && ch <= 4u) ? k_ll_channels[ch - 1u] : 0u;
}

#endif /* USE_HAL_DRIVER */

static inline uint8_t stm32h7_tim_max_channels_for_number(uint32_t num)
{
  switch (num)
    {
      case 1u:
      case 2u:
      case 3u:
      case 4u:
      case 5u:
      case 8u:
      case 23u:
      case 24u:
        return 4u;
      case 12u:
      case 15u:
        return 2u;
      case 13u:
      case 14u:
      case 16u:
      case 17u:
        return 1u;
      case 6u:
      case 7u:
      default:
        return 0u;
    }
}

static inline uint8_t stm32h7_tim_expected_apb_bus(uint32_t num)
{
  switch (num)
    {
      case 1u:
      case 8u:
      case 15u:
      case 16u:
      case 17u:
        return 2u;
      default:
        return 1u;
    }
}

static inline bool stm32h7_tim_ticks_from_ns(uint64_t ns,
                                             uint32_t clk_hz,
                                             uint64_t *out_ticks)
{
  uint64_t sec;
  uint64_t rem_ns;
  uint64_t sub_ticks;

  if (clk_hz == 0u || out_ticks == NULL)
    {
      return false;
    }

  sec = ns / STM32H7_TIM_NS_PER_SEC;
  rem_ns = ns % STM32H7_TIM_NS_PER_SEC;
  /* rem_ns < 1e9, clk_hz <= UINT32_MAX => product < 4.3e18 << UINT64_MAX */
  sub_ticks = (rem_ns * (uint64_t)clk_hz + (STM32H7_TIM_NS_PER_SEC / 2u)) /
              STM32H7_TIM_NS_PER_SEC;

  if (sec > (UINT64_MAX - sub_ticks) / (uint64_t)clk_hz)
    {
      return false;
    }

  *out_ticks = sec * (uint64_t)clk_hz + sub_ticks;
  return true;
}

static inline uint64_t stm32h7_tim_ticks_to_ns(uint64_t ticks, uint32_t clk_hz)
{
  uint64_t sec;
  uint64_t rem;
  uint64_t sub_ns;

  if (clk_hz == 0u || ticks == 0u)
    {
      return 0u;
    }

  sec = ticks / (uint64_t)clk_hz;
  rem = ticks % (uint64_t)clk_hz;
  /* rem < clk_hz <= UINT32_MAX => rem * 1e9 + clk_hz/2 < 4.3e18 << UINT64_MAX */
  sub_ns = (rem * STM32H7_TIM_NS_PER_SEC + ((uint64_t)clk_hz / 2u)) /
           (uint64_t)clk_hz;

  if (sec > (UINT64_MAX - sub_ns) / STM32H7_TIM_NS_PER_SEC)
    {
      return UINT64_MAX;
    }

  return sec * STM32H7_TIM_NS_PER_SEC + sub_ns;
}

static inline bool stm32h7_tim_solve_period(uint64_t period_ns,
                                            uint32_t clk_hz,
                                            uint32_t arr_max,
                                            uint32_t *out_psc,
                                            uint32_t *out_arr)
{
  uint64_t total_ticks = 0u;
  uint64_t arr_plus1_max;
  uint64_t min_div;
  uint64_t arr_plus1;

  if (period_ns == 0u || clk_hz == 0u || arr_max == 0u ||
      out_psc == NULL || out_arr == NULL)
    {
      return false;
    }

  if (!stm32h7_tim_ticks_from_ns(period_ns, clk_hz, &total_ticks) ||
      total_ticks < 2u)
    {
      return false;
    }

  arr_plus1_max = (uint64_t)arr_max + UINT64_C(1);

  /* Upper-bound guard ensures (total_ticks + arr_max) cannot wrap and
   * mathematically bounds min_div inside [1 .. 65536].
   */
  if (total_ticks > UINT64_C(65536) * arr_plus1_max)
    {
      return false;
    }

  min_div = (total_ticks + (uint64_t)arr_max) / arr_plus1_max;
  arr_plus1 = (total_ticks + (min_div / 2u)) / min_div;
  if (arr_plus1 < 2u)
    {
      arr_plus1 = 2u;
    }
  else if (arr_plus1 > arr_plus1_max)
    {
      arr_plus1 = arr_plus1_max;
    }

  *out_psc = (uint32_t)(min_div - UINT64_C(1));
  *out_arr = (uint32_t)(arr_plus1 - UINT64_C(1));
  return true;
}

static inline uint32_t stm32h7_tim_ccr_from_duty_ppm(uint32_t arr,
                                                     uint32_t duty_ppm)
{
  uint64_t steps;
  uint64_t ccr;

  if (duty_ppm == 0u)
    {
      return 0u;
    }

  if (duty_ppm >= STM32H7_TIM_PPM_MAX)
    {
      return arr + 1u;
    }

  steps = (uint64_t)arr + UINT64_C(1);
  ccr = (steps * (uint64_t)duty_ppm + (STM32H7_TIM_PPM_MAX / 2u)) /
        STM32H7_TIM_PPM_MAX;
  if (ccr > steps)
    {
      ccr = steps;
    }

  return (uint32_t)ccr;
}

static inline bool stm32h7_tim_ccr_from_pulse_ns(uint32_t clk_hz,
                                                 uint32_t psc,
                                                 uint32_t arr,
                                                 uint64_t pulse_ns,
                                                 uint32_t *out_ccr)
{
  uint64_t pulse_ticks = 0u;
  uint64_t steps;
  uint64_t div;
  uint64_t period_ticks;

  if (out_ccr == NULL ||
      !stm32h7_tim_ticks_from_ns(pulse_ns, clk_hz, &pulse_ticks))
    {
      return false;
    }

  steps = (uint64_t)arr + UINT64_C(1);
  div = (uint64_t)psc + UINT64_C(1);
  period_ticks = div * steps;

  if (pulse_ticks >= period_ticks)
    {
      *out_ccr = arr + 1u;
    }
  else
    {
      uint64_t c = (pulse_ticks + (div / 2u)) / div;
      if (c > steps)
        {
          c = steps;
        }
      *out_ccr = (uint32_t)c;
    }

  return true;
}

static inline uint32_t stm32h7_tim_ratio_to_ppm(uint64_t num, uint64_t den)
{
  uint64_t n = num;
  uint64_t d = den;
  uint64_t ppm;

  if (d == 0u || n == 0u)
    {
      return 0u;
    }

  if (n >= d)
    {
      return STM32H7_TIM_PPM_MAX;
    }

  while (d > (UINT64_MAX / STM32H7_TIM_PPM_MAX))
    {
      n >>= 1u;
      d >>= 1u;
    }

  if (d == 0u)
    {
      return 0u;
    }

  ppm = (n * STM32H7_TIM_PPM_MAX + (d / 2u)) / d;
  return (ppm > STM32H7_TIM_PPM_MAX) ? STM32H7_TIM_PPM_MAX : (uint32_t)ppm;
}

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_TIM_COMMON_H */
