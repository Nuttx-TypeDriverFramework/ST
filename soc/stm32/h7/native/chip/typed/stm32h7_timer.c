/* STM32H7 Unified Advanced Hardware Timer Driver
 * (OS_FAMILY_TIMER = 26u, OS_DOMAIN_TIMER = 7u, Stage 30, IsSessionParked = true)
 *
 * Implements all three static timer modes over STM32H743 (RM0433) and
 * STM32H723 (RM0468) with zero sub-series #ifdefs:
 *  - Mode 1: Counter (Periodic / One-Shot, optional TRGO, live set_period_ns)
 *  - Mode 2: Quadrature Encoder (X1/X2/X4, 3-checkpoint modular 64-bit)
 *  - Mode 3: Input Capture (Edge / Pulse Width / Dual-Channel PWM Input)
 *
 * Strictly 100% ST official HAL_TIM_* control plane + LL_TIM_* data/ISR plane
 * (zero raw register writes), closing all 11 silicon/HAL traps (T1..T11).
 */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/timer.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/timer.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_timer.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_tim.h>

#define STM32H7_TIMER_ARR_MAX_16BIT  UINT32_C(0xFFFF)
#define STM32H7_TIMER_ARR_MAX_32BIT  UINT32_C(0xFFFFFFFF)
#define STM32H7_TIMER_HALF_16BIT     UINT32_C(0x8000)
#define STM32H7_TIMER_HALF_32BIT     UINT32_C(0x80000000)
#define STM32H7_TIMER_CP3_16BIT      UINT32_C(0x5555)
#define STM32H7_TIMER_CP4_16BIT      UINT32_C(0xAAAA)
#define STM32H7_TIMER_CP3_32BIT      UINT32_C(0x55555555)
#define STM32H7_TIMER_CP4_32BIT      UINT32_C(0xAAAAAAAA)

typedef struct stm32h7_timer_hw
{
  os_timer_backend                          base;
  TIM_HandleTypeDef                         htim;
  const os_device_desc                     *dev;
  const struct stm32h7_timer_driver_config *cfg;
  const os_timer_family_config_t           *fcfg;
  os_irq_listener                           up_irq;
  os_irq_listener                           cc_irq;
  spinlock_t                                lock;
  uint32_t                                  timer_clk_hz;
  uint32_t                                  tick_hz;
  uint32_t                                  active_psc;
  uint32_t                                  active_arr;
  os_timer_mode                             active_mode;
  bool                                      opened;
  bool                                      up_irq_attached;
  bool                                      cc_irq_attached;
  union
  {
    struct
    {
      int64_t  raw_pos;
      int64_t  zero_offset;
      uint32_t last_cnt;
    } enc;
    struct
    {
      uint64_t overflow_epochs;
      uint64_t prev_ticks;
      uint64_t pulse_start_ticks;
      uint32_t main_hal_ch;
      uint32_t aux_hal_ch;
      uint32_t main_ll_ch;
      uint32_t aux_ll_ch;
      bool     synced;
      bool     pulse_active;
    } cap;
  } mode;
} stm32h7_timer_hw;

_Static_assert(sizeof(stm32h7_timer_hw) <= sizeof(stm32h7_timer_priv_storage),
               "stm32h7_timer_priv_storage too small for stm32h7_timer_hw");
_Static_assert(_Alignof(stm32h7_timer_hw) <=
               _Alignof(stm32h7_timer_priv_storage),
               "stm32h7_timer_priv_storage alignment insufficient");

static inline os_result h7tim_res(uint16_t code)
{
  return (os_result){ code, OS_DOMAIN_TIMER, 0u, 0u };
}

static inline os_result h7tim_err(uint16_t code, os_timer_error_detail detail)
{
  return (os_result){ code, OS_DOMAIN_TIMER, 0u, (uint32_t)detail };
}

static inline bool h7tim_is_counter_mode(os_timer_mode m)
{
  return m == OS_TIMER_MODE_PERIODIC || m == OS_TIMER_MODE_ONESHOT;
}

/* =========================================================================
 * Instance / Channel Mapping & Pure-Integer Timing Helpers
 * =========================================================================
 */

static TIM_TypeDef *h7tim_instance_for_number(uint32_t num)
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

static uint8_t h7tim_max_channels(uint32_t num)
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

static uint8_t h7tim_expected_apb_bus(uint32_t num)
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

static uint32_t h7tim_hal_channel(uint8_t ch)
{
  switch (ch)
    {
      case 1u: return TIM_CHANNEL_1;
      case 2u: return TIM_CHANNEL_2;
      case 3u: return TIM_CHANNEL_3;
      case 4u: return TIM_CHANNEL_4;
      default: return 0u;
    }
}

static uint32_t h7tim_ll_channel(uint8_t ch)
{
  switch (ch)
    {
      case 1u: return LL_TIM_CHANNEL_CH1;
      case 2u: return LL_TIM_CHANNEL_CH2;
      case 3u: return LL_TIM_CHANNEL_CH3;
      case 4u: return LL_TIM_CHANNEL_CH4;
      default: return 0u;
    }
}

static uint32_t h7tim_hal_ic_polarity(os_timer_capture_edge edge)
{
  switch (edge)
    {
      case OS_TIMER_EDGE_FALLING: return TIM_ICPOLARITY_FALLING;
      case OS_TIMER_EDGE_BOTH:    return TIM_ICPOLARITY_BOTHEDGE;
      case OS_TIMER_EDGE_RISING:
      default:                    return TIM_ICPOLARITY_RISING;
    }
}

static uint32_t h7tim_ll_ic_polarity(os_timer_capture_edge edge)
{
  switch (edge)
    {
      case OS_TIMER_EDGE_FALLING: return LL_TIM_IC_POLARITY_FALLING;
      case OS_TIMER_EDGE_BOTH:    return LL_TIM_IC_POLARITY_BOTHEDGE;
      case OS_TIMER_EDGE_RISING:
      default:                    return LL_TIM_IC_POLARITY_RISING;
    }
}

static uint32_t h7tim_hal_ic_prescaler(uint8_t presc)
{
  switch (presc)
    {
      case 2u: return TIM_ICPSC_DIV2;
      case 4u: return TIM_ICPSC_DIV4;
      case 8u: return TIM_ICPSC_DIV8;
      case 1u:
      default: return TIM_ICPSC_DIV1;
    }
}

static uint32_t h7tim_ll_trgo(os_timer_trgo trgo)
{
  switch (trgo)
    {
      case OS_TIMER_TRGO_UPDATE: return LL_TIM_TRGO_UPDATE;
      case OS_TIMER_TRGO_ENABLE: return LL_TIM_TRGO_ENABLE;
      case OS_TIMER_TRGO_NONE:
      default:                   return LL_TIM_TRGO_RESET;
    }
}

static uint32_t h7tim_ll_get_capture(const TIM_TypeDef *inst, uint8_t ch)
{
  switch (ch)
    {
      case 1u: return LL_TIM_IC_GetCaptureCH1(inst);
      case 2u: return LL_TIM_IC_GetCaptureCH2(inst);
      case 3u: return LL_TIM_IC_GetCaptureCH3(inst);
      case 4u: return LL_TIM_IC_GetCaptureCH4(inst);
      default: return 0u;
    }
}

static bool h7tim_ll_is_cc_active(const TIM_TypeDef *inst, uint8_t ch)
{
  switch (ch)
    {
      case 1u: return LL_TIM_IsActiveFlag_CC1(inst) != 0u;
      case 2u: return LL_TIM_IsActiveFlag_CC2(inst) != 0u;
      case 3u: return LL_TIM_IsActiveFlag_CC3(inst) != 0u;
      case 4u: return LL_TIM_IsActiveFlag_CC4(inst) != 0u;
      default: return false;
    }
}

static bool h7tim_ll_is_cc_it_enabled(const TIM_TypeDef *inst, uint8_t ch)
{
  switch (ch)
    {
      case 1u: return LL_TIM_IsEnabledIT_CC1(inst) != 0u;
      case 2u: return LL_TIM_IsEnabledIT_CC2(inst) != 0u;
      case 3u: return LL_TIM_IsEnabledIT_CC3(inst) != 0u;
      case 4u: return LL_TIM_IsEnabledIT_CC4(inst) != 0u;
      default: return false;
    }
}

static void h7tim_ll_clear_cc_flag(TIM_TypeDef *inst, uint8_t ch)
{
  switch (ch)
    {
      case 1u: LL_TIM_ClearFlag_CC1(inst); break;
      case 2u: LL_TIM_ClearFlag_CC2(inst); break;
      case 3u: LL_TIM_ClearFlag_CC3(inst); break;
      case 4u: LL_TIM_ClearFlag_CC4(inst); break;
      default: break;
    }
}

static bool h7tim_ll_read_clear_ovr(TIM_TypeDef *inst, uint8_t ch)
{
  switch (ch)
    {
      case 1u:
        if (LL_TIM_IsActiveFlag_CC1OVR(inst) != 0u)
          {
            LL_TIM_ClearFlag_CC1OVR(inst);
            return true;
          }
        return false;
      case 2u:
        if (LL_TIM_IsActiveFlag_CC2OVR(inst) != 0u)
          {
            LL_TIM_ClearFlag_CC2OVR(inst);
            return true;
          }
        return false;
      case 3u:
        if (LL_TIM_IsActiveFlag_CC3OVR(inst) != 0u)
          {
            LL_TIM_ClearFlag_CC3OVR(inst);
            return true;
          }
        return false;
      case 4u:
        if (LL_TIM_IsActiveFlag_CC4OVR(inst) != 0u)
          {
            LL_TIM_ClearFlag_CC4OVR(inst);
            return true;
          }
        return false;
      default:
        return false;
    }
}

static void h7tim_ll_clear_all_cap_flags(TIM_TypeDef *inst, uint8_t max_ch)
{
  LL_TIM_ClearFlag_UPDATE(inst);
  if (max_ch >= 1u)
    {
      LL_TIM_ClearFlag_CC1(inst);
      LL_TIM_ClearFlag_CC1OVR(inst);
    }
  if (max_ch >= 2u)
    {
      LL_TIM_ClearFlag_CC2(inst);
      LL_TIM_ClearFlag_CC2OVR(inst);
    }
  if (max_ch >= 3u)
    {
      LL_TIM_ClearFlag_CC3(inst);
      LL_TIM_ClearFlag_CC3OVR(inst);
    }
  if (max_ch >= 4u)
    {
      LL_TIM_ClearFlag_CC4(inst);
      LL_TIM_ClearFlag_CC4OVR(inst);
    }
}

static uint64_t __attribute__((noinline))
h7tim_ticks_to_ns(uint64_t ticks, uint32_t hz)
{
  uint64_t sec;
  uint64_t rem;
  uint64_t sub_ns;

  if (hz == 0u || ticks == 0u)
    {
      return 0u;
    }

  sec = ticks / (uint64_t)hz;
  rem = ticks % (uint64_t)hz;
  sub_ns = (rem * UINT64_C(1000000000) + ((uint64_t)hz / 2u)) / (uint64_t)hz;
  if (sec > (UINT64_MAX - sub_ns) / UINT64_C(1000000000))
    {
      return UINT64_MAX;
    }

  return sec * UINT64_C(1000000000) + sub_ns;
}

static uint32_t __attribute__((noinline))
h7tim_duty_ppm(uint64_t pulse_ticks, uint64_t period_ticks)
{
  uint64_t p = pulse_ticks;
  uint64_t d = period_ticks;
  uint64_t ppm;

  if (d == 0u || p == 0u)
    {
      return 0u;
    }

  if (p >= d)
    {
      return OS_TIMER_DUTY_PPM_MAX;
    }

  while (d > (UINT64_MAX / UINT64_C(1000000)))
    {
      p >>= 1u;
      d >>= 1u;
    }

  if (d == 0u)
    {
      return 0u;
    }

  ppm = (p * UINT64_C(1000000) + (d / 2u)) / d;
  return (ppm > OS_TIMER_DUTY_PPM_MAX) ? OS_TIMER_DUTY_PPM_MAX : (uint32_t)ppm;
}

static bool h7tim_ticks_from_ns(uint32_t clk_hz, uint64_t ns, uint64_t *out_ticks)
{
  uint64_t sec;
  uint64_t rem_ns;
  uint64_t sub_ticks;

  if (clk_hz == 0u || out_ticks == NULL)
    {
      return false;
    }

  sec = ns / UINT64_C(1000000000);
  rem_ns = ns % UINT64_C(1000000000);
  sub_ticks = (rem_ns * (uint64_t)clk_hz + UINT64_C(500000000)) /
              UINT64_C(1000000000);

  if (sec > (UINT64_MAX - sub_ticks) / (uint64_t)clk_hz)
    {
      return false;
    }

  *out_ticks = sec * (uint64_t)clk_hz + sub_ticks;
  return true;
}

static os_result h7tim_solve_counter_period(uint32_t clk_hz,
                                            uint64_t period_ns,
                                            bool is_32bit,
                                            uint32_t *out_psc,
                                            uint32_t *out_arr,
                                            uint64_t *out_actual_ns)
{
  uint64_t total_ticks = 0u;
  uint64_t arr_max;
  uint64_t arr_plus1_max;
  uint64_t min_div;
  uint64_t arr_plus1;
  uint32_t psc;
  uint32_t arr;

  if (clk_hz == 0u || period_ns == 0u)
    {
      return h7tim_err(OS_INVALID_ARGUMENT, OS_TIMER_ERR_PERIOD_RANGE);
    }

  if (!h7tim_ticks_from_ns(clk_hz, period_ns, &total_ticks) || total_ticks < 2u)
    {
      return h7tim_err(OS_INVALID_ARGUMENT, OS_TIMER_ERR_PERIOD_RANGE);
    }

  arr_max = is_32bit ? (uint64_t)STM32H7_TIMER_ARR_MAX_32BIT
                     : (uint64_t)STM32H7_TIMER_ARR_MAX_16BIT;
  arr_plus1_max = arr_max + UINT64_C(1);

  if (total_ticks > UINT64_C(65536) * arr_plus1_max)
    {
      return h7tim_err(OS_INVALID_ARGUMENT, OS_TIMER_ERR_PERIOD_RANGE);
    }

  min_div = (total_ticks + arr_max) / arr_plus1_max;
  if (min_div == 0u)
    {
      min_div = 1u;
    }

  if (min_div > UINT64_C(65536))
    {
      return h7tim_err(OS_INVALID_ARGUMENT, OS_TIMER_ERR_PERIOD_RANGE);
    }

  psc = (uint32_t)(min_div - 1u);
  arr_plus1 = (total_ticks + (min_div / 2u)) / min_div;
  if (arr_plus1 < 2u)
    {
      arr_plus1 = 2u;
    }
  if (arr_plus1 > arr_plus1_max)
    {
      arr_plus1 = arr_plus1_max;
    }
  arr = (uint32_t)(arr_plus1 - 1u);

  *out_psc = psc;
  *out_arr = arr;
  if (out_actual_ns != NULL)
    {
      uint64_t actual_ticks = (uint64_t)(psc + 1u) * arr_plus1;
      *out_actual_ns = h7tim_ticks_to_ns(actual_ticks, clk_hz);
    }

  return OS_RESULT_OK;
}

/* =========================================================================
 * Encoder 3-Checkpoint Modular 64-bit Sampler
 * =========================================================================
 */

static uint32_t tim_encoder_sample_locked(stm32h7_timer_hw *st)
{
  TIM_TypeDef *inst = st->cfg->instance;
  uint32_t cnt = LL_TIM_GetCounter(inst);
  int64_t delta = st->cfg->is_32bit
    ? (int64_t)(int32_t)(cnt - st->mode.enc.last_cnt)
    : (int64_t)(int16_t)((uint16_t)cnt - (uint16_t)st->mode.enc.last_cnt);

  st->mode.enc.raw_pos += delta;
  st->mode.enc.last_cnt = cnt;
  return cnt;
}

/* =========================================================================
 * ISRs (100% ST LL, zero HAL_TIM_IRQHandler overhead, __DSB() APB drain)
 * =========================================================================
 */

static void stm32h7_timer_counter_isr(stm32h7_timer_hw *st)
{
  TIM_TypeDef *inst = st->cfg->instance;
  bool fired = false;
  bool oneshot = false;
  irqstate_t flags = spin_lock_irqsave(&st->lock);

  if (LL_TIM_IsActiveFlag_UPDATE(inst) != 0u &&
      LL_TIM_IsEnabledIT_UPDATE(inst) != 0u)
    {
      LL_TIM_ClearFlag_UPDATE(inst);
      fired = true;
      oneshot = (st->active_mode == OS_TIMER_MODE_ONESHOT);
      if (oneshot)
        {
          LL_TIM_DisableIT_UPDATE(inst);
          if (st->cfg->has_trgo)
            {
              LL_TIM_SetTriggerOutput(inst, LL_TIM_TRGO_RESET);
            }
        }
      __DSB();
    }

  spin_unlock_irqrestore(&st->lock, flags);

  if (fired)
    {
      os_timer_hw_notify_expire(&st->base, oneshot);
    }
}

static void stm32h7_timer_encoder_isr(stm32h7_timer_hw *st)
{
  TIM_TypeDef *inst = st->cfg->instance;
  bool had_overflow = false;
  uint32_t ovf_cnt = 0u;
  irqstate_t flags = spin_lock_irqsave(&st->lock);

  if (LL_TIM_IsActiveFlag_CC3(inst) != 0u &&
      LL_TIM_IsEnabledIT_CC3(inst) != 0u)
    {
      (void)tim_encoder_sample_locked(st);
      LL_TIM_ClearFlag_CC3(inst);
    }

  if (LL_TIM_IsActiveFlag_CC4(inst) != 0u &&
      LL_TIM_IsEnabledIT_CC4(inst) != 0u)
    {
      (void)tim_encoder_sample_locked(st);
      LL_TIM_ClearFlag_CC4(inst);
    }

  if (LL_TIM_IsActiveFlag_UPDATE(inst) != 0u &&
      LL_TIM_IsEnabledIT_UPDATE(inst) != 0u)
    {
      ovf_cnt = tim_encoder_sample_locked(st);
      LL_TIM_ClearFlag_UPDATE(inst);
      had_overflow = true;
    }

  __DSB();
  spin_unlock_irqrestore(&st->lock, flags);

  if (had_overflow)
    {
      os_timer_hw_notify_overflow(&st->base, (uint64_t)ovf_cnt);
    }
}

static void __attribute__((noinline))
h7tim_capture_fill_sample_locked(stm32h7_timer_hw *st,
                                 os_timer_capture_sample *sample,
                                 bool *out_have_capture,
                                 bool *out_ovr)
{
  TIM_TypeDef *inst = st->cfg->instance;
  uint8_t main_ch = st->cfg->capture_channel;

  if (st->fcfg->capture_mode == OS_TIMER_CAPTURE_PWM_INPUT)
    {
      uint8_t aux_ch = (main_ch == 1u) ? 2u : 1u;
      uint32_t period_raw = h7tim_ll_get_capture(inst, main_ch);
      uint32_t pulse_raw = h7tim_ll_get_capture(inst, aux_ch);
      bool main_ovr = h7tim_ll_read_clear_ovr(inst, main_ch);
      bool aux_ovr = h7tim_ll_read_clear_ovr(inst, aux_ch);

      h7tim_ll_clear_cc_flag(inst, aux_ch);
      *out_ovr = main_ovr || aux_ovr;

      if (!st->mode.cap.synced)
        {
          st->mode.cap.synced = true;
        }
      else if (period_raw > 0u)
        {
          uint64_t p_ticks = (uint64_t)period_raw;
          uint64_t w_ticks = (pulse_raw <= period_raw)
                               ? (uint64_t)pulse_raw
                               : (uint64_t)period_raw;
          sample->period_ticks = p_ticks;
          sample->period_ns = h7tim_ticks_to_ns(p_ticks, st->tick_hz);
          sample->pulse_ticks = w_ticks;
          sample->pulse_ns = h7tim_ticks_to_ns(w_ticks, st->tick_hz);
          sample->duty_ppm = h7tim_duty_ppm(w_ticks, p_ticks);
          *out_have_capture = true;
        }
      return;
    }

  /* T8 strict reverse read: CCR FIRST (clears CCxIF), UIF SECOND */
  {
    uint32_t ccr = h7tim_ll_get_capture(inst, main_ch);
    bool uif = (LL_TIM_IsActiveFlag_UPDATE(inst) != 0u);
    uint32_t half_period = st->cfg->is_32bit ? STM32H7_TIMER_HALF_32BIT
                                             : STM32H7_TIMER_HALF_16BIT;
    uint32_t width_bits = st->cfg->is_32bit ? 32u : 16u;
    uint64_t epoch = (uif && ccr < half_period)
                       ? (st->mode.cap.overflow_epochs + UINT64_C(1))
                       : st->mode.cap.overflow_epochs;
    uint64_t ts_ticks = (epoch << width_bits) | (uint64_t)ccr;

    *out_ovr = h7tim_ll_read_clear_ovr(inst, main_ch);

    if (st->fcfg->capture_mode == OS_TIMER_CAPTURE_EDGE)
      {
        sample->timestamp_ticks = ts_ticks;
        sample->timestamp_ns = h7tim_ticks_to_ns(ts_ticks, st->tick_hz);
        if (st->mode.cap.synced && ts_ticks >= st->mode.cap.prev_ticks)
          {
            sample->period_ticks = ts_ticks - st->mode.cap.prev_ticks;
            sample->period_ns =
              h7tim_ticks_to_ns(sample->period_ticks, st->tick_hz);
          }
        st->mode.cap.prev_ticks = ts_ticks;
        st->mode.cap.synced = true;
        *out_have_capture = true;
        return;
      }

    /* PULSE_WIDTH: toggle polarity inside CCxE=0 window (R2-P1-3) */
    {
      uint32_t start_pol = h7tim_ll_ic_polarity(st->fcfg->capture_edge);
      uint32_t end_pol =
        (st->fcfg->capture_edge == OS_TIMER_EDGE_FALLING)
          ? LL_TIM_IC_POLARITY_RISING
          : LL_TIM_IC_POLARITY_FALLING;
      uint32_t next_pol;

      if (!st->mode.cap.pulse_active)
        {
          st->mode.cap.pulse_start_ticks = ts_ticks;
          st->mode.cap.pulse_active = true;
          next_pol = end_pol;
        }
      else
        {
          uint64_t pulse_t =
            (ts_ticks >= st->mode.cap.pulse_start_ticks)
              ? (ts_ticks - st->mode.cap.pulse_start_ticks)
              : 0u;
          uint64_t period_t = 0u;

          if (st->mode.cap.synced &&
              st->mode.cap.pulse_start_ticks >= st->mode.cap.prev_ticks)
            {
              period_t = st->mode.cap.pulse_start_ticks -
                         st->mode.cap.prev_ticks;
            }

          st->mode.cap.prev_ticks = st->mode.cap.pulse_start_ticks;
          st->mode.cap.synced = true;
          st->mode.cap.pulse_active = false;
          next_pol = start_pol;

          sample->timestamp_ticks = ts_ticks;
          sample->timestamp_ns = h7tim_ticks_to_ns(ts_ticks, st->tick_hz);
          sample->pulse_ticks = pulse_t;
          sample->pulse_ns = h7tim_ticks_to_ns(pulse_t, st->tick_hz);
          sample->period_ticks = period_t;
          sample->period_ns = h7tim_ticks_to_ns(period_t, st->tick_hz);
          sample->duty_ppm = h7tim_duty_ppm(pulse_t, period_t);
          *out_have_capture = true;
        }

      LL_TIM_CC_DisableChannel(inst, st->mode.cap.main_ll_ch);
      LL_TIM_IC_SetPolarity(inst, st->mode.cap.main_ll_ch, next_pol);
      h7tim_ll_clear_cc_flag(inst, main_ch);
      LL_TIM_CC_EnableChannel(inst, st->mode.cap.main_ll_ch);
    }
  }
}

static void stm32h7_timer_capture_isr(stm32h7_timer_hw *st)
{
  TIM_TypeDef *inst = st->cfg->instance;
  uint8_t main_ch = st->cfg->capture_channel;
  os_timer_capture_sample sample;
  bool have_capture = false;
  bool ovr = false;
  bool had_overflow = false;
  uint32_t ovf_cnt = 0u;
  irqstate_t flags;

  memset(&sample, 0, sizeof(sample));

  flags = spin_lock_irqsave(&st->lock);

  /* Step 1 (T8): ALWAYS drain pending CCxIF && CCxIE BEFORE processing UIF
   * to eliminate split UP/CC IRQ priority inversion on TIM1/TIM8.
   */
  if (h7tim_ll_is_cc_active(inst, main_ch) &&
      h7tim_ll_is_cc_it_enabled(inst, main_ch))
    {
      h7tim_capture_fill_sample_locked(st, &sample, &have_capture, &ovr);
    }

  /* Step 2: Process UIF && UIE after CCxIF has been drained */
  if (LL_TIM_IsActiveFlag_UPDATE(inst) != 0u &&
      LL_TIM_IsEnabledIT_UPDATE(inst) != 0u)
    {
      st->mode.cap.overflow_epochs++;
      LL_TIM_ClearFlag_UPDATE(inst);
      if (st->fcfg->capture_mode == OS_TIMER_CAPTURE_PWM_INPUT)
        {
          /* Discard next aliased period after overflow / signal stall */
          st->mode.cap.synced = false;
        }
      had_overflow = true;
      ovf_cnt = LL_TIM_GetCounter(inst);
    }

  __DSB();
  spin_unlock_irqrestore(&st->lock, flags);

  if (have_capture)
    {
      os_timer_hw_notify_capture(&st->base, &sample, ovr);
    }

  if (had_overflow)
    {
      os_timer_hw_notify_overflow(&st->base, (uint64_t)ovf_cnt);
    }
}

static void stm32h7_timer_counter_up_isr(os_irq_listener *self)
{
  stm32h7_timer_hw *st = OS_CONTAINER_OF(self, stm32h7_timer_hw, up_irq);
  stm32h7_timer_counter_isr(st);
}

static void stm32h7_timer_encoder_up_isr(os_irq_listener *self)
{
  stm32h7_timer_hw *st = OS_CONTAINER_OF(self, stm32h7_timer_hw, up_irq);
  stm32h7_timer_encoder_isr(st);
}

static void stm32h7_timer_encoder_cc_isr(os_irq_listener *self)
{
  stm32h7_timer_hw *st = OS_CONTAINER_OF(self, stm32h7_timer_hw, cc_irq);
  stm32h7_timer_encoder_isr(st);
}

static void stm32h7_timer_capture_up_isr(os_irq_listener *self)
{
  stm32h7_timer_hw *st = OS_CONTAINER_OF(self, stm32h7_timer_hw, up_irq);
  stm32h7_timer_capture_isr(st);
}

static void stm32h7_timer_capture_cc_isr(os_irq_listener *self)
{
  stm32h7_timer_hw *st = OS_CONTAINER_OF(self, stm32h7_timer_hw, cc_irq);
  stm32h7_timer_capture_isr(st);
}

/* =========================================================================
 * Isolated Small HAL Control-Plane Helpers (Stack Frame < 96 B Each)
 * =========================================================================
 */

static os_result __attribute__((noinline))
h7tim_open_counter_hw(stm32h7_timer_hw *st)
{
  TIM_TypeDef *inst = st->cfg->instance;

  st->htim.Init.Prescaler = st->cfg->initial_psc;
  st->htim.Init.CounterMode = TIM_COUNTERMODE_UP;
  st->htim.Init.Period = st->cfg->initial_arr;
  st->htim.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  st->htim.Init.RepetitionCounter = 0u;
  st->htim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

  if (HAL_TIM_Base_Init(&st->htim) != HAL_OK)
    {
      return h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
    }

  /* T2: Work around ST CMSIS IS_TIM_COUNTER_MODE_SELECT_INSTANCE omitting TIM23/24 */
  if (st->cfg->is_32bit || st->cfg->has_encoder)
    {
      LL_TIM_SetCounterMode(inst, LL_TIM_COUNTERMODE_UP);
    }

  if (st->cfg->has_trgo && st->fcfg->trgo != OS_TIMER_TRGO_NONE)
    {
      TIM_MasterConfigTypeDef mcfg;
      memset(&mcfg, 0, sizeof(mcfg));
      /* Keep RESET until start() activates TRGO across EGR.UG safely (T9) */
      mcfg.MasterOutputTrigger = TIM_TRGO_RESET;
      mcfg.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
      if (HAL_TIMEx_MasterConfigSynchronization(&st->htim, &mcfg) != HAL_OK)
        {
          return h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
        }
    }

  st->active_psc = st->cfg->initial_psc;
  st->active_arr = st->cfg->initial_arr;
  st->active_mode = st->fcfg->mode;
  return OS_RESULT_OK;
}

static os_result __attribute__((noinline))
h7tim_open_encoder_hw(stm32h7_timer_hw *st)
{
  TIM_TypeDef *inst = st->cfg->instance;
  TIM_Encoder_InitTypeDef enc;
  uint32_t full_arr = st->cfg->is_32bit ? STM32H7_TIMER_ARR_MAX_32BIT
                                        : STM32H7_TIMER_ARR_MAX_16BIT;

  st->htim.Init.Prescaler = 0u;
  st->htim.Init.CounterMode = TIM_COUNTERMODE_UP;
  st->htim.Init.Period = full_arr;
  st->htim.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  st->htim.Init.RepetitionCounter = 0u;
  st->htim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  memset(&enc, 0, sizeof(enc));
  enc.EncoderMode = (st->fcfg->encoder_scale == OS_TIMER_ENCODER_X4)
                      ? TIM_ENCODERMODE_TI12
                      : TIM_ENCODERMODE_TI1;
  enc.IC1Polarity = st->fcfg->ch_a_inverted ? TIM_ICPOLARITY_FALLING
                                            : TIM_ICPOLARITY_RISING;
  enc.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  enc.IC1Prescaler = TIM_ICPSC_DIV1;
  enc.IC1Filter = st->fcfg->input_filter;
  enc.IC2Polarity = st->fcfg->ch_b_inverted ? TIM_ICPOLARITY_FALLING
                                            : TIM_ICPOLARITY_RISING;
  enc.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  enc.IC2Prescaler = TIM_ICPSC_DIV1;
  enc.IC2Filter = st->fcfg->input_filter;

  if (HAL_TIM_Encoder_Init(&st->htim, &enc) != HAL_OK)
    {
      return h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
    }

  /* T4: Pure internal CH3/CH4 frozen compare checkpoints at 1/3 & 2/3 full-scale
   * with CC3E=CC4E=0 (zero external pin effect).
   */
  LL_TIM_CC_DisableChannel(inst, LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH4);
  LL_TIM_OC_SetMode(inst, LL_TIM_CHANNEL_CH3, LL_TIM_OCMODE_FROZEN);
  LL_TIM_OC_SetMode(inst, LL_TIM_CHANNEL_CH4, LL_TIM_OCMODE_FROZEN);
  LL_TIM_OC_SetCompareCH3(inst, st->cfg->is_32bit ? STM32H7_TIMER_CP3_32BIT
                                                  : STM32H7_TIMER_CP3_16BIT);
  LL_TIM_OC_SetCompareCH4(inst, st->cfg->is_32bit ? STM32H7_TIMER_CP4_32BIT
                                                  : STM32H7_TIMER_CP4_16BIT);

  st->active_psc = 0u;
  st->active_arr = full_arr;
  st->active_mode = OS_TIMER_MODE_ENCODER;
  memset(&st->mode.enc, 0, sizeof(st->mode.enc));
  return OS_RESULT_OK;
}

static os_result __attribute__((noinline))
h7tim_config_pwm_slave_hw(stm32h7_timer_hw *st)
{
  TIM_SlaveConfigTypeDef slave;
  uint8_t main_ch = st->cfg->capture_channel;

  memset(&slave, 0, sizeof(slave));
  slave.SlaveMode = TIM_SLAVEMODE_RESET;
  slave.InputTrigger = (main_ch == 1u) ? TIM_TS_TI1FP1 : TIM_TS_TI2FP2;
  slave.TriggerPolarity = (st->fcfg->capture_edge == OS_TIMER_EDGE_FALLING)
                            ? TIM_TRIGGERPOLARITY_FALLING
                            : TIM_TRIGGERPOLARITY_RISING;
  slave.TriggerPrescaler = TIM_TRIGGERPRESCALER_DIV1;
  slave.TriggerFilter = st->fcfg->input_filter;

  if (HAL_TIM_SlaveConfigSynchro(&st->htim, &slave) != HAL_OK)
    {
      return h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
    }

  return OS_RESULT_OK;
}

static os_result __attribute__((noinline))
h7tim_config_ic_channel_hw(stm32h7_timer_hw *st,
                           uint32_t hal_ch,
                           uint32_t polarity,
                           uint32_t selection,
                           uint32_t prescaler)
{
  TIM_IC_InitTypeDef ic;

  memset(&ic, 0, sizeof(ic));
  ic.ICPolarity = polarity;
  ic.ICSelection = selection;
  ic.ICPrescaler = prescaler;
  ic.ICFilter = st->fcfg->input_filter;

  if (HAL_TIM_IC_ConfigChannel(&st->htim, &ic, hal_ch) != HAL_OK)
    {
      return h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
    }

  return OS_RESULT_OK;
}

static os_result __attribute__((noinline))
h7tim_open_capture_hw(stm32h7_timer_hw *st)
{
  TIM_TypeDef *inst = st->cfg->instance;
  uint8_t main_ch = st->cfg->capture_channel;
  uint8_t aux_ch = (main_ch == 1u) ? 2u : 1u;
  uint32_t full_arr = st->cfg->is_32bit ? STM32H7_TIMER_ARR_MAX_32BIT
                                        : STM32H7_TIMER_ARR_MAX_16BIT;
  uint32_t main_pol = h7tim_hal_ic_polarity(st->fcfg->capture_edge);
  uint32_t aux_pol = (st->fcfg->capture_edge == OS_TIMER_EDGE_FALLING)
                       ? TIM_ICPOLARITY_RISING
                       : TIM_ICPOLARITY_FALLING;

  st->htim.Init.Prescaler = st->cfg->initial_psc;
  st->htim.Init.CounterMode = TIM_COUNTERMODE_UP;
  st->htim.Init.Period = full_arr;
  st->htim.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  st->htim.Init.RepetitionCounter = 0u;
  st->htim.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;

  if (HAL_TIM_IC_Init(&st->htim) != HAL_OK)
    {
      return h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
    }

  /* T2: Explicit UP mode on TIM23/TIM24 */
  if (st->cfg->is_32bit || st->cfg->has_encoder)
    {
      LL_TIM_SetCounterMode(inst, LL_TIM_COUNTERMODE_UP);
    }

  memset(&st->mode.cap, 0, sizeof(st->mode.cap));
  st->mode.cap.main_hal_ch = h7tim_hal_channel(main_ch);
  st->mode.cap.aux_hal_ch = h7tim_hal_channel(aux_ch);
  st->mode.cap.main_ll_ch = h7tim_ll_channel(main_ch);
  st->mode.cap.aux_ll_ch = h7tim_ll_channel(aux_ch);

  if (st->fcfg->capture_mode == OS_TIMER_CAPTURE_PWM_INPUT)
    {
      /* T5: SlaveConfigSynchro MUST precede IC_ConfigChannel */
      OS_TRY(h7tim_config_pwm_slave_hw(st));
      OS_TRY(h7tim_config_ic_channel_hw(st, st->mode.cap.main_hal_ch,
                                        main_pol, TIM_ICSELECTION_DIRECTTI,
                                        TIM_ICPSC_DIV1));
      OS_TRY(h7tim_config_ic_channel_hw(st, st->mode.cap.aux_hal_ch,
                                        aux_pol, TIM_ICSELECTION_INDIRECTTI,
                                        TIM_ICPSC_DIV1));
    }
  else if (st->fcfg->capture_mode == OS_TIMER_CAPTURE_EDGE)
    {
      OS_TRY(h7tim_config_ic_channel_hw(
        st, st->mode.cap.main_hal_ch, main_pol, TIM_ICSELECTION_DIRECTTI,
        h7tim_hal_ic_prescaler(st->fcfg->input_prescaler)));
    }
  else
    {
      OS_TRY(h7tim_config_ic_channel_hw(st, st->mode.cap.main_hal_ch,
                                        main_pol, TIM_ICSELECTION_DIRECTTI,
                                        TIM_ICPSC_DIV1));
    }

  st->active_psc = st->cfg->initial_psc;
  st->active_arr = full_arr;
  st->active_mode = OS_TIMER_MODE_CAPTURE;
  return OS_RESULT_OK;
}

static void h7tim_deinit_hal(stm32h7_timer_hw *st)
{
  switch (st->fcfg->mode)
    {
      case OS_TIMER_MODE_PERIODIC:
      case OS_TIMER_MODE_ONESHOT:
        (void)HAL_TIM_Base_DeInit(&st->htim);
        break;
      case OS_TIMER_MODE_ENCODER:
        (void)HAL_TIM_Encoder_DeInit(&st->htim);
        break;
      case OS_TIMER_MODE_CAPTURE:
        (void)HAL_TIM_IC_DeInit(&st->htim);
        break;
      default:
        break;
    }
}

/* =========================================================================
 * Backend Ops Implementation
 * =========================================================================
 */

static os_result stm32h7_timer_open(os_timer_backend *hw)
{
  stm32h7_timer_hw *st = OS_CONTAINER_OF(hw, stm32h7_timer_hw, base);
  os_result res;

  OS_TRY(os_device_clock_enable(st->dev));

  memset(&st->htim, 0, sizeof(st->htim));
  st->htim.Instance = st->cfg->instance;

  switch (st->fcfg->mode)
    {
      case OS_TIMER_MODE_PERIODIC:
      case OS_TIMER_MODE_ONESHOT:
        res = h7tim_open_counter_hw(st);
        break;
      case OS_TIMER_MODE_ENCODER:
        res = h7tim_open_encoder_hw(st);
        break;
      case OS_TIMER_MODE_CAPTURE:
        res = h7tim_open_capture_hw(st);
        break;
      default:
        res = h7tim_err(OS_INVALID_ARGUMENT, OS_TIMER_ERR_MODE_MISMATCH);
        break;
    }

  if (res.code != OS_OK)
    {
      os_device_clock_disable(st->dev);
      return res;
    }

  res = os_device_irq_attach(st->dev, 0u, &st->up_irq);
  if (res.code != OS_OK)
    {
      h7tim_deinit_hal(st);
      os_device_clock_disable(st->dev);
      return res;
    }
  st->up_irq_attached = true;

  if (st->cfg->has_split_cc_irq)
    {
      res = os_device_irq_attach(st->dev, 1u, &st->cc_irq);
      if (res.code != OS_OK)
        {
          (void)os_device_irq_detach(st->dev, 0u);
          st->up_irq_attached = false;
          h7tim_deinit_hal(st);
          os_device_clock_disable(st->dev);
          return res;
        }
      st->cc_irq_attached = true;
    }

  res = os_device_irq_enable(st->dev);
  if (res.code != OS_OK)
    {
      if (st->cc_irq_attached)
        {
          (void)os_device_irq_detach(st->dev, 1u);
          st->cc_irq_attached = false;
        }
      (void)os_device_irq_detach(st->dev, 0u);
      st->up_irq_attached = false;
      h7tim_deinit_hal(st);
      os_device_clock_disable(st->dev);
      return res;
    }

  st->opened = true;
  return OS_RESULT_OK;
}

static os_result stm32h7_timer_stop(os_timer_backend *hw)
{
  stm32h7_timer_hw *st = OS_CONTAINER_OF(hw, stm32h7_timer_hw, base);
  TIM_TypeDef *inst = st->cfg->instance;
  uint8_t max_ch = h7tim_max_channels(st->cfg->instance_number);
  irqstate_t flags;

  if (h7tim_is_counter_mode(st->fcfg->mode))
    {
      flags = spin_lock_irqsave(&st->lock);
      LL_TIM_DisableIT_UPDATE(inst);
      LL_TIM_DisableCounter(inst);
      if (st->cfg->has_trgo)
        {
          LL_TIM_SetTriggerOutput(inst, LL_TIM_TRGO_RESET);
        }
      LL_TIM_ClearFlag_UPDATE(inst);
      __DSB();
      spin_unlock_irqrestore(&st->lock, flags);
      return OS_RESULT_OK;
    }

  if (st->fcfg->mode == OS_TIMER_MODE_ENCODER)
    {
      os_result rc = OS_RESULT_OK;

      flags = spin_lock_irqsave(&st->lock);
      (void)tim_encoder_sample_locked(st);
      LL_TIM_DisableIT_UPDATE(inst);
      LL_TIM_DisableIT_CC3(inst);
      LL_TIM_DisableIT_CC4(inst);
      spin_unlock_irqrestore(&st->lock, flags);

      /* T11: Pair HAL_TIM_Encoder_Stop to reset ChannelState[] = READY */
      if (HAL_TIM_Encoder_Stop(&st->htim, TIM_CHANNEL_ALL) != HAL_OK)
        {
          rc = h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
        }

      flags = spin_lock_irqsave(&st->lock);
      LL_TIM_DisableCounter(inst);
      LL_TIM_ClearFlag_UPDATE(inst);
      LL_TIM_ClearFlag_CC3(inst);
      LL_TIM_ClearFlag_CC4(inst);
      __DSB();
      spin_unlock_irqrestore(&st->lock, flags);
      return rc;
    }

  if (st->fcfg->mode == OS_TIMER_MODE_CAPTURE)
    {
      os_result rc = OS_RESULT_OK;

      flags = spin_lock_irqsave(&st->lock);
      LL_TIM_DisableIT_UPDATE(inst);
      spin_unlock_irqrestore(&st->lock, flags);

      /* T11: Pair HAL_TIM_IC_Stop(_IT) to reset ChannelState[] = READY */
      if (HAL_TIM_IC_Stop_IT(&st->htim, st->mode.cap.main_hal_ch) != HAL_OK)
        {
          rc = h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
        }
      if (st->fcfg->capture_mode == OS_TIMER_CAPTURE_PWM_INPUT)
        {
          if (HAL_TIM_IC_Stop(&st->htim, st->mode.cap.aux_hal_ch) != HAL_OK &&
              rc.code == OS_OK)
            {
              rc = h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
            }
        }

      flags = spin_lock_irqsave(&st->lock);
      LL_TIM_DisableCounter(inst);
      h7tim_ll_clear_all_cap_flags(inst, max_ch);
      __DSB();
      spin_unlock_irqrestore(&st->lock, flags);
      return rc;
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_timer_close(os_timer_backend *hw)
{
  stm32h7_timer_hw *st = OS_CONTAINER_OF(hw, stm32h7_timer_hw, base);

  if (!st->opened)
    {
      return OS_RESULT_OK;
    }

  (void)stm32h7_timer_stop(hw);
  os_device_irq_disable(st->dev);

  if (st->cc_irq_attached)
    {
      (void)os_device_irq_detach(st->dev, 1u);
      st->cc_irq_attached = false;
    }

  if (st->up_irq_attached)
    {
      (void)os_device_irq_detach(st->dev, 0u);
      st->up_irq_attached = false;
    }

  h7tim_deinit_hal(st);
  os_device_clock_disable(st->dev);
  st->opened = false;
  return OS_RESULT_OK;
}

static os_result stm32h7_timer_start(os_timer_backend *hw,
                                     os_timer_mode active_mode,
                                     uint64_t period_ns,
                                     uint64_t *out_actual_period_ns)
{
  stm32h7_timer_hw *st = OS_CONTAINER_OF(hw, stm32h7_timer_hw, base);
  TIM_TypeDef *inst = st->cfg->instance;
  uint8_t max_ch = h7tim_max_channels(st->cfg->instance_number);
  irqstate_t flags;

  if (out_actual_period_ns != NULL)
    {
      *out_actual_period_ns = 0u;
    }

  if (h7tim_is_counter_mode(st->fcfg->mode))
    {
      uint32_t psc = 0u;
      uint32_t arr = 0u;
      uint64_t actual_ns = 0u;

      OS_TRY(h7tim_solve_counter_period(st->timer_clk_hz, period_ns,
                                        st->cfg->is_32bit,
                                        &psc, &arr, &actual_ns));

      flags = spin_lock_irqsave(&st->lock);
      if (st->cfg->has_trgo)
        {
          LL_TIM_SetTriggerOutput(inst, LL_TIM_TRGO_RESET);
        }
      LL_TIM_DisableCounter(inst);
      LL_TIM_SetOnePulseMode(inst,
                             (active_mode == OS_TIMER_MODE_ONESHOT)
                               ? LL_TIM_ONEPULSEMODE_SINGLE
                               : LL_TIM_ONEPULSEMODE_REPETITIVE);
      /* T2: Restore UDIS=0 & URS=1 so EGR.UG loads shadow PSC/ARR cleanly */
      LL_TIM_EnableUpdateEvent(inst);
      LL_TIM_SetUpdateSource(inst, LL_TIM_UPDATESOURCE_COUNTER);
      LL_TIM_EnableARRPreload(inst);
      LL_TIM_SetPrescaler(inst, psc);
      LL_TIM_SetAutoReload(inst, arr);
      LL_TIM_SetCounter(inst, 0u);
      LL_TIM_GenerateEvent_UPDATE(inst);
      LL_TIM_ClearFlag_UPDATE(inst);
      __DSB();

      if (st->cfg->has_trgo && st->fcfg->trgo != OS_TIMER_TRGO_NONE)
        {
          LL_TIM_SetTriggerOutput(inst, h7tim_ll_trgo(st->fcfg->trgo));
        }

      st->active_psc = psc;
      st->active_arr = arr;
      st->active_mode = active_mode;
      LL_TIM_EnableIT_UPDATE(inst);
      LL_TIM_EnableCounter(inst);
      spin_unlock_irqrestore(&st->lock, flags);

      if (out_actual_period_ns != NULL)
        {
          *out_actual_period_ns = actual_ns;
        }
      return OS_RESULT_OK;
    }

  if (st->fcfg->mode == OS_TIMER_MODE_ENCODER)
    {
      uint32_t init_cnt = st->cfg->is_32bit ? STM32H7_TIMER_HALF_32BIT
                                            : STM32H7_TIMER_HALF_16BIT;

      flags = spin_lock_irqsave(&st->lock);
      LL_TIM_DisableCounter(inst);
      LL_TIM_SetCounter(inst, init_cnt);
      st->mode.enc.last_cnt = init_cnt;
      st->mode.enc.raw_pos = 0;
      st->mode.enc.zero_offset = 0;
      LL_TIM_SetUpdateSource(inst, LL_TIM_UPDATESOURCE_COUNTER);
      LL_TIM_EnableUpdateEvent(inst);
      LL_TIM_ClearFlag_UPDATE(inst);
      LL_TIM_ClearFlag_CC3(inst);
      LL_TIM_ClearFlag_CC4(inst);
      __DSB();
      spin_unlock_irqrestore(&st->lock, flags);

      /* T1: Use HAL_TIM_Encoder_Start (NEVER Start_IT) + check HAL_OK */
      if (HAL_TIM_Encoder_Start(&st->htim, TIM_CHANNEL_ALL) != HAL_OK)
        {
          return h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
        }

      flags = spin_lock_irqsave(&st->lock);
      LL_TIM_EnableIT_UPDATE(inst);
      LL_TIM_EnableIT_CC3(inst);
      LL_TIM_EnableIT_CC4(inst);
      spin_unlock_irqrestore(&st->lock, flags);
      return OS_RESULT_OK;
    }

  if (st->fcfg->mode == OS_TIMER_MODE_CAPTURE)
    {
      HAL_StatusTypeDef hrc;

      flags = spin_lock_irqsave(&st->lock);
      LL_TIM_DisableCounter(inst);
      st->mode.cap.overflow_epochs = 0u;
      st->mode.cap.prev_ticks = 0u;
      st->mode.cap.pulse_start_ticks = 0u;
      st->mode.cap.synced = false;
      st->mode.cap.pulse_active = false;

      /* T6 & R2-P1-2: URS=1, UDIS=0, CNT=0, UG clears prescaler phase */
      LL_TIM_SetUpdateSource(inst, LL_TIM_UPDATESOURCE_COUNTER);
      LL_TIM_EnableUpdateEvent(inst);
      LL_TIM_SetCounter(inst, 0u);
      LL_TIM_GenerateEvent_UPDATE(inst);
      h7tim_ll_clear_all_cap_flags(inst, max_ch);
      __DSB();

      /* R2-P1-3: Unconditionally restore configured PULSE_WIDTH start polarity */
      if (st->fcfg->capture_mode == OS_TIMER_CAPTURE_PULSE_WIDTH)
        {
          LL_TIM_CC_DisableChannel(inst, st->mode.cap.main_ll_ch);
          LL_TIM_IC_SetPolarity(inst, st->mode.cap.main_ll_ch,
                                h7tim_ll_ic_polarity(st->fcfg->capture_edge));
          h7tim_ll_clear_cc_flag(inst, st->cfg->capture_channel);
        }

      LL_TIM_EnableIT_UPDATE(inst);

      if (st->fcfg->capture_mode == OS_TIMER_CAPTURE_PWM_INPUT)
        {
          hrc = HAL_TIM_IC_Start(&st->htim, st->mode.cap.aux_hal_ch);
          if (hrc != HAL_OK)
            {
              LL_TIM_DisableIT_UPDATE(inst);
              LL_TIM_DisableCounter(inst);
              spin_unlock_irqrestore(&st->lock, flags);
              return h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
            }

          LL_TIM_DisableCounter(inst);
          LL_TIM_SetCounter(inst, 0u);
          h7tim_ll_clear_all_cap_flags(inst, max_ch);

          hrc = HAL_TIM_IC_Start_IT(&st->htim, st->mode.cap.main_hal_ch);
          if (hrc != HAL_OK)
            {
              LL_TIM_DisableIT_UPDATE(inst);
              LL_TIM_DisableCounter(inst);
              spin_unlock_irqrestore(&st->lock, flags);
              (void)HAL_TIM_IC_Stop(&st->htim, st->mode.cap.aux_hal_ch);
              return h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
            }
        }
      else
        {
          hrc = HAL_TIM_IC_Start_IT(&st->htim, st->mode.cap.main_hal_ch);
          if (hrc != HAL_OK)
            {
              LL_TIM_DisableIT_UPDATE(inst);
              LL_TIM_DisableCounter(inst);
              spin_unlock_irqrestore(&st->lock, flags);
              return h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
            }
        }

      spin_unlock_irqrestore(&st->lock, flags);
      return OS_RESULT_OK;
    }

  return h7tim_err(OS_UNSUPPORTED, OS_TIMER_ERR_MODE_MISMATCH);
}

static os_result stm32h7_timer_set_period_ns(os_timer_backend *hw,
                                             uint64_t period_ns,
                                             uint64_t *out_actual_period_ns)
{
  stm32h7_timer_hw *st = OS_CONTAINER_OF(hw, stm32h7_timer_hw, base);
  TIM_TypeDef *inst = st->cfg->instance;
  uint32_t psc = 0u;
  uint32_t arr = 0u;
  uint64_t actual_ns = 0u;
  irqstate_t flags;

  OS_TRY(h7tim_solve_counter_period(st->timer_clk_hz, period_ns,
                                    st->cfg->is_32bit,
                                    &psc, &arr, &actual_ns));

  flags = spin_lock_irqsave(&st->lock);
  LL_TIM_DisableUpdateEvent(inst);
  LL_TIM_SetPrescaler(inst, psc);
  LL_TIM_SetAutoReload(inst, arr);
  st->active_psc = psc;
  st->active_arr = arr;
  LL_TIM_EnableUpdateEvent(inst);

  if (LL_TIM_IsEnabledCounter(inst) == 0u)
    {
      if (st->cfg->has_trgo)
        {
          LL_TIM_SetTriggerOutput(inst, LL_TIM_TRGO_RESET);
        }
      LL_TIM_SetUpdateSource(inst, LL_TIM_UPDATESOURCE_COUNTER);
      LL_TIM_GenerateEvent_UPDATE(inst);
      LL_TIM_ClearFlag_UPDATE(inst);
      __DSB();
    }
  spin_unlock_irqrestore(&st->lock, flags);

  if (out_actual_period_ns != NULL)
    {
      *out_actual_period_ns = actual_ns;
    }
  return OS_RESULT_OK;
}

static os_result stm32h7_timer_get_counter(os_timer_backend *hw,
                                           uint64_t *out_ticks,
                                           uint64_t *out_ns)
{
  stm32h7_timer_hw *st = OS_CONTAINER_OF(hw, stm32h7_timer_hw, base);
  TIM_TypeDef *inst = st->cfg->instance;
  uint64_t ticks = 0u;
  uint64_t ns = 0u;
  irqstate_t flags = spin_lock_irqsave(&st->lock);

  if (h7tim_is_counter_mode(st->fcfg->mode))
    {
      uint32_t cnt = LL_TIM_GetCounter(inst);
      uint64_t clk_ticks = (uint64_t)cnt * ((uint64_t)st->active_psc + 1u);
      ticks = (uint64_t)cnt;
      ns = h7tim_ticks_to_ns(clk_ticks, st->timer_clk_hz);
    }
  else if (st->fcfg->mode == OS_TIMER_MODE_ENCODER)
    {
      ticks = (uint64_t)tim_encoder_sample_locked(st);
      ns = 0u;
    }
  else if (st->fcfg->capture_mode == OS_TIMER_CAPTURE_PWM_INPUT)
    {
      uint32_t cnt = LL_TIM_GetCounter(inst);
      ticks = (uint64_t)cnt;
      ns = h7tim_ticks_to_ns(ticks, st->tick_hz);
    }
  else
    {
      /* Capture EDGE / PULSE_WIDTH: strict T8 CNT-first, UIF-second order */
      uint32_t cnt = LL_TIM_GetCounter(inst);
      bool uif = (LL_TIM_IsActiveFlag_UPDATE(inst) != 0u);
      uint32_t half_period = st->cfg->is_32bit ? STM32H7_TIMER_HALF_32BIT
                                               : STM32H7_TIMER_HALF_16BIT;
      uint32_t width_bits = st->cfg->is_32bit ? 32u : 16u;
      uint64_t epochs = (uif && cnt < half_period)
                          ? (st->mode.cap.overflow_epochs + UINT64_C(1))
                          : st->mode.cap.overflow_epochs;
      ticks = (epochs << width_bits) | (uint64_t)cnt;
      ns = h7tim_ticks_to_ns(ticks, st->tick_hz);
    }

  spin_unlock_irqrestore(&st->lock, flags);

  if (out_ticks != NULL)
    {
      *out_ticks = ticks;
    }
  if (out_ns != NULL)
    {
      *out_ns = ns;
    }
  return OS_RESULT_OK;
}

static os_result stm32h7_timer_encoder_read(os_timer_backend *hw,
                                            os_timer_encoder_sample *out)
{
  stm32h7_timer_hw *st = OS_CONTAINER_OF(hw, stm32h7_timer_hw, base);
  TIM_TypeDef *inst = st->cfg->instance;
  uint32_t cnt;
  os_timer_dir dir;
  int64_t raw;
  int64_t pos;
  int64_t wraps;
  int64_t wrap_divisor;
  irqstate_t flags = spin_lock_irqsave(&st->lock);

  cnt = tim_encoder_sample_locked(st);
  dir = (LL_TIM_GetDirection(inst) == LL_TIM_COUNTERDIRECTION_DOWN)
          ? OS_TIMER_DIR_DOWN
          : OS_TIMER_DIR_UP;
  raw = (int64_t)((uint64_t)st->mode.enc.raw_pos -
                  (uint64_t)st->mode.enc.zero_offset);

  /* T3: UB-free floor-div-2 for software X1 mode */
  if (st->fcfg->encoder_scale == OS_TIMER_ENCODER_X1)
    {
      pos = (raw >= 0) ? (raw / 2) : (((raw + 1) / 2) - 1);
    }
  else
    {
      pos = raw;
    }

  /* C11 portable division instead of implementation-defined signed shift */
  wrap_divisor = st->cfg->is_32bit ? (INT64_C(1) << 32) : INT64_C(65536);
  wraps = st->mode.enc.raw_pos / wrap_divisor;
  if (wraps > INT32_MAX)
    {
      wraps = INT32_MAX;
    }
  else if (wraps < INT32_MIN)
    {
      wraps = INT32_MIN;
    }

  spin_unlock_irqrestore(&st->lock, flags);

  out->position = pos;
  out->raw_counter = cnt;
  out->direction = dir;
  out->wraps = (int32_t)wraps;
  out->overflow_irqs = 0u; /* Stamped by timer.c under session.lock */
  return OS_RESULT_OK;
}

static os_result stm32h7_timer_encoder_reset(os_timer_backend *hw,
                                             int64_t initial_position)
{
  stm32h7_timer_hw *st = OS_CONTAINER_OF(hw, stm32h7_timer_hw, base);
  TIM_TypeDef *inst = st->cfg->instance;
  uint64_t scaled;
  irqstate_t flags;

  /* T3: Bounds check for X1 scaling */
  if (st->fcfg->encoder_scale == OS_TIMER_ENCODER_X1 &&
      (initial_position < (INT64_MIN / 2) ||
       initial_position > (INT64_MAX / 2)))
    {
      return h7tim_res(OS_INVALID_ARGUMENT);
    }

  scaled = (st->fcfg->encoder_scale == OS_TIMER_ENCODER_X1)
             ? ((uint64_t)initial_position << 1)
             : (uint64_t)initial_position;

  flags = spin_lock_irqsave(&st->lock);
  if (LL_TIM_IsEnabledCounter(inst) == 0u)
    {
      uint32_t init_cnt = st->cfg->is_32bit ? STM32H7_TIMER_HALF_32BIT
                                            : STM32H7_TIMER_HALF_16BIT;
      LL_TIM_SetCounter(inst, init_cnt);
      st->mode.enc.last_cnt = init_cnt;
      st->mode.enc.raw_pos = 0;
    }
  else
    {
      (void)tim_encoder_sample_locked(st);
    }
  st->mode.enc.zero_offset = (int64_t)((uint64_t)st->mode.enc.raw_pos - scaled);
  spin_unlock_irqrestore(&st->lock, flags);
  return OS_RESULT_OK;
}

static const os_timer_backend_ops g_stm32h7_timer_ops =
{
  .open          = stm32h7_timer_open,
  .close         = stm32h7_timer_close,
  .start         = stm32h7_timer_start,
  .stop          = stm32h7_timer_stop,
  .get_counter   = stm32h7_timer_get_counter,
  .set_period_ns = stm32h7_timer_set_period_ns,
  .encoder_read  = stm32h7_timer_encoder_read,
  .encoder_reset = stm32h7_timer_encoder_reset
};

/* =========================================================================
 * Driver Probe (Gate 6 Untrusted DTB Defense, Leaves Clock Parked)
 * =========================================================================
 */

static os_result stm32h7_timer_probe(
  const os_device_desc *dev,
  const struct stm32h7_timer_driver_config *cfg)
{
  const os_timer_family_config_t *fcfg;
  stm32h7_timer_hw *st;
  TIM_TypeDef *expected_inst;
  uint8_t max_ch;
  uint32_t clk_hz;
  uint32_t caps = 0u;
  bool expected_split;

  if (dev == NULL || cfg == NULL || dev->drv_priv == 0u ||
      dev->family != OS_FAMILY_TIMER || dev->family_config == NULL)
    {
      return h7tim_res(OS_INVALID_ARGUMENT);
    }

  fcfg = (const os_timer_family_config_t *)(uintptr_t)dev->family_config;

  /* Gate 6: Verify DTB hardware descriptors against real silicon CMSIS macros */
  expected_inst = h7tim_instance_for_number(cfg->instance_number);
  if (expected_inst == NULL || cfg->instance != expected_inst)
    {
      return h7tim_res(OS_INVALID_ARGUMENT);
    }

  if (cfg->apb_bus != h7tim_expected_apb_bus(cfg->instance_number))
    {
      return h7tim_res(OS_INVALID_ARGUMENT);
    }

  if (cfg->initial_psc > UINT32_C(65535))
    {
      return h7tim_res(OS_INVALID_ARGUMENT);
    }

  if (!cfg->is_32bit && cfg->initial_arr > STM32H7_TIMER_ARR_MAX_16BIT)
    {
      return h7tim_res(OS_INVALID_ARGUMENT);
    }

  if ((IS_TIM_32B_COUNTER_INSTANCE(expected_inst) != 0) != cfg->is_32bit ||
      (IS_TIM_ENCODER_INTERFACE_INSTANCE(expected_inst) != 0) != cfg->has_encoder ||
      (IS_TIM_SLAVE_INSTANCE(expected_inst) != 0) != cfg->has_slave_mode ||
      (IS_TIM_MASTER_INSTANCE(expected_inst) != 0) != cfg->has_trgo)
    {
      return h7tim_res(OS_INVALID_ARGUMENT);
    }

  max_ch = h7tim_max_channels(cfg->instance_number);
  expected_split = ((cfg->instance_number == 1u || cfg->instance_number == 8u) &&
                    (fcfg->mode == OS_TIMER_MODE_CAPTURE ||
                     fcfg->mode == OS_TIMER_MODE_ENCODER));
  if (cfg->has_split_cc_irq != expected_split)
    {
      return h7tim_res(OS_INVALID_ARGUMENT);
    }

  if (fcfg->mode == OS_TIMER_MODE_CAPTURE)
    {
      if (max_ch == 0u || cfg->capture_channel < 1u ||
          cfg->capture_channel > max_ch)
        {
          return h7tim_res(OS_INVALID_ARGUMENT);
        }
      if (fcfg->capture_mode == OS_TIMER_CAPTURE_PWM_INPUT &&
          (!cfg->has_slave_mode || max_ch < 2u ||
           (cfg->capture_channel != 1u && cfg->capture_channel != 2u)))
        {
          return h7tim_res(OS_INVALID_ARGUMENT);
        }
    }
  else if (cfg->capture_channel != 0u)
    {
      return h7tim_res(OS_INVALID_ARGUMENT);
    }

  if (fcfg->mode == OS_TIMER_MODE_ENCODER && !cfg->has_encoder)
    {
      return h7tim_res(OS_INVALID_ARGUMENT);
    }

  clk_hz = stm32h7_tim_clock_hz(cfg->apb_bus);
  if (clk_hz == 0u)
    {
      return h7tim_err(OS_UNAVAILABLE, OS_TIMER_ERR_HW_FAULT);
    }

  /* Silence hardware while probe clock is held by boot.c (T10) */
  LL_TIM_DisableCounter(expected_inst);
  LL_TIM_DisableIT_UPDATE(expected_inst);
  if (cfg->has_trgo)
    {
      LL_TIM_SetTriggerOutput(expected_inst, LL_TIM_TRGO_RESET);
    }
  h7tim_ll_clear_all_cap_flags(expected_inst, max_ch);
  __DSB();

  /* Build capability bitmask */
  caps |= (uint32_t)OS_TIMER_CAP_PERIODIC | (uint32_t)OS_TIMER_CAP_ONESHOT;
  if (cfg->is_32bit)
    {
      caps |= (uint32_t)OS_TIMER_CAP_WIDTH_32BIT;
    }
  if (cfg->has_trgo)
    {
      caps |= (uint32_t)OS_TIMER_CAP_TRGO;
    }
  if (cfg->has_encoder)
    {
      caps |= (uint32_t)OS_TIMER_CAP_ENCODER;
    }
  if (max_ch > 0u)
    {
      caps |= (uint32_t)OS_TIMER_CAP_CAPTURE;
    }
  if (cfg->has_slave_mode && max_ch >= 2u)
    {
      caps |= (uint32_t)OS_TIMER_CAP_CAPTURE_PWM_IN;
    }

  st = (stm32h7_timer_hw *)(uintptr_t)dev->drv_priv;
  memset(st, 0, sizeof(*st));
  spin_lock_init(&st->lock);

  st->dev = dev;
  st->cfg = cfg;
  st->fcfg = fcfg;
  st->timer_clk_hz = clk_hz;
  st->tick_hz = (fcfg->mode == OS_TIMER_MODE_CAPTURE)
                  ? (clk_hz / (cfg->initial_psc + 1u))
                  : (h7tim_is_counter_mode(fcfg->mode)
                       ? (clk_hz / (cfg->initial_psc + 1u))
                       : 0u);
  st->active_psc = cfg->initial_psc;
  st->active_arr = cfg->initial_arr;
  st->active_mode = fcfg->mode;
  if (h7tim_is_counter_mode(fcfg->mode))
    {
      st->up_irq.on_irq = stm32h7_timer_counter_up_isr;
    }
  else if (fcfg->mode == OS_TIMER_MODE_ENCODER)
    {
      st->up_irq.on_irq = stm32h7_timer_encoder_up_isr;
      st->cc_irq.on_irq = stm32h7_timer_encoder_cc_isr;
    }
  else
    {
      st->up_irq.on_irq = stm32h7_timer_capture_up_isr;
      st->cc_irq.on_irq = stm32h7_timer_capture_cc_isr;
    }

  st->base.ops = &g_stm32h7_timer_ops;
  st->base.info.caps = caps;
  st->base.info.default_mode = fcfg->mode;
  st->base.info.timer_clk_hz = clk_hz;
  st->base.info.tick_hz = st->tick_hz;
  st->base.info.counter_bits = cfg->is_32bit ? 32u : 16u;
  st->base.info.trgo = fcfg->trgo;
  st->base.info.encoder_scale = fcfg->encoder_scale;
  st->base.info.capture_mode = fcfg->capture_mode;
  st->base.info.capture_edge = fcfg->capture_edge;
  st->base.info.capture_channel = cfg->capture_channel;
  st->base.info.input_filter = fcfg->input_filter;
  st->base.info.input_prescaler = fcfg->input_prescaler;
  st->base.info.period_mutable = fcfg->period_mutable;

  return os_timer_register_device(dev, &st->base);
}

OS_DRIVER_WITH_PRIV(stm32h7_timer_driver,
                    struct stm32h7_timer_driver_config,
                    stm32h7_timer_priv_storage,
                    stm32h7_timer_probe);
