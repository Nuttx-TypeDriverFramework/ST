/* STM32H7 Unified Advanced Hardware Timer Driver
 * (OS_FAMILY_TIMER = 26u, OS_DOMAIN_TIMER = 7u, Stage 30, IsSessionParked = true)
 *
 * Implements all three static timer modes over STM32H743 (RM0433) and
 * STM32H723 (RM0468):
 *  - Mode 1: Counter (Periodic / One-Shot, TRGO, race-free live set_period_ns)
 *  - Mode 2: Quadrature Encoder (X1/X2/X4, 3-checkpoint modular 64-bit)
 *  - Mode 3: Input Capture (Edge / Pulse Width / Dual-Channel PWM Input)
 *
 * Strictly ST HAL_TIM_* control plane + LL_TIM_* data/ISR plane (zero raw
 * register writes), closing silicon/HAL traps T1..T11 and Wave 4 TIMER-P1-1/2.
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
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_timer.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_tim.h>

#include "stm32h7_res_helpers.h"
#include "stm32h7_tim_common.h"

#define STM32H7_TIMER_HALF_16BIT  UINT32_C(0x8000)
#define STM32H7_TIMER_HALF_32BIT  UINT32_C(0x80000000)
#define STM32H7_TIMER_CP3_16BIT   UINT32_C(0x5555)
#define STM32H7_TIMER_CP4_16BIT   UINT32_C(0xAAAA)
#define STM32H7_TIMER_CP3_32BIT   UINT32_C(0x55555555)
#define STM32H7_TIMER_CP4_32BIT   UINT32_C(0xAAAAAAAA)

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
  os_timer_mode                             active_mode;
  bool                                      opened;
  bool                                      up_irq_attached;
  bool                                      cc_irq_attached;
  union
  {
    struct
    {
      uint32_t pending_psc;
      bool     has_pending_psc;
      bool     pending_psc_skip_uif;
    } cnt;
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
      bool     synced;
      bool     pulse_active;
    } cap;
  } mode;
} stm32h7_timer_hw;

typedef struct h7tim_cap_raw
{
  uint64_t ts_ticks;
  uint64_t period_ticks;
  uint64_t pulse_ticks;
  uint32_t tick_hz;
  bool     has_ts;
  bool     has_period;
  bool     has_pulse;
} h7tim_cap_raw;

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

static inline void h7tim_clear_pending_psc_locked(stm32h7_timer_hw *st)
{
  st->mode.cnt.pending_psc = 0u;
  st->mode.cnt.has_pending_psc = false;
  st->mode.cnt.pending_psc_skip_uif = false;
}

/* =========================================================================
 * 4-Entry Channel LUTs & Expected IRQ Mapping
 * ========================================================================= */

static uint32_t h7tim_get_cc1(const TIM_TypeDef *i) { return LL_TIM_IC_GetCaptureCH1(i); }
static uint32_t h7tim_get_cc2(const TIM_TypeDef *i) { return LL_TIM_IC_GetCaptureCH2(i); }
static uint32_t h7tim_get_cc3(const TIM_TypeDef *i) { return LL_TIM_IC_GetCaptureCH3(i); }
static uint32_t h7tim_get_cc4(const TIM_TypeDef *i) { return LL_TIM_IC_GetCaptureCH4(i); }

static uint32_t h7tim_act_cc1(const TIM_TypeDef *i) { return LL_TIM_IsActiveFlag_CC1(i); }
static uint32_t h7tim_act_cc2(const TIM_TypeDef *i) { return LL_TIM_IsActiveFlag_CC2(i); }
static uint32_t h7tim_act_cc3(const TIM_TypeDef *i) { return LL_TIM_IsActiveFlag_CC3(i); }
static uint32_t h7tim_act_cc4(const TIM_TypeDef *i) { return LL_TIM_IsActiveFlag_CC4(i); }

static uint32_t h7tim_it_cc1(const TIM_TypeDef *i) { return LL_TIM_IsEnabledIT_CC1(i); }
static uint32_t h7tim_it_cc2(const TIM_TypeDef *i) { return LL_TIM_IsEnabledIT_CC2(i); }
static uint32_t h7tim_it_cc3(const TIM_TypeDef *i) { return LL_TIM_IsEnabledIT_CC3(i); }
static uint32_t h7tim_it_cc4(const TIM_TypeDef *i) { return LL_TIM_IsEnabledIT_CC4(i); }

static void h7tim_clr_cc1(TIM_TypeDef *i) { LL_TIM_ClearFlag_CC1(i); }
static void h7tim_clr_cc2(TIM_TypeDef *i) { LL_TIM_ClearFlag_CC2(i); }
static void h7tim_clr_cc3(TIM_TypeDef *i) { LL_TIM_ClearFlag_CC3(i); }
static void h7tim_clr_cc4(TIM_TypeDef *i) { LL_TIM_ClearFlag_CC4(i); }

static uint32_t h7tim_act_ovr1(const TIM_TypeDef *i) { return LL_TIM_IsActiveFlag_CC1OVR(i); }
static uint32_t h7tim_act_ovr2(const TIM_TypeDef *i) { return LL_TIM_IsActiveFlag_CC2OVR(i); }
static uint32_t h7tim_act_ovr3(const TIM_TypeDef *i) { return LL_TIM_IsActiveFlag_CC3OVR(i); }
static uint32_t h7tim_act_ovr4(const TIM_TypeDef *i) { return LL_TIM_IsActiveFlag_CC4OVR(i); }

static void h7tim_clr_ovr1(TIM_TypeDef *i) { LL_TIM_ClearFlag_CC1OVR(i); }
static void h7tim_clr_ovr2(TIM_TypeDef *i) { LL_TIM_ClearFlag_CC2OVR(i); }
static void h7tim_clr_ovr3(TIM_TypeDef *i) { LL_TIM_ClearFlag_CC3OVR(i); }
static void h7tim_clr_ovr4(TIM_TypeDef *i) { LL_TIM_ClearFlag_CC4OVR(i); }

typedef struct h7tim_ch_ops
{
  uint32_t  hal_ch;
  uint32_t (*get_cap)(const TIM_TypeDef *inst);
  uint32_t (*is_cc_active)(const TIM_TypeDef *inst);
  uint32_t (*is_cc_it)(const TIM_TypeDef *inst);
  void     (*clear_cc)(TIM_TypeDef *inst);
  uint32_t (*is_ovr_active)(const TIM_TypeDef *inst);
  void     (*clear_ovr)(TIM_TypeDef *inst);
} h7tim_ch_ops;

static const h7tim_ch_ops k_h7tim_ch[4] =
{
  { TIM_CHANNEL_1, h7tim_get_cc1, h7tim_act_cc1, h7tim_it_cc1,
    h7tim_clr_cc1, h7tim_act_ovr1, h7tim_clr_ovr1 },
  { TIM_CHANNEL_2, h7tim_get_cc2, h7tim_act_cc2, h7tim_it_cc2,
    h7tim_clr_cc2, h7tim_act_ovr2, h7tim_clr_ovr2 },
  { TIM_CHANNEL_3, h7tim_get_cc3, h7tim_act_cc3, h7tim_it_cc3,
    h7tim_clr_cc3, h7tim_act_ovr3, h7tim_clr_ovr3 },
  { TIM_CHANNEL_4, h7tim_get_cc4, h7tim_act_cc4, h7tim_it_cc4,
    h7tim_clr_cc4, h7tim_act_ovr4, h7tim_clr_ovr4 }
};

static inline const h7tim_ch_ops *h7tim_ch(uint8_t ch)
{
  return (ch >= 1u && ch <= 4u) ? &k_h7tim_ch[ch - 1u] : &k_h7tim_ch[0];
}

static bool h7tim_read_clear_ovr(TIM_TypeDef *inst, uint8_t ch)
{
  const h7tim_ch_ops *ops = h7tim_ch(ch);

  if (ops->is_ovr_active(inst) != 0u)
    {
      ops->clear_ovr(inst);
      return true;
    }

  return false;
}

static void h7tim_clear_all_cap_flags(TIM_TypeDef *inst, uint8_t max_ch)
{
  uint8_t i;
  uint8_t limit = (max_ch > 4u) ? 4u : max_ch;

  LL_TIM_ClearFlag_UPDATE(inst);
  for (i = 0u; i < limit; i++)
    {
      k_h7tim_ch[i].clear_cc(inst);
      k_h7tim_ch[i].clear_ovr(inst);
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

static bool h7tim_expected_irqs(uint32_t num,
                                IRQn_Type *out_up,
                                IRQn_Type *out_cc)
{
  typedef struct h7tim_irq_row
  {
    uint8_t   num;
    IRQn_Type up;
    IRQn_Type cc;
  } h7tim_irq_row;

  static const h7tim_irq_row k_irqs[] =
  {
    { 1u,  TIM1_UP_IRQn,            TIM1_CC_IRQn },
    { 2u,  TIM2_IRQn,               TIM2_IRQn },
    { 3u,  TIM3_IRQn,               TIM3_IRQn },
    { 4u,  TIM4_IRQn,               TIM4_IRQn },
    { 5u,  TIM5_IRQn,               TIM5_IRQn },
    { 6u,  TIM6_DAC_IRQn,           TIM6_DAC_IRQn },
    { 7u,  TIM7_IRQn,               TIM7_IRQn },
    { 8u,  TIM8_UP_TIM13_IRQn,      TIM8_CC_IRQn },
    { 12u, TIM8_BRK_TIM12_IRQn,     TIM8_BRK_TIM12_IRQn },
    { 13u, TIM8_UP_TIM13_IRQn,      TIM8_UP_TIM13_IRQn },
    { 14u, TIM8_TRG_COM_TIM14_IRQn, TIM8_TRG_COM_TIM14_IRQn },
    { 15u, TIM15_IRQn,              TIM15_IRQn },
    { 16u, TIM16_IRQn,              TIM16_IRQn },
    { 17u, TIM17_IRQn,              TIM17_IRQn },
#ifdef TIM23
    { 23u, TIM23_IRQn,              TIM23_IRQn },
#endif
#ifdef TIM24
    { 24u, TIM24_IRQn,              TIM24_IRQn },
#endif
  };
  size_t i;

  for (i = 0u; i < (sizeof(k_irqs) / sizeof(k_irqs[0])); i++)
    {
      if ((uint32_t)k_irqs[i].num == num)
        {
          *out_up = k_irqs[i].up;
          *out_cc = k_irqs[i].cc;
          return true;
        }
    }

  return false;
}

static os_result __attribute__((noinline))
h7tim_solve_counter_period(uint32_t clk_hz,
                           uint64_t period_ns,
                           bool is_32bit,
                           uint32_t *out_psc,
                           uint32_t *out_arr,
                           uint64_t *out_actual_ns)
{
  uint32_t arr_max = is_32bit ? STM32H7_TIM_FULL_ARR_32BIT
                              : STM32H7_TIM_FULL_ARR_16BIT;
  uint32_t psc = 0u;
  uint32_t arr = 0u;

  if (!stm32h7_tim_solve_period(period_ns, clk_hz, arr_max, &psc, &arr))
    {
      return h7tim_err(OS_INVALID_ARGUMENT, OS_TIMER_ERR_PERIOD_RANGE);
    }

  *out_psc = psc;
  *out_arr = arr;
  if (out_actual_ns != NULL)
    {
      uint64_t actual_ticks = ((uint64_t)psc + UINT64_C(1)) *
                              ((uint64_t)arr + UINT64_C(1));
      *out_actual_ns = stm32h7_tim_ticks_to_ns(actual_ticks, clk_hz);
    }

  return OS_RESULT_OK;
}

/* =========================================================================
 * Encoder 3-Checkpoint Modular 64-bit Sampler
 * ========================================================================= */

static uint32_t tim_encoder_sample_locked(stm32h7_timer_hw *st)
{
  uint32_t cnt = LL_TIM_GetCounter(st->cfg->instance);
  int64_t delta = st->cfg->is_32bit
    ? (int64_t)(int32_t)(cnt - st->mode.enc.last_cnt)
    : (int64_t)(int16_t)((uint16_t)cnt - (uint16_t)st->mode.enc.last_cnt);

  /* Unsigned addition avoids signed 64-bit overflow UB across long runs */
  st->mode.enc.raw_pos =
      (int64_t)((uint64_t)st->mode.enc.raw_pos + (uint64_t)delta);
  st->mode.enc.last_cnt = cnt;
  return cnt;
}

/* =========================================================================
 * ISRs (100% ST LL; 64-bit divisions execute strictly outside st->lock)
 * ========================================================================= */

static bool h7tim_consume_uif_locked(stm32h7_timer_hw *st, bool *out_oneshot)
{
  TIM_TypeDef *inst = st->cfg->instance;

  *out_oneshot = false;
  if (LL_TIM_IsActiveFlag_UPDATE(inst) == 0u ||
      LL_TIM_IsEnabledIT_UPDATE(inst) == 0u)
    {
      return false;
    }

  LL_TIM_ClearFlag_UPDATE(inst);

  /* TIMER-P1-2 (G1-P1-5): skip UIF that predated set_period_ns() */
  if (st->mode.cnt.pending_psc_skip_uif)
    {
      st->mode.cnt.pending_psc_skip_uif = false;
    }
  else if (st->mode.cnt.has_pending_psc)
    {
      st->active_psc = st->mode.cnt.pending_psc;
      st->mode.cnt.has_pending_psc = false;
    }

  *out_oneshot = (st->active_mode == OS_TIMER_MODE_ONESHOT);
  if (*out_oneshot)
    {
      LL_TIM_DisableIT_UPDATE(inst);
      if (st->cfg->has_trgo)
        {
          LL_TIM_SetTriggerOutput(inst, LL_TIM_TRGO_RESET);
        }
      h7tim_clear_pending_psc_locked(st);
    }

  return true;
}

static void stm32h7_timer_counter_isr(stm32h7_timer_hw *st)
{
  bool fired;
  bool oneshot = false;
  irqstate_t flags = spin_lock_irqsave(&st->lock);

  fired = h7tim_consume_uif_locked(st, &oneshot);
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

  spin_unlock_irqrestore(&st->lock, flags);

  if (had_overflow)
    {
      os_timer_hw_notify_overflow(&st->base, (uint64_t)ovf_cnt);
    }
}

static void h7tim_capture_pwm_input_locked(stm32h7_timer_hw *st,
                                           h7tim_cap_raw *raw,
                                           bool *out_have_capture,
                                           bool *out_ovr)
{
  TIM_TypeDef *inst = st->cfg->instance;
  uint8_t main_ch = st->cfg->capture_channel;
  uint8_t aux_ch = (main_ch == 1u) ? 2u : 1u;
  uint32_t period_raw = h7tim_ch(main_ch)->get_cap(inst);
  uint32_t pulse_raw = h7tim_ch(aux_ch)->get_cap(inst);
  bool uif = (LL_TIM_IsActiveFlag_UPDATE(inst) != 0u);
  bool main_ovr = h7tim_read_clear_ovr(inst, main_ch);
  bool aux_ovr = h7tim_read_clear_ovr(inst, aux_ch);

  h7tim_ch(aux_ch)->clear_cc(inst);
  *out_ovr = main_ovr || aux_ovr;

  if (uif)
    {
      /* TIMER-P1-1 (G1-P2-4): counter overflowed on/before this edge so CCR
       * is aliased. Discard sample, suppress overcapture notification, clear
       * synced, and leave UIF intact for Step 2 to increment overflow_epochs
       * and emit had_overflow normally.
       */
      st->mode.cap.synced = false;
      *out_have_capture = false;
      *out_ovr = false;
      return;
    }

  if (!st->mode.cap.synced)
    {
      st->mode.cap.synced = true;
      return;
    }

  if (period_raw > 0u)
    {
      raw->period_ticks = (uint64_t)period_raw;
      raw->pulse_ticks = (pulse_raw <= period_raw)
                           ? (uint64_t)pulse_raw
                           : (uint64_t)period_raw;
      raw->has_period = true;
      raw->has_pulse = true;
      *out_have_capture = true;
    }
}

static uint64_t h7tim_read_capture_ts_locked(const stm32h7_timer_hw *st,
                                             uint8_t main_ch)
{
  TIM_TypeDef *inst = st->cfg->instance;
  /* T8 strict reverse read: CCR FIRST (clears CCxIF), UIF SECOND */
  uint32_t ccr = h7tim_ch(main_ch)->get_cap(inst);
  bool uif = (LL_TIM_IsActiveFlag_UPDATE(inst) != 0u);
  uint32_t half_period = st->cfg->is_32bit ? STM32H7_TIMER_HALF_32BIT
                                           : STM32H7_TIMER_HALF_16BIT;
  uint32_t width_bits = st->cfg->is_32bit ? 32u : 16u;
  uint64_t epoch = (uif && ccr < half_period)
                     ? (st->mode.cap.overflow_epochs + UINT64_C(1))
                     : st->mode.cap.overflow_epochs;

  return (epoch << width_bits) | (uint64_t)ccr;
}

static void h7tim_capture_edge_locked(stm32h7_timer_hw *st,
                                      uint64_t ts_ticks,
                                      h7tim_cap_raw *raw,
                                      bool *out_have_capture)
{
  raw->ts_ticks = ts_ticks;
  raw->has_ts = true;
  if (st->mode.cap.synced && ts_ticks >= st->mode.cap.prev_ticks)
    {
      raw->period_ticks = ts_ticks - st->mode.cap.prev_ticks;
      raw->has_period = true;
    }
  st->mode.cap.prev_ticks = ts_ticks;
  st->mode.cap.synced = true;
  *out_have_capture = true;
}

static void h7tim_capture_pulse_width_locked(stm32h7_timer_hw *st,
                                             uint64_t ts_ticks,
                                             bool ovr,
                                             h7tim_cap_raw *raw,
                                             bool *out_have_capture)
{
  TIM_TypeDef *inst = st->cfg->instance;
  uint8_t main_ch = st->cfg->capture_channel;
  uint32_t start_pol = h7tim_ll_ic_polarity(st->fcfg->capture_edge);
  uint32_t end_pol = (st->fcfg->capture_edge == OS_TIMER_EDGE_FALLING)
                       ? LL_TIM_IC_POLARITY_RISING
                       : LL_TIM_IC_POLARITY_FALLING;
  uint32_t next_pol;

  if (ovr)
    {
      /* Missed edge invalidates polarity phase: resync from start edge */
      st->mode.cap.pulse_active = false;
      st->mode.cap.synced = false;
      next_pol = start_pol;
      *out_have_capture = false;
    }
  else if (!st->mode.cap.pulse_active)
    {
      st->mode.cap.pulse_start_ticks = ts_ticks;
      st->mode.cap.pulse_active = true;
      next_pol = end_pol;
    }
  else
    {
      uint64_t pulse_t = (ts_ticks >= st->mode.cap.pulse_start_ticks)
                           ? (ts_ticks - st->mode.cap.pulse_start_ticks)
                           : 0u;
      uint64_t period_t = 0u;

      if (st->mode.cap.synced &&
          st->mode.cap.pulse_start_ticks >= st->mode.cap.prev_ticks)
        {
          period_t = st->mode.cap.pulse_start_ticks - st->mode.cap.prev_ticks;
        }

      st->mode.cap.prev_ticks = st->mode.cap.pulse_start_ticks;
      st->mode.cap.synced = true;
      st->mode.cap.pulse_active = false;
      next_pol = start_pol;

      raw->ts_ticks = ts_ticks;
      raw->pulse_ticks = pulse_t;
      raw->period_ticks = period_t;
      raw->has_ts = true;
      raw->has_pulse = true;
      raw->has_period = true;
      *out_have_capture = true;
    }

  /* Toggle polarity inside CCxE=0 window (R2-P1-3) */
  LL_TIM_CC_DisableChannel(inst, st->mode.cap.main_ll_ch);
  LL_TIM_IC_SetPolarity(inst, st->mode.cap.main_ll_ch, next_pol);
  h7tim_ch(main_ch)->clear_cc(inst);
  LL_TIM_CC_EnableChannel(inst, st->mode.cap.main_ll_ch);
}

static void __attribute__((noinline))
h7tim_capture_finalize_sample(const h7tim_cap_raw *raw,
                              os_timer_capture_sample *sample)
{
  memset(sample, 0, sizeof(*sample));
  if (raw->has_ts)
    {
      sample->timestamp_ticks = raw->ts_ticks;
      sample->timestamp_ns = stm32h7_tim_ticks_to_ns(raw->ts_ticks, raw->tick_hz);
    }
  if (raw->has_period)
    {
      sample->period_ticks = raw->period_ticks;
      sample->period_ns = stm32h7_tim_ticks_to_ns(raw->period_ticks, raw->tick_hz);
    }
  if (raw->has_pulse)
    {
      sample->pulse_ticks = raw->pulse_ticks;
      sample->pulse_ns = stm32h7_tim_ticks_to_ns(raw->pulse_ticks, raw->tick_hz);
      sample->duty_ppm = stm32h7_tim_ratio_to_ppm(raw->pulse_ticks,
                                                  raw->period_ticks);
    }
}

static void stm32h7_timer_capture_isr(stm32h7_timer_hw *st)
{
  TIM_TypeDef *inst = st->cfg->instance;
  uint8_t main_ch = st->cfg->capture_channel;
  const h7tim_ch_ops *mops = h7tim_ch(main_ch);
  h7tim_cap_raw raw;
  bool have_capture = false;
  bool ovr = false;
  bool had_overflow = false;
  uint32_t ovf_cnt = 0u;
  irqstate_t flags;

  memset(&raw, 0, sizeof(raw));
  flags = spin_lock_irqsave(&st->lock);
  raw.tick_hz = st->tick_hz;

  /* Step 1 (T8): drain pending CCxIF && CCxIE BEFORE processing UIF */
  if (mops->is_cc_active(inst) != 0u && mops->is_cc_it(inst) != 0u)
    {
      if (st->fcfg->capture_mode == OS_TIMER_CAPTURE_PWM_INPUT)
        {
          h7tim_capture_pwm_input_locked(st, &raw, &have_capture, &ovr);
        }
      else
        {
          uint64_t ts_ticks = h7tim_read_capture_ts_locked(st, main_ch);
          ovr = h7tim_read_clear_ovr(inst, main_ch);
          if (st->fcfg->capture_mode == OS_TIMER_CAPTURE_EDGE)
            {
              h7tim_capture_edge_locked(st, ts_ticks, &raw, &have_capture);
            }
          else
            {
              h7tim_capture_pulse_width_locked(st, ts_ticks, ovr,
                                               &raw, &have_capture);
            }
        }
    }

  /* Step 2: Process UIF && UIE after CCxIF has been drained */
  if (LL_TIM_IsActiveFlag_UPDATE(inst) != 0u &&
      LL_TIM_IsEnabledIT_UPDATE(inst) != 0u)
    {
      st->mode.cap.overflow_epochs++;
      LL_TIM_ClearFlag_UPDATE(inst);
      if (st->fcfg->capture_mode == OS_TIMER_CAPTURE_PWM_INPUT)
        {
          st->mode.cap.synced = false;
        }
      had_overflow = true;
      ovf_cnt = LL_TIM_GetCounter(inst);
    }

  spin_unlock_irqrestore(&st->lock, flags);

  /* Perform 64-bit divisions strictly outside spinlock (TIMER-P2-3) */
  if (have_capture)
    {
      os_timer_capture_sample sample;
      h7tim_capture_finalize_sample(&raw, &sample);
      os_timer_hw_notify_capture(&st->base, &sample, ovr);
    }
  else if (ovr)
    {
      os_timer_hw_notify_overcapture(&st->base);
    }

  if (had_overflow)
    {
      os_timer_hw_notify_overflow(&st->base, (uint64_t)ovf_cnt);
    }
}

static void stm32h7_timer_counter_up_isr(os_irq_listener *self)
{
  stm32h7_timer_counter_isr(OS_CONTAINER_OF(self, stm32h7_timer_hw, up_irq));
}

static void stm32h7_timer_encoder_up_isr(os_irq_listener *self)
{
  stm32h7_timer_encoder_isr(OS_CONTAINER_OF(self, stm32h7_timer_hw, up_irq));
}

static void stm32h7_timer_encoder_cc_isr(os_irq_listener *self)
{
  stm32h7_timer_encoder_isr(OS_CONTAINER_OF(self, stm32h7_timer_hw, cc_irq));
}

static void stm32h7_timer_capture_up_isr(os_irq_listener *self)
{
  stm32h7_timer_capture_isr(OS_CONTAINER_OF(self, stm32h7_timer_hw, up_irq));
}

static void stm32h7_timer_capture_cc_isr(os_irq_listener *self)
{
  stm32h7_timer_capture_isr(OS_CONTAINER_OF(self, stm32h7_timer_hw, cc_irq));
}

/* =========================================================================
 * Isolated Small HAL Control-Plane Helpers (Stack Frame < 96 B Each)
 * ========================================================================= */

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

  stm32h7_tim_set_up_mode(inst, st->cfg->is_32bit);

  if (st->cfg->has_trgo && st->fcfg->trgo != OS_TIMER_TRGO_NONE)
    {
      TIM_MasterConfigTypeDef mcfg;
      memset(&mcfg, 0, sizeof(mcfg));
      mcfg.MasterOutputTrigger = TIM_TRGO_RESET;
      mcfg.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
      if (HAL_TIMEx_MasterConfigSynchronization(&st->htim, &mcfg) != HAL_OK)
        {
          return h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
        }
    }

  st->active_psc = st->cfg->initial_psc;
  st->active_mode = st->fcfg->mode;
  h7tim_clear_pending_psc_locked(st);
  return OS_RESULT_OK;
}

static os_result __attribute__((noinline))
h7tim_open_encoder_hw(stm32h7_timer_hw *st)
{
  TIM_TypeDef *inst = st->cfg->instance;
  TIM_Encoder_InitTypeDef enc;
  uint32_t full_arr = st->cfg->is_32bit ? STM32H7_TIM_FULL_ARR_32BIT
                                        : STM32H7_TIM_FULL_ARR_16BIT;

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

  /* T4: Internal CH3/CH4 frozen checkpoints at 1/3 & 2/3 full-scale */
  LL_TIM_CC_DisableChannel(inst, LL_TIM_CHANNEL_CH3 | LL_TIM_CHANNEL_CH4);
  LL_TIM_OC_SetMode(inst, LL_TIM_CHANNEL_CH3, LL_TIM_OCMODE_FROZEN);
  LL_TIM_OC_SetMode(inst, LL_TIM_CHANNEL_CH4, LL_TIM_OCMODE_FROZEN);
  LL_TIM_OC_SetCompareCH3(inst, st->cfg->is_32bit ? STM32H7_TIMER_CP3_32BIT
                                                  : STM32H7_TIMER_CP3_16BIT);
  LL_TIM_OC_SetCompareCH4(inst, st->cfg->is_32bit ? STM32H7_TIMER_CP4_32BIT
                                                  : STM32H7_TIMER_CP4_16BIT);

  st->active_psc = 0u;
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

  return (HAL_TIM_SlaveConfigSynchro(&st->htim, &slave) == HAL_OK)
           ? OS_RESULT_OK
           : h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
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

  return (HAL_TIM_IC_ConfigChannel(&st->htim, &ic, hal_ch) == HAL_OK)
           ? OS_RESULT_OK
           : h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
}

static os_result __attribute__((noinline))
h7tim_open_capture_hw(stm32h7_timer_hw *st)
{
  TIM_TypeDef *inst = st->cfg->instance;
  uint8_t main_ch = st->cfg->capture_channel;
  uint8_t aux_ch = (main_ch == 1u) ? 2u : 1u;
  uint32_t full_arr = st->cfg->is_32bit ? STM32H7_TIM_FULL_ARR_32BIT
                                        : STM32H7_TIM_FULL_ARR_16BIT;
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

  stm32h7_tim_set_up_mode(inst, st->cfg->is_32bit);

  memset(&st->mode.cap, 0, sizeof(st->mode.cap));
  st->mode.cap.main_hal_ch = h7tim_ch(main_ch)->hal_ch;
  st->mode.cap.aux_hal_ch = h7tim_ch(aux_ch)->hal_ch;
  st->mode.cap.main_ll_ch = stm32h7_tim_ll_channel(main_ch);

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
  else
    {
      uint32_t presc = (st->fcfg->capture_mode == OS_TIMER_CAPTURE_EDGE)
                         ? h7tim_hal_ic_prescaler(st->fcfg->input_prescaler)
                         : TIM_ICPSC_DIV1;
      OS_TRY(h7tim_config_ic_channel_hw(st, st->mode.cap.main_hal_ch,
                                        main_pol, TIM_ICSELECTION_DIRECTTI,
                                        presc));
    }

  st->active_psc = st->cfg->initial_psc;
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
 * Mode-Split Start Helpers
 * ========================================================================= */

static os_result h7tim_start_counter(stm32h7_timer_hw *st,
                                     os_timer_mode active_mode,
                                     uint64_t period_ns,
                                     uint64_t *out_actual_period_ns)
{
  TIM_TypeDef *inst = st->cfg->instance;
  uint32_t psc = 0u;
  uint32_t arr = 0u;
  uint64_t actual_ns = 0u;
  irqstate_t flags;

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
  st->active_mode = active_mode;
  h7tim_clear_pending_psc_locked(st);
  LL_TIM_EnableIT_UPDATE(inst);
  LL_TIM_EnableCounter(inst);
  spin_unlock_irqrestore(&st->lock, flags);

  if (out_actual_period_ns != NULL)
    {
      *out_actual_period_ns = actual_ns;
    }
  return OS_RESULT_OK;
}

static os_result h7tim_start_encoder(stm32h7_timer_hw *st)
{
  TIM_TypeDef *inst = st->cfg->instance;
  uint32_t init_cnt = st->cfg->is_32bit ? STM32H7_TIMER_HALF_32BIT
                                        : STM32H7_TIMER_HALF_16BIT;
  HAL_StatusTypeDef hrc;
  irqstate_t flags;

  flags = spin_lock_irqsave(&st->lock);
  LL_TIM_DisableCounter(inst);
  LL_TIM_SetCounter(inst, init_cnt);
  st->mode.enc.last_cnt = init_cnt;
  st->mode.enc.zero_offset =
      (int64_t)((uint64_t)st->mode.enc.zero_offset -
                (uint64_t)st->mode.enc.raw_pos);
  st->mode.enc.raw_pos = 0;
  /* Rebase zero_offset before zeroing raw_pos to preserve logical position */
  LL_TIM_SetUpdateSource(inst, LL_TIM_UPDATESOURCE_COUNTER);
  LL_TIM_EnableUpdateEvent(inst);
  LL_TIM_ClearFlag_UPDATE(inst);
  LL_TIM_ClearFlag_CC3(inst);
  LL_TIM_ClearFlag_CC4(inst);
  __DSB();

  /* T1: Use HAL_TIM_Encoder_Start under st->lock so no edge escapes before ITs */
  hrc = HAL_TIM_Encoder_Start(&st->htim, TIM_CHANNEL_ALL);
  if (hrc == HAL_OK)
    {
      LL_TIM_EnableIT_UPDATE(inst);
      LL_TIM_EnableIT_CC3(inst);
      LL_TIM_EnableIT_CC4(inst);
    }
  spin_unlock_irqrestore(&st->lock, flags);

  return (hrc == HAL_OK) ? OS_RESULT_OK
                         : h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
}

static os_result h7tim_start_capture(stm32h7_timer_hw *st)
{
  TIM_TypeDef *inst = st->cfg->instance;
  uint8_t max_ch = stm32h7_tim_max_channels_for_number(st->cfg->instance_number);
  HAL_StatusTypeDef hrc;
  bool stop_aux = false;
  irqstate_t flags;

  flags = spin_lock_irqsave(&st->lock);
  LL_TIM_DisableCounter(inst);
  st->mode.cap.overflow_epochs = 0u;
  st->mode.cap.prev_ticks = 0u;
  st->mode.cap.pulse_start_ticks = 0u;
  st->mode.cap.synced = false;
  st->mode.cap.pulse_active = false;

  LL_TIM_SetUpdateSource(inst, LL_TIM_UPDATESOURCE_COUNTER);
  LL_TIM_EnableUpdateEvent(inst);
  LL_TIM_SetCounter(inst, 0u);
  LL_TIM_GenerateEvent_UPDATE(inst);
  h7tim_clear_all_cap_flags(inst, max_ch);
  __DSB();

  if (st->fcfg->capture_mode == OS_TIMER_CAPTURE_PULSE_WIDTH)
    {
      LL_TIM_CC_DisableChannel(inst, st->mode.cap.main_ll_ch);
      LL_TIM_IC_SetPolarity(inst, st->mode.cap.main_ll_ch,
                            h7tim_ll_ic_polarity(st->fcfg->capture_edge));
      h7tim_ch(st->cfg->capture_channel)->clear_cc(inst);
    }

  LL_TIM_EnableIT_UPDATE(inst);

  if (st->fcfg->capture_mode == OS_TIMER_CAPTURE_PWM_INPUT)
    {
      hrc = HAL_TIM_IC_Start(&st->htim, st->mode.cap.aux_hal_ch);
      if (hrc != HAL_OK)
        {
          goto err_locked;
        }
      LL_TIM_DisableCounter(inst);
      LL_TIM_SetCounter(inst, 0u);
      h7tim_clear_all_cap_flags(inst, max_ch);
      stop_aux = true;
    }

  hrc = HAL_TIM_IC_Start_IT(&st->htim, st->mode.cap.main_hal_ch);
  if (hrc != HAL_OK)
    {
      goto err_locked;
    }

  spin_unlock_irqrestore(&st->lock, flags);
  return OS_RESULT_OK;

err_locked:
  LL_TIM_DisableIT_UPDATE(inst);
  LL_TIM_DisableCounter(inst);
  spin_unlock_irqrestore(&st->lock, flags);
  if (stop_aux)
    {
      (void)HAL_TIM_IC_Stop(&st->htim, st->mode.cap.aux_hal_ch);
    }
  return h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
}

/* =========================================================================
 * Backend Ops Implementation
 * ========================================================================= */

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
      goto err_deinit;
    }

  res = os_device_irq_attach(st->dev, 0u, &st->up_irq);
  if (res.code != OS_OK)
    {
      goto err_deinit;
    }
  st->up_irq_attached = true;

  if (st->cfg->has_split_cc_irq)
    {
      res = os_device_irq_attach(st->dev, 1u, &st->cc_irq);
      if (res.code != OS_OK)
        {
          goto err_detach_up;
        }
      st->cc_irq_attached = true;
    }

  res = os_device_irq_enable(st->dev);
  if (res.code != OS_OK)
    {
      goto err_detach_cc;
    }

  st->opened = true;
  return OS_RESULT_OK;

err_detach_cc:
  if (st->cc_irq_attached)
    {
      (void)os_device_irq_detach(st->dev, 1u);
      st->cc_irq_attached = false;
    }
err_detach_up:
  (void)os_device_irq_detach(st->dev, 0u);
  st->up_irq_attached = false;
err_deinit:
  h7tim_deinit_hal(st);
  os_device_clock_disable(st->dev);
  return res;
}

static os_result stm32h7_timer_stop(os_timer_backend *hw)
{
  stm32h7_timer_hw *st = OS_CONTAINER_OF(hw, stm32h7_timer_hw, base);
  TIM_TypeDef *inst = st->cfg->instance;
  uint8_t max_ch = stm32h7_tim_max_channels_for_number(st->cfg->instance_number);
  os_result rc = OS_RESULT_OK;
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
      h7tim_clear_pending_psc_locked(st);
      __DSB();
      spin_unlock_irqrestore(&st->lock, flags);
      return OS_RESULT_OK;
    }

  if (st->fcfg->mode == OS_TIMER_MODE_ENCODER)
    {
      flags = spin_lock_irqsave(&st->lock);
      (void)tim_encoder_sample_locked(st);
      LL_TIM_DisableIT_UPDATE(inst);
      LL_TIM_DisableIT_CC3(inst);
      LL_TIM_DisableIT_CC4(inst);
      spin_unlock_irqrestore(&st->lock, flags);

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
      flags = spin_lock_irqsave(&st->lock);
      LL_TIM_DisableIT_UPDATE(inst);
      spin_unlock_irqrestore(&st->lock, flags);

      if (HAL_TIM_IC_Stop_IT(&st->htim, st->mode.cap.main_hal_ch) != HAL_OK)
        {
          rc = h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
        }
      if (st->fcfg->capture_mode == OS_TIMER_CAPTURE_PWM_INPUT &&
          HAL_TIM_IC_Stop(&st->htim, st->mode.cap.aux_hal_ch) != HAL_OK &&
          rc.code == OS_OK)
        {
          rc = h7tim_err(OS_IO_ERROR, OS_TIMER_ERR_HW_FAULT);
        }

      flags = spin_lock_irqsave(&st->lock);
      LL_TIM_DisableCounter(inst);
      h7tim_clear_all_cap_flags(inst, max_ch);
      __DSB();
      spin_unlock_irqrestore(&st->lock, flags);
    }

  return rc;
}

static os_result stm32h7_timer_close(os_timer_backend *hw)
{
  stm32h7_timer_hw *st = OS_CONTAINER_OF(hw, stm32h7_timer_hw, base);
  os_result rc;

  if (!st->opened)
    {
      return OS_RESULT_OK;
    }

  rc = stm32h7_timer_stop(hw);
  if (rc.code != OS_OK)
    {
      return rc;
    }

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

  if (out_actual_period_ns != NULL)
    {
      *out_actual_period_ns = 0u;
    }

  if (h7tim_is_counter_mode(st->fcfg->mode))
    {
      return h7tim_start_counter(st, active_mode, period_ns,
                                 out_actual_period_ns);
    }

  if (st->fcfg->mode == OS_TIMER_MODE_ENCODER)
    {
      return h7tim_start_encoder(st);
    }

  if (st->fcfg->mode == OS_TIMER_MODE_CAPTURE)
    {
      return h7tim_start_capture(st);
    }

  return h7tim_err(OS_UNSUPPORTED, OS_TIMER_ERR_MODE_MISMATCH);
}

static os_result stm32h7_timer_set_period_ns(os_timer_backend *hw,
                                             uint64_t period_ns,
                                             uint64_t *out_actual_period_ns)
{
  stm32h7_timer_hw *st = OS_CONTAINER_OF(hw, stm32h7_timer_hw, base);
  TIM_TypeDef *inst = st->cfg->instance;
  uint32_t new_psc = 0u;
  uint32_t new_arr = 0u;
  uint64_t actual_ns = 0u;
  bool fired = false;
  bool oneshot = false;
  irqstate_t flags;

  OS_TRY(h7tim_solve_counter_period(st->timer_clk_hz, period_ns,
                                    st->cfg->is_32bit,
                                    &new_psc, &new_arr, &actual_ns));

  flags = spin_lock_irqsave(&st->lock);
  LL_TIM_DisableUpdateEvent(inst);
  /* AN321 APB barrier so UDIS=1 takes effect before sampling UIF/CEN */
  (void)READ_REG(inst->CR1);
  fired = h7tim_consume_uif_locked(st, &oneshot);

  if (LL_TIM_IsEnabledCounter(inst) != 0u)
    {
      /* TIMER-P1-2 (G1-P1-5): PSC preload takes effect on the NEXT UEV.
       * If UIF is still active (UIE == 0), promote any prior pending PSC
       * that HW latched and tag UIF so a later ISR does not prematurely
       * promote our new pending_psc.
       */
      if (LL_TIM_IsActiveFlag_UPDATE(inst) != 0u)
        {
          if (st->mode.cnt.has_pending_psc && !st->mode.cnt.pending_psc_skip_uif)
            {
              st->active_psc = st->mode.cnt.pending_psc;
            }
          st->mode.cnt.pending_psc_skip_uif = true;
        }
      LL_TIM_SetPrescaler(inst, new_psc);
      LL_TIM_SetAutoReload(inst, new_arr);
      st->mode.cnt.pending_psc = new_psc;
      st->mode.cnt.has_pending_psc = true;
      LL_TIM_EnableUpdateEvent(inst);
    }
  else
    {
      bool had_uif = (LL_TIM_IsActiveFlag_UPDATE(inst) != 0u);

      LL_TIM_SetPrescaler(inst, new_psc);
      LL_TIM_SetAutoReload(inst, new_arr);
      LL_TIM_EnableUpdateEvent(inst);
      if (st->cfg->has_trgo)
        {
          LL_TIM_SetTriggerOutput(inst, LL_TIM_TRGO_RESET);
        }
      LL_TIM_SetUpdateSource(inst, LL_TIM_UPDATESOURCE_COUNTER);
      LL_TIM_GenerateEvent_UPDATE(inst);
      if (!had_uif)
        {
          LL_TIM_ClearFlag_UPDATE(inst);
        }
      __DSB();
      st->active_psc = new_psc;
      h7tim_clear_pending_psc_locked(st);
    }
  spin_unlock_irqrestore(&st->lock, flags);

  if (fired)
    {
      os_timer_hw_notify_expire(&st->base, oneshot);
    }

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
  uint64_t ns_ticks = 0u;
  uint32_t ns_hz = 0u;
  irqstate_t flags = spin_lock_irqsave(&st->lock);

  if (h7tim_is_counter_mode(st->fcfg->mode))
    {
      /* R2-P2-3: double-bracket UIF around CNT so CNT and eff_psc match */
      bool uif_before = (LL_TIM_IsActiveFlag_UPDATE(inst) != 0u);
      uint32_t raw_cnt = LL_TIM_GetCounter(inst);
      bool uif_after = (LL_TIM_IsActiveFlag_UPDATE(inst) != 0u);
      uint32_t eff_psc;

      if (!uif_before && uif_after)
        {
          raw_cnt = LL_TIM_GetCounter(inst);
        }
      eff_psc = (st->mode.cnt.has_pending_psc &&
                 !st->mode.cnt.pending_psc_skip_uif && uif_after)
                  ? st->mode.cnt.pending_psc
                  : st->active_psc;
      ticks = (uint64_t)raw_cnt;
      ns_ticks = (uint64_t)raw_cnt * ((uint64_t)eff_psc + UINT64_C(1));
      ns_hz = st->timer_clk_hz;
    }
  else if (st->fcfg->mode == OS_TIMER_MODE_ENCODER)
    {
      ticks = (uint64_t)tim_encoder_sample_locked(st);
    }
  else if (st->fcfg->capture_mode == OS_TIMER_CAPTURE_PWM_INPUT)
    {
      ticks = (uint64_t)LL_TIM_GetCounter(inst);
      ns_ticks = ticks;
      ns_hz = st->tick_hz;
    }
  else
    {
      uint32_t cnt = LL_TIM_GetCounter(inst);
      bool uif = (LL_TIM_IsActiveFlag_UPDATE(inst) != 0u);
      uint32_t half_period = st->cfg->is_32bit ? STM32H7_TIMER_HALF_32BIT
                                               : STM32H7_TIMER_HALF_16BIT;
      uint32_t width_bits = st->cfg->is_32bit ? 32u : 16u;
      uint64_t epochs = (uif && cnt < half_period)
                          ? (st->mode.cap.overflow_epochs + UINT64_C(1))
                          : st->mode.cap.overflow_epochs;
      ticks = (epochs << width_bits) | (uint64_t)cnt;
      ns_ticks = ticks;
      ns_hz = st->tick_hz;
    }

  spin_unlock_irqrestore(&st->lock, flags);

  if (out_ticks != NULL)
    {
      *out_ticks = ticks;
    }
  if (out_ns != NULL)
    {
      *out_ns = (ns_hz != 0u) ? stm32h7_tim_ticks_to_ns(ns_ticks, ns_hz) : 0u;
    }
  return OS_RESULT_OK;
}

static os_result stm32h7_timer_encoder_read(os_timer_backend *hw,
                                            os_timer_encoder_sample *out)
{
  stm32h7_timer_hw *st = OS_CONTAINER_OF(hw, stm32h7_timer_hw, base);
  uint32_t cnt;
  os_timer_dir dir;
  int64_t raw_pos;
  int64_t zero_off;
  int64_t raw;
  int64_t pos;
  int64_t wraps;
  int64_t wrap_divisor;
  irqstate_t flags = spin_lock_irqsave(&st->lock);

  cnt = tim_encoder_sample_locked(st);
  dir = (LL_TIM_GetDirection(st->cfg->instance) == LL_TIM_COUNTERDIRECTION_DOWN)
          ? OS_TIMER_DIR_DOWN
          : OS_TIMER_DIR_UP;
  raw_pos = st->mode.enc.raw_pos;
  zero_off = st->mode.enc.zero_offset;
  spin_unlock_irqrestore(&st->lock, flags);

  raw = (int64_t)((uint64_t)raw_pos - (uint64_t)zero_off);
  /* T3: UB-free floor-div-2 for software X1 mode */
  if (st->fcfg->encoder_scale == OS_TIMER_ENCODER_X1)
    {
      pos = (raw >= 0) ? (raw / 2) : (((raw + 1) / 2) - 1);
    }
  else
    {
      pos = raw;
    }

  wrap_divisor = st->cfg->is_32bit ? (INT64_C(1) << 32) : INT64_C(65536);
  wraps = raw_pos / wrap_divisor;
  if (wraps > INT32_MAX)
    {
      wraps = INT32_MAX;
    }
  else if (wraps < INT32_MIN)
    {
      wraps = INT32_MIN;
    }

  out->position = pos;
  out->raw_counter = cnt;
  out->direction = dir;
  out->wraps = (int32_t)wraps;
  out->overflow_irqs = 0u;
  return OS_RESULT_OK;
}

static os_result stm32h7_timer_encoder_reset(os_timer_backend *hw,
                                             int64_t initial_position)
{
  stm32h7_timer_hw *st = OS_CONTAINER_OF(hw, stm32h7_timer_hw, base);
  TIM_TypeDef *inst = st->cfg->instance;
  uint64_t scaled;
  irqstate_t flags;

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

static const os_timer_backend_ops g_stm32h7_timer_no_enc_ops =
{
  .open          = stm32h7_timer_open,
  .close         = stm32h7_timer_close,
  .start         = stm32h7_timer_start,
  .stop          = stm32h7_timer_stop,
  .get_counter   = stm32h7_timer_get_counter,
  .set_period_ns = stm32h7_timer_set_period_ns,
  .encoder_read  = NULL,
  .encoder_reset = NULL
};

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
 * ========================================================================= */

static os_result h7tim_validate_probe_cfg(
    const os_device_desc *dev,
    const struct stm32h7_timer_driver_config *cfg,
    const os_timer_family_config_t *fcfg,
    uint8_t *out_max_ch,
    uint32_t *out_clk_hz,
    uint32_t *out_tick_hz)
{
  TIM_TypeDef *expected_inst =
      stm32h7_tim_instance_for_number(cfg->instance_number);
  IRQn_Type up_irqn;
  IRQn_Type cc_irqn;
  uint8_t max_ch;
  uint32_t clk_hz;
  uint32_t tick_hz = 0u;
  bool expected_split;

  if (expected_inst == NULL || cfg->instance != expected_inst ||
      cfg->apb_bus != stm32h7_tim_expected_apb_bus(cfg->instance_number) ||
      cfg->initial_psc > UINT32_C(65535) ||
      (!cfg->is_32bit && cfg->initial_arr > STM32H7_TIM_FULL_ARR_16BIT))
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

  if (!h7tim_is_counter_mode(fcfg->mode) &&
      fcfg->mode != OS_TIMER_MODE_ENCODER &&
      fcfg->mode != OS_TIMER_MODE_CAPTURE)
    {
      return h7tim_res(OS_INVALID_ARGUMENT);
    }

  if (h7tim_is_counter_mode(fcfg->mode) && cfg->initial_arr == 0u)
    {
      return h7tim_res(OS_INVALID_ARGUMENT);
    }

  max_ch = stm32h7_tim_max_channels_for_number(cfg->instance_number);
  expected_split = ((cfg->instance_number == 1u || cfg->instance_number == 8u) &&
                    (fcfg->mode == OS_TIMER_MODE_CAPTURE ||
                     fcfg->mode == OS_TIMER_MODE_ENCODER));
  if (cfg->has_split_cc_irq != expected_split)
    {
      return h7tim_res(OS_INVALID_ARGUMENT);
    }

  if (stm32h7_count_resources(dev, OS_RESOURCE_IRQ) !=
        (cfg->has_split_cc_irq ? 2u : 1u) ||
      !h7tim_expected_irqs(cfg->instance_number, &up_irqn, &cc_irqn) ||
      !stm32h7_probe_check_irq(dev, 0u, up_irqn) ||
      (cfg->has_split_cc_irq && !stm32h7_probe_check_irq(dev, 1u, cc_irqn)))
    {
      return h7tim_res(OS_CONFIG_CONFLICT);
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
  else if (cfg->capture_channel != 0u ||
           (fcfg->mode == OS_TIMER_MODE_ENCODER && !cfg->has_encoder))
    {
      return h7tim_res(OS_INVALID_ARGUMENT);
    }

  clk_hz = stm32h7_tim_clock_hz(cfg->apb_bus);
  if (clk_hz == 0u)
    {
      return h7tim_err(OS_UNAVAILABLE, OS_TIMER_ERR_HW_FAULT);
    }

  if (h7tim_is_counter_mode(fcfg->mode) || fcfg->mode == OS_TIMER_MODE_CAPTURE)
    {
      tick_hz = clk_hz / (cfg->initial_psc + 1u);
      if (tick_hz == 0u)
        {
          return h7tim_res(OS_INVALID_ARGUMENT);
        }
    }

  *out_max_ch = max_ch;
  *out_clk_hz = clk_hz;
  *out_tick_hz = tick_hz;
  return OS_RESULT_OK;
}

static uint32_t h7tim_compute_caps(const struct stm32h7_timer_driver_config *cfg,
                                   uint8_t max_ch)
{
  uint32_t caps = (uint32_t)OS_TIMER_CAP_PERIODIC |
                  (uint32_t)OS_TIMER_CAP_ONESHOT;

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

  return caps;
}

static os_result stm32h7_timer_probe(
    const os_device_desc *dev,
    const struct stm32h7_timer_driver_config *cfg)
{
  const os_timer_family_config_t *fcfg;
  stm32h7_timer_hw *st;
  uint8_t max_ch = 0u;
  uint32_t clk_hz = 0u;
  uint32_t tick_hz = 0u;
  os_result rc;

  if (dev == NULL || cfg == NULL || dev->drv_priv == 0u ||
      dev->family != OS_FAMILY_TIMER || dev->family_config == NULL)
    {
      return h7tim_res(OS_INVALID_ARGUMENT);
    }

  fcfg = (const os_timer_family_config_t *)(uintptr_t)dev->family_config;
  OS_TRY(h7tim_validate_probe_cfg(dev, cfg, fcfg, &max_ch, &clk_hz, &tick_hz));

  /* Silence hardware while probe clock is held by boot.c (T10) */
  LL_TIM_DisableCounter(cfg->instance);
  LL_TIM_DisableIT_UPDATE(cfg->instance);
  if (cfg->has_trgo)
    {
      LL_TIM_SetTriggerOutput(cfg->instance, LL_TIM_TRGO_RESET);
    }
  h7tim_clear_all_cap_flags(cfg->instance, max_ch);
  __DSB();

  st = (stm32h7_timer_hw *)(uintptr_t)dev->drv_priv;
  memset(st, 0, sizeof(*st));
  spin_lock_init(&st->lock);
  st->dev = dev;
  st->cfg = cfg;
  st->fcfg = fcfg;
  st->timer_clk_hz = clk_hz;
  st->tick_hz = tick_hz;
  st->active_psc = cfg->initial_psc;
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

  st->base.ops = cfg->has_encoder ? &g_stm32h7_timer_ops
                                  : &g_stm32h7_timer_no_enc_ops;
  st->base.info.caps = h7tim_compute_caps(cfg, max_ch);
  st->base.info.default_mode = fcfg->mode;
  st->base.info.timer_clk_hz = clk_hz;
  st->base.info.tick_hz = tick_hz;
  st->base.info.counter_bits = cfg->is_32bit ? 32u : 16u;
  st->base.info.trgo = fcfg->trgo;
  st->base.info.encoder_scale = fcfg->encoder_scale;
  st->base.info.capture_mode = fcfg->capture_mode;
  st->base.info.capture_edge = fcfg->capture_edge;
  st->base.info.capture_channel = cfg->capture_channel;
  st->base.info.input_filter = fcfg->input_filter;
  st->base.info.input_prescaler = fcfg->input_prescaler;
  st->base.info.period_mutable = fcfg->period_mutable;

  rc = os_timer_register_device(dev, &st->base);
  if (rc.code != OS_OK)
    {
      memset(st, 0, sizeof(*st));
    }
  return rc;
}

static uintptr_t stm32h7_timer_exclusive_mmio(
    const struct stm32h7_timer_driver_config *cfg)
{
  return (uintptr_t)cfg->instance;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_timer_driver,
                       struct stm32h7_timer_driver_config,
                       stm32h7_timer_priv_storage,
                       stm32h7_timer_probe,
                       0u,
                       2u,
                       stm32h7_timer_exclusive_mmio);
