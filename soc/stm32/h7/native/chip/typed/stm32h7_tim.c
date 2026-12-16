/* STM32H7 shared TIM host driver (OS_FAMILY_NONE, Stage 20)
 *
 * Owns physical TIMx RCC gating, timebase (PSC/ARR/ARPE), shared spinlock,
 * exclusive channel claiming, open/run refcounting, glitch-free atomic channel
 * start/stop, UDIS=1 atomic period+CCR updates, and exclusive TRGO update
 * triggers for downstream PWM, DAC, and ADC_STREAM consumers.
 */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_tim.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_tim.h>

#include "stm32h7_tim_common.h"

#define TIM_RES(c) ((os_result){ (c), OS_DOMAIN_TIMER, 0u, 0u })

struct stm32h7_tim_host
{
  const os_device_desc *dev;
  TIM_TypeDef          *instance;
  spinlock_t            lock;
  uint32_t              instance_number;
  uint32_t              clk_hz;
  uint32_t              initial_psc;
  uint32_t              initial_arr;
  uint32_t              psc;
  uint32_t              arr;
  uint16_t              open_refcount;
  uint16_t              run_refcount;
  uint8_t               max_channels;
  uint8_t               claimed_ch_mask;
  bool                  is_32bit;
  bool                  has_bdtr;
  bool                  period_mutable;
  bool                  trgo_update;
  bool                  trgo_claimed;
  bool                  trgo_running;
  bool                  in_use;
};

_Static_assert(sizeof(stm32h7_tim_host) <= sizeof(stm32h7_tim_priv_storage),
               "stm32h7_tim_priv_storage too small");
_Static_assert(_Alignof(stm32h7_tim_host) <= _Alignof(stm32h7_tim_priv_storage),
               "stm32h7_tim_priv_storage alignment insufficient");

static void tim_write_ccr_locked(TIM_TypeDef *inst, uint8_t channel, uint32_t ccr)
{
  switch (channel)
    {
      case 1u:
        LL_TIM_OC_SetCompareCH1(inst, ccr);
        break;
      case 2u:
        LL_TIM_OC_SetCompareCH2(inst, ccr);
        break;
      case 3u:
        LL_TIM_OC_SetCompareCH3(inst, ccr);
        break;
      case 4u:
        LL_TIM_OC_SetCompareCH4(inst, ccr);
        break;
      default:
        break;
    }
}

static void tim_init_timebase_hw(stm32h7_tim_host *tim, uint32_t psc, uint32_t arr)
{
  TIM_TypeDef *inst = tim->instance;

  LL_TIM_DisableCounter(inst);
  if (tim->has_bdtr)
    {
      LL_TIM_DisableAllOutputs(inst);
    }

  /* Keep MMS=RESET while initializing and pulsing EGR.UG so zero spurious
   * TRGO pulses are ever emitted before CEN=1.
   */
  if (IS_TIM_MASTER_INSTANCE(inst))
    {
      LL_TIM_SetTriggerOutput(inst, LL_TIM_TRGO_RESET);
    }

  stm32h7_tim_set_up_mode(inst, tim->is_32bit);

  if (IS_TIM_CLOCK_DIVISION_INSTANCE(inst))
    {
      LL_TIM_SetClockDivision(inst, LL_TIM_CLOCKDIVISION_DIV1);
    }

  if (IS_TIM_REPETITION_COUNTER_INSTANCE(inst))
    {
      LL_TIM_SetRepetitionCounter(inst, 0u);
    }

  LL_TIM_EnableARRPreload(inst);
  LL_TIM_SetPrescaler(inst, psc);
  LL_TIM_SetAutoReload(inst, arr);
  LL_TIM_SetCounter(inst, 0u);
  LL_TIM_GenerateEvent_UPDATE(inst);
  LL_TIM_ClearFlag_UPDATE(inst);
}

static void tim_arm_counter_stopped_locked(stm32h7_tim_host *tim,
                                           bool enable_trgo,
                                           uint32_t pwm_ll_ch)
{
  TIM_TypeDef *inst = tim->instance;

  /* Keep MMS=RESET across EGR.UG so UG never emits a spurious TRGO pulse */
  if (IS_TIM_MASTER_INSTANCE(inst))
    {
      LL_TIM_SetTriggerOutput(inst, LL_TIM_TRGO_RESET);
    }

  LL_TIM_GenerateEvent_UPDATE(inst);
  LL_TIM_ClearFlag_UPDATE(inst);

  if (pwm_ll_ch != 0u)
    {
      LL_TIM_OC_SetMode(inst, pwm_ll_ch, LL_TIM_OCMODE_PWM1);
      LL_TIM_CC_EnableChannel(inst, pwm_ll_ch);
    }

  if (enable_trgo && IS_TIM_MASTER_INSTANCE(inst))
    {
      LL_TIM_SetTriggerOutput(inst, LL_TIM_TRGO_UPDATE);
    }

  LL_TIM_EnableCounter(inst);
  if (tim->has_bdtr)
    {
      LL_TIM_EnableAllOutputs(inst);
    }
}

static void tim_clamp_channel_locked(stm32h7_tim_host *tim,
                                     uint8_t channel,
                                     bool active_low,
                                     bool idle_high)
{
  TIM_TypeDef *inst = tim->instance;
  uint32_t ll_ch = stm32h7_tim_ll_channel(channel);
  uint32_t forced_mode = (idle_high != active_low)
                           ? LL_TIM_OCMODE_FORCED_ACTIVE
                           : LL_TIM_OCMODE_FORCED_INACTIVE;

  LL_TIM_OC_SetPolarity(inst, ll_ch,
                        active_low ? LL_TIM_OCPOLARITY_LOW
                                   : LL_TIM_OCPOLARITY_HIGH);
  if (tim->has_bdtr)
    {
      /* Keep OSSI=1 and OISx matching idle_high so MOE=0 also actively clamps */
      LL_TIM_OC_SetIdleState(inst, ll_ch,
                             idle_high ? LL_TIM_OCIDLESTATE_HIGH
                                       : LL_TIM_OCIDLESTATE_LOW);
      LL_TIM_SetOffStates(inst, LL_TIM_OSSI_ENABLE, LL_TIM_OSSR_DISABLE);
    }

  LL_TIM_OC_SetMode(inst, ll_ch, forced_mode);
  LL_TIM_CC_EnableChannel(inst, ll_ch);
}

/* Caller MUST have already called os_device_clock_enable(tim->dev) unlocked.
 * Sets *out_keep_clock = true on 0 -> 1 so the host owns exactly one clock ref
 * across open_refcount > 0; caller releases its extra ref when false.
 */
static os_result tim_open_ref_locked(stm32h7_tim_host *tim,
                                     bool *out_keep_clock)
{
  *out_keep_clock = false;

  if (tim->open_refcount == UINT16_MAX)
    {
      return TIM_RES(OS_BUSY);
    }

  if (tim->open_refcount == 0u)
    {
      tim->psc = tim->initial_psc;
      tim->arr = tim->initial_arr;
      tim->run_refcount = 0u;
      tim->trgo_running = false;
      tim_init_timebase_hw(tim, tim->psc, tim->arr);
      *out_keep_clock = true;
    }

  tim->open_refcount++;
  return OS_RESULT_OK;
}

/* Returns true when open_refcount hit 0 -> caller MUST disable clock unlocked */
static bool tim_close_ref_locked(stm32h7_tim_host *tim)
{
  if (tim->open_refcount == 0u)
    {
      return false;
    }

  tim->open_refcount--;
  if (tim->open_refcount != 0u)
    {
      return false;
    }

  tim->run_refcount = 0u;
  tim->trgo_running = false;
  if (IS_TIM_MASTER_INSTANCE(tim->instance))
    {
      LL_TIM_SetTriggerOutput(tim->instance, LL_TIM_TRGO_RESET);
    }
  if (tim->has_bdtr)
    {
      LL_TIM_DisableAllOutputs(tim->instance);
    }
  LL_TIM_DisableCounter(tim->instance);
  return true;
}

static os_result tim_start_ref_locked(stm32h7_tim_host *tim, bool enable_trgo)
{
  if (tim->open_refcount == 0u)
    {
      return TIM_RES(OS_UNAVAILABLE);
    }

  if (tim->run_refcount == UINT16_MAX)
    {
      return TIM_RES(OS_BUSY);
    }

  if (tim->run_refcount == 0u)
    {
      tim_arm_counter_stopped_locked(tim, enable_trgo, 0u);
    }
  else if (enable_trgo && IS_TIM_MASTER_INSTANCE(tim->instance))
    {
      LL_TIM_SetTriggerOutput(tim->instance, LL_TIM_TRGO_UPDATE);
    }

  tim->run_refcount++;
  return OS_RESULT_OK;
}

static void tim_stop_ref_locked(stm32h7_tim_host *tim)
{
  if (tim->run_refcount == 0u)
    {
      return;
    }

  tim->run_refcount--;
  if (tim->run_refcount == 0u && tim->open_refcount > 0u)
    {
      if (tim->has_bdtr)
        {
          LL_TIM_DisableAllOutputs(tim->instance);
        }
      LL_TIM_DisableCounter(tim->instance);
    }
}

stm32h7_tim_host *stm32h7_tim_find_by_device(const os_device_desc *dev)
{
#ifdef CONFIG_STM32H7_TIM
  stm32h7_tim_host *tim;

  if (dev == NULL ||
      dev->driver != &stm32h7_tim_driver ||
      os_device_state_load_acq(dev) != OS_DEVICE_STATE_READY ||
      dev->drv_priv == 0u)
    {
      return NULL;
    }

  tim = (stm32h7_tim_host *)(uintptr_t)dev->drv_priv;
  if (!tim->in_use || tim->dev != dev)
    {
      return NULL;
    }

  return tim;
#else
  (void)dev;
  return NULL;
#endif
}

uint32_t stm32h7_tim_get_clk_hz(const stm32h7_tim_host *tim)
{
  return tim != NULL ? tim->clk_hz : 0u;
}

uint32_t stm32h7_tim_get_instance_number(const stm32h7_tim_host *tim)
{
  return tim != NULL ? tim->instance_number : 0u;
}

bool stm32h7_tim_is_period_mutable(const stm32h7_tim_host *tim)
{
  return tim != NULL && tim->period_mutable;
}

bool stm32h7_tim_is_trgo_update(const stm32h7_tim_host *tim)
{
  return tim != NULL && tim->trgo_update;
}

uint8_t stm32h7_tim_max_channels(const stm32h7_tim_host *tim)
{
  return tim != NULL ? tim->max_channels : 0u;
}

os_result stm32h7_tim_claim_channel(stm32h7_tim_host *tim, uint8_t channel)
{
  uint8_t bit;
  irqstate_t flags;
  os_result res = OS_RESULT_OK;

  if (tim == NULL || !tim->in_use || tim->trgo_update ||
      channel < 1u || channel > tim->max_channels)
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  bit = (uint8_t)(1u << (channel - 1u));
  flags = spin_lock_irqsave(&tim->lock);
  if ((tim->claimed_ch_mask & bit) != 0u)
    {
      res = TIM_RES(OS_BUSY);
    }
  else if (tim->period_mutable && tim->claimed_ch_mask != 0u)
    {
      /* A period-mutable TIM host allows at most one child channel so
       * live PSC/ARR changes never disturb a sibling channel.
       */
      res = TIM_RES(OS_CONFIG_CONFLICT);
    }
  else
    {
      tim->claimed_ch_mask |= bit;
    }
  spin_unlock_irqrestore(&tim->lock, flags);
  return res;
}

void stm32h7_tim_release_channel(stm32h7_tim_host *tim, uint8_t channel)
{
  irqstate_t flags;

  if (tim == NULL || !tim->in_use || channel < 1u || channel > tim->max_channels)
    {
      return;
    }

  flags = spin_lock_irqsave(&tim->lock);
  tim->claimed_ch_mask &= (uint8_t)~(1u << (channel - 1u));
  spin_unlock_irqrestore(&tim->lock, flags);
}

os_result stm32h7_tim_claim_trgo(stm32h7_tim_host *tim)
{
  irqstate_t flags;
  os_result res = OS_RESULT_OK;

  if (tim == NULL || !tim->in_use)
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&tim->lock);
  if (!tim->trgo_update || tim->trgo_claimed)
    {
      res = TIM_RES(OS_BUSY);
    }
  else
    {
      tim->trgo_claimed = true;
    }
  spin_unlock_irqrestore(&tim->lock, flags);
  return res;
}

void stm32h7_tim_release_trgo(stm32h7_tim_host *tim)
{
  irqstate_t flags;

  if (tim == NULL || !tim->in_use)
    {
      return;
    }

  flags = spin_lock_irqsave(&tim->lock);
  tim->trgo_claimed = false;
  spin_unlock_irqrestore(&tim->lock, flags);
}

os_result stm32h7_tim_open_ref(stm32h7_tim_host *tim)
{
  irqstate_t flags;
  bool keep_clock = false;
  os_result res;

  if (tim == NULL || !tim->in_use || tim->dev == NULL || tim->instance == NULL)
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  res = os_device_clock_enable(tim->dev);
  if (res.code != OS_OK)
    {
      return res;
    }

  flags = spin_lock_irqsave(&tim->lock);
  res = tim_open_ref_locked(tim, &keep_clock);
  spin_unlock_irqrestore(&tim->lock, flags);

  if (!keep_clock)
    {
      (void)os_device_clock_disable(tim->dev);
    }

  return res;
}

os_result stm32h7_tim_close_ref(stm32h7_tim_host *tim)
{
  irqstate_t flags;
  bool need_clk_disable;

  if (tim == NULL || !tim->in_use || tim->dev == NULL || tim->instance == NULL)
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&tim->lock);
  need_clk_disable = tim_close_ref_locked(tim);
  spin_unlock_irqrestore(&tim->lock, flags);

  if (need_clk_disable)
    {
      (void)os_device_clock_disable(tim->dev);
    }

  return OS_RESULT_OK;
}

os_result stm32h7_tim_channel_start_pwm(stm32h7_tim_host *tim,
                                        uint8_t channel,
                                        uint32_t ccr,
                                        bool active_low,
                                        bool idle_high)
{
  TIM_TypeDef *inst;
  uint32_t ll_ch;
  irqstate_t flags;

  if (tim == NULL || !tim->in_use || tim->instance == NULL ||
      channel < 1u || channel > tim->max_channels)
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  inst = tim->instance;
  ll_ch = stm32h7_tim_ll_channel(channel);
  flags = spin_lock_irqsave(&tim->lock);
  if (tim->open_refcount == 0u)
    {
      spin_unlock_irqrestore(&tim->lock, flags);
      return TIM_RES(OS_UNAVAILABLE);
    }

  if (tim->run_refcount == UINT16_MAX)
    {
      spin_unlock_irqrestore(&tim->lock, flags);
      return TIM_RES(OS_BUSY);
    }

  tim_clamp_channel_locked(tim, channel, active_low, idle_high);

  if (tim->run_refcount == 0u)
    {
      LL_TIM_OC_EnablePreload(inst, ll_ch);
      tim_write_ccr_locked(inst, channel, ccr);
      tim_arm_counter_stopped_locked(tim, tim->trgo_running, ll_ch);
    }
  else
    {
      /* Sibling running on shared Fixed TIM: bypass OCxPE briefly while
       * clamped in FORCED_* so CCR lands in active shadow without pulsing UG.
       */
      LL_TIM_OC_DisablePreload(inst, ll_ch);
      tim_write_ccr_locked(inst, channel, ccr);
      LL_TIM_OC_EnablePreload(inst, ll_ch);
      LL_TIM_OC_SetMode(inst, ll_ch, LL_TIM_OCMODE_PWM1);
      LL_TIM_CC_EnableChannel(inst, ll_ch);
    }

  tim->run_refcount++;
  spin_unlock_irqrestore(&tim->lock, flags);
  return OS_RESULT_OK;
}

os_result stm32h7_tim_channel_stop_pwm(stm32h7_tim_host *tim,
                                       uint8_t channel,
                                       bool active_low,
                                       bool idle_high)
{
  irqstate_t flags;

  if (tim == NULL || !tim->in_use || tim->instance == NULL ||
      channel < 1u || channel > tim->max_channels)
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&tim->lock);
  if (tim->open_refcount > 0u)
    {
      tim_clamp_channel_locked(tim, channel, active_low, idle_high);
    }
  tim_stop_ref_locked(tim);
  spin_unlock_irqrestore(&tim->lock, flags);
  return OS_RESULT_OK;
}

os_result stm32h7_tim_channel_clamp_idle(stm32h7_tim_host *tim,
                                         uint8_t channel,
                                         bool active_low,
                                         bool idle_high)
{
  irqstate_t flags;

  if (tim == NULL || !tim->in_use || tim->instance == NULL ||
      channel < 1u || channel > tim->max_channels)
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&tim->lock);
  if (tim->open_refcount > 0u)
    {
      tim_clamp_channel_locked(tim, channel, active_low, idle_high);
    }
  spin_unlock_irqrestore(&tim->lock, flags);
  return OS_RESULT_OK;
}

os_result stm32h7_tim_set_ccr(stm32h7_tim_host *tim,
                              uint8_t channel,
                              uint32_t ccr)
{
  irqstate_t flags;

  if (tim == NULL || !tim->in_use || tim->instance == NULL ||
      channel < 1u || channel > tim->max_channels)
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&tim->lock);
  if (tim->open_refcount == 0u)
    {
      spin_unlock_irqrestore(&tim->lock, flags);
      return TIM_RES(OS_UNAVAILABLE);
    }

  tim_write_ccr_locked(tim->instance, channel, ccr);
  spin_unlock_irqrestore(&tim->lock, flags);
  return OS_RESULT_OK;
}

os_result stm32h7_tim_set_period_and_ccr(stm32h7_tim_host *tim,
                                         uint8_t channel,
                                         uint64_t period_ns,
                                         uint32_t duty_ppm,
                                         bool use_pulse_ns,
                                         uint64_t pulse_ns,
                                         uint32_t *out_ccr)
{
  uint32_t arr_max;
  uint32_t psc = 0u;
  uint32_t arr = 0u;
  uint32_t ccr = 0u;
  irqstate_t flags;

  if (tim == NULL || !tim->in_use || tim->instance == NULL ||
      channel < 1u || channel > tim->max_channels || period_ns == 0u)
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  if (!tim->period_mutable)
    {
      return TIM_RES(OS_PERMISSION_DENIED);
    }

  if ((!use_pulse_ns && duty_ppm > STM32H7_TIM_PPM_MAX) ||
      (use_pulse_ns && pulse_ns > period_ns))
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  arr_max = tim->is_32bit ? STM32H7_TIM_PWM_ARR_MAX_32BIT
                          : STM32H7_TIM_PWM_ARR_MAX_16BIT;
  if (!stm32h7_tim_solve_period(period_ns, tim->clk_hz, arr_max, &psc, &arr))
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  if (use_pulse_ns)
    {
      if (!stm32h7_tim_ccr_from_pulse_ns(tim->clk_hz, psc, arr, pulse_ns, &ccr))
        {
          return TIM_RES(OS_INVALID_ARGUMENT);
        }
    }
  else
    {
      ccr = stm32h7_tim_ccr_from_duty_ppm(arr, duty_ppm);
    }

  flags = spin_lock_irqsave(&tim->lock);
  if (tim->open_refcount == 0u)
    {
      spin_unlock_irqrestore(&tim->lock, flags);
      return TIM_RES(OS_UNAVAILABLE);
    }

  LL_TIM_DisableUpdateEvent(tim->instance);
  LL_TIM_SetPrescaler(tim->instance, psc);
  LL_TIM_SetAutoReload(tim->instance, arr);
  tim_write_ccr_locked(tim->instance, channel, ccr);
  LL_TIM_EnableUpdateEvent(tim->instance);

  if (!LL_TIM_IsEnabledCounter(tim->instance))
    {
      if (IS_TIM_MASTER_INSTANCE(tim->instance))
        {
          LL_TIM_SetTriggerOutput(tim->instance, LL_TIM_TRGO_RESET);
        }
      LL_TIM_GenerateEvent_UPDATE(tim->instance);
      LL_TIM_ClearFlag_UPDATE(tim->instance);
    }

  tim->psc = psc;
  tim->arr = arr;
  spin_unlock_irqrestore(&tim->lock, flags);

  if (out_ccr != NULL)
    {
      *out_ccr = ccr;
    }

  return OS_RESULT_OK;
}

os_result stm32h7_tim_get_timing(stm32h7_tim_host *tim,
                                 uint32_t *out_clk_hz,
                                 uint32_t *out_psc,
                                 uint32_t *out_arr)
{
  irqstate_t flags;

  if (tim == NULL || !tim->in_use)
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&tim->lock);
  if (out_clk_hz != NULL)
    {
      *out_clk_hz = tim->clk_hz;
    }
  if (out_psc != NULL)
    {
      *out_psc = tim->psc;
    }
  if (out_arr != NULL)
    {
      *out_arr = tim->arr;
    }
  spin_unlock_irqrestore(&tim->lock, flags);
  return OS_RESULT_OK;
}

os_result stm32h7_tim_trgo_start(stm32h7_tim_host *tim)
{
  irqstate_t flags;
  bool keep_clock = false;
  os_result res;

  if (tim == NULL || !tim->in_use || tim->dev == NULL || tim->instance == NULL)
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  if (!tim->trgo_update || !IS_TIM_MASTER_INSTANCE(tim->instance))
    {
      return TIM_RES(OS_PERMISSION_DENIED);
    }

  res = os_device_clock_enable(tim->dev);
  if (res.code != OS_OK)
    {
      return res;
    }

  flags = spin_lock_irqsave(&tim->lock);
  if (tim->trgo_running)
    {
      spin_unlock_irqrestore(&tim->lock, flags);
      (void)os_device_clock_disable(tim->dev);
      return TIM_RES(OS_BUSY);
    }

  res = tim_open_ref_locked(tim, &keep_clock);
  if (res.code == OS_OK)
    {
      res = tim_start_ref_locked(tim, true);
      if (res.code != OS_OK)
        {
          if (tim_close_ref_locked(tim))
            {
              keep_clock = false;
            }
        }
      else
        {
          tim->trgo_running = true;
        }
    }
  spin_unlock_irqrestore(&tim->lock, flags);

  if (!keep_clock)
    {
      (void)os_device_clock_disable(tim->dev);
    }

  return res;
}

os_result stm32h7_tim_trgo_stop(stm32h7_tim_host *tim)
{
  irqstate_t flags;
  bool need_clk_disable = false;

  if (tim == NULL || !tim->in_use || tim->dev == NULL || tim->instance == NULL)
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&tim->lock);
  if (tim->trgo_running)
    {
      tim->trgo_running = false;
      if (IS_TIM_MASTER_INSTANCE(tim->instance))
        {
          LL_TIM_SetTriggerOutput(tim->instance, LL_TIM_TRGO_RESET);
        }
      tim_stop_ref_locked(tim);
      need_clk_disable = tim_close_ref_locked(tim);
    }
  spin_unlock_irqrestore(&tim->lock, flags);

  if (need_clk_disable)
    {
      (void)os_device_clock_disable(tim->dev);
    }

  return OS_RESULT_OK;
}

#ifdef CONFIG_STM32H7_TIM
static os_result stm32h7_tim_driver_probe(
    const os_device_desc *dev,
    const struct stm32h7_tim_driver_config *cfg)
{
  stm32h7_tim_host *slot;
  TIM_TypeDef *expected_inst;
  uint32_t clk_hz;
  uint32_t arr_max;

  if (dev == NULL || cfg == NULL || cfg->instance == NULL ||
      cfg->initial_period_ns == 0u ||
      cfg->initial_psc > UINT32_C(65535))
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->family != OS_FAMILY_NONE || dev->family_config != NULL)
    {
      return TIM_RES(OS_TYPE_MISMATCH);
    }

  if (dev->drv_priv == 0u)
    {
      return TIM_RES(OS_UNAVAILABLE);
    }

  expected_inst = stm32h7_tim_instance_for_number(cfg->instance_number);
  if (expected_inst == NULL || cfg->instance != expected_inst ||
      cfg->apb_bus != stm32h7_tim_expected_apb_bus(cfg->instance_number))
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  if ((IS_TIM_32B_COUNTER_INSTANCE(cfg->instance) != 0) != cfg->is_32bit ||
      (IS_TIM_BREAK_INSTANCE(cfg->instance) != 0) != cfg->has_bdtr)
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  if (cfg->trgo_update &&
      (!IS_TIM_MASTER_INSTANCE(cfg->instance) || cfg->period_mutable))
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  arr_max = cfg->is_32bit ? STM32H7_TIM_PWM_ARR_MAX_32BIT
                          : STM32H7_TIM_PWM_ARR_MAX_16BIT;
  if (cfg->initial_arr == 0u || cfg->initial_arr > arr_max)
    {
      return TIM_RES(OS_INVALID_ARGUMENT);
    }

  clk_hz = stm32h7_tim_clock_hz(cfg->apb_bus);
  if (clk_hz == 0u)
    {
      return TIM_RES(OS_UNAVAILABLE);
    }

  slot = (stm32h7_tim_host *)(uintptr_t)dev->drv_priv;
  memset(slot, 0, sizeof(*slot));
  spin_lock_init(&slot->lock);
  slot->in_use          = true;
  slot->dev             = dev;
  slot->instance        = cfg->instance;
  slot->instance_number = cfg->instance_number;
  slot->clk_hz          = clk_hz;
  slot->initial_psc     = cfg->initial_psc;
  slot->initial_arr     = cfg->initial_arr;
  slot->psc             = cfg->initial_psc;
  slot->arr             = cfg->initial_arr;
  slot->max_channels    = stm32h7_tim_max_channels_for_number(cfg->instance_number);
  slot->is_32bit        = cfg->is_32bit;
  slot->has_bdtr        = cfg->has_bdtr;
  slot->period_mutable  = cfg->period_mutable;
  slot->trgo_update     = cfg->trgo_update;

  /* Leave parent OS_FAMILY_NONE clock balanced 1:1 with boot.c:937/1177 */
  tim_init_timebase_hw(slot, slot->initial_psc, slot->initial_arr);
  return OS_RESULT_OK;
}

static uintptr_t stm32h7_tim_exclusive_mmio(
    const struct stm32h7_tim_driver_config *cfg)
{
  return (uintptr_t)cfg->instance;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_tim_driver,
                       struct stm32h7_tim_driver_config,
                       stm32h7_tim_priv_storage,
                       stm32h7_tim_driver_probe,
                       0u,
                       0u,
                       stm32h7_tim_exclusive_mmio);
#endif
