/* STM32H7 single-channel typed PWM driver (OS_FAMILY_PWM, Stage 30)
 *
 * Binds to its parent Stm32H7Tim host (Stage 20) via dev->parent. Pure
 * non-blocking LL register control with zero interrupts, glitch-free 100%
 * duty (CCR = ARR + 1), UDIS=1 atomic period updates, and active-clamp idle.
 * Parameter/session/null validation is guaranteed by certified core pwm.c.
 */
#include <nuttx/config.h>
#include <nuttx/typed/backend/pwm.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/pwm.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_pwm.h>
#include <arch/chip/stm32h7_tim.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "stm32h7_tim_common.h"

#define PWM_DRV_RES(c) ((os_result){ (c), OS_DOMAIN_PWM, 0u, 0u })

typedef enum stm32h7_pwm_state
{
  PWM_HW_CLOSED  = 0u,
  PWM_HW_OPENED  = 1u,
  PWM_HW_RUNNING = 2u
} stm32h7_pwm_state;

typedef struct stm32h7_pwm_hw
{
  os_pwm_backend                base;
  stm32h7_tim_host             *tim;
  const os_pwm_family_config_t *cfg;
  uint32_t                      ccr;
  uint8_t                       channel;
  stm32h7_pwm_state             state;
} stm32h7_pwm_hw;

_Static_assert(sizeof(stm32h7_pwm_hw) <= sizeof(stm32h7_pwm_priv_storage),
               "stm32h7_pwm_priv_storage too small");
_Static_assert(_Alignof(stm32h7_pwm_hw) <= _Alignof(stm32h7_pwm_priv_storage),
               "stm32h7_pwm_priv_storage alignment insufficient");

static inline bool pwm_is_active_low(const stm32h7_pwm_hw *hw)
{
  return hw->cfg->polarity == OS_PWM_POLARITY_ACTIVE_LOW;
}

static inline bool pwm_is_idle_high(const stm32h7_pwm_hw *hw)
{
  return hw->cfg->idle_level == OS_PWM_IDLE_HIGH;
}

static os_result pwm_clamp_idle(stm32h7_pwm_hw *hw)
{
  return stm32h7_tim_channel_clamp_idle(hw->tim, hw->channel,
                                        pwm_is_active_low(hw),
                                        pwm_is_idle_high(hw));
}

static os_result stm32h7_pwm_open(os_pwm_backend *base)
{
  stm32h7_pwm_hw *hw = OS_CONTAINER_OF(base, stm32h7_pwm_hw, base);
  uint32_t arr = 0u;
  os_result res;

  if (hw->state != PWM_HW_CLOSED)
    {
      return OS_RESULT_OK;
    }

  res = stm32h7_tim_open_ref(hw->tim);
  if (res.code != OS_OK)
    {
      return res;
    }

  res = stm32h7_tim_get_timing(hw->tim, NULL, NULL, &arr);
  if (res.code != OS_OK)
    {
      (void)stm32h7_tim_close_ref(hw->tim);
      return res;
    }

  hw->ccr = stm32h7_tim_ccr_from_duty_ppm(arr, hw->cfg->initial_duty_ppm);
  (void)stm32h7_tim_set_ccr(hw->tim, hw->channel, hw->ccr);
  res = pwm_clamp_idle(hw);
  if (res.code != OS_OK)
    {
      (void)stm32h7_tim_close_ref(hw->tim);
      return res;
    }

  hw->state = PWM_HW_OPENED;
  return OS_RESULT_OK;
}

static os_result stm32h7_pwm_stop(os_pwm_backend *base)
{
  stm32h7_pwm_hw *hw = OS_CONTAINER_OF(base, stm32h7_pwm_hw, base);

  if (hw->state == PWM_HW_RUNNING)
    {
      hw->state = PWM_HW_OPENED;
      return stm32h7_tim_channel_stop_pwm(hw->tim, hw->channel,
                                          pwm_is_active_low(hw),
                                          pwm_is_idle_high(hw));
    }

  return pwm_clamp_idle(hw);
}

static os_result stm32h7_pwm_close(os_pwm_backend *base)
{
  stm32h7_pwm_hw *hw = OS_CONTAINER_OF(base, stm32h7_pwm_hw, base);
  os_result stop_res = OS_RESULT_OK;
  os_result close_res;

  if (hw->state == PWM_HW_CLOSED)
    {
      return OS_RESULT_OK;
    }

  if (hw->state == PWM_HW_RUNNING)
    {
      /* channel_stop_pwm() already clamps the pin to idle_level */
      stop_res = stm32h7_tim_channel_stop_pwm(hw->tim, hw->channel,
                                              pwm_is_active_low(hw),
                                              pwm_is_idle_high(hw));
    }
  else
    {
      (void)pwm_clamp_idle(hw);
    }

  hw->state = PWM_HW_CLOSED;
  close_res = stm32h7_tim_close_ref(hw->tim);
  return (stop_res.code != OS_OK) ? stop_res : close_res;
}

static os_result stm32h7_pwm_shutdown(os_pwm_backend *base)
{
  stm32h7_pwm_hw *hw = OS_CONTAINER_OF(base, stm32h7_pwm_hw, base);
  os_result rc = stm32h7_pwm_close(base);

  if (rc.code == OS_OK && hw->tim != NULL)
    {
      stm32h7_tim_release_channel(hw->tim, hw->channel);
      hw->tim = NULL;
    }

  return rc;
}

static os_result stm32h7_pwm_start(os_pwm_backend *base)
{
  stm32h7_pwm_hw *hw = OS_CONTAINER_OF(base, stm32h7_pwm_hw, base);
  os_result res;

  if (hw->state == PWM_HW_RUNNING)
    {
      return OS_RESULT_OK;
    }

  res = stm32h7_tim_channel_start_pwm(hw->tim, hw->channel, hw->ccr,
                                      pwm_is_active_low(hw),
                                      pwm_is_idle_high(hw));
  if (res.code == OS_OK)
    {
      hw->state = PWM_HW_RUNNING;
    }

  return res;
}

static os_result stm32h7_pwm_set_duty_ppm(os_pwm_backend *base,
                                          uint32_t duty_ppm)
{
  stm32h7_pwm_hw *hw = OS_CONTAINER_OF(base, stm32h7_pwm_hw, base);
  uint32_t arr = 0u;
  uint32_t ccr;
  os_result res;

  OS_TRY(stm32h7_tim_get_timing(hw->tim, NULL, NULL, &arr));
  ccr = stm32h7_tim_ccr_from_duty_ppm(arr, duty_ppm);
  res = stm32h7_tim_set_ccr(hw->tim, hw->channel, ccr);
  if (res.code == OS_OK)
    {
      hw->ccr = ccr;
    }

  return res;
}

static os_result stm32h7_pwm_set_pulse_ns(os_pwm_backend *base,
                                          uint64_t pulse_ns)
{
  stm32h7_pwm_hw *hw = OS_CONTAINER_OF(base, stm32h7_pwm_hw, base);
  uint32_t clk_hz = 0u;
  uint32_t psc = 0u;
  uint32_t arr = 0u;
  uint32_t ccr = 0u;
  os_result res;

  OS_TRY(stm32h7_tim_get_timing(hw->tim, &clk_hz, &psc, &arr));
  if (!stm32h7_tim_ccr_from_pulse_ns(clk_hz, psc, arr, pulse_ns, &ccr))
    {
      return PWM_DRV_RES(OS_INVALID_ARGUMENT);
    }

  res = stm32h7_tim_set_ccr(hw->tim, hw->channel, ccr);
  if (res.code == OS_OK)
    {
      hw->ccr = ccr;
    }

  return res;
}

static os_result stm32h7_pwm_set_period_duty(os_pwm_backend *base,
                                             uint64_t period_ns,
                                             uint32_t duty_ppm)
{
  stm32h7_pwm_hw *hw = OS_CONTAINER_OF(base, stm32h7_pwm_hw, base);
  uint32_t new_ccr = 0u;
  os_result res;

  res = stm32h7_tim_set_period_and_ccr(hw->tim, hw->channel, period_ns,
                                       duty_ppm, false, 0u, &new_ccr);
  if (res.code == OS_OK)
    {
      hw->ccr = new_ccr;
    }

  return res;
}

static os_result stm32h7_pwm_set_period_pulse(os_pwm_backend *base,
                                              uint64_t period_ns,
                                              uint64_t pulse_ns)
{
  stm32h7_pwm_hw *hw = OS_CONTAINER_OF(base, stm32h7_pwm_hw, base);
  uint32_t new_ccr = 0u;
  os_result res;

  res = stm32h7_tim_set_period_and_ccr(hw->tim, hw->channel, period_ns,
                                       0u, true, pulse_ns, &new_ccr);
  if (res.code == OS_OK)
    {
      hw->ccr = new_ccr;
    }

  return res;
}

static os_result stm32h7_pwm_get_info(os_pwm_backend *base, os_pwm_info *out)
{
  stm32h7_pwm_hw *hw = OS_CONTAINER_OF(base, stm32h7_pwm_hw, base);

  out->timer_clk_hz   = stm32h7_tim_get_clk_hz(hw->tim);
  out->polarity       = hw->cfg->polarity;
  out->idle_level     = hw->cfg->idle_level;
  out->period_mutable = hw->cfg->period_mutable;
  return OS_RESULT_OK;
}

static os_result stm32h7_pwm_get_state(os_pwm_backend *base, os_pwm_state *out)
{
  stm32h7_pwm_hw *hw = OS_CONTAINER_OF(base, stm32h7_pwm_hw, base);
  uint32_t clk_hz = 0u;
  uint32_t psc = 0u;
  uint32_t arr = 0u;
  uint64_t steps;
  uint64_t period_ticks;
  uint64_t eff_ccr;
  uint64_t pulse_ticks;

  OS_TRY(stm32h7_tim_get_timing(hw->tim, &clk_hz, &psc, &arr));

  steps = (uint64_t)arr + UINT64_C(1);
  period_ticks = ((uint64_t)psc + UINT64_C(1)) * steps;
  eff_ccr = ((uint64_t)hw->ccr > steps) ? steps : (uint64_t)hw->ccr;
  pulse_ticks = ((uint64_t)psc + UINT64_C(1)) * eff_ccr;

  out->actual_period_ns = stm32h7_tim_ticks_to_ns(period_ticks, clk_hz);
  out->actual_pulse_ns  = stm32h7_tim_ticks_to_ns(pulse_ticks, clk_hz);
  out->actual_duty_ppm  = stm32h7_tim_ratio_to_ppm((uint64_t)hw->ccr, steps);
  out->resolution_steps = (steps > UINT32_MAX) ? UINT32_MAX : (uint32_t)steps;
  out->running          = (hw->state == PWM_HW_RUNNING);
  return OS_RESULT_OK;
}

static const os_pwm_backend_ops k_stm32h7_pwm_ops =
{
  .open             = stm32h7_pwm_open,
  .close            = stm32h7_pwm_close,
  .start            = stm32h7_pwm_start,
  .stop             = stm32h7_pwm_stop,
  .set_duty_ppm     = stm32h7_pwm_set_duty_ppm,
  .set_pulse_ns     = stm32h7_pwm_set_pulse_ns,
  .set_period_duty  = stm32h7_pwm_set_period_duty,
  .set_period_pulse = stm32h7_pwm_set_period_pulse,
  .get_info         = stm32h7_pwm_get_info,
  .get_state        = stm32h7_pwm_get_state,
  .shutdown         = stm32h7_pwm_shutdown
};

static os_result stm32h7_pwm_driver_probe(
    const os_device_desc *dev,
    const struct stm32h7_pwm_driver_config *cfg)
{
  stm32h7_tim_host *tim;
  const os_pwm_family_config_t *fcfg;
  stm32h7_pwm_hw *hw;
  uint32_t arr = 0u;
  os_result res;

  if (dev == NULL || cfg == NULL || dev->parent == NULL ||
      dev->family != OS_FAMILY_PWM || dev->family_config == NULL)
    {
      return PWM_DRV_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return PWM_DRV_RES(OS_UNAVAILABLE);
    }

  fcfg = (const os_pwm_family_config_t *)(uintptr_t)dev->family_config;
  if (fcfg->initial_period_ns == 0u ||
      fcfg->initial_duty_ppm > OS_PWM_DUTY_PPM_MAX ||
      (fcfg->polarity != OS_PWM_POLARITY_ACTIVE_HIGH &&
       fcfg->polarity != OS_PWM_POLARITY_ACTIVE_LOW) ||
      (fcfg->idle_level != OS_PWM_IDLE_LOW &&
       fcfg->idle_level != OS_PWM_IDLE_HIGH))
    {
      return PWM_DRV_RES(OS_INVALID_ARGUMENT);
    }

  tim = stm32h7_tim_find_by_device(dev->parent);
  if (tim == NULL)
    {
      return PWM_DRV_RES(OS_DEPENDENCY_FAILED);
    }

  if (stm32h7_tim_is_trgo_update(tim) ||
      cfg->channel < 1u || cfg->channel > stm32h7_tim_max_channels(tim))
    {
      return PWM_DRV_RES(OS_INVALID_ARGUMENT);
    }

  if (fcfg->period_mutable && !stm32h7_tim_is_period_mutable(tim))
    {
      return PWM_DRV_RES(OS_CONFIG_CONFLICT);
    }

  /* Gate 6: claim exclusive channel BEFORE touching hardware pin state */
  OS_TRY(stm32h7_tim_claim_channel(tim, cfg->channel));

  (void)stm32h7_tim_get_timing(tim, NULL, NULL, &arr);

  hw = (stm32h7_pwm_hw *)(uintptr_t)dev->drv_priv;
  memset(hw, 0, sizeof(*hw));
  hw->base.ops = &k_stm32h7_pwm_ops;
  hw->tim      = tim;
  hw->cfg      = fcfg;
  hw->channel  = cfg->channel;
  hw->ccr      = stm32h7_tim_ccr_from_duty_ppm(arr, fcfg->initial_duty_ppm);
  hw->state    = PWM_HW_CLOSED;

  /* Clamp the AF_PP pin immediately during probe so external power stages
   * never float between boot and the first os_pwm_open().
   */
  res = stm32h7_tim_open_ref(tim);
  if (res.code != OS_OK)
    {
      goto err_release;
    }

  res = pwm_clamp_idle(hw);
  (void)stm32h7_tim_close_ref(tim);
  if (res.code != OS_OK)
    {
      goto err_release;
    }

  if (os_pwm_register_device(dev, &hw->base).code != OS_OK)
    {
      res = PWM_DRV_RES(OS_IO_ERROR);
      goto err_release;
    }

  return OS_RESULT_OK;

err_release:
  memset(hw, 0, sizeof(*hw));
  stm32h7_tim_release_channel(tim, cfg->channel);
  return res;
}

OS_DRIVER_WITH_PRIV(stm32h7_pwm_driver,
                    struct stm32h7_pwm_driver_config,
                    stm32h7_pwm_priv_storage,
                    stm32h7_pwm_driver_probe);
