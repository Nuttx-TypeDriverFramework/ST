#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_TIM_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_TIM_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER

struct stm32h7_tim_driver_config
{
  TIM_TypeDef *instance;
  uint64_t     initial_period_ns;
  uint32_t     instance_number; /* 1..8, 12..17, 23..24 */
  uint32_t     initial_psc;
  uint32_t     initial_arr;
  uint8_t      apb_bus;         /* 1 = APB1, 2 = APB2 */
  bool         is_32bit;
  bool         has_bdtr;
  bool         period_mutable;
  bool         trgo_update;     /* true when used as TRGO Update trigger (e.g. TIM6 for ADC) */
};

typedef struct stm32h7_tim_priv_storage
{
  _Alignas(8) uint8_t opaque[64];
} stm32h7_tim_priv_storage;

OS_DRIVER_DECLARE(stm32h7_tim_driver, struct stm32h7_tim_driver_config);

typedef struct stm32h7_tim_host stm32h7_tim_host;

/* Shared STM32H7 TIM host primitives consumed by stm32h7_pwm and stm32h7_adc */

stm32h7_tim_host *stm32h7_tim_find_by_device(const os_device_desc *dev);
uint32_t stm32h7_tim_get_clk_hz(const stm32h7_tim_host *tim);
uint32_t stm32h7_tim_get_instance_number(const stm32h7_tim_host *tim);
bool stm32h7_tim_is_period_mutable(const stm32h7_tim_host *tim);
bool stm32h7_tim_is_trgo_update(const stm32h7_tim_host *tim);
uint8_t stm32h7_tim_max_channels(const stm32h7_tim_host *tim);

os_result stm32h7_tim_claim_channel(stm32h7_tim_host *tim, uint8_t channel);
void stm32h7_tim_release_channel(stm32h7_tim_host *tim, uint8_t channel);
os_result stm32h7_tim_claim_trgo(stm32h7_tim_host *tim);
void stm32h7_tim_release_trgo(stm32h7_tim_host *tim);

os_result stm32h7_tim_open_ref(stm32h7_tim_host *tim);
os_result stm32h7_tim_close_ref(stm32h7_tim_host *tim);

os_result stm32h7_tim_channel_start_pwm(stm32h7_tim_host *tim,
                                        uint8_t channel,
                                        uint32_t ccr,
                                        bool active_low,
                                        bool idle_high);
os_result stm32h7_tim_channel_stop_pwm(stm32h7_tim_host *tim,
                                       uint8_t channel,
                                       bool active_low,
                                       bool idle_high);
os_result stm32h7_tim_channel_clamp_idle(stm32h7_tim_host *tim,
                                         uint8_t channel,
                                         bool active_low,
                                         bool idle_high);
os_result stm32h7_tim_set_ccr(stm32h7_tim_host *tim,
                              uint8_t channel,
                              uint32_t ccr);
os_result stm32h7_tim_set_period_and_ccr(stm32h7_tim_host *tim,
                                         uint8_t channel,
                                         uint64_t period_ns,
                                         uint32_t duty_ppm,
                                         bool use_pulse_ns,
                                         uint64_t pulse_ns,
                                         uint32_t *out_ccr);
os_result stm32h7_tim_get_timing(stm32h7_tim_host *tim,
                                 uint32_t *out_clk_hz,
                                 uint32_t *out_psc,
                                 uint32_t *out_arr);

os_result stm32h7_tim_trgo_start(stm32h7_tim_host *tim);
os_result stm32h7_tim_trgo_stop(stm32h7_tim_host *tim);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_TIM_H */
