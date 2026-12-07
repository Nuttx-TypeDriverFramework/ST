#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_TIMER_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_TIMER_H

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

struct stm32h7_timer_driver_config
{
  TIM_TypeDef *instance;
  uint32_t     instance_number;  /* 1..8, 12..17, 23..24 */
  uint32_t     initial_psc;      /* Host-solved initial PSC (Counter/Capture) */
  uint32_t     initial_arr;      /* Host-solved initial ARR (Counter; full-scale for Enc/Cap) */
  uint8_t      apb_bus;          /* 1 = APB1, 2 = APB2 */
  uint8_t      capture_channel;  /* 1..4 for Capture mode, 0 otherwise */
  bool         is_32bit;
  bool         has_encoder;
  bool         has_slave_mode;
  bool         has_trgo;
  bool         has_split_cc_irq; /* true for TIM1/TIM8 in Capture OR Encoder mode (CC_IRQn at index 1) */
};

typedef struct stm32h7_timer_priv_storage
{
  _Alignas(8) uint8_t opaque[384];
} stm32h7_timer_priv_storage;

_Static_assert(sizeof(stm32h7_timer_priv_storage) == 384u,
               "stm32h7_timer_priv_storage must be 384 bytes");
_Static_assert(_Alignof(stm32h7_timer_priv_storage) == 8u,
               "stm32h7_timer_priv_storage must be 8-byte aligned");

OS_DRIVER_DECLARE(stm32h7_timer_driver, struct stm32h7_timer_driver_config);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_TIMER_H */
