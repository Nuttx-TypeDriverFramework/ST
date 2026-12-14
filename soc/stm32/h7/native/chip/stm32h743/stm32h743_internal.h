/* Private STM32H743 silicon helpers (isolated inside VAR layer) */
#ifndef __MODULES_ST_STM32H7_CHIP_STM32H743_INTERNAL_H
#define __MODULES_ST_STM32H7_CHIP_STM32H743_INTERNAL_H

#include <stdbool.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>

#ifdef __cplusplus
extern "C" {
#endif

static inline bool stm32h743_overdrive_is_enabled(void)
{
  return (__HAL_RCC_SYSCFG_IS_CLK_ENABLED() != 0u) &&
         (READ_BIT(SYSCFG->PWRCR, SYSCFG_PWRCR_ODEN) != 0u);
}

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_CHIP_STM32H743_INTERNAL_H */
