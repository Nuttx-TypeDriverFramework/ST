#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_GPIO_DRIVER_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_GPIO_DRIVER_H

#include <nuttx/typed/driver.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

struct stm32h7_gpio_driver_config
{
  uint8_t irq_priority; /* 8..15 when irq_enabled */
  bool    irq_enabled;
};

OS_DRIVER_DECLARE(stm32h7_gpio_driver, struct stm32h7_gpio_driver_config);

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_GPIO_DRIVER_H */
