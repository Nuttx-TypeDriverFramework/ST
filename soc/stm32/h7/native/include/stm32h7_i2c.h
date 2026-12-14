#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_I2C_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_I2C_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/driver.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER

struct stm32h7_i2c_driver_config
{
  I2C_TypeDef *instance;
  uint32_t     instance_number; /* 1..5 */
  uint32_t     timingr;         /* Host-solved RM0468 TIMINGR */
  uint8_t      dnf;             /* 0..15 */
  bool         analog_filter;
  bool         fm_plus;
};

typedef struct stm32h7_i2c_priv_storage
{
  _Alignas(8) uint8_t opaque[224];
} stm32h7_i2c_priv_storage;

OS_DRIVER_DECLARE(stm32h7_i2c_driver, struct stm32h7_i2c_driver_config);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_I2C_H */
