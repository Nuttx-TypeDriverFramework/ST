#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_SDMMC_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_SDMMC_H

#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/driver.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER

struct stm32h7_sdmmc_driver_config
{
  SDMMC_TypeDef   *instance;
  uint32_t         instance_number;     /* 1 or 2 */
  uint8_t          idma_master_id;      /* 6 (SDMMC1) or 7 (SDMMC2) */
  uint8_t          bus_width;           /* 1, 4, or 8 */
  uint8_t          media_policy;        /* os_sdmmc_media_policy */
  uint8_t          irq_priority;        /* 8..15 (CD EXTI priority; also Poll mode) */
  bool             removable;
  bool             cd_active_low;
  bool             wp_active_low;
  stm32h7_pin_spec cd_pin;              /* STM32H7_PIN_SPEC_NONE when absent */
  stm32h7_pin_spec wp_pin;              /* STM32H7_PIN_SPEC_NONE when absent */
};

OS_DRIVER_DECLARE(stm32h7_sdmmc_driver, struct stm32h7_sdmmc_driver_config);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_SDMMC_H */
