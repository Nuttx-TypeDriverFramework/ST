#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_ETH_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_ETH_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/types.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER

struct stm32h7_eth_driver_config
{
  ETH_TypeDef *instance;
  uint32_t     dma_master_id;
  bool         rmii;
};

typedef struct stm32h7_eth_priv_storage
{
  _Alignas(32) uint8_t opaque[480];
} stm32h7_eth_priv_storage;

OS_DRIVER_DECLARE(stm32h7_eth_driver, struct stm32h7_eth_driver_config);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_ETH_H */
