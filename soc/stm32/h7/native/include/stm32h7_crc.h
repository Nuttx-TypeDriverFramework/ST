#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_CRC_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_CRC_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/types.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER

struct stm32h7_crc_driver_config
{
  CRC_TypeDef *instance; /* CRC_BASE (0x58024C00, CIntKind.UIntPtr) */
};

typedef struct stm32h7_crc_driver_config stm32h7_crc_driver_config_t;

typedef struct stm32h7_crc_priv_storage
{
  _Alignas(8) uint8_t opaque[128]; /* ~92 B (guarded by _Static_assert in stm32h7_crc.c) */
} stm32h7_crc_priv_storage;

OS_DRIVER_DECLARE(stm32h7_crc_driver, struct stm32h7_crc_driver_config);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_CRC_H */
