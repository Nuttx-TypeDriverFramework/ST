#ifndef __H7_MOCK_ARCH_CHIP_STM32H7_GPIO_DRIVER_H
#define __H7_MOCK_ARCH_CHIP_STM32H7_GPIO_DRIVER_H

/* On 64-bit host, pointers are 8 bytes instead of 4 bytes (Cortex-M7), so
 * stm32h7_gpio_hw (40 B) exceeds the 32-bit ARM 24-byte priv storage ceiling.
 * Expand priv_storage for 64-bit host tests while keeping the real config
 * struct from <stm32h7_gpio_driver.h> intact.
 */
#define stm32h7_gpio_priv_storage stm32h7_gpio_priv_storage_arm32
#include <stm32h7_gpio_driver.h>
#undef stm32h7_gpio_priv_storage

typedef struct stm32h7_gpio_priv_storage
{
  _Alignas(8) uint8_t opaque[64];
} stm32h7_gpio_priv_storage;

#endif /* __H7_MOCK_ARCH_CHIP_STM32H7_GPIO_DRIVER_H */
