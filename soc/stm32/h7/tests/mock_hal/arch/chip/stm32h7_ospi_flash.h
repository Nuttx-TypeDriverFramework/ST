#ifndef __H7_MOCK_ARCH_CHIP_STM32H7_OSPI_FLASH_H
#define __H7_MOCK_ARCH_CHIP_STM32H7_OSPI_FLASH_H

/* Expand priv_storage to 1024 B for 64-bit host tests while keeping real config. */
#define stm32h7_ospi_flash_priv_storage stm32h7_ospi_flash_priv_storage_arm32
#include <stm32h7_ospi_flash.h>
#undef stm32h7_ospi_flash_priv_storage

typedef struct stm32h7_ospi_flash_priv_storage
{
  _Alignas(8) uint8_t opaque[1024];
} stm32h7_ospi_flash_priv_storage;

#endif /* __H7_MOCK_ARCH_CHIP_STM32H7_OSPI_FLASH_H */
