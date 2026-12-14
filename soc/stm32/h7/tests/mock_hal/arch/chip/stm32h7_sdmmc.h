#ifndef __H7_MOCK_ARCH_CHIP_STM32H7_SDMMC_H
#define __H7_MOCK_ARCH_CHIP_STM32H7_SDMMC_H

#include <stm32h7xx_ll_sdmmc.h>

/* Expand priv_storage for 64-bit host tests while keeping real config struct. */
#define stm32h7_sdmmc_priv_storage stm32h7_sdmmc_priv_storage_arm32
#include <stm32h7_sdmmc.h>
#undef stm32h7_sdmmc_priv_storage

typedef struct stm32h7_sdmmc_priv_storage
{
  _Alignas(64) uint8_t opaque[1536];
} stm32h7_sdmmc_priv_storage;

#endif /* __H7_MOCK_ARCH_CHIP_STM32H7_SDMMC_H */
