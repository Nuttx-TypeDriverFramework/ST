#ifndef __H7_MOCK_ARCH_CHIP_STM32H7_SPI_H
#define __H7_MOCK_ARCH_CHIP_STM32H7_SPI_H

/* On 64-bit host, pointers are 8 bytes instead of 4 bytes (Cortex-M7), so
 * stm32h7_spi_port exceeds the 32-bit ARM 248-byte priv storage ceiling.
 * Expand priv_storage to 320 bytes for 64-bit host tests while keeping all
 * real config structs and API prototypes from <stm32h7_spi.h> intact.
 */
#define stm32h7_spi_priv_storage stm32h7_spi_priv_storage_arm32
#include <stm32h7_spi.h>
#undef stm32h7_spi_priv_storage

typedef struct stm32h7_spi_priv_storage
{
  _Alignas(8) uint8_t opaque[320];
} stm32h7_spi_priv_storage;

#endif /* __H7_MOCK_ARCH_CHIP_STM32H7_SPI_H */
