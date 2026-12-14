#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_SPI_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_SPI_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/driver.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct stm32h7_spi_cs_pin
{
  uint8_t port_index;
  uint8_t line;
  bool    active_high;
} stm32h7_spi_cs_pin;

static inline stm32h7_spi_cs_pin stm32h7_spi_cs_decode(uint32_t cs_id)
{
  stm32h7_spi_cs_pin out;

  out.port_index  = (uint8_t)((cs_id >> 8u) & 0xFFu);
  out.line        = (uint8_t)(cs_id & 0xFFu);
  out.active_high = (cs_id & UINT32_C(0x10000)) != 0u;
  return out;
}

#ifdef USE_HAL_DRIVER

struct stm32h7_spi_driver_config
{
  SPI_TypeDef *instance;
};

typedef struct stm32h7_spi_priv_storage
{
  _Alignas(8) uint8_t opaque[248];
} stm32h7_spi_priv_storage;

OS_DRIVER_DECLARE(stm32h7_spi_driver, struct stm32h7_spi_driver_config);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_SPI_H */
