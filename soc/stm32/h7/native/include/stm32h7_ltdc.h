#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_LTDC_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_LTDC_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/types.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER

struct stm32h7_ltdc_driver_config
{
  LTDC_TypeDef *instance;
  uint32_t      dma_master_id;
  uint32_t      pixel_clock_hz;
  uint32_t      default_format;
  uint16_t      width;
  uint16_t      height;
  uint16_t      hsw;
  uint16_t      hbp;
  uint16_t      hfp;
  uint16_t      vsh;
  uint16_t      vbp;
  uint16_t      vfp;
  uint8_t       pll3r_div;
  uint8_t       hsync_polarity;
  uint8_t       vsync_polarity;
  uint8_t       de_polarity;
  uint8_t       pclk_edge;
  uint8_t       max_layers;
};

typedef struct stm32h7_ltdc_driver_config stm32h7_ltdc_driver_config_t;

typedef struct stm32h7_ltdc_priv_storage
{
  _Alignas(8) uint8_t opaque[288];
} stm32h7_ltdc_priv_storage;

OS_DRIVER_DECLARE(stm32h7_ltdc_driver, struct stm32h7_ltdc_driver_config);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_LTDC_H */
