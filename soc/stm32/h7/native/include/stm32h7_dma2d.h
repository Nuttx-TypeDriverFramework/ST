#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_DMA2D_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_DMA2D_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/types.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER

struct stm32h7_dma2d_driver_config
{
  DMA2D_TypeDef *instance;         /* DMA2D_BASE (0x52001000, CIntKind.UIntPtr) */
  uint32_t       dma_master_id;    /* STM32H7_DMA2D_MASTER_ID (11u) */
  uint8_t        dead_time_cycles; /* 0 = disabled, 1..255 HCLK3 cycles */
};

OS_DRIVER_DECLARE(stm32h7_dma2d_driver, struct stm32h7_dma2d_driver_config);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_DMA2D_H */
