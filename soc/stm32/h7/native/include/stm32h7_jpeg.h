#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_JPEG_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_JPEG_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/types.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(USE_HAL_DRIVER) && defined(JPEG)

struct stm32h7_jpeg_driver_config
{
  JPEG_TypeDef *instance;         /* JPGDEC_BASE (0x52003000, CIntKind.UIntPtr) */
  uint8_t      *mcu_buf0;         /* DTB StorageRequest: 32 B aligned AXI SRAM */
  uint8_t      *mcu_buf1;         /* DTB StorageRequest: 32 B aligned AXI SRAM */
  uint8_t      *bs_buf0;          /* DTB StorageRequest: 32 B aligned AXI SRAM */
  uint8_t      *bs_buf1;          /* DTB StorageRequest: 32 B aligned AXI SRAM */
  uint32_t      dma_master_id;    /* STM32H7_MDMA_MASTER_ID (5u) */
  uint32_t      mcu_buf_bytes;    /* Per-slot MCU staging (default 12288, % 768 == 0) */
  uint32_t      bs_buf_bytes;     /* Per-slot bitstream staging (default 4096, % 32 == 0) */
  uint8_t       in_mdma_channel;  /* MDMA channel 0..15 for JPEG input FIFO */
  uint8_t       out_mdma_channel; /* MDMA channel 0..15 for JPEG output FIFO */
  uint8_t       nvic_priority;    /* Shared NVIC priority 8..15 (JPEG_IRQn == MDMA_IRQn) */
};

typedef struct stm32h7_jpeg_driver_config stm32h7_jpeg_driver_config_t;

typedef struct stm32h7_jpeg_priv_storage
{
  _Alignas(8) uint8_t opaque[640]; /* Guarded by _Static_assert in stm32h7_jpeg.c */
} stm32h7_jpeg_priv_storage;

OS_DRIVER_DECLARE(stm32h7_jpeg_driver, struct stm32h7_jpeg_driver_config);

#endif /* USE_HAL_DRIVER && JPEG */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_JPEG_H */
