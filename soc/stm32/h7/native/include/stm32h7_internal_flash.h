#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_INTERNAL_FLASH_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_INTERNAL_FLASH_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/types.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER

/* Diagnostic detail codes carried in os_result.detail (OS_DOMAIN_STORAGE) */
typedef enum stm32h7_iflash_err_detail
{
  STM32H7_IFLASH_ERR_NONE            = 0u,
  STM32H7_IFLASH_ERR_BAD_GEOM        = 1u,
  STM32H7_IFLASH_ERR_OUT_OF_FLASH    = 2u,
  STM32H7_IFLASH_ERR_SECTOR0_BANNED  = 3u,
  STM32H7_IFLASH_ERR_FW_BOUNDS       = 4u,
  STM32H7_IFLASH_ERR_FW_OVERLAP      = 5u,
  STM32H7_IFLASH_ERR_PART_OVERLAP    = 6u,
  STM32H7_IFLASH_ERR_WORD_ALIGNMENT  = 7u,
  STM32H7_IFLASH_ERR_NOT_ERASED      = 8u,
  STM32H7_IFLASH_ERR_UNLOCK_FAILED   = 9u,
  STM32H7_IFLASH_ERR_ERASE_HAL       = 10u,
  STM32H7_IFLASH_ERR_PROGRAM_HAL     = 11u,
  STM32H7_IFLASH_ERR_VERIFY          = 12u,
  STM32H7_IFLASH_ERR_BANK_XIP_BUSY   = 13u
} stm32h7_iflash_err_detail;

struct stm32h7_internal_flash_driver_config
{
  uintptr_t reg_base;          /* FLASH_R_BASE (0x52002000) */
  uintptr_t region_base;       /* 128 KB sector-aligned partition base (e.g. 0x081E0000) */
  uint32_t  region_size;       /* 128 KB sector-multiple partition bytes > 0 (e.g. 131072) */
  uint32_t  sector_size;       /* Must match compile-time FLASH_SECTOR_SIZE (131072 B) */
  uint32_t  flash_word_bytes;  /* Must match compile-time 256-bit ECC Flash Word (32 B) */
  bool      allow_xip_execute; /* os_mtd_xip_view.executable policy (false for DTB/data) */
};

typedef struct stm32h7_internal_flash_priv_storage
{
  _Alignas(32) uint8_t opaque[160];
} stm32h7_internal_flash_priv_storage;

OS_DRIVER_DECLARE(stm32h7_internal_flash_driver,
                  struct stm32h7_internal_flash_driver_config);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_INTERNAL_FLASH_H */
