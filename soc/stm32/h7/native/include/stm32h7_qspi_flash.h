#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_QSPI_FLASH_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_QSPI_FLASH_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/types.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER

typedef enum stm32h7_qspi_flash_mode
{
  STM32H7_QSPI_MODE_BANK1      = 0u,
  STM32H7_QSPI_MODE_BANK2      = 1u,
  STM32H7_QSPI_MODE_DUAL_FLASH = 2u
} stm32h7_qspi_flash_mode;

struct stm32h7_qspi_flash_driver_config
{
  uintptr_t reg_base;              /* QSPI_R_BASE (0x52005000) */
  uintptr_t xip_base;              /* QSPI_BASE (0x90000000) */
  uint32_t  total_bytes;           /* Logical capacity: Single 1..128 MB, Dual 2..128 MB (64 MB) */
  uint32_t  erase_size;            /* Logical sector: Single 4096 or Dual-Flash 8192 */
  uint32_t  block_erase_size;      /* Logical block: Single 65536 or Dual-Flash 131072 (0=disabled) */
  uint32_t  page_size;             /* Logical page: Single 256 or Dual-Flash 512 (<= 512) */
  uint32_t  expected_jedec_id;     /* Per-chip 24-bit JEDEC ID (Dual-Flash checks both banks) */
  uint32_t  clock_divider;         /* Actual divider 1..256 (HAL Init.ClockPrescaler = divider - 1) */
  uint8_t   flash_mode;            /* stm32h7_qspi_flash_mode: BANK1 / BANK2 / DUAL_FLASH */
  uint8_t   mpu_region;            /* MPU_REGION_NUMBER12 (0x90000000) */
  uint8_t   fsize_reg;             /* DCR.FSIZE (ES0392: log2(total_bytes) in 20..27, 64MB=26) */
  uint8_t   cs_high_time_cycles;   /* 1..8 (derived >= 50 ns at actualHz; 100 MHz = 6) */
  uint8_t   address_size_bits;     /* 32 (0x6C/0xEC) or 24 (0x6B/0xEB with per_chip_bytes <= 16MB) */
  uint8_t   quad_read_cmd;         /* 0x6C / 0xEC (4B) or 0x6B / 0xEB (3B) */
  uint8_t   quad_read_dummy;       /* 0x6C/0x6B: 0..31 (8); 0xEC/0xEB: 2..31 (6) */
  uint8_t   quad_prog_cmd;         /* 0x34 (4B) or 0x32 (3B) */
  uint8_t   sector_erase_cmd;      /* 0x21 (4B) or 0x20 (3B) */
  uint8_t   block_erase_cmd;       /* 0xDC (4B) or 0xD8 (3B); non-zero when block_erase_size != 0 */
  uint8_t   transport_mode;        /* OS_TRANSPORT_POLL / OS_TRANSPORT_IRQ */
  IRQn_Type irqn;                  /* QUADSPI_IRQn (92) */
  bool      sample_shift_half;     /* true = QSPI_SAMPLE_SHIFTING_HALFCYCLE */
  bool      allow_xip_execute;     /* MPU R12 XN=0 allows XIP instruction fetch */
  bool      volatile_qe_write;     /* true = prefer 0x50+0x31 volatile QE write */
};

typedef struct stm32h7_qspi_flash_priv_storage
{
  _Alignas(8) uint8_t opaque[768];
} stm32h7_qspi_flash_priv_storage;

OS_DRIVER_DECLARE(stm32h7_qspi_flash_driver,
                  struct stm32h7_qspi_flash_driver_config);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_QSPI_FLASH_H */
