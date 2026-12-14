#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_OSPI_FLASH_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_OSPI_FLASH_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/types.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER

struct stm32h7_ospi_flash_driver_config
{
  uintptr_t reg_base;              /* OCTOSPI1_R_BASE (0x52005000) or OCTOSPI2_R_BASE (0x5200A000) */
  uintptr_t xip_base;              /* OCTOSPI1_BASE (0x90000000) or OCTOSPI2_BASE (0x70000000) */
  uint32_t  total_bytes;           /* 64 MB = 0x04000000 */
  uint32_t  erase_size;            /* 4096 */
  uint32_t  block_erase_size;      /* 65536 */
  uint32_t  page_size;             /* 256 */
  uint32_t  expected_jedec_id;     /* Expected 24-bit JEDEC ID (RDID 0x9F) */
  uint32_t  clock_prescaler;       /* 1..256 (V1.3 = 2 -> 100 MHz) */
  uint8_t   io_port;               /* 1 = OCTOSPIM Port 1, 2 = OCTOSPIM Port 2 */
  uint8_t   mpu_region;            /* MPU_REGION_NUMBER12 (OCTOSPI1) or MPU_REGION_NUMBER13 (OCTOSPI2) */
  uint8_t   device_size_pow2;      /* 26 (2^26 = 64 MB) */
  uint8_t   cs_high_time_cycles;   /* 1..8 (derived >= 50 ns at actualHz; 100 MHz = 6) */
  uint8_t   quad_read_cmd;         /* 0x6C (1-1-4 4B) or 0xEC (1-4-4 4B) */
  uint8_t   quad_read_dummy;       /* 8 (0x6C) or 6 (0xEC) */
  uint8_t   quad_prog_cmd;         /* 0x34 (1-1-4 4B) */
  uint8_t   sector_erase_cmd;      /* 0x21 (4 KB 4B) */
  uint8_t   block_erase_cmd;       /* 0xDC (64 KB 4B) */
  uint8_t   transport_mode;        /* OS_TRANSPORT_POLL / OS_TRANSPORT_IRQ */
  IRQn_Type irqn;                  /* OCTOSPI1_IRQn (92) or OCTOSPI2_IRQn (150) */
  bool      sample_shift_half;     /* true = HALFCYCLE */
  bool      allow_xip_execute;     /* MPU XN=0 allows XIP instruction fetch */
  bool      volatile_qe_write;     /* true = prefer 0x50+0x31 volatile QE write */
};

typedef struct stm32h7_ospi_flash_priv_storage
{
  _Alignas(8) uint8_t opaque[832];
} stm32h7_ospi_flash_priv_storage;

OS_DRIVER_DECLARE(stm32h7_ospi_flash_driver,
                  struct stm32h7_ospi_flash_driver_config);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_OSPI_FLASH_H */
