#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_VARIANT_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_VARIANT_H

#include <nuttx/typed/types.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef USE_HAL_DRIVER
#  include <arch/chip/stm32h7_cmsis.h>
#  include <stm32h7xx_ll_bus.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Canonical bus master IDs & cache geometry across STM32H7 (RM0468 Table 6) */

#define STM32H7_CPU_MASTER_ID         1u
#define STM32H7_DMA1_MASTER_ID        2u
#define STM32H7_DMA2_MASTER_ID        3u
#define STM32H7_BDMA_MASTER_ID        4u
#define STM32H7_MDMA_MASTER_ID        5u
#define STM32H7_SDMMC1_IDMA_MASTER_ID 6u
#define STM32H7_SDMMC2_IDMA_MASTER_ID 7u
#define STM32H7_ETH_DMA_MASTER_ID     8u
#define STM32H7_USB_OTG_DMA_MASTER_ID 9u
#define STM32H7_LTDC_MASTER_ID        10u
#define STM32H7_DMA2D_MASTER_ID       11u
#define STM32H7_DCACHE_LINE_BYTES     32u

typedef enum stm32h7_ll_bus_group
{
  STM32H7_LL_BUS_AHB1_GRP1 = 1u,
  STM32H7_LL_BUS_AHB2_GRP1 = 2u,
  STM32H7_LL_BUS_AHB3_GRP1 = 3u,
  STM32H7_LL_BUS_AHB4_GRP1 = 4u,
  STM32H7_LL_BUS_APB1_GRP1 = 5u,
  STM32H7_LL_BUS_APB1_GRP2 = 6u,
  STM32H7_LL_BUS_APB2_GRP1 = 7u,
  STM32H7_LL_BUS_APB3_GRP1 = 8u,
  STM32H7_LL_BUS_APB4_GRP1 = 9u
} stm32h7_ll_bus_group;

#define STM32H7_LL_BUS_GROUP_COUNT    10u

/* Boot-time RCC->RSR reset-cause flags latched once in Stage 0 before
 * clearing RCC->RSR via __HAL_RCC_CLEAR_RESET_FLAGS().
 */

typedef enum stm32h7_reset_flag
{
  STM32H7_RESET_FLAG_NONE  = 0u,
  STM32H7_RESET_FLAG_IWDG1 = 1u << 0,
  STM32H7_RESET_FLAG_WWDG1 = 1u << 1,
  STM32H7_RESET_FLAG_SFT   = 1u << 2,
  STM32H7_RESET_FLAG_PIN   = 1u << 3,
  STM32H7_RESET_FLAG_POR   = 1u << 4,
  STM32H7_RESET_FLAG_BOR   = 1u << 5,
  STM32H7_RESET_FLAG_LPWR1 = 1u << 6
} stm32h7_reset_flag;

bool stm32h7_ll_bus_clock_control(uint8_t bus_group,
                                  uint32_t periph_mask,
                                  bool enable,
                                  bool pulse_reset);
uint32_t stm32h7_boot_reset_flags(void);

typedef struct stm32h7_mpu_region_desc
{
  uint8_t  number;
  uint32_t base;
  uint8_t  size;
  uint8_t  srd;
  uint32_t access;
  uint8_t  exec;
  uint8_t  tex;
  uint8_t  cacheable;
  uint8_t  bufferable;
  uint8_t  shareable;
} stm32h7_mpu_region_desc;

#ifdef USE_HAL_DRIVER
/* C11 integer constant expression mapping STM32H7 Flash size -> MPU size code */
#define STM32H7_MPU_FLASH_SIZE_CODE(bytes)                         \
  (((bytes) == UINT32_C(128)  * 1024u) ? MPU_REGION_SIZE_128KB :   \
   ((bytes) == UINT32_C(512)  * 1024u) ? MPU_REGION_SIZE_512KB :   \
   ((bytes) == UINT32_C(1024) * 1024u) ? MPU_REGION_SIZE_1MB   :   \
   ((bytes) == UINT32_C(2048) * 1024u) ? MPU_REGION_SIZE_2MB   :   \
   UINT32_C(0xFF))

/* R2: Internal Flash at 0x08000000 - Normal Write-Through, Not-Shareable, RWX */
#define STM32H7_MPU_FLASH(bytes)                                              \
  {                                                                           \
    MPU_REGION_NUMBER2, UINT32_C(0x08000000),                                 \
    (uint8_t)STM32H7_MPU_FLASH_SIZE_CODE(bytes), 0x00u,                       \
    MPU_REGION_FULL_ACCESS, MPU_INSTRUCTION_ACCESS_ENABLE,                    \
    MPU_TEX_LEVEL0, MPU_ACCESS_CACHEABLE, MPU_ACCESS_NOT_BUFFERABLE,          \
    MPU_ACCESS_NOT_SHAREABLE                                                  \
  }

/* On-chip SRAM - Normal Write-Back Write-Allocate (TEX=1, C=1, B=1, S=0) */
#define STM32H7_MPU_SRAM_WBWA(num, base_addr, size_code, srd_mask, exec_flag) \
  {                                                                           \
    (num), (base_addr), (size_code), (srd_mask),                              \
    MPU_REGION_FULL_ACCESS, (exec_flag),                                      \
    MPU_TEX_LEVEL1, MPU_ACCESS_CACHEABLE, MPU_ACCESS_BUFFERABLE,              \
    MPU_ACCESS_NOT_SHAREABLE                                                  \
  }
#endif /* USE_HAL_DRIVER */

/* Sub-series silicon hooks (chip/stm32h7<line>/) */

const stm32h7_mpu_region_desc *stm32h7_variant_mpu_regions(size_t *out_count);
uint32_t stm32h7_variant_active_vos(void);
uint32_t stm32h7_variant_max_sdclk_hz(uint32_t vos_scale);
uint32_t stm32h7_variant_max_sdmmc_ker_hz(void);

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_VARIANT_H */
