/* STM32H743 MPU memory map & FMC SDCLK limit hooks (RM0433 / DS12110) */
#include <nuttx/config.h>
#include <arch/chip/stm32h7_variant.h>

#include <stddef.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>

#include "stm32h743_internal.h"

#ifndef STM32H743xx
#  error "stm32h743_soc.c requires STM32H743xx"
#endif

_Static_assert(STM32H7_MPU_FLASH_SIZE_CODE(CONFIG_FLASH_SIZE) != UINT32_C(0xFF),
               "CONFIG_FLASH_SIZE must be a supported power-of-two STM32H7 Flash size");

const stm32h7_mpu_region_desc *stm32h7_variant_mpu_regions(size_t *out_count)
{
  static const stm32h7_mpu_region_desc k_h743_regions[] =
  {
    /* R2: Internal Flash (1 MB H743xG / 2 MB H743xI) - Normal WT, S=0 */
    STM32H7_MPU_FLASH(CONFIG_FLASH_SIZE),

    /* R5: AXI SRAM 512 KB (0x24000000..0x2407FFFF) - WBWA RWX */
    STM32H7_MPU_SRAM_WBWA(MPU_REGION_NUMBER5, UINT32_C(0x24000000),
                          MPU_REGION_SIZE_512KB, 0x00u,
                          MPU_INSTRUCTION_ACCESS_ENABLE),

    /* R6: D2 SRAM1/2 256 KB (0x30000000..0x3003FFFF) - WBWA XN=1 */
    STM32H7_MPU_SRAM_WBWA(MPU_REGION_NUMBER6, UINT32_C(0x30000000),
                          MPU_REGION_SIZE_256KB, 0x00u,
                          MPU_INSTRUCTION_ACCESS_DISABLE),

    /* R14: D2 SRAM3 32 KB (0x30040000..0x30047FFF, 1:1 with D2_SRAM3 window) */
    STM32H7_MPU_SRAM_WBWA(MPU_REGION_NUMBER14, UINT32_C(0x30040000),
                          MPU_REGION_SIZE_32KB, 0x00u,
                          MPU_INSTRUCTION_ACCESS_DISABLE),

    /* R7: D3 SRAM4 64 KB (0x38000000..0x3800FFFF) - WBWA XN=1 */
    STM32H7_MPU_SRAM_WBWA(MPU_REGION_NUMBER7, UINT32_C(0x38000000),
                          MPU_REGION_SIZE_64KB, 0x00u,
                          MPU_INSTRUCTION_ACCESS_DISABLE)
  };

  if (out_count != NULL)
    {
      *out_count = sizeof(k_h743_regions) / sizeof(k_h743_regions[0]);
    }

  return k_h743_regions;
}

uint32_t stm32h7_variant_active_vos(void)
{
  uint32_t vos = HAL_PWREx_GetVoltageRange();

  if (vos == PWR_REGULATOR_VOLTAGE_SCALE1 &&
      stm32h743_overdrive_is_enabled())
    {
      return PWR_REGULATOR_VOLTAGE_SCALE0;
    }

  return vos;
}

uint32_t stm32h7_variant_max_sdclk_hz(uint32_t vos_scale)
{
  /* DS12110 Table 71 (2.7-3.6 V, CL = 30 pF) */
  switch (vos_scale)
    {
      case PWR_REGULATOR_VOLTAGE_SCALE0: return UINT32_C(100000000);
      case PWR_REGULATOR_VOLTAGE_SCALE1: return UINT32_C(100000000);
      case PWR_REGULATOR_VOLTAGE_SCALE2: return UINT32_C(75000000);
      case PWR_REGULATOR_VOLTAGE_SCALE3: return UINT32_C(50000000);
      default:                           return 0u;
    }
}
