/* STM32H723 MPU memory map & FMC SDCLK limit hooks (RM0468 / DS13313) */
#include <nuttx/config.h>
#include <arch/chip/stm32h7_variant.h>

#include <stddef.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>

#ifndef STM32H723xx
#  error "stm32h723_soc.c requires STM32H723xx"
#endif

_Static_assert(STM32H7_MPU_FLASH_SIZE_CODE(CONFIG_FLASH_SIZE) != UINT32_C(0xFF),
               "CONFIG_FLASH_SIZE must be a supported power-of-two STM32H7 Flash size");

const stm32h7_mpu_region_desc *stm32h7_variant_mpu_regions(size_t *out_count)
{
  static const stm32h7_mpu_region_desc k_h723_regions[] =
  {
    /* R2: Internal Flash (512 KB H723xE / 1 MB H723xG) - Normal WT, S=0 */
    STM32H7_MPU_FLASH(CONFIG_FLASH_SIZE),

    /* R5: AXI SRAM 320 KB (0x24000000..0x2404FFFF via SRD=0xE0) - WBWA RWX */
    STM32H7_MPU_SRAM_WBWA(MPU_REGION_NUMBER5, UINT32_C(0x24000000),
                          MPU_REGION_SIZE_512KB, 0xE0u,
                          MPU_INSTRUCTION_ACCESS_ENABLE),

    /* R6: D2 SRAM1/2 32 KB (0x30000000..0x30007FFF) - WBWA XN=1 */
    STM32H7_MPU_SRAM_WBWA(MPU_REGION_NUMBER6, UINT32_C(0x30000000),
                          MPU_REGION_SIZE_32KB, 0x00u,
                          MPU_INSTRUCTION_ACCESS_DISABLE),

    /* R7: D3 SRAM4 16 KB (0x38000000..0x38003FFF) - WBWA XN=1 */
    STM32H7_MPU_SRAM_WBWA(MPU_REGION_NUMBER7, UINT32_C(0x38000000),
                          MPU_REGION_SIZE_16KB, 0x00u,
                          MPU_INSTRUCTION_ACCESS_DISABLE)
  };

  if (out_count != NULL)
    {
      *out_count = sizeof(k_h723_regions) / sizeof(k_h723_regions[0]);
    }

  return k_h723_regions;
}

uint32_t stm32h7_variant_active_vos(void)
{
  return HAL_PWREx_GetVoltageRange();
}

uint32_t stm32h7_variant_max_sdclk_hz(uint32_t vos_scale)
{
  switch (vos_scale)
    {
      case PWR_REGULATOR_VOLTAGE_SCALE0: return UINT32_C(137500000); /* 275 / 2 MHz */
      case PWR_REGULATOR_VOLTAGE_SCALE1: return UINT32_C(100000000); /* 200 / 2 MHz */
      case PWR_REGULATOR_VOLTAGE_SCALE2: return UINT32_C(75000000);  /* 150 / 2 MHz */
      case PWR_REGULATOR_VOLTAGE_SCALE3: return UINT32_C(42500000);  /*  85 / 2 MHz */
      default:                           return 0u;
    }
}
