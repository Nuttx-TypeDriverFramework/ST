/* STM32H743 silicon ID, MPU memory map & FMC SDCLK limit hooks (via ST HAL) */
#include <nuttx/config.h>
#include <arch/chip/chip.h>
#include <arch/chip/irq.h>
#include <arch/chip/stm32h7_variant.h>

#include <stddef.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>

#ifndef STM32H743xx
#  error "stm32h743_soc.c requires STM32H743xx"
#endif

/* RM0433 §60.5.8: STM32H742/743/753/750 DBGMCU_IDC DEV_ID = 0x450 */
#define H743_SILICON_DEV_ID 0x0450u

_Static_assert(STM32H7_DCACHE_LINE_BYTES == __SCB_DCACHE_LINE_SIZE,
               "STM32H743 cache line must match CMSIS");
_Static_assert(NVIC_SYSH_PRIORITY_STEP == (1 << (8 - __NVIC_PRIO_BITS)),
               "STM32H743 NVIC priority step must match __NVIC_PRIO_BITS");

os_result stm32h7_variant_silicon_identify(uint32_t *out_dev_id,
                                           uint16_t *out_rev_id)
{
  return stm32h7_silicon_identify_expected(H743_SILICON_DEV_ID,
                                           out_dev_id,
                                           out_rev_id);
}

/* RM0433 / DS12110 STM32H743 on-chip Flash & AXI/D2/D3 SRAM MPU regions */
void stm32h7_variant_mpu_config(void)
{
  static const stm32h7_mpu_region_desc k_h743_regions[] =
  {
    /* R2: Internal Flash 2 MB (0x08000000..0x081FFFFF) - Normal WT, S=0 */
    { MPU_REGION_NUMBER2,  0x08000000u, MPU_REGION_SIZE_2MB,   0x00u,
      MPU_REGION_FULL_ACCESS, MPU_INSTRUCTION_ACCESS_ENABLE,
      MPU_TEX_LEVEL0, MPU_ACCESS_CACHEABLE,     MPU_ACCESS_NOT_BUFFERABLE,
      MPU_ACCESS_NOT_SHAREABLE },

    /* R5: AXI SRAM 512 KB (0x24000000..0x2407FFFF) - WBWA RWX */
    { MPU_REGION_NUMBER5,  0x24000000u, MPU_REGION_SIZE_512KB, 0x00u,
      MPU_REGION_FULL_ACCESS, MPU_INSTRUCTION_ACCESS_ENABLE,
      MPU_TEX_LEVEL1, MPU_ACCESS_CACHEABLE,     MPU_ACCESS_BUFFERABLE,
      MPU_ACCESS_NOT_SHAREABLE },

    /* R6: D2 SRAM1/2 256 KB (0x30000000..0x3003FFFF) - Normal WBWA, S=0, XN=1 */
    { MPU_REGION_NUMBER6,  0x30000000u, MPU_REGION_SIZE_256KB, 0x00u,
      MPU_REGION_FULL_ACCESS, MPU_INSTRUCTION_ACCESS_DISABLE,
      MPU_TEX_LEVEL1, MPU_ACCESS_CACHEABLE,     MPU_ACCESS_BUFFERABLE,
      MPU_ACCESS_NOT_SHAREABLE },

    /* R14: D2 SRAM3 32 KB (0x30040000..0x30047FFF, 1:1 with D2_SRAM3 window) */
    { MPU_REGION_NUMBER14, 0x30040000u, MPU_REGION_SIZE_32KB,  0x00u,
      MPU_REGION_FULL_ACCESS, MPU_INSTRUCTION_ACCESS_DISABLE,
      MPU_TEX_LEVEL1, MPU_ACCESS_CACHEABLE,     MPU_ACCESS_BUFFERABLE,
      MPU_ACCESS_NOT_SHAREABLE },

    /* R7: D3 SRAM4 64 KB (0x38000000..0x3800FFFF) - Normal WBWA, S=0, XN=1 */
    { MPU_REGION_NUMBER7,  0x38000000u, MPU_REGION_SIZE_64KB,  0x00u,
      MPU_REGION_FULL_ACCESS, MPU_INSTRUCTION_ACCESS_DISABLE,
      MPU_TEX_LEVEL1, MPU_ACCESS_CACHEABLE,     MPU_ACCESS_BUFFERABLE,
      MPU_ACCESS_NOT_SHAREABLE }
  };

  stm32h7_mpu_apply_regions(
      k_h743_regions,
      sizeof(k_h743_regions) / sizeof(k_h743_regions[0]));
}

uint32_t stm32h7_variant_max_sdclk_hz(void)
{
  return UINT32_C(100000000); /* 100 MHz DS12110 Table 71 VOS0 */
}
