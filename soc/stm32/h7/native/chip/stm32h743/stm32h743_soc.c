/* STM32H743 silicon ID verification (via ST HAL) */
#include <nuttx/config.h>
#include <arch/chip/chip.h>
#include <arch/chip/irq.h>
#include <arch/chip/stm32h7_variant.h>

#include <stddef.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>

/* RM0433 §60.5.8: STM32H742/743/753/750 DBGMCU_IDC DEV_ID = 0x450 */
#define H743_SILICON_DEV_ID 0x0450u
#define H743_SOC_RES(c)     ((os_result){ (c), OS_DOMAIN_PLATFORM, 0u, 0u })

_Static_assert(STM32H7_DCACHE_LINE_BYTES == __SCB_DCACHE_LINE_SIZE,
               "STM32H743 cache line must match CMSIS");
_Static_assert(NVIC_SYSH_PRIORITY_STEP == (1 << (8 - __NVIC_PRIO_BITS)),
               "STM32H743 NVIC priority step must match __NVIC_PRIO_BITS");

os_result stm32h7_variant_silicon_identify(uint32_t *out_dev_id,
                                           uint16_t *out_rev_id)
{
  uint32_t dev;
  uint16_t rev;

  if (out_dev_id == NULL || out_rev_id == NULL)
    {
      return H743_SOC_RES(OS_INVALID_ARGUMENT);
    }

  dev = HAL_GetDEVID();
  rev = (uint16_t)HAL_GetREVID();
  if (dev != H743_SILICON_DEV_ID)
    {
      return H743_SOC_RES(OS_UNSUPPORTED);
    }

  *out_dev_id = dev;
  *out_rev_id = rev;
  return OS_RESULT_OK;
}
