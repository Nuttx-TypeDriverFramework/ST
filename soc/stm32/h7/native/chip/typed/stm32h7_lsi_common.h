/* Shared STM32H7 LSI enable & readiness wait helper (thread-only).
 *
 * Used by DAC sample-and-hold and RTC clock setup so LSI activation is
 * IRQ-masked against concurrent RCC->CSR RMW and yields while polling LSIRDY.
 * LSI is never disabled because IWDG / RTC / DAC may share it.
 */
#ifndef __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_LSI_COMMON_H
#define __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_LSI_COMMON_H

#include <nuttx/irq.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdint.h>
#include <stm32h7_cmsis.h>

#ifdef __cplusplus
extern "C" {
#endif

static inline os_result stm32h7_lsi_enable_wait(uint32_t timeout_ms)
{
  os_deadline deadline;
  irqstate_t flags;

  if (__HAL_RCC_GET_FLAG(RCC_FLAG_LSIRDY) != 0u)
    {
      return OS_RESULT_OK;
    }

  flags = up_irq_save();
  __HAL_RCC_LSI_ENABLE();
  up_irq_restore(flags);

  deadline = (timeout_ms == 0u) ? OS_DEADLINE_IMMEDIATE
                                : OS_DEADLINE_MS(timeout_ms);
  while (__HAL_RCC_GET_FLAG(RCC_FLAG_LSIRDY) == 0u)
    {
      if (os_typed_deadline_expired(deadline))
        {
          return (os_result){ OS_UNAVAILABLE, OS_DOMAIN_PLATFORM, 0u, 0u };
        }
      os_typed_sleep_us(200u);
    }

  return OS_RESULT_OK;
}

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_LSI_COMMON_H */
