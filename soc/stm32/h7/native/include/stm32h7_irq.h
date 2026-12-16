#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_IRQ_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_IRQ_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/provider.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define STM32H7_IRQ_MIN_PRIORITY 8u
#define STM32H7_IRQ_MAX_PRIORITY 15u

#ifdef USE_HAL_DRIVER

struct stm32h7_irq_config
{
  IRQn_Type irqn;
  uint8_t priority;
};

OS_IRQ_PROVIDER_DECLARE(stm32h7_irq, struct stm32h7_irq_config);

void stm32h7_irq_detach(IRQn_Type irqn);
os_result stm32h7_irq_attach_internal(const struct stm32h7_irq_config *hw,
                                      os_irq_listener *listener);
os_result stm32h7_irq_enable_internal(const struct stm32h7_irq_config *hw);
os_result stm32h7_irq_disable_internal(const struct stm32h7_irq_config *hw);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_IRQ_H */
