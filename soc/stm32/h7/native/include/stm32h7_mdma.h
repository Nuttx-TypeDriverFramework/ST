#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_MDMA_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_MDMA_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/types.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#if defined(USE_HAL_DRIVER) && defined(HAL_MDMA_MODULE_ENABLED)

#define STM32H7_MDMA_CHANNELS UINT8_C(16)

/* Optional pre-IRQ hook invoked inside MDMA_IRQn for an active channel
 * immediately before HAL_MDMA_IRQHandler(hmdma).
 */
typedef void (*stm32h7_mdma_pre_irq_fn)(MDMA_HandleTypeDef *hmdma);

/* Resolve official CMSIS MDMA_Channel_TypeDef instance for channel 0..15. */
MDMA_Channel_TypeDef *stm32h7_mdma_channel_instance(uint8_t ch);

/* Claim MDMA channel 0..15 for hmdma with shared MDMA_IRQn NVIC priority.
 * Enables MDMA AHB3 clock and attaches/enables MDMA_IRQn on 0->1 transition.
 * Enforces strict shared-IRQ priority equality across all active claimants
 * (returns OS_CONFIG_CONFLICT if irq_prio mismatches the active MDMA priority).
 */
os_result stm32h7_mdma_claim(uint8_t ch,
                             MDMA_HandleTypeDef *hmdma,
                             stm32h7_mdma_pre_irq_fn pre_irq,
                             uint8_t irq_prio);

/* Release a previously claimed MDMA channel. On 1->0 transition, detaches
 * MDMA_IRQn, optionally pulse-resets MDMA via locked RCC helper (faulted
 * recovery), and gates off the MDMA AHB3 clock.
 */
void stm32h7_mdma_release(uint8_t ch, bool pulse_reset_if_last);

#endif /* USE_HAL_DRIVER && HAL_MDMA_MODULE_ENABLED */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_MDMA_H */
