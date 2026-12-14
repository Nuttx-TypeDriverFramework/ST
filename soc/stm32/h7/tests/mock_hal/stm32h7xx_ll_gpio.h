#ifndef __H7_MOCK_STM32H7XX_LL_GPIO_H
#define __H7_MOCK_STM32H7XX_LL_GPIO_H

#include <stm32h7_cmsis.h>

#define LL_GPIO_OUTPUT_PUSHPULL  0u
#define LL_GPIO_OUTPUT_OPENDRAIN 1u

#ifndef H7_MOCK_CUSTOM_LL_GPIO
static inline void LL_GPIO_SetPinOutputType(GPIO_TypeDef *port,
                                            uint32_t pin_mask,
                                            uint32_t output_type)
{
  (void)port; (void)pin_mask; (void)output_type;
}
#endif

#endif /* __H7_MOCK_STM32H7XX_LL_GPIO_H */
