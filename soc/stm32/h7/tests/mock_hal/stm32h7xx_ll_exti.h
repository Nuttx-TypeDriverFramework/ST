#ifndef __H7_MOCK_STM32H7XX_LL_EXTI_H
#define __H7_MOCK_STM32H7XX_LL_EXTI_H

#include <stdint.h>

#define LL_EXTI_LINE_0   (UINT32_C(1) << 0)
#define LL_EXTI_LINE_1   (UINT32_C(1) << 1)
#define LL_EXTI_LINE_2   (UINT32_C(1) << 2)
#define LL_EXTI_LINE_3   (UINT32_C(1) << 3)
#define LL_EXTI_LINE_4   (UINT32_C(1) << 4)
#define LL_EXTI_LINE_5   (UINT32_C(1) << 5)
#define LL_EXTI_LINE_6   (UINT32_C(1) << 6)
#define LL_EXTI_LINE_7   (UINT32_C(1) << 7)
#define LL_EXTI_LINE_8   (UINT32_C(1) << 8)
#define LL_EXTI_LINE_9   (UINT32_C(1) << 9)
#define LL_EXTI_LINE_10  (UINT32_C(1) << 10)
#define LL_EXTI_LINE_11  (UINT32_C(1) << 11)
#define LL_EXTI_LINE_12  (UINT32_C(1) << 12)
#define LL_EXTI_LINE_13  (UINT32_C(1) << 13)
#define LL_EXTI_LINE_14  (UINT32_C(1) << 14)
#define LL_EXTI_LINE_15  (UINT32_C(1) << 15)

#ifndef H7_MOCK_CUSTOM_LL_EXTI
void     LL_EXTI_EnableIT_0_31(uint32_t mask);
void     LL_EXTI_DisableIT_0_31(uint32_t mask);
uint32_t LL_EXTI_IsEnabledIT_0_31(uint32_t mask);
void     LL_EXTI_EnableRisingTrig_0_31(uint32_t mask);
void     LL_EXTI_DisableRisingTrig_0_31(uint32_t mask);
void     LL_EXTI_EnableFallingTrig_0_31(uint32_t mask);
void     LL_EXTI_DisableFallingTrig_0_31(uint32_t mask);
uint32_t LL_EXTI_IsActiveFlag_0_31(uint32_t mask);
void     LL_EXTI_ClearFlag_0_31(uint32_t mask);
#endif

#endif /* __H7_MOCK_STM32H7XX_LL_EXTI_H */
