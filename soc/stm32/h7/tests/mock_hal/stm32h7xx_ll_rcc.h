#ifndef __H7_MOCK_STM32H7XX_LL_RCC_H
#define __H7_MOCK_STM32H7XX_LL_RCC_H

#include <stdint.h>

uint32_t LL_RCC_PLL3_IsReady(void);
uint32_t LL_RCC_PLL3R_IsEnabled(void);
uint32_t LL_RCC_PLL3P_IsEnabled(void);
uint32_t LL_RCC_PLL3Q_IsEnabled(void);
uint32_t LL_RCC_PLL3_GetM(void);
uint32_t LL_RCC_PLL3_GetR(void);
void     LL_RCC_PLL3_Disable(void);
void     LL_RCC_PLL3_SetR(uint32_t r);
void     LL_RCC_PLL3R_Enable(void);
extern void LL_RCC_PLL3R_Disable(void);
void     LL_RCC_PLL3_Enable(void);

uint32_t LL_RCC_LSE_IsReady(void);
void     LL_RCC_LSE_Enable(void);
void     LL_RCC_LSE_Disable(void);
uint32_t LL_RCC_LSI_IsReady(void);
void     LL_RCC_LSI_Enable(void);
uint32_t LL_RCC_IsEnabledRTC(void);

#endif /* __H7_MOCK_STM32H7XX_LL_RCC_H */
