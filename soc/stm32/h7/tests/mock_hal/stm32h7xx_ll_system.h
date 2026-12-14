#ifndef __H7_MOCK_STM32H7XX_LL_SYSTEM_H
#define __H7_MOCK_STM32H7XX_LL_SYSTEM_H

#include <stdint.h>

#define LL_SYSCFG_EXTI_PORTA   0u
#define LL_SYSCFG_EXTI_PORTB   1u
#define LL_SYSCFG_EXTI_PORTC   2u
#define LL_SYSCFG_EXTI_PORTD   3u
#define LL_SYSCFG_EXTI_PORTE   4u
#define LL_SYSCFG_EXTI_PORTF   5u
#define LL_SYSCFG_EXTI_PORTG   6u
#define LL_SYSCFG_EXTI_PORTH   7u
#define LL_SYSCFG_EXTI_PORTI   8u
#define LL_SYSCFG_EXTI_PORTJ   9u
#define LL_SYSCFG_EXTI_PORTK   10u

#define LL_SYSCFG_EXTI_LINE0   0u
#define LL_SYSCFG_EXTI_LINE1   1u
#define LL_SYSCFG_EXTI_LINE2   2u
#define LL_SYSCFG_EXTI_LINE3   3u
#define LL_SYSCFG_EXTI_LINE4   4u
#define LL_SYSCFG_EXTI_LINE5   5u
#define LL_SYSCFG_EXTI_LINE6   6u
#define LL_SYSCFG_EXTI_LINE7   7u
#define LL_SYSCFG_EXTI_LINE8   8u
#define LL_SYSCFG_EXTI_LINE9   9u
#define LL_SYSCFG_EXTI_LINE10  10u
#define LL_SYSCFG_EXTI_LINE11  11u
#define LL_SYSCFG_EXTI_LINE12  12u
#define LL_SYSCFG_EXTI_LINE13  13u
#define LL_SYSCFG_EXTI_LINE14  14u
#define LL_SYSCFG_EXTI_LINE15  15u

#ifndef H7_MOCK_CUSTOM_LL_SYSTEM
uint32_t LL_SYSCFG_IsActiveFlag_CMPCR(void);
void     LL_SYSCFG_EnableFastModePlus(uint32_t mask);
void     LL_SYSCFG_DisableFastModePlus(uint32_t mask);
void     LL_SYSCFG_SetEXTISource(uint32_t port, uint32_t line);
#endif

#ifndef LL_SYSCFG_GetEXTISource
static inline uint32_t LL_SYSCFG_GetEXTISource(uint32_t line)
{
  (void)line;
  return 0u;
}
#endif

#endif /* __H7_MOCK_STM32H7XX_LL_SYSTEM_H */
