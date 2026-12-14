#ifndef __H7_MOCK_STM32H7XX_LL_LPUART_H
#define __H7_MOCK_STM32H7XX_LL_LPUART_H

#include <stm32h7_cmsis.h>

#define LL_LPUART_PRESCALER_DIV1    0u
#define LL_LPUART_PRESCALER_DIV2    1u
#define LL_LPUART_PRESCALER_DIV4    2u
#define LL_LPUART_PRESCALER_DIV6    3u
#define LL_LPUART_PRESCALER_DIV8    4u
#define LL_LPUART_PRESCALER_DIV10   5u
#define LL_LPUART_PRESCALER_DIV12   6u
#define LL_LPUART_PRESCALER_DIV16   7u
#define LL_LPUART_PRESCALER_DIV32   8u
#define LL_LPUART_PRESCALER_DIV64   9u
#define LL_LPUART_PRESCALER_DIV128  10u
#define LL_LPUART_PRESCALER_DIV256  11u

#define LL_LPUART_DATAWIDTH_8B      0u
#define LL_LPUART_PARITY_NONE       0u
#define LL_LPUART_STOPBITS_1        0u
#define LL_LPUART_DIRECTION_TX      UINT32_C(0x00000008)

#ifndef H7_MOCK_CUSTOM_LL_LPUART
static inline void LL_LPUART_ConfigCharacter(USART_TypeDef *u, uint32_t w,
                                             uint32_t p, uint32_t s)
{
  (void)u; (void)w; (void)p; (void)s;
}
static inline void LL_LPUART_SetPrescaler(USART_TypeDef *u, uint32_t presc)
{
  (void)u; (void)presc;
}
static inline void LL_LPUART_SetBaudRate(USART_TypeDef *u, uint32_t clk,
                                         uint32_t presc, uint32_t baud)
{
  (void)u; (void)clk; (void)presc; (void)baud;
}
static inline void LL_LPUART_SetTransferDirection(USART_TypeDef *u, uint32_t d)
{
  u->CR1 = (u->CR1 & ~LL_LPUART_DIRECTION_TX) | d;
}
static inline void LL_LPUART_Enable(USART_TypeDef *u)  { u->CR1 |= 1u; }
static inline void LL_LPUART_Disable(USART_TypeDef *u) { u->CR1 &= ~1u; }
#endif

#endif /* __H7_MOCK_STM32H7XX_LL_LPUART_H */
