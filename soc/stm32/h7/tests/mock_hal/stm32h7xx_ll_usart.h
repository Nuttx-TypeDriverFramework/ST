#ifndef __H7_MOCK_STM32H7XX_LL_USART_H
#define __H7_MOCK_STM32H7XX_LL_USART_H

#include <stm32h7_cmsis.h>

#define LL_USART_DMA_REG_DATA_RECEIVE  0u
#define LL_USART_DMA_REG_DATA_TRANSMIT 1u

#define LL_USART_PRESCALER_DIV1        0u
#define LL_USART_PRESCALER_DIV2        1u
#define LL_USART_PRESCALER_DIV4        2u
#define LL_USART_PRESCALER_DIV6        3u
#define LL_USART_PRESCALER_DIV8        4u
#define LL_USART_PRESCALER_DIV10       5u
#define LL_USART_PRESCALER_DIV12       6u
#define LL_USART_PRESCALER_DIV16       7u
#define LL_USART_PRESCALER_DIV32       8u
#define LL_USART_PRESCALER_DIV64       9u
#define LL_USART_PRESCALER_DIV128      10u
#define LL_USART_PRESCALER_DIV256      11u

#define LL_USART_DATAWIDTH_8B          0u
#define LL_USART_PARITY_NONE           0u
#define LL_USART_STOPBITS_1            0u
#define LL_USART_OVERSAMPLING_16       0u
#define LL_USART_DIRECTION_TX          UINT32_C(0x00000008)

#ifndef H7_MOCK_CUSTOM_LL_USART
static inline uint32_t LL_USART_IsActiveFlag_TEACK(const USART_TypeDef *u) { (void)u; return 1u; }
static inline uint32_t LL_USART_IsActiveFlag_REACK(const USART_TypeDef *u) { (void)u; return 1u; }
static inline uint32_t LL_USART_IsActiveFlag_RXNE_RXFNE(const USART_TypeDef *u) { (void)u; return 0u; }
static inline uint32_t LL_USART_IsActiveFlag_TXE_TXFNF(const USART_TypeDef *u) { (void)u; return 1u; }
static inline uint32_t LL_USART_IsActiveFlag_BUSY(const USART_TypeDef *u) { (void)u; return 0u; }
static inline uint32_t LL_USART_IsActiveFlag_IDLE(const USART_TypeDef *u) { (void)u; return 0u; }
static inline uint32_t LL_USART_IsActiveFlag_TC(const USART_TypeDef *u) { (void)u; return 1u; }
static inline void LL_USART_ClearFlag_IDLE(USART_TypeDef *u) { (void)u; }
static inline void LL_USART_ClearFlag_TC(USART_TypeDef *u) { (void)u; }
static inline uint8_t LL_USART_ReceiveData8(USART_TypeDef *u) { return (uint8_t)u->RDR; }
static inline void LL_USART_TransmitData8(USART_TypeDef *u, uint8_t b) { u->TDR = b; }
static inline void LL_USART_EnableDMAReq_RX(USART_TypeDef *u) { u->CR3 |= 1u; }
static inline void LL_USART_DisableDMAReq_RX(USART_TypeDef *u) { u->CR3 &= ~1u; }
static inline void LL_USART_EnableDMAReq_TX(USART_TypeDef *u) { u->CR3 |= 2u; }
static inline void LL_USART_DisableDMAReq_TX(USART_TypeDef *u) { u->CR3 &= ~2u; }

static inline uintptr_t LL_USART_DMA_GetRegAddr(const USART_TypeDef *u, uint32_t dir)
{
  return (dir == LL_USART_DMA_REG_DATA_RECEIVE) ? (uintptr_t)&u->RDR
                                                : (uintptr_t)&u->TDR;
}
#endif /* H7_MOCK_CUSTOM_LL_USART */

#endif /* __H7_MOCK_STM32H7XX_LL_USART_H */
