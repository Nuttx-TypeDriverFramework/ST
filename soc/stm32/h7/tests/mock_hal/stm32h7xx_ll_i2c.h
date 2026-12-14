#ifndef __H7_MOCK_STM32H7XX_LL_I2C_H
#define __H7_MOCK_STM32H7XX_LL_I2C_H

#include <arch/chip/stm32h7_i2c.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LL_I2C_DMA_REG_DATA_RECEIVE   0u
#define LL_I2C_DMA_REG_DATA_TRANSMIT  1u

#define LL_I2C_ADDRSLAVE_7BIT         UINT32_C(0x00000000)
#define LL_I2C_MODE_SOFTEND           UINT32_C(0x00000000)
#define LL_I2C_MODE_RELOAD            UINT32_C(0x01000000)
#define LL_I2C_MODE_AUTOEND           UINT32_C(0x02000000)

#define LL_I2C_GENERATE_NOSTARTSTOP   UINT32_C(0x00000000)
#define LL_I2C_GENERATE_START_WRITE   UINT32_C(0x00002000)
#define LL_I2C_GENERATE_START_READ    UINT32_C(0x00002400)

#define H7_MOCK_I2C_CR1_PE            UINT32_C(0x00000001)
#define H7_MOCK_I2C_CR1_TXIE          UINT32_C(0x00000002)
#define H7_MOCK_I2C_CR1_RXIE          UINT32_C(0x00000004)
#define H7_MOCK_I2C_CR1_NACKIE        UINT32_C(0x00000010)
#define H7_MOCK_I2C_CR1_STOPIE        UINT32_C(0x00000020)
#define H7_MOCK_I2C_CR1_TCIE          UINT32_C(0x00000040)
#define H7_MOCK_I2C_CR1_ERRIE         UINT32_C(0x00000080)
#define H7_MOCK_I2C_CR1_TXDMAEN       UINT32_C(0x00004000)
#define H7_MOCK_I2C_CR1_RXDMAEN       UINT32_C(0x00008000)

#ifndef H7_MOCK_CUSTOM_LL_I2C
static inline void LL_I2C_Enable(I2C_TypeDef *i2cx)
{
  i2cx->CR1 |= H7_MOCK_I2C_CR1_PE;
}

static inline void LL_I2C_Disable(I2C_TypeDef *i2cx)
{
  i2cx->CR1 &= ~H7_MOCK_I2C_CR1_PE;
}

static inline uint32_t LL_I2C_IsEnabled(const I2C_TypeDef *i2cx)
{
  return (i2cx->CR1 & H7_MOCK_I2C_CR1_PE) != 0u ? 1u : 0u;
}

static inline void LL_I2C_EnableIT_TX(I2C_TypeDef *i2cx)   { i2cx->CR1 |= H7_MOCK_I2C_CR1_TXIE; }
static inline void LL_I2C_DisableIT_TX(I2C_TypeDef *i2cx)  { i2cx->CR1 &= ~H7_MOCK_I2C_CR1_TXIE; }
static inline void LL_I2C_EnableIT_RX(I2C_TypeDef *i2cx)   { i2cx->CR1 |= H7_MOCK_I2C_CR1_RXIE; }
static inline void LL_I2C_DisableIT_RX(I2C_TypeDef *i2cx)  { i2cx->CR1 &= ~H7_MOCK_I2C_CR1_RXIE; }
static inline void LL_I2C_EnableIT_NACK(I2C_TypeDef *i2cx) { i2cx->CR1 |= H7_MOCK_I2C_CR1_NACKIE; }
static inline void LL_I2C_DisableIT_NACK(I2C_TypeDef *i2cx){ i2cx->CR1 &= ~H7_MOCK_I2C_CR1_NACKIE; }
static inline void LL_I2C_EnableIT_STOP(I2C_TypeDef *i2cx) { i2cx->CR1 |= H7_MOCK_I2C_CR1_STOPIE; }
static inline void LL_I2C_DisableIT_STOP(I2C_TypeDef *i2cx){ i2cx->CR1 &= ~H7_MOCK_I2C_CR1_STOPIE; }
static inline void LL_I2C_EnableIT_TC(I2C_TypeDef *i2cx)   { i2cx->CR1 |= H7_MOCK_I2C_CR1_TCIE; }
static inline void LL_I2C_DisableIT_TC(I2C_TypeDef *i2cx)  { i2cx->CR1 &= ~H7_MOCK_I2C_CR1_TCIE; }
static inline void LL_I2C_EnableIT_ERR(I2C_TypeDef *i2cx)  { i2cx->CR1 |= H7_MOCK_I2C_CR1_ERRIE; }
static inline void LL_I2C_DisableIT_ERR(I2C_TypeDef *i2cx) { i2cx->CR1 &= ~H7_MOCK_I2C_CR1_ERRIE; }

static inline void LL_I2C_EnableDMAReq_TX(I2C_TypeDef *i2cx)  { i2cx->CR1 |= H7_MOCK_I2C_CR1_TXDMAEN; }
static inline void LL_I2C_DisableDMAReq_TX(I2C_TypeDef *i2cx) { i2cx->CR1 &= ~H7_MOCK_I2C_CR1_TXDMAEN; }
static inline void LL_I2C_EnableDMAReq_RX(I2C_TypeDef *i2cx)  { i2cx->CR1 |= H7_MOCK_I2C_CR1_RXDMAEN; }
static inline void LL_I2C_DisableDMAReq_RX(I2C_TypeDef *i2cx) { i2cx->CR1 &= ~H7_MOCK_I2C_CR1_RXDMAEN; }

static inline uint32_t LL_I2C_IsActiveFlag_TXE(const I2C_TypeDef *i2cx)  { return (i2cx->ISR & I2C_ISR_TXE) != 0u; }
static inline uint32_t LL_I2C_IsActiveFlag_TXIS(const I2C_TypeDef *i2cx) { return (i2cx->ISR & I2C_ISR_TXIS) != 0u; }
static inline uint32_t LL_I2C_IsActiveFlag_RXNE(const I2C_TypeDef *i2cx) { return (i2cx->ISR & I2C_ISR_RXNE) != 0u; }
static inline uint32_t LL_I2C_IsActiveFlag_STOP(const I2C_TypeDef *i2cx) { return (i2cx->ISR & I2C_ISR_STOPF) != 0u; }
static inline uint32_t LL_I2C_IsActiveFlag_TC(const I2C_TypeDef *i2cx)   { return (i2cx->ISR & I2C_ISR_TC) != 0u; }
static inline uint32_t LL_I2C_IsActiveFlag_TCR(const I2C_TypeDef *i2cx)  { return (i2cx->ISR & I2C_ISR_TCR) != 0u; }
static inline uint32_t LL_I2C_IsActiveFlag_BUSY(const I2C_TypeDef *i2cx) { return (i2cx->ISR & I2C_ISR_BUSY) != 0u; }

static inline void LL_I2C_ClearFlag_TXE(I2C_TypeDef *i2cx)  { i2cx->ISR |= I2C_ISR_TXE; }
static inline void LL_I2C_ClearFlag_NACK(I2C_TypeDef *i2cx) { i2cx->ISR &= ~I2C_ISR_NACKF; i2cx->ICR |= I2C_ISR_NACKF; }
static inline void LL_I2C_ClearFlag_STOP(I2C_TypeDef *i2cx) { i2cx->ISR &= ~I2C_ISR_STOPF; i2cx->ICR |= I2C_ISR_STOPF; }
static inline void LL_I2C_ClearFlag_BERR(I2C_TypeDef *i2cx) { i2cx->ISR &= ~I2C_ISR_BERR;  i2cx->ICR |= I2C_ISR_BERR; }
static inline void LL_I2C_ClearFlag_ARLO(I2C_TypeDef *i2cx) { i2cx->ISR &= ~I2C_ISR_ARLO;  i2cx->ICR |= I2C_ISR_ARLO; }
static inline void LL_I2C_ClearFlag_OVR(I2C_TypeDef *i2cx)  { i2cx->ISR &= ~I2C_ISR_OVR;   i2cx->ICR |= I2C_ISR_OVR; }

static inline uint8_t LL_I2C_ReceiveData8(I2C_TypeDef *i2cx)
{
  return (uint8_t)(i2cx->RXDR & 0xFFu);
}

static inline void LL_I2C_TransmitData8(I2C_TypeDef *i2cx, uint8_t val)
{
  i2cx->TXDR = val;
}

static inline void LL_I2C_HandleTransfer(I2C_TypeDef *i2cx,
                                         uint32_t slave_addr,
                                         uint32_t slave_addr_size,
                                         uint32_t transfer_size,
                                         uint32_t end_mode,
                                         uint32_t request)
{
  i2cx->CR2 = (slave_addr & 0x3FFu) | slave_addr_size |
              ((transfer_size & 0xFFu) << 16) | end_mode | request;
}

static inline uintptr_t LL_I2C_DMA_GetRegAddr(const I2C_TypeDef *i2cx,
                                              uint32_t direction)
{
  return (direction == LL_I2C_DMA_REG_DATA_RECEIVE)
           ? (uintptr_t)&i2cx->RXDR
           : (uintptr_t)&i2cx->TXDR;
}
#endif /* H7_MOCK_CUSTOM_LL_I2C */

#ifdef __cplusplus
}
#endif

#endif /* __H7_MOCK_STM32H7XX_LL_I2C_H */
