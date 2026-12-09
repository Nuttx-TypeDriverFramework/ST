#ifndef __H7_MOCK_STM32H7XX_LL_BDMA_H
#define __H7_MOCK_STM32H7XX_LL_BDMA_H

#include <stm32h7_cmsis.h>

#define LL_BDMA_PDATAALIGN_BYTE           0u
#define LL_BDMA_PDATAALIGN_HALFWORD       1u
#define LL_BDMA_PDATAALIGN_WORD           2u
#define LL_BDMA_MDATAALIGN_BYTE           0u
#define LL_BDMA_MDATAALIGN_HALFWORD       1u
#define LL_BDMA_MDATAALIGN_WORD           2u
#define LL_BDMA_DIRECTION_PERIPH_TO_MEMORY 0u
#define LL_BDMA_DIRECTION_MEMORY_TO_PERIPH 1u
#define LL_BDMA_MODE_NORMAL               0u
#define LL_BDMA_MODE_CIRCULAR             1u
#define LL_BDMA_MEMORY_NOINCREMENT        0u
#define LL_BDMA_MEMORY_INCREMENT          1u

static inline uint32_t LL_BDMA_IsEnabledChannel(const BDMA_TypeDef *bdma, uint32_t ch)
{
  return (bdma->channels[ch].CCR & 1u) != 0u ? 1u : 0u;
}

static inline void LL_BDMA_EnableChannel(BDMA_TypeDef *bdma, uint32_t ch)
{
  bdma->channels[ch].CCR |= 1u;
}

static inline void LL_BDMA_DisableChannel(BDMA_TypeDef *bdma, uint32_t ch)
{
  bdma->channels[ch].CCR &= ~1u;
}

static inline uint32_t LL_BDMA_GetDataLength(const BDMA_TypeDef *bdma, uint32_t ch)
{
  return bdma->channels[ch].CNDTR;
}

static inline void LL_BDMA_SetDataLength(BDMA_TypeDef *bdma, uint32_t ch, uint32_t len)
{
  bdma->channels[ch].CNDTR = len;
}

static inline void LL_BDMA_SetDataTransferDirection(BDMA_TypeDef *bdma, uint32_t ch, uint32_t dir)
{
  (void)bdma; (void)ch; (void)dir;
}

static inline void LL_BDMA_SetMode(BDMA_TypeDef *bdma, uint32_t ch, uint32_t mode)
{
  (void)bdma; (void)ch; (void)mode;
}

static inline void LL_BDMA_SetPeriphSize(BDMA_TypeDef *bdma, uint32_t ch, uint32_t sz)
{
  (void)bdma; (void)ch; (void)sz;
}

static inline void LL_BDMA_SetMemorySize(BDMA_TypeDef *bdma, uint32_t ch, uint32_t sz)
{
  (void)bdma; (void)ch; (void)sz;
}

static inline void LL_BDMA_SetMemoryIncMode(BDMA_TypeDef *bdma, uint32_t ch, uint32_t inc)
{
  (void)bdma; (void)ch; (void)inc;
}

static inline void LL_BDMA_ConfigAddresses(BDMA_TypeDef *bdma, uint32_t ch,
                                           uint32_t src, uint32_t dst, uint32_t dir)
{
  (void)dir;
  bdma->channels[ch].CPAR  = src;
  bdma->channels[ch].CM0AR = dst;
}

#endif /* __H7_MOCK_STM32H7XX_LL_BDMA_H */
