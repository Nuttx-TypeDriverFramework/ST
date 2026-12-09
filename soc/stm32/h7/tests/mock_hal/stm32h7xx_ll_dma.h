#ifndef __H7_MOCK_STM32H7XX_LL_DMA_H
#define __H7_MOCK_STM32H7XX_LL_DMA_H

#include <stm32h7_cmsis.h>

#define LL_DMA_PDATAALIGN_BYTE           0u
#define LL_DMA_PDATAALIGN_HALFWORD       1u
#define LL_DMA_PDATAALIGN_WORD           2u
#define LL_DMA_MDATAALIGN_BYTE           0u
#define LL_DMA_MDATAALIGN_HALFWORD       1u
#define LL_DMA_MDATAALIGN_WORD           2u
#define LL_DMA_DIRECTION_PERIPH_TO_MEMORY 0u
#define LL_DMA_DIRECTION_MEMORY_TO_PERIPH 1u
#define LL_DMA_MODE_NORMAL               0u
#define LL_DMA_MODE_CIRCULAR             1u
#define LL_DMA_MEMORY_NOINCREMENT        0u
#define LL_DMA_MEMORY_INCREMENT          1u

static inline uint32_t LL_DMA_IsEnabledStream(const DMA_TypeDef *dma, uint32_t s)
{
  return (dma->streams[s].CR & 1u) != 0u ? 1u : 0u;
}

static inline void LL_DMA_EnableStream(DMA_TypeDef *dma, uint32_t s)
{
  dma->streams[s].CR |= 1u;
}

static inline void LL_DMA_DisableStream(DMA_TypeDef *dma, uint32_t s)
{
  dma->streams[s].CR &= ~1u;
}

static inline uint32_t LL_DMA_GetDataLength(const DMA_TypeDef *dma, uint32_t s)
{
  return dma->streams[s].NDTR;
}

static inline void LL_DMA_SetDataLength(DMA_TypeDef *dma, uint32_t s, uint32_t len)
{
  dma->streams[s].NDTR = len;
}

static inline void LL_DMA_SetDataTransferDirection(DMA_TypeDef *dma, uint32_t s, uint32_t dir)
{
  (void)dma; (void)s; (void)dir;
}

static inline void LL_DMA_SetMode(DMA_TypeDef *dma, uint32_t s, uint32_t mode)
{
  (void)dma; (void)s; (void)mode;
}

static inline void LL_DMA_SetPeriphSize(DMA_TypeDef *dma, uint32_t s, uint32_t sz)
{
  (void)dma; (void)s; (void)sz;
}

static inline void LL_DMA_SetMemorySize(DMA_TypeDef *dma, uint32_t s, uint32_t sz)
{
  (void)dma; (void)s; (void)sz;
}

static inline void LL_DMA_SetMemoryIncMode(DMA_TypeDef *dma, uint32_t s, uint32_t inc)
{
  (void)dma; (void)s; (void)inc;
}

static inline void LL_DMA_ConfigAddresses(DMA_TypeDef *dma, uint32_t s,
                                          uint32_t src, uint32_t dst, uint32_t dir)
{
  (void)dir;
  dma->streams[s].PAR  = src;
  dma->streams[s].M0AR = dst;
}

#endif /* __H7_MOCK_STM32H7XX_LL_DMA_H */
