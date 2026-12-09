#ifndef __H7_MOCK_STM32H7XX_LL_DAC_H
#define __H7_MOCK_STM32H7XX_LL_DAC_H

#include <stm32h7_cmsis.h>

#define LL_DAC_CHANNEL_1                           UINT32_C(0x00000001)
#define LL_DAC_CHANNEL_2                           UINT32_C(0x00010000)
#define LL_DAC_DMA_REG_DATA_12BITS_RIGHT_ALIGNED   0u

void      LL_DAC_EnableDMAReq(DAC_TypeDef *dacx, uint32_t channel);
void      LL_DAC_DisableDMAReq(DAC_TypeDef *dacx, uint32_t channel);
uintptr_t LL_DAC_DMA_GetRegAddr(const DAC_TypeDef *dacx, uint32_t channel, uint32_t reg);

#endif /* __H7_MOCK_STM32H7XX_LL_DAC_H */
