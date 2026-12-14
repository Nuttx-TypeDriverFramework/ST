#ifndef __H7_MOCK_STM32H7XX_LL_DMA2D_H
#define __H7_MOCK_STM32H7XX_LL_DMA2D_H

#include <stm32h7_cmsis.h>

#ifndef H7_MOCK_CUSTOM_LL_DMA2D
#  define LL_DMA2D_LINE_OFFSET_BYTES              UINT32_C(1)
#  define LL_DMA2D_MODE_M2M_BLEND_FIXED_COLOR_FG  UINT32_C(5)

static inline uint32_t LL_DMA2D_GetLineOffsetMode(const DMA2D_TypeDef *inst)
{
  return inst->LOM;
}

static inline uint32_t LL_DMA2D_GetMode(const DMA2D_TypeDef *inst)
{
  return inst->MODE;
}

static inline uint32_t LL_DMA2D_GetLineOffset(const DMA2D_TypeDef *inst)
{
  return inst->OOR;
}
#endif /* !H7_MOCK_CUSTOM_LL_DMA2D */

#endif /* __H7_MOCK_STM32H7XX_LL_DMA2D_H */
