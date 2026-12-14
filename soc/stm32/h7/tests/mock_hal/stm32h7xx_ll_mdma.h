#ifndef __H7_MOCK_STM32H7XX_LL_MDMA_H
#define __H7_MOCK_STM32H7XX_LL_MDMA_H

#include <stm32h7_cmsis.h>

#ifndef LL_MDMA_IsEnabledChannel
static inline uint32_t LL_MDMA_IsEnabledChannel(const MDMA_TypeDef *mdma,
                                                uint32_t ch)
{
  (void)mdma;
  return (g_mock_mdma_ch[ch].CCR & MDMA_CCR_EN) != 0u ? 1u : 0u;
}
#endif

static inline void LL_MDMA_DisableChannel(const MDMA_TypeDef *mdma, uint32_t ch)
{
  (void)mdma;
  g_mock_mdma_ch[ch].CCR &= ~MDMA_CCR_EN;
}

static inline void LL_MDMA_DisableIT_TE(const MDMA_TypeDef *mdma, uint32_t ch)
{
  (void)mdma;
  g_mock_mdma_ch[ch].CCR &= ~MDMA_IT_TE;
}

static inline void LL_MDMA_DisableIT_CTC(const MDMA_TypeDef *mdma, uint32_t ch)
{
  (void)mdma;
  g_mock_mdma_ch[ch].CCR &= ~MDMA_IT_CTC;
}

static inline void LL_MDMA_DisableIT_BRT(const MDMA_TypeDef *mdma, uint32_t ch)
{
  (void)mdma;
  g_mock_mdma_ch[ch].CCR &= ~MDMA_IT_BRT;
}

static inline void LL_MDMA_DisableIT_BT(const MDMA_TypeDef *mdma, uint32_t ch)
{
  (void)mdma;
  g_mock_mdma_ch[ch].CCR &= ~MDMA_IT_BT;
}

static inline void LL_MDMA_DisableIT_TC(const MDMA_TypeDef *mdma, uint32_t ch)
{
  (void)mdma;
  g_mock_mdma_ch[ch].CCR &= ~MDMA_IT_BFTC;
}

static inline void LL_MDMA_ClearFlag_TE(const MDMA_TypeDef *mdma, uint32_t ch)
{
  (void)mdma;
  g_mock_mdma_ch[ch].CIFCR |= MDMA_FLAG_TE;
}

static inline void LL_MDMA_ClearFlag_CTC(const MDMA_TypeDef *mdma, uint32_t ch)
{
  (void)mdma;
  g_mock_mdma_ch[ch].CIFCR |= MDMA_FLAG_CTC;
}

static inline void LL_MDMA_ClearFlag_BRT(const MDMA_TypeDef *mdma, uint32_t ch)
{
  (void)mdma;
  g_mock_mdma_ch[ch].CIFCR |= MDMA_FLAG_BRT;
}

static inline void LL_MDMA_ClearFlag_BT(const MDMA_TypeDef *mdma, uint32_t ch)
{
  (void)mdma;
  g_mock_mdma_ch[ch].CIFCR |= MDMA_FLAG_BT;
}

static inline void LL_MDMA_ClearFlag_TC(const MDMA_TypeDef *mdma, uint32_t ch)
{
  (void)mdma;
  g_mock_mdma_ch[ch].CIFCR |= MDMA_FLAG_BFTC;
}

#endif /* __H7_MOCK_STM32H7XX_LL_MDMA_H */
