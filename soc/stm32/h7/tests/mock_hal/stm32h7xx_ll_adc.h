#ifndef __H7_MOCK_STM32H7XX_LL_ADC_H
#define __H7_MOCK_STM32H7XX_LL_ADC_H

#include <stm32h7_cmsis.h>

#define LL_ADC_PATH_INTERNAL_NONE     0u
#define LL_ADC_DMA_REG_REGULAR_DATA   0u

static inline ADC_Common_TypeDef *__LL_ADC_COMMON_INSTANCE(const ADC_TypeDef *inst)
{
  return (inst == ADC3) ? &g_mock_adc3_common : &g_mock_adc12_common;
}

static inline uint32_t LL_ADC_GetCommonPathInternalCh(const ADC_Common_TypeDef *c)
{
  return c->CCR;
}

static inline void LL_ADC_SetCommonPathInternalCh(ADC_Common_TypeDef *c, uint32_t path)
{
  c->CCR = path;
}

static inline uint32_t LL_ADC_REG_IsConversionOngoing(const ADC_TypeDef *inst)
{
  return inst->conv_ongoing ? 1u : 0u;
}

static inline void LL_ADC_REG_StartConversion(ADC_TypeDef *inst)
{
  inst->conv_ongoing = true;
}

static inline void LL_ADC_REG_StopConversion(ADC_TypeDef *inst)
{
  inst->conv_ongoing = false;
  inst->stop_ongoing = false;
}

static inline uint32_t LL_ADC_REG_IsStopConversionOngoing(const ADC_TypeDef *inst)
{
  return inst->stop_ongoing ? 1u : 0u;
}

static inline uint32_t LL_ADC_IsEnabled(const ADC_TypeDef *inst)
{
  return inst->enabled ? 1u : 0u;
}

static inline void LL_ADC_Enable(ADC_TypeDef *inst)
{
  inst->enabled = true;
  inst->ISR |= ADC_ISR_ADRDY;
}

static inline void LL_ADC_Disable(ADC_TypeDef *inst)
{
  inst->enabled = false;
  inst->disable_ongoing = false;
}

static inline uint32_t LL_ADC_IsDisableOngoing(const ADC_TypeDef *inst)
{
  return inst->disable_ongoing ? 1u : 0u;
}

static inline uint32_t LL_ADC_IsActiveFlag_ADRDY(const ADC_TypeDef *inst)
{
  return (inst->ISR & ADC_ISR_ADRDY) != 0u ? 1u : 0u;
}

static inline void LL_ADC_ClearFlag_ADRDY(ADC_TypeDef *inst)
{
  inst->ISR &= ~ADC_ISR_ADRDY;
}

static inline uint32_t LL_ADC_IsActiveFlag_EOC(const ADC_TypeDef *inst)
{
  return (inst->ISR & ADC_ISR_EOC) != 0u ? 1u : 0u;
}

static inline void LL_ADC_ClearFlag_EOC(ADC_TypeDef *inst)
{
  inst->ISR &= ~ADC_ISR_EOC;
}

static inline void LL_ADC_ClearFlag_EOS(ADC_TypeDef *inst)
{
  inst->ISR &= ~ADC_ISR_EOS;
}

static inline uint32_t LL_ADC_IsActiveFlag_OVR(const ADC_TypeDef *inst)
{
  return (inst->ISR & ADC_ISR_OVR) != 0u ? 1u : 0u;
}

static inline void LL_ADC_ClearFlag_OVR(ADC_TypeDef *inst)
{
  inst->ISR &= ~ADC_ISR_OVR;
}

static inline void LL_ADC_EnableIT_EOC(ADC_TypeDef *inst) { inst->IER |= ADC_ISR_EOC; }
static inline void LL_ADC_DisableIT_EOC(ADC_TypeDef *inst) { inst->IER &= ~ADC_ISR_EOC; }
static inline void LL_ADC_DisableIT_EOS(ADC_TypeDef *inst) { inst->IER &= ~ADC_ISR_EOS; }
static inline void LL_ADC_EnableIT_OVR(ADC_TypeDef *inst) { inst->IER |= ADC_ISR_OVR; }
static inline void LL_ADC_DisableIT_OVR(ADC_TypeDef *inst) { inst->IER &= ~ADC_ISR_OVR; }

static inline uint32_t LL_ADC_REG_ReadConversionData32(const ADC_TypeDef *inst)
{
  return inst->DR;
}

static inline uintptr_t LL_ADC_DMA_GetRegAddr(const ADC_TypeDef *inst, uint32_t reg)
{
  (void)reg;
  return (uintptr_t)&inst->DR;
}

#endif /* __H7_MOCK_STM32H7XX_LL_ADC_H */
