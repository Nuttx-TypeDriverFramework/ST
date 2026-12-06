/* STM32H7 ADC IP-version abstraction (V5 16-bit vs V5_V90 12-bit ADC3)
 * and shared internal core declarations for stm32h7_adc.c / stm32h7_adc_stream.c.
 */
#ifndef __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_ADC_IP_H
#define __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_ADC_IP_H

#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_adc.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_adc.h>

#define STM32H7_ADC_RES(c)        ((os_result){ (c), OS_DOMAIN_ADC, 0u, 0u })
#define STM32H7_ADC_MAX_GROUP     16u
#define STM32H7_ADC_MAX_KER_HZ    UINT32_C(100000000)
#define STM32H7_ADC_MIN_VREF_UV   UINT32_C(1600000)
#define STM32H7_ADC_MAX_VREF_UV   UINT32_C(3600000)
#define STM32H7_ADC_HW_POLL_US    UINT32_C(10000)

typedef enum stm32h7_adc_ip_dma_mode
{
  STM32H7_ADC_IP_DMA_NONE     = 0u,
  STM32H7_ADC_IP_DMA_ONESHOT  = 1u,
  STM32H7_ADC_IP_DMA_CIRCULAR = 2u
} stm32h7_adc_ip_dma_mode;

/* -------------------------------------------------------------------------
 * ADC IP V5 vs V5_V90 silicon abstraction (all ADC_VER_V5_V90 branches live here)
 * ------------------------------------------------------------------------- */

static inline bool stm32h7_adc_ip_expect_v90(uint32_t instance_number)
{
#if defined(ADC_VER_V5_V90)
  return instance_number == 3u;
#else
  (void)instance_number;
  return false;
#endif
}

static inline bool stm32h7_adc_ip_resolution_valid(bool is_adc3_v90,
                                                   uint8_t bits)
{
  if (is_adc3_v90)
    {
      return bits == 12u || bits == 10u || bits == 8u || bits == 6u;
    }

  return bits == 16u || bits == 14u || bits == 12u || bits == 10u || bits == 8u;
}

static inline uint32_t stm32h7_adc_ip_hal_resolution(uint8_t bits)
{
  switch (bits)
    {
      case 16u: return ADC_RESOLUTION_16B;
      case 14u: return ADC_RESOLUTION_14B;
      case 12u: return ADC_RESOLUTION_12B;
      case 10u: return ADC_RESOLUTION_10B;
      case 8u:  return ADC_RESOLUTION_8B;
#if defined(ADC_RESOLUTION_6B)
      case 6u:  return ADC_RESOLUTION_6B;
#endif
      default:  return ADC_RESOLUTION_12B;
    }
}

static inline uint32_t stm32h7_adc_ip_sample_time(bool is_adc3_v90,
                                                  uint8_t idx)
{
  static const uint32_t k_adc_v5_smp[8] =
  {
    ADC_SAMPLETIME_1CYCLE_5,
    ADC_SAMPLETIME_2CYCLES_5,
    ADC_SAMPLETIME_8CYCLES_5,
    ADC_SAMPLETIME_16CYCLES_5,
    ADC_SAMPLETIME_32CYCLES_5,
    ADC_SAMPLETIME_64CYCLES_5,
    ADC_SAMPLETIME_387CYCLES_5,
    ADC_SAMPLETIME_810CYCLES_5
  };

#if defined(ADC_VER_V5_V90)
  static const uint32_t k_adc_v90_smp[8] =
  {
    ADC3_SAMPLETIME_2CYCLES_5,
    ADC3_SAMPLETIME_6CYCLES_5,
    ADC3_SAMPLETIME_12CYCLES_5,
    ADC3_SAMPLETIME_24CYCLES_5,
    ADC3_SAMPLETIME_47CYCLES_5,
    ADC3_SAMPLETIME_92CYCLES_5,
    ADC3_SAMPLETIME_247CYCLES_5,
    ADC3_SAMPLETIME_640CYCLES_5
  };
#endif

  uint8_t clamped = idx < 8u ? idx : 7u;
#if defined(ADC_VER_V5_V90)
  if (is_adc3_v90)
    {
      return k_adc_v90_smp[clamped];
    }
#else
  (void)is_adc3_v90;
#endif
  return k_adc_v5_smp[clamped];
}

static inline void stm32h7_adc_ip_init_data_mgmt(
    ADC_InitTypeDef *init,
    bool is_adc3_v90,
    stm32h7_adc_ip_dma_mode dma_mode)
{
#if defined(ADC_VER_V5_V90)
  if (is_adc3_v90)
    {
      init->DataAlign             = ADC3_DATAALIGN_RIGHT;
      init->SamplingMode          = ADC_SAMPLING_MODE_NORMAL;
      init->DMAContinuousRequests =
          (dma_mode == STM32H7_ADC_IP_DMA_CIRCULAR) ? ENABLE : DISABLE;
      return;
    }
#else
  (void)is_adc3_v90;
#endif

  if (dma_mode == STM32H7_ADC_IP_DMA_CIRCULAR)
    {
      init->ConversionDataManagement = ADC_CONVERSIONDATA_DMA_CIRCULAR;
    }
  else if (dma_mode == STM32H7_ADC_IP_DMA_ONESHOT)
    {
      init->ConversionDataManagement = ADC_CONVERSIONDATA_DMA_ONESHOT;
    }
  else
    {
      init->ConversionDataManagement = ADC_CONVERSIONDATA_DR;
    }
}

static inline void stm32h7_adc_ip_init_channel_offset(
    ADC_ChannelConfTypeDef *s_cfg)
{
  s_cfg->OffsetNumber           = ADC_OFFSET_NONE;
  s_cfg->Offset                 = 0u;
  s_cfg->OffsetRightShift       = DISABLE;
  s_cfg->OffsetSignedSaturation = DISABLE;
#if defined(ADC_VER_V5_V90)
  s_cfg->OffsetSign       = ADC3_OFFSET_SIGN_NEGATIVE;
  s_cfg->OffsetSaturation = DISABLE;
#endif
}

static inline void stm32h7_adc_ip_v90_dma_arm(ADC_TypeDef *inst,
                                              bool is_adc3_v90,
                                              bool circular)
{
#if defined(ADC_VER_V5_V90)
  if (is_adc3_v90)
    {
      LL_ADC_REG_SetDMATransferMode(
          inst,
          circular ? LL_ADC3_REG_DMA_TRANSFER_UNLIMITED
                   : LL_ADC3_REG_DMA_TRANSFER_LIMITED);
    }
#else
  (void)inst;
  (void)is_adc3_v90;
  (void)circular;
#endif
}

static inline void stm32h7_adc_ip_v90_dma_disarm(ADC_TypeDef *inst,
                                                 bool is_adc3_v90)
{
#if defined(ADC_VER_V5_V90)
  if (is_adc3_v90)
    {
      LL_ADC_REG_SetDMATransferMode(inst, LL_ADC3_REG_DMA_TRANSFER_NONE);
    }
#else
  (void)inst;
  (void)is_adc3_v90;
#endif
}

static inline uint32_t stm32h7_adc_ip_calib_mode(bool is_adc3_v90)
{
  return is_adc3_v90 ? ADC_CALIB_OFFSET : ADC_CALIB_OFFSET_LINEARITY;
}

static inline uint8_t stm32h7_adc_ip_cal_bits(bool is_adc3_v90)
{
  /* V5_V90 (STM32H723/725/735) ADC3 factory cal words are 12-bit; V5 are 16-bit */
  return is_adc3_v90 ? 12u : 16u;
}

static inline bool stm32h7_adc_ip_dma_master_valid(uint32_t instance_number,
                                                   uint8_t dma_master_id)
{
  if (instance_number == 3u)
    {
      return dma_master_id == STM32H7_BDMA_MASTER_ID;
    }

  return dma_master_id == STM32H7_DMA1_MASTER_ID ||
         dma_master_id == STM32H7_DMA2_MASTER_ID;
}

/* -------------------------------------------------------------------------
 * Shared internal ADC hardware & IRQ dispatcher interface
 * ------------------------------------------------------------------------- */

typedef struct stm32h7_adc_irq_target
{
  void (*on_adc_irq)(struct stm32h7_adc_irq_target *self);
} stm32h7_adc_irq_target;

ADC_TypeDef *stm32h7_adc_instance_for_number(uint32_t instance_number);

bool stm32h7_adc_hw_channels_valid(bool supports_internal,
                                   const stm32h7_adc_hw_channel *channels,
                                   uint32_t count,
                                   bool allow_internal);

os_result stm32h7_adc_stop_conversion_hw(ADC_TypeDef *inst,
                                         os_deadline deadline);
os_result stm32h7_adc_disable_hw(ADC_TypeDef *inst, os_deadline deadline);
os_result stm32h7_adc_enable_hw(ADC_TypeDef *inst, os_deadline deadline);

os_result stm32h7_adc_config_channels_hw(ADC_HandleTypeDef *hadc,
                                         bool is_adc3_v90,
                                         bool supports_internal,
                                         const stm32h7_adc_hw_channel *channels,
                                         uint32_t count);

os_result stm32h7_adc_irq_register(uint32_t instance_number,
                                   IRQn_Type irqn,
                                   uint8_t priority,
                                   stm32h7_adc_irq_target *target);

void stm32h7_adc_irq_unregister(uint32_t instance_number,
                                stm32h7_adc_irq_target *target);

#endif /* __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_ADC_IP_H */
