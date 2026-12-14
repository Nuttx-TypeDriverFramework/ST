/* STM32H7 ADC IP-version abstraction (V5 16-bit vs V5_V90 12-bit ADC3)
 * and shared internal core declarations for stm32h7_adc.c / stm32h7_adc_stream.c.
 */
#ifndef __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_ADC_IP_H
#define __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_ADC_IP_H

#include <nuttx/typed/dma.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_adc.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_adc.h>

#ifdef __cplusplus
extern "C" {
#endif

#define STM32H7_ADC_RES(c)           ((os_result){ (c), OS_DOMAIN_ADC, 0u, 0u })
#define STM32H7_ADC_MAX_GROUP        16u
#define STM32H7_ADC_MAX_KER_HZ        UINT32_C(100000000)
#define STM32H7_ADC_MAX_KER_HZ_REVY   UINT32_C(72000000)
#define STM32H7_ADC_MIN_F_ADC_HZ      UINT32_C(120000)
#define STM32H7_ADC3_V90_MIN_F_ADC_HZ UINT32_C(140000)
#define STM32H7_ADC_MIN_VREF_UV      UINT32_C(1600000)
#define STM32H7_ADC_MAX_VREF_UV      UINT32_C(3600000)
#define STM32H7_ADC_HW_POLL_US       UINT32_C(10000)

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

/* RM0433 / DS12110 Rev Y caps ADC kernel clock at 72 MHz (f_ADC <= 36 MHz);
 * Rev V and H723/H73x allow up to 100 MHz (f_ADC <= 50 MHz with /2 prescaler).
 */
static inline uint32_t stm32h7_adc_max_ker_hz(bool is_adc3_v90)
{
  (void)is_adc3_v90;
#if !defined(ADC_VER_V5_V90) && defined(REV_ID_Y)
  if (HAL_GetREVID() <= REV_ID_Y)
    {
      return STM32H7_ADC_MAX_KER_HZ_REVY;
    }
#endif
  return STM32H7_ADC_MAX_KER_HZ;
}

/* H723/H73x ADC1/2 and H743 Rev V have a fixed internal /2 after PRESC,
 * whereas H723 V5_V90 ADC3 and H743 Rev Y do not. Selecting DIV2 on the
 * latter and DIV1 on the former yields uniform f_ADC = ker_hz / 2.
 */
static inline uint32_t stm32h7_adc_ip_clock_prescaler(bool is_adc3_v90)
{
  if (is_adc3_v90)
    {
      return ADC_CLOCK_ASYNC_DIV2;
    }
#if !defined(ADC_VER_V5_V90) && defined(REV_ID_Y)
  if (HAL_GetREVID() <= REV_ID_Y)
    {
      return ADC_CLOCK_ASYNC_DIV2;
    }
#endif
  return ADC_CLOCK_ASYNC_DIV1;
}

static inline uint32_t stm32h7_adc_ip_effective_clk_hz(uint32_t ker_hz)
{
  return ker_hz / 2u;
}

static inline uint32_t stm32h7_adc_ip_min_f_adc_hz(bool is_adc3_v90)
{
  return is_adc3_v90 ? STM32H7_ADC3_V90_MIN_F_ADC_HZ
                     : STM32H7_ADC_MIN_F_ADC_HZ;
}

/* HAL_ADC_ConfigChannel() only ORs bits into PCSEL; zero stale pre-selection
 * bits before configuring a new channel group while the ADC is disabled.
 * Authorized register exception (§5): strictly gated on !LL_ADC_IsEnabled().
 */
static inline void stm32h7_adc_ip_clear_pcsel(ADC_TypeDef *inst,
                                              bool is_adc3_v90)
{
  if (inst == NULL || LL_ADC_IsEnabled(inst) != 0u)
    {
      return;
    }
#if defined(ADC_VER_V5_V90)
  if (!is_adc3_v90)
    {
      WRITE_REG(inst->PCSEL_RES0, 0u);
    }
#else
  (void)is_adc3_v90;
  WRITE_REG(inst->PCSEL, 0u);
#endif
}

static inline bool stm32h7_adc_expected_irqn(uint32_t instance_number,
                                             IRQn_Type *out_irqn)
{
  if (out_irqn == NULL)
    {
      return false;
    }

  if (instance_number == 1u || instance_number == 2u)
    {
      *out_irqn = ADC_IRQn;
      return true;
    }

  if (instance_number == 3u)
    {
      *out_irqn = ADC3_IRQn;
      return true;
    }

  return false;
}

static inline bool stm32h7_adc_expected_dma_request(uint32_t instance_number,
                                                    uint32_t *out_req)
{
  if (out_req == NULL)
    {
      return false;
    }

  switch (instance_number)
    {
      case 1u:
        *out_req = DMA_REQUEST_ADC1;
        return true;
      case 2u:
        *out_req = DMA_REQUEST_ADC2;
        return true;
      case 3u:
        *out_req = BDMA_REQUEST_ADC3;
        return true;
      default:
        return false;
    }
}

static inline uint32_t stm32h7_adc_expected_extsel_for_tim(uint32_t tim_num)
{
  switch (tim_num)
    {
      case 1u:  return ADC_EXTERNALTRIG_T1_TRGO;
      case 2u:  return ADC_EXTERNALTRIG_T2_TRGO;
      case 3u:  return ADC_EXTERNALTRIG_T3_TRGO;
      case 4u:  return ADC_EXTERNALTRIG_T4_TRGO;
      case 6u:  return ADC_EXTERNALTRIG_T6_TRGO;
      case 8u:  return ADC_EXTERNALTRIG_T8_TRGO;
      case 15u: return ADC_EXTERNALTRIG_T15_TRGO;
#ifdef ADC_EXTERNALTRIG_T23_TRGO
      case 23u: return ADC_EXTERNALTRIG_T23_TRGO;
#endif
#ifdef ADC_EXTERNALTRIG_T24_TRGO
      case 24u: return ADC_EXTERNALTRIG_T24_TRGO;
#endif
      default:  return 0u;
    }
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

static inline uint32_t stm32h7_adc_ip_seq_length(uint32_t count)
{
  static const uint32_t k_seq_len[STM32H7_ADC_MAX_GROUP] =
  {
    LL_ADC_REG_SEQ_SCAN_DISABLE,
    LL_ADC_REG_SEQ_SCAN_ENABLE_2RANKS,
    LL_ADC_REG_SEQ_SCAN_ENABLE_3RANKS,
    LL_ADC_REG_SEQ_SCAN_ENABLE_4RANKS,
    LL_ADC_REG_SEQ_SCAN_ENABLE_5RANKS,
    LL_ADC_REG_SEQ_SCAN_ENABLE_6RANKS,
    LL_ADC_REG_SEQ_SCAN_ENABLE_7RANKS,
    LL_ADC_REG_SEQ_SCAN_ENABLE_8RANKS,
    LL_ADC_REG_SEQ_SCAN_ENABLE_9RANKS,
    LL_ADC_REG_SEQ_SCAN_ENABLE_10RANKS,
    LL_ADC_REG_SEQ_SCAN_ENABLE_11RANKS,
    LL_ADC_REG_SEQ_SCAN_ENABLE_12RANKS,
    LL_ADC_REG_SEQ_SCAN_ENABLE_13RANKS,
    LL_ADC_REG_SEQ_SCAN_ENABLE_14RANKS,
    LL_ADC_REG_SEQ_SCAN_ENABLE_15RANKS,
    LL_ADC_REG_SEQ_SCAN_ENABLE_16RANKS
  };

  if (count < 1u || count > STM32H7_ADC_MAX_GROUP)
    {
      return LL_ADC_REG_SEQ_SCAN_DISABLE;
    }

  return k_seq_len[count - 1u];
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

static inline uint64_t stm32h7_adc_ip_dma_master_mask(uint32_t instance_number)
{
  if (instance_number == 3u)
    {
      return UINT64_C(1) << STM32H7_BDMA_MASTER_ID;
    }

  return (UINT64_C(1) << STM32H7_DMA1_MASTER_ID) |
         (UINT64_C(1) << STM32H7_DMA2_MASTER_ID);
}

#ifdef CONFIG_OS_DMA
static inline size_t stm32h7_adc_cache_line_bytes(void)
{
  uint32_t line_bytes = os_dma_cache_line_bytes();

  return (line_bytes >= STM32H7_DCACHE_LINE_BYTES)
           ? (size_t)line_bytes
           : (size_t)STM32H7_DCACHE_LINE_BYTES;
}
#endif

/* -------------------------------------------------------------------------
 * Shared internal ADC hardware & IRQ dispatcher interface
 * ------------------------------------------------------------------------- */

typedef struct stm32h7_adc_irq_target
{
  void (*on_adc_irq)(struct stm32h7_adc_irq_target *self);
} stm32h7_adc_irq_target;

typedef struct stm32h7_adc_base_cfg
{
  ADC_TypeDef *instance;
  uint32_t     instance_number;
  IRQn_Type    irqn;
  uint8_t      irq_priority;
  uint8_t      resolution_bits;
  bool         is_adc3_v90;
  bool         require_dma;
} stm32h7_adc_base_cfg;

typedef struct stm32h7_adc_hal_init_params
{
  ADC_TypeDef            *instance;
  uint32_t                channel_count;
  uint32_t                ext_trig_conv;
  uint32_t                ext_trig_edge;
  uint32_t                overrun;
  stm32h7_adc_ip_dma_mode dma_mode;
  uint8_t                 resolution_bits;
  bool                    is_adc3_v90;
  bool                    low_power_auto_wait;
} stm32h7_adc_hal_init_params;

ADC_TypeDef *stm32h7_adc_instance_for_number(uint32_t instance_number);

/* Gate 6 base validation shared by stm32h7_adc and stm32h7_adc_stream.
 * Validates cfg->irqn/irq_priority directly (ADC emits NO OS_RESOURCE_IRQ).
 */
os_result stm32h7_adc_validate_base_cfg(const os_device_desc *dev,
                                        const stm32h7_adc_base_cfg *cfg,
                                        uint8_t *out_dma_master_id);

bool stm32h7_adc_hw_channels_valid(bool supports_internal,
                                   const stm32h7_adc_hw_channel *channels,
                                   uint32_t count,
                                   bool allow_internal);

os_result stm32h7_adc_stop_conversion_hw(ADC_TypeDef *inst,
                                         os_deadline deadline);
os_result stm32h7_adc_disable_hw(ADC_TypeDef *inst, os_deadline deadline);
os_result stm32h7_adc_enable_hw(ADC_TypeDef *inst, os_deadline deadline);

os_result stm32h7_adc_init_hal(ADC_HandleTypeDef *hadc,
                               const stm32h7_adc_hal_init_params *params);

os_result stm32h7_adc_calibrate_hw(ADC_HandleTypeDef *hadc,
                                   bool is_adc3_v90,
                                   bool both_modes,
                                   uint32_t single_diff,
                                   os_deadline deadline,
                                   bool *calibrated_flag);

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

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_ADC_IP_H */
