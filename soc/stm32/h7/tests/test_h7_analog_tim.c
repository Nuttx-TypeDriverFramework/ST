/* Wave 4 Analog & Timer Native v2 Regression Suite
 * (ADC / ADC Stream / DAC / TIM / Timer / PWM)
 *
 * Exports: void run_h7_analog_tim_tests(void);
 *
 * Directly compiles and executes all 6 refactored Wave 4 STM32H7 C translation
 * units with deterministic HAL/LL/DMA/barrier mocks. All non-static driver
 * symbols are macro-prefixed with w4_ so linking alongside h7_mock_platform.c,
 * test_h7_adc.c, and test_h7_dac.c produces zero duplicate definitions.
 */
#define STM32H723xx 1
#define H7_MOCK_CUSTOM_LL_TIM 1
#define CONFIG_STM32H7_ADC 1
#define CONFIG_STM32H7_ADC_CH 1
#define CONFIG_STM32H7_ADC_STREAM 1
#define CONFIG_STM32H7_DAC 1
#define CONFIG_STM32H7_TIM 1
#define CONFIG_STM32H7_TIMER 1
#define CONFIG_STM32H7_PWM 1
#define CONFIG_OS_DMA 1

#include "h7_test_common.h"

#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <nuttx/irq.h>
#include <nuttx/mutex.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/adc.h>
#include <nuttx/typed/backend/adc_stream.h>
#include <nuttx/typed/backend/dac.h>
#include <nuttx/typed/backend/pwm.h>
#include <nuttx/typed/backend/timer.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_dma.h>
#include <arch/chip/stm32h7_irq.h>
#include <stm32h7xx_ll_adc.h>
#include <stm32h7xx_ll_dac.h>
#include <stm32h7xx_ll_tim.h>

#ifndef NXMUTEX_INITIALIZER
#  define NXMUTEX_INITIALIZER {{ 0u, 0u }}
#endif

/* ==================== Mock TIM Instances & IRQn Constants ==================== */
static TIM_TypeDef g_w4_tim_inst[25];

#define TIM1   (&g_w4_tim_inst[1])
#define TIM2   (&g_w4_tim_inst[2])
#define TIM3   (&g_w4_tim_inst[3])
#define TIM4   (&g_w4_tim_inst[4])
#define TIM5   (&g_w4_tim_inst[5])
#define TIM6   (&g_w4_tim_inst[6])
#define TIM7   (&g_w4_tim_inst[7])
#define TIM8   (&g_w4_tim_inst[8])
#define TIM12  (&g_w4_tim_inst[12])
#define TIM13  (&g_w4_tim_inst[13])
#define TIM14  (&g_w4_tim_inst[14])
#define TIM15  (&g_w4_tim_inst[15])
#define TIM16  (&g_w4_tim_inst[16])
#define TIM17  (&g_w4_tim_inst[17])
#define TIM23  (&g_w4_tim_inst[23])
#define TIM24  (&g_w4_tim_inst[24])

#define TIM1_UP_IRQn              ((IRQn_Type)25)
#define TIM1_CC_IRQn              ((IRQn_Type)27)
#define TIM2_IRQn                 ((IRQn_Type)28)
#define TIM3_IRQn                 ((IRQn_Type)29)
#define TIM4_IRQn                 ((IRQn_Type)30)
#define TIM8_BRK_TIM12_IRQn       ((IRQn_Type)43)
#define TIM8_UP_TIM13_IRQn        ((IRQn_Type)44)
#define TIM8_TRG_COM_TIM14_IRQn   ((IRQn_Type)45)
#define TIM8_CC_IRQn              ((IRQn_Type)46)
#define TIM5_IRQn                 ((IRQn_Type)50)
#define TIM7_IRQn                 ((IRQn_Type)55)
#define TIM15_IRQn                ((IRQn_Type)116)
#define TIM16_IRQn                ((IRQn_Type)117)
#define TIM17_IRQn                ((IRQn_Type)118)
#define TIM23_IRQn                ((IRQn_Type)152)
#define TIM24_IRQn                ((IRQn_Type)153)

/* ==================== Rich TIM Side-Table Register Mock ==================== */
typedef struct w4_tim_reg
{
  bool     cen;
  bool     udis;
  bool     arr_preload;
  bool     moe;
  bool     dir_down;
  uint32_t counter_mode;
  uint32_t set_counter_mode_calls;
  uint32_t psc;
  uint32_t arr;
  uint32_t cnt;
  uint32_t rcr;
  uint32_t trgo;
  uint32_t opm;
  uint32_t update_src;
  uint32_t ug_calls;
  uint32_t sr_uif;
  uint32_t dier_uie;
  uint32_t sr_cc[4];
  uint32_t sr_ovr[4];
  uint32_t dier_cc[4];
  uint32_t ccr[4];
  uint32_t ocm[4];
  uint32_t pol[4];
  uint32_t idle[4];
  uint32_t ic_pol[4];
  uint32_t cc_en_mask;
  uint32_t clamp_calls;
  uint32_t get_cnt_calls;
  /* Fault hook for R2-P2-3 get_counter() wrap double-bracket test */
  bool     inject_wrap_on_cnt_read;
  uint32_t wrap_post_cnt;
} w4_tim_reg;

static w4_tim_reg g_w4_tim_reg[25];
static uint32_t   g_w4_tim_clk_hz = 200000000u;
static uint32_t   g_w4_dsb_calls = 0u;

static inline uint32_t w4_tim_idx(const TIM_TypeDef *t)
{
  ptrdiff_t d = t - &g_w4_tim_inst[0];
  return (d >= 1 && d <= 24) ? (uint32_t)d : 0u;
}

static inline w4_tim_reg *w4_treg(const TIM_TypeDef *t)
{
  return &g_w4_tim_reg[w4_tim_idx(t)];
}

static inline uint32_t w4_ch_idx(uint32_t ll_ch)
{
  switch (ll_ch)
    {
      case LL_TIM_CHANNEL_CH1: return 0u;
      case LL_TIM_CHANNEL_CH2: return 1u;
      case LL_TIM_CHANNEL_CH3: return 2u;
      case LL_TIM_CHANNEL_CH4: return 3u;
      default:                 return 0u;
    }
}

/* Reproduces exact STM32H723 ST CMSIS T2 omission: TIM23/TIM24 return 0 for
 * IS_TIM_COUNTER_MODE_SELECT_INSTANCE even though they are 32-bit GP timers!
 */
#define IS_TIM_COUNTER_MODE_SELECT_INSTANCE(inst) \
  ((inst) == TIM1 || (inst) == TIM2 || (inst) == TIM3 || (inst) == TIM4 || \
   (inst) == TIM5 || (inst) == TIM8)
#define IS_TIM_32B_COUNTER_INSTANCE(inst) \
  ((inst) == TIM2 || (inst) == TIM5 || (inst) == TIM23 || (inst) == TIM24)
#define IS_TIM_BREAK_INSTANCE(inst) \
  ((inst) == TIM1 || (inst) == TIM8 || (inst) == TIM15 || \
   (inst) == TIM16 || (inst) == TIM17)
#define IS_TIM_CLOCK_DIVISION_INSTANCE(inst) \
  ((inst) != TIM6 && (inst) != TIM7)
#define IS_TIM_MASTER_INSTANCE(inst) \
  ((inst) == TIM1 || (inst) == TIM2 || (inst) == TIM3 || (inst) == TIM4 || \
   (inst) == TIM5 || (inst) == TIM6 || (inst) == TIM7 || (inst) == TIM8 || \
   (inst) == TIM12 || (inst) == TIM15 || (inst) == TIM23 || (inst) == TIM24)
#define IS_TIM_REPETITION_COUNTER_INSTANCE(inst) \
  ((inst) == TIM1 || (inst) == TIM8 || (inst) == TIM15 || \
   (inst) == TIM16 || (inst) == TIM17)
#define IS_TIM_ENCODER_INTERFACE_INSTANCE(inst) \
  ((inst) == TIM1 || (inst) == TIM2 || (inst) == TIM3 || (inst) == TIM4 || \
   (inst) == TIM5 || (inst) == TIM8 || (inst) == TIM23 || (inst) == TIM24)
#define IS_TIM_SLAVE_INSTANCE(inst) \
  ((inst) == TIM1 || (inst) == TIM2 || (inst) == TIM3 || (inst) == TIM4 || \
   (inst) == TIM5 || (inst) == TIM8 || (inst) == TIM12 || (inst) == TIM15 || \
   (inst) == TIM23 || (inst) == TIM24)

static inline void LL_TIM_EnableCounter(TIM_TypeDef *t) { w4_treg(t)->cen = true; t->CR1 |= 1u; }
static inline void LL_TIM_DisableCounter(TIM_TypeDef *t) { w4_treg(t)->cen = false; t->CR1 &= ~1u; }
static inline uint32_t LL_TIM_IsEnabledCounter(const TIM_TypeDef *t) { return w4_treg(t)->cen ? 1u : 0u; }
static inline void LL_TIM_SetCounterMode(TIM_TypeDef *t, uint32_t m)
{
  w4_tim_reg *r = w4_treg(t);
  r->counter_mode = m;
  r->set_counter_mode_calls++;
}
static inline uint32_t LL_TIM_GetDirection(const TIM_TypeDef *t)
{
  return w4_treg(t)->dir_down ? LL_TIM_COUNTERDIRECTION_DOWN : LL_TIM_COUNTERDIRECTION_UP;
}
static inline void LL_TIM_SetClockDivision(TIM_TypeDef *t, uint32_t d) { (void)t; (void)d; }
static inline void LL_TIM_SetPrescaler(TIM_TypeDef *t, uint32_t p) { w4_treg(t)->psc = p; }
static inline void LL_TIM_SetAutoReload(TIM_TypeDef *t, uint32_t a) { w4_treg(t)->arr = a; }
static inline void LL_TIM_SetCounter(TIM_TypeDef *t, uint32_t c) { w4_treg(t)->cnt = c; }
static inline uint32_t LL_TIM_GetCounter(const TIM_TypeDef *t)
{
  w4_tim_reg *r = w4_treg(t);
  uint32_t val = r->cnt;
  r->get_cnt_calls++;
  if (r->inject_wrap_on_cnt_read)
    {
      r->inject_wrap_on_cnt_read = false;
      r->sr_uif = 1u;
      r->cnt = r->wrap_post_cnt;
    }
  return val;
}
static inline void LL_TIM_SetRepetitionCounter(TIM_TypeDef *t, uint32_t rc) { w4_treg(t)->rcr = rc; }
static inline void LL_TIM_EnableARRPreload(TIM_TypeDef *t) { w4_treg(t)->arr_preload = true; }
static inline void LL_TIM_DisableUpdateEvent(TIM_TypeDef *t) { w4_treg(t)->udis = true; }
static inline void LL_TIM_EnableUpdateEvent(TIM_TypeDef *t) { w4_treg(t)->udis = false; }
static inline void LL_TIM_SetUpdateSource(TIM_TypeDef *t, uint32_t s) { w4_treg(t)->update_src = s; }
static inline void LL_TIM_SetOnePulseMode(TIM_TypeDef *t, uint32_t m) { w4_treg(t)->opm = m; }
static inline void LL_TIM_GenerateEvent_UPDATE(TIM_TypeDef *t) { w4_treg(t)->ug_calls++; }
static inline void LL_TIM_SetTriggerOutput(TIM_TypeDef *t, uint32_t m) { w4_treg(t)->trgo = m; }
static inline void LL_TIM_EnableAllOutputs(TIM_TypeDef *t) { w4_treg(t)->moe = true; }
static inline void LL_TIM_DisableAllOutputs(TIM_TypeDef *t) { w4_treg(t)->moe = false; }
static inline void LL_TIM_SetOffStates(TIM_TypeDef *t, uint32_t r, uint32_t i) { (void)t; (void)r; (void)i; }
static inline void LL_TIM_CC_EnableChannel(TIM_TypeDef *t, uint32_t ch) { w4_treg(t)->cc_en_mask |= ch; }
static inline void LL_TIM_CC_DisableChannel(TIM_TypeDef *t, uint32_t ch) { w4_treg(t)->cc_en_mask &= ~ch; }
static inline void LL_TIM_OC_SetMode(TIM_TypeDef *t, uint32_t ch, uint32_t m)
{
  w4_tim_reg *r = w4_treg(t);
  r->ocm[w4_ch_idx(ch)] = m;
  if (m == LL_TIM_OCMODE_FORCED_INACTIVE || m == LL_TIM_OCMODE_FORCED_ACTIVE)
    {
      r->clamp_calls++;
    }
}
static inline void LL_TIM_OC_SetPolarity(TIM_TypeDef *t, uint32_t ch, uint32_t p) { w4_treg(t)->pol[w4_ch_idx(ch)] = p; }
static inline void LL_TIM_OC_SetIdleState(TIM_TypeDef *t, uint32_t ch, uint32_t s) { w4_treg(t)->idle[w4_ch_idx(ch)] = s; }
static inline void LL_TIM_OC_EnablePreload(TIM_TypeDef *t, uint32_t ch) { (void)t; (void)ch; }
static inline void LL_TIM_OC_DisablePreload(TIM_TypeDef *t, uint32_t ch) { (void)t; (void)ch; }
static inline void LL_TIM_OC_SetCompareCH1(TIM_TypeDef *t, uint32_t v) { w4_treg(t)->ccr[0] = v; }
static inline void LL_TIM_OC_SetCompareCH2(TIM_TypeDef *t, uint32_t v) { w4_treg(t)->ccr[1] = v; }
static inline void LL_TIM_OC_SetCompareCH3(TIM_TypeDef *t, uint32_t v) { w4_treg(t)->ccr[2] = v; }
static inline void LL_TIM_OC_SetCompareCH4(TIM_TypeDef *t, uint32_t v) { w4_treg(t)->ccr[3] = v; }
static inline void LL_TIM_IC_SetPolarity(TIM_TypeDef *t, uint32_t ch, uint32_t p) { w4_treg(t)->ic_pol[w4_ch_idx(ch)] = p; }
static inline uint32_t LL_TIM_IC_GetCaptureCH1(const TIM_TypeDef *t) { return w4_treg(t)->ccr[0]; }
static inline uint32_t LL_TIM_IC_GetCaptureCH2(const TIM_TypeDef *t) { return w4_treg(t)->ccr[1]; }
static inline uint32_t LL_TIM_IC_GetCaptureCH3(const TIM_TypeDef *t) { return w4_treg(t)->ccr[2]; }
static inline uint32_t LL_TIM_IC_GetCaptureCH4(const TIM_TypeDef *t) { return w4_treg(t)->ccr[3]; }
static inline uint32_t LL_TIM_IsActiveFlag_UPDATE(const TIM_TypeDef *t) { return w4_treg(t)->sr_uif; }
static inline void LL_TIM_ClearFlag_UPDATE(TIM_TypeDef *t) { w4_treg(t)->sr_uif = 0u; }
static inline uint32_t LL_TIM_IsEnabledIT_UPDATE(const TIM_TypeDef *t) { return w4_treg(t)->dier_uie; }
static inline void LL_TIM_EnableIT_UPDATE(TIM_TypeDef *t) { w4_treg(t)->dier_uie = 1u; }
static inline void LL_TIM_DisableIT_UPDATE(TIM_TypeDef *t) { w4_treg(t)->dier_uie = 0u; }
static inline uint32_t LL_TIM_IsActiveFlag_CC1(const TIM_TypeDef *t) { return w4_treg(t)->sr_cc[0]; }
static inline uint32_t LL_TIM_IsActiveFlag_CC2(const TIM_TypeDef *t) { return w4_treg(t)->sr_cc[1]; }
static inline uint32_t LL_TIM_IsActiveFlag_CC3(const TIM_TypeDef *t) { return w4_treg(t)->sr_cc[2]; }
static inline uint32_t LL_TIM_IsActiveFlag_CC4(const TIM_TypeDef *t) { return w4_treg(t)->sr_cc[3]; }
static inline void LL_TIM_ClearFlag_CC1(TIM_TypeDef *t) { w4_treg(t)->sr_cc[0] = 0u; }
static inline void LL_TIM_ClearFlag_CC2(TIM_TypeDef *t) { w4_treg(t)->sr_cc[1] = 0u; }
static inline void LL_TIM_ClearFlag_CC3(TIM_TypeDef *t) { w4_treg(t)->sr_cc[2] = 0u; }
static inline void LL_TIM_ClearFlag_CC4(TIM_TypeDef *t) { w4_treg(t)->sr_cc[3] = 0u; }
static inline uint32_t LL_TIM_IsActiveFlag_CC1OVR(const TIM_TypeDef *t) { return w4_treg(t)->sr_ovr[0]; }
static inline uint32_t LL_TIM_IsActiveFlag_CC2OVR(const TIM_TypeDef *t) { return w4_treg(t)->sr_ovr[1]; }
static inline uint32_t LL_TIM_IsActiveFlag_CC3OVR(const TIM_TypeDef *t) { return w4_treg(t)->sr_ovr[2]; }
static inline uint32_t LL_TIM_IsActiveFlag_CC4OVR(const TIM_TypeDef *t) { return w4_treg(t)->sr_ovr[3]; }
static inline void LL_TIM_ClearFlag_CC1OVR(TIM_TypeDef *t) { w4_treg(t)->sr_ovr[0] = 0u; }
static inline void LL_TIM_ClearFlag_CC2OVR(TIM_TypeDef *t) { w4_treg(t)->sr_ovr[1] = 0u; }
static inline void LL_TIM_ClearFlag_CC3OVR(TIM_TypeDef *t) { w4_treg(t)->sr_ovr[2] = 0u; }
static inline void LL_TIM_ClearFlag_CC4OVR(TIM_TypeDef *t) { w4_treg(t)->sr_ovr[3] = 0u; }
static inline uint32_t LL_TIM_IsEnabledIT_CC1(const TIM_TypeDef *t) { return w4_treg(t)->dier_cc[0]; }
static inline uint32_t LL_TIM_IsEnabledIT_CC2(const TIM_TypeDef *t) { return w4_treg(t)->dier_cc[1]; }
static inline uint32_t LL_TIM_IsEnabledIT_CC3(const TIM_TypeDef *t) { return w4_treg(t)->dier_cc[2]; }
static inline uint32_t LL_TIM_IsEnabledIT_CC4(const TIM_TypeDef *t) { return w4_treg(t)->dier_cc[3]; }
static inline void LL_TIM_EnableIT_CC3(TIM_TypeDef *t) { w4_treg(t)->dier_cc[2] = 1u; }
static inline void LL_TIM_DisableIT_CC3(TIM_TypeDef *t) { w4_treg(t)->dier_cc[2] = 0u; }
static inline void LL_TIM_EnableIT_CC4(TIM_TypeDef *t) { w4_treg(t)->dier_cc[3] = 1u; }
static inline void LL_TIM_DisableIT_CC4(TIM_TypeDef *t) { w4_treg(t)->dier_cc[3] = 0u; }

/* ==================== HAL_TIM Local Mock Definitions ==================== */
#define TIM_AUTORELOAD_PRELOAD_DISABLE  0u
#define TIM_AUTORELOAD_PRELOAD_ENABLE   1u
#define TIM_CLOCKDIVISION_DIV1          0u
#define TIM_COUNTERMODE_UP              0u
#define TIM_CHANNEL_1                   0u
#define TIM_CHANNEL_2                   4u
#define TIM_CHANNEL_3                   8u
#define TIM_CHANNEL_4                   12u
#define TIM_CHANNEL_ALL                 0x3Cu
#define TIM_ENCODERMODE_TI1             1u
#define TIM_ENCODERMODE_TI12            3u
#define TIM_ICPOLARITY_RISING           0u
#define TIM_ICPOLARITY_FALLING          1u
#define TIM_ICPOLARITY_BOTHEDGE         2u
#define TIM_ICPSC_DIV1                  0u
#define TIM_ICPSC_DIV2                  1u
#define TIM_ICPSC_DIV4                  2u
#define TIM_ICPSC_DIV8                  3u
#define TIM_ICSELECTION_DIRECTTI        1u
#define TIM_ICSELECTION_INDIRECTTI      2u
#define TIM_MASTERSLAVEMODE_DISABLE     0u
#define TIM_SLAVEMODE_RESET             4u
#define TIM_TRGO_RESET                  0u
#define TIM_TRIGGERPOLARITY_RISING      0u
#define TIM_TRIGGERPOLARITY_FALLING     1u
#define TIM_TRIGGERPRESCALER_DIV1       0u
#define TIM_TS_TI1FP1                   1u
#define TIM_TS_TI2FP2                   2u

typedef struct
{
  uint32_t Prescaler;
  uint32_t CounterMode;
  uint32_t Period;
  uint32_t ClockDivision;
  uint32_t RepetitionCounter;
  uint32_t AutoReloadPreload;
} TIM_Base_InitTypeDef;

typedef struct
{
  TIM_TypeDef         *Instance;
  TIM_Base_InitTypeDef Init;
} TIM_HandleTypeDef;

typedef struct
{
  uint32_t EncoderMode;
  uint32_t IC1Polarity;
  uint32_t IC1Selection;
  uint32_t IC1Prescaler;
  uint32_t IC1Filter;
  uint32_t IC2Polarity;
  uint32_t IC2Selection;
  uint32_t IC2Prescaler;
  uint32_t IC2Filter;
} TIM_Encoder_InitTypeDef;

typedef struct
{
  uint32_t ICPolarity;
  uint32_t ICSelection;
  uint32_t ICPrescaler;
  uint32_t ICFilter;
} TIM_IC_InitTypeDef;

typedef struct
{
  uint32_t MasterOutputTrigger;
  uint32_t MasterSlaveMode;
} TIM_MasterConfigTypeDef;

typedef struct
{
  uint32_t SlaveMode;
  uint32_t InputTrigger;
  uint32_t TriggerPolarity;
  uint32_t TriggerPrescaler;
  uint32_t TriggerFilter;
} TIM_SlaveConfigTypeDef;

static HAL_StatusTypeDef w4_hal_tim_base_init(TIM_HandleTypeDef *h)
{
  w4_tim_reg *r = w4_treg(h->Instance);
  r->psc = h->Init.Prescaler;
  r->arr = h->Init.Period;
  return HAL_OK;
}
static HAL_StatusTypeDef w4_hal_tim_base_deinit(TIM_HandleTypeDef *h) { (void)h; return HAL_OK; }
static HAL_StatusTypeDef w4_hal_tim_master_cfg(TIM_HandleTypeDef *h, const TIM_MasterConfigTypeDef *m)
{
  (void)h; (void)m;
  return HAL_OK;
}
static HAL_StatusTypeDef w4_hal_tim_enc_init(TIM_HandleTypeDef *h, const TIM_Encoder_InitTypeDef *e)
{
  (void)e;
  return w4_hal_tim_base_init(h);
}
static HAL_StatusTypeDef w4_hal_tim_enc_deinit(TIM_HandleTypeDef *h) { (void)h; return HAL_OK; }
static HAL_StatusTypeDef w4_hal_tim_enc_start(TIM_HandleTypeDef *h, uint32_t ch)
{
  (void)ch;
  LL_TIM_EnableCounter(h->Instance);
  return HAL_OK;
}
static HAL_StatusTypeDef w4_hal_tim_enc_stop(TIM_HandleTypeDef *h, uint32_t ch)
{
  (void)ch;
  LL_TIM_DisableCounter(h->Instance);
  return HAL_OK;
}
static HAL_StatusTypeDef w4_hal_tim_ic_init(TIM_HandleTypeDef *h) { return w4_hal_tim_base_init(h); }
static HAL_StatusTypeDef w4_hal_tim_ic_deinit(TIM_HandleTypeDef *h) { (void)h; return HAL_OK; }
static HAL_StatusTypeDef w4_hal_tim_ic_cfg(TIM_HandleTypeDef *h, const TIM_IC_InitTypeDef *ic, uint32_t ch)
{
  (void)h; (void)ic; (void)ch;
  return HAL_OK;
}
static HAL_StatusTypeDef w4_hal_tim_slave_cfg(TIM_HandleTypeDef *h, const TIM_SlaveConfigTypeDef *s)
{
  (void)h; (void)s;
  return HAL_OK;
}
static HAL_StatusTypeDef w4_hal_tim_ic_start(TIM_HandleTypeDef *h, uint32_t ch)
{
  uint32_t idx = ch / 4u;
  if (idx < 4u) { w4_treg(h->Instance)->cc_en_mask |= (1u << (idx * 4u)); }
  LL_TIM_EnableCounter(h->Instance);
  return HAL_OK;
}
static HAL_StatusTypeDef w4_hal_tim_ic_start_it(TIM_HandleTypeDef *h, uint32_t ch)
{
  uint32_t idx = ch / 4u;
  if (idx < 4u) { w4_treg(h->Instance)->dier_cc[idx] = 1u; }
  return w4_hal_tim_ic_start(h, ch);
}
static HAL_StatusTypeDef w4_hal_tim_ic_stop(TIM_HandleTypeDef *h, uint32_t ch)
{
  uint32_t idx = ch / 4u;
  if (idx < 4u) { w4_treg(h->Instance)->cc_en_mask &= ~(1u << (idx * 4u)); }
  return HAL_OK;
}
static HAL_StatusTypeDef w4_hal_tim_ic_stop_it(TIM_HandleTypeDef *h, uint32_t ch)
{
  uint32_t idx = ch / 4u;
  if (idx < 4u) { w4_treg(h->Instance)->dier_cc[idx] = 0u; }
  return w4_hal_tim_ic_stop(h, ch);
}

/* ==================== ADC / DMA / Cache / Backend Mock State ==================== */
#ifndef DMA_REQUEST_ADC1
#  define DMA_REQUEST_ADC1                9u
#endif
#ifndef DMA_REQUEST_ADC2
#  define DMA_REQUEST_ADC2                10u
#endif
#ifndef BDMA_REQUEST_ADC3
#  define BDMA_REQUEST_ADC3               17u
#endif
#ifndef ADC_EXTERNALTRIG_T1_TRGO
#  define ADC_EXTERNALTRIG_T1_TRGO        UINT32_C(0x00000240)
#  define ADC_EXTERNALTRIG_T2_TRGO        UINT32_C(0x000002C0)
#  define ADC_EXTERNALTRIG_T3_TRGO        UINT32_C(0x00000100)
#  define ADC_EXTERNALTRIG_T4_TRGO        UINT32_C(0x00000300)
#  define ADC_EXTERNALTRIG_T6_TRGO        UINT32_C(0x00000340)
#  define ADC_EXTERNALTRIG_T8_TRGO        UINT32_C(0x000001C0)
#  define ADC_EXTERNALTRIG_T15_TRGO       UINT32_C(0x00000380)
#endif
#ifndef ADC_EXTERNALTRIGCONVEDGE_RISING
#  define ADC_EXTERNALTRIGCONVEDGE_RISING UINT32_C(0x00000400)
#endif
#ifndef ADC_OVR_DATA_PRESERVED
#  define ADC_OVR_DATA_PRESERVED          UINT32_C(0x00000000)
#endif
#ifndef LL_ADC_DELAY_VREFINT_STAB_US
#  define LL_ADC_DELAY_VREFINT_STAB_US    5u
#endif
#ifndef LL_ADC_DELAY_TEMPSENSOR_STAB_US
#  define LL_ADC_DELAY_TEMPSENSOR_STAB_US 26u
#endif
#ifndef LL_ADC_REG_SEQ_SCAN_DISABLE
#  define LL_ADC_REG_SEQ_SCAN_DISABLE         0u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_2RANKS   1u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_3RANKS   2u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_4RANKS   3u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_5RANKS   4u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_6RANKS   5u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_7RANKS   6u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_8RANKS   7u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_9RANKS   8u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_10RANKS  9u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_11RANKS  10u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_12RANKS  11u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_13RANKS  12u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_14RANKS  13u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_15RANKS  14u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_16RANKS  15u
#endif

typedef enum w4_dma_ev
{
  W4_EV_SYNC_CLEAN_INV = 1,
  W4_EV_SYNC_INV       = 2,
  W4_EV_DMA_START      = 3,
  W4_EV_ADC_START      = 4,
  W4_EV_DMA_STOP       = 5
} w4_dma_ev;

typedef struct w4_dma_log_entry
{
  w4_dma_ev ev;
  uintptr_t addr;
  size_t    len;
} w4_dma_log_entry;

#define W4_LOG_MAX 128u

static struct
{
  /* DMA / cache tracking */
  bool             resolve_fail;
  uint32_t         alloc_calls;
  uint32_t         free_calls;
  uint32_t         sync_inv_calls;
  uint32_t         sync_clean_inv_calls;
  uint32_t         dma_reserve_calls;
  uint32_t         dma_release_calls;
  uint32_t         dma_start_calls;
  uint32_t         dma_stop_calls;
  bool             dma_auto_complete;
  bool             dma_drain_pending;
  bool             dma_faulted;
  bool             dma_event_stale;
  uint32_t         dma_ndtr;
  bool             adc_cancelled;
  uint16_t         dma_fill_base;
  uint8_t          last_alloc_master;
  size_t           last_alloc_bytes;
  size_t           last_alloc_align;
  uintptr_t        last_dma_mem_addr;
  _Alignas(32) uint16_t heap_buf[64];
  _Alignas(32) uint16_t ring_heap_buf[256];
  uint32_t         alloc_slot;
  w4_dma_log_entry log[W4_LOG_MAX];
  uint32_t         log_len;

  /* ADC HAL/LL hooks */
  uint32_t         adc_init_calls;
  uint32_t         adc_deinit_calls;
  uint32_t         adc_cal_calls;
  uint32_t         adc_last_auto_wait;
  uint32_t         adc_last_seq_len;
  uint32_t         adc_stop_busy_polls;
  uint32_t         adc_stop_poll_seen;
  uint32_t         adc_dis_busy_polls;
  uint32_t         adc_dis_poll_seen;
  bool             adc_poll_auto_eoc;
  bool             adc_poll_inject_ovr;
  uint16_t         adc_poll_data;
  uint32_t         adc_ovr_it_disable_calls;
  bool             adc_ovr_disabled_before_dsb;
  uint32_t         adc_udelay_log[16];
  uint32_t         adc_udelay_count;

  /* Stream / timer notifications */
  uint32_t         adcs_half_calls;
  bool             adcs_half_log[16];
  uint32_t         adcs_err_calls;
  uint32_t         adcs_last_err;
  uint32_t         timer_expire_calls;
  bool             timer_last_oneshot_stopped;
  uint32_t         timer_overflow_calls;
  uint64_t         timer_last_ovr_cnt;
  uint32_t         timer_capture_calls;
  os_timer_capture_sample timer_last_cap;
  bool             timer_last_cap_ovr;
  uint32_t         timer_overcapture_calls;
} g_w4;

static void w4_log_push(w4_dma_ev ev, uintptr_t addr, size_t len)
{
  if (g_w4.log_len < W4_LOG_MAX)
    {
      g_w4.log[g_w4.log_len].ev   = ev;
      g_w4.log[g_w4.log_len].addr = addr;
      g_w4.log[g_w4.log_len].len  = len;
      g_w4.log_len++;
    }
}

static void w4_on_udelay(uint32_t us)
{
  if (g_w4.adc_udelay_count < 16u)
    {
      g_w4.adc_udelay_log[g_w4.adc_udelay_count++] = us;
    }
}

static void w4_env_reset(void)
{
  h7_mock_env_reset();
  memset(g_w4_tim_inst, 0, sizeof(g_w4_tim_inst));
  memset(g_w4_tim_reg, 0, sizeof(g_w4_tim_reg));
  memset(&g_w4, 0, sizeof(g_w4));
  g_w4_tim_clk_hz = 200000000u;
  g_w4_dsb_calls = 0u;
  g_h7_mock.on_udelay = w4_on_udelay;
}

static uint32_t w4_tim_clock_hz(uint8_t apb_bus)
{
  (void)apb_bus;
  return g_w4_tim_clk_hz;
}

static inline void w4_dsb(void)
{
  g_w4_dsb_calls++;
  if (g_w4.adc_ovr_it_disable_calls > 0u)
    {
      g_w4.adc_ovr_disabled_before_dsb = true;
    }
}

static const os_provider g_w4_dma_provider_sentinel = { 0 };

static os_result w4_dma_reserve(const os_device_desc *dev)
{
  (void)dev;
  g_w4.dma_reserve_calls++;
  return OS_RESULT_OK;
}

static os_result w4_dma_token(const os_device_desc *dev,
                              uint32_t index,
                              os_dma_token *out_token)
{
  (void)dev;
  if (out_token != NULL)
    {
      out_token->provider = &g_w4_dma_provider_sentinel;
      out_token->slot     = index;
    }
  return OS_RESULT_OK;
}

static void w4_dma_release(const os_device_desc *dev)
{
  (void)dev;
  g_w4.dma_release_calls++;
}

static os_result w4_dma_resolve_range(uint8_t master_id, uintptr_t cpu_addr,
                                      size_t len, uint8_t req_access,
                                      uintptr_t *out_dma_addr)
{
  (void)master_id; (void)len; (void)req_access;
  if (g_w4.resolve_fail)
    {
      return (os_result){ OS_UNSUPPORTED, OS_DOMAIN_PLATFORM, 0u, 0u };
    }
  if (out_dma_addr != NULL)
    {
      *out_dma_addr = cpu_addr;
    }
  return OS_RESULT_OK;
}

static os_result w4_dma_alloc(uint8_t master_id, os_dma_alloc_policy policy,
                              size_t bytes, size_t align,
                              uint8_t **out_cpu, uintptr_t *out_dma)
{
  uint8_t *ptr;
  (void)policy;
  g_w4.alloc_calls++;
  g_w4.last_alloc_master = master_id;
  g_w4.last_alloc_bytes  = bytes;
  g_w4.last_alloc_align  = align;
  if (bytes <= sizeof(g_w4.heap_buf) && g_w4.alloc_slot == 0u)
    {
      ptr = (uint8_t *)g_w4.heap_buf;
      g_w4.alloc_slot = 1u;
    }
  else
    {
      ptr = (uint8_t *)g_w4.ring_heap_buf;
    }
  memset(ptr, 0, bytes <= sizeof(g_w4.ring_heap_buf) ? bytes : sizeof(g_w4.ring_heap_buf));
  *out_cpu = ptr;
  *out_dma = (uintptr_t)ptr;
  return OS_RESULT_OK;
}

static os_result w4_dma_free(uint8_t *cpu_addr)
{
  (void)cpu_addr;
  g_w4.free_calls++;
  if (cpu_addr == (uint8_t *)g_w4.heap_buf)
    {
      g_w4.alloc_slot = 0u;
    }
  return OS_RESULT_OK;
}

static os_result w4_dma_sync_range(uintptr_t cpu_addr, size_t len, os_dma_sync_op op)
{
  if (op == OS_DMA_SYNC_CLEAN_INVALIDATE)
    {
      g_w4.sync_clean_inv_calls++;
      w4_log_push(W4_EV_SYNC_CLEAN_INV, cpu_addr, len);
    }
  else if (op == OS_DMA_SYNC_INVALIDATE)
    {
      g_w4.sync_inv_calls++;
      w4_log_push(W4_EV_SYNC_INV, cpu_addr, len);
    }
  return OS_RESULT_OK;
}

static os_result w4_dma_start_oneshot_u16(const os_dma_token *tok, bool m2p, bool inc,
                                          uintptr_t paddr, uintptr_t maddr,
                                          uint32_t count, stm32h7_dma_listener *listener)
{
  (void)tok; (void)m2p; (void)inc; (void)paddr;
  g_w4.dma_start_calls++;
  g_w4.last_dma_mem_addr = maddr;
  w4_log_push(W4_EV_DMA_START, maddr, (size_t)count * sizeof(uint16_t));
  if (g_w4.dma_auto_complete && maddr != 0u)
    {
      uint16_t *dst = (uint16_t *)maddr;
      uint32_t i;
      for (i = 0u; i < count; i++)
        {
          dst[i] = (uint16_t)(g_w4.dma_fill_base + i);
        }
      if (listener != NULL && listener->on_dma_event != NULL)
        {
          listener->on_dma_event(listener, STM32H7_DMA_EV_TC);
        }
    }
  return OS_RESULT_OK;
}

static os_result w4_dma_start_oneshot_u32(const os_dma_token *t, bool m2p, bool inc,
                                          uintptr_t p, uintptr_t m, uint32_t n,
                                          stm32h7_dma_listener *l)
{
  (void)t; (void)m2p; (void)inc; (void)p; (void)m; (void)n; (void)l;
  return OS_RESULT_OK;
}

static os_result w4_dma_start_circ_rx_u16(const os_dma_token *t, uintptr_t p,
                                          uintptr_t m, uint32_t n,
                                          stm32h7_dma_listener *l)
{
  (void)t; (void)p; (void)l;
  g_w4.dma_start_calls++;
  g_w4.last_dma_mem_addr = m;
  w4_log_push(W4_EV_DMA_START, m, (size_t)n * sizeof(uint16_t));
  return OS_RESULT_OK;
}

static os_result w4_dma_start_circ_tx_u16(const os_dma_token *t, uintptr_t p,
                                          uintptr_t m, uint32_t n,
                                          stm32h7_dma_listener *l)
{
  (void)t; (void)p; (void)m; (void)n; (void)l;
  return OS_RESULT_OK;
}

static os_result w4_dma_start_circ_tx_u32(const os_dma_token *t, uintptr_t p,
                                          uintptr_t m, uint32_t n,
                                          stm32h7_dma_listener *l)
{
  (void)t; (void)p; (void)m; (void)n; (void)l;
  return OS_RESULT_OK;
}

static uint32_t w4_dma_stop_sync(const os_dma_token *t, uint32_t n)
{
  (void)t;
  g_w4.dma_stop_calls++;
  w4_log_push(W4_EV_DMA_STOP, 0u, n);
  return 0u;
}

static uint32_t w4_dma_get_ndtr(const os_dma_token *t)
{
  (void)t;
  return g_w4.dma_ndtr;
}

static bool w4_dma_is_drain_pending(const os_dma_token *t)
{
  return (t != NULL) && g_w4.dma_drain_pending;
}

static bool w4_dma_is_faulted(const os_dma_token *t)
{
  return (t != NULL) && g_w4.dma_faulted;
}

static bool w4_dma_is_event_stale(const os_dma_token *t)
{
  return (t != NULL) && g_w4.dma_event_stale;
}

static os_status_code w4_dma_pair_status(const os_dma_token *rx,
                                         const os_dma_token *tx)
{
  if (w4_dma_is_drain_pending(rx) || w4_dma_is_drain_pending(tx))
    {
      return OS_BUSY;
    }
  if (w4_dma_is_faulted(rx) || w4_dma_is_faulted(tx))
    {
      return OS_IO_ERROR;
    }
  return OS_OK;
}

static bool w4_adc_is_cancelled(const os_adc_backend *hw)
{
  (void)hw;
  return g_w4.adc_cancelled;
}

static HAL_StatusTypeDef w4_hal_adc_init(ADC_HandleTypeDef *h)
{
  g_w4.adc_init_calls++;
  g_w4.adc_last_auto_wait = h->Init.LowPowerAutoWait;
  return HAL_OK;
}

static HAL_StatusTypeDef w4_hal_adc_deinit(ADC_HandleTypeDef *h)
{
  (void)h;
  g_w4.adc_deinit_calls++;
  return HAL_OK;
}

static HAL_StatusTypeDef w4_hal_adc_cfg_ch(ADC_HandleTypeDef *h,
                                           const ADC_ChannelConfTypeDef *c)
{
  ADC_Common_TypeDef *common = __LL_ADC_COMMON_INSTANCE(h->Instance);
  if (c->Channel == ADC_CHANNEL_TEMPSENSOR)
    {
      common->CCR |= UINT32_C(0x00800000); /* ADC_CCR_TSEN */
    }
  else if (c->Channel == ADC_CHANNEL_VREFINT)
    {
      common->CCR |= UINT32_C(0x00400000); /* ADC_CCR_VREFEN */
    }
  else if (c->Channel == ADC_CHANNEL_VBAT)
    {
      common->CCR |= UINT32_C(0x01000000); /* ADC_CCR_VBATEN */
    }
  return HAL_OK;
}

static HAL_StatusTypeDef w4_hal_adc_cal(ADC_HandleTypeDef *h, uint32_t m, uint32_t sd)
{
  (void)h; (void)m; (void)sd;
  g_w4.adc_cal_calls++;
  return HAL_OK;
}

static inline void w4_adc_reg_start(ADC_TypeDef *inst)
{
  w4_log_push(W4_EV_ADC_START, (uintptr_t)inst, 0u);
  inst->conv_ongoing = true;
  if (g_w4.adc_poll_auto_eoc)
    {
      inst->DR = g_w4.adc_poll_data;
      inst->ISR |= ADC_ISR_EOC;
      if (g_w4.adc_poll_inject_ovr)
        {
          inst->ISR |= ADC_ISR_OVR;
        }
    }
}

static inline void w4_adc_reg_stop(ADC_TypeDef *inst)
{
  inst->conv_ongoing = false;
  inst->stop_ongoing = (g_w4.adc_stop_busy_polls > 0u);
}

static inline uint32_t w4_adc_is_stop_ongoing(const ADC_TypeDef *inst)
{
  (void)inst;
  g_w4.adc_stop_poll_seen++;
  if (g_w4.adc_stop_busy_polls > 0u)
    {
      g_w4.adc_stop_busy_polls--;
      return 1u;
    }
  return 0u;
}

static inline void w4_adc_disable(ADC_TypeDef *inst)
{
  inst->enabled = false;
  inst->disable_ongoing = (g_w4.adc_dis_busy_polls > 0u);
}

static inline uint32_t w4_adc_is_disable_ongoing(const ADC_TypeDef *inst)
{
  (void)inst;
  g_w4.adc_dis_poll_seen++;
  if (g_w4.adc_dis_busy_polls > 0u)
    {
      g_w4.adc_dis_busy_polls--;
      return 1u;
    }
  return 0u;
}

static inline void w4_adc_disable_it_ovr(ADC_TypeDef *inst)
{
  g_w4.adc_ovr_it_disable_calls++;
  inst->IER &= ~ADC_ISR_OVR;
}

static inline uint32_t w4_adc_is_it_eoc(const ADC_TypeDef *inst)
{
  return ((inst->IER & ADC_ISR_EOC) != 0u) ? 1u : 0u;
}

static inline uint32_t w4_adc_is_it_ovr(const ADC_TypeDef *inst)
{
  return ((inst->IER & ADC_ISR_OVR) != 0u) ? 1u : 0u;
}

static inline void w4_adc_set_seq_len(ADC_TypeDef *inst, uint32_t len)
{
  (void)inst;
  g_w4.adc_last_seq_len = len;
}

/* Local backend registration/notification stubs (macro-hooked -> zero global exports) */
static int g_w4_dummy_dev;

static os_result w4_adcs_reg(const os_device_desc *d, os_adc_stream_backend *b)
{
  (void)d;
  if (b != NULL)
    {
      __atomic_store_n(&b->owner,
                       (os_adc_stream_dev *)&g_w4_dummy_dev,
                       __ATOMIC_RELEASE);
    }
  return OS_RESULT_OK;
}
static void w4_adcs_notify_half(os_adc_stream_dev *d, bool second)
{
  (void)d;
  if (g_w4.adcs_half_calls < 16u)
    {
      g_w4.adcs_half_log[g_w4.adcs_half_calls] = second;
    }
  g_w4.adcs_half_calls++;
}
static void w4_adcs_notify_err(os_adc_stream_dev *d, uint32_t flags)
{
  (void)d;
  g_w4.adcs_err_calls++;
  g_w4.adcs_last_err = flags;
}
static os_result w4_timer_reg(const os_device_desc *d, os_timer_backend *b)
{
  (void)d; (void)b;
  return OS_RESULT_OK;
}
static void w4_timer_notify_expire(os_timer_backend *b, bool stopped)
{
  (void)b;
  g_w4.timer_expire_calls++;
  g_w4.timer_last_oneshot_stopped = stopped;
}
static void w4_timer_notify_overflow(os_timer_backend *b, uint64_t raw_cnt)
{
  (void)b;
  g_w4.timer_overflow_calls++;
  g_w4.timer_last_ovr_cnt = raw_cnt;
}
static void w4_timer_notify_capture(os_timer_backend *b,
                                    const os_timer_capture_sample *s,
                                    bool ovr)
{
  (void)b;
  g_w4.timer_capture_calls++;
  g_w4.timer_last_cap = *s;
  g_w4.timer_last_cap_ovr = ovr;
}
static void w4_timer_notify_overcapture(os_timer_backend *b)
{
  (void)b;
  g_w4.timer_overcapture_calls++;
}
static os_result w4_pwm_reg(const os_device_desc *d, os_pwm_backend *b)
{
  (void)d;
  if (b != NULL)
    {
      __atomic_store_n(&b->owner,
                       (os_pwm_dev *)&g_w4_dummy_dev,
                       __ATOMIC_RELEASE);
    }
  return OS_RESULT_OK;
}

/* ==================== Symbol Prefixing (Zero Link Collisions) ==================== */
#define stm32h7_adc_driver               w4_stm32h7_adc_driver
#define stm32h7_adc_ch_driver            w4_stm32h7_adc_ch_driver
#define stm32h7_adc_stream_driver        w4_stm32h7_adc_stream_driver
#define stm32h7_dac_driver               w4_stm32h7_dac_driver
#define stm32h7_tim_driver               w4_stm32h7_tim_driver
#define stm32h7_timer_driver             w4_stm32h7_timer_driver
#define stm32h7_pwm_driver               w4_stm32h7_pwm_driver

#define stm32h7_adc_instance_for_number  w4_adc_instance_for_number
#define stm32h7_adc_validate_base_cfg    w4_adc_validate_base_cfg
#define stm32h7_adc_hw_channels_valid    w4_adc_hw_channels_valid
#define stm32h7_adc_stop_conversion_hw   w4_adc_stop_conversion_hw
#define stm32h7_adc_disable_hw           w4_adc_disable_hw
#define stm32h7_adc_enable_hw            w4_adc_enable_hw
#define stm32h7_adc_init_hal             w4_adc_init_hal
#define stm32h7_adc_calibrate_hw         w4_adc_calibrate_hw
#define stm32h7_adc_config_channels_hw   w4_adc_config_channels_hw
#define stm32h7_adc_irq_register         w4_adc_irq_register
#define stm32h7_adc_irq_unregister       w4_adc_irq_unregister

#define stm32h7_tim_find_by_device       w4_tim_find_by_device
#define stm32h7_tim_get_clk_hz           w4_tim_get_clk_hz
#define stm32h7_tim_get_instance_number  w4_tim_get_instance_number
#define stm32h7_tim_is_period_mutable    w4_tim_is_period_mutable
#define stm32h7_tim_is_trgo_update       w4_tim_is_trgo_update
#define stm32h7_tim_max_channels         w4_tim_max_channels
#define stm32h7_tim_claim_channel        w4_tim_claim_channel
#define stm32h7_tim_release_channel      w4_tim_release_channel
#define stm32h7_tim_claim_trgo           w4_tim_claim_trgo
#define stm32h7_tim_release_trgo         w4_tim_release_trgo
#define stm32h7_tim_open_ref             w4_tim_open_ref
#define stm32h7_tim_close_ref            w4_tim_close_ref
#define stm32h7_tim_channel_start_pwm    w4_tim_channel_start_pwm
#define stm32h7_tim_channel_stop_pwm     w4_tim_channel_stop_pwm
#define stm32h7_tim_channel_clamp_idle   w4_tim_channel_clamp_idle
#define stm32h7_tim_set_ccr              w4_tim_set_ccr
#define stm32h7_tim_set_period_and_ccr   w4_tim_set_period_and_ccr
#define stm32h7_tim_get_timing           w4_tim_get_timing
#define stm32h7_tim_trgo_start           w4_tim_trgo_start
#define stm32h7_tim_trgo_stop            w4_tim_trgo_stop

/* Hook runtime, DMA, HAL, LL, and backend APIs */
#define __DSB()                                 w4_dsb()
#define stm32h7_tim_clock_hz                    w4_tim_clock_hz
#define os_device_dma_reserve                   w4_dma_reserve
#define os_device_dma_token                     w4_dma_token
#define os_device_dma_release                   w4_dma_release
#define os_dma_resolve_range                    w4_dma_resolve_range
#define os_dma_alloc                            w4_dma_alloc
#define os_dma_free                             w4_dma_free
#define os_dma_sync_range                       w4_dma_sync_range
#define stm32h7_dma_start_oneshot_u16           w4_dma_start_oneshot_u16
#define stm32h7_dma_start_oneshot_u32           w4_dma_start_oneshot_u32
#define stm32h7_dma_start_circular_rx_u16       w4_dma_start_circ_rx_u16
#define stm32h7_dma_start_circular_tx_u16       w4_dma_start_circ_tx_u16
#define stm32h7_dma_start_circular_tx_u32       w4_dma_start_circ_tx_u32
#define stm32h7_dma_stop_sync                   w4_dma_stop_sync
#define stm32h7_dma_get_ndtr                    w4_dma_get_ndtr
#define stm32h7_dma_is_drain_pending            w4_dma_is_drain_pending
#define stm32h7_dma_is_faulted                  w4_dma_is_faulted
#define stm32h7_dma_is_event_stale              w4_dma_is_event_stale
#define stm32h7_dma_pair_status                 w4_dma_pair_status
#define os_adc_backend_is_cancelled             w4_adc_is_cancelled

#define HAL_ADC_Init                            w4_hal_adc_init
#define HAL_ADC_DeInit                          w4_hal_adc_deinit
#define HAL_ADC_ConfigChannel                   w4_hal_adc_cfg_ch
#define HAL_ADCEx_Calibration_Start             w4_hal_adc_cal
#define LL_ADC_REG_StartConversion              w4_adc_reg_start
#define LL_ADC_REG_StopConversion               w4_adc_reg_stop
#define LL_ADC_REG_IsStopConversionOngoing      w4_adc_is_stop_ongoing
#define LL_ADC_Disable                          w4_adc_disable
#define LL_ADC_IsDisableOngoing                 w4_adc_is_disable_ongoing
#define LL_ADC_DisableIT_OVR                    w4_adc_disable_it_ovr
#define LL_ADC_IsEnabledIT_EOC                  w4_adc_is_it_eoc
#define LL_ADC_IsEnabledIT_OVR                  w4_adc_is_it_ovr
#define LL_ADC_REG_SetSequencerLength           w4_adc_set_seq_len

#define HAL_TIM_Base_Init                       w4_hal_tim_base_init
#define HAL_TIM_Base_DeInit                     w4_hal_tim_base_deinit
#define HAL_TIMEx_MasterConfigSynchronization   w4_hal_tim_master_cfg
#define HAL_TIM_Encoder_Init                    w4_hal_tim_enc_init
#define HAL_TIM_Encoder_DeInit                  w4_hal_tim_enc_deinit
#define HAL_TIM_Encoder_Start                   w4_hal_tim_enc_start
#define HAL_TIM_Encoder_Stop                    w4_hal_tim_enc_stop
#define HAL_TIM_IC_Init                         w4_hal_tim_ic_init
#define HAL_TIM_IC_DeInit                       w4_hal_tim_ic_deinit
#define HAL_TIM_IC_ConfigChannel                w4_hal_tim_ic_cfg
#define HAL_TIM_SlaveConfigSynchro              w4_hal_tim_slave_cfg
#define HAL_TIM_IC_Start                        w4_hal_tim_ic_start
#define HAL_TIM_IC_Start_IT                     w4_hal_tim_ic_start_it
#define HAL_TIM_IC_Stop                         w4_hal_tim_ic_stop
#define HAL_TIM_IC_Stop_IT                      w4_hal_tim_ic_stop_it

#define os_adc_stream_register_device           w4_adcs_reg
#define os_adc_stream_backend_notify_half       w4_adcs_notify_half
#define os_adc_stream_backend_notify_error      w4_adcs_notify_err
#define os_timer_register_device                w4_timer_reg
#define os_timer_hw_notify_expire               w4_timer_notify_expire
#define os_timer_hw_notify_overflow             w4_timer_notify_overflow
#define os_timer_hw_notify_capture              w4_timer_notify_capture
#define os_timer_hw_notify_overcapture          w4_timer_notify_overcapture
#define os_pwm_register_device                  w4_pwm_reg

/* Host64 priv_storage expansion for stm32h7_adc_stream_hw (mock_hal/arch/chip/stm32h7_adc.h frozen) */
#define stm32h7_adc_stream_priv_storage w4_adc_stream_priv_storage_arm32
#include <arch/chip/stm32h7_adc.h>
#undef stm32h7_adc_stream_priv_storage
typedef struct stm32h7_adc_stream_priv_storage
{
  _Alignas(8) uint8_t opaque[384];
} stm32h7_adc_stream_priv_storage;

/* Include all 6 real Wave 4 driver C translation units */
#include <stm32h7_tim.c>
#include <stm32h7_pwm.c>
#include <stm32h7_timer.c>
#include <stm32h7_adc.c>
#include <stm32h7_adc_stream.c>
#include <stm32h7_dac.c>

/* ==================== Helper Builders ==================== */
static void w4_reset_adc_irq_buses(void)
{
  memset(&g_adc12_irq_bus, 0, sizeof(g_adc12_irq_bus));
  (void)nxmutex_init(&g_adc12_irq_bus.reg_lock);
  spin_lock_init(&g_adc12_irq_bus.lock);
  g_adc12_irq_bus.listener.on_irq = on_adc12_shared_irq;
  g_adc12_irq_bus.irqn            = ADC_IRQn;

  memset(&g_adc3_irq_bus, 0, sizeof(g_adc3_irq_bus));
  (void)nxmutex_init(&g_adc3_irq_bus.reg_lock);
  spin_lock_init(&g_adc3_irq_bus.lock);
  g_adc3_irq_bus.listener.on_irq = on_adc3_irq;
  g_adc3_irq_bus.irqn            = ADC3_IRQn;
}

static void w4_destroy_adc_irq_buses(void)
{
  nxmutex_destroy(&g_adc12_irq_bus.reg_lock);
  nxmutex_destroy(&g_adc3_irq_bus.reg_lock);
}

typedef struct w4_spurious_post_ctx
{
  stm32h7_adc_ctrl *ctrl;
  volatile bool     spurious_posted;
  volatile bool     real_posted;
} w4_spurious_post_ctx;

static void w4_spurious_post_worker(void *arg)
{
  w4_spurious_post_ctx *ctx = (w4_spurious_post_ctx *)arg;
  irqstate_t flags;

  /* 1. Post a stale/spurious abort wakeup WITHOUT setting xfer_done or abort_requested */
  h7_sleep_ms(3u);
  __atomic_store_n(&ctx->spurious_posted, true, __ATOMIC_RELEASE);
  (void)nxsem_post(&ctx->ctrl->done_sem);

  /* 2. Wait briefly, then signal the real transfer completion */
  h7_sleep_ms(6u);
  flags = spin_lock_irqsave(&ctx->ctrl->isr_lock);
  ctx->ctrl->xfer_done  = true;
  ctx->ctrl->xfer_error = false;
  spin_unlock_irqrestore(&ctx->ctrl->isr_lock, flags);
  __atomic_store_n(&ctx->real_posted, true, __ATOMIC_RELEASE);
  (void)nxsem_post(&ctx->ctrl->done_sem);
}

/* ==================== 1. ADC-P1-1: Spurious Abort Sem Post Absorbed ==================== */
static int test_w4_adc_p1_1_wait_xfer_done_absorbs_spurious_post(void)
{
  static _Alignas(32) stm32h7_adc_ctrl ctrl;
  static stm32h7_adc_ch_hw ch;
  static struct stm32h7_adc_driver_config cfg;
  w4_spurious_post_ctx ctx;
  h7_thread worker;
  bool aborted = false;
  bool done = false;
  bool err = false;
  os_result rc;

  w4_env_reset();
  memset(&ctrl, 0, sizeof(ctrl));
  memset(&ch, 0, sizeof(ch));
  memset(&cfg, 0, sizeof(cfg));

  cfg.instance = ADC1;
  ctrl.cfg     = &cfg;
  spin_lock_init(&ctrl.isr_lock);
  TEST_CHECK(nxsem_init(&ctrl.done_sem, 0, 0) == 0);

  /* Seed an extra stale post before wait + a delayed spurious post mid-wait */
  (void)nxsem_post(&ctrl.done_sem);
  memset(&ctx, 0, sizeof(ctx));
  ctx.ctrl = &ctrl;
  TEST_CHECK(h7_thread_start(&worker, w4_spurious_post_worker, &ctx));

  rc = adc_wait_xfer_done(&ctrl, &ch, OS_DEADLINE_MS(200), false,
                          &aborted, &done, &err);
  h7_thread_join(&worker);

  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(done && !aborted && !err);
  TEST_CHECK(__atomic_load_n(&ctx.spurious_posted, __ATOMIC_ACQUIRE));
  TEST_CHECK(__atomic_load_n(&ctx.real_posted, __ATOMIC_ACQUIRE));

  /* Active cancellation via os_adc_backend_is_cancelled() sets *out_aborted */
  ctrl.xfer_done = false;
  g_w4.adc_cancelled = true;
  (void)nxsem_post(&ctrl.done_sem);
  rc = adc_wait_xfer_done(&ctrl, &ch, OS_DEADLINE_MS(50), true,
                          &aborted, &done, &err);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(aborted && !done);
  g_w4.adc_cancelled = false;

  /* Real timeout with no completion returns OS_TIMEOUT */
  ctrl.xfer_done = false;
  rc = adc_wait_xfer_done(&ctrl, &ch, OS_DEADLINE_MS(10), true,
                          &aborted, &done, &err);
  TEST_CHECK(rc.code == OS_TIMEOUT);
  TEST_CHECK(!done && !aborted);

  nxsem_destroy(&ctrl.done_sem);
  return 0;
}

/* ==================== 2. ADC-P1-2 + G1-P1-6: Persistent 32 B Scratch & BDMA ==================== */
static int test_w4_adc_p1_2_persistent_dma_scratch_and_bdma(void)
{
  static _Alignas(32) stm32h7_adc_priv_storage ctrl_priv;
  static stm32h7_adc_ch_priv_storage ch_priv;
  static struct stm32h7_adc_driver_config ctrl_cfg;
  static struct stm32h7_adc_ch_driver_config ch_cfg;
  static stm32h7_adc_hw_channel hw_chs[4];
  static struct stm32h7_dma_route_hw_config dma_cfg;
  static os_resource dma_res;
  static os_adc_family_config_t fam_cfg;
  static os_device_desc ctrl_dev;
  static os_device_desc ch_dev;
  int32_t out[4];
  stm32h7_adc_ctrl *ctrl;
  stm32h7_adc_ch_hw *ch;
  os_result rc;
  uint32_t i;

  /* --- Part A: ADC1 DMA1 reachable priv scratch (zero alloc, pre+post INVALIDATE) --- */
  w4_env_reset();
  w4_reset_adc_irq_buses();
  memset(&ctrl_priv, 0, sizeof(ctrl_priv));
  memset(&ch_priv, 0, sizeof(ch_priv));
  memset(&ctrl_cfg, 0, sizeof(ctrl_cfg));
  memset(&ch_cfg, 0, sizeof(ch_cfg));
  memset(hw_chs, 0, sizeof(hw_chs));
  memset(&dma_cfg, 0, sizeof(dma_cfg));
  memset(&dma_res, 0, sizeof(dma_res));
  memset(&fam_cfg, 0, sizeof(fam_cfg));
  memset(&ctrl_dev, 0, sizeof(ctrl_dev));
  memset(&ch_dev, 0, sizeof(ch_dev));

  dma_cfg.master_id    = STM32H7_DMA1_MASTER_ID;
  dma_cfg.request      = DMA_REQUEST_ADC1;
  dma_cfg.irq_priority = 10u;
  dma_cfg.is_bdma      = false;
  dma_res.kind        = OS_RESOURCE_DMA;
  dma_res.config      = (uint8_t *)&dma_cfg;
  dma_res.config_size = sizeof(dma_cfg);

  ctrl_cfg.instance        = ADC1;
  ctrl_cfg.instance_number = 1u;
  ctrl_cfg.vref_uv         = 3300000u;
  ctrl_cfg.irqn            = ADC_IRQn;
  ctrl_cfg.irq_priority    = 10u;
  ctrl_cfg.resolution_bits = 16u;
  ctrl_cfg.transport_mode  = OS_TRANSPORT_DMA;

  ctrl_dev.name           = "adc1";
  ctrl_dev.driver         = &stm32h7_adc_driver;
  ctrl_dev.hw_config      = (uint8_t *)&ctrl_cfg;
  ctrl_dev.resources      = &dma_res;
  ctrl_dev.resource_count = 1u;
  ctrl_dev.drv_priv       = (uintptr_t)&ctrl_priv;

  rc = stm32h7_adc_driver_probe(&ctrl_dev, &ctrl_cfg);
  TEST_CHECK(rc.code == OS_OK);
  ctrl_dev.state = OS_DEVICE_STATE_READY;
  /* G1-P2-6: parent probe does NOT call manual os_device_clock_disable */
  TEST_CHECK(g_h7_mock.clk_disable_calls == 0u);

  for (i = 0u; i < 4u; i++)
    {
      hw_chs[i].channel_number  = (uint8_t)(i + 1u);
      hw_chs[i].sample_time_idx = 2u;
    }
  ch_cfg.parent_adc    = &ctrl_dev;
  ch_cfg.channels      = hw_chs;
  ch_cfg.channel_count = 4u;

  fam_cfg.resolution_bits     = 16u;
  fam_cfg.group_channel_count = 4u;
  fam_cfg.input_mode          = OS_ADC_INPUT_SINGLE_ENDED;
  fam_cfg.internal_kind       = OS_ADC_INTERNAL_NONE;
  fam_cfg.full_scale_code     = 65535u;
  fam_cfg.vref_uv             = 3300000u;

  ch_dev.name          = "adc1_ch";
  ch_dev.family        = OS_FAMILY_ADC;
  ch_dev.driver        = &stm32h7_adc_ch_driver;
  ch_dev.family_config = (uint8_t *)&fam_cfg;
  ch_dev.drv_priv      = (uintptr_t)&ch_priv;

  rc = stm32h7_adc_ch_driver_probe(&ch_dev, &ch_cfg);
  TEST_CHECK(rc.code == OS_OK);

  ctrl = (stm32h7_adc_ctrl *)(uintptr_t)ctrl_dev.drv_priv;
  ch   = (stm32h7_adc_ch_hw *)(uintptr_t)ch_dev.drv_priv;

  g_w4.resolve_fail = false;
  rc = adc_ch_open(&ch->backend);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_w4.alloc_calls == 0u);
  TEST_CHECK(ctrl->dma_scratch_cpu == ctrl->dma_scratch);
  TEST_CHECK(!ctrl->dma_scratch_heap);
  TEST_CHECK(g_w4.sync_clean_inv_calls == 1u);

  g_w4.dma_auto_complete = true;
  for (i = 0u; i < 4u; i++)
    {
      uint32_t j;
      int idx_pre = -1;
      int idx_start = -1;
      int idx_post = -1;

      g_w4.log_len = 0u;
      g_w4.dma_fill_base = (uint16_t)(1000u + i * 10u);
      memset(out, 0, sizeof(out));
      rc = adc_ch_sample(&ch->backend, out, 4u, OS_DEADLINE_MS(50));
      TEST_CHECK(rc.code == OS_OK);
      TEST_CHECK(out[0] == g_w4.dma_fill_base && out[3] == g_w4.dma_fill_base + 3u);

      /* Must see pre-DMA INVALIDATE -> DMA_START -> post-DMA INVALIDATE */
      for (j = 0u; j < g_w4.log_len; j++)
        {
          if (g_w4.log[j].ev == W4_EV_SYNC_INV && idx_start < 0)
            {
              idx_pre = (int)j;
            }
          else if (g_w4.log[j].ev == W4_EV_DMA_START && idx_start < 0)
            {
              idx_start = (int)j;
            }
          else if (g_w4.log[j].ev == W4_EV_SYNC_INV && idx_start >= 0)
            {
              idx_post = (int)j;
            }
        }
      TEST_CHECK(idx_pre >= 0 && idx_start > idx_pre && idx_post > idx_start);
      TEST_CHECK(g_w4.log[idx_pre].len == 32u);
      TEST_CHECK(g_w4.log[idx_post].len == 32u);
    }
  TEST_CHECK(g_w4.alloc_calls == 0u);
  TEST_CHECK(g_w4.free_calls == 0u);

  /* H-C1: Transient OS_BUSY (DRAIN_PENDING) returns OS_BUSY WITHOUT latching
   * ctrl->hw_faulted, so once DMA drains, close/re-open/sample/close succeed!
   */
  g_w4.dma_drain_pending = true;
  rc = adc_ch_sample(&ch->backend, out, 4u, OS_DEADLINE_MS(50));
  TEST_CHECK(rc.code == OS_BUSY);
  TEST_CHECK(!ctrl->hw_faulted);

  rc = adc_ch_close(&ch->backend, OS_DEADLINE_MS(50));
  TEST_CHECK(rc.code == OS_BUSY);
  TEST_CHECK(ch->is_open);
  TEST_CHECK(ctrl->open_refcount == 1u);
  TEST_CHECK(!ctrl->hw_faulted);
  TEST_CHECK(g_w4.adc_deinit_calls == 0u);

  /* Once DMA drains, close completes cleanly and subsequent open/sample/close succeed */
  g_w4.dma_drain_pending = false;
  rc = adc_ch_close(&ch->backend, OS_DEADLINE_MS(50));
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(!ch->is_open);
  TEST_CHECK(ctrl->open_refcount == 0u);
  TEST_CHECK(!ctrl->hw_faulted);
  TEST_CHECK(g_w4.adc_deinit_calls == 1u);
  TEST_CHECK(!ctrl->calibrated);

  TEST_CHECK(adc_ch_open(&ch->backend).code == OS_OK);
  g_w4.dma_fill_base = 3000u;
  TEST_CHECK(adc_ch_sample(&ch->backend, out, 4u, OS_DEADLINE_MS(50)).code == OS_OK);
  TEST_CHECK(out[0] == 3000u && out[3] == 3003u);

  /* Permanent OS_IO_ERROR (DMA FAULT) latches ctrl->hw_faulted = true */
  g_w4.dma_faulted = true;
  rc = adc_ch_close(&ch->backend, OS_DEADLINE_MS(50));
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(ch->is_open);
  TEST_CHECK(ctrl->open_refcount == 1u);
  TEST_CHECK(ctrl->hw_faulted);
  TEST_CHECK(g_w4.adc_deinit_calls == 1u);
  TEST_CHECK(adc_ch_sample(&ch->backend, out, 4u, OS_DEADLINE_MS(50)).code == OS_IO_ERROR);

  /* Retry close once DMA fault clears -> DeInit completes, but open stays gated */
  g_w4.dma_faulted = false;
  rc = adc_ch_close(&ch->backend, OS_DEADLINE_MS(50));
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(!ch->is_open);
  TEST_CHECK(ctrl->open_refcount == 0u);
  TEST_CHECK(g_w4.free_calls == 0u);
  TEST_CHECK(g_w4.adc_deinit_calls == 2u);
  TEST_CHECK(!ctrl->calibrated);
  TEST_CHECK(adc_ch_open(&ch->backend).code == OS_IO_ERROR);

  /* --- Part B: ADC3 BDMA unreachable priv -> 1 persistent heap alloc on open, free on close --- */
  nxmutex_destroy(&ctrl->bus_lock);
  nxsem_destroy(&ctrl->done_sem);
  w4_destroy_adc_irq_buses();

  w4_env_reset();
  w4_reset_adc_irq_buses();
  memset(&ctrl_priv, 0, sizeof(ctrl_priv));
  memset(&ch_priv, 0, sizeof(ch_priv));
  dma_cfg.master_id = STM32H7_BDMA_MASTER_ID;
  dma_cfg.request   = BDMA_REQUEST_ADC3;
  dma_cfg.is_bdma   = true;
  ctrl_cfg.instance        = ADC3;
  ctrl_cfg.instance_number = 3u;
  ctrl_cfg.irqn            = ADC3_IRQn;
  ctrl_cfg.resolution_bits = 12u;
  ctrl_cfg.is_adc3_v90     = false;
  fam_cfg.resolution_bits  = 12u;
  fam_cfg.full_scale_code  = 4095u;

  ctrl_dev.state = OS_DEVICE_STATE_UNPROBED;
  TEST_CHECK(stm32h7_adc_driver_probe(&ctrl_dev, &ctrl_cfg).code == OS_OK);
  /* FAILED controller (post-probe rollback with in_use=true) must be rejected */
  ctrl_dev.state = OS_DEVICE_STATE_FAILED;
  TEST_CHECK(adc_ctrl_find_by_device(&ctrl_dev) == NULL);
  TEST_CHECK(stm32h7_adc_ch_driver_probe(&ch_dev, &ch_cfg).code == OS_DEPENDENCY_FAILED);
  ctrl_dev.state = OS_DEVICE_STATE_READY;
  TEST_CHECK(stm32h7_adc_ch_driver_probe(&ch_dev, &ch_cfg).code == OS_OK);
  ctrl = (stm32h7_adc_ctrl *)(uintptr_t)ctrl_dev.drv_priv;
  ch   = (stm32h7_adc_ch_hw *)(uintptr_t)ch_dev.drv_priv;

  g_w4.resolve_fail = true;
  TEST_CHECK(adc_ch_open(&ch->backend).code == OS_OK);
  TEST_CHECK(g_w4.alloc_calls == 1u);
  TEST_CHECK(g_w4.last_alloc_master == STM32H7_BDMA_MASTER_ID);
  TEST_CHECK(g_w4.last_alloc_bytes == 32u);
  TEST_CHECK(g_w4.last_alloc_align == 32u);
  TEST_CHECK(ctrl->dma_scratch_heap);
  TEST_CHECK(ctrl->dma_scratch_cpu == g_w4.heap_buf);
  TEST_CHECK(g_w4.sync_clean_inv_calls == 1u);

  /* Poison embedded priv scratch to prove we read from dma_scratch_cpu, NOT dma_scratch */
  memset(ctrl->dma_scratch, 0xAA, sizeof(ctrl->dma_scratch));
  g_w4.dma_auto_complete = true;
  g_w4.dma_fill_base = 2345u;
  TEST_CHECK(adc_ch_sample(&ch->backend, out, 4u, OS_DEADLINE_MS(50)).code == OS_OK);
  TEST_CHECK(out[0] == 2345u && out[3] == 2348u);
  TEST_CHECK(g_w4.alloc_calls == 1u); /* Zero hot-path allocation! */
  TEST_CHECK(g_w4.sync_inv_calls == 2u); /* Pre + post invalidate */

  TEST_CHECK(adc_ch_sample(&ch->backend, out, 4u, OS_DEADLINE_MS(50)).code == OS_OK);
  TEST_CHECK(g_w4.alloc_calls == 1u);
  TEST_CHECK(g_w4.sync_inv_calls == 4u);

  TEST_CHECK(adc_ch_close(&ch->backend, OS_DEADLINE_MS(50)).code == OS_OK);
  TEST_CHECK(g_w4.free_calls == 1u);
  TEST_CHECK(!ctrl->dma_scratch_heap);
  TEST_CHECK(ctrl->dma_scratch_cpu == NULL);

  nxmutex_destroy(&ctrl->bus_lock);
  nxsem_destroy(&ctrl->done_sem);
  w4_destroy_adc_irq_buses();
  return 0;
}

/* ==================== 3. ADC-P1-3 + ADC-P2-1/2/3 + ADC-P3-3 ==================== */
static int test_w4_adc_teardown_floor_and_p2_checks(void)
{
  static _Alignas(32) stm32h7_adc_priv_storage ctrl_priv;
  static stm32h7_adc_ch_priv_storage ch_priv;
  static struct stm32h7_adc_driver_config ctrl_cfg;
  static struct stm32h7_adc_ch_driver_config ch_cfg;
  static stm32h7_adc_hw_channel hw_ch;
  static os_adc_family_config_t fam_cfg;
  static os_device_desc ctrl_dev;
  static os_device_desc ch_dev;
  stm32h7_adc_ctrl *ctrl;
  stm32h7_adc_ch_hw *ch;
  int32_t raw = 0;
  int32_t temp_mc = 0;
  os_result rc;

  w4_env_reset();

  /* ADC-P1-3: OS_DEADLINE_IMMEDIATE must NOT abort on iteration 1 during ADSTP/ADDIS */
  ADC1->conv_ongoing = true;
  g_w4.adc_stop_busy_polls = 4u;
  rc = stm32h7_adc_stop_conversion_hw(ADC1, OS_DEADLINE_IMMEDIATE);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_w4.adc_stop_poll_seen >= 4u);

  ADC1->enabled = true;
  g_w4.adc_dis_busy_polls = 4u;
  rc = stm32h7_adc_disable_hw(ADC1, OS_DEADLINE_IMMEDIATE);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_w4.adc_dis_poll_seen >= 4u);

  /* ADC-R1-P3-1: non-zero already-expired teardown deadline also gets 10 ms floor */
  {
    uint64_t now_ns = os_typed_now_ns();
    os_deadline expired_dl;

    expired_dl.monotonic_ns = (now_ns > 1u) ? (now_ns - 1u) : 1u;
    TEST_CHECK(expired_dl.monotonic_ns != 0u);
    TEST_CHECK(os_typed_deadline_expired(expired_dl));

    ADC1->conv_ongoing = true;
    g_w4.adc_stop_busy_polls = 4u;
    g_w4.adc_stop_poll_seen = 0u;
    rc = stm32h7_adc_stop_conversion_hw(ADC1, expired_dl);
    TEST_CHECK(rc.code == OS_OK);
    TEST_CHECK(g_w4.adc_stop_poll_seen >= 4u);

    ADC1->enabled = true;
    g_w4.adc_dis_busy_polls = 4u;
    g_w4.adc_dis_poll_seen = 0u;
    rc = stm32h7_adc_disable_hw(ADC1, expired_dl);
    TEST_CHECK(rc.code == OS_OK);
    TEST_CHECK(g_w4.adc_dis_poll_seen >= 4u);
  }

  /* ADC-P2-3: Gate-6 rejects wrong irqn, invalid priority, invalid vref */
  memset(&ctrl_priv, 0, sizeof(ctrl_priv));
  memset(&ctrl_cfg, 0, sizeof(ctrl_cfg));
  memset(&ctrl_dev, 0, sizeof(ctrl_dev));
  ctrl_cfg.instance        = ADC3;
  ctrl_cfg.instance_number = 3u;
  ctrl_cfg.vref_uv         = 3300000u;
  ctrl_cfg.irqn            = ADC_IRQn; /* wrong for ADC3! */
  ctrl_cfg.irq_priority    = 10u;
  ctrl_cfg.resolution_bits = 16u;
  ctrl_cfg.transport_mode  = OS_TRANSPORT_POLL;
  ctrl_dev.name            = "adc3";
  ctrl_dev.driver          = &stm32h7_adc_driver;
  ctrl_dev.hw_config       = (uint8_t *)&ctrl_cfg;
  ctrl_dev.drv_priv        = (uintptr_t)&ctrl_priv;

  TEST_CHECK(stm32h7_adc_driver_probe(&ctrl_dev, &ctrl_cfg).code != OS_OK);

  ctrl_cfg.irqn         = ADC3_IRQn;
  ctrl_cfg.irq_priority = 16u; /* out of 4-bit NVIC range */
  TEST_CHECK(stm32h7_adc_driver_probe(&ctrl_dev, &ctrl_cfg).code != OS_OK);

  ctrl_cfg.irq_priority = 10u;
  /* P1-2: forged non-NONE family or non-NULL family_config rejected with OS_TYPE_MISMATCH */
  {
    uint32_t dummy_fam = 0xDEADBEEFu;
    ctrl_dev.family = OS_FAMILY_UART;
    TEST_CHECK(stm32h7_adc_driver_probe(&ctrl_dev, &ctrl_cfg).code == OS_TYPE_MISMATCH);
    ctrl_dev.family = OS_FAMILY_NONE;
    ctrl_dev.family_config = (uint8_t *)&dummy_fam;
    TEST_CHECK(stm32h7_adc_driver_probe(&ctrl_dev, &ctrl_cfg).code == OS_TYPE_MISMATCH);
    ctrl_dev.family_config = NULL;
  }
  TEST_CHECK(stm32h7_adc_driver_probe(&ctrl_dev, &ctrl_cfg).code == OS_OK);
  ctrl_dev.state = OS_DEVICE_STATE_READY;
  ctrl = (stm32h7_adc_ctrl *)(uintptr_t)ctrl_dev.drv_priv;

  /* ADC-P2-1 (TempSensor 26 us stab on ADC3) + ADC-P2-2 (POLL AUTDLY + OVR check) */
  memset(&ch_priv, 0, sizeof(ch_priv));
  memset(&ch_cfg, 0, sizeof(ch_cfg));
  memset(&hw_ch, 0, sizeof(hw_ch));
  memset(&fam_cfg, 0, sizeof(fam_cfg));
  memset(&ch_dev, 0, sizeof(ch_dev));

  hw_ch.channel_number        = 18u;
  hw_ch.sample_time_idx       = 7u;
  hw_ch.internal_kind         = (uint8_t)OS_ADC_INTERNAL_TEMP_SENSOR;
  ch_cfg.parent_adc           = &ctrl_dev;
  ch_cfg.channels             = &hw_ch;
  ch_cfg.channel_count        = 1u;
  fam_cfg.resolution_bits     = 16u;
  fam_cfg.group_channel_count = 1u;
  fam_cfg.input_mode          = OS_ADC_INPUT_SINGLE_ENDED;
  fam_cfg.internal_kind       = OS_ADC_INTERNAL_TEMP_SENSOR;
  fam_cfg.full_scale_code     = 65535u;
  fam_cfg.vref_uv             = 3300000u;
  ch_dev.name          = "adc1_ts";
  ch_dev.family        = OS_FAMILY_ADC;
  ch_dev.driver        = &stm32h7_adc_ch_driver;
  ch_dev.family_config = (uint8_t *)&fam_cfg;
  ch_dev.drv_priv      = (uintptr_t)&ch_priv;

  /* Mismatched fam_cfg rejected by Gate-6 */
  fam_cfg.resolution_bits = 12u;
  TEST_CHECK(stm32h7_adc_ch_driver_probe(&ch_dev, &ch_cfg).code != OS_OK);
  fam_cfg.resolution_bits = 16u;
  TEST_CHECK(stm32h7_adc_ch_driver_probe(&ch_dev, &ch_cfg).code == OS_OK);
  ch = (stm32h7_adc_ch_hw *)(uintptr_t)ch_dev.drv_priv;

  TEST_CHECK(adc_ch_open(&ch->backend).code == OS_OK);
  TEST_CHECK(g_w4.adc_last_auto_wait == ENABLE);

  g_w4.adc_udelay_count = 0u;
  g_w4.adc_poll_auto_eoc = true;
  g_w4.adc_poll_data = 14000u;
  TEST_CHECK(adc_ch_sample(&ch->backend, &raw, 1u, OS_DEADLINE_MS(50)).code == OS_OK);
  TEST_CHECK(raw == 14000u);
  {
    bool saw_ts_stab = false;
    uint32_t i;
    for (i = 0u; i < g_w4.adc_udelay_count; i++)
      {
        if (g_w4.adc_udelay_log[i] >= LL_ADC_DELAY_TEMPSENSOR_STAB_US)
          {
            saw_ts_stab = true;
          }
      }
    TEST_CHECK(saw_ts_stab);
  }

  /* POLL OVR detection */
  g_w4.adc_poll_inject_ovr = true;
  rc = adc_ch_sample(&ch->backend, &raw, 1u, OS_DEADLINE_MS(50));
  TEST_CHECK(rc.code == OS_IO_ERROR);
  g_w4.adc_poll_inject_ovr = false;

  /* ADC-P3-3: vref_uv bounds prevent int64 overflow UB */
  TEST_CHECK(adc_ch_calc_temp_mc(&ch->backend, 14000u, 100000u, &temp_mc).code == OS_INVALID_ARGUMENT);
  TEST_CHECK(adc_ch_calc_temp_mc(&ch->backend, 14000u, UINT32_MAX, &temp_mc).code == OS_INVALID_ARGUMENT);
  TEST_CHECK(adc_ch_calc_temp_mc(&ch->backend, 14000u, 3300000u, &temp_mc).code == OS_OK);
  TEST_CHECK(temp_mc == 80000); /* midpoint of 30 C (12000) and 130 C (16000) */

  TEST_CHECK(adc_ch_close(&ch->backend, OS_DEADLINE_MS(50)).code == OS_OK);
  nxmutex_destroy(&ctrl->bus_lock);
  nxsem_destroy(&ctrl->done_sem);
  return 0;
}

/* ==================== 4. ADCS-P1-1 / ADCS-P1-2 / ADCS-P2-1..4 ==================== */
static int test_w4_adc_stream_p1_and_p2(void)
{
  static stm32h7_tim_priv_storage tim_priv;
  static struct stm32h7_tim_driver_config tim_cfg;
  static os_device_desc tim_dev;
  static stm32h7_adc_stream_priv_storage s_priv;
  static struct stm32h7_adc_stream_driver_config s_cfg;
  static stm32h7_adc_hw_channel hw_chs[2];
  static struct stm32h7_dma_route_hw_config dma_cfg;
  static os_resource dma_res;
  static os_adc_stream_family_config_t fam_cfg;
  static os_device_desc s_dev;
  stm32h7_adc_stream_hw *st;
  uint16_t *ring_ptr = NULL;
  uint32_t ring_samples = 0u;
  os_result rc;

  w4_env_reset();
  w4_reset_adc_irq_buses();
  memset(&tim_priv, 0, sizeof(tim_priv));
  memset(&tim_cfg, 0, sizeof(tim_cfg));
  memset(&tim_dev, 0, sizeof(tim_dev));
  memset(&s_priv, 0, sizeof(s_priv));
  memset(&s_cfg, 0, sizeof(s_cfg));
  memset(hw_chs, 0, sizeof(hw_chs));
  memset(&dma_cfg, 0, sizeof(dma_cfg));
  memset(&dma_res, 0, sizeof(dma_res));
  memset(&fam_cfg, 0, sizeof(fam_cfg));
  memset(&s_dev, 0, sizeof(s_dev));

  /* Probe real TIM6 TRGO host */
  tim_cfg.instance          = TIM6;
  tim_cfg.instance_number   = 6u;
  tim_cfg.initial_period_ns = 100000u;
  tim_cfg.initial_psc       = 199u;
  tim_cfg.initial_arr       = 99u;
  tim_cfg.apb_bus           = 1u;
  tim_cfg.trgo_update       = true;
  tim_dev.name              = "tim6";
  tim_dev.driver            = &stm32h7_tim_driver;
  tim_dev.hw_config         = (uint8_t *)&tim_cfg;
  tim_dev.drv_priv          = (uintptr_t)&tim_priv;
  TEST_CHECK(stm32h7_tim_driver_probe(&tim_dev, &tim_cfg).code == OS_OK);
  tim_dev.state = OS_DEVICE_STATE_READY;

  dma_cfg.master_id    = STM32H7_DMA1_MASTER_ID;
  dma_cfg.request      = DMA_REQUEST_ADC1;
  dma_cfg.irq_priority = 10u;
  dma_res.kind         = OS_RESOURCE_DMA;
  dma_res.config      = (uint8_t *)&dma_cfg;
  dma_res.config_size = sizeof(dma_cfg);

  hw_chs[0].channel_number = 1u;
  hw_chs[0].sample_time_idx = 2u;
  hw_chs[1].channel_number = 2u;
  hw_chs[1].sample_time_idx = 2u;

  s_cfg.instance        = ADC1;
  s_cfg.trigger_tim     = &tim_dev;
  s_cfg.channels        = hw_chs;
  s_cfg.instance_number = 1u;
  s_cfg.extsel          = ADC_EXTERNALTRIG_T1_TRGO; /* ADCS-P2-1: wrong for TIM6! */
  s_cfg.ring_bytes      = 128u;
  s_cfg.channel_count   = 2u;
  s_cfg.irqn            = ADC_IRQn;
  s_cfg.irq_priority    = 10u;
  s_cfg.resolution_bits = 16u;

  fam_cfg.resolution_bits  = 16u;
  fam_cfg.channel_count    = 2u;
  fam_cfg.input_mode       = OS_ADC_INPUT_SINGLE_ENDED;
  fam_cfg.full_scale_code  = 65535u;
  fam_cfg.vref_uv          = 3300000u;
  fam_cfg.actual_sample_hz = 10000u;
  fam_cfg.ring_frames      = 32u;

  s_dev.name           = "adc1_stream";
  s_dev.family         = OS_FAMILY_ADC_STREAM;
  s_dev.driver         = &stm32h7_adc_stream_driver;
  s_dev.hw_config      = (uint8_t *)&s_cfg;
  s_dev.family_config  = (uint8_t *)&fam_cfg;
  s_dev.resources      = &dma_res;
  s_dev.resource_count = 1u;
  s_dev.drv_priv       = (uintptr_t)&s_priv;

  /* ADCS-P2-1: mismatched extsel rejected */
  TEST_CHECK(stm32h7_adc_stream_driver_probe(&s_dev, &s_cfg).code != OS_OK);
  s_cfg.extsel = ADC_EXTERNALTRIG_T6_TRGO;

  /* ADCS-P2-2: uint32_t multiplication wrap rejected (0x80000020 * 2 wraps to 64 samples!) */
  fam_cfg.ring_frames = UINT32_C(0x80000020);
  TEST_CHECK(stm32h7_adc_stream_driver_probe(&s_dev, &s_cfg).code != OS_OK);
  fam_cfg.ring_frames = 32u;

  /* FAILED trigger_tim (post-probe rollback with in_use=true) must be rejected */
  tim_dev.state = OS_DEVICE_STATE_FAILED;
  TEST_CHECK(stm32h7_tim_find_by_device(&tim_dev) == NULL);
  TEST_CHECK(stm32h7_adc_stream_driver_probe(&s_dev, &s_cfg).code == OS_DEPENDENCY_FAILED);
  tim_dev.state = OS_DEVICE_STATE_READY;

  /* Valid probe: session-parked -> zero DMA reserve, zero manual clk_disable */
  TEST_CHECK(stm32h7_adc_stream_driver_probe(&s_dev, &s_cfg).code == OS_OK);
  TEST_CHECK(g_w4.dma_reserve_calls == 0u);
  TEST_CHECK(g_h7_mock.clk_disable_calls == 0u);

  st = (stm32h7_adc_stream_hw *)(uintptr_t)s_dev.drv_priv;
  TEST_CHECK(st->state == ADC_STREAM_CLOSED);

  /* ADCS-P2-3: DMA reserved on open() */
  rc = adc_stream_open(&st->backend, &ring_ptr, &ring_samples);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(st->state == ADC_STREAM_OPENED);
  TEST_CHECK(ring_ptr != NULL && ring_samples == 64u);
  TEST_CHECK(g_w4.dma_reserve_calls == 1u);

  rc = adc_stream_start(&st->backend);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(st->state == ADC_STREAM_RUNNING);
  /* ADCS-P3-3: backend does NOT perform duplicate ring DCache invalidation (core owns rearm) */
  TEST_CHECK(g_w4.sync_inv_calls == 0u);

  /* M4: simultaneous HT|TC orders notifications chronologically by current NDTR half */
  g_w4.adcs_half_calls = 0u;
  g_w4.dma_ndtr = 32u; /* second half active (1..32) -> TC first, then HT */
  on_stream_dma_event(&st->dma_listener, STM32H7_DMA_EV_HT | STM32H7_DMA_EV_TC);
  TEST_CHECK(g_w4.adcs_half_calls == 2u);
  TEST_CHECK(g_w4.adcs_half_log[0] == true && g_w4.adcs_half_log[1] == false);

  g_w4.adcs_half_calls = 0u;
  g_w4.dma_ndtr = 48u; /* first half active (>32) -> HT first, then TC */
  on_stream_dma_event(&st->dma_listener, STM32H7_DMA_EV_HT | STM32H7_DMA_EV_TC);
  TEST_CHECK(g_w4.adcs_half_calls == 2u);
  TEST_CHECK(g_w4.adcs_half_log[0] == false && g_w4.adcs_half_log[1] == true);

  g_w4.adcs_half_calls = 0u;
  g_w4.dma_ndtr = 0u; /* wrap boundary -> HT first, then TC */
  on_stream_dma_event(&st->dma_listener, STM32H7_DMA_EV_HT | STM32H7_DMA_EV_TC);
  TEST_CHECK(g_w4.adcs_half_calls == 2u);
  TEST_CHECK(g_w4.adcs_half_log[0] == false && g_w4.adcs_half_log[1] == true);

  /* ADCS-P1-1: STM32H7_DMA_EV_ERROR immediately disables OVRIE + clears OVR + __DSB() */
  ADC1->IER |= ADC_ISR_OVR;
  ADC1->ISR |= ADC_ISR_OVR;
  g_w4.adc_ovr_it_disable_calls = 0u;
  g_w4.adc_ovr_disabled_before_dsb = false;
  on_stream_dma_event(&st->dma_listener, STM32H7_DMA_EV_ERROR);
  TEST_CHECK((ADC1->IER & ADC_ISR_OVR) == 0u);
  TEST_CHECK((ADC1->ISR & ADC_ISR_OVR) == 0u);
  TEST_CHECK(g_w4.adc_ovr_it_disable_calls == 1u);
  TEST_CHECK(g_w4.adc_ovr_disabled_before_dsb);
  TEST_CHECK(g_w4.adcs_err_calls == 1u);
  TEST_CHECK((g_w4.adcs_last_err & OS_ADC_STREAM_HW_ERROR) != 0u);

  /* ADCS-P1-2 + ADCS-P2-3/4 + v3 fail-closed close/open retry:
   *  - Transient OS_BUSY during close keeps state=OPENED (NOT CLOSED, NOT hw_faulted)
   *    and skips HAL_ADC_DeInit / dma_release / ring release; retry finishes cleanly.
   */
  ADC1->conv_ongoing = true;
  ADC1->enabled = true;
  g_w4.adc_stop_busy_polls = 3u;
  g_w4.adc_dis_busy_polls  = 3u;
  g_w4.adc_deinit_calls    = 0u;
  g_w4.dma_drain_pending   = true;
  rc = adc_stream_close(&st->backend, OS_DEADLINE_IMMEDIATE);
  TEST_CHECK(rc.code == OS_BUSY);
  TEST_CHECK(st->state == ADC_STREAM_OPENED);
  TEST_CHECK(!st->hw_faulted);
  TEST_CHECK(g_w4.adc_stop_poll_seen >= 3u);
  TEST_CHECK(g_w4.adc_dis_poll_seen >= 3u);
  TEST_CHECK(g_w4.adc_deinit_calls == 0u);
  TEST_CHECK(g_w4.dma_release_calls == 0u);

  /* Retry close once DMA drain clears -> transitions to CLOSED cleanly */
  g_w4.dma_drain_pending = false;
  rc = adc_stream_close(&st->backend, OS_DEADLINE_IMMEDIATE);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(st->state == ADC_STREAM_CLOSED);
  TEST_CHECK(!st->calibrated);
  TEST_CHECK(g_w4.adc_deinit_calls == 1u);
  TEST_CHECK(g_w4.dma_release_calls == 1u);

  /* M6: recovery in adc_stream_open() after fail_close hit transient OS_BUSY */
  TEST_CHECK(adc_stream_open(&st->backend, &ring_ptr, &ring_samples).code == OS_OK);
  TEST_CHECK(adc_stream_start(&st->backend).code == OS_OK);
  g_w4.dma_drain_pending = true;
  TEST_CHECK(adc_stream_close(&st->backend, OS_DEADLINE_IMMEDIATE).code == OS_BUSY);
  TEST_CHECK(st->state == ADC_STREAM_OPENED);
  /* While DMA is still draining, open() propagates OS_BUSY cleanly */
  TEST_CHECK(adc_stream_open(&st->backend, &ring_ptr, &ring_samples).code == OS_BUSY);
  TEST_CHECK(st->state == ADC_STREAM_OPENED);
  TEST_CHECK(!st->hw_faulted);
  /* Once DMA drains, open() finishes deferred close and re-opens cleanly */
  g_w4.dma_drain_pending = false;
  {
    uint32_t prev_deinit  = g_w4.adc_deinit_calls;
    uint32_t prev_release = g_w4.dma_release_calls;
    TEST_CHECK(adc_stream_open(&st->backend, &ring_ptr, &ring_samples).code == OS_OK);
    TEST_CHECK(st->state == ADC_STREAM_OPENED);
    TEST_CHECK(ring_ptr != NULL && ring_samples == 64u);
    TEST_CHECK(g_w4.adc_deinit_calls == prev_deinit + 1u);
    TEST_CHECK(g_w4.dma_release_calls == prev_release + 1u);
  }
  TEST_CHECK(adc_stream_close(&st->backend, OS_DEADLINE_IMMEDIATE).code == OS_OK);
  TEST_CHECK(st->state == ADC_STREAM_CLOSED);

  /* Terminal OS_IO_ERROR during close latches hw_faulted, keeps OPENED, and
   * adc_stream_open() reports OS_IO_ERROR ahead of OS_BUSY.
   */
  TEST_CHECK(adc_stream_open(&st->backend, &ring_ptr, &ring_samples).code == OS_OK);
  g_w4.dma_faulted = true;
  rc = adc_stream_shutdown(&st->backend);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(st->state == ADC_STREAM_OPENED);
  TEST_CHECK(st->hw_faulted);
  /* H-8: failed shutdown retains TIM TRGO claim so fresh probe cannot steal wedged TIM6 */
  TEST_CHECK(st->tim != NULL);
  TEST_CHECK(stm32h7_adc_stream_driver_probe(&s_dev, &s_cfg).code == OS_BUSY);
  TEST_CHECK(adc_stream_open(&st->backend, &ring_ptr, &ring_samples).code == OS_IO_ERROR);

  /* H-8: clean shutdown releases TIM TRGO so targeted re-probe succeeds while TIM6 stays live */
  g_w4.dma_faulted = false;
  st->hw_faulted   = false;
  TEST_CHECK(adc_stream_shutdown(&st->backend).code == OS_OK);
  TEST_CHECK(st->state == ADC_STREAM_CLOSED);
  TEST_CHECK(st->tim == NULL);
  TEST_CHECK(stm32h7_adc_stream_driver_probe(&s_dev, &s_cfg).code == OS_OK);
  TEST_CHECK(adc_stream_shutdown(&st->backend).code == OS_OK);
  TEST_CHECK(st->tim == NULL);

  w4_destroy_adc_irq_buses();
  return 0;
}

/* ==================== 5. TIM-P1-1 (H723 TIM23/24) + TIM-P2-1/2 + PWM-P3-2 ==================== */
static int test_w4_tim_and_pwm(void)
{
  static stm32h7_tim_priv_storage tim23_priv;
  static stm32h7_tim_priv_storage tim24_priv;
  static stm32h7_tim_priv_storage tim6_priv;
  static struct stm32h7_tim_driver_config cfg23;
  static struct stm32h7_tim_driver_config cfg24;
  static struct stm32h7_tim_driver_config cfg6;
  static os_device_desc dev23;
  static os_device_desc dev24;
  static os_device_desc dev6;
  static stm32h7_pwm_priv_storage pwm_priv1;
  static stm32h7_pwm_priv_storage pwm_priv2;
  static struct stm32h7_pwm_driver_config pcfg1;
  static struct stm32h7_pwm_driver_config pcfg2;
  static os_pwm_family_config_t pfam;
  static os_device_desc pdev1;
  static os_device_desc pdev2;
  stm32h7_tim_host *t6;
  stm32h7_tim_host *t23;

  w4_env_reset();
  memset(&tim23_priv, 0, sizeof(tim23_priv));
  memset(&tim24_priv, 0, sizeof(tim24_priv));
  memset(&tim6_priv, 0, sizeof(tim6_priv));
  memset(&cfg23, 0, sizeof(cfg23));
  memset(&cfg24, 0, sizeof(cfg24));
  memset(&cfg6, 0, sizeof(cfg6));
  memset(&dev23, 0, sizeof(dev23));
  memset(&dev24, 0, sizeof(dev24));
  memset(&dev6, 0, sizeof(dev6));

  /* Verify mock truly models ST H723 CMSIS T2 bug */
  TEST_CHECK(IS_TIM_COUNTER_MODE_SELECT_INSTANCE(TIM23) == 0);
  TEST_CHECK(IS_TIM_COUNTER_MODE_SELECT_INSTANCE(TIM24) == 0);

  /* TIM-P2-2: wrong APB bus rejected */
  cfg23.instance          = TIM23;
  cfg23.instance_number   = 23u;
  cfg23.initial_period_ns = 1000000u;
  cfg23.initial_psc       = 0u;
  cfg23.initial_arr       = 199999u;
  cfg23.apb_bus           = 2u; /* wrong: TIM23 is APB1! */
  cfg23.is_32bit          = true;
  cfg23.period_mutable    = true;
  dev23.name              = "tim23";
  dev23.driver            = &stm32h7_tim_driver;
  dev23.hw_config         = (uint8_t *)&cfg23;
  dev23.drv_priv          = (uintptr_t)&tim23_priv;
  TEST_CHECK(stm32h7_tim_driver_probe(&dev23, &cfg23).code != OS_OK);

  /* TIM-P1-1: TIM23 & TIM24 get LL_TIM_SetCounterMode(..., UP) on open/arm! */
  cfg23.apb_bus = 1u;
  /* P1-2: forged non-NONE family or non-NULL family_config rejected with OS_TYPE_MISMATCH */
  {
    uint32_t dummy_fam = 0xDEADBEEFu;
    dev23.family = OS_FAMILY_UART;
    TEST_CHECK(stm32h7_tim_driver_probe(&dev23, &cfg23).code == OS_TYPE_MISMATCH);
    dev23.family = OS_FAMILY_NONE;
    dev23.family_config = (uint8_t *)&dummy_fam;
    TEST_CHECK(stm32h7_tim_driver_probe(&dev23, &cfg23).code == OS_TYPE_MISMATCH);
    dev23.family_config = NULL;
  }
  TEST_CHECK(stm32h7_tim_driver_probe(&dev23, &cfg23).code == OS_OK);
  /* Unready/FAILED TIM host rejected even while in_use == true */
  TEST_CHECK(stm32h7_tim_find_by_device(&dev23) == NULL);
  dev23.state = OS_DEVICE_STATE_FAILED;
  TEST_CHECK(stm32h7_tim_find_by_device(&dev23) == NULL);
  dev23.state = OS_DEVICE_STATE_READY;
  t23 = stm32h7_tim_find_by_device(&dev23);
  TEST_CHECK(t23 != NULL);
  g_w4_tim_reg[23].counter_mode = 0xDEADBEEFu;
  TEST_CHECK(stm32h7_tim_open_ref(t23).code == OS_OK);
  TEST_CHECK(g_w4_tim_reg[23].set_counter_mode_calls >= 1u);
  TEST_CHECK(g_w4_tim_reg[23].counter_mode == LL_TIM_COUNTERMODE_UP);

  cfg24 = cfg23;
  cfg24.instance = TIM24;
  cfg24.instance_number = 24u;
  cfg24.period_mutable = false;
  dev24.name = "tim24";
  dev24.driver = &stm32h7_tim_driver;
  dev24.hw_config = (uint8_t *)&cfg24;
  dev24.drv_priv = (uintptr_t)&tim24_priv;
  TEST_CHECK(stm32h7_tim_driver_probe(&dev24, &cfg24).code == OS_OK);
  dev24.state = OS_DEVICE_STATE_READY;
  TEST_CHECK(g_w4_tim_reg[24].set_counter_mode_calls >= 1u);
  g_w4_tim_reg[24].set_counter_mode_calls = 0u;
  g_w4_tim_reg[24].counter_mode = 0xCAFEBABEu;
  stm32h7_tim_set_up_mode(TIM24, true);
  TEST_CHECK(g_w4_tim_reg[24].set_counter_mode_calls == 1u);
  TEST_CHECK(g_w4_tim_reg[24].counter_mode == LL_TIM_COUNTERMODE_UP);

  /* TIM-P2-1: duplicate concurrent trgo_start rejected with OS_BUSY */
  cfg6.instance          = TIM6;
  cfg6.instance_number   = 6u;
  cfg6.initial_period_ns = 100000u;
  cfg6.initial_psc       = 199u;
  cfg6.initial_arr       = 99u;
  cfg6.apb_bus           = 1u;
  cfg6.trgo_update       = true;
  dev6.name              = "tim6";
  dev6.driver            = &stm32h7_tim_driver;
  dev6.hw_config         = (uint8_t *)&cfg6;
  dev6.drv_priv          = (uintptr_t)&tim6_priv;
  TEST_CHECK(stm32h7_tim_driver_probe(&dev6, &cfg6).code == OS_OK);
  dev6.state = OS_DEVICE_STATE_READY;
  t6 = stm32h7_tim_find_by_device(&dev6);
  /* TIM-P2-1: exclusive TRGO claim + duplicate concurrent trgo_start rejected */
  TEST_CHECK(stm32h7_tim_claim_trgo(t6).code == OS_OK);
  TEST_CHECK(stm32h7_tim_claim_trgo(t6).code == OS_BUSY);
  stm32h7_tim_release_trgo(t6);
  TEST_CHECK(stm32h7_tim_claim_trgo(t6).code == OS_OK);
  stm32h7_tim_release_trgo(t6);
  TEST_CHECK(stm32h7_tim_trgo_start(t6).code == OS_OK);
  TEST_CHECK(stm32h7_tim_trgo_start(t6).code == OS_BUSY);
  TEST_CHECK(stm32h7_tim_trgo_stop(t6).code == OS_OK);

  /* TIM-P2-2 + PWM-P3-2: claim_channel uniqueness + period_mutable single-child + no clamp on fail */
  memset(&pwm_priv1, 0, sizeof(pwm_priv1));
  memset(&pwm_priv2, 0, sizeof(pwm_priv2));
  memset(&pcfg1, 0, sizeof(pcfg1));
  memset(&pcfg2, 0, sizeof(pcfg2));
  memset(&pfam, 0, sizeof(pfam));
  memset(&pdev1, 0, sizeof(pdev1));
  memset(&pdev2, 0, sizeof(pdev2));

  pfam.initial_period_ns = 1000000u;
  pfam.initial_duty_ppm  = 500000u;
  pfam.polarity          = OS_PWM_POLARITY_ACTIVE_HIGH;
  pfam.idle_level        = OS_PWM_IDLE_LOW;
  pfam.period_mutable    = true;
  pcfg1.channel          = 1u;
  pdev1.name             = "pwm1";
  pdev1.family           = OS_FAMILY_PWM;
  pdev1.parent           = &dev23;
  pdev1.driver           = &stm32h7_pwm_driver;
  pdev1.family_config    = (uint8_t *)&pfam;
  pdev1.drv_priv         = (uintptr_t)&pwm_priv1;

  /* Invalid duty_ppm > 1_000_000 fails BEFORE clamping hardware pin */
  g_w4_tim_reg[23].clamp_calls = 0u;
  pfam.initial_duty_ppm = 1000001u;
  TEST_CHECK(stm32h7_pwm_driver_probe(&pdev1, &pcfg1).code != OS_OK);
  TEST_CHECK(g_w4_tim_reg[23].clamp_calls == 0u);

  pfam.initial_duty_ppm = 500000u;
  TEST_CHECK(stm32h7_pwm_driver_probe(&pdev1, &pcfg1).code == OS_OK);
  TEST_CHECK(g_w4_tim_reg[23].clamp_calls >= 1u);

  /* Duplicate channel 1 on TIM23 fails with OS_BUSY before clamping */
  g_w4_tim_reg[23].clamp_calls = 0u;
  pcfg2.channel       = 1u;
  pdev2.name          = "pwm2";
  pdev2.family        = OS_FAMILY_PWM;
  pdev2.parent        = &dev23;
  pdev2.driver        = &stm32h7_pwm_driver;
  pdev2.family_config = (uint8_t *)&pfam;
  pdev2.drv_priv      = (uintptr_t)&pwm_priv2;
  TEST_CHECK(stm32h7_pwm_driver_probe(&pdev2, &pcfg2).code == OS_BUSY);
  TEST_CHECK(g_w4_tim_reg[23].clamp_calls == 0u);

  /* Second channel on period_mutable TIM23 fails with OS_CONFIG_CONFLICT before clamping */
  pcfg2.channel = 2u;
  TEST_CHECK(stm32h7_pwm_driver_probe(&pdev2, &pcfg2).code == OS_CONFIG_CONFLICT);
  TEST_CHECK(g_w4_tim_reg[23].clamp_calls == 0u);

  /* H-8: PWM failed shutdown retains TIM channel claim; clean shutdown releases it for re-probe */
  {
    stm32h7_pwm_hw *pwm1 = (stm32h7_pwm_hw *)(uintptr_t)pdev1.drv_priv;
    /* Inject TIM teardown failure (!in_use) -> stm32h7_pwm_shutdown() fails & retains channel claim */
    pwm1->state = PWM_HW_OPENED;
    t23->in_use = false;
    TEST_CHECK(stm32h7_pwm_shutdown(&pwm1->base).code != OS_OK);
    TEST_CHECK(pwm1->tim != NULL);
    t23->in_use = true;
    TEST_CHECK(stm32h7_pwm_driver_probe(&pdev2, &pcfg1).code == OS_BUSY);

    /* Clean shutdown releases TIM23 CH1 so re-probe succeeds while TIM23 stays live */
    TEST_CHECK(stm32h7_pwm_shutdown(&pwm1->base).code == OS_OK);
    TEST_CHECK(pwm1->tim == NULL);
    TEST_CHECK(stm32h7_pwm_driver_probe(&pdev1, &pcfg1).code == OS_OK);
    TEST_CHECK(stm32h7_pwm_shutdown(&pwm1->base).code == OS_OK);
    TEST_CHECK(pwm1->tim == NULL);
  }

  /* Math saturation check: stm32h7_tim_ticks_to_ns saturates to UINT64_MAX */
  TEST_CHECK(stm32h7_tim_ticks_to_ns(UINT64_MAX, 1u) == UINT64_MAX);
  return 0;
}

/* ==================== 6. TIMER-P1-1 (G1-P2-4): PWM_INPUT Simultaneous UIF+CCxIF ==================== */
static int test_w4_timer_p1_1_pwm_input_uif_race(void)
{
  static stm32h7_timer_priv_storage priv;
  static struct stm32h7_timer_driver_config cfg;
  static os_timer_family_config_t fam;
  static struct stm32h7_irq_config irq_cfg;
  static os_resource irq_res;
  static os_device_desc dev;
  stm32h7_timer_hw *st;

  w4_env_reset();
  memset(&priv, 0, sizeof(priv));
  memset(&cfg, 0, sizeof(cfg));
  memset(&fam, 0, sizeof(fam));
  memset(&irq_cfg, 0, sizeof(irq_cfg));
  memset(&irq_res, 0, sizeof(irq_res));
  memset(&dev, 0, sizeof(dev));

  irq_cfg.irqn        = TIM2_IRQn;
  irq_cfg.priority    = 10u;
  irq_res.kind        = OS_RESOURCE_IRQ;
  irq_res.config      = (const uint8_t *)&irq_cfg;
  irq_res.config_size = sizeof(irq_cfg);

  cfg.instance        = TIM2;
  cfg.instance_number = 2u;
  cfg.initial_psc     = 199u; /* 1 MHz tick */
  cfg.initial_arr     = 0xFFFFFFFFu;
  cfg.apb_bus         = 1u;
  cfg.capture_channel = 1u;
  cfg.is_32bit        = true;
  cfg.has_encoder     = true;
  cfg.has_slave_mode  = true;
  cfg.has_trgo        = true;

  fam.mode            = OS_TIMER_MODE_CAPTURE;
  fam.capture_mode    = OS_TIMER_CAPTURE_PWM_INPUT;
  fam.capture_edge    = OS_TIMER_EDGE_RISING;
  fam.capture_tick_hz = 1000000u;
  fam.input_prescaler = 1u;

  dev.name           = "tim2_cap";
  dev.family         = OS_FAMILY_TIMER;
  dev.driver         = &stm32h7_timer_driver;
  dev.hw_config      = (uint8_t *)&cfg;
  dev.family_config  = (uint8_t *)&fam;
  dev.resources      = &irq_res;
  dev.resource_count = 1u;
  dev.drv_priv       = (uintptr_t)&priv;

  TEST_CHECK(stm32h7_timer_probe(&dev, &cfg).code == OS_OK);
  st = (stm32h7_timer_hw *)(uintptr_t)dev.drv_priv;
  TEST_CHECK(stm32h7_timer_open(&st->base).code == OS_OK);
  TEST_CHECK(stm32h7_timer_start(&st->base, OS_TIMER_MODE_CAPTURE, 0u, NULL).code == OS_OK);

  /* First edge syncs PWM_INPUT (no sample emitted yet) */
  g_w4_tim_reg[2].sr_cc[0] = 1u;
  g_w4_tim_reg[2].ccr[0]   = 1000u;
  g_w4_tim_reg[2].ccr[1]   = 250u;
  stm32h7_timer_capture_isr(st);
  TEST_CHECK(st->mode.cap.synced);
  TEST_CHECK(g_w4.timer_capture_calls == 0u);

  /* Simultaneous UIF + CC1IF + CC1OVR: MUST discard sample, suppress
   * overcapture notification, set synced=false, increment overflow_epochs,
   * clear UIF, and emit overflow notification!
   */
  g_w4_tim_reg[2].sr_cc[0]  = 1u;
  g_w4_tim_reg[2].sr_ovr[0] = 1u;
  g_w4_tim_reg[2].sr_uif    = 1u;
  g_w4_tim_reg[2].ccr[0]    = 50u;
  g_w4_tim_reg[2].ccr[1]    = 900u; /* bogus duty > period if not discarded */
  stm32h7_timer_capture_isr(st);
  TEST_CHECK(g_w4.timer_capture_calls == 0u);
  TEST_CHECK(g_w4.timer_overcapture_calls == 0u);
  TEST_CHECK(!st->mode.cap.synced);
  TEST_CHECK(st->mode.cap.overflow_epochs == 1u);
  TEST_CHECK(g_w4_tim_reg[2].sr_uif == 0u);
  TEST_CHECK(g_w4.timer_overflow_calls == 1u);

  /* Unsynced CC1IF + CC1OVR without UIF notifies overcapture */
  g_w4_tim_reg[2].sr_cc[0]  = 1u;
  g_w4_tim_reg[2].sr_ovr[0] = 1u;
  g_w4_tim_reg[2].ccr[0]    = 1000u;
  g_w4_tim_reg[2].ccr[1]    = 250u;
  stm32h7_timer_capture_isr(st);
  TEST_CHECK(st->mode.cap.synced);
  TEST_CHECK(g_w4.timer_capture_calls == 0u);
  TEST_CHECK(g_w4.timer_overcapture_calls == 1u);

  g_w4_tim_reg[2].sr_cc[0] = 1u;
  g_w4_tim_reg[2].ccr[0]   = 1000u;
  g_w4_tim_reg[2].ccr[1]   = 250u;
  stm32h7_timer_capture_isr(st);
  TEST_CHECK(g_w4.timer_capture_calls == 1u);
  TEST_CHECK(g_w4.timer_last_cap.period_ns == 1000000u);
  TEST_CHECK(g_w4.timer_last_cap.pulse_ns == 250000u);
  TEST_CHECK(g_w4.timer_last_cap.duty_ppm == 250000u);

  TEST_CHECK(stm32h7_timer_close(&st->base).code == OS_OK);
  return 0;
}

/* ==================== 7. TIMER-P1-2 (G1-P1-5 + R2-P2-3): pending_psc FSM & Double-Bracket ==================== */
static int test_w4_timer_p1_2_pending_psc_fsm_and_get_counter(void)
{
  static stm32h7_timer_priv_storage priv;
  static struct stm32h7_timer_driver_config cfg;
  static os_timer_family_config_t fam;
  static struct stm32h7_irq_config irq_cfg;
  static os_resource irq_res;
  static os_device_desc dev;
  stm32h7_timer_hw *st;
  uint64_t ticks = 0u;
  uint64_t ns = 0u;
  uint32_t psc_a;
  uint32_t psc_b;
  uint32_t psc_c;

  w4_env_reset();
  memset(&priv, 0, sizeof(priv));
  memset(&cfg, 0, sizeof(cfg));
  memset(&fam, 0, sizeof(fam));
  memset(&irq_cfg, 0, sizeof(irq_cfg));
  memset(&irq_res, 0, sizeof(irq_res));
  memset(&dev, 0, sizeof(dev));

  irq_cfg.irqn        = TIM3_IRQn;
  irq_cfg.priority    = 10u;
  irq_res.kind        = OS_RESOURCE_IRQ;
  irq_res.config      = (const uint8_t *)&irq_cfg;
  irq_res.config_size = sizeof(irq_cfg);

  /* 16-bit TIM3 @ 200 MHz so different periods choose distinct PSCs */
  cfg.instance        = TIM3;
  cfg.instance_number = 3u;
  cfg.initial_psc     = 199u;
  cfg.initial_arr     = 999u;
  cfg.apb_bus         = 1u;
  cfg.is_32bit        = false;
  cfg.has_encoder     = true;
  cfg.has_slave_mode  = true;
  cfg.has_trgo        = true;

  fam.mode              = OS_TIMER_MODE_PERIODIC;
  fam.initial_period_ns = 1000000u; /* 1 ms */
  fam.period_mutable    = true;

  dev.name           = "tim3_cnt";
  dev.family         = OS_FAMILY_TIMER;
  dev.driver         = &stm32h7_timer_driver;
  dev.hw_config      = (uint8_t *)&cfg;
  dev.family_config  = (uint8_t *)&fam;
  dev.resources      = &irq_res;
  dev.resource_count = 1u;
  dev.drv_priv       = (uintptr_t)&priv;

  TEST_CHECK(stm32h7_timer_probe(&dev, &cfg).code == OS_OK);
  st = (stm32h7_timer_hw *)(uintptr_t)dev.drv_priv;
  TEST_CHECK(stm32h7_timer_open(&st->base).code == OS_OK);
  TEST_CHECK(stm32h7_timer_start(&st->base, OS_TIMER_MODE_PERIODIC, 1000000u, NULL).code == OS_OK);
  psc_a = st->active_psc;
  TEST_CHECK(!st->mode.cnt.has_pending_psc && !st->mode.cnt.pending_psc_skip_uif);

  /* Case 1: CEN==1, UIF==0 -> defer pending_psc (skip_uif=false), ISR promotes on UIF */
  g_w4_tim_reg[3].sr_uif = 0u;
  TEST_CHECK(stm32h7_timer_set_period_ns(&st->base, 10000000u, NULL).code == OS_OK); /* 10 ms */
  psc_b = st->mode.cnt.pending_psc;
  TEST_CHECK(psc_b != psc_a);
  TEST_CHECK(st->active_psc == psc_a);
  TEST_CHECK(st->mode.cnt.has_pending_psc);
  TEST_CHECK(!st->mode.cnt.pending_psc_skip_uif);
  TEST_CHECK(!g_w4_tim_reg[3].udis); /* UDIS re-enabled */

  /* R2-P2-3 Case A: get_counter() sees uif_before=0 -> wrap during CNT read -> uif_after=1.
   * With has_pending_psc=true && skip_uif=false, MUST re-read CNT and scale using pending_psc!
   */
  g_w4_tim_reg[3].cnt = 65500u;
  g_w4_tim_reg[3].inject_wrap_on_cnt_read = true;
  g_w4_tim_reg[3].wrap_post_cnt = 10u;
  g_w4_tim_reg[3].get_cnt_calls = 0u;
  TEST_CHECK(stm32h7_timer_get_counter(&st->base, &ticks, &ns).code == OS_OK);
  TEST_CHECK(g_w4_tim_reg[3].get_cnt_calls == 2u);
  TEST_CHECK(ticks == 10u);
  TEST_CHECK(ns == stm32h7_tim_ticks_to_ns(10u, g_w4_tim_clk_hz / (psc_b + 1u)));

  /* Fire ISR to promote psc_b */
  stm32h7_timer_counter_isr(st);
  TEST_CHECK(st->active_psc == psc_b);
  TEST_CHECK(!st->mode.cnt.has_pending_psc);
  TEST_CHECK(!st->mode.cnt.pending_psc_skip_uif);

  /* Case 2a (v3 h7tim_consume_uif_locked): CEN==1, UIF==1, UIE==1 ->
   * set_period_ns() eagerly consumes UIF, clears sr_uif, and notifies expire.
   */
  g_w4.timer_expire_calls = 0u;
  g_w4_tim_reg[3].sr_uif  = 1u;
  TEST_CHECK(stm32h7_timer_set_period_ns(&st->base, 50000000u, NULL).code == OS_OK); /* 50 ms */
  psc_c = st->mode.cnt.pending_psc;
  TEST_CHECK(psc_c != psc_b);
  TEST_CHECK(st->active_psc == psc_b);
  TEST_CHECK(st->mode.cnt.has_pending_psc);
  TEST_CHECK(!st->mode.cnt.pending_psc_skip_uif);
  TEST_CHECK(g_w4_tim_reg[3].sr_uif == 0u);
  TEST_CHECK(g_w4.timer_expire_calls == 1u);

  /* Case 2b (UIE==0 preserves skip_uif & get_counter() coverage): seed UIF==1
   * with UIE==0 so h7tim_consume_uif_locked() leaves UIF intact and
   * set_period_ns() promotes psc_c and tags pending_psc_skip_uif=true!
   */
  g_w4_tim_reg[3].dier_uie = 0u;
  g_w4_tim_reg[3].sr_uif   = 1u;
  TEST_CHECK(stm32h7_timer_set_period_ns(&st->base, 1000000u, NULL).code == OS_OK);
  TEST_CHECK(st->active_psc == psc_c);
  TEST_CHECK(st->mode.cnt.pending_psc == psc_a);
  TEST_CHECK(st->mode.cnt.has_pending_psc);
  TEST_CHECK(st->mode.cnt.pending_psc_skip_uif);

  /* R2-P2-3 Case B: get_counter() with UIF==1 and skip_uif==true MUST use active_psc (psc_c)! */
  g_w4_tim_reg[3].cnt = 20u;
  g_w4_tim_reg[3].get_cnt_calls = 0u;
  TEST_CHECK(stm32h7_timer_get_counter(&st->base, &ticks, &ns).code == OS_OK);
  TEST_CHECK(g_w4_tim_reg[3].get_cnt_calls == 1u);
  TEST_CHECK(ticks == 20u);
  TEST_CHECK(ns == stm32h7_tim_ticks_to_ns(20u, g_w4_tim_clk_hz / (psc_c + 1u)));

  /* Re-enable UIE: 1st ISR consumes pre-existing UIF, clears skip_uif keeping psc_c;
   * 2nd ISR promotes psc_a!
   */
  g_w4_tim_reg[3].dier_uie = 1u;
  stm32h7_timer_counter_isr(st);
  TEST_CHECK(st->active_psc == psc_c && st->mode.cnt.has_pending_psc && !st->mode.cnt.pending_psc_skip_uif);
  g_w4_tim_reg[3].sr_uif = 1u;
  stm32h7_timer_counter_isr(st);
  TEST_CHECK(st->active_psc == psc_a && !st->mode.cnt.has_pending_psc && !st->mode.cnt.pending_psc_skip_uif);

  /* Case 4: CEN==0 applies immediately with UG and clears pending flags */
  TEST_CHECK(stm32h7_timer_stop(&st->base).code == OS_OK);
  g_w4_tim_reg[3].ug_calls = 0u;
  TEST_CHECK(stm32h7_timer_set_period_ns(&st->base, 50000000u, NULL).code == OS_OK);
  TEST_CHECK(st->active_psc == psc_c);
  TEST_CHECK(!st->mode.cnt.has_pending_psc && !st->mode.cnt.pending_psc_skip_uif);
  TEST_CHECK(g_w4_tim_reg[3].ug_calls == 1u);

  TEST_CHECK(stm32h7_timer_close(&st->base).code == OS_OK);

  /* TIMER-R1-P2-1 (v3 eager consume): active mutable-period ONESHOT expired
   * (CEN==0 && UIF==1 && UIE==1) consumes UIF inside set_period_ns(), disarms
   * UIE, delivers expire notification once, clears pending_psc, updates active_psc,
   * and leaves a trailing counter_isr() as a no-op (zero double-notify).
   */
  fam.mode = OS_TIMER_MODE_ONESHOT;
  TEST_CHECK(stm32h7_timer_probe(&dev, &cfg).code == OS_OK);
  st = (stm32h7_timer_hw *)(uintptr_t)dev.drv_priv;
  TEST_CHECK(stm32h7_timer_open(&st->base).code == OS_OK);
  TEST_CHECK(stm32h7_timer_start(&st->base, OS_TIMER_MODE_ONESHOT, 1000000u, NULL).code == OS_OK);
  st->mode.cnt.pending_psc = psc_b;
  st->mode.cnt.has_pending_psc = true;
  st->mode.cnt.pending_psc_skip_uif = true;
  g_w4_tim_reg[3].cen = false;
  g_w4_tim_reg[3].sr_uif = 1u;
  g_w4_tim_reg[3].ug_calls = 0u;
  g_w4.timer_expire_calls = 0u;
  g_w4.timer_last_oneshot_stopped = false;
  TEST_CHECK(stm32h7_timer_set_period_ns(&st->base, 50000000u, NULL).code == OS_OK);
  TEST_CHECK(g_w4_tim_reg[3].ug_calls == 1u);
  TEST_CHECK(g_w4_tim_reg[3].update_src == LL_TIM_UPDATESOURCE_COUNTER);
  TEST_CHECK(g_w4_tim_reg[3].sr_uif == 0u);
  TEST_CHECK(g_w4_tim_reg[3].dier_uie == 0u);
  TEST_CHECK(g_w4.timer_expire_calls == 1u);
  TEST_CHECK(g_w4.timer_last_oneshot_stopped);
  TEST_CHECK(!st->mode.cnt.has_pending_psc && !st->mode.cnt.pending_psc_skip_uif);
  TEST_CHECK(st->active_psc == psc_c);
  stm32h7_timer_counter_isr(st);
  TEST_CHECK(g_w4.timer_expire_calls == 1u); /* Zero double-notify */
  TEST_CHECK(stm32h7_timer_close(&st->base).code == OS_OK);
  return 0;
}

/* ==================== 8. TIMER-P2-1/2 (Encoder zero_offset & Gate-6) + DAC-P2-2 ==================== */
static int test_w4_timer_encoder_gate6_and_dac_bounds(void)
{
  static stm32h7_timer_priv_storage priv;
  static struct stm32h7_timer_driver_config cfg;
  static os_timer_family_config_t fam;
  static struct stm32h7_irq_config irq_cfg[2];
  static os_resource irq_res[2];
  static os_device_desc dev;
  stm32h7_timer_hw *st;
  os_timer_encoder_sample es;

  static stm32h7_dac_priv_storage dac_priv;
  static struct stm32h7_dac_driver_config dac_cfg;
  static stm32h7_dac_hw_channel dac_ch;
  static os_dac_family_config_t dac_fam;
  static os_device_desc dac_dev;

  w4_env_reset();
  memset(&priv, 0, sizeof(priv));
  memset(&cfg, 0, sizeof(cfg));
  memset(&fam, 0, sizeof(fam));
  memset(irq_cfg, 0, sizeof(irq_cfg));
  memset(irq_res, 0, sizeof(irq_res));
  memset(&dev, 0, sizeof(dev));

  /* Gate-6: split TIM1 IRQ check + counter initial_arr == 0 rejected */
  irq_cfg[0].irqn = TIM1_UP_IRQn;
  irq_cfg[0].priority = 10u;
  irq_cfg[1].irqn = TIM2_IRQn; /* wrong CC IRQ for TIM1! */
  irq_cfg[1].priority = 10u;
  irq_res[0].kind = OS_RESOURCE_IRQ;
  irq_res[0].config = (const uint8_t *)&irq_cfg[0];
  irq_res[0].config_size = sizeof(irq_cfg[0]);
  irq_res[1].kind = OS_RESOURCE_IRQ;
  irq_res[1].config = (const uint8_t *)&irq_cfg[1];
  irq_res[1].config_size = sizeof(irq_cfg[1]);

  cfg.instance         = TIM1;
  cfg.instance_number  = 1u;
  cfg.initial_arr      = 65535u;
  cfg.apb_bus          = 2u;
  cfg.has_encoder      = true;
  cfg.has_slave_mode   = true;
  cfg.has_trgo         = true;
  cfg.has_split_cc_irq = true;
  fam.mode             = OS_TIMER_MODE_ENCODER;
  fam.encoder_scale    = OS_TIMER_ENCODER_X4;
  dev.name             = "tim1_enc";
  dev.family           = OS_FAMILY_TIMER;
  dev.driver           = &stm32h7_timer_driver;
  dev.hw_config        = (uint8_t *)&cfg;
  dev.family_config    = (uint8_t *)&fam;
  dev.resources        = irq_res;
  dev.resource_count   = 2u;
  dev.drv_priv         = (uintptr_t)&priv;

  TEST_CHECK(stm32h7_timer_probe(&dev, &cfg).code != OS_OK);
  irq_cfg[1].irqn = TIM1_CC_IRQn;
  TEST_CHECK(stm32h7_timer_probe(&dev, &cfg).code == OS_OK);

  /* TIMER-P2-1 + v3 zero_offset rebase: logical position preserved across stop/start */
  st = (stm32h7_timer_hw *)(uintptr_t)dev.drv_priv;
  TEST_CHECK(stm32h7_timer_open(&st->base).code == OS_OK);
  TEST_CHECK(stm32h7_timer_encoder_reset(&st->base, 4200).code == OS_OK);
  TEST_CHECK(stm32h7_timer_start(&st->base, OS_TIMER_MODE_ENCODER, 0u, NULL).code == OS_OK);
  g_w4_tim_reg[1].cnt = STM32H7_TIMER_HALF_16BIT + 15u;
  TEST_CHECK(stm32h7_timer_encoder_read(&st->base, &es).code == OS_OK);
  TEST_CHECK(es.position == 4215);
  TEST_CHECK(stm32h7_timer_stop(&st->base).code == OS_OK);
  TEST_CHECK(stm32h7_timer_start(&st->base, OS_TIMER_MODE_ENCODER, 0u, NULL).code == OS_OK);
  g_w4_tim_reg[1].cnt = STM32H7_TIMER_HALF_16BIT + 5u;
  TEST_CHECK(stm32h7_timer_encoder_read(&st->base, &es).code == OS_OK);
  TEST_CHECK(es.position == 4220);
  TEST_CHECK(stm32h7_timer_close(&st->base).code == OS_OK);

  /* TIMER-P2-2: Counter initial_arr == 0 rejected */
  fam.mode = OS_TIMER_MODE_PERIODIC;
  fam.initial_period_ns = 1000u;
  cfg.initial_arr = 0u;
  cfg.has_split_cc_irq = false;
  dev.resource_count = 1u;
  TEST_CHECK(stm32h7_timer_probe(&dev, &cfg).code != OS_OK);

  /* TIMER-P2-2: Capture derived tick_hz == 0 rejected */
  fam.mode = OS_TIMER_MODE_CAPTURE;
  fam.capture_mode = OS_TIMER_CAPTURE_EDGE;
  fam.capture_tick_hz = 1u;
  cfg.initial_arr = 65535u;
  cfg.initial_psc = 100u;
  cfg.capture_channel = 1u;
  cfg.has_split_cc_irq = true;
  dev.resource_count = 2u;
  g_w4_tim_clk_hz = 50u; /* 50 / 101 == 0 Hz -> rejected */
  TEST_CHECK(stm32h7_timer_probe(&dev, &cfg).code != OS_OK);
  g_w4_tim_clk_hz = 200000000u;

  /* DAC-P2-2: probe rejects out-of-range vref_mv and stream_sample_hz */
  memset(&dac_priv, 0, sizeof(dac_priv));
  memset(&dac_cfg, 0, sizeof(dac_cfg));
  memset(&dac_ch, 0, sizeof(dac_ch));
  memset(&dac_fam, 0, sizeof(dac_fam));
  memset(&dac_dev, 0, sizeof(dac_dev));

  dac_ch.hal_channel    = DAC_CHANNEL_1;
  dac_ch.output_mode    = (uint8_t)OS_DAC_OUTPUT_BUFFERED;
  dac_cfg.instance      = DAC1;
  dac_cfg.channels      = &dac_ch;
  dac_cfg.channel_count = 1u;
  dac_fam.full_scale_code = 4095u;
  dac_fam.resolution_bits = 12u;
  dac_fam.channel_count   = 1u;
  dac_fam.caps            = OS_DAC_CAP_READBACK | OS_DAC_CAP_SELF_CALIBRATE;
  dac_fam.vref_mv         = 1500u; /* below 1600 mV floor */
  dac_dev.name          = "dac1";
  dac_dev.family        = OS_FAMILY_DAC;
  dac_dev.driver        = &stm32h7_dac_driver;
  dac_dev.hw_config     = (uint8_t *)&dac_cfg;
  dac_dev.family_config = (uint8_t *)&dac_fam;
  dac_dev.drv_priv      = (uintptr_t)&dac_priv;

  TEST_CHECK(stm32h7_dac_probe(&dac_dev, &dac_cfg).code != OS_OK);
  dac_fam.vref_mv = 3700u; /* above 3600 mV ceiling */
  TEST_CHECK(stm32h7_dac_probe(&dac_dev, &dac_cfg).code != OS_OK);
  dac_fam.vref_mv = 3300u;
  dac_fam.stream_sample_hz = 2500000u; /* rejected when has_dma == false */
  TEST_CHECK(stm32h7_dac_probe(&dac_dev, &dac_cfg).code != OS_OK);

  /* Reach stm32h7_dac.c:1093 (stream_sample_hz > STM32H7_DAC_MAX_SAMPLE_HZ) */
  dac_cfg.has_dma             = true;
  dac_cfg.trigger_tim         = &dev;
  dac_fam.caps                = OS_DAC_CAP_READBACK | OS_DAC_CAP_SELF_CALIBRATE |
                                OS_DAC_CAP_DMA_STREAM | OS_DAC_CAP_UNDERRUN_DETECT;
  dac_fam.stream_channel_mask = 0x01u;
  dac_fam.max_stream_samples  = 64u;
  dac_fam.stream_sample_hz    = 2500000u;
  TEST_CHECK(stm32h7_dac_probe(&dac_dev, &dac_cfg).code == OS_CONFIG_CONFLICT);
  dac_fam.stream_sample_hz    = 1000000u;
  TEST_CHECK(stm32h7_dac_probe(&dac_dev, &dac_cfg).code == OS_DEPENDENCY_FAILED);

  dac_cfg.has_dma             = false;
  dac_cfg.trigger_tim         = NULL;
  dac_fam.caps                = OS_DAC_CAP_READBACK | OS_DAC_CAP_SELF_CALIBRATE;
  dac_fam.stream_channel_mask = 0u;
  dac_fam.max_stream_samples  = 0u;
  dac_fam.stream_sample_hz    = 0u;
  TEST_CHECK(stm32h7_dac_probe(&dac_dev, &dac_cfg).code == OS_OK);

  /* H-8: DAC TRGO shutdown retains TIM claim on teardown failure, releases on clean shutdown */
  {
    static stm32h7_tim_priv_storage tim7_priv;
    static struct stm32h7_tim_driver_config tim7_cfg;
    static os_device_desc tim7_dev;
    static struct stm32h7_irq_config dac_irq_cfg;
    static struct stm32h7_dma_route_hw_config dac_dma_cfg;
    static os_resource dac_res[2];
    stm32h7_dac_hw *dac_st;
    static _Alignas(32) uint16_t wave_buf[16];

    memset(&tim7_priv, 0, sizeof(tim7_priv));
    memset(&tim7_cfg, 0, sizeof(tim7_cfg));
    memset(&tim7_dev, 0, sizeof(tim7_dev));
    memset(&dac_irq_cfg, 0, sizeof(dac_irq_cfg));
    memset(&dac_dma_cfg, 0, sizeof(dac_dma_cfg));
    memset(dac_res, 0, sizeof(dac_res));
    memset(wave_buf, 0, sizeof(wave_buf));

    tim7_cfg.instance          = TIM7;
    tim7_cfg.instance_number   = 7u;
    tim7_cfg.initial_period_ns = 100000u;
    tim7_cfg.initial_psc       = 199u;
    tim7_cfg.initial_arr       = 99u;
    tim7_cfg.apb_bus           = 1u;
    tim7_cfg.trgo_update       = true;
    tim7_dev.name              = "tim7_dac";
    tim7_dev.driver            = &stm32h7_tim_driver;
    tim7_dev.hw_config         = (uint8_t *)&tim7_cfg;
    tim7_dev.drv_priv          = (uintptr_t)&tim7_priv;
    TEST_CHECK(stm32h7_tim_driver_probe(&tim7_dev, &tim7_cfg).code == OS_OK);
    tim7_dev.state = OS_DEVICE_STATE_READY;

    dac_irq_cfg.irqn           = TIM6_DAC_IRQn;
    dac_irq_cfg.priority       = 10u;
    dac_res[0].kind            = OS_RESOURCE_IRQ;
    dac_res[0].config          = (const uint8_t *)&dac_irq_cfg;
    dac_res[0].config_size     = sizeof(dac_irq_cfg);

    dac_dma_cfg.master_id      = STM32H7_DMA1_MASTER_ID;
    dac_dma_cfg.request        = DMA_REQUEST_DAC1_CH1;
    dac_dma_cfg.irq_priority   = 10u;
    dac_res[1].kind            = OS_RESOURCE_DMA;
    dac_res[1].config          = (const uint8_t *)&dac_dma_cfg;
    dac_res[1].config_size     = sizeof(dac_dma_cfg);

    uint8_t cal_mask = 0u;

    dac_cfg.has_dma            = true;
    dac_cfg.trigger_tim        = &tim7_dev;
    dac_cfg.tim_trigger        = DAC_TRIGGER_T7_TRGO;
    dac_fam.caps               = OS_DAC_CAP_READBACK | OS_DAC_CAP_SELF_CALIBRATE |
                                 OS_DAC_CAP_DMA_STREAM | OS_DAC_CAP_UNDERRUN_DETECT;
    dac_fam.dma_master_id       = (uint8_t)STM32H7_DMA1_MASTER_ID;
    dac_fam.stream_channel_mask = 0x01u;
    dac_fam.max_stream_samples  = 64u;
    dac_fam.stream_sample_hz    = 10000u;
    dac_dev.resources           = dac_res;
    dac_dev.resource_count      = 2u;

    TEST_CHECK(stm32h7_dac_probe(&dac_dev, &dac_cfg).code == OS_OK);
    dac_st = (stm32h7_dac_hw *)(uintptr_t)dac_dev.drv_priv;
    TEST_CHECK(dac_st->tim != NULL);
    /* Duplicate probe while TIM7 TRGO is claimed fails with OS_BUSY */
    TEST_CHECK(stm32h7_dac_probe(&dac_dev, &dac_cfg).code == OS_BUSY);

    /* Open + start stream + wedge DMA so dac_shutdown() fails -> TIM7 TRGO retained */
    TEST_CHECK(dac_open(&dac_st->backend, &cal_mask).code == OS_OK);
    TEST_CHECK(dac_stream_start(&dac_st->backend, 0u, false,
                                (uintptr_t)wave_buf, 16u,
                                OS_DAC_STREAM_CIRCULAR).code == OS_OK);
    g_w4.dma_drain_pending = true;
    TEST_CHECK(dac_shutdown(&dac_st->backend).code == OS_BUSY);
    TEST_CHECK(dac_st->tim != NULL);
    TEST_CHECK(stm32h7_dac_probe(&dac_dev, &dac_cfg).code == OS_BUSY);

    /* Clear DMA drain -> clean dac_shutdown() releases TIM7 TRGO -> re-probe succeeds */
    g_w4.dma_drain_pending = false;
    TEST_CHECK(dac_shutdown(&dac_st->backend).code == OS_OK);
    TEST_CHECK(dac_st->tim == NULL);
    TEST_CHECK(stm32h7_dac_probe(&dac_dev, &dac_cfg).code == OS_OK);
    TEST_CHECK(dac_shutdown(&dac_st->backend).code == OS_OK);
    TEST_CHECK(dac_st->tim == NULL);
  }

  return 0;
}

/* ==================== Exported Entry Point ==================== */
void run_h7_analog_tim_tests(void)
{
  static const struct
  {
    const char *name;
    int (*fn)(void);
  } k_tests[] =
  {
    { "adc_p1_1_wait_xfer_done_absorbs_spurious_post", test_w4_adc_p1_1_wait_xfer_done_absorbs_spurious_post },
    { "adc_p1_2_persistent_dma_scratch_and_bdma",      test_w4_adc_p1_2_persistent_dma_scratch_and_bdma },
    { "adc_teardown_floor_and_p2_checks",              test_w4_adc_teardown_floor_and_p2_checks },
    { "adc_stream_p1_and_p2",                          test_w4_adc_stream_p1_and_p2 },
    { "tim_and_pwm",                                   test_w4_tim_and_pwm },
    { "timer_p1_1_pwm_input_uif_race",                 test_w4_timer_p1_1_pwm_input_uif_race },
    { "timer_p1_2_pending_psc_fsm_and_get_counter",    test_w4_timer_p1_2_pending_psc_fsm_and_get_counter },
    { "timer_encoder_gate6_and_dac_bounds",            test_w4_timer_encoder_gate6_and_dac_bounds }
  };
  size_t i;
  uint32_t failures = 0u;

  for (i = 0u; i < (sizeof(k_tests) / sizeof(k_tests[0])); i++)
    {
      if (k_tests[i].fn() != 0)
        {
          fprintf(stderr, "FAIL [wave4]: %s\n", k_tests[i].name);
          failures++;
        }
      else
        {
          printf("PASS [wave4]: %s\n", k_tests[i].name);
        }
    }

  if (failures != 0u)
    {
      fprintf(stderr, "Wave 4 analog/tim suite failed (%u/%zu)\n",
              failures, sizeof(k_tests) / sizeof(k_tests[0]));
      fflush(stderr);
      exit(1);
    }
}
