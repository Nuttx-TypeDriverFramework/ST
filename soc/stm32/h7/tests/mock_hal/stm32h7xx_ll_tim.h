#ifndef __H7_MOCK_STM32H7XX_LL_TIM_H
#define __H7_MOCK_STM32H7XX_LL_TIM_H

#include <stm32h7_cmsis.h>

/* Channel constants */
#define LL_TIM_CHANNEL_CH1              UINT32_C(0x00000001)
#define LL_TIM_CHANNEL_CH2              UINT32_C(0x00000010)
#define LL_TIM_CHANNEL_CH3              UINT32_C(0x00000100)
#define LL_TIM_CHANNEL_CH4              UINT32_C(0x00001000)

/* Counter mode & direction */
#define LL_TIM_COUNTERMODE_UP           UINT32_C(0x00000000)
#define LL_TIM_COUNTERDIRECTION_UP      UINT32_C(0x00000000)
#define LL_TIM_COUNTERDIRECTION_DOWN    UINT32_C(0x00000010)

/* Clock division, update source, one-pulse mode */
#define LL_TIM_CLOCKDIVISION_DIV1       UINT32_C(0x00000000)
#define LL_TIM_UPDATESOURCE_REGULAR     UINT32_C(0x00000000)
#define LL_TIM_UPDATESOURCE_COUNTER     UINT32_C(0x00000004)
#define LL_TIM_ONEPULSEMODE_REPETITIVE  UINT32_C(0x00000000)
#define LL_TIM_ONEPULSEMODE_SINGLE      UINT32_C(0x00000008)

/* Trigger output */
#define LL_TIM_TRGO_RESET               UINT32_C(0x00000000)
#define LL_TIM_TRGO_ENABLE              UINT32_C(0x00000010)
#define LL_TIM_TRGO_UPDATE              UINT32_C(0x00000020)

/* Output compare */
#define LL_TIM_OCMODE_FROZEN            UINT32_C(0x00000000)
#define LL_TIM_OCMODE_FORCED_INACTIVE   UINT32_C(0x00000040)
#define LL_TIM_OCMODE_FORCED_ACTIVE     UINT32_C(0x00000050)
#define LL_TIM_OCMODE_PWM1              UINT32_C(0x00000060)
#define LL_TIM_OCPOLARITY_HIGH          UINT32_C(0x00000000)
#define LL_TIM_OCPOLARITY_LOW           UINT32_C(0x00000002)
#define LL_TIM_OCIDLESTATE_LOW          UINT32_C(0x00000000)
#define LL_TIM_OCIDLESTATE_HIGH         UINT32_C(0x00000100)
#define LL_TIM_OSSI_ENABLE              UINT32_C(0x00000400)
#define LL_TIM_OSSR_DISABLE             UINT32_C(0x00000000)

/* Input capture polarity */
#define LL_TIM_IC_POLARITY_RISING       UINT32_C(0x00000000)
#define LL_TIM_IC_POLARITY_FALLING      UINT32_C(0x00000002)
#define LL_TIM_IC_POLARITY_BOTHEDGE     UINT32_C(0x0000000A)

#ifndef H7_MOCK_CUSTOM_LL_TIM
#  ifndef IS_TIM_COUNTER_MODE_SELECT_INSTANCE
#    define IS_TIM_COUNTER_MODE_SELECT_INSTANCE(inst) ((inst) != NULL ? 1 : 0)
#  endif
#  ifndef IS_TIM_32B_COUNTER_INSTANCE
#    define IS_TIM_32B_COUNTER_INSTANCE(inst) ((void)(inst), 0)
#  endif
#  ifndef IS_TIM_BREAK_INSTANCE
#    define IS_TIM_BREAK_INSTANCE(inst) ((void)(inst), 0)
#  endif
#  ifndef IS_TIM_CLOCK_DIVISION_INSTANCE
#    define IS_TIM_CLOCK_DIVISION_INSTANCE(inst) ((inst) != NULL ? 1 : 0)
#  endif
#  ifndef IS_TIM_MASTER_INSTANCE
#    define IS_TIM_MASTER_INSTANCE(inst) ((inst) != NULL ? 1 : 0)
#  endif
#  ifndef IS_TIM_REPETITION_COUNTER_INSTANCE
#    define IS_TIM_REPETITION_COUNTER_INSTANCE(inst) ((void)(inst), 0)
#  endif
#  ifndef IS_TIM_ENCODER_INTERFACE_INSTANCE
#    define IS_TIM_ENCODER_INTERFACE_INSTANCE(inst) ((inst) != NULL ? 1 : 0)
#  endif
#  ifndef IS_TIM_SLAVE_INSTANCE
#    define IS_TIM_SLAVE_INSTANCE(inst) ((inst) != NULL ? 1 : 0)
#  endif

static inline void LL_TIM_EnableCounter(TIM_TypeDef *t) { t->CR1 |= 1u; }
static inline void LL_TIM_DisableCounter(TIM_TypeDef *t) { t->CR1 &= ~1u; }
static inline uint32_t LL_TIM_IsEnabledCounter(const TIM_TypeDef *t) { return (t->CR1 & 1u); }
static inline void LL_TIM_SetCounterMode(TIM_TypeDef *t, uint32_t m) { (void)t; (void)m; }
static inline uint32_t LL_TIM_GetDirection(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline void LL_TIM_SetClockDivision(TIM_TypeDef *t, uint32_t d) { (void)t; (void)d; }
static inline void LL_TIM_SetPrescaler(TIM_TypeDef *t, uint32_t p) { (void)t; (void)p; }
static inline void LL_TIM_SetAutoReload(TIM_TypeDef *t, uint32_t a) { (void)t; (void)a; }
static inline void LL_TIM_SetCounter(TIM_TypeDef *t, uint32_t c) { (void)t; (void)c; }
static inline uint32_t LL_TIM_GetCounter(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline void LL_TIM_SetRepetitionCounter(TIM_TypeDef *t, uint32_t r) { (void)t; (void)r; }
static inline void LL_TIM_EnableARRPreload(TIM_TypeDef *t) { (void)t; }
static inline void LL_TIM_DisableUpdateEvent(TIM_TypeDef *t) { (void)t; }
static inline void LL_TIM_EnableUpdateEvent(TIM_TypeDef *t) { (void)t; }
static inline void LL_TIM_SetUpdateSource(TIM_TypeDef *t, uint32_t s) { (void)t; (void)s; }
static inline void LL_TIM_SetOnePulseMode(TIM_TypeDef *t, uint32_t m) { (void)t; (void)m; }
static inline void LL_TIM_GenerateEvent_UPDATE(TIM_TypeDef *t) { (void)t; }
static inline void LL_TIM_SetTriggerOutput(TIM_TypeDef *t, uint32_t m) { (void)t; (void)m; }
static inline void LL_TIM_EnableAllOutputs(TIM_TypeDef *t) { (void)t; }
static inline void LL_TIM_DisableAllOutputs(TIM_TypeDef *t) { (void)t; }
static inline void LL_TIM_SetOffStates(TIM_TypeDef *t, uint32_t r, uint32_t i) { (void)t; (void)r; (void)i; }
static inline void LL_TIM_CC_EnableChannel(TIM_TypeDef *t, uint32_t ch) { (void)t; (void)ch; }
static inline void LL_TIM_CC_DisableChannel(TIM_TypeDef *t, uint32_t ch) { (void)t; (void)ch; }
static inline void LL_TIM_OC_SetMode(TIM_TypeDef *t, uint32_t ch, uint32_t m) { (void)t; (void)ch; (void)m; }
static inline void LL_TIM_OC_SetPolarity(TIM_TypeDef *t, uint32_t ch, uint32_t p) { (void)t; (void)ch; (void)p; }
static inline void LL_TIM_OC_SetIdleState(TIM_TypeDef *t, uint32_t ch, uint32_t s) { (void)t; (void)ch; (void)s; }
static inline void LL_TIM_OC_EnablePreload(TIM_TypeDef *t, uint32_t ch) { (void)t; (void)ch; }
static inline void LL_TIM_OC_DisablePreload(TIM_TypeDef *t, uint32_t ch) { (void)t; (void)ch; }
static inline void LL_TIM_OC_SetCompareCH1(TIM_TypeDef *t, uint32_t v) { (void)t; (void)v; }
static inline void LL_TIM_OC_SetCompareCH2(TIM_TypeDef *t, uint32_t v) { (void)t; (void)v; }
static inline void LL_TIM_OC_SetCompareCH3(TIM_TypeDef *t, uint32_t v) { (void)t; (void)v; }
static inline void LL_TIM_OC_SetCompareCH4(TIM_TypeDef *t, uint32_t v) { (void)t; (void)v; }
static inline void LL_TIM_IC_SetPolarity(TIM_TypeDef *t, uint32_t ch, uint32_t p) { (void)t; (void)ch; (void)p; }
static inline uint32_t LL_TIM_IC_GetCaptureCH1(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline uint32_t LL_TIM_IC_GetCaptureCH2(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline uint32_t LL_TIM_IC_GetCaptureCH3(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline uint32_t LL_TIM_IC_GetCaptureCH4(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline uint32_t LL_TIM_IsActiveFlag_UPDATE(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline void LL_TIM_ClearFlag_UPDATE(TIM_TypeDef *t) { (void)t; }
static inline uint32_t LL_TIM_IsEnabledIT_UPDATE(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline void LL_TIM_EnableIT_UPDATE(TIM_TypeDef *t) { (void)t; }
static inline void LL_TIM_DisableIT_UPDATE(TIM_TypeDef *t) { (void)t; }
static inline uint32_t LL_TIM_IsActiveFlag_CC1(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline uint32_t LL_TIM_IsActiveFlag_CC2(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline uint32_t LL_TIM_IsActiveFlag_CC3(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline uint32_t LL_TIM_IsActiveFlag_CC4(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline void LL_TIM_ClearFlag_CC1(TIM_TypeDef *t) { (void)t; }
static inline void LL_TIM_ClearFlag_CC2(TIM_TypeDef *t) { (void)t; }
static inline void LL_TIM_ClearFlag_CC3(TIM_TypeDef *t) { (void)t; }
static inline void LL_TIM_ClearFlag_CC4(TIM_TypeDef *t) { (void)t; }
static inline uint32_t LL_TIM_IsActiveFlag_CC1OVR(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline uint32_t LL_TIM_IsActiveFlag_CC2OVR(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline uint32_t LL_TIM_IsActiveFlag_CC3OVR(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline uint32_t LL_TIM_IsActiveFlag_CC4OVR(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline void LL_TIM_ClearFlag_CC1OVR(TIM_TypeDef *t) { (void)t; }
static inline void LL_TIM_ClearFlag_CC2OVR(TIM_TypeDef *t) { (void)t; }
static inline void LL_TIM_ClearFlag_CC3OVR(TIM_TypeDef *t) { (void)t; }
static inline void LL_TIM_ClearFlag_CC4OVR(TIM_TypeDef *t) { (void)t; }
static inline uint32_t LL_TIM_IsEnabledIT_CC1(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline uint32_t LL_TIM_IsEnabledIT_CC2(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline uint32_t LL_TIM_IsEnabledIT_CC3(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline uint32_t LL_TIM_IsEnabledIT_CC4(const TIM_TypeDef *t) { (void)t; return 0u; }
static inline void LL_TIM_EnableIT_CC3(TIM_TypeDef *t) { (void)t; }
static inline void LL_TIM_DisableIT_CC3(TIM_TypeDef *t) { (void)t; }
static inline void LL_TIM_EnableIT_CC4(TIM_TypeDef *t) { (void)t; }
static inline void LL_TIM_DisableIT_CC4(TIM_TypeDef *t) { (void)t; }
#endif /* H7_MOCK_CUSTOM_LL_TIM */

#endif /* __H7_MOCK_STM32H7XX_LL_TIM_H */
