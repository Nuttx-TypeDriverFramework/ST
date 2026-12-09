#ifndef __H7_MOCK_STM32H7XX_LL_RTC_H
#define __H7_MOCK_STM32H7XX_LL_RTC_H

#include <stm32h7_cmsis.h>

#define LL_RTC_HOURFORMAT_24HOUR   0u
#define LL_RTC_CALIB_PERIOD_8SEC   1u
#define LL_RTC_CALIB_PERIOD_16SEC  2u
#define LL_RTC_CALIB_PERIOD_32SEC  0u

uint32_t LL_RTC_GetAsynchPrescaler(const RTC_TypeDef *rtc);
uint32_t LL_RTC_GetSynchPrescaler(const RTC_TypeDef *rtc);
uint32_t LL_RTC_GetHourFormat(const RTC_TypeDef *rtc);
uint32_t LL_RTC_IsShadowRegBypassEnabled(const RTC_TypeDef *rtc);
uint32_t LL_RTC_TIME_IsDayLightStoreEnabled(const RTC_TypeDef *rtc);
uint32_t LL_RTC_CAL_GetPeriod(const RTC_TypeDef *rtc);
uint32_t LL_RTC_CAL_IsPulseInserted(const RTC_TypeDef *rtc);
uint32_t LL_RTC_CAL_GetMinus(const RTC_TypeDef *rtc);

#endif /* __H7_MOCK_STM32H7XX_LL_RTC_H */
