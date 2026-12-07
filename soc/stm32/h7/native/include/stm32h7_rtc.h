#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_RTC_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_RTC_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/types.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER

struct stm32h7_rtc_driver_config
{
  RTC_TypeDef *instance;               /* RTC_BASE (0x58004000, CIntKind.UIntPtr) */
  uint32_t     clock_hz;               /* Nominal RTCCLK Hz (32768 / 32000 / <=1000000) */
  uint32_t     hal_clock_source;       /* RCC_RTCCLKSOURCE_LSE / LSI / HSE_DIVx */
  uint32_t     lse_drive;              /* RCC_LSEDRIVE_* (ignored unless LSE) */
  uint16_t     asynch_prediv;          /* PREDIV_A (3..127; e.g. 127 or 124) */
  uint16_t     synch_prediv;           /* PREDIV_S (0..32767; e.g. 255 / 249 / 7999) */
  uint16_t     lse_startup_timeout_ms; /* 100..5000 (default 2000) */
  uint8_t      clock_source_kind;      /* os_rtc_clock_source (LSE/LSI/HSE_DIV) */
  bool         fallback_to_lsi;        /* Fallback to LSI (127/249) on LSE timeout */
};

typedef struct stm32h7_rtc_driver_config stm32h7_rtc_driver_config_t;

typedef struct stm32h7_rtc_priv_storage
{
  _Alignas(8) uint8_t opaque[224];     /* Guarded by _Static_assert in stm32h7_rtc.c */
} stm32h7_rtc_priv_storage;

OS_DRIVER_DECLARE(stm32h7_rtc_driver, struct stm32h7_rtc_driver_config);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_RTC_H */
