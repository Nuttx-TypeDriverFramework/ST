/* STM32H7 On-Chip RTC2 Typed Driver
 * (OS_FAMILY_RTC = 21u, OS_DOMAIN_RTC = 14u, Stage 20 SOC_INFRA)
 *
 * Silicon & Architecture Contract (designs/rtc.md §5):
 *  - 100% ST official HAL_RTC_* / HAL_RTCEx_* / LL_RTC_* / LL_RCC_* / LL_PWR_*
 *    APIs (zero raw register writes, zero stack-heavy RCC_*InitTypeDef structs).
 *  - Warm-reset / VBAT zero-erase takeover preserving all 32 user BKP0R..31R
 *    registers (calendar_valid via INITS || RTC_CR.BKP, zero BKPxR encroachment).
 *  - Single-line NVIC Alarm IRQ masking + __DSB()/__ISB() isolates thread-mode
 *    RTC_WPR / RTC->CR sequences from Alarm ISR; spin_lock_irqsave protects
 *    GetTime+GetDate shadow reads; short up_irq_save() guards EXTI17 RMW inside
 *    HAL_RTC_SetAlarm_IT(); __DSB() drains Cortex-M7 APB4 writes on ISR exit.
 */

#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/rtc.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/rtc.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_rtc.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_pwr.h>
#include <stm32h7xx_ll_rcc.h>
#include <stm32h7xx_ll_rtc.h>

#include "stm32h7_res_helpers.h"

#if defined(USE_HAL_RTC_REGISTER_CALLBACKS) && \
    (USE_HAL_RTC_REGISTER_CALLBACKS != 0U)
#  error "stm32h7_rtc.c requires USE_HAL_RTC_REGISTER_CALLBACKS == 0U"
#endif

#define STM32H7_RTC_MIN_YEAR          UINT16_C(2000)
#define STM32H7_RTC_MAX_YEAR          UINT16_C(2099)
#define STM32H7_RTC_ALARM_COUNT       UINT8_C(2)
#define STM32H7_RTC_BACKUP_REG_COUNT  UINT8_C(32)
#define STM32H7_RTC_MIN_CALIB_PPB     INT32_C(-487328)
#define STM32H7_RTC_MAX_CALIB_PPB     INT32_C(488281)
#define STM32H7_RTC_DBP_TIMEOUT_MS    UINT32_C(10)
#define STM32H7_RTC_LSI_TIMEOUT_MS    UINT32_C(500)
#define STM32H7_RTC_LSI_HZ            UINT32_C(32000)
#define STM32H7_RTC_LSI_PREDIV_A      UINT16_C(127)
#define STM32H7_RTC_LSI_PREDIV_S      UINT16_C(249)

typedef struct stm32h7_rtc_state
{
  os_rtc_backend        backend;
  os_irq_listener       irq_listener;
  const os_device_desc *dev;
  RTC_HandleTypeDef     hrtc;
  spinlock_t            lock;
  IRQn_Type             alarm_irqn;
  uint16_t              asynch_prediv;
  uint16_t              synch_prediv;
  uint8_t               alarm_mode[STM32H7_RTC_ALARM_COUNT];
  bool                  alarm_active[STM32H7_RTC_ALARM_COUNT];
  os_rtc_time           alarm_target[STM32H7_RTC_ALARM_COUNT];
} stm32h7_rtc_state;

_Static_assert(sizeof(stm32h7_rtc_state) <= sizeof(stm32h7_rtc_priv_storage),
               "stm32h7_rtc_priv_storage too small for stm32h7_rtc_state");
_Static_assert(_Alignof(stm32h7_rtc_state) <= _Alignof(stm32h7_rtc_priv_storage),
               "stm32h7_rtc_priv_storage alignment insufficient");

static inline os_result stm32h7_rtc_res(uint16_t code,
                                        os_rtc_error_detail detail)
{
  return (os_result){ code, OS_DOMAIN_RTC, 0u, (uint32_t)detail };
}

static inline void stm32h7_rtc_nvic_lock(IRQn_Type irqn)
{
  HAL_NVIC_DisableIRQ(irqn);
  __DSB();
  __ISB();
}

static inline void stm32h7_rtc_nvic_unlock(IRQn_Type irqn)
{
  HAL_NVIC_EnableIRQ(irqn);
}

static inline uint32_t stm32h7_rtc_hal_alarm_id(uint8_t alarm_id)
{
  return (alarm_id == 0u) ? RTC_ALARM_A : RTC_ALARM_B;
}

static inline uint32_t stm32h7_rtc_hal_alarm_flag(uint8_t alarm_id)
{
  return (alarm_id == 0u) ? RTC_FLAG_ALRAF : RTC_FLAG_ALRBF;
}

static bool stm32h7_rtc_enable_lse(uint32_t lse_drive, uint32_t timeout_ms)
{
  uint32_t start;

  if (LL_RCC_LSE_IsReady() != 0u)
    {
      return true;
    }

  __HAL_RCC_LSEDRIVE_CONFIG(lse_drive);
  LL_RCC_LSE_Enable();

  start = HAL_GetTick();
  while (LL_RCC_LSE_IsReady() == 0u)
    {
      if ((HAL_GetTick() - start) >= timeout_ms)
        {
          LL_RCC_LSE_Disable();
          return false;
        }
    }

  return true;
}

static bool stm32h7_rtc_enable_lsi(uint32_t timeout_ms)
{
  uint32_t start;

  LL_RCC_LSI_Enable();

  start = HAL_GetTick();
  while (LL_RCC_LSI_IsReady() == 0u)
    {
      if ((HAL_GetTick() - start) >= timeout_ms)
        {
          return false;
        }
    }

  return true;
}

static bool stm32h7_rtc_cfg_valid(const struct stm32h7_rtc_driver_config *cfg)
{
  if (cfg == NULL || cfg->instance != RTC || cfg->clock_hz == 0u)
    {
      return false;
    }

  if (cfg->asynch_prediv < 3u || cfg->asynch_prediv > 127u ||
      cfg->synch_prediv > 32767u)
    {
      return false;
    }

  if (cfg->lse_startup_timeout_ms < 100u ||
      cfg->lse_startup_timeout_ms > 5000u)
    {
      return false;
    }

  if (cfg->lse_drive != RCC_LSEDRIVE_LOW &&
      cfg->lse_drive != RCC_LSEDRIVE_MEDIUMLOW &&
      cfg->lse_drive != RCC_LSEDRIVE_MEDIUMHIGH &&
      cfg->lse_drive != RCC_LSEDRIVE_HIGH)
    {
      return false;
    }

  switch ((os_rtc_clock_source)cfg->clock_source_kind)
    {
      case OS_RTC_CLK_LSE:
        return cfg->hal_clock_source == RCC_RTCCLKSOURCE_LSE;

      case OS_RTC_CLK_LSI:
        return cfg->hal_clock_source == RCC_RTCCLKSOURCE_LSI;

      case OS_RTC_CLK_HSE_DIV:
        {
          uint32_t sel = cfg->hal_clock_source & RCC_BDCR_RTCSEL;
          uint32_t div = (cfg->hal_clock_source >> 12) & UINT32_C(0x3F);
          uint32_t extra = cfg->hal_clock_source &
                           ~(RCC_BDCR_RTCSEL | (UINT32_C(0x3F) << 12));
          return (sel == RCC_BDCR_RTCSEL) && (div >= 2u) && (div <= 63u) &&
                 (extra == 0u);
        }

      default:
        return false;
    }
}

static void stm32h7_rtc_read_shadow_locked(const stm32h7_rtc_state *st,
                                           os_rtc_time *out,
                                           uint32_t *out_ssr)
{
  RTC_TimeTypeDef sTime;
  RTC_DateTypeDef sDate;
  uint32_t ps = st->synch_prediv;
  uint32_t ssr;

  memset(&sTime, 0, sizeof(sTime));
  memset(&sDate, 0, sizeof(sDate));

  (void)HAL_RTC_GetTime(&st->hrtc, &sTime, RTC_FORMAT_BIN);
  (void)HAL_RTC_GetDate(&st->hrtc, &sDate, RTC_FORMAT_BIN);

  ssr = (sTime.SubSeconds > ps) ? ps : sTime.SubSeconds;

  out->year = (uint16_t)(STM32H7_RTC_MIN_YEAR + (uint16_t)sDate.Year);
  out->month = sDate.Month;
  out->day = sDate.Date;
  out->hour = sTime.Hours;
  out->minute = sTime.Minutes;
  out->second = sTime.Seconds;
  out->weekday = sDate.WeekDay;
  out->subsec_ns = (uint32_t)(((uint64_t)(ps - ssr) * UINT64_C(1000000000)) /
                              ((uint64_t)ps + UINT64_C(1)));

  if (out_ssr != NULL)
    {
      *out_ssr = ssr;
    }
}

static os_result stm32h7_rtc_get_time(os_rtc_backend *backend,
                                      os_rtc_time *out,
                                      os_deadline deadline)
{
  stm32h7_rtc_state *st = OS_CONTAINER_OF(backend, stm32h7_rtc_state, backend);
  irqstate_t flags;

  (void)deadline;

  flags = spin_lock_irqsave(&st->lock);
  stm32h7_rtc_read_shadow_locked(st, out, NULL);
  spin_unlock_irqrestore(&st->lock, flags);
  return OS_RESULT_OK;
}

static HAL_StatusTypeDef stm32h7_rtc_program_calendar(
  stm32h7_rtc_state *st,
  const os_rtc_time *time)
{
  RTC_TimeTypeDef sTime;
  RTC_DateTypeDef sDate;
  HAL_StatusTypeDef hal_st;

  memset(&sTime, 0, sizeof(sTime));
  memset(&sDate, 0, sizeof(sDate));

  sTime.Hours = time->hour;
  sTime.Minutes = time->minute;
  sTime.Seconds = time->second;
  sTime.TimeFormat = RTC_HOURFORMAT12_AM;
  sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  sTime.StoreOperation = RTC_STOREOPERATION_SET;

  sDate.WeekDay = time->weekday;
  sDate.Month = time->month;
  sDate.Date = time->day;
  sDate.Year = (uint8_t)(time->year - STM32H7_RTC_MIN_YEAR);

  hal_st = HAL_RTC_SetTime(&st->hrtc, &sTime, RTC_FORMAT_BIN);
  if (hal_st != HAL_OK)
    {
      return hal_st;
    }

  return HAL_RTC_SetDate(&st->hrtc, &sDate, RTC_FORMAT_BIN);
}

static os_result stm32h7_rtc_set_time(os_rtc_backend *backend,
                                      const os_rtc_time *time,
                                      os_deadline deadline)
{
  stm32h7_rtc_state *st = OS_CONTAINER_OF(backend, stm32h7_rtc_state, backend);
  HAL_StatusTypeDef hal_st;

  (void)deadline;

  stm32h7_rtc_nvic_lock(st->alarm_irqn);
  hal_st = stm32h7_rtc_program_calendar(st, time);

  /* Midnight rollover protection when writing 23:59:59 */
  if (hal_st == HAL_OK &&
      time->hour == 23u && time->minute == 59u && time->second == 59u)
    {
      RTC_TimeTypeDef rbTime;
      RTC_DateTypeDef rbDate;

      memset(&rbTime, 0, sizeof(rbTime));
      memset(&rbDate, 0, sizeof(rbDate));
      (void)HAL_RTC_GetTime(&st->hrtc, &rbTime, RTC_FORMAT_BIN);
      (void)HAL_RTC_GetDate(&st->hrtc, &rbDate, RTC_FORMAT_BIN);
      if (rbTime.Hours == 0u)
        {
          hal_st = stm32h7_rtc_program_calendar(st, time);
        }
    }
  stm32h7_rtc_nvic_unlock(st->alarm_irqn);

  if (hal_st == HAL_TIMEOUT)
    {
      return stm32h7_rtc_res(OS_TIMEOUT, OS_RTC_ERR_CLOCK_NOT_READY);
    }

  if (hal_st != HAL_OK)
    {
      return stm32h7_rtc_res(OS_IO_ERROR, OS_RTC_ERR_CLOCK_NOT_READY);
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_rtc_set_alarm(os_rtc_backend *backend,
                                       uint8_t alarm_id,
                                       const os_rtc_alarm_config *cfg,
                                       os_deadline deadline,
                                       bool *out_already_due)
{
  stm32h7_rtc_state *st = OS_CONTAINER_OF(backend, stm32h7_rtc_state, backend);
  uint32_t hal_alarm = stm32h7_rtc_hal_alarm_id(alarm_id);
  uint32_t hal_flag = stm32h7_rtc_hal_alarm_flag(alarm_id);
  uint32_t ps = st->synch_prediv;
  RTC_AlarmTypeDef sAlarm;
  os_rtc_time q_time;
  int64_t sec_q = 0;
  uint32_t alrm_ss = ps;
  HAL_StatusTypeDef hal_st;
  irqstate_t eflags;

  (void)deadline;
  *out_already_due = false;

  memset(&sAlarm, 0, sizeof(sAlarm));
  sAlarm.Alarm = hal_alarm;
  sAlarm.AlarmTime.TimeFormat = RTC_HOURFORMAT12_AM;
  sAlarm.AlarmTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  sAlarm.AlarmTime.StoreOperation = RTC_STOREOPERATION_RESET;

  if (cfg->mode == OS_RTC_ALARM_ONCE_AT)
    {
      int64_t target_sec = 0;
      (void)os_rtc_time_to_unix(&cfg->time, &target_sec, NULL);
      q_time = cfg->time;
      sec_q = target_sec;

      if (cfg->time.subsec_ns > 0u)
        {
          uint64_t ticks =
            ((uint64_t)cfg->time.subsec_ns * ((uint64_t)ps + UINT64_C(1)) +
             UINT64_C(999999999)) / UINT64_C(1000000000);

          if (ticks >= ((uint64_t)ps + UINT64_C(1)))
            {
              sec_q = target_sec + 1;
              if (os_rtc_unix_to_time(sec_q, 0u, &q_time).code != OS_OK ||
                  q_time.year > STM32H7_RTC_MAX_YEAR)
                {
                  return stm32h7_rtc_res(OS_INVALID_ARGUMENT,
                                         OS_RTC_ERR_YEAR_RANGE);
                }
              alrm_ss = ps;
              sAlarm.AlarmSubSecondMask = RTC_ALARMSUBSECONDMASK_ALL;
            }
          else
            {
              alrm_ss = ps - (uint32_t)ticks;
              sAlarm.AlarmSubSecondMask = RTC_ALARMSUBSECONDMASK_NONE;
            }
        }
      else
        {
          alrm_ss = ps;
          sAlarm.AlarmSubSecondMask = RTC_ALARMSUBSECONDMASK_ALL;
        }

      sAlarm.AlarmTime.Hours = q_time.hour;
      sAlarm.AlarmTime.Minutes = q_time.minute;
      sAlarm.AlarmTime.Seconds = q_time.second;
      sAlarm.AlarmTime.SubSeconds = alrm_ss;
      sAlarm.AlarmMask = RTC_ALARMMASK_NONE;
      sAlarm.AlarmDateWeekDaySel = RTC_ALARMDATEWEEKDAYSEL_DATE;
      sAlarm.AlarmDateWeekDay = q_time.day;
    }
  else
    {
      uint32_t mm = cfg->match_mask;
      uint32_t mask = RTC_ALARMMASK_ALL;

      if ((mm & OS_RTC_MATCH_SECOND) != 0u)
        {
          mask &= ~RTC_ALARMMASK_SECONDS;
          sAlarm.AlarmTime.Seconds = cfg->time.second;
        }

      if ((mm & OS_RTC_MATCH_MINUTE) != 0u)
        {
          mask &= ~RTC_ALARMMASK_MINUTES;
          sAlarm.AlarmTime.Minutes = cfg->time.minute;
        }

      if ((mm & OS_RTC_MATCH_HOUR) != 0u)
        {
          mask &= ~RTC_ALARMMASK_HOURS;
          sAlarm.AlarmTime.Hours = cfg->time.hour;
        }

      if ((mm & OS_RTC_MATCH_WEEKDAY) != 0u)
        {
          mask &= ~RTC_ALARMMASK_DATEWEEKDAY;
          sAlarm.AlarmDateWeekDaySel = RTC_ALARMDATEWEEKDAYSEL_WEEKDAY;
          sAlarm.AlarmDateWeekDay = cfg->time.weekday;
        }
      else if ((mm & OS_RTC_MATCH_DAY) != 0u)
        {
          mask &= ~RTC_ALARMMASK_DATEWEEKDAY;
          sAlarm.AlarmDateWeekDaySel = RTC_ALARMDATEWEEKDAYSEL_DATE;
          sAlarm.AlarmDateWeekDay = cfg->time.day;
        }
      else
        {
          sAlarm.AlarmDateWeekDaySel = RTC_ALARMDATEWEEKDAYSEL_DATE;
          sAlarm.AlarmDateWeekDay = 1u;
        }

      if ((mm & OS_RTC_MATCH_SUBSECOND) != 0u)
        {
          uint64_t ticks =
            ((uint64_t)cfg->time.subsec_ns * ((uint64_t)ps + UINT64_C(1)) +
             UINT64_C(999999999)) / UINT64_C(1000000000);
          alrm_ss = (ticks >= ((uint64_t)ps + UINT64_C(1)))
                      ? 0u
                      : (ps - (uint32_t)ticks);
          sAlarm.AlarmTime.SubSeconds = alrm_ss;
          sAlarm.AlarmSubSecondMask = RTC_ALARMSUBSECONDMASK_NONE;
        }
      else
        {
          sAlarm.AlarmTime.SubSeconds = 0u;
          sAlarm.AlarmSubSecondMask = RTC_ALARMSUBSECONDMASK_ALL;
        }

      sAlarm.AlarmMask = mask;
      memset(&q_time, 0, sizeof(q_time));
    }

  stm32h7_rtc_nvic_lock(st->alarm_irqn);

  /* Disarm old alarm & clear ONLY this target alarm flag before updating state */
  hal_st = HAL_RTC_DeactivateAlarm(&st->hrtc, hal_alarm);
  if (hal_st != HAL_OK)
    {
      stm32h7_rtc_nvic_unlock(st->alarm_irqn);
      return stm32h7_rtc_res(hal_st == HAL_TIMEOUT ? OS_TIMEOUT : OS_IO_ERROR,
                             OS_RTC_ERR_CLOCK_NOT_READY);
    }

  __HAL_RTC_WRITEPROTECTION_DISABLE(&st->hrtc);
  __HAL_RTC_ALARM_CLEAR_FLAG(&st->hrtc, hal_flag);
  __HAL_RTC_WRITEPROTECTION_ENABLE(&st->hrtc);

  st->alarm_mode[alarm_id] = (uint8_t)cfg->mode;
  st->alarm_target[alarm_id] = q_time;
  st->alarm_active[alarm_id] = true;

  /* Guard EXTI17 IMR1/RTSR1 RMW inside HAL_RTC_SetAlarm_IT from GPIO EXTI races.
   * Because HAL_RTC_DeactivateAlarm just confirmed ALRxWF == 1, SetAlarm_IT
   * finishes in < 2 us with zero tick-polling wait.
   */
  eflags = up_irq_save();
  hal_st = HAL_RTC_SetAlarm_IT(&st->hrtc, &sAlarm, RTC_FORMAT_BIN);
  up_irq_restore(eflags);

  if (hal_st != HAL_OK)
    {
      st->alarm_active[alarm_id] = false;
      (void)HAL_RTC_DeactivateAlarm(&st->hrtc, hal_alarm);
      __HAL_RTC_WRITEPROTECTION_DISABLE(&st->hrtc);
      __HAL_RTC_ALARM_CLEAR_FLAG(&st->hrtc, hal_flag);
      __HAL_RTC_WRITEPROTECTION_ENABLE(&st->hrtc);
      stm32h7_rtc_nvic_unlock(st->alarm_irqn);
      return stm32h7_rtc_res(hal_st == HAL_TIMEOUT ? OS_TIMEOUT : OS_IO_ERROR,
                             OS_RTC_ERR_CLOCK_NOT_READY);
    }

  if (cfg->mode == OS_RTC_ALARM_ONCE_AT)
    {
      os_rtc_time now;
      int64_t now_sec = 0;
      uint32_t now_ssr = ps;
      irqstate_t sflags;

      sflags = spin_lock_irqsave(&st->lock);
      stm32h7_rtc_read_shadow_locked(st, &now, &now_ssr);
      spin_unlock_irqrestore(&st->lock, sflags);

      (void)os_rtc_time_to_unix(&now, &now_sec, NULL);

      /* SSR counts down from PREDIV_S -> 0: due once now_ssr <= alrm_ss */
      if ((now_sec > sec_q || (now_sec == sec_q && now_ssr <= alrm_ss)) &&
          (__HAL_RTC_ALARM_GET_FLAG(&st->hrtc, hal_flag) == 0u))
        {
          (void)HAL_RTC_DeactivateAlarm(&st->hrtc, hal_alarm);
          __HAL_RTC_WRITEPROTECTION_DISABLE(&st->hrtc);
          __HAL_RTC_ALARM_CLEAR_FLAG(&st->hrtc, hal_flag);
          __HAL_RTC_WRITEPROTECTION_ENABLE(&st->hrtc);
          st->alarm_active[alarm_id] = false;
          *out_already_due = true;
        }
    }

  stm32h7_rtc_nvic_unlock(st->alarm_irqn);
  return OS_RESULT_OK;
}

static os_result stm32h7_rtc_cancel_alarm(os_rtc_backend *backend,
                                          uint8_t alarm_id,
                                          os_deadline deadline)
{
  stm32h7_rtc_state *st = OS_CONTAINER_OF(backend, stm32h7_rtc_state, backend);
  uint32_t hal_alarm = stm32h7_rtc_hal_alarm_id(alarm_id);
  uint32_t hal_flag = stm32h7_rtc_hal_alarm_flag(alarm_id);
  HAL_StatusTypeDef hal_st;

  (void)deadline;

  stm32h7_rtc_nvic_lock(st->alarm_irqn);
  hal_st = HAL_RTC_DeactivateAlarm(&st->hrtc, hal_alarm);
  __HAL_RTC_WRITEPROTECTION_DISABLE(&st->hrtc);
  __HAL_RTC_ALARM_CLEAR_FLAG(&st->hrtc, hal_flag);
  __HAL_RTC_WRITEPROTECTION_ENABLE(&st->hrtc);
  __HAL_RTC_ALARM_EXTI_CLEAR_FLAG();
  st->alarm_active[alarm_id] = false;
  stm32h7_rtc_nvic_unlock(st->alarm_irqn);

  if (hal_st == HAL_TIMEOUT)
    {
      return stm32h7_rtc_res(OS_TIMEOUT, OS_RTC_ERR_CLOCK_NOT_READY);
    }

  return (hal_st == HAL_OK)
           ? OS_RESULT_OK
           : stm32h7_rtc_res(OS_IO_ERROR, OS_RTC_ERR_CLOCK_NOT_READY);
}

static os_result stm32h7_rtc_backup_read(os_rtc_backend *backend,
                                         uint32_t index,
                                         uint32_t *out_value,
                                         os_deadline deadline)
{
  stm32h7_rtc_state *st = OS_CONTAINER_OF(backend, stm32h7_rtc_state, backend);

  (void)deadline;
  *out_value = HAL_RTCEx_BKUPRead(&st->hrtc, index);
  return OS_RESULT_OK;
}

static os_result stm32h7_rtc_backup_write(os_rtc_backend *backend,
                                          uint32_t index,
                                          uint32_t value,
                                          os_deadline deadline)
{
  stm32h7_rtc_state *st = OS_CONTAINER_OF(backend, stm32h7_rtc_state, backend);

  (void)deadline;
  HAL_RTCEx_BKUPWrite(&st->hrtc, index, value);
  return OS_RESULT_OK;
}

static os_result stm32h7_rtc_set_calibration_ppb(os_rtc_backend *backend,
                                                 int32_t ppb,
                                                 os_deadline deadline)
{
  stm32h7_rtc_state *st = OS_CONTAINER_OF(backend, stm32h7_rtc_state, backend);
  int64_t scaled = (int64_t)ppb * INT64_C(1048576);
  int32_t steps;
  uint32_t calp;
  uint32_t calm;
  HAL_StatusTypeDef hal_st;

  (void)deadline;

  steps = (int32_t)((scaled >= 0
                       ? (scaled + INT64_C(500000000))
                       : (scaled - INT64_C(500000000))) /
                    INT64_C(1000000000));
  if (steps > 512)
    {
      steps = 512;
    }
  else if (steps < -511)
    {
      steps = -511;
    }

  if (steps > 0)
    {
      calp = RTC_SMOOTHCALIB_PLUSPULSES_SET;
      calm = (uint32_t)(512 - steps);
    }
  else
    {
      calp = RTC_SMOOTHCALIB_PLUSPULSES_RESET;
      calm = (uint32_t)(-steps);
    }

  stm32h7_rtc_nvic_lock(st->alarm_irqn);
  hal_st = HAL_RTCEx_SetSmoothCalib(&st->hrtc,
                                    RTC_SMOOTHCALIB_PERIOD_32SEC,
                                    calp,
                                    calm);
  stm32h7_rtc_nvic_unlock(st->alarm_irqn);

  if (hal_st == HAL_TIMEOUT)
    {
      return stm32h7_rtc_res(OS_TIMEOUT, OS_RTC_ERR_CLOCK_NOT_READY);
    }

  return (hal_st == HAL_OK)
           ? OS_RESULT_OK
           : stm32h7_rtc_res(OS_IO_ERROR, OS_RTC_ERR_CLOCK_NOT_READY);
}

static os_result stm32h7_rtc_get_calibration_ppb(os_rtc_backend *backend,
                                                 int32_t *out_ppb,
                                                 os_deadline deadline)
{
  stm32h7_rtc_state *st = OS_CONTAINER_OF(backend, stm32h7_rtc_state, backend);
  uint32_t period = LL_RTC_CAL_GetPeriod(st->hrtc.Instance);
  uint32_t calp = LL_RTC_CAL_IsPulseInserted(st->hrtc.Instance);
  uint32_t calm = LL_RTC_CAL_GetMinus(st->hrtc.Instance);
  int64_t denom;
  int64_t net_pulses;
  int64_t num;

  (void)deadline;

  if (period == LL_RTC_CALIB_PERIOD_8SEC)
    {
      denom = INT64_C(262144);
      net_pulses = (calp != 0u ? INT64_C(128) : INT64_C(0)) -
                   (int64_t)(calm >> 2);
    }
  else if (period == LL_RTC_CALIB_PERIOD_16SEC)
    {
      denom = INT64_C(524288);
      net_pulses = (calp != 0u ? INT64_C(256) : INT64_C(0)) -
                   (int64_t)(calm >> 1);
    }
  else
    {
      denom = INT64_C(1048576);
      net_pulses = (calp != 0u ? INT64_C(512) : INT64_C(0)) -
                   (int64_t)calm;
    }

  num = net_pulses * INT64_C(1000000000);
  *out_ppb = (int32_t)((num >= 0 ? (num + denom / 2) : (num - denom / 2)) /
                       denom);
  return OS_RESULT_OK;
}

static const os_rtc_backend_ops g_stm32h7_rtc_ops =
{
  .get_time            = stm32h7_rtc_get_time,
  .set_time            = stm32h7_rtc_set_time,
  .set_alarm           = stm32h7_rtc_set_alarm,
  .cancel_alarm        = stm32h7_rtc_cancel_alarm,
  .backup_read         = stm32h7_rtc_backup_read,
  .backup_write        = stm32h7_rtc_backup_write,
  .set_calibration_ppb = stm32h7_rtc_set_calibration_ppb,
  .get_calibration_ppb = stm32h7_rtc_get_calibration_ppb
};

/* =========================================================================
 * Alarm Interrupt Handler & HAL Callbacks (Zero Global Singleton)
 * =========================================================================
 */

static void stm32h7_rtc_handle_alarm_cb(RTC_HandleTypeDef *hrtc,
                                        uint8_t alarm_id)
{
  stm32h7_rtc_state *st = OS_CONTAINER_OF(hrtc, stm32h7_rtc_state, hrtc);
  bool should_notify = false;
  irqstate_t flags;

  flags = spin_lock_irqsave(&st->lock);
  if (st->alarm_active[alarm_id])
    {
      if (st->alarm_mode[alarm_id] == (uint8_t)OS_RTC_ALARM_ONCE_AT)
        {
          os_rtc_time now;
          uint32_t cur_ymd;
          uint32_t tgt_ymd;

          stm32h7_rtc_read_shadow_locked(st, &now, NULL);
          cur_ymd = ((uint32_t)now.year << 16) |
                    ((uint32_t)now.month << 8) |
                    (uint32_t)now.day;
          tgt_ymd = ((uint32_t)st->alarm_target[alarm_id].year << 16) |
                    ((uint32_t)st->alarm_target[alarm_id].month << 8) |
                    (uint32_t)st->alarm_target[alarm_id].day;

          if (cur_ymd >= tgt_ymd)
            {
              __HAL_RTC_WRITEPROTECTION_DISABLE(&st->hrtc);
              if (alarm_id == 0u)
                {
                  __HAL_RTC_ALARMA_DISABLE(&st->hrtc);
                  __HAL_RTC_ALARM_DISABLE_IT(&st->hrtc, RTC_IT_ALRA);
                  __HAL_RTC_ALARM_CLEAR_FLAG(&st->hrtc, RTC_FLAG_ALRAF);
                }
              else
                {
                  __HAL_RTC_ALARMB_DISABLE(&st->hrtc);
                  __HAL_RTC_ALARM_DISABLE_IT(&st->hrtc, RTC_IT_ALRB);
                  __HAL_RTC_ALARM_CLEAR_FLAG(&st->hrtc, RTC_FLAG_ALRBF);
                }
              __HAL_RTC_WRITEPROTECTION_ENABLE(&st->hrtc);

              st->alarm_active[alarm_id] = false;
              should_notify = true;
            }
        }
      else
        {
          should_notify = true;
        }
    }
  spin_unlock_irqrestore(&st->lock, flags);

  if (should_notify)
    {
      os_rtc_backend_on_alarm(&st->backend, alarm_id);
    }
}

void HAL_RTC_AlarmAEventCallback(RTC_HandleTypeDef *hrtc)
{
  stm32h7_rtc_handle_alarm_cb(hrtc, 0u);
}

void HAL_RTCEx_AlarmBEventCallback(RTC_HandleTypeDef *hrtc)
{
  stm32h7_rtc_handle_alarm_cb(hrtc, 1u);
}

static void stm32h7_rtc_irq(os_irq_listener *listener)
{
  stm32h7_rtc_state *st =
    OS_CONTAINER_OF(listener, stm32h7_rtc_state, irq_listener);

  HAL_RTC_AlarmIRQHandler(&st->hrtc);
  /* Ensure Cortex-M7 APB4 EXTI/ISR clear completes before IRQ exit */
  __DSB();
}

/* =========================================================================
 * Driver Probe (Zero-Stack Warm/Cold Init State Machine)
 * =========================================================================
 */

static os_result stm32h7_rtc_probe(
  const os_device_desc *dev,
  const struct stm32h7_rtc_driver_config *cfg)
{
  const struct stm32h7_irq_config *irq_cfg;
  stm32h7_rtc_state *st;
  uint32_t target_hal_src;
  uint16_t target_a;
  uint16_t target_s;
  uint8_t target_kind;
  uint32_t target_hz;
  bool fallback = false;
  uint32_t active_sel;
  uint32_t target_sel;
  bool is_warm;
  uint32_t start;
  HAL_StatusTypeDef hal_st;
  os_result res;

  /* Step 1: Gate 6 untrusted DTB validation */
  if (dev == NULL || dev->drv_priv == 0u || !stm32h7_rtc_cfg_valid(cfg))
    {
      return stm32h7_rtc_res(OS_INVALID_ARGUMENT, OS_RTC_ERR_NONE);
    }

  irq_cfg = stm32h7_find_irq_config(dev, 0u);
  if (irq_cfg == NULL || irq_cfg->irqn != RTC_Alarm_IRQn)
    {
      return stm32h7_rtc_res(OS_CONFIG_CONFLICT, OS_RTC_ERR_NONE);
    }

  /* Enable always-on APB4 RTCAPB interface clock (IsSessionParked = false) */
  res = os_device_clock_enable(dev);
  if (res.code != OS_OK)
    {
      return res;
    }

  /* Enable backup domain write access and keep DBP=1 across runtime */
  HAL_PWR_EnableBkUpAccess();
  start = HAL_GetTick();
  while (LL_PWR_IsEnabledBkUpAccess() == 0u)
    {
      if ((HAL_GetTick() - start) >= STM32H7_RTC_DBP_TIMEOUT_MS)
        {
          res = stm32h7_rtc_res(OS_UNAVAILABLE, OS_RTC_ERR_CLOCK_NOT_READY);
          goto err_clk;
        }
    }

  /* Step 2: Resolve final target oscillator (zero-stack LL/HAL macros) */
  target_hal_src = cfg->hal_clock_source;
  target_a = cfg->asynch_prediv;
  target_s = cfg->synch_prediv;
  target_kind = cfg->clock_source_kind;
  target_hz = cfg->clock_hz;

  if (target_kind == (uint8_t)OS_RTC_CLK_LSE)
    {
      if (!stm32h7_rtc_enable_lse(cfg->lse_drive, cfg->lse_startup_timeout_ms))
        {
          if (!cfg->fallback_to_lsi)
            {
              res = stm32h7_rtc_res(OS_UNAVAILABLE, OS_RTC_ERR_CLOCK_NOT_READY);
              goto err_clk;
            }

          target_hal_src = RCC_RTCCLKSOURCE_LSI;
          target_a = STM32H7_RTC_LSI_PREDIV_A;
          target_s = STM32H7_RTC_LSI_PREDIV_S;
          target_kind = (uint8_t)OS_RTC_CLK_LSI;
          target_hz = STM32H7_RTC_LSI_HZ;
          fallback = true;
        }
    }

  if (target_kind == (uint8_t)OS_RTC_CLK_LSI)
    {
      if (!stm32h7_rtc_enable_lsi(STM32H7_RTC_LSI_TIMEOUT_MS))
        {
          res = stm32h7_rtc_res(OS_UNAVAILABLE, OS_RTC_ERR_CLOCK_NOT_READY);
          goto err_clk;
        }
    }
  else if (target_kind == (uint8_t)OS_RTC_CLK_HSE_DIV)
    {
      if (__HAL_RCC_GET_FLAG(RCC_FLAG_HSERDY) == 0u)
        {
          res = stm32h7_rtc_res(OS_UNAVAILABLE, OS_RTC_ERR_CLOCK_NOT_READY);
          goto err_clk;
        }
    }

  /* Step 3: Initialize driver state and full RTC_HandleTypeDef */
  st = (stm32h7_rtc_state *)(uintptr_t)dev->drv_priv;
  memset(st, 0, sizeof(*st));
  spin_lock_init(&st->lock);
  st->dev = dev;
  st->alarm_irqn = irq_cfg->irqn;
  st->asynch_prediv = target_a;
  st->synch_prediv = target_s;
  st->irq_listener.on_irq = stm32h7_rtc_irq;

  st->hrtc.Instance = cfg->instance;
  st->hrtc.Init.HourFormat = RTC_HOURFORMAT_24;
  st->hrtc.Init.AsynchPrediv = target_a;
  st->hrtc.Init.SynchPrediv = target_s;
  st->hrtc.Init.OutPut = RTC_OUTPUT_DISABLE;
  st->hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  st->hrtc.Init.OutPutType = RTC_OUTPUT_TYPE_OPENDRAIN;
  st->hrtc.Init.OutPutRemap = RTC_OUTPUT_REMAP_NONE;
  st->hrtc.Lock = HAL_UNLOCKED;

  /* Step 4: Determine warm-reset / VBAT zero-erase takeover eligibility */
  active_sel = __HAL_RCC_GET_RTC_SOURCE();
  target_sel = target_hal_src & RCC_BDCR_RTCSEL;
  is_warm = (LL_RCC_IsEnabledRTC() != 0u) &&
            (active_sel == target_sel) &&
            (LL_RTC_GetAsynchPrescaler(RTC) == (uint32_t)target_a) &&
            (LL_RTC_GetSynchPrescaler(RTC) == (uint32_t)target_s) &&
            (LL_RTC_GetHourFormat(RTC) == LL_RTC_HOURFORMAT_24HOUR);

  if (is_warm)
    {
      /* Step 5: Warm takeover (preserve calendar & all 32 BKP0R..31R) */
      if (target_kind == (uint8_t)OS_RTC_CLK_HSE_DIV)
        {
          __HAL_RCC_RTC_CLKPRESCALER(target_hal_src);
        }

      st->hrtc.State = HAL_RTC_STATE_READY;
      if (LL_RTC_IsShadowRegBypassEnabled(RTC) != 0u)
        {
          (void)HAL_RTCEx_DisableBypassShadow(&st->hrtc);
        }

      __HAL_RTC_WRITEPROTECTION_DISABLE(&st->hrtc);
      hal_st = HAL_RTC_WaitForSynchro(&st->hrtc);
      __HAL_RTC_WRITEPROTECTION_ENABLE(&st->hrtc);
      if (hal_st != HAL_OK)
        {
          res = stm32h7_rtc_res(OS_UNAVAILABLE, OS_RTC_ERR_CLOCK_NOT_READY);
          goto err_clk;
        }
    }
  else
    {
      /* Step 6: Cold start, clock-source switch, or prescaler/format mismatch */
      bool did_bdrst = false;

      if (active_sel != target_sel)
        {
          if (active_sel != RCC_RTCCLKSOURCE_NO_CLK)
            {
              __HAL_RCC_BACKUPRESET_FORCE();
              __HAL_RCC_BACKUPRESET_RELEASE();
              did_bdrst = true;

              if (target_kind == (uint8_t)OS_RTC_CLK_LSE)
                {
                  if (!stm32h7_rtc_enable_lse(cfg->lse_drive,
                                              cfg->lse_startup_timeout_ms))
                    {
                      res = stm32h7_rtc_res(OS_UNAVAILABLE,
                                            OS_RTC_ERR_CLOCK_NOT_READY);
                      goto err_clk;
                    }
                }
              else if (target_kind == (uint8_t)OS_RTC_CLK_LSI)
                {
                  if (!stm32h7_rtc_enable_lsi(STM32H7_RTC_LSI_TIMEOUT_MS))
                    {
                      res = stm32h7_rtc_res(OS_UNAVAILABLE,
                                            OS_RTC_ERR_CLOCK_NOT_READY);
                      goto err_clk;
                    }
                }
            }

          __HAL_RCC_RTC_CONFIG(target_hal_src);
        }
      else if (target_kind == (uint8_t)OS_RTC_CLK_HSE_DIV)
        {
          __HAL_RCC_RTC_CLKPRESCALER(target_hal_src);
        }

      __HAL_RCC_RTC_ENABLE();

      if (!did_bdrst &&
          ((__HAL_RTC_IS_CALENDAR_INITIALIZED(&st->hrtc) != 0u) ||
           (LL_RTC_TIME_IsDayLightStoreEnabled(RTC) != 0u)))
        {
          /* Clear INITS/BKP so HAL_RTC_Init writes PRER/24h while preserving
           * all 32 user BKP0R..31R registers.
           */
          st->hrtc.State = HAL_RTC_STATE_READY;
          if (HAL_RTC_DeInit(&st->hrtc) != HAL_OK)
            {
              res = stm32h7_rtc_res(OS_UNAVAILABLE, OS_RTC_ERR_CLOCK_NOT_READY);
              goto err_clk;
            }
        }

      if (HAL_RTC_Init(&st->hrtc) != HAL_OK)
        {
          res = stm32h7_rtc_res(OS_UNAVAILABLE, OS_RTC_ERR_CLOCK_NOT_READY);
          goto err_clk;
        }
    }

  /* Step 7: Clear any stale Alarm A/B enable & EXTI17 flags on both paths */
  (void)HAL_RTC_DeactivateAlarm(&st->hrtc, RTC_ALARM_A);
  (void)HAL_RTC_DeactivateAlarm(&st->hrtc, RTC_ALARM_B);
  __HAL_RTC_WRITEPROTECTION_DISABLE(&st->hrtc);
  __HAL_RTC_ALARM_CLEAR_FLAG(&st->hrtc, RTC_FLAG_ALRAF);
  __HAL_RTC_ALARM_CLEAR_FLAG(&st->hrtc, RTC_FLAG_ALRBF);
  __HAL_RTC_WRITEPROTECTION_ENABLE(&st->hrtc);
  __HAL_RTC_ALARM_EXTI_CLEAR_FLAG();

  /* Step 8: Attach & enable RTC_Alarm_IRQn and register typed RTC backend */
  res = os_device_irq_attach(dev, 0u, &st->irq_listener);
  if (res.code != OS_OK)
    {
      goto err_clk;
    }

  res = os_device_irq_enable(dev);
  if (res.code != OS_OK)
    {
      (void)os_device_irq_detach(dev, 0u);
      goto err_clk;
    }

  st->backend.ops = &g_stm32h7_rtc_ops;
  st->backend.info.caps = OS_RTC_CAP_SUBSECOND |
                          OS_RTC_CAP_ALARM |
                          OS_RTC_CAP_BACKUP_REG |
                          OS_RTC_CAP_CALIBRATION;
  st->backend.info.clock_source = (os_rtc_clock_source)target_kind;
  st->backend.info.clock_hz = target_hz;
  st->backend.info.subsec_res_ns =
    (uint32_t)(UINT64_C(1000000000) / ((uint64_t)target_s + UINT64_C(1)));
  st->backend.info.min_calib_ppb = STM32H7_RTC_MIN_CALIB_PPB;
  st->backend.info.max_calib_ppb = STM32H7_RTC_MAX_CALIB_PPB;
  st->backend.info.min_year = STM32H7_RTC_MIN_YEAR;
  st->backend.info.max_year = STM32H7_RTC_MAX_YEAR;
  st->backend.info.alarm_count = STM32H7_RTC_ALARM_COUNT;
  st->backend.info.backup_reg_count = STM32H7_RTC_BACKUP_REG_COUNT;
  st->backend.initial_calendar_valid =
    (__HAL_RTC_IS_CALENDAR_INITIALIZED(&st->hrtc) != 0u) ||
    (LL_RTC_TIME_IsDayLightStoreEnabled(RTC) != 0u);
  st->backend.clock_fallback_active = fallback;

  res = os_rtc_register_device(dev, &st->backend);
  if (res.code != OS_OK)
    {
      /* Rollback IRQ & APB4 clock only; NEVER trigger BDRST and destroy BKPxR */
      os_device_irq_disable(dev);
      (void)os_device_irq_detach(dev, 0u);
      goto err_clk;
    }

  return OS_RESULT_OK;

err_clk:
  os_device_clock_disable(dev);
  return res;
}

OS_DRIVER_WITH_PRIV(stm32h7_rtc_driver,
                    struct stm32h7_rtc_driver_config,
                    stm32h7_rtc_priv_storage,
                    stm32h7_rtc_probe);
