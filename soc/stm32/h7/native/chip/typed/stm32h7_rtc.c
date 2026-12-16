/* STM32H7 On-Chip RTC2 Typed Driver
 * (OS_FAMILY_RTC = 21u, OS_DOMAIN_RTC = 14u, Stage 20 SOC_INFRA)
 *
 * Silicon & Architecture Contract (designs/rtc.md §5):
 *  - 100% ST official HAL_RTC_* / HAL_RTCEx_* / LL_RTC_* / LL_RCC_* / LL_PWR_*
 *    APIs (zero stack-heavy RCC_*InitTypeDef structs).
 *  - Gate 6: validates dev->family, dev->family_config, exact 1 Hz prescaler,
 *    HSE_DIV <= 1 MHz, and RTC_Alarm_IRQn BEFORE touching DBP, LSE/LSI, or BDRST.
 *  - Warm-reset / VBAT zero-erase takeover preserving all 32 user BKP0R..31R
 *    registers (calendar_valid via INITS || RTC_CR.BKP, zero BKPxR encroachment).
 *  - Single-line NVIC Alarm IRQ masking + __DSB()/__ISB() isolates thread-mode
 *    RTC_WPR / RTC->CR sequences from Alarm ISR; race-free EXTI17 clear +
 *    __DSB() + peer alarm re-read + HAL_NVIC_SetPendingIRQ() (G1-P1-9);
 *    unlocked RTC_WPR around HAL_RTC_WaitForSynchro() in ONCE_AT (G1-P1-8).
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

#include "stm32h7_lsi_common.h"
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
#define STM32H7_RTC_LSI_PREDIV_A      UINT16_C(127)
#define STM32H7_RTC_LSI_PREDIV_S      UINT16_C(249)
#define STM32H7_RTC_MAX_HSE_DIV_HZ    UINT32_C(1000000)

_Static_assert(((uint32_t)STM32H7_RTC_LSI_PREDIV_A + 1u) *
               ((uint32_t)STM32H7_RTC_LSI_PREDIV_S + 1u) == LSI_VALUE,
               "RTC LSI prescalers must divide LSI_VALUE to exact 1 Hz");

typedef struct stm32h7_rtc_state
{
  os_rtc_backend    backend;
  os_irq_listener   irq_listener;
  RTC_HandleTypeDef hrtc;
  spinlock_t        lock;
  IRQn_Type         alarm_irqn;
  uint16_t          synch_prediv;
  uint8_t           alarm_mode[STM32H7_RTC_ALARM_COUNT];
  bool              alarm_active[STM32H7_RTC_ALARM_COUNT];
  int64_t           alarm_target_sec[STM32H7_RTC_ALARM_COUNT];
} stm32h7_rtc_state;

_Static_assert(sizeof(stm32h7_rtc_state) <= sizeof(stm32h7_rtc_priv_storage),
               "stm32h7_rtc_priv_storage too small for stm32h7_rtc_state");
_Static_assert(_Alignof(stm32h7_rtc_state) <= _Alignof(stm32h7_rtc_priv_storage),
               "stm32h7_rtc_priv_storage alignment insufficient");

typedef struct rtc_clock_plan
{
  uint32_t hal_src;
  uint32_t hz;
  uint16_t prediv_a;
  uint16_t prediv_s;
  uint8_t  kind;
  bool     fallback;
} rtc_clock_plan;

static inline os_result stm32h7_rtc_res(uint16_t code,
                                        os_rtc_error_detail detail)
{
  return (os_result){ code, OS_DOMAIN_RTC, 0u, (uint32_t)detail };
}

static inline os_result rtc_map_hal_status(HAL_StatusTypeDef hal_st)
{
  if (hal_st == HAL_OK)
    {
      return OS_RESULT_OK;
    }

  return stm32h7_rtc_res((hal_st == HAL_TIMEOUT) ? OS_TIMEOUT : OS_IO_ERROR,
                         OS_RTC_ERR_CLOCK_NOT_READY);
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

static inline void rtc_clear_alarm_flag(stm32h7_rtc_state *st, uint8_t alarm_id)
{
  uint32_t hal_flag = stm32h7_rtc_hal_alarm_flag(alarm_id);

  __HAL_RTC_WRITEPROTECTION_DISABLE(&st->hrtc);
  __HAL_RTC_ALARM_CLEAR_FLAG(&st->hrtc, hal_flag);
  __HAL_RTC_WRITEPROTECTION_ENABLE(&st->hrtc);
}

static inline bool rtc_peer_alarm_flag_is_set(const stm32h7_rtc_state *st,
                                              uint8_t alarm_id)
{
  uint32_t peer_flag = (alarm_id == 0u) ? RTC_FLAG_ALRBF : RTC_FLAG_ALRAF;
  return __HAL_RTC_ALARM_GET_FLAG(&st->hrtc, peer_flag) != 0u;
}

static inline uint64_t rtc_ns_to_ssr_ticks(uint32_t subsec_ns, uint32_t ps)
{
  return ((uint64_t)subsec_ns * ((uint64_t)ps + UINT64_C(1)) +
          UINT64_C(999999999)) / UINT64_C(1000000000);
}

static bool stm32h7_rtc_enable_lse(uint32_t lse_drive, uint32_t timeout_ms)
{
  os_deadline deadline;

  if (LL_RCC_LSE_IsReady() != 0u)
    {
      return true;
    }

  /* RM0433 §8.7.36 / RM0468 §8.7.36: LSEDRV may only be changed when LSEON=0.
   * ST LL does not expose LL_RCC_LSE_IsEnabled() for RCC->BDCR.LSEON.
   */
  if (READ_BIT(RCC->BDCR, RCC_BDCR_LSEON) == 0u)
    {
      __HAL_RCC_LSEDRIVE_CONFIG(lse_drive);
      LL_RCC_LSE_Enable();
    }

  deadline = (timeout_ms == 0u) ? OS_DEADLINE_IMMEDIATE
                                : OS_DEADLINE_MS(timeout_ms);
  while (LL_RCC_LSE_IsReady() == 0u)
    {
      if (os_typed_deadline_expired(deadline))
        {
          LL_RCC_LSE_Disable();
          return false;
        }
      os_typed_sleep_us(200u);
    }

  return true;
}

static bool stm32h7_rtc_enable_lsi(uint32_t timeout_ms)
{
  return stm32h7_lsi_enable_wait(timeout_ms).code == OS_OK;
}

static bool stm32h7_rtc_cfg_valid(const struct stm32h7_rtc_driver_config *cfg)
{
  uint64_t prod;

  if (cfg == NULL || cfg->instance != RTC || cfg->clock_hz == 0u)
    {
      return false;
    }

  if (cfg->asynch_prediv < 3u || cfg->asynch_prediv > 127u ||
      cfg->synch_prediv > 32767u)
    {
      return false;
    }

  /* RTC-P1-2: enforce exact 1 Hz ck_spre calendar clock */
  prod = ((uint64_t)cfg->asynch_prediv + UINT64_C(1)) *
         ((uint64_t)cfg->synch_prediv + UINT64_C(1));
  if (prod != (uint64_t)cfg->clock_hz)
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
        return (cfg->clock_hz <= STM32H7_RTC_MAX_HSE_DIV_HZ) &&
               ((cfg->hal_clock_source & RCC_BDCR_RTCSEL) == RCC_BDCR_RTCSEL) &&
               IS_RCC_RTCCLKSOURCE(cfg->hal_clock_source);

      default:
        return false;
    }
}

static void rtc_read_shadow_now(const stm32h7_rtc_state *st,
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

  out->year      = (uint16_t)(STM32H7_RTC_MIN_YEAR + (uint16_t)sDate.Year);
  out->month     = sDate.Month;
  out->day       = sDate.Date;
  out->hour      = sTime.Hours;
  out->minute    = sTime.Minutes;
  out->second    = sTime.Seconds;
  out->weekday   = sDate.WeekDay;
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
  rtc_read_shadow_now(st, out, NULL);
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

  sTime.Hours          = time->hour;
  sTime.Minutes        = time->minute;
  sTime.Seconds        = time->second;
  sTime.TimeFormat     = RTC_HOURFORMAT12_AM;
  sTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  sTime.StoreOperation = RTC_STOREOPERATION_SET;

  sDate.WeekDay = time->weekday;
  sDate.Month   = time->month;
  sDate.Date    = time->day;
  sDate.Year    = (uint8_t)(time->year - STM32H7_RTC_MIN_YEAR);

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
      os_rtc_time rb;
      rtc_read_shadow_now(st, &rb, NULL);
      if (rb.hour == 0u)
        {
          hal_st = stm32h7_rtc_program_calendar(st, time);
        }
    }
  stm32h7_rtc_nvic_unlock(st->alarm_irqn);

  return rtc_map_hal_status(hal_st);
}

static os_result rtc_build_alarm_once(const os_rtc_alarm_config *cfg,
                                      uint32_t ps,
                                      RTC_AlarmTypeDef *sAlarm,
                                      int64_t *out_sec_q,
                                      uint32_t *out_alrm_ss)
{
  int64_t target_sec = 0;
  os_rtc_time q_time = cfg->time;
  int64_t sec_q;
  uint32_t alrm_ss = ps;

  (void)os_rtc_time_to_unix(&cfg->time, &target_sec, NULL);
  sec_q = target_sec;

  if (cfg->time.subsec_ns > 0u)
    {
      uint64_t ticks = rtc_ns_to_ssr_ticks(cfg->time.subsec_ns, ps);

      if (ticks >= ((uint64_t)ps + UINT64_C(1)))
        {
          sec_q = target_sec + 1;
          if (os_rtc_unix_to_time(sec_q, 0u, &q_time).code != OS_OK ||
              q_time.year > STM32H7_RTC_MAX_YEAR)
            {
              return stm32h7_rtc_res(OS_INVALID_ARGUMENT,
                                     OS_RTC_ERR_YEAR_RANGE);
            }
          sAlarm->AlarmSubSecondMask = RTC_ALARMSUBSECONDMASK_ALL;
        }
      else
        {
          alrm_ss = ps - (uint32_t)ticks;
          sAlarm->AlarmSubSecondMask = RTC_ALARMSUBSECONDMASK_NONE;
        }
    }
  else
    {
      sAlarm->AlarmSubSecondMask = RTC_ALARMSUBSECONDMASK_ALL;
    }

  sAlarm->AlarmTime.Hours      = q_time.hour;
  sAlarm->AlarmTime.Minutes    = q_time.minute;
  sAlarm->AlarmTime.Seconds    = q_time.second;
  sAlarm->AlarmTime.SubSeconds = alrm_ss;
  sAlarm->AlarmMask            = RTC_ALARMMASK_NONE;
  sAlarm->AlarmDateWeekDaySel  = RTC_ALARMDATEWEEKDAYSEL_DATE;
  sAlarm->AlarmDateWeekDay     = q_time.day;

  *out_sec_q   = sec_q;
  *out_alrm_ss = alrm_ss;
  return OS_RESULT_OK;
}

static void rtc_build_alarm_recurring(const os_rtc_alarm_config *cfg,
                                      uint32_t ps,
                                      RTC_AlarmTypeDef *sAlarm)
{
  uint32_t mm = cfg->match_mask;
  uint32_t mask = RTC_ALARMMASK_ALL;

  if ((mm & OS_RTC_MATCH_SECOND) != 0u)
    {
      mask &= ~RTC_ALARMMASK_SECONDS;
      sAlarm->AlarmTime.Seconds = cfg->time.second;
    }
  if ((mm & OS_RTC_MATCH_MINUTE) != 0u)
    {
      mask &= ~RTC_ALARMMASK_MINUTES;
      sAlarm->AlarmTime.Minutes = cfg->time.minute;
    }
  if ((mm & OS_RTC_MATCH_HOUR) != 0u)
    {
      mask &= ~RTC_ALARMMASK_HOURS;
      sAlarm->AlarmTime.Hours = cfg->time.hour;
    }

  if ((mm & OS_RTC_MATCH_WEEKDAY) != 0u)
    {
      mask &= ~RTC_ALARMMASK_DATEWEEKDAY;
      sAlarm->AlarmDateWeekDaySel = RTC_ALARMDATEWEEKDAYSEL_WEEKDAY;
      sAlarm->AlarmDateWeekDay    = cfg->time.weekday;
    }
  else if ((mm & OS_RTC_MATCH_DAY) != 0u)
    {
      mask &= ~RTC_ALARMMASK_DATEWEEKDAY;
      sAlarm->AlarmDateWeekDaySel = RTC_ALARMDATEWEEKDAYSEL_DATE;
      sAlarm->AlarmDateWeekDay    = cfg->time.day;
    }
  else
    {
      sAlarm->AlarmDateWeekDaySel = RTC_ALARMDATEWEEKDAYSEL_DATE;
      sAlarm->AlarmDateWeekDay    = 1u;
    }

  if ((mm & OS_RTC_MATCH_SUBSECOND) != 0u)
    {
      uint64_t ticks = rtc_ns_to_ssr_ticks(cfg->time.subsec_ns, ps);
      sAlarm->AlarmTime.SubSeconds = (ticks >= ((uint64_t)ps + UINT64_C(1)))
                                       ? 0u
                                       : (ps - (uint32_t)ticks);
      sAlarm->AlarmSubSecondMask   = RTC_ALARMSUBSECONDMASK_NONE;
    }
  else
    {
      sAlarm->AlarmTime.SubSeconds = 0u;
      sAlarm->AlarmSubSecondMask   = RTC_ALARMSUBSECONDMASK_ALL;
    }

  sAlarm->AlarmMask = mask;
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
  int64_t sec_q = 0;
  uint32_t alrm_ss = ps;
  HAL_StatusTypeDef hal_st;
  irqstate_t eflags;

  (void)deadline;
  *out_already_due = false;

  memset(&sAlarm, 0, sizeof(sAlarm));
  sAlarm.Alarm                    = hal_alarm;
  sAlarm.AlarmTime.TimeFormat     = RTC_HOURFORMAT12_AM;
  sAlarm.AlarmTime.DayLightSaving = RTC_DAYLIGHTSAVING_NONE;
  sAlarm.AlarmTime.StoreOperation = RTC_STOREOPERATION_RESET;

  if (cfg->mode == OS_RTC_ALARM_ONCE_AT)
    {
      OS_TRY(rtc_build_alarm_once(cfg, ps, &sAlarm, &sec_q, &alrm_ss));
    }
  else
    {
      rtc_build_alarm_recurring(cfg, ps, &sAlarm);
    }

  stm32h7_rtc_nvic_lock(st->alarm_irqn);

  hal_st = HAL_RTC_DeactivateAlarm(&st->hrtc, hal_alarm);
  if (hal_st != HAL_OK)
    {
      stm32h7_rtc_nvic_unlock(st->alarm_irqn);
      return rtc_map_hal_status(hal_st);
    }

  rtc_clear_alarm_flag(st, alarm_id);

  st->alarm_mode[alarm_id]       = (uint8_t)cfg->mode;
  st->alarm_target_sec[alarm_id] = sec_q;
  st->alarm_active[alarm_id]     = true;

  /* Guard EXTI17 IMR1/RTSR1 RMW inside HAL_RTC_SetAlarm_IT from GPIO EXTI races.
   * ALRxWF == 1 was just verified by HAL_RTC_DeactivateAlarm (< 2 us, no wait).
   */
  eflags = up_irq_save();
  hal_st = HAL_RTC_SetAlarm_IT(&st->hrtc, &sAlarm, RTC_FORMAT_BIN);
  up_irq_restore(eflags);

  if (hal_st != HAL_OK)
    {
      st->alarm_active[alarm_id] = false;
      (void)HAL_RTC_DeactivateAlarm(&st->hrtc, hal_alarm);
      rtc_clear_alarm_flag(st, alarm_id);
      stm32h7_rtc_nvic_unlock(st->alarm_irqn);
      return rtc_map_hal_status(hal_st);
    }

  if (cfg->mode == OS_RTC_ALARM_ONCE_AT)
    {
      os_rtc_time now;
      int64_t now_sec = 0;
      uint32_t now_ssr = ps;
      irqstate_t sflags;

      /* RM0433 §46.6.4 / RM0468 §47.6.4: RSF is write-protected by RTC_WPR,
       * and HAL_RTC_WaitForSynchro() does NOT unlock it (G1-P1-8). Run with
       * only alarm NVIC masked (never under st->lock or up_irq_save!).
       */
      __HAL_RTC_WRITEPROTECTION_DISABLE(&st->hrtc);
      hal_st = HAL_RTC_WaitForSynchro(&st->hrtc);
      __HAL_RTC_WRITEPROTECTION_ENABLE(&st->hrtc);
      if (hal_st != HAL_OK)
        {
          (void)HAL_RTC_DeactivateAlarm(&st->hrtc, hal_alarm);
          rtc_clear_alarm_flag(st, alarm_id);
          sflags = spin_lock_irqsave(&st->lock);
          st->alarm_active[alarm_id] = false;
          spin_unlock_irqrestore(&st->lock, sflags);
          stm32h7_rtc_nvic_unlock(st->alarm_irqn);
          return stm32h7_rtc_res(OS_TIMEOUT, OS_RTC_ERR_CLOCK_NOT_READY);
        }

      sflags = spin_lock_irqsave(&st->lock);
      rtc_read_shadow_now(st, &now, &now_ssr);
      spin_unlock_irqrestore(&st->lock, sflags);

      (void)os_rtc_time_to_unix(&now, &now_sec, NULL);

      /* SSR counts down from PREDIV_S -> 0: due once now_ssr <= alrm_ss */
      if ((now_sec > sec_q || (now_sec == sec_q && now_ssr <= alrm_ss)) &&
          (__HAL_RTC_ALARM_GET_FLAG(&st->hrtc, hal_flag) == 0u))
        {
          (void)HAL_RTC_DeactivateAlarm(&st->hrtc, hal_alarm);
          rtc_clear_alarm_flag(st, alarm_id);
          sflags = spin_lock_irqsave(&st->lock);
          st->alarm_active[alarm_id] = false;
          spin_unlock_irqrestore(&st->lock, sflags);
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
  HAL_StatusTypeDef hal_st;

  (void)deadline;

  stm32h7_rtc_nvic_lock(st->alarm_irqn);
  hal_st = HAL_RTC_DeactivateAlarm(&st->hrtc, hal_alarm);
  rtc_clear_alarm_flag(st, alarm_id);
  __HAL_RTC_ALARM_EXTI_CLEAR_FLAG();
  __DSB();
  if (rtc_peer_alarm_flag_is_set(st, alarm_id))
    {
      /* Re-pend NVIC so a peer rising edge during EXTI17 clear is never lost */
      HAL_NVIC_SetPendingIRQ(st->alarm_irqn);
    }
  st->alarm_active[alarm_id] = false;
  stm32h7_rtc_nvic_unlock(st->alarm_irqn);

  return rtc_map_hal_status(hal_st);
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

  return rtc_map_hal_status(hal_st);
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
      denom      = INT64_C(262144);
      net_pulses = (calp != 0u ? INT64_C(128) : INT64_C(0)) -
                   (int64_t)(calm >> 2);
    }
  else if (period == LL_RTC_CALIB_PERIOD_16SEC)
    {
      denom      = INT64_C(524288);
      net_pulses = (calp != 0u ? INT64_C(256) : INT64_C(0)) -
                   (int64_t)(calm >> 1);
    }
  else
    {
      denom      = INT64_C(1048576);
      net_pulses = (calp != 0u ? INT64_C(512) : INT64_C(0)) -
                   (int64_t)calm;
    }

  num      = net_pulses * INT64_C(1000000000);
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
          int64_t now_sec = 0;

          rtc_read_shadow_now(st, &now, NULL);

          /* Allow up to 1 s shadow-register lag (RM0433/RM0468 2-RTCCLK sync)
           * so 00:00:00 midnight alarms fire even when TR/DR still reads
           * 23:59:59 of the previous day, while rejecting >= 28-day early
           * same-day-of-month hardware matches.
           */
          if (os_rtc_time_to_unix(&now, &now_sec, NULL).code == OS_OK &&
              now_sec + INT64_C(1) >= st->alarm_target_sec[alarm_id])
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
              should_notify              = true;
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
  /* Trailing AN321 __DSB() is centralized in stm32h7_irq_trampoline(). */
}

/* =========================================================================
 * Driver Probe Helpers (Zero-Stack Warm/Cold Init State Machine)
 * =========================================================================
 */

static os_result rtc_resolve_clock(
    const struct stm32h7_rtc_driver_config *cfg,
    rtc_clock_plan *plan)
{
  plan->hal_src  = cfg->hal_clock_source;
  plan->hz       = cfg->clock_hz;
  plan->prediv_a = cfg->asynch_prediv;
  plan->prediv_s = cfg->synch_prediv;
  plan->kind     = cfg->clock_source_kind;
  plan->fallback = false;

  if (plan->kind == (uint8_t)OS_RTC_CLK_LSE &&
      !stm32h7_rtc_enable_lse(cfg->lse_drive, cfg->lse_startup_timeout_ms))
    {
      if (!cfg->fallback_to_lsi)
        {
          return stm32h7_rtc_res(OS_UNAVAILABLE, OS_RTC_ERR_CLOCK_NOT_READY);
        }
      plan->hal_src  = RCC_RTCCLKSOURCE_LSI;
      plan->hz       = LSI_VALUE;
      plan->prediv_a = STM32H7_RTC_LSI_PREDIV_A;
      plan->prediv_s = STM32H7_RTC_LSI_PREDIV_S;
      plan->kind     = (uint8_t)OS_RTC_CLK_LSI;
      plan->fallback = true;
    }

  if (plan->kind == (uint8_t)OS_RTC_CLK_LSI)
    {
      if (!stm32h7_rtc_enable_lsi(STM32H7_RTC_LSI_TIMEOUT_MS))
        {
          return stm32h7_rtc_res(OS_UNAVAILABLE, OS_RTC_ERR_CLOCK_NOT_READY);
        }
    }
  else if (plan->kind == (uint8_t)OS_RTC_CLK_HSE_DIV &&
           __HAL_RCC_GET_FLAG(RCC_FLAG_HSERDY) == 0u)
    {
      return stm32h7_rtc_res(OS_UNAVAILABLE, OS_RTC_ERR_CLOCK_NOT_READY);
    }

  return OS_RESULT_OK;
}

static os_result rtc_init_warm(stm32h7_rtc_state *st,
                               const rtc_clock_plan *plan)
{
  HAL_StatusTypeDef hal_st;

  if (plan->kind == (uint8_t)OS_RTC_CLK_HSE_DIV)
    {
      __HAL_RCC_RTC_CLKPRESCALER(plan->hal_src);
    }

  st->hrtc.State = HAL_RTC_STATE_READY;
  if (LL_RTC_IsShadowRegBypassEnabled(st->hrtc.Instance) != 0u)
    {
      (void)HAL_RTCEx_DisableBypassShadow(&st->hrtc);
    }

  __HAL_RTC_WRITEPROTECTION_DISABLE(&st->hrtc);
  hal_st = HAL_RTC_WaitForSynchro(&st->hrtc);
  __HAL_RTC_WRITEPROTECTION_ENABLE(&st->hrtc);
  return (hal_st == HAL_OK)
           ? OS_RESULT_OK
           : stm32h7_rtc_res(OS_UNAVAILABLE, OS_RTC_ERR_CLOCK_NOT_READY);
}

static os_result rtc_init_cold(stm32h7_rtc_state *st,
                               const struct stm32h7_rtc_driver_config *cfg,
                               const rtc_clock_plan *plan,
                               uint32_t active_sel,
                               uint32_t target_sel)
{
  bool did_bdrst = false;

  if (active_sel != target_sel)
    {
      if (active_sel != RCC_RTCCLKSOURCE_NO_CLK)
        {
          __HAL_RCC_BACKUPRESET_FORCE();
          __HAL_RCC_BACKUPRESET_RELEASE();
          did_bdrst = true;

          if (plan->kind == (uint8_t)OS_RTC_CLK_LSE &&
              !stm32h7_rtc_enable_lse(cfg->lse_drive,
                                      cfg->lse_startup_timeout_ms))
            {
              return stm32h7_rtc_res(OS_UNAVAILABLE,
                                     OS_RTC_ERR_CLOCK_NOT_READY);
            }
          if (plan->kind == (uint8_t)OS_RTC_CLK_LSI &&
              !stm32h7_rtc_enable_lsi(STM32H7_RTC_LSI_TIMEOUT_MS))
            {
              return stm32h7_rtc_res(OS_UNAVAILABLE,
                                     OS_RTC_ERR_CLOCK_NOT_READY);
            }
        }

      __HAL_RCC_RTC_CONFIG(plan->hal_src);
    }
  else if (plan->kind == (uint8_t)OS_RTC_CLK_HSE_DIV)
    {
      __HAL_RCC_RTC_CLKPRESCALER(plan->hal_src);
    }

  __HAL_RCC_RTC_ENABLE();

  if (!did_bdrst &&
      ((__HAL_RTC_IS_CALENDAR_INITIALIZED(&st->hrtc) != 0u) ||
       (LL_RTC_TIME_IsDayLightStoreEnabled(st->hrtc.Instance) != 0u)))
    {
      /* Clear INITS/BKP so HAL_RTC_Init writes PRER/24h while preserving
       * all 32 user BKP0R..31R registers.
       */
      st->hrtc.State = HAL_RTC_STATE_READY;
      if (HAL_RTC_DeInit(&st->hrtc) != HAL_OK)
        {
          return stm32h7_rtc_res(OS_UNAVAILABLE, OS_RTC_ERR_CLOCK_NOT_READY);
        }
    }

  return (HAL_RTC_Init(&st->hrtc) == HAL_OK)
           ? OS_RESULT_OK
           : stm32h7_rtc_res(OS_UNAVAILABLE, OS_RTC_ERR_CLOCK_NOT_READY);
}

static os_result rtc_enable_bkup_access(void)
{
  os_deadline deadline = OS_DEADLINE_MS(STM32H7_RTC_DBP_TIMEOUT_MS);

  HAL_PWR_EnableBkUpAccess();
  while (LL_PWR_IsEnabledBkUpAccess() == 0u)
    {
      if (os_typed_deadline_expired(deadline))
        {
          return stm32h7_rtc_res(OS_UNAVAILABLE, OS_RTC_ERR_CLOCK_NOT_READY);
        }
      os_typed_sleep_us(200u);
    }

  return OS_RESULT_OK;
}

static void rtc_populate_backend(stm32h7_rtc_state *st,
                                 const struct stm32h7_rtc_driver_config *cfg,
                                 const rtc_clock_plan *plan)
{
  st->backend.ops                   = &g_stm32h7_rtc_ops;
  st->backend.info.caps             = OS_RTC_CAP_SUBSECOND |
                                      OS_RTC_CAP_ALARM |
                                      OS_RTC_CAP_BACKUP_REG |
                                      OS_RTC_CAP_CALIBRATION;
  st->backend.info.clock_source     = (os_rtc_clock_source)plan->kind;
  st->backend.info.clock_hz         = plan->hz;
  st->backend.info.subsec_res_ns    =
      (uint32_t)(UINT64_C(1000000000) / ((uint64_t)plan->prediv_s + UINT64_C(1)));
  st->backend.info.min_calib_ppb    = STM32H7_RTC_MIN_CALIB_PPB;
  st->backend.info.max_calib_ppb    = STM32H7_RTC_MAX_CALIB_PPB;
  st->backend.info.min_year         = STM32H7_RTC_MIN_YEAR;
  st->backend.info.max_year         = STM32H7_RTC_MAX_YEAR;
  st->backend.info.alarm_count      = STM32H7_RTC_ALARM_COUNT;
  st->backend.info.backup_reg_count = STM32H7_RTC_BACKUP_REG_COUNT;
  st->backend.initial_calendar_valid =
      (__HAL_RTC_IS_CALENDAR_INITIALIZED(&st->hrtc) != 0u) ||
      (LL_RTC_TIME_IsDayLightStoreEnabled(cfg->instance) != 0u);
  st->backend.clock_fallback_active = plan->fallback;
}

static os_result rtc_init_state_and_hw(
    stm32h7_rtc_state *st,
    const struct stm32h7_rtc_driver_config *cfg,
    const rtc_clock_plan *plan)
{
  uint32_t active_sel;
  uint32_t target_sel;
  bool is_warm;
  os_result res;

  memset(st, 0, sizeof(*st));
  spin_lock_init(&st->lock);
  st->alarm_irqn               = RTC_Alarm_IRQn;
  st->synch_prediv             = plan->prediv_s;
  st->irq_listener.on_irq      = stm32h7_rtc_irq;
  st->hrtc.Instance            = cfg->instance;
  st->hrtc.Init.HourFormat     = RTC_HOURFORMAT_24;
  st->hrtc.Init.AsynchPrediv   = plan->prediv_a;
  st->hrtc.Init.SynchPrediv    = plan->prediv_s;
  st->hrtc.Init.OutPut         = RTC_OUTPUT_DISABLE;
  st->hrtc.Init.OutPutPolarity = RTC_OUTPUT_POLARITY_HIGH;
  st->hrtc.Init.OutPutType     = RTC_OUTPUT_TYPE_OPENDRAIN;
  st->hrtc.Init.OutPutRemap    = RTC_OUTPUT_REMAP_NONE;
  st->hrtc.Lock                = HAL_UNLOCKED;

  active_sel = __HAL_RCC_GET_RTC_SOURCE();
  target_sel = plan->hal_src & RCC_BDCR_RTCSEL;
  is_warm    = (LL_RCC_IsEnabledRTC() != 0u) &&
               (active_sel == target_sel) &&
               (LL_RTC_GetAsynchPrescaler(cfg->instance) == (uint32_t)plan->prediv_a) &&
               (LL_RTC_GetSynchPrescaler(cfg->instance) == (uint32_t)plan->prediv_s) &&
               (LL_RTC_GetHourFormat(cfg->instance) == LL_RTC_HOURFORMAT_24HOUR);

  res = is_warm
          ? rtc_init_warm(st, plan)
          : rtc_init_cold(st, cfg, plan, active_sel, target_sel);
  if (res.code != OS_OK)
    {
      return res;
    }

  /* Clear any stale Alarm A/B enable & EXTI17 flags on both warm/cold paths */
  (void)HAL_RTC_DeactivateAlarm(&st->hrtc, RTC_ALARM_A);
  (void)HAL_RTC_DeactivateAlarm(&st->hrtc, RTC_ALARM_B);
  rtc_clear_alarm_flag(st, 0u);
  rtc_clear_alarm_flag(st, 1u);
  __HAL_RTC_ALARM_EXTI_CLEAR_FLAG();
  return OS_RESULT_OK;
}

static os_result stm32h7_rtc_probe(
    const os_device_desc *dev,
    const struct stm32h7_rtc_driver_config *cfg)
{
  stm32h7_rtc_state *st;
  rtc_clock_plan plan;
  os_result res;

  /* Gate 6: validate ALL DTB inputs BEFORE touching DBP, LSE/LSI, or BDRST */
  if (dev == NULL || cfg == NULL || dev->family != OS_FAMILY_RTC ||
      dev->family_config == NULL)
    {
      return stm32h7_rtc_res(OS_INVALID_ARGUMENT, OS_RTC_ERR_NONE);
    }

  if (dev->drv_priv == 0u)
    {
      return stm32h7_rtc_res(OS_UNAVAILABLE, OS_RTC_ERR_NONE);
    }

  if (!stm32h7_rtc_cfg_valid(cfg))
    {
      return stm32h7_rtc_res(OS_INVALID_ARGUMENT, OS_RTC_ERR_NONE);
    }

  if (stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 1u ||
      !stm32h7_probe_check_irq(dev, 0u, RTC_Alarm_IRQn))
    {
      return stm32h7_rtc_res(OS_CONFIG_CONFLICT, OS_RTC_ERR_NONE);
    }

  /* boot.c Phase A already enabled APB4 RTCAPBEN; RtcFamily.IsSessionParked
   * is false so boot.c owns disabling it on probe failure or reset.
   */
  OS_TRY(rtc_enable_bkup_access());
  OS_TRY(rtc_resolve_clock(cfg, &plan));

  st = (stm32h7_rtc_state *)(uintptr_t)dev->drv_priv;
  res = rtc_init_state_and_hw(st, cfg, &plan);
  if (res.code != OS_OK)
    {
      goto err_clear;
    }

  res = os_device_irq_attach(dev, 0u, &st->irq_listener);
  if (res.code != OS_OK)
    {
      goto err_clear;
    }

  res = os_device_irq_enable(dev);
  if (res.code != OS_OK)
    {
      goto err_detach;
    }

  rtc_populate_backend(st, cfg, &plan);
  res = os_rtc_register_device(dev, &st->backend);
  if (res.code != OS_OK)
    {
      /* Rollback IRQ only (boot.c disables APB4 clock on probe failure);
       * NEVER trigger BDRST and destroy BKPxR.
       */
      os_device_irq_disable(dev);
      goto err_detach;
    }

  return OS_RESULT_OK;

err_detach:
  (void)os_device_irq_detach(dev, 0u);
err_clear:
  memset(st, 0, sizeof(*st));
  return res;
}

static uintptr_t stm32h7_rtc_exclusive_mmio(
    const struct stm32h7_rtc_driver_config *cfg)
{
  return (uintptr_t)cfg->instance;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_rtc_driver,
                       struct stm32h7_rtc_driver_config,
                       stm32h7_rtc_priv_storage,
                       stm32h7_rtc_probe,
                       0u,
                       1u,
                       stm32h7_rtc_exclusive_mmio);
