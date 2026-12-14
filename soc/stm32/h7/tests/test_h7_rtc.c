#include "h7_test_common.h"

#include <string.h>

typedef struct rtc_mock_rcc_regs
{
  volatile uint32_t BDCR;
} rtc_mock_rcc_regs;

static rtc_mock_rcc_regs g_rtc_mock_rcc;
static uint32_t          g_rtc_bkup_access_calls;
static uint32_t          g_rtc_bdrst_calls;
static uint32_t          g_rtc_nvic_pend_calls;
static IRQn_Type         g_rtc_nvic_pend_last;
static uint32_t          g_rtc_nvic_en_calls;
static uint32_t          g_rtc_nvic_dis_calls;
static uint32_t          g_rtc_exti_clear_calls;
static bool              g_rtc_wpr_unlocked;
static bool              g_rtc_sync_saw_wpr_unlocked;
static uint32_t          g_rtc_sync_calls;
static HAL_StatusTypeDef g_rtc_sync_rc;
static uint32_t          g_rtc_lsedrv_calls;

static void rtc_test_reset_hooks(void)
{
  g_rtc_mock_rcc.BDCR         = 0u;
  g_rtc_bkup_access_calls     = 0u;
  g_rtc_bdrst_calls           = 0u;
  g_rtc_nvic_pend_calls       = 0u;
  g_rtc_nvic_pend_last        = (IRQn_Type)0;
  g_rtc_nvic_en_calls         = 0u;
  g_rtc_nvic_dis_calls        = 0u;
  g_rtc_exti_clear_calls      = 0u;
  g_rtc_wpr_unlocked          = false;
  g_rtc_sync_saw_wpr_unlocked = false;
  g_rtc_sync_calls            = 0u;
  g_rtc_sync_rc               = HAL_OK;
  g_rtc_lsedrv_calls          = 0u;
}

static void rtc_test_enable_bkup(void)
{
  g_rtc_bkup_access_calls++;
  HAL_PWR_EnableBkUpAccess();
}

static void rtc_test_bdrst(bool force)
{
  if (force)
    {
      g_rtc_bdrst_calls++;
    }
  h7_mock_rcc_backup_reset(force);
}

static void rtc_test_nvic_set_pending(IRQn_Type irqn)
{
  g_rtc_nvic_pend_calls++;
  g_rtc_nvic_pend_last = irqn;
}

static void rtc_test_nvic_enable(IRQn_Type irqn)
{
  g_rtc_nvic_en_calls++;
  HAL_NVIC_EnableIRQ(irqn);
}

static void rtc_test_nvic_disable(IRQn_Type irqn)
{
  g_rtc_nvic_dis_calls++;
  HAL_NVIC_DisableIRQ(irqn);
}

static HAL_StatusTypeDef rtc_test_wait_for_synchro(RTC_HandleTypeDef *h)
{
  (void)h;
  g_rtc_sync_calls++;
  g_rtc_sync_saw_wpr_unlocked = g_rtc_wpr_unlocked;
  return g_rtc_sync_rc;
}

static bool rtc_test_is_rtcclksource(uint32_t src)
{
  uint32_t sel = src & RCC_BDCR_RTCSEL;
  uint32_t div = (src >> 12u) & UINT32_C(0x3F);
  uint32_t extra = src & ~(RCC_BDCR_RTCSEL | (UINT32_C(0x3F) << 12u));

  if (src == RCC_RTCCLKSOURCE_LSE || src == RCC_RTCCLKSOURCE_LSI)
    {
      return true;
    }

  return (sel == RCC_BDCR_RTCSEL) && (div >= 2u) && (div <= 63u) &&
         (extra == 0u);
}

#ifndef RCC_BDCR_LSEON
#  define RCC_BDCR_LSEON UINT32_C(0x00000001)
#endif
#ifndef RCC
#  define RCC (&g_rtc_mock_rcc)
#endif
#ifndef IS_RCC_RTCCLKSOURCE
#  define IS_RCC_RTCCLKSOURCE(s) rtc_test_is_rtcclksource((s))
#endif

#define HAL_PWR_EnableBkUpAccess()         rtc_test_enable_bkup()
#define HAL_NVIC_SetPendingIRQ(q)          rtc_test_nvic_set_pending((q))
#define HAL_NVIC_EnableIRQ(q)              rtc_test_nvic_enable((q))
#define HAL_NVIC_DisableIRQ(q)             rtc_test_nvic_disable((q))
#define HAL_RTC_WaitForSynchro(h)          rtc_test_wait_for_synchro((h))
#undef __HAL_RCC_BACKUPRESET_FORCE
#undef __HAL_RCC_BACKUPRESET_RELEASE
#define __HAL_RCC_BACKUPRESET_FORCE()      rtc_test_bdrst(true)
#define __HAL_RCC_BACKUPRESET_RELEASE()    rtc_test_bdrst(false)
#undef __HAL_RCC_LSEDRIVE_CONFIG
#define __HAL_RCC_LSEDRIVE_CONFIG(d)       do { (void)(d); g_rtc_lsedrv_calls++; } while (0)
#undef __HAL_RTC_WRITEPROTECTION_DISABLE
#undef __HAL_RTC_WRITEPROTECTION_ENABLE
#define __HAL_RTC_WRITEPROTECTION_DISABLE(h) do { (void)(h); g_rtc_wpr_unlocked = true; } while (0)
#define __HAL_RTC_WRITEPROTECTION_ENABLE(h)  do { (void)(h); g_rtc_wpr_unlocked = false; } while (0)
#undef __HAL_RTC_ALARM_EXTI_CLEAR_FLAG
#define __HAL_RTC_ALARM_EXTI_CLEAR_FLAG()  do { g_rtc_exti_clear_calls++; } while (0)

#include <stm32h7_rtc.c>

#undef HAL_RTC_WaitForSynchro
#undef HAL_NVIC_DisableIRQ
#undef HAL_NVIC_EnableIRQ
#undef HAL_NVIC_SetPendingIRQ
#undef HAL_PWR_EnableBkUpAccess

int test_s4_bug7_rtc_probe_balanced_clock_gating(void)
{
  static stm32h7_rtc_priv_storage priv_buf;
  static os_rtc_family_config_t fam_cfg;
  static struct stm32h7_rtc_driver_config hw_cfg;
  static struct stm32h7_irq_config irq_cfg;
  static os_resource res_list[1];
  static os_device_desc dev;
  stm32h7_rtc_state *st;
  os_rtc_alarm_config acfg;
  bool already_due = false;
  os_result rc;

  /* Prepare baseline valid RTC fixture */
  h7_mock_env_reset();
  rtc_test_reset_hooks();
  memset(&priv_buf, 0, sizeof(priv_buf));
  memset(&fam_cfg, 0, sizeof(fam_cfg));
  memset(&hw_cfg, 0, sizeof(hw_cfg));
  memset(&irq_cfg, 0, sizeof(irq_cfg));
  memset(&dev, 0, sizeof(dev));

  irq_cfg.irqn     = RTC_Alarm_IRQn;
  irq_cfg.priority = 10u;

  res_list[0].kind        = OS_RESOURCE_IRQ;
  res_list[0].config      = (const uint8_t *)&irq_cfg;
  res_list[0].config_size = (uint32_t)sizeof(irq_cfg);

  hw_cfg.instance               = RTC;
  hw_cfg.clock_hz               = 32768u;
  hw_cfg.hal_clock_source       = RCC_RTCCLKSOURCE_LSE;
  hw_cfg.lse_drive              = RCC_LSEDRIVE_LOW;
  hw_cfg.asynch_prediv          = 127u;
  hw_cfg.synch_prediv           = 255u;
  hw_cfg.lse_startup_timeout_ms = 2000u;
  hw_cfg.clock_source_kind      = (uint8_t)OS_RTC_CLK_LSE;
  hw_cfg.fallback_to_lsi        = true;

  dev.name           = "rtc0";
  dev.family         = OS_FAMILY_RTC;
  dev.family_config  = (uint8_t *)&fam_cfg;
  dev.hw_config      = (uint8_t *)&hw_cfg;
  dev.drv_priv       = (uintptr_t)&priv_buf;
  dev.resources      = res_list;
  dev.resource_count = 1u;

  /* RTC-P1-1: family / family_config checked BEFORE DBP or BDRST */
  g_h7_mock.rtc_source = RCC_RTCCLKSOURCE_LSI;
  dev.family_config    = NULL;
  rc = stm32h7_rtc_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_INVALID_ARGUMENT);
  TEST_CHECK(g_rtc_bkup_access_calls == 0u);
  TEST_CHECK(g_rtc_bdrst_calls == 0u);

  dev.family_config = (uint8_t *)&fam_cfg;
  dev.family        = OS_FAMILY_WDT;
  rc = stm32h7_rtc_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_INVALID_ARGUMENT);
  TEST_CHECK(g_rtc_bkup_access_calls == 0u);
  TEST_CHECK(g_rtc_bdrst_calls == 0u);
  dev.family = OS_FAMILY_RTC;

  /* RTC-P1-2: non-1 Hz prescaler & HSE_DIV > 1 MHz rejected before HW touch */
  hw_cfg.synch_prediv = 250u; /* 128 * 251 != 32768 */
  rc = stm32h7_rtc_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_INVALID_ARGUMENT);
  TEST_CHECK(g_rtc_bkup_access_calls == 0u);
  hw_cfg.synch_prediv = 255u;

  hw_cfg.clock_source_kind = (uint8_t)OS_RTC_CLK_HSE_DIV;
  hw_cfg.hal_clock_source  = RCC_BDCR_RTCSEL | (UINT32_C(8) << 12u);
  hw_cfg.clock_hz          = 1024000u; /* > 1 MHz even though 128*8000 exact */
  hw_cfg.asynch_prediv     = 127u;
  hw_cfg.synch_prediv      = 7999u;
  rc = stm32h7_rtc_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_INVALID_ARGUMENT);
  TEST_CHECK(g_rtc_bkup_access_calls == 0u);

  /* Restore valid 32768 Hz LSE config */
  hw_cfg.clock_source_kind = (uint8_t)OS_RTC_CLK_LSE;
  hw_cfg.hal_clock_source  = RCC_RTCCLKSOURCE_LSE;
  hw_cfg.clock_hz          = 32768u;
  hw_cfg.asynch_prediv     = 127u;
  hw_cfg.synch_prediv      = 255u;

  /* RTC-P3-1: LSEDRV skipped when LSEON already set (BDCR.LSEON == 1) */
  g_h7_mock.rtc_lse_ready = 0u;
  g_rtc_mock_rcc.BDCR     = RCC_BDCR_LSEON;
  TEST_CHECK(!stm32h7_rtc_enable_lse(RCC_LSEDRIVE_HIGH, 0u));
  TEST_CHECK(g_rtc_lsedrv_calls == 0u);
  g_rtc_mock_rcc.BDCR     = 0u;
  g_h7_mock.rtc_lse_ready = 1u;

  /* Case 1 (S4-BUG-7): Cold-start probe calls os_device_clock_enable() 0 times */
  g_h7_mock.rtc_enabled  = 0u;
  g_h7_mock.rtc_source   = RCC_RTCCLKSOURCE_NO_CLK;
  g_h7_mock.rtc_prediv_a = 127u;
  g_h7_mock.rtc_prediv_s = 255u;

  rc = stm32h7_rtc_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_h7_mock.clk_enable_calls == 0u);
  TEST_CHECK(g_h7_mock.clk_disable_calls == 0u);
  TEST_CHECK(g_h7_mock.rtc_init_calls == 1u);

  /* Case 2 (S4-BUG-7): Warm-reset takeover calls clock_enable() 0 times */
  g_h7_mock.clk_enable_calls  = 0u;
  g_h7_mock.clk_disable_calls = 0u;
  g_h7_mock.rtc_init_calls    = 0u;
  g_h7_mock.rtc_enabled       = 1u;
  g_h7_mock.rtc_source        = RCC_RTCCLKSOURCE_LSE;

  rc = stm32h7_rtc_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_h7_mock.clk_enable_calls == 0u);
  TEST_CHECK(g_h7_mock.clk_disable_calls == 0u);
  TEST_CHECK(g_h7_mock.rtc_init_calls == 0u);

  st = (stm32h7_rtc_state *)(uintptr_t)dev.drv_priv;

  /* RTC-P2-1(a) / G1-P1-9: EXTI17 clear + re-read peer flag -> SetPendingIRQ */
  g_rtc_nvic_pend_calls  = 0u;
  g_rtc_exti_clear_calls = 0u;
  RTC->ISR               = RTC_FLAG_ALRAF | RTC_FLAG_ALRBF;
  st->alarm_active[0]    = true;
  st->alarm_active[1]    = true;
  rc = stm32h7_rtc_cancel_alarm(&st->backend, 0u, OS_DEADLINE_INFINITE);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_rtc_exti_clear_calls == 1u);
  TEST_CHECK((RTC->ISR & RTC_FLAG_ALRAF) == 0u);
  TEST_CHECK((RTC->ISR & RTC_FLAG_ALRBF) != 0u);
  TEST_CHECK(g_rtc_nvic_pend_calls == 1u);
  TEST_CHECK(g_rtc_nvic_pend_last == RTC_Alarm_IRQn);
  TEST_CHECK(!st->alarm_active[0]);
  TEST_CHECK(st->alarm_active[1]);

  /* No peer set -> no SetPendingIRQ */
  g_rtc_nvic_pend_calls = 0u;
  rc = stm32h7_rtc_cancel_alarm(&st->backend, 1u, OS_DEADLINE_INFINITE);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_rtc_nvic_pend_calls == 0u);

  /* RTC-P2-1(b) / G1-P1-8 + R2-P2-5: RTC_WPR unlocked around WaitForSynchro;
   * timeout clears alarm_active[id] = false and unlocks alarm NVIC!
   */
  memset(&acfg, 0, sizeof(acfg));
  acfg.mode        = OS_RTC_ALARM_ONCE_AT;
  acfg.time.year   = 2026u;
  acfg.time.month  = 12u;
  acfg.time.day    = 9u;
  acfg.time.hour   = 12u;
  acfg.time.minute = 0u;
  acfg.time.second = 30u;

  g_rtc_sync_calls            = 0u;
  g_rtc_sync_saw_wpr_unlocked = false;
  g_rtc_sync_rc               = HAL_TIMEOUT;
  g_rtc_nvic_en_calls         = 0u;
  g_rtc_nvic_dis_calls        = 0u;
  rc = stm32h7_rtc_set_alarm(&st->backend, 0u, &acfg,
                             OS_DEADLINE_INFINITE, &already_due);
  TEST_CHECK(rc.code == OS_TIMEOUT);
  TEST_CHECK(rc.detail == (uint32_t)OS_RTC_ERR_CLOCK_NOT_READY);
  TEST_CHECK(g_rtc_sync_calls == 1u);
  TEST_CHECK(g_rtc_sync_saw_wpr_unlocked);
  TEST_CHECK(!g_rtc_wpr_unlocked); /* Re-locked after WaitForSynchro */
  TEST_CHECK(!st->alarm_active[0]);
  TEST_CHECK(g_rtc_nvic_dis_calls == g_rtc_nvic_en_calls);

  /* Success path also unlocks/relocks RTC_WPR around WaitForSynchro */
  g_rtc_sync_calls            = 0u;
  g_rtc_sync_saw_wpr_unlocked = false;
  g_rtc_sync_rc               = HAL_OK;
  rc = stm32h7_rtc_set_alarm(&st->backend, 0u, &acfg,
                             OS_DEADLINE_INFINITE, &already_due);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_rtc_sync_calls == 1u);
  TEST_CHECK(g_rtc_sync_saw_wpr_unlocked);
  TEST_CHECK(!g_rtc_wpr_unlocked);

  /* H-C5: Midnight (00:00:00) 2-RTCCLK shadow-register lag regression.
   * Target 2026-03-15 00:00:00: shadow still reads 2026-03-14 23:59:59 ->
   * MUST fire (not drop!) because now_sec + 1 >= target_sec.
   */
  memset(&acfg, 0, sizeof(acfg));
  acfg.mode        = OS_RTC_ALARM_ONCE_AT;
  acfg.time.year   = 2026u;
  acfg.time.month  = 3u;
  acfg.time.day    = 15u;
  acfg.time.hour   = 0u;
  acfg.time.minute = 0u;
  acfg.time.second = 0u;

  g_h7_mock.rtc_shadow_year   = 26u;
  g_h7_mock.rtc_shadow_month  = 3u;
  g_h7_mock.rtc_shadow_day    = 14u;
  g_h7_mock.rtc_shadow_hour   = 23u;
  g_h7_mock.rtc_shadow_minute = 59u;
  g_h7_mock.rtc_shadow_second = 50u;
  rc = stm32h7_rtc_set_alarm(&st->backend, 0u, &acfg,
                             OS_DEADLINE_INFINITE, &already_due);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(!already_due);
  TEST_CHECK(st->alarm_active[0]);

  g_h7_mock.rtc_alarm_cb_calls = 0u;
  g_h7_mock.rtc_shadow_second  = 59u; /* 2026-03-14 23:59:59 (1 s shadow lag) */
  HAL_RTC_AlarmAEventCallback(&st->hrtc);
  TEST_CHECK(g_h7_mock.rtc_alarm_cb_calls == 1u);
  TEST_CHECK(g_h7_mock.rtc_alarm_cb_last_id == 0u);
  TEST_CHECK(!st->alarm_active[0]);

  /* Earlier-month same-day match (target 2026-04-15 00:00:00, shadow reads
   * 2026-03-15 00:00:00) MUST NOT fire prematurely; fires once shadow reaches
   * 2026-04-15 00:00:00.
   */
  acfg.time.month = 4u;
  g_h7_mock.rtc_shadow_month  = 3u;
  g_h7_mock.rtc_shadow_day    = 14u;
  g_h7_mock.rtc_shadow_hour   = 23u;
  g_h7_mock.rtc_shadow_minute = 59u;
  g_h7_mock.rtc_shadow_second = 0u;
  rc = stm32h7_rtc_set_alarm(&st->backend, 1u, &acfg,
                             OS_DEADLINE_INFINITE, &already_due);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(!already_due);
  TEST_CHECK(st->alarm_active[1]);

  g_h7_mock.rtc_alarm_cb_calls = 0u;
  g_h7_mock.rtc_shadow_month   = 3u;
  g_h7_mock.rtc_shadow_day     = 15u;
  g_h7_mock.rtc_shadow_hour    = 0u;
  g_h7_mock.rtc_shadow_minute  = 0u;
  g_h7_mock.rtc_shadow_second  = 0u;
  HAL_RTCEx_AlarmBEventCallback(&st->hrtc);
  TEST_CHECK(g_h7_mock.rtc_alarm_cb_calls == 0u);
  TEST_CHECK(st->alarm_active[1]);

  g_h7_mock.rtc_shadow_month = 4u;
  HAL_RTCEx_AlarmBEventCallback(&st->hrtc);
  TEST_CHECK(g_h7_mock.rtc_alarm_cb_calls == 1u);
  TEST_CHECK(g_h7_mock.rtc_alarm_cb_last_id == 1u);
  TEST_CHECK(!st->alarm_active[1]);

  return 0;
}
