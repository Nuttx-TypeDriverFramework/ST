#include "h7_test_common.h"

#include <string.h>

#include <stm32h7_rtc.c>

int test_s4_bug7_rtc_probe_balanced_clock_gating(void)
{
  static stm32h7_rtc_priv_storage priv_buf;
  static struct stm32h7_rtc_driver_config hw_cfg;
  static struct stm32h7_irq_config irq_cfg;
  static os_resource res_list[1];
  static os_device_desc dev;
  os_result rc;

  /* Case 1: Cold-start probe must call os_device_clock_enable() ZERO times
   * (boot.c Phase A already enabled RTCAPBEN and IsSessionParked == false keeps it on).
   */
  h7_mock_env_reset();
  memset(&priv_buf, 0, sizeof(priv_buf));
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
  dev.hw_config      = (uint8_t *)&hw_cfg;
  dev.drv_priv       = (uintptr_t)&priv_buf;
  dev.resources      = res_list;
  dev.resource_count = 1u;

  g_h7_mock.rtc_enabled  = 0u;
  g_h7_mock.rtc_source   = RCC_RTCCLKSOURCE_NO_CLK;
  g_h7_mock.rtc_prediv_a = 127u;
  g_h7_mock.rtc_prediv_s = 255u;

  rc = stm32h7_rtc_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_h7_mock.clk_enable_calls == 0u);
  TEST_CHECK(g_h7_mock.clk_disable_calls == 0u);
  TEST_CHECK(g_h7_mock.rtc_init_calls == 1u);

  /* Case 2: Warm-reset takeover probe also calls os_device_clock_enable() ZERO times */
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

  return 0;
}
