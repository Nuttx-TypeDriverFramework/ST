#include "h7_test_common.h"

#include <errno.h>
#include <host_fault_inject.h>
#include <string.h>

#define nxsem_set_protocol(s, p) h7_test_record_sem_protocol((s), (p))
#include <stm32h7_ltdc.c>
#undef nxsem_set_protocol

int test_s4_bug2_ltdc_stop_scanout_ecanceled_no_spin(void)
{
  static stm32h7_ltdc_priv_storage priv_buf;
  static os_display_family_config_t fam_cfg;
  static struct stm32h7_ltdc_driver_config hw_cfg;
  static os_device_desc dev;
  stm32h7_ltdc_state *st;
  os_result rc;

  h7_mock_env_reset();
  memset(&priv_buf, 0, sizeof(priv_buf));
  memset(&fam_cfg, 0, sizeof(fam_cfg));
  memset(&hw_cfg, 0, sizeof(hw_cfg));
  memset(&dev, 0, sizeof(dev));

  hw_cfg.instance       = LTDC;
  hw_cfg.dma_master_id  = STM32H7_LTDC_MASTER_ID;
  hw_cfg.pixel_clock_hz = 33000000u;
  hw_cfg.default_format = (uint32_t)OS_PIXEL_FMT_RGB565;
  hw_cfg.width          = 480u;
  hw_cfg.height         = 272u;
  hw_cfg.hsw            = 41u;
  hw_cfg.hbp            = 2u;
  hw_cfg.hfp            = 2u;
  hw_cfg.vsh            = 10u;
  hw_cfg.vbp            = 2u;
  hw_cfg.vfp            = 2u;
  hw_cfg.pll3r_div      = 0u;
  hw_cfg.max_layers     = 2u;

  dev.name          = "ltdc0";
  dev.family        = OS_FAMILY_DISPLAY;
  dev.family_config = (uint8_t *)&fam_cfg;
  dev.hw_config     = (uint8_t *)&hw_cfg;
  dev.drv_priv      = (uintptr_t)&priv_buf;

  rc = stm32h7_ltdc_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_OK);

  st = (stm32h7_ltdc_state *)(uintptr_t)dev.drv_priv;

  /* S4-BUG-8 runtime verification: ISR-posted stop_reload_sem set to SEM_PRIO_NONE */
  TEST_CHECK(g_h7_mock.sem_prio_none_calls == 1u);
  TEST_CHECK(g_h7_mock.sem_prio_none_last == &st->stop_reload_sem);

  /* Put LTDC into active scanning state with VBR pending */
  st->clock_enabled      = true;
  st->scanning           = true;
  st->layer_enabled_mask = 1u;
  st->pending_layer_mask = 1u;
  LTDC->GCR              = LTDC_GCR_LTDCEN;
  LTDC->SRCR             = LTDC_SRCR_VBR;

  g_h7_mock.ltdc_imr_calls = 0u;
  g_h7_mock.ltdc_vbr_calls = 0u;
  host_fault_inject_reset();
  host_fault_inject_sem_wait_err(-ECANCELED, 10u);

  /* S4-BUG-2: OS_DEADLINE_INFINITE + -ECANCELED must break on 1st iteration
   * (hits == 1, zero spin!) and execute forced immediate reload (IMR).
   */
  rc = stm32h7_ltdc_stop_scanout(&st->backend, OS_DEADLINE_INFINITE);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(host_fault_inject_sem_wait_hits() == 1u);
  TEST_CHECK(g_h7_mock.ltdc_vbr_calls == 1u);
  TEST_CHECK(g_h7_mock.ltdc_imr_calls == 1u);
  TEST_CHECK((LTDC->SRCR & LTDC_RELOAD_IMMEDIATE) != 0u);
  TEST_CHECK(!st->clock_enabled);
  TEST_CHECK(!st->scanning);
  TEST_CHECK(!st->stopping);

  host_fault_inject_reset();
  nxsem_destroy(&st->stop_reload_sem);
  return 0;
}
