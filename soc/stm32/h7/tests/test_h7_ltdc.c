#include "h7_test_common.h"

#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_syscfg.h>
#include <errno.h>
#include <host_fault_inject.h>
#include <string.h>

static uint32_t  g_ltdc_pll3r_calls;
static uint8_t   g_ltdc_pll3r_last_r;
static os_result g_ltdc_pll3r_rc;
static uint32_t  g_ltdc_iocomp_calls;

static os_result ltdc_test_pll3r_reconfigure(uint8_t target_r)
{
  g_ltdc_pll3r_calls++;
  g_ltdc_pll3r_last_r = target_r;
  return g_ltdc_pll3r_rc;
}

static os_result ltdc_test_enable_io_comp(void)
{
  g_ltdc_iocomp_calls++;
  return OS_RESULT_OK;
}

#define nxsem_set_protocol(s, p)         h7_test_record_sem_protocol((s), (p))
#define stm32h7_pll3r_reconfigure(r)     ltdc_test_pll3r_reconfigure((r))
#define stm32h7_enable_io_compensation() ltdc_test_enable_io_comp()
#include <stm32h7_ltdc.c>
#undef stm32h7_enable_io_compensation
#undef stm32h7_pll3r_reconfigure
#undef nxsem_set_protocol

static void ltdc_init_valid_fixture(stm32h7_ltdc_priv_storage *priv_buf,
                                    os_display_family_config_t *fam_cfg,
                                    struct stm32h7_ltdc_driver_config *hw_cfg,
                                    struct stm32h7_irq_config irq_cfgs[2],
                                    os_resource res_list[2],
                                    os_device_desc *dev)
{
  h7_mock_env_reset();
  g_ltdc_pll3r_calls  = 0u;
  g_ltdc_pll3r_last_r = 0u;
  g_ltdc_pll3r_rc     = OS_RESULT_OK;
  g_ltdc_iocomp_calls = 0u;
  GPV->AXI_INI6_READ_QOS = 0u;

  memset(priv_buf, 0, sizeof(*priv_buf));
  memset(fam_cfg, 0, sizeof(*fam_cfg));
  memset(hw_cfg, 0, sizeof(*hw_cfg));
  memset(irq_cfgs, 0, sizeof(struct stm32h7_irq_config) * 2u);
  memset(res_list, 0, sizeof(os_resource) * 2u);
  memset(dev, 0, sizeof(*dev));

  irq_cfgs[0].irqn     = LTDC_IRQn;
  irq_cfgs[0].priority = 10u;
  irq_cfgs[1].irqn     = LTDC_ER_IRQn;
  irq_cfgs[1].priority = 10u;

  res_list[0].kind        = OS_RESOURCE_IRQ;
  res_list[0].config      = (const uint8_t *)&irq_cfgs[0];
  res_list[0].config_size = (uint32_t)sizeof(irq_cfgs[0]);
  res_list[1].kind        = OS_RESOURCE_IRQ;
  res_list[1].config      = (const uint8_t *)&irq_cfgs[1];
  res_list[1].config_size = (uint32_t)sizeof(irq_cfgs[1]);

  hw_cfg->instance       = LTDC;
  hw_cfg->dma_master_id  = STM32H7_LTDC_MASTER_ID;
  hw_cfg->pixel_clock_hz = 33000000u;
  hw_cfg->default_format = (uint32_t)OS_PIXEL_FMT_RGB565;
  hw_cfg->width          = 480u;
  hw_cfg->height         = 272u;
  hw_cfg->hsw            = 41u;
  hw_cfg->hbp            = 2u;
  hw_cfg->hfp            = 2u;
  hw_cfg->vsh            = 10u;
  hw_cfg->vbp            = 2u;
  hw_cfg->vfp            = 2u;
  hw_cfg->pll3r_div      = 0u;
  hw_cfg->max_layers     = 2u;

  dev->name           = "ltdc0";
  dev->family         = OS_FAMILY_DISPLAY;
  dev->family_config  = (uint8_t *)fam_cfg;
  dev->hw_config      = (uint8_t *)hw_cfg;
  dev->drv_priv       = (uintptr_t)priv_buf;
  dev->resources      = res_list;
  dev->resource_count = 2u;
}

int test_s4_bug2_ltdc_stop_scanout_ecanceled_no_spin(void)
{
  static stm32h7_ltdc_priv_storage priv_buf;
  static os_display_family_config_t fam_cfg;
  static struct stm32h7_ltdc_driver_config hw_cfg;
  static struct stm32h7_irq_config irq_cfgs[2];
  static os_resource res_list[2];
  static os_device_desc dev;
  stm32h7_ltdc_state *st;
  os_result rc;

  /* LTDC-P1-1: non-LTDC dma_master_id must fail closed before HW touch */
  ltdc_init_valid_fixture(&priv_buf, &fam_cfg, &hw_cfg, irq_cfgs, res_list, &dev);
  hw_cfg.dma_master_id = STM32H7_DMA2D_MASTER_ID;
  rc = stm32h7_ltdc_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_CONFIG_CONFLICT);
  TEST_CHECK(g_ltdc_iocomp_calls == 0u);
  TEST_CHECK(GPV->AXI_INI6_READ_QOS == 0u);

  /* LTDC-P2-2: default_format >= 32 rejected without UB shift */
  ltdc_init_valid_fixture(&priv_buf, &fam_cfg, &hw_cfg, irq_cfgs, res_list, &dev);
  hw_cfg.default_format = 32u;
  rc = stm32h7_ltdc_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_CONFIG_CONFLICT);
  TEST_CHECK(g_ltdc_iocomp_calls == 0u);

  /* LTDC-P2-1: IRQ slots 0 (LTDC_IRQn) & 1 (LTDC_ER_IRQn) validated BEFORE
   * SYSCFG I/O compensation, GPV AXI QoS, or PLL3R reprogramming.
   */
  ltdc_init_valid_fixture(&priv_buf, &fam_cfg, &hw_cfg, irq_cfgs, res_list, &dev);
  dev.resource_count = 1u; /* Missing LTDC_ER_IRQn */
  hw_cfg.pll3r_div   = 12u;
  rc = stm32h7_ltdc_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_CONFIG_CONFLICT);
  TEST_CHECK(g_ltdc_iocomp_calls == 0u);
  TEST_CHECK(GPV->AXI_INI6_READ_QOS == 0u);
  TEST_CHECK(g_ltdc_pll3r_calls == 0u);

  ltdc_init_valid_fixture(&priv_buf, &fam_cfg, &hw_cfg, irq_cfgs, res_list, &dev);
  irq_cfgs[0].irqn = LTDC_ER_IRQn; /* Swapped slot 0 */
  rc = stm32h7_ltdc_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_CONFIG_CONFLICT);
  TEST_CHECK(g_ltdc_iocomp_calls == 0u);
  TEST_CHECK(GPV->AXI_INI6_READ_QOS == 0u);

  /* LTDC-P1-2: non-zero pll3r_div delegates to stm32h7_pll3r_reconfigure() and
   * propagates OS_CONFIG_CONFLICT when shared I2C/ADC/USB mux owns PLL3R.
   */
  ltdc_init_valid_fixture(&priv_buf, &fam_cfg, &hw_cfg, irq_cfgs, res_list, &dev);
  hw_cfg.pll3r_div = 14u;
  g_ltdc_pll3r_rc  = (os_result){ OS_CONFIG_CONFLICT, OS_DOMAIN_PLATFORM, 0u, 0u };
  rc = stm32h7_ltdc_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_CONFIG_CONFLICT);
  TEST_CHECK(g_ltdc_pll3r_calls == 1u);
  TEST_CHECK(g_ltdc_pll3r_last_r == 14u);

  /* Valid probe with pll3r_div == 0u preserves no-op (zero reconfigure call) */
  ltdc_init_valid_fixture(&priv_buf, &fam_cfg, &hw_cfg, irq_cfgs, res_list, &dev);
  rc = stm32h7_ltdc_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_ltdc_pll3r_calls == 0u);
  TEST_CHECK(g_ltdc_iocomp_calls == 1u);
  TEST_CHECK(GPV->AXI_INI6_READ_QOS == STM32H7_LTDC_AXI_QOS_MAX);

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
