#include "h7_test_common.h"

#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_variant.h>
#include <stm32h7xx_ll_pwr.h>
#include <string.h>

#define STM32H743xx 1
#define g_stm32h7_clock_variant_ops      g_h743_test_clock_variant_ops
#define stm32h7_variant_max_sdmmc_ker_hz h743_test_max_sdmmc_ker_hz

#include <stm32h743_clock.c>

#undef stm32h7_variant_max_sdmmc_ker_hz
#undef g_stm32h7_clock_variant_ops

/* Shared test clock config defined alongside hoisted stm32h7_clock_common.c */
extern stm32h7_clock_config_t g_h7_test_clock_config;

int test_s3_bug7_h743_flash_latency_boundaries(void)
{
  static const struct
  {
    uint32_t vos;
    uint32_t hclk_hz;
    uint32_t exp_ws;
    uint32_t exp_delay;
  } cases[] =
  {
    /* VOS0 & VOS1 (RM0433 Table 17) */
    { PWR_REGULATOR_VOLTAGE_SCALE0,  70000000u, FLASH_LATENCY_0, FLASH_PROGRAMMING_DELAY_0 },
    { PWR_REGULATOR_VOLTAGE_SCALE0,  70000001u, FLASH_LATENCY_1, FLASH_PROGRAMMING_DELAY_1 },
    { PWR_REGULATOR_VOLTAGE_SCALE0, 140000000u, FLASH_LATENCY_1, FLASH_PROGRAMMING_DELAY_1 },
    { PWR_REGULATOR_VOLTAGE_SCALE0, 140000001u, FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_1 },
    { PWR_REGULATOR_VOLTAGE_SCALE0, 185000000u, FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_1 },
    { PWR_REGULATOR_VOLTAGE_SCALE0, 185000001u, FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_2 },
    { PWR_REGULATOR_VOLTAGE_SCALE0, 210000000u, FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_2 },
    { PWR_REGULATOR_VOLTAGE_SCALE0, 210000001u, FLASH_LATENCY_3, FLASH_PROGRAMMING_DELAY_2 },
    { PWR_REGULATOR_VOLTAGE_SCALE0, 225000000u, FLASH_LATENCY_3, FLASH_PROGRAMMING_DELAY_2 },
    { PWR_REGULATOR_VOLTAGE_SCALE0, 225000001u, FLASH_LATENCY_4, FLASH_PROGRAMMING_DELAY_2 },
    { PWR_REGULATOR_VOLTAGE_SCALE0, 240000000u, FLASH_LATENCY_4, FLASH_PROGRAMMING_DELAY_2 },

    { PWR_REGULATOR_VOLTAGE_SCALE1,  70000000u, FLASH_LATENCY_0, FLASH_PROGRAMMING_DELAY_0 },
    { PWR_REGULATOR_VOLTAGE_SCALE1, 140000000u, FLASH_LATENCY_1, FLASH_PROGRAMMING_DELAY_1 },
    { PWR_REGULATOR_VOLTAGE_SCALE1, 185000000u, FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_1 },
    { PWR_REGULATOR_VOLTAGE_SCALE1, 210000000u, FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_2 },
    { PWR_REGULATOR_VOLTAGE_SCALE1, 225000000u, FLASH_LATENCY_3, FLASH_PROGRAMMING_DELAY_2 },
    { PWR_REGULATOR_VOLTAGE_SCALE1, 240000000u, FLASH_LATENCY_4, FLASH_PROGRAMMING_DELAY_2 },

    /* VOS2 exact RM0433 Table 17 boundaries (165/166/200/220 MHz) */
    { PWR_REGULATOR_VOLTAGE_SCALE2,  55000000u, FLASH_LATENCY_0, FLASH_PROGRAMMING_DELAY_0 },
    { PWR_REGULATOR_VOLTAGE_SCALE2,  55000001u, FLASH_LATENCY_1, FLASH_PROGRAMMING_DELAY_1 },
    { PWR_REGULATOR_VOLTAGE_SCALE2, 110000000u, FLASH_LATENCY_1, FLASH_PROGRAMMING_DELAY_1 },
    { PWR_REGULATOR_VOLTAGE_SCALE2, 110000001u, FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_1 },
    { PWR_REGULATOR_VOLTAGE_SCALE2, 165000000u, FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_1 },
    { PWR_REGULATOR_VOLTAGE_SCALE2, 166000000u, FLASH_LATENCY_3, FLASH_PROGRAMMING_DELAY_2 },
    { PWR_REGULATOR_VOLTAGE_SCALE2, 200000000u, FLASH_LATENCY_3, FLASH_PROGRAMMING_DELAY_2 },
    { PWR_REGULATOR_VOLTAGE_SCALE2, 220000000u, FLASH_LATENCY_3, FLASH_PROGRAMMING_DELAY_2 },

    /* VOS3 exact RM0433 Table 17 boundaries (135/136/180/181/200/225 MHz) */
    { PWR_REGULATOR_VOLTAGE_SCALE3,  45000000u, FLASH_LATENCY_0, FLASH_PROGRAMMING_DELAY_0 },
    { PWR_REGULATOR_VOLTAGE_SCALE3,  45000001u, FLASH_LATENCY_1, FLASH_PROGRAMMING_DELAY_1 },
    { PWR_REGULATOR_VOLTAGE_SCALE3,  90000000u, FLASH_LATENCY_1, FLASH_PROGRAMMING_DELAY_1 },
    { PWR_REGULATOR_VOLTAGE_SCALE3,  90000001u, FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_1 },
    { PWR_REGULATOR_VOLTAGE_SCALE3, 135000000u, FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_1 },
    { PWR_REGULATOR_VOLTAGE_SCALE3, 136000000u, FLASH_LATENCY_3, FLASH_PROGRAMMING_DELAY_2 },
    { PWR_REGULATOR_VOLTAGE_SCALE3, 180000000u, FLASH_LATENCY_3, FLASH_PROGRAMMING_DELAY_2 },
    { PWR_REGULATOR_VOLTAGE_SCALE3, 181000000u, FLASH_LATENCY_4, FLASH_PROGRAMMING_DELAY_2 },
    { PWR_REGULATOR_VOLTAGE_SCALE3, 200000000u, FLASH_LATENCY_4, FLASH_PROGRAMMING_DELAY_2 },
    { PWR_REGULATOR_VOLTAGE_SCALE3, 225000000u, FLASH_LATENCY_4, FLASH_PROGRAMMING_DELAY_2 }
  };
  RCC_PeriphCLKInitTypeDef periph;
  uint32_t ws;
  uint32_t delay;
  size_t i;

  TEST_CHECK(g_h743_test_clock_variant_ops.flash_ws_table != NULL);
  TEST_CHECK(h743_test_max_sdmmc_ker_hz() == UINT32_C(240000000));
  TEST_CHECK(g_h743_test_clock_variant_ops.flash_ws_count > 0u);
  TEST_CHECK(g_h743_test_clock_variant_ops.set_xspi_clk_sel != NULL);
  TEST_CHECK(g_h743_test_clock_variant_ops.forbid_vos0_rev_y);
  TEST_CHECK(g_h743_test_clock_variant_ops.clear_vos0_overdrive != NULL);

  /* Verify clear_vos0_overdrive() clears SYSCFG->PWRCR.ODEN & checks ACTVOSRDY */
  h7_mock_env_reset();
  SYSCFG->PWRCR = 0u;
  TEST_CHECK(g_h743_test_clock_variant_ops.clear_vos0_overdrive());

  SYSCFG->PWRCR = SYSCFG_PWRCR_ODEN;
  g_h7_mock.pwr_actvos = 1u;
  TEST_CHECK(g_h743_test_clock_variant_ops.clear_vos0_overdrive());
  TEST_CHECK((SYSCFG->PWRCR & SYSCFG_PWRCR_ODEN) == 0u);

  SYSCFG->PWRCR = SYSCFG_PWRCR_ODEN;
  g_h7_mock.pwr_actvos = 0u;
  TEST_CHECK(!g_h743_test_clock_variant_ops.clear_vos0_overdrive());
  SYSCFG->PWRCR = 0u;
  g_h7_mock.pwr_actvos = 1u;

  for (i = 0u; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
      ws = UINT32_MAX;
      delay = UINT32_MAX;

      TEST_CHECK(stm32h7_clock_compute_flash_timing(
          &g_h743_test_clock_variant_ops,
          cases[i].vos, cases[i].hclk_hz, &ws, &delay));
      TEST_CHECK(ws == cases[i].exp_ws);
      TEST_CHECK(delay == cases[i].exp_delay);
    }

  /* Fail-fast above exact RM0433 ceilings (no UINT32_MAX catch-all) */
  TEST_CHECK(!stm32h7_clock_compute_flash_timing(
      &g_h743_test_clock_variant_ops, PWR_REGULATOR_VOLTAGE_SCALE0,
      UINT32_C(240000001), &ws, &delay));
  TEST_CHECK(!stm32h7_clock_compute_flash_timing(
      &g_h743_test_clock_variant_ops, PWR_REGULATOR_VOLTAGE_SCALE2,
      UINT32_C(220000001), &ws, &delay));
  TEST_CHECK(!stm32h7_clock_compute_flash_timing(
      &g_h743_test_clock_variant_ops, PWR_REGULATOR_VOLTAGE_SCALE3,
      UINT32_C(225000001), &ws, &delay));
  TEST_CHECK(!stm32h7_clock_compute_flash_timing(
      &g_h743_test_clock_variant_ops, PWR_REGULATOR_VOLTAGE_SCALE0,
      0u, &ws, &delay));

  memset(&periph, 0, sizeof(periph));
  g_h743_test_clock_variant_ops.set_xspi_clk_sel(&periph, RCC_QSPICLKSOURCE_PLL2);
  TEST_CHECK(periph.QspiClockSelection == RCC_QSPICLKSOURCE_PLL2);

  /* Verify hoisted supply init honors EXTERNAL_BYPASS */
  h7_mock_env_reset();
  memset(&g_h7_test_clock_config, 0, sizeof(g_h7_test_clock_config));
  g_h7_test_clock_config.supply_mode = STM32H7_SUPPLY_EXTERNAL_BYPASS;
  stm32h7_variant_supply_init();
  TEST_CHECK(g_h7_mock.pwr_supply == LL_PWR_EXTERNAL_SOURCE_SUPPLY);

  return 0;
}
