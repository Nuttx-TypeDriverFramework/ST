#include "h7_test_common.h"

#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_variant.h>
#include <string.h>

#define STM32H723xx 1
#define g_stm32h7_clock_config      g_h723_test_clock_config
#define stm32h7_variant_supply_init h723_test_variant_supply_init
#define g_stm32h7_clock_variant_ops g_h723_test_clock_variant_ops

static stm32h7_clock_config_t g_h723_test_clock_config;

#if defined(__clang__)
#  pragma clang diagnostic push
#  pragma clang diagnostic ignored "-Wunknown-attributes"
#endif
#include <stm32h723_clock.c>
#if defined(__clang__)
#  pragma clang diagnostic pop
#endif

#undef g_stm32h7_clock_config
#undef stm32h7_variant_supply_init
#undef g_stm32h7_clock_variant_ops

int test_s3_bug8_h723_supply_init_ldo_and_bypass(void)
{
  /* 1. STM32H7_SUPPLY_LDO -> programs LL_PWR_LDO_SUPPLY */
  h7_mock_env_reset();
  memset(&g_h723_test_clock_config, 0, sizeof(g_h723_test_clock_config));
  g_h723_test_clock_config.supply_mode = STM32H7_SUPPLY_LDO;
  g_h7_mock.pwr_scuen  = 1u;
  g_h7_mock.pwr_actvos = 1u;
  g_h7_mock.pwr_supply = 0u;

  h723_test_variant_supply_init();
  TEST_CHECK(g_h7_mock.pwr_config_calls == 1u);
  TEST_CHECK(g_h7_mock.pwr_supply == LL_PWR_LDO_SUPPLY);

  /* 2. STM32H7_SUPPLY_EXTERNAL_BYPASS -> programs LL_PWR_EXTERNAL_SOURCE_SUPPLY */
  h7_mock_env_reset();
  memset(&g_h723_test_clock_config, 0, sizeof(g_h723_test_clock_config));
  g_h723_test_clock_config.supply_mode = STM32H7_SUPPLY_EXTERNAL_BYPASS;
  g_h7_mock.pwr_scuen  = 1u;
  g_h7_mock.pwr_actvos = 1u;
  g_h7_mock.pwr_supply = 0u;

  h723_test_variant_supply_init();
  TEST_CHECK(g_h7_mock.pwr_config_calls == 1u);
  TEST_CHECK(g_h7_mock.pwr_supply == LL_PWR_EXTERNAL_SOURCE_SUPPLY);

  /* 3. Already-locked SCUEN == 0 with matching supply -> succeeds with 0 writes */
  g_h7_mock.pwr_scuen        = 0u;
  g_h7_mock.pwr_config_calls = 0u;
  h723_test_variant_supply_init();
  TEST_CHECK(g_h7_mock.pwr_config_calls == 0u);
  TEST_CHECK(g_h7_mock.pwr_supply == LL_PWR_EXTERNAL_SOURCE_SUPPLY);

  return 0;
}
