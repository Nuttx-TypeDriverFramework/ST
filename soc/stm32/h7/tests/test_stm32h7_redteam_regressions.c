/* Host Clang ASan Regression Suite covering 100% of all 17 STM32H7 red-team fixes:
 *   S3-BUG-1..8 (FDCAN, MDMA, DMA, UART, SPI, H743 Clock, H723 Clock)
 *   S4-BUG-1..9 (RNG, LTDC, Internal Flash, ADC, DAC, RTC, SEM_PRIO_NONE)
 *
 * Each translation unit directly compiles and executes the REAL STM32H7 driver
 * C implementation against minimal host mock HAL/LL/CMSIS registers.
 */
#include "h7_test_common.h"

#include <stdio.h>

typedef struct h7_test_case
{
  const char *bug_id;
  const char *name;
  int       (*fn)(void);
} h7_test_case;

int main(void)
{
  static const h7_test_case cases[] =
  {
    { "S3-BUG-1",           "fdcan_poll_rx_fault_inject",                test_s3_bug1_fdcan_poll_rx_fault_inject },
    { "S3-BUG-2",           "mdma_unclaimed_isr_quench",                 test_s3_bug2_mdma_unclaimed_isr_quench },
    { "S3-BUG-3",           "mdma_concurrent_claim_release_ecanceled",   test_s3_bug3_mdma_concurrent_claim_release_ecanceled },
    { "S3-BUG-4",           "dma_get_ndtr_vs_release_race",              test_s3_bug4_dma_get_ndtr_vs_release_race },
    { "S3-BUG-5",           "uart_rx_write_index_vs_stop_race",          test_s3_bug5_uart_rx_write_index_vs_stop_race },
    { "S3-BUG-6",           "spi_16b_fifo_txpie_throttle",               test_s3_bug6_spi_16b_fifo_txpie_throttle },
    { "S3-BUG-7",           "h743_flash_latency_boundaries",             test_s3_bug7_h743_flash_latency_boundaries },
    { "S3-BUG-8",           "h723_supply_init_ldo_and_bypass",           test_s3_bug8_h723_supply_init_ldo_and_bypass },
    { "S4-BUG-1",           "rng_seis_drdy_immediate",                   test_s4_bug1_rng_seis_drdy_immediate },
    { "S4-BUG-2+S4-BUG-8",  "ltdc_stop_scanout_ecanceled_no_spin",       test_s4_bug2_ltdc_stop_scanout_ecanceled_no_spin },
    { "S4-BUG-3+S4-BUG-8",  "iflash_xip_exit_under_held_sem_ecanceled",  test_s4_bug3_iflash_xip_exit_under_held_sem_ecanceled },
    { "S4-BUG-4",           "adc_irq_unregister_ecanceled_contended",    test_s4_bug4_adc_irq_unregister_ecanceled_contended },
    { "S4-BUG-5+S4-BUG-8",  "adc_ch_close_ecanceled_contended",          test_s4_bug5_adc_ch_close_ecanceled_contended },
    { "S4-BUG-6+S4-BUG-9",  "dac_cr_spinlock_and_twakeup_order",         test_s4_bug6_s4_bug9_dac_cr_spinlock_and_twakeup_order },
    { "S4-BUG-7",           "rtc_probe_balanced_clock_gating",           test_s4_bug7_rtc_probe_balanced_clock_gating },
    { "W1-EARLY-UART",      "early_uart_primask_handoff_baud",           test_w1_early_uart_primask_handoff_baud },
    { "W1-MPU-CACHE-MEM",   "mpu_cache_and_memory_windows",              test_w1_mpu_cache_and_memory },
    { "W1-BOOT-PLL3R",      "heap_syscfg_tick_and_pll3r_reconfig",       test_w1_heap_syscfg_tick_and_pll3r },
    { "W1-PROVIDERS",       "rcc_irq_and_gpio_providers",                test_w1_rcc_irq_and_gpio_providers }
  };
  size_t i;

  for (i = 0u; i < sizeof(cases) / sizeof(cases[0]); i++)
    {
      if (cases[i].fn() != 0)
        {
          fprintf(stderr, "FAILED [%s] %s\n", cases[i].bug_id, cases[i].name);
          return 1;
        }
      printf("  PASS [%s] %s\n", cases[i].bug_id, cases[i].name);
      fflush(stdout);
    }

  printf("  RUN  [W2-STORAGE-DMA] run_h7_storage_dma_tests\n");
  fflush(stdout);
  run_h7_storage_dma_tests();
  printf("  PASS [W2-STORAGE-DMA] run_h7_storage_dma_tests\n");
  fflush(stdout);

  printf("  RUN  [W3-BUS-NET-USB] run_h7_bus_net_usb_tests\n");
  fflush(stdout);
  run_h7_bus_net_usb_tests();
  printf("  PASS [W3-BUS-NET-USB] run_h7_bus_net_usb_tests\n");
  fflush(stdout);

  printf("  RUN  [W4-ANALOG-TIM] run_h7_analog_tim_tests\n");
  fflush(stdout);
  run_h7_analog_tim_tests();
  printf("  PASS [W4-ANALOG-TIM] run_h7_analog_tim_tests\n");
  fflush(stdout);

  printf("  RUN  [W5-GFX-RTC-WDT] run_h7_gfx_rtc_wdt_tests\n");
  fflush(stdout);
  run_h7_gfx_rtc_wdt_tests();
  printf("  PASS [W5-GFX-RTC-WDT] run_h7_gfx_rtc_wdt_tests\n");
  fflush(stdout);

  printf("test_stm32h7_redteam_regressions: ALL %zu BASE + 4 WAVE 2-5 SUITES PASSED (17/17 bugs + Waves 1-5)\n",
         sizeof(cases) / sizeof(cases[0]));
  fflush(stdout);
  return 0;
}
