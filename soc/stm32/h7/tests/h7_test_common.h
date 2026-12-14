#ifndef __STM32H7_TESTS_H7_TEST_COMMON_H
#define __STM32H7_TESTS_H7_TEST_COMMON_H

#include <nuttx/semaphore.h>
#include <nuttx/typed/types.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_hal.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#define TEST_CHECK(cond) \
  do \
    { \
      if (!(cond)) \
        { \
          fprintf(stderr, "FAIL: %s (%s:%d)\n", #cond, __FILE__, __LINE__); \
          return 1; \
        } \
    } \
  while (0)

typedef struct h7_spi_sim_ops
{
  void     (*enable)(SPI_TypeDef *spix, bool en);
  void     (*start_master)(SPI_TypeDef *spix);
  void     (*set_tsize)(SPI_TypeDef *spix, uint32_t tsize);
  void     (*tx8)(SPI_TypeDef *spix, uint8_t b);
  uint8_t  (*rx8)(SPI_TypeDef *spix);
  uint32_t (*is_txp)(const SPI_TypeDef *spix);
  uint32_t (*is_rxp)(const SPI_TypeDef *spix);
  uint32_t (*is_eot)(const SPI_TypeDef *spix);
  void     (*clear_eot)(SPI_TypeDef *spix);
  void     (*set_it_txp)(SPI_TypeDef *spix, bool en);
  void     (*set_it_rxp)(SPI_TypeDef *spix, bool en);
  void     (*set_it_eot)(SPI_TypeDef *spix, bool en);
} h7_spi_sim_ops;

typedef struct h7_mock_env
{
  /* PWR & Silicon Revision */
  uint32_t rev_id;
  uint32_t pwr_scuen;
  uint32_t pwr_supply;
  uint32_t pwr_actvos;
  uint32_t pwr_vos_scale;
  uint32_t pwr_config_calls;

  /* Device clock & IRQ counters + hooks */
  uint32_t clk_enable_calls;
  uint32_t clk_disable_calls;
  uint64_t clk_rate_hz;
  void   (*on_clk_disable)(const void *dev);

  uint32_t irq_attach_calls;
  uint32_t irq_detach_calls;
  uint32_t irq_enable_calls;
  uint32_t irq_disable_calls;
  void   (*on_irq_attach)(IRQn_Type irqn, uint8_t prio);
  void   (*on_irq_detach)(IRQn_Type irqn);

  /* Bus clock control hook (MDMA / DMA) */
  bool   (*on_bus_clk_ctrl)(uint8_t bus_group, uint32_t periph_mask,
                            bool enable, bool pulse_reset);

  /* udelay */
  uint32_t udelay_calls;
  uint32_t last_udelay_us;
  void   (*on_udelay)(uint32_t us);

  /* FDCAN */
  uint32_t fdcan_rx_notify_calls;

  /* SPI */
  const h7_spi_sim_ops *spi_ops;
  bool                  spi_done_called;
  os_result             spi_done_status;

  /* ADC */
  bool     adc_cancelled;

  /* LTDC */
  uint32_t ltdc_imr_calls;
  uint32_t ltdc_vbr_calls;

  /* Internal Flash */
  uint32_t iflash_erase_calls;
  uint32_t iflash_prog_calls;
  HAL_StatusTypeDef (*on_iflash_erase)(FLASH_EraseInitTypeDef *init, uint32_t *sec_err);
  HAL_StatusTypeDef (*on_iflash_program)(uint32_t type, uint32_t addr_lo, uint32_t data_lo);

  /* DAC */
  void   (*dac_on_cr_rmw)(const char *op);
  void   (*dac_on_start)(bool dual);
  void   (*dac_on_stop)(bool dual);
  HAL_StatusTypeDef (*dac_on_config_channel)(const DAC_ChannelConfTypeDef *cfg,
                                             uint32_t ch);
  os_result (*dac_on_tim_start)(void);
  os_result (*dac_on_tim_stop)(void);

  /* RTC */
  uint32_t rtc_lse_ready;
  uint32_t rtc_lsi_ready;
  uint32_t rtc_enabled;
  uint32_t rtc_source;
  uint32_t rtc_prediv_a;
  uint32_t rtc_prediv_s;
  uint32_t rtc_init_calls;
  uint32_t rtc_deinit_calls;
  uint32_t rtc_alarm_cb_calls;
  uint8_t  rtc_alarm_cb_last_id;
  uint8_t  rtc_shadow_year;
  uint8_t  rtc_shadow_month;
  uint8_t  rtc_shadow_day;
  uint8_t  rtc_shadow_hour;
  uint8_t  rtc_shadow_minute;
  uint8_t  rtc_shadow_second;
  uint32_t rtc_shadow_subsec;

  /* S4-BUG-8 runtime SEM_PRIO_NONE tracking */
  uint32_t sem_prio_none_calls;
  sem_t   *sem_prio_none_last;
} h7_mock_env;

extern h7_mock_env g_h7_mock;

void h7_mock_env_reset(void);
int  h7_test_record_sem_protocol(sem_t *sem, int protocol);

/* Portable host thread helper */
typedef struct h7_thread
{
  void *handle;
} h7_thread;

typedef void (*h7_thread_fn)(void *arg);

bool h7_thread_start(h7_thread *t, h7_thread_fn fn, void *arg);
void h7_thread_join(h7_thread *t);
void h7_sleep_ms(uint32_t ms);

/* Regression test entry points (100% coverage of S3-BUG-1..8 & S4-BUG-1..9) */
int test_s3_bug1_fdcan_poll_rx_fault_inject(void);
int test_s3_bug2_mdma_unclaimed_isr_quench(void);
int test_s3_bug3_mdma_concurrent_claim_release_ecanceled(void);
int test_s3_bug4_dma_get_ndtr_vs_release_race(void);
int test_s3_bug5_uart_rx_write_index_vs_stop_race(void);
int test_s3_bug6_spi_16b_fifo_txpie_throttle(void);
int test_s3_bug7_h743_flash_latency_boundaries(void);
int test_s3_bug8_h723_supply_init_ldo_and_bypass(void);
int test_s4_bug1_rng_seis_drdy_immediate(void);
int test_s4_bug2_ltdc_stop_scanout_ecanceled_no_spin(void);
int test_s4_bug3_iflash_xip_exit_under_held_sem_ecanceled(void);
int test_s4_bug4_adc_irq_unregister_ecanceled_contended(void);
int test_s4_bug5_adc_ch_close_ecanceled_contended(void);
int test_s4_bug6_s4_bug9_dac_cr_spinlock_and_twakeup_order(void);
int test_s4_bug7_rtc_probe_balanced_clock_gating(void);

/* Wave 1 Boot / Clock / MPU / Cache / Memory / Core Provider regressions */
int test_w1_early_uart_primask_handoff_baud(void);
int test_w1_mpu_cache_and_memory(void);
int test_w1_heap_syscfg_tick_and_pll3r(void);
int test_w1_rcc_irq_and_gpio_providers(void);

/* Wave 3 Bus / Net / USB dedicated regression entry points */
int test_w3_fdcan_regressions(void);
int test_w3_spi_regressions(void);
int test_w3_uart_regressions(void);

/* Waves 2-5 STM32H7 Native v2 regression suites */
void run_h7_storage_dma_tests(void);
void run_h7_bus_net_usb_tests(void);
void run_h7_analog_tim_tests(void);
void run_h7_gfx_rtc_wdt_tests(void);

#endif /* __STM32H7_TESTS_H7_TEST_COMMON_H */
