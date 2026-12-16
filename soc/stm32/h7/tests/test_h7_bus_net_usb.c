/* STM32H7 Native v2 Wave 3 regression tests:
 *   UART / SPI / I2C / FDCAN / ETH / USB Device v3 alignment.
 *
 * Exports: void run_h7_bus_net_usb_tests(void);
 * Invokes Wave 3 sub-suites from test_h7_{uart,spi,fdcan,usb_device}.c plus direct
 * white-box regressions compiled against real stm32h7_{i2c,eth}.c.
 */

#include "h7_test_common.h"

#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/eth.h>
#include <nuttx/typed/backend/i2c.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/i2c.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_cache.h>
#include <arch/chip/stm32h7_dma.h>
#include <arch/chip/stm32h7_eth.h>
#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_i2c.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_rcc.h>
#include <arch/chip/stm32h7_syscfg.h>
#include <arch/chip/stm32h7_variant.h>
#include <stm32h7xx_ll_i2c.h>

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "stm32h7_res_helpers.h"

extern int test_w3_uart_regressions(void);
extern int test_w3_spi_regressions(void);
extern int test_w3_fdcan_regressions(void);
extern void run_h7_usb_device_tests(void);

/* Exported entrypoint for test_stm32h7_redteam_regressions.c */
void run_h7_bus_net_usb_tests(void);

static uint32_t w3_core_clock_hz(void)
{
  return UINT32_C(480000000);
}

/* =========================================================================
 * Section 1: I2C white-box mock harness (I2C5 omitted to match STM32H743)
 * ========================================================================= */

static I2C_TypeDef g_w3_i2c1;
static I2C_TypeDef g_w3_i2c2;
static I2C_TypeDef g_w3_i2c3;
static I2C_TypeDef g_w3_i2c4;
static I2C_TypeDef g_w3_i2c5_bogus;

static struct
{
  uint32_t           hal_init_calls;
  uint32_t           step_done_calls;
  os_result          last_step_done;
  uint32_t           dma_start_calls;
  uint32_t           dma_stop_calls;
  void             (*on_dma_stop)(void);
  uint32_t           gpio_reconfig_calls;
  uint32_t           gpio_reconfig_fail_at;
  os_result          gpio_reconfig_fail_res;
  stm32h7_pin_spec   gpio_reconfig_log[8];
  bool               scl_level;
  bool               sda_level;
  uint32_t           fmp_calls;
  bool               fmp_last_enable;
  uint32_t           isr_on_launch;
  bool               register_fail;
  os_i2c_backend    *registered_hw;
  bool               dma_rx_drain_pending;
  bool               dma_tx_drain_pending;
  bool               dma_rx_faulted;
  bool               dma_tx_faulted;
  bool               dma_event_stale;
  uint32_t           dma_ndtr;
} g_w3_i2c_mock;

static uint8_t g_w3_i2c_bus_sentinel;

static void w3_i2c_mock_reset(void)
{
  h7_mock_env_reset();
  memset(&g_w3_i2c1, 0, sizeof(g_w3_i2c1));
  memset(&g_w3_i2c2, 0, sizeof(g_w3_i2c2));
  memset(&g_w3_i2c3, 0, sizeof(g_w3_i2c3));
  memset(&g_w3_i2c4, 0, sizeof(g_w3_i2c4));
  memset(&g_w3_i2c5_bogus, 0, sizeof(g_w3_i2c5_bogus));
  memset(&g_w3_i2c_mock, 0, sizeof(g_w3_i2c_mock));
  g_w3_i2c_mock.scl_level = true;
  g_w3_i2c_mock.sda_level = true;
}

static HAL_StatusTypeDef w3_hal_i2c_init(I2C_HandleTypeDef *hi2c)
{
  g_w3_i2c_mock.hal_init_calls++;
  if (hi2c != NULL && hi2c->Instance != NULL)
    {
      hi2c->Instance->CR1 |= H7_MOCK_I2C_CR1_PE;
    }
  return HAL_OK;
}

static HAL_StatusTypeDef w3_hal_i2c_analog(I2C_HandleTypeDef *hi2c, uint32_t af)
{
  (void)hi2c;
  (void)af;
  return HAL_OK;
}

static HAL_StatusTypeDef w3_hal_i2c_digital(I2C_HandleTypeDef *hi2c, uint32_t df)
{
  (void)hi2c;
  (void)df;
  return HAL_OK;
}

static os_result w3_i2c_register(const os_device_desc *dev, os_i2c_backend *hw)
{
  (void)dev;
  if (g_w3_i2c_mock.register_fail)
    {
      return (os_result){ OS_NO_MEMORY, OS_DOMAIN_I2C, 0u, 0u };
    }
  g_w3_i2c_mock.registered_hw = hw;
  __atomic_store_n(&hw->owner,
                   (os_i2c_bus *)(void *)&g_w3_i2c_bus_sentinel,
                   __ATOMIC_RELEASE);
  return OS_RESULT_OK;
}

static void w3_i2c_step_done(os_i2c_bus *bus, os_result status)
{
  (void)bus;
  g_w3_i2c_mock.step_done_calls++;
  g_w3_i2c_mock.last_step_done = status;
}

static bool w3_i2c_pin_valid(stm32h7_pin_spec spec)
{
  return spec != STM32H7_PIN_SPEC_NONE &&
         (spec & STM32H7_PIN_SPEC_RESERVED_MASK) == 0u;
}

static os_result w3_i2c_gpio_read(uint32_t port_idx, uint32_t line, bool *out_hi)
{
  (void)port_idx;
  if (out_hi != NULL)
    {
      *out_hi = (line == 6u) ? g_w3_i2c_mock.scl_level : g_w3_i2c_mock.sda_level;
    }
  return OS_RESULT_OK;
}

static os_result w3_i2c_gpio_reconfig(stm32h7_pin_spec spec)
{
  uint32_t idx = g_w3_i2c_mock.gpio_reconfig_calls++;
  if (idx < 8u)
    {
      g_w3_i2c_mock.gpio_reconfig_log[idx] = spec;
    }
  if (g_w3_i2c_mock.gpio_reconfig_fail_at > 0u &&
      g_w3_i2c_mock.gpio_reconfig_calls == g_w3_i2c_mock.gpio_reconfig_fail_at)
    {
      return g_w3_i2c_mock.gpio_reconfig_fail_res;
    }
  return OS_RESULT_OK;
}

static void w3_i2c_fmp(uint32_t fmp_mask, bool enable)
{
  (void)fmp_mask;
  g_w3_i2c_mock.fmp_calls++;
  g_w3_i2c_mock.fmp_last_enable = enable;
}

static os_result w3_i2c_dma_start(const os_dma_token *token,
                                  bool mem_to_periph,
                                  bool mem_inc,
                                  uintptr_t periph_addr,
                                  uintptr_t mem_bus_addr,
                                  uint32_t length,
                                  stm32h7_dma_listener *listener)
{
  (void)token;
  (void)mem_to_periph;
  (void)mem_inc;
  (void)periph_addr;
  (void)mem_bus_addr;
  (void)length;
  (void)listener;
  g_w3_i2c_mock.dma_start_calls++;
  return OS_RESULT_OK;
}

static uint32_t w3_i2c_dma_stop(const os_dma_token *token, uint32_t total_len)
{
  (void)token;
  (void)total_len;
  g_w3_i2c_mock.dma_stop_calls++;
  if (g_w3_i2c_mock.on_dma_stop != NULL)
    {
      g_w3_i2c_mock.on_dma_stop();
    }
  return 0u;
}

static uint32_t w3_i2c_dma_ndtr(const os_dma_token *token)
{
  (void)token;
  return g_w3_i2c_mock.dma_ndtr;
}

static bool w3_i2c_dma_is_drain_pending(const os_dma_token *token)
{
  if (token == NULL || token->provider == NULL)
    {
      return false;
    }
  return (token->slot == 1u) ? g_w3_i2c_mock.dma_rx_drain_pending
                             : g_w3_i2c_mock.dma_tx_drain_pending;
}

static bool w3_i2c_dma_is_faulted(const os_dma_token *token)
{
  if (token == NULL || token->provider == NULL)
    {
      return false;
    }
  return (token->slot == 1u) ? g_w3_i2c_mock.dma_rx_faulted
                             : g_w3_i2c_mock.dma_tx_faulted;
}

static bool w3_i2c_dma_is_event_stale(const os_dma_token *token)
{
  (void)token;
  return g_w3_i2c_mock.dma_event_stale;
}

static os_status_code w3_i2c_dma_pair_status(const os_dma_token *rx,
                                             const os_dma_token *tx)
{
  if (w3_i2c_dma_is_drain_pending(rx) || w3_i2c_dma_is_drain_pending(tx))
    {
      return OS_BUSY;
    }
  if (w3_i2c_dma_is_faulted(rx) || w3_i2c_dma_is_faulted(tx))
    {
      return OS_IO_ERROR;
    }
  return OS_OK;
}

static void w3_i2c_handle_transfer(I2C_TypeDef *i2cx,
                                   uint32_t slave_addr,
                                   uint32_t slave_addr_size,
                                   uint32_t transfer_size,
                                   uint32_t end_mode,
                                   uint32_t request)
{
  LL_I2C_HandleTransfer(i2cx, slave_addr, slave_addr_size,
                        transfer_size, end_mode, request);
  if (g_w3_i2c_mock.isr_on_launch != 0u)
    {
      i2cx->ISR |= g_w3_i2c_mock.isr_on_launch;
      g_w3_i2c_mock.isr_on_launch = 0u;
    }
}

#define I2C1                                 (&g_w3_i2c1)
#define I2C2                                 (&g_w3_i2c2)
#define I2C3                                 (&g_w3_i2c3)
#define I2C4                                 (&g_w3_i2c4)
#undef I2C5

#define stm32h7_variant_core_clock_hz        w3_core_clock_hz
#define HAL_I2C_Init                         w3_hal_i2c_init
#define HAL_I2CEx_ConfigAnalogFilter         w3_hal_i2c_analog
#define HAL_I2CEx_ConfigDigitalFilter        w3_hal_i2c_digital
#define os_i2c_register_device               w3_i2c_register
#define os_i2c_backend_step_done             w3_i2c_step_done
#define stm32h7_pin_spec_valid               w3_i2c_pin_valid
#define stm32h7_gpio_read_claimed_pin        w3_i2c_gpio_read
#define stm32h7_gpio_reconfigure_claimed_pin w3_i2c_gpio_reconfig
#define stm32h7_syscfg_i2c_fast_mode_plus    w3_i2c_fmp
#define stm32h7_dma_start_oneshot            w3_i2c_dma_start
#define stm32h7_dma_stop_sync                w3_i2c_dma_stop
#define stm32h7_dma_get_ndtr                 w3_i2c_dma_ndtr
#define stm32h7_dma_is_drain_pending         w3_i2c_dma_is_drain_pending
#define stm32h7_dma_is_faulted               w3_i2c_dma_is_faulted
#define stm32h7_dma_is_event_stale           w3_i2c_dma_is_event_stale
#define stm32h7_dma_pair_status              w3_i2c_dma_pair_status
#define LL_I2C_HandleTransfer                w3_i2c_handle_transfer

#include <stm32h7_i2c.c>

#undef LL_I2C_HandleTransfer
#undef stm32h7_dma_pair_status
#undef stm32h7_dma_is_event_stale
#undef stm32h7_dma_is_faulted
#undef stm32h7_dma_is_drain_pending
#undef stm32h7_dma_get_ndtr
#undef stm32h7_dma_stop_sync
#undef stm32h7_dma_start_oneshot
#undef stm32h7_syscfg_i2c_fast_mode_plus
#undef stm32h7_gpio_reconfigure_claimed_pin
#undef stm32h7_gpio_read_claimed_pin
#undef stm32h7_pin_spec_valid
#undef os_i2c_backend_step_done
#undef os_i2c_register_device
#undef HAL_I2CEx_ConfigDigitalFilter
#undef HAL_I2CEx_ConfigAnalogFilter
#undef HAL_I2C_Init
#undef stm32h7_clock_select_usb_crs_sync
#undef __HAL_RCC_GET_USB_SOURCE
#undef RCC_USBCLKSOURCE_HSI48
#undef stm32h7_variant_core_clock_hz

static stm32h7_i2c_port *g_w3_i2c_abort_target;

static void w3_i2c_abort_during_dma_stop(void)
{
  if (g_w3_i2c_abort_target != NULL)
    {
      stm32h7_i2c_abort(&g_w3_i2c_abort_target->backend);
    }
}

static int test_w3_i2c_gate6_and_h743_i2c5(void)
{
  stm32h7_i2c_priv_storage priv;
  stm32h7_pin_spec pins[2] =
  {
    STM32H7_PIN_SPEC(1u, 6u, STM32H7_PIN_MODE_AF_OD, 1u, 2u, 4u, true, false),
    STM32H7_PIN_SPEC(1u, 7u, STM32H7_PIN_MODE_AF_OD, 1u, 2u, 4u, true, false)
  };
  struct stm32h7_gpio_config gpio_cfg = { pins, 2u };
  struct stm32h7_irq_config bad_ev = { I2C2_EV_IRQn, 10u };
  struct stm32h7_irq_config ok_ev  = { I2C1_EV_IRQn, 10u };
  struct stm32h7_irq_config ok_er  = { I2C1_ER_IRQn, 10u };
  os_resource res_poll[1] =
  {
    { OS_RESOURCE_PIN, NULL, (const uint8_t *)&gpio_cfg, (uint32_t)sizeof(gpio_cfg) }
  };
  os_resource res_bad_irq[3] =
  {
    { OS_RESOURCE_PIN, NULL, (const uint8_t *)&gpio_cfg, (uint32_t)sizeof(gpio_cfg) },
    { OS_RESOURCE_IRQ, NULL, (const uint8_t *)&bad_ev,   (uint32_t)sizeof(bad_ev) },
    { OS_RESOURCE_IRQ, NULL, (const uint8_t *)&ok_er,    (uint32_t)sizeof(ok_er) }
  };
  os_resource res_ok_irq[3] =
  {
    { OS_RESOURCE_PIN, NULL, (const uint8_t *)&gpio_cfg, (uint32_t)sizeof(gpio_cfg) },
    { OS_RESOURCE_IRQ, NULL, (const uint8_t *)&ok_ev,    (uint32_t)sizeof(ok_ev) },
    { OS_RESOURCE_IRQ, NULL, (const uint8_t *)&ok_er,    (uint32_t)sizeof(ok_er) }
  };
  os_i2c_family_config_t fam;
  struct stm32h7_i2c_driver_config hw;
  os_device_desc dev;
  os_result rc;

  w3_i2c_mock_reset();
  memset(&fam, 0, sizeof(fam));
  fam.speed_hz    = 400000u;
  fam.dma.tx_mode = OS_TRANSPORT_POLL;
  fam.dma.rx_mode = OS_TRANSPORT_POLL;

  memset(&hw, 0, sizeof(hw));
  hw.instance        = &g_w3_i2c2;
  hw.instance_number = 1u; /* Mismatch against I2C1 */
  hw.timingr         = UINT32_C(0x10707DBC);

  memset(&dev, 0, sizeof(dev));
  dev.name           = "i2c1";
  dev.family         = OS_FAMILY_I2C;
  dev.family_config  = (uint8_t *)&fam;
  dev.hw_config      = (uint8_t *)&hw;
  dev.drv_priv       = (uintptr_t)&priv;
  dev.resources      = res_poll;
  dev.resource_count = 1u;

  /* Mismatched instance pointer rejected */
  memset(&priv, 0, sizeof(priv));
  rc = stm32h7_i2c_probe(&dev, &hw);
  TEST_CHECK(rc.code != OS_OK);

  /* H743 (I2C5 undefined): instance_number == 5 rejected */
  hw.instance        = &g_w3_i2c5_bogus;
  hw.instance_number = 5u;
  memset(&priv, 0, sizeof(priv));
  rc = stm32h7_i2c_probe(&dev, &hw);
  TEST_CHECK(rc.code != OS_OK);

  /* Valid I2C1 in POLL mode probes without IRQ resources */
  hw.instance        = &g_w3_i2c1;
  hw.instance_number = 1u;
  memset(&priv, 0, sizeof(priv));
  rc = stm32h7_i2c_probe(&dev, &hw);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_h7_mock.irq_attach_calls == 0u);
  TEST_CHECK(g_w3_i2c_mock.fmp_calls == 1u);
  TEST_CHECK(g_w3_i2c_mock.registered_hw != NULL);
  TEST_CHECK(g_w3_i2c_mock.registered_hw->ops == &g_stm32h7_i2c_ops);
  TEST_CHECK(g_w3_i2c_mock.registered_hw->ops->step_poll != NULL);

  /* IRQ mode with wrong EV IRQn rejected */
  w3_i2c_mock_reset();
  fam.dma.tx_mode    = OS_TRANSPORT_IRQ;
  fam.dma.rx_mode    = OS_TRANSPORT_IRQ;
  dev.resources      = res_bad_irq;
  dev.resource_count = 3u;
  memset(&priv, 0, sizeof(priv));
  rc = stm32h7_i2c_probe(&dev, &hw);
  TEST_CHECK(rc.code != OS_OK);

  /* IRQ mode register failure detaches both EV+ER and reverts fm_plus FMP bit */
  w3_i2c_mock_reset();
  g_w3_i2c_mock.register_fail = true;
  hw.fm_plus                  = true;
  dev.resources               = res_ok_irq;
  dev.resource_count          = 3u;
  memset(&priv, 0, sizeof(priv));
  rc = stm32h7_i2c_probe(&dev, &hw);
  TEST_CHECK(rc.code != OS_OK);
  TEST_CHECK(g_h7_mock.irq_attach_calls == 2u);
  TEST_CHECK(g_h7_mock.irq_detach_calls == 2u);
  TEST_CHECK(g_w3_i2c_mock.fmp_calls == 2u);
  TEST_CHECK(!g_w3_i2c_mock.fmp_last_enable);
  hw.fm_plus = false;

  /* IRQ mode with valid EV+ER IRQns succeeds and shutdown disables PE */
  w3_i2c_mock_reset();
  dev.resources      = res_ok_irq;
  dev.resource_count = 3u;
  memset(&priv, 0, sizeof(priv));
  rc = stm32h7_i2c_probe(&dev, &hw);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_h7_mock.irq_attach_calls == 2u);
  rc = g_w3_i2c_mock.registered_hw->ops->shutdown(g_w3_i2c_mock.registered_hw);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK((g_w3_i2c1.CR1 & H7_MOCK_I2C_CR1_PE) == 0u);
  return 0;
}

static int test_w3_i2c_nack_stopf_race(void)
{
  stm32h7_i2c_priv_storage priv;
  stm32h7_i2c_port *port = (stm32h7_i2c_port *)(void *)&priv;
  struct stm32h7_i2c_driver_config hw;
  os_i2c_step_desc step;
  uint8_t tx_data[2] = { 0xAAu, 0x55u };
  os_result rc;

  /* 1) step_poll with simultaneous NACKF | STOPF MUST report NACK, never OK */
  w3_i2c_mock_reset();
  memset(&priv, 0, sizeof(priv));
  memset(&hw, 0, sizeof(hw));
  hw.instance        = &g_w3_i2c1;
  hw.instance_number = 1u;
  port->hw_cfg       = &hw;
  __atomic_store_n(&port->backend.owner,
                   (os_i2c_bus *)(void *)&g_w3_i2c_bus_sentinel,
                   __ATOMIC_RELEASE);
  port->hw_initialized = true;
  spin_lock_init(&port->lock);

  step.addr       = 0x50u;
  step.dir        = OS_I2C_DIR_WRITE;
  step.step_flags = OS_I2C_STEP_START | OS_I2C_STEP_STOP;
  step.len        = 2u;

  /* Inject NACKF | STOPF upon CR2 transfer launch (after START clears stale flags) */
  g_w3_i2c_mock.isr_on_launch = I2C_ISR_NACKF | I2C_ISR_STOPF;
  rc = stm32h7_i2c_step_poll(&port->backend, &step, tx_data, NULL,
                             OS_DEADLINE_MS(200u), NULL);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(os_i2c_result_detail(rc) == OS_I2C_ERR_NACK_ADDR);
  TEST_CHECK(port->phase == I2C_PHASE_IDLE);

  /* 2) ev_isr in IRQ phase with simultaneous NACKF | STOPF MUST report NACK */
  w3_i2c_mock_reset();
  memset(&priv, 0, sizeof(priv));
  port->hw_cfg         = &hw;
  __atomic_store_n(&port->backend.owner,
                   (os_i2c_bus *)(void *)&g_w3_i2c_bus_sentinel,
                   __ATOMIC_RELEASE);
  port->hw_initialized = true;
  port->step           = step;
  port->tx_buf         = tx_data;
  port->xfer_idx       = 0u;
  port->hw_programmed  = 2u;
  port->phase          = I2C_PHASE_IRQ;
  spin_lock_init(&port->lock);

  g_w3_i2c1.ISR = I2C_ISR_NACKF | I2C_ISR_STOPF;
  stm32h7_i2c_ev_isr(&port->ev_irq_listener);
  TEST_CHECK(g_w3_i2c_mock.step_done_calls == 1u);
  TEST_CHECK(g_w3_i2c_mock.last_step_done.code == OS_IO_ERROR);
  TEST_CHECK(os_i2c_result_detail(g_w3_i2c_mock.last_step_done) == OS_I2C_ERR_NACK_ADDR);
  TEST_CHECK(port->phase == I2C_PHASE_IDLE);

  /* 3) Data-phase NACK (xfer_idx > 0) with simultaneous STOPF reports NACK_DATA */
  w3_i2c_mock_reset();
  memset(&priv, 0, sizeof(priv));
  port->hw_cfg         = &hw;
  __atomic_store_n(&port->backend.owner,
                   (os_i2c_bus *)(void *)&g_w3_i2c_bus_sentinel,
                   __ATOMIC_RELEASE);
  port->hw_initialized = true;
  port->step           = step;
  port->tx_buf         = tx_data;
  port->xfer_idx       = 1u;
  port->hw_programmed  = 2u;
  port->phase          = I2C_PHASE_IRQ;
  spin_lock_init(&port->lock);

  g_w3_i2c1.ISR = I2C_ISR_NACKF | I2C_ISR_STOPF | I2C_ISR_TXE;
  stm32h7_i2c_ev_isr(&port->ev_irq_listener);
  TEST_CHECK(g_w3_i2c_mock.step_done_calls == 1u);
  TEST_CHECK(os_i2c_result_detail(g_w3_i2c_mock.last_step_done) == OS_I2C_ERR_NACK_DATA);
  return 0;
}

static int test_w3_i2c_ev_isr_rechecks_active(void)
{
  stm32h7_i2c_priv_storage priv;
  stm32h7_i2c_port *port = (stm32h7_i2c_port *)(void *)&priv;
  struct stm32h7_i2c_driver_config hw;

  w3_i2c_mock_reset();
  memset(&priv, 0, sizeof(priv));
  memset(&hw, 0, sizeof(hw));
  hw.instance          = &g_w3_i2c1;
  hw.instance_number   = 1u;
  port->hw_cfg         = &hw;
  __atomic_store_n(&port->backend.owner,
                   (os_i2c_bus *)(void *)&g_w3_i2c_bus_sentinel,
                   __ATOMIC_RELEASE);
  port->hw_initialized = true;
  port->step.addr      = 0x50u;
  port->step.dir       = OS_I2C_DIR_WRITE;
  port->step.step_flags = OS_I2C_STEP_START | OS_I2C_STEP_STOP;
  port->step.len       = 32u;
  port->hw_programmed  = 32u;
  port->phase          = I2C_PHASE_DMA_BOTH;
  spin_lock_init(&port->lock);

  /* Concurrent abort fires while ev_isr unlocks to call stm32h7_dma_stop_sync */
  g_w3_i2c_abort_target     = port;
  g_w3_i2c_mock.on_dma_stop = w3_i2c_abort_during_dma_stop;
  g_w3_i2c1.CR1             = H7_MOCK_I2C_CR1_PE | H7_MOCK_I2C_CR1_TXDMAEN;
  g_w3_i2c1.ISR             = I2C_ISR_NACKF;

  stm32h7_i2c_ev_isr(&port->ev_irq_listener);
  g_w3_i2c_abort_target = NULL;

  TEST_CHECK(g_w3_i2c_mock.dma_stop_calls == 1u);
  TEST_CHECK(g_w3_i2c_mock.step_done_calls == 0u);
  TEST_CHECK(port->phase == I2C_PHASE_IDLE);
  TEST_CHECK((g_w3_i2c1.CR1 & H7_MOCK_I2C_CR1_STOPIE) == 0u);
  return 0;
}

static int test_w3_i2c_recover_bus_preserves_gpio_err(void)
{
  stm32h7_i2c_priv_storage priv;
  stm32h7_i2c_port *port = (stm32h7_i2c_port *)(void *)&priv;
  struct stm32h7_i2c_driver_config hw;
  os_device_desc dev;
  os_result rc;

  w3_i2c_mock_reset();
  memset(&priv, 0, sizeof(priv));
  memset(&hw, 0, sizeof(hw));
  memset(&dev, 0, sizeof(dev));
  hw.instance          = &g_w3_i2c1;
  hw.instance_number   = 1u;
  hw.timingr           = UINT32_C(0x10707DBC);
  dev.name             = "i2c1";
  port->dev            = &dev;
  port->hw_cfg         = &hw;
  port->scl_pin        = STM32H7_PIN_SPEC(1u, 6u, STM32H7_PIN_MODE_AF_OD, 1u, 2u, 4u, true, false);
  port->sda_pin        = STM32H7_PIN_SPEC(1u, 7u, STM32H7_PIN_MODE_AF_OD, 1u, 2u, 4u, true, false);
  port->hw_initialized = true;
  spin_lock_init(&port->lock);

  /* Fail switching SCL to OD output; lines stay low (would have been BUS_STUCK) */
  g_w3_i2c_mock.scl_level              = false;
  g_w3_i2c_mock.sda_level              = false;
  g_w3_i2c_mock.gpio_reconfig_fail_at  = 1u;
  g_w3_i2c_mock.gpio_reconfig_fail_res = (os_result){ OS_NOT_FOUND, OS_DOMAIN_GPIO, 0u, 7u };

  rc = stm32h7_i2c_recover_bus(&port->backend, OS_DEADLINE_INFINITE, NULL);
  TEST_CHECK(rc.code == OS_NOT_FOUND);
  TEST_CHECK(rc.domain == OS_DOMAIN_GPIO);
  TEST_CHECK(rc.detail == 7u);
  /* AF restore (scl_pin + sda_pin) and HAL_I2C_Init still executed */
  TEST_CHECK(g_w3_i2c_mock.gpio_reconfig_calls == 3u);
  TEST_CHECK(g_w3_i2c_mock.gpio_reconfig_log[1] == port->scl_pin);
  TEST_CHECK(g_w3_i2c_mock.gpio_reconfig_log[2] == port->sda_pin);
  TEST_CHECK(g_w3_i2c_mock.hal_init_calls == 1u);
  TEST_CHECK(g_w3_i2c_mock.fmp_calls == 0u);

  /* R1-I2C-P3-1: fail first AF-restore call (SCL, #3) -> propagates error */
  w3_i2c_mock_reset();
  g_w3_i2c_mock.scl_level              = true;
  g_w3_i2c_mock.sda_level              = true;
  g_w3_i2c_mock.gpio_reconfig_fail_at  = 3u;
  g_w3_i2c_mock.gpio_reconfig_fail_res = (os_result){ OS_IO_ERROR, OS_DOMAIN_GPIO, 0u, 11u };
  rc = stm32h7_i2c_recover_bus(&port->backend, OS_DEADLINE_MS(200u), NULL);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(rc.domain == OS_DOMAIN_GPIO);
  TEST_CHECK(rc.detail == 11u);
  TEST_CHECK(g_w3_i2c_mock.gpio_reconfig_calls == 4u);

  /* R1-I2C-P3-1: fail second AF-restore call (SDA, #4) -> propagates error */
  w3_i2c_mock_reset();
  g_w3_i2c_mock.scl_level              = true;
  g_w3_i2c_mock.sda_level              = true;
  g_w3_i2c_mock.gpio_reconfig_fail_at  = 4u;
  g_w3_i2c_mock.gpio_reconfig_fail_res = (os_result){ OS_IO_ERROR, OS_DOMAIN_GPIO, 0u, 12u };
  rc = stm32h7_i2c_recover_bus(&port->backend, OS_DEADLINE_MS(200u), NULL);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(rc.domain == OS_DOMAIN_GPIO);
  TEST_CHECK(rc.detail == 12u);
  TEST_CHECK(g_w3_i2c_mock.gpio_reconfig_calls == 4u);
  return 0;
}

static int test_w3_i2c_v3_stopping_and_shutdown(void)
{
  stm32h7_i2c_priv_storage priv;
  stm32h7_i2c_port *port = (stm32h7_i2c_port *)(void *)&priv;
  struct stm32h7_i2c_driver_config hw;
  os_device_desc dev;
  uint8_t dummy_prov = 1u;
  volatile bool abort_flag = true;
  os_result rc;

  w3_i2c_mock_reset();
  memset(&priv, 0, sizeof(priv));
  memset(&hw, 0, sizeof(hw));
  memset(&dev, 0, sizeof(dev));

  hw.instance          = &g_w3_i2c1;
  hw.instance_number   = 1u;
  hw.timingr           = UINT32_C(0x10707DBC);
  dev.name             = "i2c1";
  port->dev            = &dev;
  port->hw_cfg         = &hw;
  port->scl_pin        = STM32H7_PIN_SPEC(1u, 6u, STM32H7_PIN_MODE_AF_OD, 1u, 2u, 4u, true, false);
  port->sda_pin        = STM32H7_PIN_SPEC(1u, 7u, STM32H7_PIN_MODE_AF_OD, 1u, 2u, 4u, true, false);
  port->hw_initialized = true;
  port->rx_dma_tok.provider = (const os_provider *)(void *)&dummy_prov;
  port->rx_dma_tok.slot     = 1u;
  port->tx_dma_tok.provider = (const os_provider *)(void *)&dummy_prov;
  port->tx_dma_tok.slot     = 2u;
  __atomic_store_n(&port->backend.owner,
                   (os_i2c_bus *)(void *)&g_w3_i2c_bus_sentinel,
                   __ATOMIC_RELEASE);
  spin_lock_init(&port->lock);

  /* 1) NACK with TX DMA drain pending enters I2C_PHASE_DMA_STOPPING; deferred event completes NACK */
  port->step.addr       = 0x50u;
  port->step.dir        = OS_I2C_DIR_WRITE;
  port->step.step_flags = OS_I2C_STEP_START | OS_I2C_STEP_STOP;
  port->step.len        = 16u;
  port->hw_programmed   = 16u;
  port->phase           = I2C_PHASE_DMA_BOTH;
  g_w3_i2c1.CR1         = H7_MOCK_I2C_CR1_PE | H7_MOCK_I2C_CR1_TXDMAEN;
  g_w3_i2c1.ISR         = I2C_ISR_NACKF | I2C_ISR_STOPF;
  g_w3_i2c_mock.dma_ndtr = 16u;
  g_w3_i2c_mock.dma_tx_drain_pending = true;

  stm32h7_i2c_ev_isr(&port->ev_irq_listener);
  TEST_CHECK(port->phase == I2C_PHASE_DMA_STOPPING);
  TEST_CHECK(port->stop_latch.pending_mask == I2C_STOP_TX_BIT);
  TEST_CHECK(port->stop_wait_nack_stop);
  TEST_CHECK(g_w3_i2c_mock.step_done_calls == 0u);

  g_w3_i2c_mock.dma_tx_drain_pending = false;
  on_i2c_tx_dma_event(&port->tx_dma_listener, STM32H7_DMA_EV_ERROR);
  TEST_CHECK(port->phase == I2C_PHASE_IDLE);
  TEST_CHECK(g_w3_i2c_mock.step_done_calls == 1u);
  TEST_CHECK(g_w3_i2c_mock.last_step_done.code == OS_IO_ERROR);
  TEST_CHECK(os_i2c_result_detail(g_w3_i2c_mock.last_step_done) == OS_I2C_ERR_NACK_ADDR);

  /* 2) abort() with pending drain holds I2C_PHASE_DMA_STOPPING; shutdown() returns OS_BUSY */
  port->phase = I2C_PHASE_DMA_BOTH;
  g_w3_i2c1.CR1 = H7_MOCK_I2C_CR1_PE;
  g_w3_i2c_mock.dma_tx_drain_pending = true;
  stm32h7_i2c_abort(&port->backend);
  TEST_CHECK(port->phase == I2C_PHASE_DMA_STOPPING);

  rc = stm32h7_i2c_shutdown(&port->backend);
  TEST_CHECK(rc.code == OS_BUSY);
  TEST_CHECK(port->phase == I2C_PHASE_DMA_STOPPING);
  TEST_CHECK(port->tx_dma_tok.provider != NULL);

  /* recover_bus() also rejects unquiesced I2C_PHASE_DMA_STOPPING with OS_BUSY */
  rc = stm32h7_i2c_recover_bus(&port->backend, OS_DEADLINE_MS(200u), NULL);
  TEST_CHECK(rc.code == OS_BUSY);

  /* Once drain clears, recover_bus() with abort_flag==true returns OS_CANCELLED */
  g_w3_i2c_mock.dma_tx_drain_pending = false;
  stm32h7_i2c_abort(&port->backend);
  TEST_CHECK(port->phase == I2C_PHASE_IDLE);
  g_w3_i2c_mock.scl_level = false;
  g_w3_i2c_mock.sda_level = false;
  rc = stm32h7_i2c_recover_bus(&port->backend, OS_DEADLINE_MS(200u), &abort_flag);
  TEST_CHECK(rc.code == OS_CANCELLED);

  /* Clean shutdown succeeds and zeroes cached DMA tokens */
  rc = stm32h7_i2c_shutdown(&port->backend);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(port->rx_dma_tok.provider == NULL);
  TEST_CHECK(port->tx_dma_tok.provider == NULL);
  return 0;
}

/* =========================================================================
 * Section 2: ETH white-box mock harness
 * ========================================================================= */

static ETH_TypeDef g_w3_eth_regs;
static ETH_TypeDef g_w3_eth_bogus;
static const uint32_t g_w3_uid_words[3] =
{
  UINT32_C(0x11223344), UINT32_C(0x55667788), UINT32_C(0x99AABBCC)
};

static struct
{
  os_result       io_comp_res;
  uint32_t        syscfg_select_calls;
  uint32_t        last_eth_iface;
  uint32_t        hal_init_calls;
  uint32_t        register_calls;
  os_eth_backend *registered_hw;
  bool            allow_dma_alloc;
  uint32_t        dma_alloc_calls;
  uint32_t        dma_free_calls;
  uint32_t        rx_notify_calls;
  uint32_t        tx_done_calls;
  uint32_t        tx_error_calls;
  uint32_t        rx_drop_calls;
  uint32_t        bus_reset_calls;
  os_result       register_res;
  bool            bus_reset_ok;
  bool            bus_reset_clears_dmadsr;
} g_w3_eth_mock;

static _Alignas(32) uint8_t g_w3_eth_slab[8192];
static uint8_t g_w3_eth_dev_sentinel;

static void w3_eth_cache_noop(uintptr_t addr, size_t len)
{
  (void)addr;
  (void)len;
}

static const os_cache_ops g_w3_eth_cache_ops =
{
  w3_eth_cache_noop,
  w3_eth_cache_noop,
  w3_eth_cache_noop
};

static bool w3_eth_on_bus_clk_ctrl(uint8_t bus_group,
                                   uint32_t periph_mask,
                                   bool enable,
                                   bool pulse_reset)
{
  (void)bus_group;
  (void)enable;
  if (pulse_reset && periph_mask == LL_AHB1_GRP1_PERIPH_ETH1MAC)
    {
      g_w3_eth_mock.bus_reset_calls++;
      if (g_w3_eth_mock.bus_reset_clears_dmadsr)
        {
          g_w3_eth_regs.DMADSR = 0u;
        }
      return g_w3_eth_mock.bus_reset_ok;
    }
  return true;
}

static void w3_eth_mock_reset(void)
{
  h7_mock_env_reset();
  memset(&g_w3_eth_regs, 0, sizeof(g_w3_eth_regs));
  memset(&g_w3_eth_bogus, 0, sizeof(g_w3_eth_bogus));
  memset(&g_w3_eth_mock, 0, sizeof(g_w3_eth_mock));
  g_w3_eth_mock.io_comp_res             = OS_RESULT_OK;
  g_w3_eth_mock.register_res            = OS_RESULT_OK;
  g_w3_eth_mock.bus_reset_ok            = true;
  g_w3_eth_mock.bus_reset_clears_dmadsr = true;
  g_h7_mock.on_bus_clk_ctrl             = w3_eth_on_bus_clk_ctrl;
}

static os_result w3_eth_io_comp(void)
{
  return g_w3_eth_mock.io_comp_res;
}

static void w3_eth_syscfg_select(uint32_t iface)
{
  g_w3_eth_mock.syscfg_select_calls++;
  g_w3_eth_mock.last_eth_iface = iface;
}

static HAL_StatusTypeDef w3_hal_eth_init(ETH_HandleTypeDef *heth)
{
  (void)heth;
  g_w3_eth_mock.hal_init_calls++;
  return HAL_OK;
}

static void w3_hal_eth_mdio_clk(ETH_HandleTypeDef *heth)
{
  (void)heth;
}

static HAL_StatusTypeDef w3_hal_eth_get_mac(ETH_HandleTypeDef *heth,
                                            ETH_MACConfigTypeDef *cfg)
{
  (void)heth;
  memset(cfg, 0, sizeof(*cfg));
  return HAL_OK;
}

static HAL_StatusTypeDef w3_hal_eth_set_mac(ETH_HandleTypeDef *heth,
                                            ETH_MACConfigTypeDef *cfg)
{
  (void)heth;
  (void)cfg;
  return HAL_OK;
}

static HAL_StatusTypeDef w3_hal_eth_read_phy(ETH_HandleTypeDef *heth,
                                             uint32_t addr,
                                             uint32_t reg,
                                             uint32_t *val)
{
  (void)heth;
  (void)addr;
  (void)reg;
  if (val != NULL)
    {
      *val = 0u;
    }
  return HAL_OK;
}

static HAL_StatusTypeDef w3_hal_eth_write_phy(ETH_HandleTypeDef *heth,
                                              uint32_t addr,
                                              uint32_t reg,
                                              uint32_t val)
{
  (void)heth;
  (void)addr;
  (void)reg;
  (void)val;
  return HAL_OK;
}

static os_result w3_eth_register(const os_device_desc *dev, os_eth_backend *hw)
{
  (void)dev;
  g_w3_eth_mock.register_calls++;
  if (g_w3_eth_mock.register_res.code != OS_OK)
    {
      return g_w3_eth_mock.register_res;
    }
  g_w3_eth_mock.registered_hw = hw;
  __atomic_store_n(&hw->owner,
                   (os_eth_dev *)(void *)&g_w3_eth_dev_sentinel,
                   __ATOMIC_RELEASE);
  return OS_RESULT_OK;
}

static void w3_eth_notify_rx(os_eth_dev *dev) { (void)dev; g_w3_eth_mock.rx_notify_calls++; }
static void w3_eth_notify_tx_done(os_eth_dev *dev, uint32_t n) { (void)dev; (void)n; g_w3_eth_mock.tx_done_calls++; }
static void w3_eth_record_rx_drop(os_eth_dev *dev) { (void)dev; g_w3_eth_mock.rx_drop_calls++; }
static void w3_eth_record_tx_error(os_eth_dev *dev) { (void)dev; g_w3_eth_mock.tx_error_calls++; }

static os_result w3_eth_dma_alloc(uint8_t master_id,
                                  os_dma_alloc_policy policy,
                                  size_t bytes,
                                  size_t align,
                                  uint8_t **out_cpu,
                                  uintptr_t *out_dma)
{
  (void)master_id;
  (void)policy;
  (void)align;
  g_w3_eth_mock.dma_alloc_calls++;
  if (g_w3_eth_mock.allow_dma_alloc && bytes <= sizeof(g_w3_eth_slab))
    {
      if (out_cpu != NULL)
        {
          *out_cpu = g_w3_eth_slab;
        }
      if (out_dma != NULL)
        {
          *out_dma = UINT32_C(0x30000000);
        }
      return OS_RESULT_OK;
    }
  if (out_cpu != NULL)
    {
      *out_cpu = NULL;
    }
  if (out_dma != NULL)
    {
      *out_dma = 0u;
    }
  return (os_result){ OS_NO_MEMORY, OS_DOMAIN_NET, 0u, 0u };
}

static os_result w3_eth_dma_free(uint8_t *cpu)
{
  (void)cpu;
  g_w3_eth_mock.dma_free_calls++;
  return OS_RESULT_OK;
}

#define stm32h7_variant_core_clock_hz        w3_core_clock_hz
#define ETH                                  (&g_w3_eth_regs)
#define UID_BASE                             ((uintptr_t)g_w3_uid_words)
#define g_stm32h7_cache_ops                  g_w3_eth_cache_ops
#define stm32h7_enable_io_compensation       w3_eth_io_comp
#define stm32h7_syscfg_eth_interface_select  w3_eth_syscfg_select
#define HAL_ETH_Init                         w3_hal_eth_init
#define HAL_ETH_SetMDIOClockRange            w3_hal_eth_mdio_clk
#define HAL_ETH_GetMACConfig                 w3_hal_eth_get_mac
#define HAL_ETH_SetMACConfig                 w3_hal_eth_set_mac
#define HAL_ETH_ReadPHYRegister              w3_hal_eth_read_phy
#define HAL_ETH_WritePHYRegister             w3_hal_eth_write_phy
#define os_eth_register_device               w3_eth_register
#define os_eth_backend_notify_rx             w3_eth_notify_rx
#define os_eth_backend_notify_tx_done        w3_eth_notify_tx_done
#define os_eth_backend_record_rx_drop        w3_eth_record_rx_drop
#define os_eth_backend_record_tx_error       w3_eth_record_tx_error
#define os_dma_alloc                         w3_eth_dma_alloc
#define os_dma_free                          w3_eth_dma_free

#include <stm32h7_eth.c>

#undef os_dma_free
#undef os_dma_alloc
#undef os_eth_backend_record_tx_error
#undef os_eth_backend_record_rx_drop
#undef os_eth_backend_notify_tx_done
#undef os_eth_backend_notify_rx
#undef os_eth_register_device
#undef HAL_ETH_WritePHYRegister
#undef HAL_ETH_ReadPHYRegister
#undef HAL_ETH_SetMACConfig
#undef HAL_ETH_GetMACConfig
#undef HAL_ETH_SetMDIOClockRange
#undef HAL_ETH_Init
#undef stm32h7_syscfg_eth_interface_select
#undef stm32h7_enable_io_compensation
#undef g_stm32h7_cache_ops
#undef UID_BASE
#undef stm32h7_clock_select_usb_crs_sync
#undef __HAL_RCC_GET_USB_SOURCE
#undef RCC_USBCLKSOURCE_HSI48
#undef stm32h7_variant_core_clock_hz

static bool w3_is_all_zero(const uint8_t *buf, size_t len)
{
  size_t i;
  for (i = 0u; i < len; i++)
    {
      if (buf[i] != 0u)
        {
          return false;
        }
    }
  return true;
}

static int test_w3_eth_probe_gate6(void)
{
  stm32h7_eth_priv_storage priv;
  struct stm32h7_irq_config ok_irq  = { ETH_IRQn, 10u };
  struct stm32h7_irq_config bad_irq = { (IRQn_Type)12, 10u };
  os_resource res_ok[1] =
  {
    { OS_RESOURCE_IRQ, NULL, (const uint8_t *)&ok_irq, (uint32_t)sizeof(ok_irq) }
  };
  os_resource res_bad[1] =
  {
    { OS_RESOURCE_IRQ, NULL, (const uint8_t *)&bad_irq, (uint32_t)sizeof(bad_irq) }
  };
  os_eth_family_config_t fcfg;
  struct stm32h7_eth_driver_config cfg;
  os_device_desc dev;
  os_result rc;

  w3_eth_mock_reset();
  memset(&fcfg, 0, sizeof(fcfg));
  fcfg.rmii          = true;
  fcfg.tx_desc_count = 4u;
  fcfg.rx_desc_count = 4u;

  memset(&cfg, 0, sizeof(cfg));
  cfg.instance      = &g_w3_eth_regs;
  cfg.dma_master_id = STM32H7_ETH_DMA_MASTER_ID;
  cfg.rmii          = true;

  memset(&dev, 0, sizeof(dev));
  dev.name           = "eth0";
  dev.family         = OS_FAMILY_ETH;
  dev.family_config  = (uint8_t *)&fcfg;
  dev.hw_config      = (uint8_t *)&cfg;
  dev.drv_priv       = (uintptr_t)&priv;
  dev.resources      = res_ok;
  dev.resource_count = 1u;

  /* Wrong instance pointer */
  cfg.instance = &g_w3_eth_bogus;
  rc = stm32h7_eth_probe(&dev, &cfg);
  TEST_CHECK(rc.code != OS_OK);
  TEST_CHECK(g_w3_eth_mock.syscfg_select_calls == 0u);
  cfg.instance = &g_w3_eth_regs;

  /* Wrong dma_master_id */
  cfg.dma_master_id = STM32H7_ETH_DMA_MASTER_ID + 1u;
  rc = stm32h7_eth_probe(&dev, &cfg);
  TEST_CHECK(rc.code != OS_OK);
  TEST_CHECK(g_w3_eth_mock.syscfg_select_calls == 0u);
  cfg.dma_master_id = STM32H7_ETH_DMA_MASTER_ID;

  /* Mismatched cfg->rmii vs fcfg->rmii */
  cfg.rmii = false;
  rc = stm32h7_eth_probe(&dev, &cfg);
  TEST_CHECK(rc.code != OS_OK);
  TEST_CHECK(g_w3_eth_mock.syscfg_select_calls == 0u);
  cfg.rmii = true;

  /* Wrong IRQn */
  dev.resources = res_bad;
  rc = stm32h7_eth_probe(&dev, &cfg);
  TEST_CHECK(rc.code != OS_OK);
  TEST_CHECK(g_w3_eth_mock.syscfg_select_calls == 0u);
  dev.resources = res_ok;

  /* IO compensation failure aborts probe and zeroes priv storage */
  w3_eth_mock_reset();
  g_w3_eth_mock.io_comp_res = (os_result){ OS_TIMEOUT, OS_DOMAIN_PLATFORM, 0u, 0u };
  memset(&priv, 0xA5, sizeof(priv));
  rc = stm32h7_eth_probe(&dev, &cfg);
  TEST_CHECK(rc.code == OS_TIMEOUT);
  TEST_CHECK(w3_is_all_zero(priv.opaque, sizeof(stm32h7_eth_state)));

  /* Registration failure after IRQ enable rolls back disable + detach cleanly */
  w3_eth_mock_reset();
  g_w3_eth_mock.register_res = (os_result){ OS_NO_MEMORY, OS_DOMAIN_NET, 0u, 0u };
  memset(&priv, 0xA5, sizeof(priv));
  rc = stm32h7_eth_probe(&dev, &cfg);
  TEST_CHECK(rc.code == OS_NO_MEMORY);
  TEST_CHECK(g_h7_mock.irq_attach_calls == 1u);
  TEST_CHECK(g_h7_mock.irq_enable_calls == 1u);
  TEST_CHECK(g_h7_mock.irq_disable_calls == 1u);
  TEST_CHECK(g_h7_mock.irq_detach_calls == 1u);
  TEST_CHECK(w3_is_all_zero(priv.opaque, sizeof(stm32h7_eth_state)));

  /* Valid probe succeeds cleanly and silences pre-existing DMACIER/DMACSR */
  w3_eth_mock_reset();
  memset(&priv, 0, sizeof(priv));
  g_w3_eth_regs.DMACIER = ETH_DMACIER_NIE | ETH_DMACIER_RIE | ETH_DMACIER_TIE;
  g_w3_eth_regs.DMACSR  = ETH_DMACSR_NIS | ETH_DMACSR_RI | ETH_DMACSR_TI;
  rc = stm32h7_eth_probe(&dev, &cfg);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_h7_mock.irq_attach_calls == 1u);
  TEST_CHECK(g_h7_mock.irq_enable_calls == 1u);
  TEST_CHECK(g_w3_eth_mock.register_calls == 1u);
  TEST_CHECK(g_w3_eth_mock.syscfg_select_calls == 1u);
  TEST_CHECK(g_w3_eth_mock.last_eth_iface == SYSCFG_ETH_RMII);
  TEST_CHECK(g_w3_eth_regs.DMACIER == 0u);
  TEST_CHECK(g_w3_eth_regs.DMACSR == STM32H7_ETH_DMACSR_MASK);

  /* H2-B: Non-running ETH ISR silences latched DMACIER/DMACSR without notifying */
  {
    stm32h7_eth_state *st = (stm32h7_eth_state *)(void *)&priv;
    g_w3_eth_regs.DMACIER = ETH_DMACIER_NIE | ETH_DMACIER_RIE | ETH_DMACIER_FBEE;
    g_w3_eth_regs.DMACSR  = ETH_DMACSR_NIS | ETH_DMACSR_RI | ETH_DMACSR_FBE;
    stm32h7_eth_isr(&st->irq_listener);
    TEST_CHECK(g_w3_eth_regs.DMACIER == 0u);
    TEST_CHECK(g_w3_eth_regs.DMACSR == STM32H7_ETH_DMACSR_MASK);
    TEST_CHECK(!eth_is_dma_faulted(st));
    TEST_CHECK(g_w3_eth_mock.rx_notify_calls == 0u);
    TEST_CHECK(g_w3_eth_mock.tx_done_calls == 0u);
    TEST_CHECK(g_w3_eth_mock.rx_drop_calls == 0u);
    TEST_CHECK(g_w3_eth_mock.tx_error_calls == 0u);
  }
  return 0;
}

static int test_w3_eth_v3_faulted_and_slab_leaked(void)
{
  stm32h7_eth_priv_storage priv;
  stm32h7_eth_state *st = (stm32h7_eth_state *)(void *)&priv;
  struct stm32h7_irq_config ok_irq = { ETH_IRQn, 10u };
  os_resource res_ok[1] =
  {
    { OS_RESOURCE_IRQ, NULL, (const uint8_t *)&ok_irq, (uint32_t)sizeof(ok_irq) }
  };
  os_eth_family_config_t fcfg;
  struct stm32h7_eth_driver_config cfg;
  os_device_desc dev;
  uint8_t *tx_dst = NULL;
  uint32_t tx_tok = 0u;
  const uint8_t *rx_frame = NULL;
  uint16_t rx_len = 0u;
  uint32_t rx_tok = 0u;
  os_result rc;

  w3_eth_mock_reset();
  memset(&fcfg, 0, sizeof(fcfg));
  fcfg.rmii          = true;
  fcfg.tx_desc_count = 2u;
  fcfg.rx_desc_count = 2u;

  memset(&cfg, 0, sizeof(cfg));
  cfg.instance      = &g_w3_eth_regs;
  cfg.dma_master_id = STM32H7_ETH_DMA_MASTER_ID;
  cfg.rmii          = true;

  memset(&dev, 0, sizeof(dev));
  dev.name           = "eth0";
  dev.family         = OS_FAMILY_ETH;
  dev.family_config  = (uint8_t *)&fcfg;
  dev.hw_config      = (uint8_t *)&cfg;
  dev.drv_priv       = (uintptr_t)&priv;
  dev.resources      = res_ok;
  dev.resource_count = 1u;

  /* MII (both rmii == false) is rejected */
  fcfg.rmii = false;
  cfg.rmii  = false;
  TEST_CHECK(stm32h7_eth_probe(&dev, &cfg).code == OS_CONFIG_CONFLICT);
  fcfg.rmii = true;
  cfg.rmii  = true;

  /* Probe + ifup with 2+2 rings fits in 8KB mock slab */
  g_w3_eth_mock.allow_dma_alloc = true;
  rc = stm32h7_eth_probe(&dev, &cfg);
  TEST_CHECK(rc.code == OS_OK);
  rc = stm32h7_eth_ifup(&st->backend);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_w3_eth_mock.dma_alloc_calls == 1u);

  /* Reserve a TX buffer and simulate an active rx_peeked before FBE */
  rc = stm32h7_eth_tx_begin(&st->backend, 64u, &tx_dst, &tx_tok);
  TEST_CHECK(rc.code == OS_OK);
  st->rx_peeked     = true;
  st->rx_peeked_idx = 0u;

  /* Inject DMACSR.FBE in ISR -> masks FBEE, latches dma_faulted */
  g_w3_eth_regs.DMACSR = ETH_DMACSR_FBE | ETH_DMACSR_AIS;
  stm32h7_eth_isr(&st->irq_listener);
  TEST_CHECK(eth_is_dma_faulted(st));
  TEST_CHECK((g_w3_eth_regs.DMACIER & ETH_DMACIER_FBEE) == 0u);
  TEST_CHECK(g_w3_eth_mock.tx_error_calls == 1u);
  TEST_CHECK(g_w3_eth_mock.rx_drop_calls == 1u);

  /* tx_commit clears tx_reserved and returns OS_IO_ERROR; tx_begin -> OS_IO_ERROR */
  rc = stm32h7_eth_tx_commit(&st->backend, 64u, tx_tok);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(!st->tx_reserved);
  rc = stm32h7_eth_tx_begin(&st->backend, 64u, &tx_dst, &tx_tok);
  TEST_CHECK(rc.code == OS_IO_ERROR);

  /* rx_peek -> false; rx_consume clears rx_peeked without ringing DMACRDTPR */
  TEST_CHECK(!stm32h7_eth_rx_peek(&st->backend, &rx_frame, &rx_len, &rx_tok));
  g_w3_eth_regs.DMACRDTPR = 0xDEADBEEFu;
  stm32h7_eth_rx_consume(&st->backend, 0u, true);
  TEST_CHECK(!st->rx_peeked);
  TEST_CHECK(g_w3_eth_regs.DMACRDTPR == 0xDEADBEEFu);

  /* ifdown on dma_faulted pulses ETH1MACRST, frees slab, clears dma_faulted */
  stm32h7_eth_ifdown(&st->backend);
  TEST_CHECK(g_w3_eth_mock.bus_reset_calls == 1u);
  TEST_CHECK(g_w3_eth_mock.dma_free_calls == 1u);
  TEST_CHECK(!eth_is_dma_faulted(st));
  TEST_CHECK(!st->slab_leaked);

  /* Second ifup succeeds, then stuck DMADSR causes slab_leaked = true */
  rc = stm32h7_eth_ifup(&st->backend);
  TEST_CHECK(rc.code == OS_OK);
  g_w3_eth_regs.DMADSR                  = ETH_DMADSR_TPS;
  g_w3_eth_mock.bus_reset_clears_dmadsr = false;
  stm32h7_eth_ifdown(&st->backend);
  TEST_CHECK(g_w3_eth_mock.bus_reset_calls == 2u);
  TEST_CHECK(g_w3_eth_mock.dma_free_calls == 1u); /* slab NOT freed! */
  TEST_CHECK(st->slab_leaked);

  /* Future ifup fails closed with OS_IO_ERROR */
  rc = stm32h7_eth_ifup(&st->backend);
  TEST_CHECK(rc.code == OS_IO_ERROR);

  /* H-1: shutdown() propagates quarantine (OS_BUSY) when slab_leaked == true */
  rc = stm32h7_eth_shutdown(&st->backend);
  TEST_CHECK(rc.code == OS_BUSY);
  TEST_CHECK(!st->irq_attached);

  /* Clean probe + ifup + shutdown returns OS_OK when slab_leaked == false */
  w3_eth_mock_reset();
  g_w3_eth_mock.allow_dma_alloc = true;
  TEST_CHECK(stm32h7_eth_probe(&dev, &cfg).code == OS_OK);
  TEST_CHECK(stm32h7_eth_ifup(&st->backend).code == OS_OK);
  rc = stm32h7_eth_shutdown(&st->backend);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(!st->slab_leaked);
  TEST_CHECK(!st->irq_attached);
  return 0;
}

/* =========================================================================
 * Public Wave 3 Suite Runner
 * ========================================================================= */

static void w3_run_one(const char *name, int (*fn)(void))
{
  int rc;
  printf("[RUN ] %s\n", name);
  fflush(stdout);
  rc = fn();
  if (rc != 0)
    {
      fprintf(stderr, "[FAIL] %s\n", name);
      fflush(stderr);
      exit(1);
    }
  printf("[PASS] %s\n", name);
  fflush(stdout);
}

void run_h7_bus_net_usb_tests(void)
{
  w3_run_one("w3_uart_regressions", test_w3_uart_regressions);
  w3_run_one("w3_spi_regressions", test_w3_spi_regressions);
  w3_run_one("w3_fdcan_regressions", test_w3_fdcan_regressions);
  w3_run_one("w3_i2c_gate6_and_h743_i2c5", test_w3_i2c_gate6_and_h743_i2c5);
  w3_run_one("w3_i2c_nack_stopf_race", test_w3_i2c_nack_stopf_race);
  w3_run_one("w3_i2c_ev_isr_rechecks_active", test_w3_i2c_ev_isr_rechecks_active);
  w3_run_one("w3_i2c_recover_bus_preserves_gpio_err",
             test_w3_i2c_recover_bus_preserves_gpio_err);
  w3_run_one("w3_i2c_v3_stopping_and_shutdown",
             test_w3_i2c_v3_stopping_and_shutdown);
  w3_run_one("w3_eth_probe_gate6", test_w3_eth_probe_gate6);
  w3_run_one("w3_eth_v3_faulted_and_slab_leaked",
             test_w3_eth_v3_faulted_and_slab_leaked);
  run_h7_usb_device_tests();
}
