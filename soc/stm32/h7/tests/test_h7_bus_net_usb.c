/* STM32H7 Native v2 Wave 3 regression tests:
 *   UART / SPI / I2C / FDCAN / ETH / USB Device v3 alignment.
 *
 * Exports: void run_h7_bus_net_usb_tests(void);
 * Invokes Wave 3 sub-suites from test_h7_{uart,spi,fdcan}.c plus direct
 * white-box regressions compiled against real stm32h7_{i2c,eth,usb_device}.c.
 */

#include "h7_test_common.h"

#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/eth.h>
#include <nuttx/typed/backend/i2c.h>
#include <nuttx/typed/backend/usb_dev.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/i2c.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#include <nuttx/typed/usb_spec.h>
#include <arch/chip/stm32h7_cache.h>
#include <arch/chip/stm32h7_dma.h>
#include <arch/chip/stm32h7_eth.h>
#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_i2c.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_rcc.h>
#include <arch/chip/stm32h7_syscfg.h>
#include <arch/chip/stm32h7_usb_device.h>
#include <arch/chip/stm32h7_variant.h>
#include <stm32h7xx_ll_i2c.h>
#include <stm32h7xx_ll_usb.h>

#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "stm32h7_res_helpers.h"

extern int test_w3_uart_regressions(void);
extern int test_w3_spi_regressions(void);
extern int test_w3_fdcan_regressions(void);

/* Exported entrypoint for test_stm32h7_redteam_regressions.c */
void run_h7_bus_net_usb_tests(void);

/* Hoisted above <stm32h7_i2c.c> so stm32h7_bus_irq_map.h includes USB_OTG_HS */
static USB_OTG_GlobalTypeDef g_w3_usb_hs;
#define USB_OTG_HS   (&g_w3_usb_hs)
#define OTG_HS_IRQn  ((IRQn_Type)77)
#undef USB_OTG_FS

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

  /* Valid probe succeeds cleanly and silences pre-existing DMACIER/DMACSR */
  w3_eth_mock_reset();
  memset(&priv, 0, sizeof(priv));
  g_w3_eth_regs.DMACIER = ETH_DMACIER_NIE | ETH_DMACIER_RIE | ETH_DMACIER_TIE;
  g_w3_eth_regs.DMACSR  = ETH_DMACSR_NIS | ETH_DMACSR_RI | ETH_DMACSR_TI;
  rc = stm32h7_eth_probe(&dev, &cfg);
  TEST_CHECK(rc.code == OS_OK);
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
 * Section 3: USB Device v3 white-box mock harness
 * ========================================================================= */

static USB_OTG_GlobalTypeDef g_w3_usb_bogus;
static uint8_t g_w3_usb_port_sentinel;
static _Alignas(32) uint8_t g_w3_usb_heap_pool[2][1024];

static struct
{
  uint32_t            clear_stall_calls;
  uint8_t             clear_stall_last_num;
  uint8_t             clear_stall_last_is_in;
  uint32_t            clear_stall_seq;
  uint32_t            activate_ep_calls;
  uint32_t            activate_ep_seq;
  uint32_t            deactivate_ep_calls;
  uint32_t            deactivate_ep_seq;
  uint32_t            seq_counter;
  uint32_t            start_xfer_calls;
  uint32_t            disconnect_calls;
  uint32_t            disable_global_int_calls;
  uint32_t            flush_writes;
  uint32_t            csrst_writes;
  bool                stuck_flush;
  bool                stuck_csrst;
  bool                stuck_ahbidl;
  bool                stuck_epdis;
  bool                stuck_in_nak;
  bool                core_init_fail;
  bool                resolve_fail;
  uint32_t            dma_alloc_calls;
  uint32_t            dma_free_calls;
  uint32_t            dma_sync_calls;
  uint32_t            on_reset_calls;
  uint32_t            on_disconnect_calls;
  uint32_t            on_setup_dma_calls;
  uintptr_t           last_setup_bus_addr;
  uint32_t            usb_clk_source;
  uint32_t            crs_sync_calls;
  uint32_t            crs_sync_last_src;
  uint8_t             dev_speed;
  os_usb_udc_backend *registered_hw;
} g_w3_usb_mock;

#define W3_USB_CLK_HSI48 0u
#define W3_USB_CLK_PLL3  2u

static void w3_usb_mock_reset(void)
{
  h7_mock_env_reset();
  g_h7_mock.clk_rate_hz = UINT64_C(48000000);
  memset(&g_w3_usb_hs, 0, sizeof(g_w3_usb_hs));
  memset(&g_w3_usb_bogus, 0, sizeof(g_w3_usb_bogus));
  memset(&g_w3_usb_mock, 0, sizeof(g_w3_usb_mock));
  g_w3_usb_mock.usb_clk_source = W3_USB_CLK_HSI48;
  g_w3_usb_mock.dev_speed = USBD_FS_SPEED;
  g_w3_usb_hs.GRSTCTL = USB_OTG_GRSTCTL_AHBIDL;
}

static uint32_t w3_usb_get_clk_source(void)
{
  return g_w3_usb_mock.usb_clk_source;
}

static void w3_usb_select_crs_sync(uint32_t sync_source)
{
  g_w3_usb_mock.crs_sync_calls++;
  g_w3_usb_mock.crs_sync_last_src = sync_source;
}

static uint32_t w3_usb_pwr_flag(uint32_t flag)
{
  (void)flag;
  return 1u;
}

static void w3_usb_vdet_enable(void) {}

static HAL_StatusTypeDef w3_usb_core_init(USB_OTG_GlobalTypeDef *u, USB_OTG_CfgTypeDef c)
{
  if (g_w3_usb_mock.core_init_fail)
    {
      return HAL_ERROR;
    }
  if (c.dma_enable != 0u)
    {
      u->GAHBCFG |= USB_OTG_GAHBCFG_DMAEN;
    }
  return HAL_OK;
}

static HAL_StatusTypeDef w3_usb_en_gint(USB_OTG_GlobalTypeDef *u)
{
  (void)u;
  return HAL_OK;
}

static HAL_StatusTypeDef w3_usb_dis_gint(USB_OTG_GlobalTypeDef *u)
{
  (void)u;
  g_w3_usb_mock.disable_global_int_calls++;
  return HAL_OK;
}

static HAL_StatusTypeDef w3_usb_set_mode(USB_OTG_GlobalTypeDef *u, uint32_t m)
{
  (void)u;
  (void)m;
  return HAL_OK;
}

static uint32_t w3_usb_get_mode(const USB_OTG_GlobalTypeDef *u)
{
  (void)u;
  return USB_OTG_MODE_DEVICE;
}

static HAL_StatusTypeDef w3_usb_dev_init(USB_OTG_GlobalTypeDef *u, USB_OTG_CfgTypeDef c)
{
  (void)u;
  (void)c;
  return HAL_OK;
}

static HAL_StatusTypeDef w3_usb_connect(USB_OTG_GlobalTypeDef *u)
{
  (void)u;
  return HAL_OK;
}

static HAL_StatusTypeDef w3_usb_disconnect(USB_OTG_GlobalTypeDef *u)
{
  (void)u;
  g_w3_usb_mock.disconnect_calls++;
  return HAL_OK;
}

static HAL_StatusTypeDef w3_usb_set_addr(USB_OTG_GlobalTypeDef *u, uint8_t a)
{
  (void)u;
  (void)a;
  return HAL_OK;
}

static HAL_StatusTypeDef w3_usb_set_trdt(USB_OTG_GlobalTypeDef *u, uint32_t h, uint8_t s)
{
  (void)u;
  (void)h;
  (void)s;
  return HAL_OK;
}

static uint8_t w3_usb_get_speed(const USB_OTG_GlobalTypeDef *u)
{
  (void)u;
  return g_w3_usb_mock.dev_speed;
}

static HAL_StatusTypeDef w3_usb_act_setup(USB_OTG_GlobalTypeDef *u)
{
  (void)u;
  return HAL_OK;
}

static HAL_StatusTypeDef w3_usb_ep0_out_start(USB_OTG_GlobalTypeDef *u, uint8_t d, const uint8_t *p)
{
  (void)u;
  (void)d;
  (void)p;
  return HAL_OK;
}

static HAL_StatusTypeDef w3_usb_act_ep(USB_OTG_GlobalTypeDef *u, USB_OTG_EPTypeDef *ep)
{
  (void)u;
  (void)ep;
  g_w3_usb_mock.activate_ep_calls++;
  g_w3_usb_mock.activate_ep_seq = ++g_w3_usb_mock.seq_counter;
  return HAL_OK;
}

static HAL_StatusTypeDef w3_usb_deact_ep(USB_OTG_GlobalTypeDef *u, USB_OTG_EPTypeDef *ep)
{
  (void)u;
  (void)ep;
  g_w3_usb_mock.deactivate_ep_calls++;
  g_w3_usb_mock.deactivate_ep_seq = ++g_w3_usb_mock.seq_counter;
  return HAL_OK;
}

static HAL_StatusTypeDef w3_usb_start_xfer(USB_OTG_GlobalTypeDef *u, USB_OTG_EPTypeDef *ep, uint8_t d)
{
  (void)u;
  (void)ep;
  (void)d;
  g_w3_usb_mock.start_xfer_calls++;
  return HAL_OK;
}

static HAL_StatusTypeDef w3_usb_set_stall(USB_OTG_GlobalTypeDef *u, USB_OTG_EPTypeDef *ep)
{
  if (ep->is_in != 0u)
    {
      u->mock_inep[ep->num].DIEPCTL |= USB_OTG_DIEPCTL_STALL;
    }
  else
    {
      u->mock_outep[ep->num].DOEPCTL |= USB_OTG_DOEPCTL_STALL;
    }
  return HAL_OK;
}

static HAL_StatusTypeDef w3_usb_clear_stall(USB_OTG_GlobalTypeDef *u, USB_OTG_EPTypeDef *ep)
{
  g_w3_usb_mock.clear_stall_calls++;
  g_w3_usb_mock.clear_stall_last_num   = ep->num;
  g_w3_usb_mock.clear_stall_last_is_in = ep->is_in;
  g_w3_usb_mock.clear_stall_seq        = ++g_w3_usb_mock.seq_counter;
  if (ep->is_in != 0u)
    {
      u->mock_inep[ep->num].DIEPCTL &= ~USB_OTG_DIEPCTL_STALL;
    }
  else
    {
      u->mock_outep[ep->num].DOEPCTL &= ~USB_OTG_DOEPCTL_STALL;
    }
  return HAL_OK;
}

static HAL_StatusTypeDef w3_usb_write_pkt(USB_OTG_GlobalTypeDef *u, uint8_t *s, uint8_t e, uint16_t l, uint8_t d)
{
  (void)u; (void)s; (void)e; (void)l; (void)d;
  return HAL_OK;
}

static uint8_t *w3_usb_read_pkt(const USB_OTG_GlobalTypeDef *u, uint8_t *dst, uint16_t l)
{
  (void)u;
  (void)l;
  return dst;
}

static uint32_t w3_usb_read_irqs(const USB_OTG_GlobalTypeDef *u)
{
  return u->GINTSTS;
}

static void w3_usb_clear_irqs(USB_OTG_GlobalTypeDef *u, uint32_t fl)
{
  u->GINTSTS &= ~fl;
}

static uint32_t w3_usb_all_out_ep_irq(const USB_OTG_GlobalTypeDef *u)
{
  uint32_t mask = 0u;
  uint8_t i;
  for (i = 0u; i < 9u; i++)
    {
      if (u->mock_outep[i].DOEPINT != 0u)
        {
          mask |= (UINT32_C(1) << i);
        }
    }
  return mask;
}

static uint32_t w3_usb_out_ep_irq(const USB_OTG_GlobalTypeDef *u, uint8_t epnum)
{
  return u->mock_outep[epnum].DOEPINT;
}

static uint32_t w3_usb_all_in_ep_irq(const USB_OTG_GlobalTypeDef *u)
{
  uint32_t mask = 0u;
  uint8_t i;
  for (i = 0u; i < 9u; i++)
    {
      if (u->mock_inep[i].DIEPINT != 0u)
        {
          mask |= (UINT32_C(1) << i);
        }
    }
  return mask;
}

static uint32_t w3_usb_in_ep_irq(const USB_OTG_GlobalTypeDef *u, uint8_t epnum)
{
  return u->mock_inep[epnum].DIEPINT;
}

static void w3_usb_deact_rwkup(USB_OTG_GlobalTypeDef *u) { (void)u; }

static os_result w3_usb_register(const os_device_desc *dev, os_usb_udc_backend *hw)
{
  (void)dev;
  g_w3_usb_mock.registered_hw = hw;
  __atomic_store_n(&hw->owner,
                   (os_usb_dev_port *)(void *)&g_w3_usb_port_sentinel,
                   __ATOMIC_RELEASE);
  return OS_RESULT_OK;
}

static void w3_usb_on_reset(os_usb_dev_port *p, os_usb_speed s) { (void)p; (void)s; g_w3_usb_mock.on_reset_calls++; }
static void w3_usb_on_disconnect(os_usb_dev_port *p) { (void)p; g_w3_usb_mock.on_disconnect_calls++; }
static void w3_usb_on_suspend(os_usb_dev_port *p) { (void)p; }
static void w3_usb_on_resume(os_usb_dev_port *p) { (void)p; }
static void w3_usb_on_setup(os_usb_dev_port *p, const uint8_t *s) { (void)p; (void)s; }
static void w3_usb_on_setup_dma(os_usb_dev_port *p, uintptr_t setup_bus_addr)
{
  (void)p;
  g_w3_usb_mock.on_setup_dma_calls++;
  g_w3_usb_mock.last_setup_bus_addr = setup_bus_addr;
}
static void w3_usb_on_ep_in_done(os_usb_dev_port *p, uint8_t e, uint32_t x) { (void)p; (void)e; (void)x; }
static void w3_usb_on_ep_out_done(os_usb_dev_port *p, uint8_t e, uint32_t x) { (void)p; (void)e; (void)x; }

static void w3_usb_on_write_reg(volatile uint32_t *reg, uint32_t val)
{
  *reg = val;
  if (reg == &g_w3_usb_hs.GRSTCTL)
    {
      if ((val & (USB_OTG_GRSTCTL_RXFFLSH | USB_OTG_GRSTCTL_TXFFLSH)) != 0u)
        {
          g_w3_usb_mock.flush_writes++;
          if (!g_w3_usb_mock.stuck_flush)
            {
              *reg &= ~(USB_OTG_GRSTCTL_RXFFLSH | USB_OTG_GRSTCTL_TXFFLSH);
            }
        }
      if ((val & USB_OTG_GRSTCTL_CSRST) != 0u)
        {
          g_w3_usb_mock.csrst_writes++;
          if (!g_w3_usb_mock.stuck_csrst)
            {
              *reg &= ~USB_OTG_GRSTCTL_CSRST;
            }
        }
      if (!g_w3_usb_mock.stuck_ahbidl)
        {
          *reg |= USB_OTG_GRSTCTL_AHBIDL;
        }
    }
}

static void w3_usb_on_set_bit(volatile uint32_t *reg, uint32_t bit)
{
  uint32_t i;

  *reg |= bit;
  for (i = 0u; i < 9u; i++)
    {
      if (reg == &g_w3_usb_hs.mock_inep[i].DIEPCTL)
        {
          if ((bit & USB_OTG_DIEPCTL_SNAK) != 0u && !g_w3_usb_mock.stuck_in_nak)
            {
              g_w3_usb_hs.mock_inep[i].DIEPINT |= USB_OTG_DIEPINT_INEPNE;
            }
          if ((bit & USB_OTG_DIEPCTL_EPDIS) != 0u && !g_w3_usb_mock.stuck_epdis)
            {
              *reg &= ~USB_OTG_DIEPCTL_EPENA;
              g_w3_usb_hs.mock_inep[i].DIEPINT |= USB_OTG_DIEPINT_EPDISD;
            }
          break;
        }
      if (reg == &g_w3_usb_hs.mock_outep[i].DOEPCTL)
        {
          if ((bit & USB_OTG_DOEPCTL_EPDIS) != 0u && !g_w3_usb_mock.stuck_epdis)
            {
              *reg &= ~USB_OTG_DOEPCTL_EPENA;
              g_w3_usb_hs.mock_outep[i].DOEPINT |= USB_OTG_DOEPINT_EPDISD;
            }
          break;
        }
    }
}

static os_result w3_usb_dma_resolve(uint8_t master_id,
                                    uintptr_t cpu_addr,
                                    size_t len,
                                    uint8_t req_access,
                                    uintptr_t *out_dma)
{
  (void)master_id;
  (void)cpu_addr;
  (void)len;
  (void)req_access;
  if (g_w3_usb_mock.resolve_fail)
    {
      return (os_result){ OS_UNSUPPORTED, OS_DOMAIN_PLATFORM, 0u, 0u };
    }
  if (out_dma != NULL)
    {
      *out_dma = UINT32_C(0x24001000);
    }
  return OS_RESULT_OK;
}

static os_result w3_usb_dma_alloc(uint8_t master_id,
                                  os_dma_alloc_policy policy,
                                  size_t bytes,
                                  size_t align,
                                  uint8_t **out_cpu,
                                  uintptr_t *out_dma)
{
  uint32_t slot = g_w3_usb_mock.dma_alloc_calls++;
  (void)master_id;
  (void)policy;
  (void)bytes;
  (void)align;
  if (out_cpu != NULL)
    {
      *out_cpu = g_w3_usb_heap_pool[slot & 1u];
    }
  if (out_dma != NULL)
    {
      *out_dma = UINT32_C(0x30000000) + ((slot & 1u) * 1024u);
    }
  return OS_RESULT_OK;
}

static os_result w3_usb_dma_free(uint8_t *cpu)
{
  (void)cpu;
  g_w3_usb_mock.dma_free_calls++;
  return OS_RESULT_OK;
}

static os_result w3_usb_dma_sync(uintptr_t addr, size_t len, os_dma_sync_op op)
{
  (void)addr;
  (void)len;
  (void)op;
  g_w3_usb_mock.dma_sync_calls++;
  return OS_RESULT_OK;
}

#define IS_PCD_ALL_INSTANCE(inst)            ((inst) == USB_OTG_HS)
#define RCC_USBCLKSOURCE_HSI48               W3_USB_CLK_HSI48
#define __HAL_RCC_GET_USB_SOURCE()           w3_usb_get_clk_source()
#define stm32h7_clock_select_usb_crs_sync    w3_usb_select_crs_sync

#undef WRITE_REG
#undef SET_BIT
#define WRITE_REG(REG, VAL)                  w3_usb_on_write_reg(&(REG), (VAL))
#define SET_BIT(REG, BIT)                    w3_usb_on_set_bit(&(REG), (BIT))

#define stm32h7_variant_core_clock_hz        w3_core_clock_hz
#define h7_mock_pwr_get_flag                 w3_usb_pwr_flag
#define HAL_PWREx_EnableUSBVoltageDetector   w3_usb_vdet_enable
#define USB_CoreInit                         w3_usb_core_init
#define USB_EnableGlobalInt                  w3_usb_en_gint
#define USB_DisableGlobalInt                 w3_usb_dis_gint
#define USB_SetCurrentMode                   w3_usb_set_mode
#define USB_GetMode                          w3_usb_get_mode
#define USB_DevInit                          w3_usb_dev_init
#define USB_DevConnect                       w3_usb_connect
#define USB_DevDisconnect                    w3_usb_disconnect
#define USB_SetDevAddress                    w3_usb_set_addr
#define USB_SetTurnaroundTime                w3_usb_set_trdt
#define USB_GetDevSpeed                      w3_usb_get_speed
#define USB_ActivateSetup                    w3_usb_act_setup
#define USB_EP0_OutStart                     w3_usb_ep0_out_start
#define USB_ActivateEndpoint                 w3_usb_act_ep
#define USB_DeactivateEndpoint               w3_usb_deact_ep
#define USB_EPStartXfer                      w3_usb_start_xfer
#define USB_EPSetStall                       w3_usb_set_stall
#define USB_EPClearStall                     w3_usb_clear_stall
#define USB_WritePacket                      w3_usb_write_pkt
#define USB_ReadPacket                       w3_usb_read_pkt
#define USB_ReadInterrupts                   w3_usb_read_irqs
#define USB_ClearInterrupts                  w3_usb_clear_irqs
#define USB_ReadDevAllOutEpInterrupt         w3_usb_all_out_ep_irq
#define USB_ReadDevOutEPInterrupt            w3_usb_out_ep_irq
#define USB_ReadDevAllInEpInterrupt          w3_usb_all_in_ep_irq
#define USB_ReadDevInEPInterrupt             w3_usb_in_ep_irq
#define USB_DeActivateRemoteWakeup           w3_usb_deact_rwkup
#define os_usb_dev_register_device           w3_usb_register
#define os_usb_udc_on_reset                  w3_usb_on_reset
#define os_usb_udc_on_disconnect             w3_usb_on_disconnect
#define os_usb_udc_on_suspend                w3_usb_on_suspend
#define os_usb_udc_on_resume                 w3_usb_on_resume
#define os_usb_udc_on_setup                  w3_usb_on_setup
#define os_usb_udc_on_setup_dma              w3_usb_on_setup_dma
#define os_usb_udc_on_ep_in_done             w3_usb_on_ep_in_done
#define os_usb_udc_on_ep_out_done            w3_usb_on_ep_out_done
#define os_dma_resolve_range                 w3_usb_dma_resolve
#define os_dma_alloc                         w3_usb_dma_alloc
#define os_dma_free                          w3_usb_dma_free
#define os_dma_sync_range                    w3_usb_dma_sync

#include <stm32h7_usb_device.c>

#undef os_dma_sync_range
#undef os_dma_free
#undef os_dma_alloc
#undef os_dma_resolve_range
#undef os_usb_udc_on_ep_out_done
#undef os_usb_udc_on_ep_in_done
#undef os_usb_udc_on_setup_dma
#undef os_usb_udc_on_setup
#undef os_usb_udc_on_resume
#undef os_usb_udc_on_suspend
#undef os_usb_udc_on_disconnect
#undef os_usb_udc_on_reset
#undef os_usb_dev_register_device
#undef USB_DeActivateRemoteWakeup
#undef USB_ReadDevInEPInterrupt
#undef USB_ReadDevAllInEpInterrupt
#undef USB_ReadDevOutEPInterrupt
#undef USB_ReadDevAllOutEpInterrupt
#undef USB_ClearInterrupts
#undef USB_ReadInterrupts
#undef USB_ReadPacket
#undef USB_WritePacket
#undef USB_EPClearStall
#undef USB_EPSetStall
#undef USB_EPStartXfer
#undef USB_DeactivateEndpoint
#undef USB_ActivateEndpoint
#undef USB_EP0_OutStart
#undef USB_ActivateSetup
#undef USB_GetDevSpeed
#undef USB_SetTurnaroundTime
#undef USB_SetDevAddress
#undef USB_DevDisconnect
#undef USB_DevConnect
#undef USB_DevInit
#undef USB_GetMode
#undef USB_SetCurrentMode
#undef USB_DisableGlobalInt
#undef USB_EnableGlobalInt
#undef USB_CoreInit
#undef HAL_PWREx_EnableUSBVoltageDetector
#undef h7_mock_pwr_get_flag
#undef stm32h7_clock_select_usb_crs_sync
#undef __HAL_RCC_GET_USB_SOURCE
#undef RCC_USBCLKSOURCE_HSI48
#undef stm32h7_variant_core_clock_hz
#undef SET_BIT
#undef WRITE_REG
#define SET_BIT(REG, BIT)                    ((REG) |= (BIT))
#define WRITE_REG(REG, VAL)                  ((REG) = (VAL))

static void w3_usb_init_valid_configs(struct stm32h7_usb_device_driver_config *cfg,
                                      os_usb_dev_family_config_t *fam,
                                      const uint16_t *tx_fifos,
                                      bool dma_mode)
{
  memset(cfg, 0, sizeof(*cfg));
  cfg->instance            = &g_w3_usb_hs;
  cfg->tx_fifo_words       = tx_fifos;
  cfg->tx_fifo_count       = 4u;
  cfg->rx_fifo_words       = 128u;
  cfg->phy_itface          = USB_OTG_EMBEDDED_PHY;
  cfg->speed               = USBD_FS_SPEED;
  cfg->dev_endpoints       = 6u;
  cfg->vbus_sensing_enable = false;
  cfg->dma_enable          = dma_mode;

  memset(fam, 0, sizeof(*fam));
  fam->dma.tx_mode   = dma_mode ? OS_TRANSPORT_DMA : OS_TRANSPORT_IRQ;
  fam->dma.rx_mode   = dma_mode ? OS_TRANSPORT_DMA : OS_TRANSPORT_IRQ;
  fam->max_endpoints = 4u;
  fam->hs_capable    = false;
}

static int test_w3_usb_ep_close_open_clears_hw_stall(void)
{
  static const uint16_t k_fifos[4] = { 32u, 64u, 64u, 64u };
  stm32h7_usb_device_priv_storage priv_store;
  stm32h7_usb_device_port *priv = (stm32h7_usb_device_port *)(void *)&priv_store;
  struct stm32h7_usb_device_driver_config cfg;
  os_usb_dev_family_config_t fam;
  os_result rc;

  w3_usb_mock_reset();
  w3_usb_init_valid_configs(&cfg, &fam, k_fifos, false);
  memset(&priv_store, 0, sizeof(priv_store));
  priv->hw_cfg = &cfg;
  priv->usb    = &g_w3_usb_hs;

  /* ep_open rejects EP0 symmetrically with ep_close */
  rc = stm32h7_usb_ep_open(&priv->hw, 0x00u, OS_USB_EP_TYPE_CONTROL, 64u);
  TEST_CHECK(rc.code == OS_INVALID_ARGUMENT);
  rc = stm32h7_usb_ep_open(&priv->hw, 0x80u, OS_USB_EP_TYPE_CONTROL, 64u);
  TEST_CHECK(rc.code == OS_INVALID_ARGUMENT);

  /* Zeroed in_ep[2] slot (num==0, is_in==0): ep_close(0x82) MUST set num=2, is_in=1
   * before USB_EPClearStall(), clearing DIEPCTL2.STALL without touching EP0!
   */
  g_w3_usb_hs.mock_outep[0].DOEPCTL = USB_OTG_DOEPCTL_STALL;
  g_w3_usb_hs.mock_inep[2].DIEPCTL  = USB_OTG_DIEPCTL_STALL;
  stm32h7_usb_ep_close(&priv->hw, 0x82u);
  TEST_CHECK(g_w3_usb_mock.clear_stall_calls == 1u);
  TEST_CHECK(g_w3_usb_mock.clear_stall_last_num == 2u);
  TEST_CHECK(g_w3_usb_mock.clear_stall_last_is_in == 1u);
  TEST_CHECK(g_w3_usb_mock.clear_stall_seq < g_w3_usb_mock.deactivate_ep_seq);
  TEST_CHECK((g_w3_usb_hs.mock_inep[2].DIEPCTL & USB_OTG_DIEPCTL_STALL) == 0u);
  TEST_CHECK((g_w3_usb_hs.mock_outep[0].DOEPCTL & USB_OTG_DOEPCTL_STALL) != 0u);

  /* Zeroed out_ep[3] slot: ep_close(0x03) sets num=3, is_in=0 */
  g_w3_usb_hs.mock_outep[3].DOEPCTL = USB_OTG_DOEPCTL_STALL;
  stm32h7_usb_ep_close(&priv->hw, 0x03u);
  TEST_CHECK(g_w3_usb_mock.clear_stall_last_num == 3u);
  TEST_CHECK(g_w3_usb_mock.clear_stall_last_is_in == 0u);
  TEST_CHECK((g_w3_usb_hs.mock_outep[3].DOEPCTL & USB_OTG_DOEPCTL_STALL) == 0u);

  /* ep_open(0x82) clears sticky STALL strictly BEFORE USB_ActivateEndpoint */
  g_w3_usb_hs.mock_inep[2].DIEPCTL = USB_OTG_DIEPCTL_STALL;
  rc = stm32h7_usb_ep_open(&priv->hw, 0x82u, OS_USB_EP_TYPE_BULK, 64u);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_w3_usb_mock.clear_stall_last_num == 2u);
  TEST_CHECK(g_w3_usb_mock.clear_stall_last_is_in == 1u);
  TEST_CHECK(g_w3_usb_mock.clear_stall_seq < g_w3_usb_mock.activate_ep_seq);
  TEST_CHECK((g_w3_usb_hs.mock_inep[2].DIEPCTL & USB_OTG_DIEPCTL_STALL) == 0u);
  return 0;
}

static int test_w3_usb_probe_gate6_and_split_ops(void)
{
  static const uint16_t k_fifos[4] = { 32u, 64u, 64u, 64u };
  stm32h7_usb_device_priv_storage priv;
  struct stm32h7_irq_config ok_irq  = { OTG_HS_IRQn, 10u };
  struct stm32h7_irq_config bad_irq = { (IRQn_Type)11, 10u };
  os_resource res_ok[1] =
  {
    { OS_RESOURCE_IRQ, NULL, (const uint8_t *)&ok_irq, (uint32_t)sizeof(ok_irq) }
  };
  os_resource res_bad[1] =
  {
    { OS_RESOURCE_IRQ, NULL, (const uint8_t *)&bad_irq, (uint32_t)sizeof(bad_irq) }
  };
  struct stm32h7_usb_device_driver_config cfg;
  os_usb_dev_family_config_t fam;
  os_device_desc dev;
  os_result rc;

  w3_usb_mock_reset();
  w3_usb_init_valid_configs(&cfg, &fam, k_fifos, true);
  memset(&dev, 0, sizeof(dev));
  dev.name           = "usb0";
  dev.family         = OS_FAMILY_USB_DEV;
  dev.family_config  = (uint8_t *)&fam;
  dev.hw_config      = (uint8_t *)&cfg;
  dev.drv_priv       = (uintptr_t)&priv;
  dev.resources      = res_ok;
  dev.resource_count = 1u;

  /* Invalid speed */
  cfg.speed = 1u;
  rc = stm32h7_usb_device_probe(&dev, &cfg);
  TEST_CHECK(rc.code != OS_OK);
  cfg.speed = USBD_FS_SPEED;

  /* Embedded PHY cannot run HS speed */
  cfg.speed      = USBD_HS_SPEED;
  fam.hs_capable = true;
  rc = stm32h7_usb_device_probe(&dev, &cfg);
  TEST_CHECK(rc.code != OS_OK);
  cfg.speed      = USBD_FS_SPEED;
  fam.hs_capable = false;

  /* NULL family_config rejected */
  dev.family_config = NULL;
  rc = stm32h7_usb_device_probe(&dev, &cfg);
  TEST_CHECK(rc.code != OS_OK);
  dev.family_config = (uint8_t *)&fam;

  /* dma_enable mismatch vs tx_mode/rx_mode rejected */
  fam.dma.tx_mode = OS_TRANSPORT_IRQ;
  fam.dma.rx_mode = OS_TRANSPORT_IRQ;
  rc = stm32h7_usb_device_probe(&dev, &cfg);
  TEST_CHECK(rc.code != OS_OK);
  fam.dma.tx_mode = OS_TRANSPORT_DMA;
  fam.dma.rx_mode = OS_TRANSPORT_DMA;

  /* hs_capable mismatch rejected */
  fam.hs_capable = true;
  rc = stm32h7_usb_device_probe(&dev, &cfg);
  TEST_CHECK(rc.code != OS_OK);
  fam.hs_capable = false;

  /* max_endpoints > dev_endpoints rejected */
  fam.max_endpoints = 7u;
  rc = stm32h7_usb_device_probe(&dev, &cfg);
  TEST_CHECK(rc.code != OS_OK);
  fam.max_endpoints = 4u;

  /* Bogus instance rejected */
  cfg.instance = &g_w3_usb_bogus;
  rc = stm32h7_usb_device_probe(&dev, &cfg);
  TEST_CHECK(rc.code != OS_OK);
  cfg.instance = &g_w3_usb_hs;

  /* Wrong IRQn rejected */
  dev.resources = res_bad;
  rc = stm32h7_usb_device_probe(&dev, &cfg);
  TEST_CHECK(rc.code != OS_OK);
  dev.resources = res_ok;

  /* Valid DMA probe binds g_stm32h7_usb_ops_dma and selects USB1 CRS SOF on HSI48 */
  memset(&priv, 0, sizeof(priv));
  rc = stm32h7_usb_device_probe(&dev, &cfg);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_w3_usb_mock.crs_sync_calls == 1u);
  TEST_CHECK(g_w3_usb_mock.crs_sync_last_src == RCC_CRS_SYNC_SOURCE_USB1);
  TEST_CHECK(g_w3_usb_mock.registered_hw->ops == &g_stm32h7_usb_ops_dma);
  TEST_CHECK(g_w3_usb_mock.registered_hw->ops->ep_tx_dma != NULL);
  TEST_CHECK(g_w3_usb_mock.registered_hw->ops->ep_rx_dma != NULL);
  TEST_CHECK(g_w3_usb_mock.registered_hw->ops->ep_tx_irq == NULL);
  TEST_CHECK(g_w3_usb_mock.registered_hw->ops->ep_rx_irq == NULL);

  /* Non-HSI48 USB clock source skips CRS sync selection */
  w3_usb_mock_reset();
  g_w3_usb_mock.usb_clk_source = W3_USB_CLK_PLL3;
  w3_usb_init_valid_configs(&cfg, &fam, k_fifos, false);
  memset(&priv, 0, sizeof(priv));
  rc = stm32h7_usb_device_probe(&dev, &cfg);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_w3_usb_mock.crs_sync_calls == 0u);

  /* ULPI PHY on HSI48 skips CRS sync selection */
  w3_usb_mock_reset();
  w3_usb_init_valid_configs(&cfg, &fam, k_fifos, false);
  cfg.phy_itface = USB_OTG_ULPI_PHY;
  cfg.speed      = USBD_HS_SPEED;
  fam.hs_capable = true;
  memset(&priv, 0, sizeof(priv));
  rc = stm32h7_usb_device_probe(&dev, &cfg);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_w3_usb_mock.crs_sync_calls == 0u);

  /* Valid IRQ probe binds g_stm32h7_usb_ops_irq (only IRQ submit slots non-NULL) */
  w3_usb_mock_reset();
  w3_usb_init_valid_configs(&cfg, &fam, k_fifos, false);
  memset(&priv, 0, sizeof(priv));
  rc = stm32h7_usb_device_probe(&dev, &cfg);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_w3_usb_mock.crs_sync_calls == 1u);
  TEST_CHECK(g_w3_usb_mock.crs_sync_last_src == RCC_CRS_SYNC_SOURCE_USB1);
  TEST_CHECK(g_w3_usb_mock.registered_hw->ops == &g_stm32h7_usb_ops_irq);
  TEST_CHECK(g_w3_usb_mock.registered_hw->ops->ep_tx_irq != NULL);
  TEST_CHECK(g_w3_usb_mock.registered_hw->ops->ep_rx_irq != NULL);
  TEST_CHECK(g_w3_usb_mock.registered_hw->ops->ep_tx_dma == NULL);
  TEST_CHECK(g_w3_usb_mock.registered_hw->ops->ep_rx_dma == NULL);
  return 0;
}

static int test_w3_usb_stop_epena_stupcnt_zlp_ahberr(void)
{
  static const uint16_t k_fifos[4] = { 32u, 64u, 64u, 64u };
  stm32h7_usb_device_priv_storage priv_store;
  stm32h7_usb_device_port *priv = (stm32h7_usb_device_port *)(void *)&priv_store;
  struct stm32h7_irq_config ok_irq = { OTG_HS_IRQn, 10u };
  os_resource res_ok[1] =
  {
    { OS_RESOURCE_IRQ, NULL, (const uint8_t *)&ok_irq, (uint32_t)sizeof(ok_irq) }
  };
  struct stm32h7_usb_device_driver_config cfg;
  os_usb_dev_family_config_t fam;
  os_device_desc dev;
  uint8_t dummy_buf[8] = { 0u };
  os_result rc;

  /* 1) DMA mode with unreachable .bss -> os_dma_alloc fallback, rollback frees */
  w3_usb_mock_reset();
  w3_usb_init_valid_configs(&cfg, &fam, k_fifos, true);
  memset(&dev, 0, sizeof(dev));
  dev.name           = "usb0";
  dev.family         = OS_FAMILY_USB_DEV;
  dev.family_config  = (uint8_t *)&fam;
  dev.hw_config      = (uint8_t *)&cfg;
  dev.drv_priv       = (uintptr_t)&priv_store;
  dev.resources      = res_ok;
  dev.resource_count = 1u;

  rc = stm32h7_usb_device_probe(&dev, &cfg);
  TEST_CHECK(rc.code == OS_OK);

  g_w3_usb_mock.resolve_fail   = true;
  g_w3_usb_mock.core_init_fail = true;
  rc = stm32h7_usb_start(&priv->hw, UINT32_C(0x30001000));
  TEST_CHECK(rc.code != OS_OK);
  TEST_CHECK(g_w3_usb_mock.dma_alloc_calls == 2u);
  TEST_CHECK(g_w3_usb_mock.dma_free_calls == 2u);
  TEST_CHECK(priv->zlp_tx_heap == NULL && priv->zlp_rx_heap == NULL);

  /* 2) Successful DMA start, ZLP EPENA->OS_BUSY, AHBERR disconnect, stop clears DMAEN */
  g_w3_usb_mock.core_init_fail = false;
  rc = stm32h7_usb_start(&priv->hw, UINT32_C(0x30001000));
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK((g_w3_usb_hs.GAHBCFG & USB_OTG_GAHBCFG_DMAEN) != 0u);
  TEST_CHECK(g_w3_usb_mock.dma_alloc_calls == 4u);

  rc = stm32h7_usb_ep_open(&priv->hw, 0x81u, OS_USB_EP_TYPE_BULK, 64u);
  TEST_CHECK(rc.code == OS_OK);
  rc = stm32h7_usb_ep_open(&priv->hw, 0x01u, OS_USB_EP_TYPE_BULK, 64u);
  TEST_CHECK(rc.code == OS_OK);
  rc = stm32h7_usb_ep_open(&priv->hw, 0x82u, OS_USB_EP_TYPE_BULK, 64u);
  TEST_CHECK(rc.code == OS_OK);

  g_w3_usb_hs.mock_inep[1].DIEPCTL = USB_OTG_DIEPCTL_EPENA;
  rc = stm32h7_usb_ep_tx_dma(&priv->hw, 0x81u, 0u, 0u); /* ZLP while EPENA==1 */
  TEST_CHECK(rc.code == OS_BUSY);
  g_w3_usb_hs.mock_inep[1].DIEPCTL = 0u;

  /* DOEPINT_AHBERR + stale ENUMDNE: masks EP + SNAK + on_disconnect WITHOUT SDIS or hw_faulted */
  g_w3_usb_hs.mock_dev.DAINTMSK     = UINT32_C(0x00020004);
  g_w3_usb_hs.GINTSTS               = USB_OTG_GINTSTS_OEPINT | USB_OTG_GINTSTS_ENUMDNE;
  g_w3_usb_hs.mock_outep[1].DOEPINT = USB_OTG_DOEPINT_AHBERR;
  on_usb_irq(&priv->irq_listener);
  TEST_CHECK((g_w3_usb_hs.mock_outep[1].DOEPINT & USB_OTG_DOEPINT_AHBERR) == 0u);
  TEST_CHECK((g_w3_usb_hs.mock_dev.DAINTMSK & (UINT32_C(1) << 17)) == 0u);
  TEST_CHECK((g_w3_usb_hs.mock_outep[1].DOEPCTL & USB_OTG_DOEPCTL_SNAK) != 0u);
  TEST_CHECK((g_w3_usb_hs.mock_dev.DCTL & USB_OTG_DCTL_SDIS) == 0u);
  TEST_CHECK(!usb_is_faulted(priv));
  TEST_CHECK(priv->ahberr_count == 1u);
  TEST_CHECK(g_w3_usb_mock.disconnect_calls == 0u);
  TEST_CHECK(g_w3_usb_mock.on_disconnect_calls == 1u);
  TEST_CHECK(g_w3_usb_mock.on_reset_calls == 0u);

  /* DIEPINT_AHBERR + stale ENUMDNE: masks EP + SNAK + on_disconnect WITHOUT SDIS or hw_faulted */
  g_w3_usb_hs.GINTSTS              = USB_OTG_GINTSTS_IEPINT | USB_OTG_GINTSTS_ENUMDNE;
  g_w3_usb_hs.mock_inep[2].DIEPINT = USB_OTG_DIEPINT_AHBERR;
  on_usb_irq(&priv->irq_listener);
  TEST_CHECK((g_w3_usb_hs.mock_inep[2].DIEPINT & USB_OTG_DIEPINT_AHBERR) == 0u);
  TEST_CHECK((g_w3_usb_hs.mock_dev.DAINTMSK & (UINT32_C(1) << 2)) == 0u);
  TEST_CHECK((g_w3_usb_hs.mock_inep[2].DIEPCTL & USB_OTG_DIEPCTL_SNAK) != 0u);
  TEST_CHECK((g_w3_usb_hs.mock_dev.DCTL & USB_OTG_DCTL_SDIS) == 0u);
  TEST_CHECK(!usb_is_faulted(priv));
  TEST_CHECK(priv->ahberr_count == 2u);
  TEST_CHECK(g_w3_usb_mock.disconnect_calls == 0u);
  TEST_CHECK(g_w3_usb_mock.on_disconnect_calls == 2u);
  TEST_CHECK(g_w3_usb_mock.on_reset_calls == 0u);
  TEST_CHECK(g_w3_usb_mock.dma_sync_calls == 4u);
  g_w3_usb_hs.GINTSTS = 0u;

  /* R1-USB-P3-2: static .bss ZLP fast path also calls os_dma_sync_range() */
  {
    uint8_t *heap_out = NULL;
    uintptr_t dma_out = 0u;
    uint32_t before_sync = g_w3_usb_mock.dma_sync_calls;
    g_w3_usb_mock.resolve_fail = false;
    rc = usb_resolve_or_alloc_zlp(g_usb_zlp_tx_dummy, sizeof(g_usb_zlp_tx_dummy),
                                  OS_MEMORY_ACCESS_READ, true, &heap_out, &dma_out);
    TEST_CHECK(rc.code == OS_OK && heap_out == NULL);
    TEST_CHECK(g_w3_usb_mock.dma_sync_calls == before_sync + 1u);
    rc = usb_resolve_or_alloc_zlp(g_usb_zlp_rx_dummy, sizeof(g_usb_zlp_rx_dummy),
                                  OS_MEMORY_ACCESS_WRITE, false, &heap_out, &dma_out);
    TEST_CHECK(rc.code == OS_OK && heap_out == NULL);
    TEST_CHECK(g_w3_usb_mock.dma_sync_calls == before_sync + 2u);
  }

  /* Unlocked stop() detaches IRQ, directly clears masks, clears DMAEN, flushes, frees ZLP */
  g_w3_usb_hs.GINTMSK           = UINT32_C(0xFFFFFFFF);
  g_w3_usb_hs.mock_dev.DAINTMSK = UINT32_C(0xFFFFFFFF);
  stm32h7_usb_stop(&priv->hw);
  TEST_CHECK(g_h7_mock.irq_detach_calls == 1u);
  TEST_CHECK(g_w3_usb_mock.disconnect_calls == 1u);
  TEST_CHECK(g_w3_usb_hs.GINTMSK == 0u);
  TEST_CHECK(g_w3_usb_hs.mock_dev.DAINTMSK == 0u);
  TEST_CHECK((g_w3_usb_hs.GAHBCFG & USB_OTG_GAHBCFG_DMAEN) == 0u);
  TEST_CHECK(g_w3_usb_mock.flush_writes == 2u);
  TEST_CHECK(g_w3_usb_mock.dma_free_calls == 4u);

  /* 3) Slave (IRQ) mode: EPENA->OS_BUSY + ep0_arm_setup zeroes xfer & sets STUPCNT=3 */
  w3_usb_mock_reset();
  w3_usb_init_valid_configs(&cfg, &fam, k_fifos, false);
  memset(&priv_store, 0, sizeof(priv_store));
  rc = stm32h7_usb_device_probe(&dev, &cfg);
  TEST_CHECK(rc.code == OS_OK);
  rc = stm32h7_usb_start(&priv->hw, 0u);
  TEST_CHECK(rc.code == OS_OK);
  rc = stm32h7_usb_ep_open(&priv->hw, 0x01u, OS_USB_EP_TYPE_BULK, 64u);
  TEST_CHECK(rc.code == OS_OK);

  g_w3_usb_hs.mock_outep[1].DOEPCTL = USB_OTG_DOEPCTL_EPENA;
  rc = stm32h7_usb_ep_rx_irq(&priv->hw, 0x01u, dummy_buf, sizeof(dummy_buf));
  TEST_CHECK(rc.code == OS_BUSY);

  /* Slave ep0_arm_setup while EPENA==1 still reloads STUPCNT=3 & clears xfer_* */
  priv->out_ep[0].xfer_buff  = dummy_buf;
  priv->out_ep[0].xfer_len   = 64u;
  priv->out_ep[0].xfer_size  = 64u;
  priv->out_ep[0].xfer_count = 16u;
  g_w3_usb_hs.mock_outep[0].DOEPCTL  = USB_OTG_DOEPCTL_EPENA;
  g_w3_usb_hs.mock_outep[0].DOEPINT  = 0u;
  g_w3_usb_hs.mock_outep[0].DOEPTSIZ = 0u;
  rc = stm32h7_usb_ep0_arm_setup(&priv->hw, 0u);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(priv->out_ep[0].xfer_buff == NULL);
  TEST_CHECK(priv->out_ep[0].xfer_len == 0u);
  TEST_CHECK(priv->out_ep[0].xfer_size == 0u);
  TEST_CHECK((g_w3_usb_hs.mock_outep[0].DOEPTSIZ & USB_OTG_DOEPTSIZ_STUPCNT) ==
             (3u << USB_OTG_DOEPTSIZ_STUPCNT_Pos));

  /* Slave ep0_arm_setup with EPENA==0 must NOT set DOEPCTL0.EPENA */
  g_w3_usb_hs.mock_outep[0].DOEPCTL  = 0u;
  g_w3_usb_hs.mock_outep[0].DOEPTSIZ = 0u;
  rc = stm32h7_usb_ep0_arm_setup(&priv->hw, 0u);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK((g_w3_usb_hs.mock_outep[0].DOEPCTL & USB_OTG_DOEPCTL_EPENA) == 0u);
  TEST_CHECK((g_w3_usb_hs.mock_outep[0].DOEPTSIZ & USB_OTG_DOEPTSIZ_STUPCNT) ==
             (3u << USB_OTG_DOEPTSIZ_STUPCNT_Pos));

  stm32h7_usb_stop(&priv->hw);
  return 0;
}

static int test_w3_usb_v3_faulted_zlp_leaked_and_setup_dma(void)
{
  static const uint16_t k_fifos[4] = { 32u, 64u, 64u, 64u };
  stm32h7_usb_device_priv_storage priv_store;
  stm32h7_usb_device_port *priv = (stm32h7_usb_device_port *)(void *)&priv_store;
  struct stm32h7_irq_config ok_irq = { OTG_HS_IRQn, 10u };
  os_resource res_ok[1] =
  {
    { OS_RESOURCE_IRQ, NULL, (const uint8_t *)&ok_irq, (uint32_t)sizeof(ok_irq) }
  };
  struct stm32h7_usb_device_driver_config cfg;
  os_usb_dev_family_config_t fam;
  os_device_desc dev;
  os_result rc;

  w3_usb_mock_reset();
  w3_usb_init_valid_configs(&cfg, &fam, k_fifos, true);
  memset(&dev, 0, sizeof(dev));
  dev.name           = "usb0";
  dev.family         = OS_FAMILY_USB_DEV;
  dev.family_config  = (uint8_t *)&fam;
  dev.hw_config      = (uint8_t *)&cfg;
  dev.drv_priv       = (uintptr_t)&priv_store;
  dev.resources      = res_ok;
  dev.resource_count = 1u;

  g_w3_usb_mock.resolve_fail = true;
  TEST_CHECK(stm32h7_usb_device_probe(&dev, &cfg).code == OS_OK);
  TEST_CHECK(stm32h7_usb_start(&priv->hw, UINT32_C(0x30002000)).code == OS_OK);

  /* 1) ep_open enforces non-EP0 CONTROL rejection and USB 2.0 FS MPS caps */
  TEST_CHECK(stm32h7_usb_ep_open(&priv->hw, 0x81u, OS_USB_EP_TYPE_CONTROL, 64u).code == OS_UNSUPPORTED);
  TEST_CHECK(stm32h7_usb_ep_open(&priv->hw, 0x81u, OS_USB_EP_TYPE_BULK, 128u).code == OS_INVALID_ARGUMENT);
  TEST_CHECK(stm32h7_usb_ep_open(&priv->hw, 0x81u, OS_USB_EP_TYPE_BULK, 64u).code == OS_OK);

  /* M8: OUT EP RX FIFO capacity guard rejects mps=1024 on rx_fifo_words=128 */
  cfg.speed               = USBD_HS_SPEED;
  g_w3_usb_mock.dev_speed = USBD_HS_SPEED;
  TEST_CHECK(stm32h7_usb_ep_open(&priv->hw, 0x01u, OS_USB_EP_TYPE_INTERRUPT, 1024u).code == OS_CONFIG_CONFLICT);
  TEST_CHECK(stm32h7_usb_ep_open(&priv->hw, 0x01u, OS_USB_EP_TYPE_BULK, 512u).code == OS_OK);
  cfg.speed               = USBD_FS_SPEED;
  g_w3_usb_mock.dev_speed = USBD_FS_SPEED;

  /* 2) DMA SETUP passes setup_bus_addr = doepdma - 8 to os_usb_udc_on_setup_dma() */
  g_w3_usb_hs.mock_outep[0].DOEPDMA = UINT32_C(0x30002008);
  g_w3_usb_hs.mock_outep[0].DOEPINT = USB_OTG_DOEPINT_STUP;
  g_w3_usb_hs.GINTSTS               = USB_OTG_GINTSTS_OEPINT;
  on_usb_irq(&priv->irq_listener);
  TEST_CHECK(g_w3_usb_mock.on_setup_dma_calls == 1u);
  TEST_CHECK(g_w3_usb_mock.last_setup_bus_addr == UINT32_C(0x30002000));

  /* 3) Stuck IN EPDIS triggers usb_isolate_hw_fault() -> hw_faulted fail-closed */
  g_w3_usb_mock.stuck_epdis        = true;
  g_w3_usb_hs.mock_inep[1].DIEPCTL = USB_OTG_DIEPCTL_EPENA;
  g_w3_usb_hs.mock_inep[1].DIEPINT = 0u;
  stm32h7_usb_ep_abort(&priv->hw, 0x81u);
  TEST_CHECK(usb_is_faulted(priv));
  TEST_CHECK(priv->abort_timeout_count == 1u);
  TEST_CHECK(g_w3_usb_mock.csrst_writes == 1u);
  TEST_CHECK((g_w3_usb_hs.mock_dev.DCTL & USB_OTG_DCTL_SDIS) != 0u);
  TEST_CHECK(stm32h7_usb_ep_open(&priv->hw, 0x82u, OS_USB_EP_TYPE_BULK, 64u).code == OS_IO_ERROR);
  TEST_CHECK(stm32h7_usb_ep_stall(&priv->hw, 0x81u, true).code == OS_IO_ERROR);
  TEST_CHECK(stm32h7_usb_set_address(&priv->hw, 5u).code == OS_IO_ERROR);
  TEST_CHECK(stm32h7_usb_ep0_arm_setup(&priv->hw, UINT32_C(0x30002000)).code == OS_IO_ERROR);
  TEST_CHECK(stm32h7_usb_ep_tx_dma(&priv->hw, 0x81u, 0u, 0u).code == OS_IO_ERROR);

  /* ep_close skips LL calls when hw_faulted; ep_is_stalled reads SW state only */
  priv->in_ep[1].is_stall          = 1u;
  g_w3_usb_hs.mock_inep[1].DIEPCTL = 0u;
  TEST_CHECK(stm32h7_usb_ep_is_stalled(&priv->hw, 0x81u));
  {
    uint32_t before_deact = g_w3_usb_mock.deactivate_ep_calls;
    stm32h7_usb_ep_close(&priv->hw, 0x81u);
    TEST_CHECK(g_w3_usb_mock.deactivate_ep_calls == before_deact);
    TEST_CHECK(priv->in_ep[1].maxpacket == 0u);
    TEST_CHECK(priv->in_ep[1].is_stall == 0u);
  }

  /* 4) Restart clears hw_faulted; stuck TX FIFO flush on USBRST unwinds before ENUMDNE */
  g_w3_usb_mock.stuck_epdis = false;
  stm32h7_usb_stop(&priv->hw);
  TEST_CHECK(stm32h7_usb_start(&priv->hw, UINT32_C(0x30002000)).code == OS_OK);
  TEST_CHECK(!usb_is_faulted(priv));

  g_w3_usb_mock.stuck_flush = true;
  g_w3_usb_hs.GINTSTS       = USB_OTG_GINTSTS_USBRST | USB_OTG_GINTSTS_ENUMDNE;
  on_usb_irq(&priv->irq_listener);
  TEST_CHECK(usb_is_faulted(priv));
  TEST_CHECK(g_w3_usb_mock.on_reset_calls == 0u);

  /* 5) stop() with stuck AHBIDL keeps DMAEN, skips ZLP free, latches zlp_leaked -> start() OS_IO_ERROR */
  g_w3_usb_mock.stuck_flush  = false;
  g_w3_usb_mock.stuck_ahbidl = true;
  g_w3_usb_hs.GRSTCTL        = 0u;
  {
    uint32_t before_free = g_w3_usb_mock.dma_free_calls;
    stm32h7_usb_stop(&priv->hw);
    TEST_CHECK((g_w3_usb_hs.GAHBCFG & USB_OTG_GAHBCFG_DMAEN) != 0u);
    TEST_CHECK(g_w3_usb_mock.dma_free_calls == before_free);
    TEST_CHECK(priv->zlp_leaked);
  }
  rc = stm32h7_usb_start(&priv->hw, UINT32_C(0x30002000));
  TEST_CHECK(rc.code == OS_IO_ERROR);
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
  w3_run_one("w3_usb_ep_close_open_clears_hw_stall",
             test_w3_usb_ep_close_open_clears_hw_stall);
  w3_run_one("w3_usb_probe_gate6_and_split_ops",
             test_w3_usb_probe_gate6_and_split_ops);
  w3_run_one("w3_usb_stop_epena_stupcnt_zlp_ahberr",
             test_w3_usb_stop_epena_stupcnt_zlp_ahberr);
  w3_run_one("w3_usb_v3_faulted_zlp_leaked_and_setup_dma",
             test_w3_usb_v3_faulted_zlp_leaked_and_setup_dma);
}
