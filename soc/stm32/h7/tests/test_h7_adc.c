#include "h7_test_common.h"

#include <errno.h>
#include <host_fault_inject.h>
#include <nuttx/mutex.h>
#include <string.h>

#define CONFIG_STM32H7_ADC    1
#define CONFIG_STM32H7_ADC_CH 1
#ifndef NXMUTEX_INITIALIZER
#  define NXMUTEX_INITIALIZER {{ 0u, 0u }}
#endif

#define nxsem_set_protocol(s, p) h7_test_record_sem_protocol((s), (p))
#include <stm32h7_adc.c>
#undef nxsem_set_protocol

typedef struct mutex_holder_ctx
{
  mutex_t       *mtx;
  uint32_t       hold_ms;
  volatile bool *locked_ev;
  volatile bool *released_ev;
} mutex_holder_ctx;

static void mutex_holder_worker(void *arg)
{
  mutex_holder_ctx *ctx = (mutex_holder_ctx *)arg;

  while (nxmutex_trylock(ctx->mtx) != 0)
    {
      h7_sleep_ms(1u);
    }

  __atomic_store_n(ctx->locked_ev, true, __ATOMIC_RELEASE);
  h7_sleep_ms(ctx->hold_ms);
  __atomic_store_n(ctx->released_ev, true, __ATOMIC_RELEASE);
  (void)nxmutex_unlock(ctx->mtx);
}

static volatile bool g_adc_worker_released = false;
static volatile bool g_adc_detach_saw_released = false;
static volatile bool g_adc_clk_off_saw_released = false;

static void adc_on_irq_detach_check(IRQn_Type irqn)
{
  (void)irqn;
  g_adc_detach_saw_released =
      __atomic_load_n(&g_adc_worker_released, __ATOMIC_ACQUIRE);
}

static void adc_on_clk_disable_check(const void *dev)
{
  (void)dev;
  g_adc_clk_off_saw_released =
      __atomic_load_n(&g_adc_worker_released, __ATOMIC_ACQUIRE);
}

static void adc_dummy_irq_cb(stm32h7_adc_irq_target *self)
{
  (void)self;
}

int test_s4_bug4_adc_irq_unregister_ecanceled_contended(void)
{
  stm32h7_adc_irq_target target;
  mutex_holder_ctx ctx;
  h7_thread worker;
  volatile bool locked_ev = false;
  os_result rc;

  h7_mock_env_reset();
  memset(&target, 0, sizeof(target));
  target.on_adc_irq = adc_dummy_irq_cb;

  /* Initialize static bus mutex & spinlock for host runtime */
  memset(&g_adc12_irq_bus, 0, sizeof(g_adc12_irq_bus));
  TEST_CHECK(nxmutex_init(&g_adc12_irq_bus.reg_lock) == 0);
  spin_lock_init(&g_adc12_irq_bus.lock);
  g_adc12_irq_bus.listener.on_irq = on_adc12_shared_irq;
  g_adc12_irq_bus.irqn            = ADC_IRQn;

  rc = stm32h7_adc_irq_register(1u, ADC_IRQn, 10u, &target);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_adc12_irq_bus.refcount == 1u);
  TEST_CHECK(g_adc12_irq_bus.attached);

  g_adc_worker_released     = false;
  g_adc_detach_saw_released = false;
  g_h7_mock.on_irq_detach   = adc_on_irq_detach_check;

  ctx.mtx         = &g_adc12_irq_bus.reg_lock;
  ctx.hold_ms     = 5u;
  ctx.locked_ev   = &locked_ev;
  ctx.released_ev = &g_adc_worker_released;

  TEST_CHECK(h7_thread_start(&worker, mutex_holder_worker, &ctx));
  while (!__atomic_load_n(&locked_ev, __ATOMIC_ACQUIRE))
    {
      h7_sleep_ms(1u);
    }

  /* Inject -ECANCELED while worker holds bus->reg_lock */
  host_fault_inject_reset();
  host_fault_inject_mutex_lock_err(-ECANCELED, 5u);

  stm32h7_adc_irq_unregister(1u, &target);
  h7_thread_join(&worker);

  TEST_CHECK(host_fault_inject_mutex_lock_hits() > 0u);
  TEST_CHECK(g_adc_detach_saw_released);
  TEST_CHECK(g_adc12_irq_bus.refcount == 0u);
  TEST_CHECK(!g_adc12_irq_bus.attached);
  TEST_CHECK(g_adc12_irq_bus.targets[0] == NULL);
  TEST_CHECK(g_h7_mock.irq_detach_calls == 1u);
  TEST_CHECK(!nxmutex_is_locked(&g_adc12_irq_bus.reg_lock));

  host_fault_inject_reset();
  nxmutex_destroy(&g_adc12_irq_bus.reg_lock);
  return 0;
}

int test_s4_bug5_adc_ch_close_ecanceled_contended(void)
{
  static _Alignas(32) stm32h7_adc_priv_storage ctrl_priv;
  static stm32h7_adc_ch_priv_storage ch_priv;
  static struct stm32h7_adc_driver_config ctrl_cfg;
  static struct stm32h7_adc_ch_driver_config ch_cfg;
  static stm32h7_adc_hw_channel hw_ch;
  static os_device_desc ctrl_dev;
  stm32h7_adc_ctrl *ctrl;
  stm32h7_adc_ch_hw *ch;
  mutex_holder_ctx ctx;
  h7_thread worker;
  volatile bool locked_ev = false;
  uint32_t clk_en_before;
  uint32_t clk_dis_before;
  os_result rc;

  h7_mock_env_reset();
  memset(&ctrl_priv, 0, sizeof(ctrl_priv));
  memset(&ch_priv, 0, sizeof(ch_priv));
  memset(&ctrl_cfg, 0, sizeof(ctrl_cfg));
  memset(&ch_cfg, 0, sizeof(ch_cfg));
  memset(&hw_ch, 0, sizeof(hw_ch));
  memset(&ctrl_dev, 0, sizeof(ctrl_dev));

  ctrl_cfg.instance        = ADC1;
  ctrl_cfg.instance_number = 1u;
  ctrl_cfg.vref_uv         = 3300000u;
  ctrl_cfg.irqn            = ADC_IRQn;
  ctrl_cfg.irq_priority    = 10u;
  ctrl_cfg.resolution_bits = 16u;
  ctrl_cfg.transport_mode  = OS_TRANSPORT_POLL;
  ctrl_cfg.is_adc3_v90     = false;

  ctrl_dev.name      = "adc1";
  ctrl_dev.driver    = &stm32h7_adc_driver;
  ctrl_dev.hw_config = (uint8_t *)&ctrl_cfg;
  ctrl_dev.drv_priv  = (uintptr_t)&ctrl_priv;

  rc = stm32h7_adc_driver_probe(&ctrl_dev, &ctrl_cfg);
  TEST_CHECK(rc.code == OS_OK);

  ctrl = (stm32h7_adc_ctrl *)(uintptr_t)ctrl_dev.drv_priv;

  /* S4-BUG-8 runtime verification: ISR-posted done_sem set to SEM_PRIO_NONE */
  TEST_CHECK(g_h7_mock.sem_prio_none_calls == 1u);
  TEST_CHECK(g_h7_mock.sem_prio_none_last == &ctrl->done_sem);

  hw_ch.channel_number  = 1u;
  hw_ch.sample_time_idx = 2u;
  ch_cfg.parent_adc     = &ctrl_dev;
  ch_cfg.channels       = &hw_ch;
  ch_cfg.channel_count  = 1u;

  ch = (stm32h7_adc_ch_hw *)(uintptr_t)&ch_priv;
  ch->cfg    = &ch_cfg;
  ch->ctrl   = ctrl;
  ch->in_use = true;

  clk_en_before  = g_h7_mock.clk_enable_calls;
  clk_dis_before = g_h7_mock.clk_disable_calls;

  rc = adc_ch_open(&ch->backend);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(ch->is_open);
  TEST_CHECK(ctrl->open_refcount == 1u);
  TEST_CHECK(g_h7_mock.clk_enable_calls == clk_en_before + 1u);

  g_adc_worker_released      = false;
  g_adc_clk_off_saw_released = false;
  g_h7_mock.on_clk_disable   = adc_on_clk_disable_check;

  ctx.mtx         = &ctrl->bus_lock;
  ctx.hold_ms     = 5u;
  ctx.locked_ev   = &locked_ev;
  ctx.released_ev = &g_adc_worker_released;

  TEST_CHECK(h7_thread_start(&worker, mutex_holder_worker, &ctx));
  while (!__atomic_load_n(&locked_ev, __ATOMIC_ACQUIRE))
    {
      h7_sleep_ms(1u);
    }

  /* Inject -ECANCELED while worker holds ctrl->bus_lock */
  host_fault_inject_reset();
  host_fault_inject_mutex_lock_err(-ECANCELED, 5u);

  rc = adc_ch_close(&ch->backend, OS_DEADLINE_MS(50));
  h7_thread_join(&worker);

  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(host_fault_inject_mutex_lock_hits() > 0u);
  TEST_CHECK(g_adc_clk_off_saw_released);
  TEST_CHECK(!ch->is_open);
  TEST_CHECK(ctrl->open_refcount == 0u);
  TEST_CHECK(g_h7_mock.clk_disable_calls == clk_dis_before + 1u);
  TEST_CHECK(!nxmutex_is_locked(&ctrl->bus_lock));

  host_fault_inject_reset();
  nxmutex_destroy(&ctrl->bus_lock);
  nxsem_destroy(&ctrl->done_sem);
  return 0;
}
