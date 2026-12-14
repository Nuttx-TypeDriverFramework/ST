#include "h7_test_common.h"

#include <errno.h>
#include <host_fault_inject.h>
#include <nuttx/mutex.h>
#include <nuttx/typed/dma.h>
#include <string.h>

#define CONFIG_STM32H7_ADC    1
#define CONFIG_STM32H7_ADC_CH 1
#ifndef NXMUTEX_INITIALIZER
#  define NXMUTEX_INITIALIZER {{ 0u, 0u }}
#endif

/* Local mock shims for HAL/LL ADC symbols added in Wave 4 (mock_hal frozen) */
#ifndef DMA_REQUEST_ADC1
#  define DMA_REQUEST_ADC1                9u
#endif
#ifndef DMA_REQUEST_ADC2
#  define DMA_REQUEST_ADC2                10u
#endif
#ifndef BDMA_REQUEST_ADC3
#  define BDMA_REQUEST_ADC3               17u
#endif
#ifndef ADC_EXTERNALTRIG_T1_TRGO
#  define ADC_EXTERNALTRIG_T1_TRGO        UINT32_C(0x00000240)
#  define ADC_EXTERNALTRIG_T2_TRGO        UINT32_C(0x000002C0)
#  define ADC_EXTERNALTRIG_T3_TRGO        UINT32_C(0x00000100)
#  define ADC_EXTERNALTRIG_T4_TRGO        UINT32_C(0x00000300)
#  define ADC_EXTERNALTRIG_T6_TRGO        UINT32_C(0x00000340)
#  define ADC_EXTERNALTRIG_T8_TRGO        UINT32_C(0x000001C0)
#  define ADC_EXTERNALTRIG_T15_TRGO       UINT32_C(0x00000380)
#endif
#ifndef ADC_EXTERNALTRIGCONVEDGE_RISING
#  define ADC_EXTERNALTRIGCONVEDGE_RISING UINT32_C(0x00000400)
#endif
#ifndef ADC_OVR_DATA_PRESERVED
#  define ADC_OVR_DATA_PRESERVED          UINT32_C(0x00000000)
#endif
#ifndef LL_ADC_DELAY_VREFINT_STAB_US
#  define LL_ADC_DELAY_VREFINT_STAB_US    5u
#endif
#ifndef LL_ADC_DELAY_TEMPSENSOR_STAB_US
#  define LL_ADC_DELAY_TEMPSENSOR_STAB_US 26u
#endif
#ifndef LL_ADC_REG_SEQ_SCAN_DISABLE
#  define LL_ADC_REG_SEQ_SCAN_DISABLE         0u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_2RANKS   1u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_3RANKS   2u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_4RANKS   3u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_5RANKS   4u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_6RANKS   5u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_7RANKS   6u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_8RANKS   7u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_9RANKS   8u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_10RANKS  9u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_11RANKS  10u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_12RANKS  11u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_13RANKS  12u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_14RANKS  13u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_15RANKS  14u
#  define LL_ADC_REG_SEQ_SCAN_ENABLE_16RANKS  15u
#endif

static uint32_t g_adc_test_deinit_calls = 0u;

static HAL_StatusTypeDef adc_test_hal_deinit(ADC_HandleTypeDef *hadc)
{
  (void)hadc;
  g_adc_test_deinit_calls++;
  return HAL_OK;
}

static inline uint32_t adc_test_is_it_eoc(const ADC_TypeDef *inst)
{
  return ((inst->IER & ADC_ISR_EOC) != 0u) ? 1u : 0u;
}

static inline uint32_t adc_test_is_it_ovr(const ADC_TypeDef *inst)
{
  return ((inst->IER & ADC_ISR_OVR) != 0u) ? 1u : 0u;
}

static inline void adc_test_set_seq_len(ADC_TypeDef *inst, uint32_t len)
{
  (void)inst;
  (void)len;
}

static os_result adc_test_dma_resolve_range(uint8_t master_id,
                                            uintptr_t cpu_addr,
                                            size_t len,
                                            uint8_t req_access,
                                            uintptr_t *out_dma_addr)
{
  (void)master_id;
  (void)len;
  (void)req_access;
  if (out_dma_addr != NULL)
    {
      *out_dma_addr = cpu_addr;
    }
  return OS_RESULT_OK;
}

static os_result adc_test_dma_alloc(uint8_t master_id,
                                    os_dma_alloc_policy policy,
                                    size_t bytes,
                                    size_t align,
                                    uint8_t **out_cpu_addr,
                                    uintptr_t *out_dma_addr)
{
  static _Alignas(32) uint8_t s_fallback[32];
  (void)master_id;
  (void)policy;
  (void)bytes;
  (void)align;
  if (out_cpu_addr != NULL)
    {
      *out_cpu_addr = s_fallback;
    }
  if (out_dma_addr != NULL)
    {
      *out_dma_addr = (uintptr_t)s_fallback;
    }
  return OS_RESULT_OK;
}

static os_result adc_test_dma_free(uint8_t *cpu_addr)
{
  (void)cpu_addr;
  return OS_RESULT_OK;
}

static os_result adc_test_dma_sync_range(uintptr_t cpu_addr,
                                         size_t len,
                                         os_dma_sync_op op)
{
  (void)cpu_addr;
  (void)len;
  (void)op;
  return OS_RESULT_OK;
}

#define HAL_ADC_DeInit                  adc_test_hal_deinit
#define LL_ADC_IsEnabledIT_EOC          adc_test_is_it_eoc
#define LL_ADC_IsEnabledIT_OVR          adc_test_is_it_ovr
#define LL_ADC_REG_SetSequencerLength   adc_test_set_seq_len
#define os_dma_resolve_range            adc_test_dma_resolve_range
#define os_dma_alloc                    adc_test_dma_alloc
#define os_dma_free                     adc_test_dma_free
#define os_dma_sync_range               adc_test_dma_sync_range

#define nxsem_set_protocol(s, p) h7_test_record_sem_protocol((s), (p))
#include <stm32h7_adc.c>
#undef nxsem_set_protocol
#undef HAL_ADC_DeInit
#undef LL_ADC_IsEnabledIT_EOC
#undef LL_ADC_IsEnabledIT_OVR
#undef LL_ADC_REG_SetSequencerLength
#undef os_dma_resolve_range
#undef os_dma_alloc
#undef os_dma_free
#undef os_dma_sync_range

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

  g_adc_test_deinit_calls = 0u;
  rc = stm32h7_adc_driver_probe(&ctrl_dev, &ctrl_cfg);
  TEST_CHECK(rc.code == OS_OK);
  /* G1-P2-6 / ADC-P2-5: probe must NOT manually call os_device_clock_disable */
  TEST_CHECK(g_h7_mock.clk_disable_calls == 0u);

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
  TEST_CHECK(!ctrl->calibrated);
  TEST_CHECK(g_adc_test_deinit_calls == 1u);
  TEST_CHECK(g_h7_mock.clk_disable_calls == clk_dis_before + 1u);
  TEST_CHECK(!nxmutex_is_locked(&ctrl->bus_lock));

  host_fault_inject_reset();
  nxmutex_destroy(&ctrl->bus_lock);
  nxsem_destroy(&ctrl->done_sem);
  return 0;
}
