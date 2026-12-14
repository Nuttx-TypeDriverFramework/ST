#include "h7_test_common.h"

#include <arch/chip/stm32h7_dma.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/dac.h>
#include <string.h>

typedef enum dac_ev_kind
{
  DAC_EV_CR_RMW       = 1,
  DAC_EV_START_SINGLE = 2,
  DAC_EV_START_DUAL   = 3,
  DAC_EV_STOP_SINGLE  = 4,
  DAC_EV_STOP_DUAL    = 5,
  DAC_EV_UDELAY       = 6,
  DAC_EV_TIM_START    = 7,
  DAC_EV_TIM_STOP     = 8,
  DAC_EV_DMA_STOP     = 9
} dac_ev_kind;

typedef struct dac_ev_entry
{
  dac_ev_kind kind;
  bool        lock_held;
  uint32_t    arg;
} dac_ev_entry;

#define DAC_MAX_EVENTS 128u

static dac_ev_entry         g_dac_events[DAC_MAX_EVENTS];
static uint32_t             g_dac_ev_count = 0u;
static volatile spinlock_t *g_dac_watched_lock = NULL;
static bool                 g_dac_lock_held = false;
static bool                 g_dac_enforce_cr_lock = false;
static uint32_t             g_dac_lock_violations = 0u;
static os_result            g_dac_tim_start_ret = { OS_OK, 0u, 0u, 0u };
static os_result            g_dac_tim_stop_ret = { OS_OK, 0u, 0u, 0u };
static bool                 g_dac_dma_drain_pending = false;
static uint32_t             g_dac_dma_drain_clear_after = 0u;
static uint32_t             g_dac_dma_stop_calls = 0u;
static bool                 g_dac_dma_faulted = false;
static bool                 g_dac_dma_event_stale = false;
static HAL_StatusTypeDef    g_dac_cfg_none_ret = HAL_OK;
static uint32_t             g_dac_cfg_none_calls = 0u;
static uint32_t             g_dac_notify_calls = 0u;
static uint32_t             g_dac_last_notify_ev = 0u;
static int                  g_dac_dummy_owner;

static void dac_log_reset(volatile spinlock_t *watched)
{
  g_dac_ev_count        = 0u;
  g_dac_watched_lock    = watched;
  g_dac_lock_held       = false;
  g_dac_enforce_cr_lock = false;
  g_dac_lock_violations = 0u;
  g_dac_tim_start_ret         = OS_RESULT_OK;
  g_dac_tim_stop_ret          = OS_RESULT_OK;
  g_dac_dma_drain_clear_after = 0u;
  g_dac_dma_stop_calls        = 0u;
  g_dac_cfg_none_ret          = HAL_OK;
  g_dac_cfg_none_calls        = 0u;
  g_dac_notify_calls          = 0u;
  g_dac_last_notify_ev  = 0u;
}

static void dac_log_push(dac_ev_kind kind, uint32_t arg)
{
  if (g_dac_ev_count < DAC_MAX_EVENTS)
    {
      g_dac_events[g_dac_ev_count].kind      = kind;
      g_dac_events[g_dac_ev_count].lock_held = g_dac_lock_held;
      g_dac_events[g_dac_ev_count].arg       = arg;
      g_dac_ev_count++;
    }
}

static irqstate_t dac_test_spin_lock(volatile spinlock_t *lock)
{
  irqstate_t f = spin_lock_irqsave(lock);
  if (lock == g_dac_watched_lock)
    {
      g_dac_lock_held = true;
    }
  return f;
}

static void dac_test_spin_unlock(volatile spinlock_t *lock, irqstate_t flags)
{
  if (lock == g_dac_watched_lock)
    {
      g_dac_lock_held = false;
    }
  spin_unlock_irqrestore(lock, flags);
}

static os_result dac_mock_dma_circ_u16(const os_dma_token *t, uintptr_t p, uintptr_t m, uint32_t n, stm32h7_dma_listener *l)
{
  (void)t; (void)p; (void)m; (void)n; (void)l;
  return OS_RESULT_OK;
}

static os_result dac_mock_dma_circ_u32(const os_dma_token *t, uintptr_t p, uintptr_t m, uint32_t n, stm32h7_dma_listener *l)
{
  (void)t; (void)p; (void)m; (void)n; (void)l;
  return OS_RESULT_OK;
}

static os_result dac_mock_dma_one_u16(const os_dma_token *t, bool m2p, bool inc, uintptr_t p, uintptr_t m, uint32_t n, stm32h7_dma_listener *l)
{
  (void)t; (void)m2p; (void)inc; (void)p; (void)m; (void)n; (void)l;
  return OS_RESULT_OK;
}

static os_result dac_mock_dma_one_u32(const os_dma_token *t, bool m2p, bool inc, uintptr_t p, uintptr_t m, uint32_t n, stm32h7_dma_listener *l)
{
  (void)t; (void)m2p; (void)inc; (void)p; (void)m; (void)n; (void)l;
  return OS_RESULT_OK;
}

static uint32_t dac_mock_dma_stop_sync(const os_dma_token *t, uint32_t n)
{
  (void)t;
  if (g_dac_lock_held)
    {
      g_dac_lock_violations++;
    }
  g_dac_dma_stop_calls++;
  if (g_dac_dma_drain_clear_after > 0u &&
      g_dac_dma_stop_calls >= g_dac_dma_drain_clear_after)
    {
      g_dac_dma_drain_pending = false;
    }
  dac_log_push(DAC_EV_DMA_STOP, n);
  return n;
}

static bool dac_mock_dma_is_drain_pending(const os_dma_token *t)
{
  return (t != NULL) && g_dac_dma_drain_pending;
}

static bool dac_mock_dma_is_faulted(const os_dma_token *t)
{
  return (t != NULL) && g_dac_dma_faulted;
}

static bool dac_mock_dma_is_event_stale(const os_dma_token *t)
{
  return (t != NULL) && g_dac_dma_event_stale;
}

static os_status_code dac_mock_dma_pair_status(const os_dma_token *rx,
                                               const os_dma_token *tx)
{
  if (dac_mock_dma_is_drain_pending(rx) || dac_mock_dma_is_drain_pending(tx))
    {
      return OS_BUSY;
    }
  if (dac_mock_dma_is_faulted(rx) || dac_mock_dma_is_faulted(tx))
    {
      return OS_IO_ERROR;
    }
  return OS_OK;
}

static void dac_mock_notify_stream_event(os_dac_dev *dev, uint32_t events)
{
  (void)dev;
  g_dac_notify_calls++;
  g_dac_last_notify_ev = events;
}

#ifndef CONFIG_STM32H7_TIM
#  define CONFIG_STM32H7_TIM 1
#endif
#define spin_lock_irqsave(l)            dac_test_spin_lock(l)
#define spin_unlock_irqrestore(l, f)    dac_test_spin_unlock((l), (f))
#define stm32h7_dma_start_circular_tx_u16 dac_mock_dma_circ_u16
#define stm32h7_dma_start_circular_tx_u32 dac_mock_dma_circ_u32
#define stm32h7_dma_start_oneshot_u16     dac_mock_dma_one_u16
#define stm32h7_dma_start_oneshot_u32     dac_mock_dma_one_u32
#define stm32h7_dma_stop_sync             dac_mock_dma_stop_sync
#define stm32h7_dma_is_drain_pending      dac_mock_dma_is_drain_pending
#define stm32h7_dma_is_faulted            dac_mock_dma_is_faulted
#define stm32h7_dma_is_event_stale        dac_mock_dma_is_event_stale
#define stm32h7_dma_pair_status           dac_mock_dma_pair_status
#define os_dac_backend_notify_stream_event dac_mock_notify_stream_event
#include <stm32h7_dac.c>
#undef os_dac_backend_notify_stream_event
#undef stm32h7_dma_pair_status
#undef stm32h7_dma_is_event_stale
#undef stm32h7_dma_is_faulted
#undef stm32h7_dma_is_drain_pending
#undef spin_lock_irqsave
#undef spin_unlock_irqrestore
#undef stm32h7_dma_start_circular_tx_u16
#undef stm32h7_dma_start_circular_tx_u32
#undef stm32h7_dma_start_oneshot_u16
#undef stm32h7_dma_start_oneshot_u32
#undef stm32h7_dma_stop_sync

static void dac_cb_cr_rmw(const char *op)
{
  (void)op;
  if (g_dac_enforce_cr_lock && !g_dac_lock_held)
    {
      g_dac_lock_violations++;
    }
  dac_log_push(DAC_EV_CR_RMW, 0u);
}

static void dac_cb_start(bool dual)
{
  if (g_dac_enforce_cr_lock && !g_dac_lock_held)
    {
      g_dac_lock_violations++;
    }
  dac_log_push(dual ? DAC_EV_START_DUAL : DAC_EV_START_SINGLE, dual ? 1u : 0u);
}

static void dac_cb_stop(bool dual)
{
  dac_log_push(dual ? DAC_EV_STOP_DUAL : DAC_EV_STOP_SINGLE, dual ? 1u : 0u);
}

static void dac_cb_udelay(uint32_t us)
{
  if (g_dac_lock_held)
    {
      g_dac_lock_violations++;
    }
  dac_log_push(DAC_EV_UDELAY, us);
}

static os_result dac_cb_tim_start(void)
{
  if (g_dac_lock_held)
    {
      g_dac_lock_violations++;
    }
  dac_log_push(DAC_EV_TIM_START, 0u);
  return g_dac_tim_start_ret;
}

static os_result dac_cb_tim_stop(void)
{
  if (g_dac_lock_held)
    {
      g_dac_lock_violations++;
    }
  dac_log_push(DAC_EV_TIM_STOP, 0u);
  return g_dac_tim_stop_ret;
}

static HAL_StatusTypeDef dac_cb_config_channel(const DAC_ChannelConfTypeDef *cfg,
                                               uint32_t ch)
{
  (void)ch;
  if (cfg != NULL && cfg->DAC_Trigger == DAC_TRIGGER_NONE)
    {
      g_dac_cfg_none_calls++;
      return g_dac_cfg_none_ret;
    }
  return HAL_OK;
}

static int find_first_event(dac_ev_kind kind)
{
  uint32_t i;
  for (i = 0u; i < g_dac_ev_count; i++)
    {
      if (g_dac_events[i].kind == kind)
        {
          return (int)i;
        }
    }
  return -1;
}

int test_s4_bug6_s4_bug9_dac_cr_spinlock_and_twakeup_order(void)
{
  static stm32h7_dac_hw st;
  static struct stm32h7_dac_driver_config hw_cfg;
  static stm32h7_dac_hw_channel chs[2];
  static os_dac_family_config_t fam_cfg;
  static os_device_desc dev;
  int idx_start;
  int idx_udelay;
  int idx_tim;
  os_result rc;

  h7_mock_env_reset();
  memset(&st, 0, sizeof(st));
  memset(&hw_cfg, 0, sizeof(hw_cfg));
  memset(chs, 0, sizeof(chs));
  memset(&fam_cfg, 0, sizeof(fam_cfg));
  memset(&dev, 0, sizeof(dev));

  chs[0].hal_channel = DAC_CHANNEL_1;
  chs[0].output_mode = (uint8_t)OS_DAC_OUTPUT_BUFFERED;
  chs[1].hal_channel = DAC_CHANNEL_2;
  chs[1].output_mode = (uint8_t)OS_DAC_OUTPUT_BUFFERED;

  hw_cfg.instance      = DAC1;
  hw_cfg.channels      = chs;
  hw_cfg.channel_count = 2u;
  hw_cfg.tim_trigger   = DAC_TRIGGER_T6_TRGO;
  hw_cfg.has_dma       = true;

  fam_cfg.stream_sample_hz = 100000u; /* 10 us period -> short guard udelay */

  spin_lock_init(&st.lock);
  __atomic_store_n(&st.backend.owner,
                   (os_dac_dev *)&g_dac_dummy_owner,
                   __ATOMIC_RELEASE);
  st.dev          = &dev;
  st.cfg          = &hw_cfg;
  st.fam_cfg      = &fam_cfg;
  st.tim          = (stm32h7_tim_host *)(uintptr_t)0x1u;
  st.hdac.Instance = DAC1;
  st.state         = DAC_STATE_IDLE;
  st.dma_reserved  = true;
  g_dac_dma_drain_pending = false;
  g_dac_dma_faulted       = false;
  g_dac_dma_event_stale   = false;

  g_h7_mock.dac_on_cr_rmw    = dac_cb_cr_rmw;
  g_h7_mock.dac_on_start     = dac_cb_start;
  g_h7_mock.dac_on_stop      = dac_cb_stop;
  g_h7_mock.on_udelay        = dac_cb_udelay;
  g_h7_mock.dac_on_tim_start      = dac_cb_tim_start;
  g_h7_mock.dac_on_tim_stop       = dac_cb_tim_stop;
  g_h7_mock.dac_on_config_channel = dac_cb_config_channel;

  /* 1. Single-channel dac_stream_start():
   *    - DAC->CR RMW & HAL_DAC_Start MUST hold st->lock
   *    - up_udelay(STM32H7_DAC_TWAKEUP_US) MUST run unlocked strictly AFTER
   *      HAL_DAC_Start and strictly BEFORE stm32h7_tim_trgo_start!
   */
  dac_log_reset(&st.lock);
  g_dac_enforce_cr_lock = true;

  rc = dac_stream_start(&st.backend, 0u, false, UINT32_C(0x24000000),
                        64u, OS_DAC_STREAM_ONESHOT);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_dac_lock_violations == 0u);
  TEST_CHECK(!g_dac_lock_held);

  idx_start  = find_first_event(DAC_EV_START_SINGLE);
  idx_udelay = find_first_event(DAC_EV_UDELAY);
  idx_tim    = find_first_event(DAC_EV_TIM_START);
  TEST_CHECK(idx_start >= 0 && idx_udelay > idx_start && idx_tim > idx_udelay);
  TEST_CHECK(g_dac_events[idx_start].lock_held);
  TEST_CHECK(!g_dac_events[idx_udelay].lock_held);
  TEST_CHECK(g_dac_events[idx_udelay].arg == STM32H7_DAC_TWAKEUP_US);
  TEST_CHECK(!g_dac_events[idx_tim].lock_held);

  /* 2. on_dac_underrun_irq(): MUST hold st->lock across DAC->CR RMWs */
  dac_log_reset(&st.lock);
  g_dac_enforce_cr_lock = true;
  DAC1->CR = DAC_IT_DMAUDR1 | DAC_CR_DMAEN1 | DAC_IT_DMAUDR2 | DAC_CR_DMAEN2;
  DAC1->SR = DAC_FLAG_DMAUDR1 | DAC_FLAG_DMAUDR2;

  on_dac_underrun_irq(&st.irq_listener);
  TEST_CHECK(g_dac_lock_violations == 0u);
  TEST_CHECK(!g_dac_lock_held);
  TEST_CHECK((DAC1->CR & (DAC_IT_DMAUDR1 | DAC_CR_DMAEN1 |
                          DAC_IT_DMAUDR2 | DAC_CR_DMAEN2)) == 0u);
  TEST_CHECK(find_first_event(DAC_EV_CR_RMW) >= 0);

  /* 2b. After underrun disarms DMA (!st.dma_active), both pure HT and
   *     terminal TC | ERROR | HT events MUST be suppressed without CR RMW.
   */
  TEST_CHECK(!st.dma_active);
  dac_log_reset(&st.lock);
  g_dac_enforce_cr_lock = true;
  DAC1->CR = DAC_IT_DMAUDR1 | DAC_CR_DMAEN1;
  on_dac_dma_event(&st.dma_listener, STM32H7_DMA_EV_HT);
  TEST_CHECK(g_dac_notify_calls == 0u);
  TEST_CHECK(find_first_event(DAC_EV_CR_RMW) < 0);
  on_dac_dma_event(&st.dma_listener,
                   STM32H7_DMA_EV_HT | STM32H7_DMA_EV_TC | STM32H7_DMA_EV_ERROR);
  TEST_CHECK(g_dac_notify_calls == 0u);
  TEST_CHECK(!st.oneshot_tc_seen);
  TEST_CHECK((DAC1->CR & (DAC_IT_DMAUDR1 | DAC_CR_DMAEN1)) ==
             (DAC_IT_DMAUDR1 | DAC_CR_DMAEN1));

  /* 3. on_dac_dma_event() (One-Shot TC + Error): re-arm dma_active under st.lock;
   *    MUST hold st->lock across CR RMWs and clear dma_active on terminal event.
   */
  dac_log_reset(&st.lock);
  g_dac_enforce_cr_lock = true;
  DAC1->CR = DAC_IT_DMAUDR1 | DAC_CR_DMAEN1;
  {
    irqstate_t flags = spin_lock_irqsave(&st.lock);
    __atomic_store_n(&st.dma_active, true, __ATOMIC_RELEASE);
    spin_unlock_irqrestore(&st.lock, flags);
  }

  on_dac_dma_event(&st.dma_listener, STM32H7_DMA_EV_TC | STM32H7_DMA_EV_ERROR);
  TEST_CHECK(g_dac_lock_violations == 0u);
  TEST_CHECK(!g_dac_lock_held);
  TEST_CHECK(st.oneshot_tc_seen);
  TEST_CHECK(!st.dma_active);
  TEST_CHECK(g_dac_notify_calls == 1u);
  TEST_CHECK((DAC1->CR & (DAC_IT_DMAUDR1 | DAC_CR_DMAEN1)) == 0u);

  /* 4. dac_stream_stop(): CR RMWs hold st->lock; up_udelay & dma_stop_sync NEVER hold st->lock */
  dac_log_reset(&st.lock);
  g_dac_enforce_cr_lock = true;
  /* Note: final HAL_DAC_Start restores non-streaming mode after IRQ/DMA are fully stopped */
  g_h7_mock.dac_on_start = NULL;

  rc = dac_stream_stop(&st.backend, OS_DEADLINE_MS(50));
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(st.state == DAC_STATE_IDLE);
  TEST_CHECK(g_dac_lock_violations == 0u);
  TEST_CHECK(!g_dac_lock_held);
  TEST_CHECK(find_first_event(DAC_EV_CR_RMW) >= 0);
  TEST_CHECK(find_first_event(DAC_EV_DMA_STOP) >= 0);
  TEST_CHECK(!g_dac_events[find_first_event(DAC_EV_DMA_STOP)].lock_held);
  /* DAC-P2-1: restore-immediate path settles tWAKEUP unlocked */
  {
    bool saw_wakeup = false;
    uint32_t i;
    for (i = 0u; i < g_dac_ev_count; i++)
      {
        if (g_dac_events[i].kind == DAC_EV_UDELAY &&
            g_dac_events[i].arg == STM32H7_DAC_TWAKEUP_US &&
            !g_dac_events[i].lock_held)
          {
            saw_wakeup = true;
          }
      }
    TEST_CHECK(saw_wakeup);
  }

  /* 5. Dual-channel dac_stream_start(): verifies HAL_DACEx_DualStart -> up_udelay(15) -> TRGO */
  g_h7_mock.dac_on_start = dac_cb_start;
  dac_log_reset(&st.lock);
  g_dac_enforce_cr_lock = true;

  rc = dac_stream_start(&st.backend, 0u, true, UINT32_C(0x24000000),
                        64u, OS_DAC_STREAM_CIRCULAR);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_dac_lock_violations == 0u);

  idx_start  = find_first_event(DAC_EV_START_DUAL);
  idx_udelay = find_first_event(DAC_EV_UDELAY);
  idx_tim    = find_first_event(DAC_EV_TIM_START);
  TEST_CHECK(idx_start >= 0 && idx_udelay > idx_start && idx_tim > idx_udelay);
  TEST_CHECK(g_dac_events[idx_start].lock_held);
  TEST_CHECK(!g_dac_events[idx_udelay].lock_held);
  TEST_CHECK(g_dac_events[idx_udelay].arg == STM32H7_DAC_TWAKEUP_US);
  TEST_CHECK(!g_dac_events[idx_tim].lock_held);

  /* 6. DAC-P2-1: dac_close() while streaming does NOT re-start channels (no glitch) */
  dac_log_reset(&st.lock);
  g_dac_enforce_cr_lock = false;
  g_h7_mock.dac_on_start = dac_cb_start;
  rc = dac_close(&st.backend, OS_DEADLINE_MS(50));
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(st.state == DAC_STATE_CLOSED);
  TEST_CHECK(g_dac_lock_violations == 0u);
  TEST_CHECK(find_first_event(DAC_EV_START_SINGLE) < 0);
  TEST_CHECK(find_first_event(DAC_EV_START_DUAL) < 0);

  /* 7. Fail-closed DMA stop & close retry state machine:
   *    - Transient OS_BUSY keeps DAC_STATE_STREAMING / DAC_STATE_IDLE without
   *      latching hw_faulted so retry finishes cleanly.
   *    - Terminal OS_IO_ERROR latches hw_faulted, keeps state non-CLOSED, and
   *      gates write/open/start/retry-close fail-closed with OS_IO_ERROR.
   */
  st.state        = DAC_STATE_IDLE;
  st.dma_reserved = true;
  st.hw_faulted   = false;
  g_h7_mock.dac_on_start = NULL;
  rc = dac_stream_start(&st.backend, 0u, false, UINT32_C(0x24000000),
                        64u, OS_DAC_STREAM_ONESHOT);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(st.state == DAC_STATE_STREAMING);
  TEST_CHECK(dac_write_raw(&st.backend, 0u, 100u).code == OS_BUSY);

  g_dac_dma_drain_pending = true;
  rc = dac_stream_stop(&st.backend, OS_DEADLINE_MS(50));
  TEST_CHECK(rc.code == OS_BUSY);
  TEST_CHECK(st.state == DAC_STATE_STREAMING);
  TEST_CHECK(!st.hw_faulted);

  /* Close while still streaming with draining DMA returns OS_BUSY early */
  rc = dac_close(&st.backend, OS_DEADLINE_MS(50));
  TEST_CHECK(rc.code == OS_BUSY);
  TEST_CHECK(st.state == DAC_STATE_STREAMING);
  TEST_CHECK(!st.hw_faulted);

  /* Retry stop once drain clears -> reaches DAC_STATE_IDLE */
  g_dac_dma_drain_pending = false;
  rc = dac_stream_stop(&st.backend, OS_DEADLINE_MS(50));
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(st.state == DAC_STATE_IDLE);
  TEST_CHECK(!st.hw_faulted);

  /* Transient OS_BUSY in dac_close() while IDLE keeps IDLE without hw_faulted */
  g_dac_dma_drain_pending = true;
  rc = dac_close(&st.backend, OS_DEADLINE_MS(50));
  TEST_CHECK(rc.code == OS_BUSY);
  TEST_CHECK(st.state == DAC_STATE_IDLE);
  TEST_CHECK(!st.hw_faulted);
  TEST_CHECK(st.dma_reserved);

  /* Retry dac_close() once drain clears -> reaches DAC_STATE_CLOSED */
  g_dac_dma_drain_pending = false;
  rc = dac_close(&st.backend, OS_DEADLINE_MS(50));
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(st.state == DAC_STATE_CLOSED);
  TEST_CHECK(!st.dma_reserved);

  /* Terminal OS_IO_ERROR latches hw_faulted and fails closed on retries */
  st.state         = DAC_STATE_IDLE;
  st.dma_reserved  = true;
  g_dac_dma_faulted = true;
  rc = dac_close(&st.backend, OS_DEADLINE_MS(50));
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(st.state == DAC_STATE_IDLE);
  TEST_CHECK(st.hw_faulted);
  TEST_CHECK(dac_write_raw(&st.backend, 0u, 100u).code == OS_IO_ERROR);
  TEST_CHECK(dac_open(&st.backend, NULL).code == OS_IO_ERROR);
  TEST_CHECK(dac_close(&st.backend, OS_DEADLINE_MS(50)).code == OS_IO_ERROR);
  TEST_CHECK(st.state == DAC_STATE_IDLE);

  g_dac_dma_drain_pending = false;
  g_dac_dma_faulted       = false;
  g_dac_dma_event_stale   = false;

  /* 8. M5: dac_stream_start() err_stop_dma bounded drain retry & fail-closed,
   *    plus trigger_dirty lazy restore / fail-closed in dac_require_idle().
   */
  st.state              = DAC_STATE_IDLE;
  st.dma_reserved       = true;
  st.hw_faulted         = false;
  st.trigger_dirty      = false;
  st.trigger_dirty_dual = false;

  /* 8a. Bounded drain retry succeeds before deadline -> no hw_faulted, restores trigger */
  dac_log_reset(&st.lock);
  g_dac_tim_start_ret         = (os_result){ OS_TIMEOUT, OS_DOMAIN_DAC, 0u, 0u };
  g_dac_dma_drain_pending     = true;
  g_dac_dma_drain_clear_after = 3u;
  rc = dac_stream_start(&st.backend, 0u, true, UINT32_C(0x24000000),
                        64u, OS_DAC_STREAM_ONESHOT);
  TEST_CHECK(rc.code == OS_TIMEOUT);
  TEST_CHECK(g_dac_dma_stop_calls == 3u);
  TEST_CHECK(!st.hw_faulted);
  TEST_CHECK(!st.trigger_dirty);
  TEST_CHECK(st.state == DAC_STATE_IDLE);
  TEST_CHECK(dac_write_raw(&st.backend, 0u, 123u).code == OS_OK);

  /* 8b. Unquiesced DMA stuck past bounded deadline -> latches hw_faulted & returns OS_IO_ERROR */
  dac_log_reset(&st.lock);
  g_dac_tim_start_ret     = (os_result){ OS_TIMEOUT, OS_DOMAIN_DAC, 0u, 0u };
  g_dac_dma_drain_pending = true;
  rc = dac_stream_start(&st.backend, 0u, false, UINT32_C(0x24000000),
                        64u, OS_DAC_STREAM_ONESHOT);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(g_dac_dma_stop_calls >= 2u);
  TEST_CHECK(st.hw_faulted);
  TEST_CHECK(dac_write_raw(&st.backend, 0u, 123u).code == OS_IO_ERROR);
  g_dac_dma_drain_pending = false;

  /* 8c. Rollback dac_reconfig_trigger failure latches trigger_dirty -> write_raw fails closed
   *     until lazy restore succeeds!
   */
  st.hw_faulted = false;
  st.state      = DAC_STATE_IDLE;
  dac_log_reset(&st.lock);
  g_dac_tim_start_ret = (os_result){ OS_TIMEOUT, OS_DOMAIN_DAC, 0u, 0u };
  g_dac_cfg_none_ret  = HAL_TIMEOUT;
  rc = dac_stream_start(&st.backend, 0u, true, UINT32_C(0x24000000),
                        64u, OS_DAC_STREAM_CIRCULAR);
  TEST_CHECK(rc.code == OS_TIMEOUT);
  TEST_CHECK(!st.hw_faulted);
  TEST_CHECK(st.trigger_dirty);
  TEST_CHECK(st.trigger_dirty_dual);
  TEST_CHECK(st.state == DAC_STATE_IDLE);

  /* While restore still fails, write_raw and write_dual_raw both fail closed */
  TEST_CHECK(dac_write_raw(&st.backend, 0u, 55u).code == OS_TIMEOUT);
  TEST_CHECK(st.trigger_dirty);
  TEST_CHECK(dac_write_dual_raw(&st.backend, 55u, 66u).code == OS_TIMEOUT);
  TEST_CHECK(st.trigger_dirty);

  /* Once HAL recovers, dac_require_idle() lazily restores BOTH channels & clears trigger_dirty */
  g_dac_cfg_none_ret   = HAL_OK;
  g_dac_cfg_none_calls = 0u;
  TEST_CHECK(dac_write_raw(&st.backend, 0u, 77u).code == OS_OK);
  TEST_CHECK(!st.trigger_dirty);
  TEST_CHECK(g_dac_cfg_none_calls == 2u);

  /* 9. M7: dac_stream_stop() keeps DAC_STATE_STREAMING on tim_trgo_stop or
   *    dac_reconfig_trigger failure so caller retries re-execute idempotently.
   */
  dac_log_reset(&st.lock);
  rc = dac_stream_start(&st.backend, 0u, true, UINT32_C(0x24000000),
                        64u, OS_DAC_STREAM_CIRCULAR);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(st.state == DAC_STATE_STREAMING && st.stream_dual && st.active_count == 64u);

  g_dac_tim_stop_ret = (os_result){ OS_TIMEOUT, OS_DOMAIN_DAC, 0u, 0u };
  rc = dac_stream_stop(&st.backend, OS_DEADLINE_MS(50));
  TEST_CHECK(rc.code == OS_TIMEOUT);
  TEST_CHECK(st.state == DAC_STATE_STREAMING);
  TEST_CHECK(st.stream_dual && st.active_count == 64u);

  /* Fix tim_trgo_stop, fail dac_reconfig_trigger -> STILL stays DAC_STATE_STREAMING */
  g_dac_tim_stop_ret = OS_RESULT_OK;
  g_dac_cfg_none_ret = HAL_TIMEOUT;
  rc = dac_stream_stop(&st.backend, OS_DEADLINE_MS(50));
  TEST_CHECK(rc.code == OS_TIMEOUT);
  TEST_CHECK(st.state == DAC_STATE_STREAMING);
  TEST_CHECK(st.stream_dual && st.active_count == 64u);

  /* Fix dac_reconfig_trigger -> retry completes cleanly to DAC_STATE_IDLE */
  g_dac_cfg_none_ret   = HAL_OK;
  g_dac_cfg_none_calls = 0u;
  rc = dac_stream_stop(&st.backend, OS_DEADLINE_MS(50));
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(st.state == DAC_STATE_IDLE);
  TEST_CHECK(!st.stream_dual && st.active_count == 0u);
  TEST_CHECK(g_dac_cfg_none_calls == 2u);
  TEST_CHECK(dac_write_raw(&st.backend, 0u, 88u).code == OS_OK);

  return 0;
}
