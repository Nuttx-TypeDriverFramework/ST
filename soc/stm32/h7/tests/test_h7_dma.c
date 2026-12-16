#include "h7_test_common.h"

#include <string.h>

/* Local CMSIS stream/channel table definitions (avoids editing shared mock_hal/stm32h7_cmsis.h). */
#ifndef DMA1_Stream0
#  define DMA1_Stream0  (&g_mock_dma1.streams[0])
#  define DMA1_Stream1  (&g_mock_dma1.streams[1])
#  define DMA1_Stream2  (&g_mock_dma1.streams[2])
#  define DMA1_Stream3  (&g_mock_dma1.streams[3])
#  define DMA1_Stream4  (&g_mock_dma1.streams[4])
#  define DMA1_Stream5  (&g_mock_dma1.streams[5])
#  define DMA1_Stream6  (&g_mock_dma1.streams[6])
#  define DMA1_Stream7  (&g_mock_dma1.streams[7])
#  define DMA2_Stream0  (&g_mock_dma2.streams[0])
#  define DMA2_Stream1  (&g_mock_dma2.streams[1])
#  define DMA2_Stream2  (&g_mock_dma2.streams[2])
#  define DMA2_Stream3  (&g_mock_dma2.streams[3])
#  define DMA2_Stream4  (&g_mock_dma2.streams[4])
#  define DMA2_Stream5  (&g_mock_dma2.streams[5])
#  define DMA2_Stream6  (&g_mock_dma2.streams[6])
#  define DMA2_Stream7  (&g_mock_dma2.streams[7])
#  define BDMA_Channel0 (&g_mock_bdma.channels[0])
#  define BDMA_Channel1 (&g_mock_bdma.channels[1])
#  define BDMA_Channel2 (&g_mock_bdma.channels[2])
#  define BDMA_Channel3 (&g_mock_bdma.channels[3])
#  define BDMA_Channel4 (&g_mock_bdma.channels[4])
#  define BDMA_Channel5 (&g_mock_bdma.channels[5])
#  define BDMA_Channel6 (&g_mock_bdma.channels[6])
#  define BDMA_Channel7 (&g_mock_bdma.channels[7])
#endif

#ifndef DMA1_Stream0_IRQn
#  define DMA1_Stream0_IRQn  ((IRQn_Type)11)
#  define DMA1_Stream1_IRQn  ((IRQn_Type)12)
#  define DMA1_Stream2_IRQn  ((IRQn_Type)13)
#  define DMA1_Stream3_IRQn  ((IRQn_Type)14)
#  define DMA1_Stream4_IRQn  ((IRQn_Type)15)
#  define DMA1_Stream5_IRQn  ((IRQn_Type)16)
#  define DMA1_Stream6_IRQn  ((IRQn_Type)17)
#  define DMA1_Stream7_IRQn  ((IRQn_Type)47)
#  define DMA2_Stream0_IRQn  ((IRQn_Type)56)
#  define DMA2_Stream1_IRQn  ((IRQn_Type)57)
#  define DMA2_Stream2_IRQn  ((IRQn_Type)58)
#  define DMA2_Stream3_IRQn  ((IRQn_Type)59)
#  define DMA2_Stream4_IRQn  ((IRQn_Type)60)
#  define DMA2_Stream5_IRQn  ((IRQn_Type)68)
#  define DMA2_Stream6_IRQn  ((IRQn_Type)69)
#  define DMA2_Stream7_IRQn  ((IRQn_Type)70)
#  define BDMA_Channel0_IRQn ((IRQn_Type)129)
#  define BDMA_Channel1_IRQn ((IRQn_Type)130)
#  define BDMA_Channel2_IRQn ((IRQn_Type)131)
#  define BDMA_Channel3_IRQn ((IRQn_Type)132)
#  define BDMA_Channel4_IRQn ((IRQn_Type)133)
#  define BDMA_Channel5_IRQn ((IRQn_Type)134)
#  define BDMA_Channel6_IRQn ((IRQn_Type)135)
#  define BDMA_Channel7_IRQn ((IRQn_Type)136)
#endif

static uint32_t test_dma_core_clock_hz(void)
{
  return UINT32_C(480000000);
}

static bool g_test_dma_stuck_en = false;
static uint32_t g_test_dma_clk_off_count = 0u;

static bool test_dma_bus_clk_cb(uint8_t bus_group,
                                uint32_t periph_mask,
                                bool enable,
                                bool pulse_reset)
{
  (void)bus_group;
  (void)periph_mask;
  if (!pulse_reset && !enable)
    {
      g_test_dma_clk_off_count++;
    }
  return true;
}

#include <stm32h7xx_ll_dma.h>

static inline void test_ll_dma_disable_stream(DMA_TypeDef *dma, uint32_t s)
{
  if (!g_test_dma_stuck_en)
    {
      LL_DMA_DisableStream(dma, s);
    }
}

#define LL_DMA_DisableStream          test_ll_dma_disable_stream
#define stm32h7_variant_core_clock_hz test_dma_core_clock_hz
#include <stm32h7_dma_provider.c>
#undef stm32h7_variant_core_clock_hz
#undef LL_DMA_DisableStream

typedef struct dma_race_ctx
{
  const os_dma_token *tok;
  volatile bool      *stop_flag;
  volatile uint32_t  *bad_reads;
} dma_race_ctx;

static void dma_ndtr_reader_thread(void *arg)
{
  dma_race_ctx *ctx = (dma_race_ctx *)arg;

  while (!__atomic_load_n(ctx->stop_flag, __ATOMIC_ACQUIRE))
    {
      uint32_t n = stm32h7_dma_get_ndtr(ctx->tok);
      if (n != 0u && n != 123u)
        {
          __atomic_fetch_add(ctx->bad_reads, 1u, __ATOMIC_SEQ_CST);
        }
    }
}

typedef struct dma_irq_test_listener
{
  stm32h7_dma_listener base;
  uint32_t             call_count;
  uint32_t             last_events;
} dma_irq_test_listener;

static void dma_irq_test_on_event(stm32h7_dma_listener *self, uint32_t events)
{
  dma_irq_test_listener *rec =
      OS_CONTAINER_OF(self, dma_irq_test_listener, base);
  rec->call_count++;
  rec->last_events = events;
}

static int test_dma_7state_fsm_and_fault_quarantine(void)
{
  stm32h7_dma_route_hw_config hw0;
  stm32h7_dma_route_hw_config hw1;
  os_dma_token tok0;
  os_dma_token tok1;
  os_dma_token dup_tok;
  stm32h7_dma_channel *ch0;
  os_result rc;

  h7_mock_env_reset();
  memset(&g_dma_state, 0, sizeof(g_dma_state));
  spin_lock_init(&g_dma_state.lock);
  g_test_dma_stuck_en = false;
  g_test_dma_clk_off_count = 0u;
  g_h7_mock.on_bus_clk_ctrl = test_dma_bus_clk_cb;

  memset(&hw0, 0, sizeof(hw0));
  hw0.controller_base = (uintptr_t)DMA1_BASE;
  hw0.stream_number   = 0u;
  hw0.stream_base     = (uintptr_t)DMA1_Stream0;
  hw0.master_id       = STM32H7_DMA1_MASTER_ID;
  hw0.request         = 1u;
  hw0.irqn            = DMA1_Stream0_IRQn;
  hw0.irq_priority    = 10u;

  hw1 = hw0;
  hw1.irqn          = DMA1_Stream1_IRQn;
  hw1.stream_number = 1u;
  hw1.stream_base   = (uintptr_t)DMA1_Stream1;

  /* Negative validation: mismatched IRQn, bad priority, out-of-range request */
  {
    stm32h7_dma_route_hw_config bad = hw0;
    os_dma_token bad_tok;

    bad.irqn = MDMA_IRQn;
    TEST_CHECK(dma_reserve(&bad, &bad_tok).code == OS_CONFIG_CONFLICT);
    bad = hw0;
    bad.priority = UINT32_C(0xDEADBEEF);
    TEST_CHECK(dma_reserve(&bad, &bad_tok).code == OS_INVALID_ARGUMENT);
    bad = hw0;
    bad.request = UINT32_C(0x7FFF);
    TEST_CHECK(dma_reserve(&bad, &bad_tok).code == OS_INVALID_ARGUMENT);
  }

  /* Host fast-path: synthetic/zeroed token is never stale on host */
  {
    os_dma_token zero_tok;
    memset(&zero_tok, 0, sizeof(zero_tok));
    TEST_CHECK(!stm32h7_dma_is_event_stale(&zero_tok));
  }

  rc = dma_reserve(&hw0, &tok0);
  TEST_CHECK(rc.code == OS_OK);
  ch0 = resolve_token_channel(&tok0);
  TEST_CHECK(ch0 != NULL);
  TEST_CHECK(ch0->state == DMA_CH_READY);
  TEST_CHECK(!stm32h7_dma_is_drain_pending(&tok0));
  TEST_CHECK(!stm32h7_dma_is_faulted(&tok0));
  TEST_CHECK(stm32h7_dma_pair_status(&tok0, NULL) == OS_OK);

  /* H-6: ISR context fail-closed guard on dma_reserve() and dma_release() */
  {
    os_dma_token isr_tok;
    g_host_in_isr = true;
    rc = dma_reserve(&hw1, &isr_tok);
    g_host_in_isr = false;
    TEST_CHECK(rc.code == OS_INVALID_CONTEXT);
    TEST_CHECK(isr_tok.provider == NULL && isr_tok.slot == 0u);

    g_host_in_isr = true;
    rc = dma_release(&tok0);
    g_host_in_isr = false;
    TEST_CHECK(rc.code == OS_INVALID_CONTEXT);
    TEST_CHECK(ch0->state == DMA_CH_READY);
  }

  /* Gate B: DMA_CH_DRAIN_PENDING reports drain-pending / OS_BUSY, keeps NDTR
   * readable, and blocks new starts while hardware EN==1 is still draining.
   */
  LL_DMA_EnableStream(&g_mock_dma1, 0u);
  g_mock_dma1.streams[0].NDTR = 77u;
  ch0->state = DMA_CH_DRAIN_PENDING;
  TEST_CHECK(stm32h7_dma_is_drain_pending(&tok0));
  TEST_CHECK(!stm32h7_dma_is_faulted(&tok0));
  TEST_CHECK(stm32h7_dma_pair_status(&tok0, NULL) == OS_BUSY);
  TEST_CHECK(stm32h7_dma_get_ndtr(&tok0) == 77u);
  rc = stm32h7_dma_start_oneshot(&tok0, false, true,
                                 UINT32_C(0x40000000), UINT32_C(0x24000000),
                                 64u, NULL);
  TEST_CHECK(rc.code == OS_BUSY);
  TEST_CHECK(stm32h7_dma_stop_sync(&tok0, 100u) == 0u);
  TEST_CHECK(!dma_hw_is_enabled(&hw0));
  TEST_CHECK(ch0->state == DMA_CH_READY);
  TEST_CHECK(stm32h7_dma_pair_status(&tok0, NULL) == OS_OK);

  /* P2-DMA-1 / R2-P3-4: STOPPING reports drain-pending & blocks dma_release() */
  ch0->state = DMA_CH_STOPPING;
  TEST_CHECK(stm32h7_dma_is_drain_pending(&tok0));
  TEST_CHECK(stm32h7_dma_pair_status(&tok0, NULL) == OS_BUSY);
  TEST_CHECK(controller_has_reserved_locked(hw0.controller_base));
  rc = dma_release(&tok0);
  TEST_CHECK(rc.code == OS_BUSY);
  TEST_CHECK(g_test_dma_clk_off_count == 0u);
  ch0->state = DMA_CH_READY;

  /* P2-DMA-2: stuck EN==1 quarantines channel in FAULT & keeps controller clock ON */
  rc = dma_reserve(&hw1, &tok1);
  TEST_CHECK(rc.code == OS_OK);
  rc = stm32h7_dma_start_oneshot(&tok0, false, true,
                                 UINT32_C(0x40000000), UINT32_C(0x24000000),
                                 64u, NULL);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(ch0->state == DMA_CH_ACTIVE);

  g_test_dma_stuck_en = true;
  TEST_CHECK(stm32h7_dma_stop_sync(&tok0, 64u) == 0u);
  TEST_CHECK(ch0->state == DMA_CH_FAULT);
  TEST_CHECK(!stm32h7_dma_is_drain_pending(&tok0));
  TEST_CHECK(stm32h7_dma_is_faulted(&tok0));
  TEST_CHECK(stm32h7_dma_pair_status(&tok0, &tok1) == OS_IO_ERROR);
  TEST_CHECK(controller_has_reserved_locked(hw0.controller_base));

  /* dma_release() on FAULT returns OS_IO_ERROR, keeping stream quarantined */
  rc = dma_release(&tok0);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(ch0->state == DMA_CH_FAULT);

  /* Peer stream release must NOT gate off DMA1 clock while ch0 is in FAULT */
  g_test_dma_stuck_en = false;
  rc = dma_release(&tok1);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_test_dma_clk_off_count == 0u);

  /* Re-reserving the quarantined hardware stream must fail */
  rc = dma_reserve(&hw0, &dup_tok);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  return 0;
}

static int test_dma_oneshot_tc_plus_error_not_swallowed(void)
{
  stm32h7_dma_route_hw_config dma_hw;
  stm32h7_dma_route_hw_config bdma_hw;
  os_dma_token dma_tok;
  os_dma_token bdma_tok;
  stm32h7_dma_channel *ch;
  dma_irq_test_listener rec;
  os_result rc;

  h7_mock_env_reset();
  memset(&g_dma_state, 0, sizeof(g_dma_state));
  spin_lock_init(&g_dma_state.lock);
  g_test_dma_stuck_en = false;

  memset(&dma_hw, 0, sizeof(dma_hw));
  dma_hw.controller_base = (uintptr_t)DMA1_BASE;
  dma_hw.stream_number   = 0u;
  dma_hw.stream_base     = (uintptr_t)DMA1_Stream0;
  dma_hw.master_id       = STM32H7_DMA1_MASTER_ID;
  dma_hw.request         = 1u;
  dma_hw.priority        = 0u;
  dma_hw.irqn            = DMA1_Stream0_IRQn;
  dma_hw.irq_priority    = 10u;
  dma_hw.is_bdma         = false;

  rc = dma_reserve(&dma_hw, &dma_tok);
  TEST_CHECK(rc.code == OS_OK);
  ch = resolve_token_channel(&dma_tok);
  TEST_CHECK(ch != NULL);
  TEST_CHECK(ch->state == DMA_CH_READY);

  rec.base.on_dma_event = dma_irq_test_on_event;

  /* Case A: DMA oneshot with TC + DME both pending -> MUST report both TC and ERROR */
  rec.call_count  = 0u;
  rec.last_events = 0u;
  rc = stm32h7_dma_start_oneshot(&dma_tok, false, true,
                                 UINT32_C(0x40000000), UINT32_C(0x24000000),
                                 64u, &rec.base);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(ch->state == DMA_CH_ACTIVE);
  TEST_CHECK(!ch->circular);
  TEST_CHECK(dma_hw_is_enabled(&dma_hw));
  TEST_CHECK((ch->hal.mock_it_mask & (DMA_IT_TC | DMA_IT_TE | DMA_IT_DME)) ==
             (DMA_IT_TC | DMA_IT_TE | DMA_IT_DME));

  ch->hal.mock_flags = __HAL_DMA_GET_TC_FLAG_INDEX(&ch->hal) |
                       __HAL_DMA_GET_DME_FLAG_INDEX(&ch->hal);
  on_dma_stream_irq(&ch->irq_listener);

  TEST_CHECK(rec.call_count == 1u);
  TEST_CHECK(rec.last_events == (STM32H7_DMA_EV_TC | STM32H7_DMA_EV_ERROR));
  TEST_CHECK(ch->state == DMA_CH_READY);
  TEST_CHECK(!dma_hw_is_enabled(&dma_hw));
  TEST_CHECK(ch->hal.mock_it_mask == 0u);
  TEST_CHECK(ch->hal.mock_flags == 0u);

  /* Case B: DMA oneshot with TC + TE both pending -> MUST report ERROR alongside TC */
  rec.call_count  = 0u;
  rec.last_events = 0u;
  rc = stm32h7_dma_start_oneshot(&dma_tok, false, true,
                                 UINT32_C(0x40000000), UINT32_C(0x24000000),
                                 64u, &rec.base);
  TEST_CHECK(rc.code == OS_OK);
  ch->hal.mock_flags = __HAL_DMA_GET_TC_FLAG_INDEX(&ch->hal) |
                       __HAL_DMA_GET_TE_FLAG_INDEX(&ch->hal);
  on_dma_stream_irq(&ch->irq_listener);

  TEST_CHECK(rec.call_count == 1u);
  TEST_CHECK(rec.last_events == (STM32H7_DMA_EV_TC | STM32H7_DMA_EV_ERROR));
  TEST_CHECK(ch->state == DMA_CH_READY);
  TEST_CHECK(!dma_hw_is_enabled(&dma_hw));
  TEST_CHECK(ch->hal.mock_it_mask == 0u);
  TEST_CHECK(ch->hal.mock_flags == 0u);

  /* Case D: DMA oneshot with TC only -> MUST report ONLY STM32H7_DMA_EV_TC */
  rec.call_count  = 0u;
  rec.last_events = 0u;
  rc = stm32h7_dma_start_oneshot(&dma_tok, false, true,
                                 UINT32_C(0x40000000), UINT32_C(0x24000000),
                                 64u, &rec.base);
  TEST_CHECK(rc.code == OS_OK);
  ch->hal.mock_flags = __HAL_DMA_GET_TC_FLAG_INDEX(&ch->hal);
  on_dma_stream_irq(&ch->irq_listener);

  TEST_CHECK(rec.call_count == 1u);
  TEST_CHECK(rec.last_events == STM32H7_DMA_EV_TC);
  TEST_CHECK(ch->state == DMA_CH_READY);
  TEST_CHECK(!dma_hw_is_enabled(&dma_hw));
  TEST_CHECK(ch->hal.mock_it_mask == 0u);
  TEST_CHECK(ch->hal.mock_flags == 0u);

  rc = dma_release(&dma_tok);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(ch->state == DMA_CH_FREE);

  /* Case C: BDMA oneshot with TC + TE both pending -> MUST report ERROR alongside TC */
  memset(&bdma_hw, 0, sizeof(bdma_hw));
  bdma_hw.controller_base = (uintptr_t)BDMA_BASE;
  bdma_hw.stream_number   = 0u;
  bdma_hw.stream_base     = (uintptr_t)BDMA_Channel0;
  bdma_hw.master_id       = STM32H7_BDMA_MASTER_ID;
  bdma_hw.request         = 1u;
  bdma_hw.priority        = 0u;
  bdma_hw.irqn            = BDMA_Channel0_IRQn;
  bdma_hw.irq_priority    = 10u;
  bdma_hw.is_bdma         = true;

  rc = dma_reserve(&bdma_hw, &bdma_tok);
  TEST_CHECK(rc.code == OS_OK);
  ch = resolve_token_channel(&bdma_tok);
  TEST_CHECK(ch != NULL);

  rec.call_count  = 0u;
  rec.last_events = 0u;
  rc = stm32h7_dma_start_oneshot(&bdma_tok, false, true,
                                 UINT32_C(0x58000000), UINT32_C(0x38000000),
                                 32u, &rec.base);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(ch->state == DMA_CH_ACTIVE);
  TEST_CHECK(!ch->circular);
  TEST_CHECK(dma_hw_is_enabled(&bdma_hw));
  TEST_CHECK((ch->hal.mock_it_mask & (DMA_IT_TC | DMA_IT_TE)) ==
             (DMA_IT_TC | DMA_IT_TE));

  ch->hal.mock_flags = __HAL_DMA_GET_TC_FLAG_INDEX(&ch->hal) |
                       __HAL_DMA_GET_TE_FLAG_INDEX(&ch->hal);
  on_dma_stream_irq(&ch->irq_listener);

  TEST_CHECK(rec.call_count == 1u);
  TEST_CHECK(rec.last_events == (STM32H7_DMA_EV_TC | STM32H7_DMA_EV_ERROR));
  TEST_CHECK(ch->state == DMA_CH_READY);
  TEST_CHECK(!dma_hw_is_enabled(&bdma_hw));
  TEST_CHECK(ch->hal.mock_it_mask == 0u);
  TEST_CHECK(ch->hal.mock_flags == 0u);

  rc = dma_release(&bdma_tok);
  TEST_CHECK(rc.code == OS_OK);
  return 0;
}

static int test_dma_validate_config_and_conflicts(void)
{
  stm32h7_dma_route_hw_config dma1_s0;
  stm32h7_dma_route_hw_config dma1_s1;
  stm32h7_dma_route_hw_config dma2_s0;
  stm32h7_dma_route_hw_config dma2_s7;
  stm32h7_dma_route_hw_config bdma_c0;
  stm32h7_dma_route_hw_config bdma_c1;
  stm32h7_dma_route_hw_config alt_req;
  stm32h7_dma_route_hw_config bad;

  TEST_CHECK(stm32h7_dma.base.validate_config != NULL);
  TEST_CHECK(stm32h7_dma.base.conflicts != NULL);

  memset(&dma1_s0, 0, sizeof(dma1_s0));
  dma1_s0.controller_base = (uintptr_t)DMA1_BASE;
  dma1_s0.stream_number   = 0u;
  dma1_s0.stream_base     = (uintptr_t)DMA1_Stream0;
  dma1_s0.master_id       = STM32H7_DMA1_MASTER_ID;
  dma1_s0.request         = 1u;
  dma1_s0.priority        = 0u;
  dma1_s0.irqn            = DMA1_Stream0_IRQn;
  dma1_s0.irq_priority    = 10u;
  dma1_s0.is_bdma         = false;

  dma1_s1               = dma1_s0;
  dma1_s1.stream_number = 1u;
  dma1_s1.stream_base   = (uintptr_t)DMA1_Stream1;
  dma1_s1.irqn          = DMA1_Stream1_IRQn;

  memset(&dma2_s0, 0, sizeof(dma2_s0));
  dma2_s0.controller_base = (uintptr_t)DMA2_BASE;
  dma2_s0.stream_number   = 0u;
  dma2_s0.stream_base     = (uintptr_t)DMA2_Stream0;
  dma2_s0.master_id       = STM32H7_DMA2_MASTER_ID;
  dma2_s0.request         = 1u;
  dma2_s0.priority        = 0u;
  dma2_s0.irqn            = DMA2_Stream0_IRQn;
  dma2_s0.irq_priority    = 10u;
  dma2_s0.is_bdma         = false;

  dma2_s7               = dma2_s0;
  dma2_s7.stream_number = 7u;
  dma2_s7.stream_base   = (uintptr_t)DMA2_Stream7;
  dma2_s7.irqn          = DMA2_Stream7_IRQn;

  memset(&bdma_c0, 0, sizeof(bdma_c0));
  bdma_c0.controller_base = (uintptr_t)BDMA_BASE;
  bdma_c0.stream_number   = 0u;
  bdma_c0.stream_base     = (uintptr_t)BDMA_Channel0;
  bdma_c0.master_id       = STM32H7_BDMA_MASTER_ID;
  bdma_c0.request         = 1u;
  bdma_c0.priority        = 0u;
  bdma_c0.irqn            = BDMA_Channel0_IRQn;
  bdma_c0.irq_priority    = 10u;
  bdma_c0.is_bdma         = true;

  bdma_c1               = bdma_c0;
  bdma_c1.stream_number = 1u;
  bdma_c1.stream_base   = (uintptr_t)BDMA_Channel1;
  bdma_c1.irqn          = BDMA_Channel1_IRQn;

  /* Valid configs across DMA1, DMA2, BDMA */
  TEST_CHECK(stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&dma1_s0));
  TEST_CHECK(stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&dma1_s1));
  TEST_CHECK(stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&dma2_s0));
  TEST_CHECK(stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&dma2_s7));
  TEST_CHECK(stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bdma_c0));
  TEST_CHECK(stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bdma_c1));

  /* NULL guard */
  TEST_CHECK(!stm32h7_dma.base.validate_config(&stm32h7_dma.base, NULL));
  TEST_CHECK(!stm32h7_dma.base.conflicts(
      &stm32h7_dma.base, NULL, (const uint8_t *)&dma1_s0));
  TEST_CHECK(!stm32h7_dma.base.conflicts(
      &stm32h7_dma.base, (const uint8_t *)&dma1_s0, NULL));

  /* Invalid stream_base */
  bad = dma1_s0;
  bad.stream_base = 0u;
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));
  bad = dma1_s0;
  bad.stream_base = (uintptr_t)DMA1_Stream1;
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));
  bad = dma2_s0;
  bad.stream_base = (uintptr_t)DMA1_Stream0;
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));
  bad = bdma_c0;
  bad.stream_base = (uintptr_t)BDMA_Channel1;
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));

  /* Invalid controller_base and stream_number */
  bad = dma1_s0;
  bad.controller_base = 0u;
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));
  bad = dma1_s0;
  bad.stream_number = 8u;
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));

  /* Invalid irqn */
  bad = dma1_s0;
  bad.irqn = DMA1_Stream1_IRQn;
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));
  bad = dma2_s0;
  bad.irqn = MDMA_IRQn;
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));
  bad = bdma_c0;
  bad.irqn = BDMA_Channel1_IRQn;
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));

  /* Invalid master_id */
  bad = dma1_s0;
  bad.master_id = STM32H7_DMA2_MASTER_ID;
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));
  bad = dma2_s0;
  bad.master_id = STM32H7_DMA1_MASTER_ID;
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));
  bad = bdma_c0;
  bad.master_id = STM32H7_DMA1_MASTER_ID;
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));

  /* Invalid is_bdma flag mismatch */
  bad = dma1_s0;
  bad.is_bdma = true;
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));
  bad = bdma_c0;
  bad.is_bdma = false;
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));

  /* Invalid irq_priority, priority, request */
  bad = dma1_s0;
  bad.irq_priority = (uint8_t)(STM32H7_IRQ_MIN_PRIORITY - 1u);
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));
  bad = dma1_s0;
  bad.irq_priority = (uint8_t)(STM32H7_IRQ_MAX_PRIORITY + 1u);
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));
  bad = dma1_s0;
  bad.priority = UINT32_C(0xDEADBEEF);
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));
  bad = dma1_s0;
  bad.request = UINT32_C(0x7FFF);
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));
  bad = bdma_c0;
  bad.request = UINT32_C(0x7FFF);
  TEST_CHECK(!stm32h7_dma.base.validate_config(
      &stm32h7_dma.base, (const uint8_t *)&bad));

  /* conflicts(): same stream across DMA1 / DMA2 / BDMA (even with different request) */
  alt_req = dma1_s0;
  alt_req.request = 9u;
  TEST_CHECK(stm32h7_dma.base.conflicts(
      &stm32h7_dma.base, (const uint8_t *)&dma1_s0, (const uint8_t *)&alt_req));

  alt_req = dma2_s0;
  alt_req.request = 12u;
  TEST_CHECK(stm32h7_dma.base.conflicts(
      &stm32h7_dma.base, (const uint8_t *)&dma2_s0, (const uint8_t *)&alt_req));

  alt_req = bdma_c0;
  alt_req.request = 5u;
  TEST_CHECK(stm32h7_dma.base.conflicts(
      &stm32h7_dma.base, (const uint8_t *)&bdma_c0, (const uint8_t *)&alt_req));

  /* Same (controller_base, stream_number) also conflicts even if stream_base differs */
  alt_req = dma1_s0;
  alt_req.stream_base = (uintptr_t)DMA1_Stream1;
  TEST_CHECK(stm32h7_dma.base.conflicts(
      &stm32h7_dma.base, (const uint8_t *)&dma1_s0, (const uint8_t *)&alt_req));

  /* Distinct streams / distinct controllers do NOT conflict */
  TEST_CHECK(!stm32h7_dma.base.conflicts(
      &stm32h7_dma.base, (const uint8_t *)&dma1_s0, (const uint8_t *)&dma1_s1));
  TEST_CHECK(!stm32h7_dma.base.conflicts(
      &stm32h7_dma.base, (const uint8_t *)&dma1_s0, (const uint8_t *)&dma2_s0));
  TEST_CHECK(!stm32h7_dma.base.conflicts(
      &stm32h7_dma.base, (const uint8_t *)&dma1_s0, (const uint8_t *)&bdma_c0));
  TEST_CHECK(!stm32h7_dma.base.conflicts(
      &stm32h7_dma.base, (const uint8_t *)&dma2_s0, (const uint8_t *)&dma2_s7));
  TEST_CHECK(!stm32h7_dma.base.conflicts(
      &stm32h7_dma.base, (const uint8_t *)&dma2_s0, (const uint8_t *)&bdma_c0));
  TEST_CHECK(!stm32h7_dma.base.conflicts(
      &stm32h7_dma.base, (const uint8_t *)&bdma_c0, (const uint8_t *)&bdma_c1));

  return 0;
}

int test_s3_bug4_dma_get_ndtr_vs_release_race(void)
{
  stm32h7_dma_route_hw_config hw;
  os_dma_token probe_tok;
  dma_race_ctx ctx;
  h7_thread reader;
  volatile bool stop_flag = false;
  volatile uint32_t bad_reads = 0u;
  uint32_t i;

  h7_mock_env_reset();
  memset(&g_dma_state, 0, sizeof(g_dma_state));
  spin_lock_init(&g_dma_state.lock);
  g_test_dma_stuck_en = false;

  memset(&hw, 0, sizeof(hw));
  hw.controller_base = (uintptr_t)DMA1_BASE;
  hw.stream_number   = 0u;
  hw.stream_base     = (uintptr_t)DMA1_Stream0;
  hw.master_id       = STM32H7_DMA1_MASTER_ID;
  hw.request         = 1u;
  hw.priority        = 0u;
  hw.irqn            = DMA1_Stream0_IRQn;
  hw.irq_priority    = 10u;
  hw.is_bdma         = false;

  g_mock_dma1.streams[0].NDTR = 123u;

  probe_tok.provider = &stm32h7_dma.base;
  probe_tok.slot     = 0u;

  ctx.tok       = &probe_tok;
  ctx.stop_flag = &stop_flag;
  ctx.bad_reads = &bad_reads;

  TEST_CHECK(h7_thread_start(&reader, dma_ndtr_reader_thread, &ctx));

  for (i = 0u; i < 3000u; i++)
    {
      os_dma_token tok;
      os_result rc = dma_reserve(&hw, &tok);
      TEST_CHECK(rc.code == OS_OK);
      TEST_CHECK(tok.slot == 0u);
      rc = dma_release(&tok);
      TEST_CHECK(rc.code == OS_OK);
    }

  __atomic_store_n(&stop_flag, true, __ATOMIC_RELEASE);
  h7_thread_join(&reader);

  TEST_CHECK(bad_reads == 0u);
  TEST_CHECK(test_dma_validate_config_and_conflicts() == 0);
  TEST_CHECK(test_dma_oneshot_tc_plus_error_not_swallowed() == 0);
  TEST_CHECK(test_dma_7state_fsm_and_fault_quarantine() == 0);
  return 0;
}
