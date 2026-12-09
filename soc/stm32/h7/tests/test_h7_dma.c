#include "h7_test_common.h"

#include <string.h>

#include <stm32h7_dma_provider.c>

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

  memset(&dma_hw, 0, sizeof(dma_hw));
  dma_hw.controller_base = (uintptr_t)DMA1_BASE;
  dma_hw.stream_number   = 0u;
  dma_hw.stream_base     = (uintptr_t)DMA1_BASE + UINT32_C(0x10);
  dma_hw.master_id       = STM32H7_DMA1_MASTER_ID;
  dma_hw.request         = 1u;
  dma_hw.priority        = 0u;
  dma_hw.irqn            = MDMA_IRQn;
  dma_hw.irq_priority    = 10u;
  dma_hw.is_bdma         = false;

  rc = dma_reserve(&dma_hw, &dma_tok);
  TEST_CHECK(rc.code == OS_OK);
  ch = resolve_token_channel(&dma_tok);
  TEST_CHECK(ch != NULL);

  rec.base.on_dma_event = dma_irq_test_on_event;

  /* Case A: DMA oneshot with TC + DME both pending -> MUST report both TC and
   * ERROR (DME must NOT be swallowed by early disable_all_stream_irqs()) and
   * cleanly disable stream + clear all IT enables and flags.
   */
  rec.call_count  = 0u;
  rec.last_events = 0u;
  rc = stm32h7_dma_start_oneshot(&dma_tok, false, true,
                                 UINT32_C(0x40000000), UINT32_C(0x24000000),
                                 64u, &rec.base);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(ch->active);
  TEST_CHECK(!ch->circular);
  TEST_CHECK(dma_hw_is_enabled(&dma_hw));
  TEST_CHECK((ch->hal.mock_it_mask & (DMA_IT_TC | DMA_IT_TE | DMA_IT_DME)) ==
             (DMA_IT_TC | DMA_IT_TE | DMA_IT_DME));

  ch->hal.mock_flags = __HAL_DMA_GET_TC_FLAG_INDEX(&ch->hal) |
                       __HAL_DMA_GET_DME_FLAG_INDEX(&ch->hal);
  on_dma_stream_irq(&ch->irq_listener);

  TEST_CHECK(rec.call_count == 1u);
  TEST_CHECK((rec.last_events & STM32H7_DMA_EV_TC) != 0u);
  TEST_CHECK((rec.last_events & STM32H7_DMA_EV_ERROR) != 0u);
  TEST_CHECK(rec.last_events == (STM32H7_DMA_EV_TC | STM32H7_DMA_EV_ERROR));
  TEST_CHECK(!ch->active);
  TEST_CHECK(!dma_hw_is_enabled(&dma_hw));
  TEST_CHECK(ch->hal.mock_it_mask == 0u);
  TEST_CHECK(ch->hal.mock_flags == 0u);

  /* Case B: DMA oneshot with TC + TE both pending -> MUST report ERROR
   * alongside TC and cleanly disable stream + ITs.
   */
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
  TEST_CHECK((rec.last_events & STM32H7_DMA_EV_TC) != 0u);
  TEST_CHECK((rec.last_events & STM32H7_DMA_EV_ERROR) != 0u);
  TEST_CHECK(rec.last_events == (STM32H7_DMA_EV_TC | STM32H7_DMA_EV_ERROR));
  TEST_CHECK(!ch->active);
  TEST_CHECK(!dma_hw_is_enabled(&dma_hw));
  TEST_CHECK(ch->hal.mock_it_mask == 0u);
  TEST_CHECK(ch->hal.mock_flags == 0u);

  /* Case D: DMA oneshot with TC only -> MUST report ONLY STM32H7_DMA_EV_TC
   * (no spurious STM32H7_DMA_EV_ERROR) and cleanly disable stream + ITs.
   */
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
  TEST_CHECK((rec.last_events & STM32H7_DMA_EV_ERROR) == 0u);
  TEST_CHECK(!ch->active);
  TEST_CHECK(!dma_hw_is_enabled(&dma_hw));
  TEST_CHECK(ch->hal.mock_it_mask == 0u);
  TEST_CHECK(ch->hal.mock_flags == 0u);

  rc = dma_release(&dma_tok);
  TEST_CHECK(rc.code == OS_OK);

  /* Case C: BDMA oneshot with TC + TE both pending -> MUST report ERROR
   * alongside TC and cleanly disable BDMA channel + ITs.
   */
  memset(&bdma_hw, 0, sizeof(bdma_hw));
  bdma_hw.controller_base = (uintptr_t)BDMA_BASE;
  bdma_hw.stream_number   = 0u;
  bdma_hw.stream_base     = (uintptr_t)BDMA_BASE + UINT32_C(0x08);
  bdma_hw.master_id       = STM32H7_BDMA_MASTER_ID;
  bdma_hw.request         = 1u;
  bdma_hw.priority        = 0u;
  bdma_hw.irqn            = MDMA_IRQn;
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
  TEST_CHECK(ch->active);
  TEST_CHECK(!ch->circular);
  TEST_CHECK(dma_hw_is_enabled(&bdma_hw));
  TEST_CHECK((ch->hal.mock_it_mask & (DMA_IT_TC | DMA_IT_TE)) ==
             (DMA_IT_TC | DMA_IT_TE));

  ch->hal.mock_flags = __HAL_DMA_GET_TC_FLAG_INDEX(&ch->hal) |
                       __HAL_DMA_GET_TE_FLAG_INDEX(&ch->hal);
  on_dma_stream_irq(&ch->irq_listener);

  TEST_CHECK(rec.call_count == 1u);
  TEST_CHECK((rec.last_events & STM32H7_DMA_EV_TC) != 0u);
  TEST_CHECK((rec.last_events & STM32H7_DMA_EV_ERROR) != 0u);
  TEST_CHECK(rec.last_events == (STM32H7_DMA_EV_TC | STM32H7_DMA_EV_ERROR));
  TEST_CHECK(!ch->active);
  TEST_CHECK(!dma_hw_is_enabled(&bdma_hw));
  TEST_CHECK(ch->hal.mock_it_mask == 0u);
  TEST_CHECK(ch->hal.mock_flags == 0u);

  rc = dma_release(&bdma_tok);
  TEST_CHECK(rc.code == OS_OK);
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

  memset(&hw, 0, sizeof(hw));
  hw.controller_base = (uintptr_t)DMA1_BASE;
  hw.stream_number   = 0u;
  hw.stream_base     = (uintptr_t)DMA1_BASE + UINT32_C(0x10);
  hw.master_id       = STM32H7_DMA1_MASTER_ID;
  hw.request         = 1u;
  hw.priority        = 0u;
  hw.irqn            = MDMA_IRQn;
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
  TEST_CHECK(test_dma_oneshot_tc_plus_error_not_swallowed() == 0);
  return 0;
}
