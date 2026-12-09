#include "h7_test_common.h"

#include <errno.h>
#include <host_fault_inject.h>
#include <string.h>

#include <stm32h7_mdma.c>

static void mdma_reset_driver_state(void)
{
  memset(&g_mdma, 0, sizeof(g_mdma));
  spin_lock_init(&g_mdma.lock);
}

int test_s3_bug2_mdma_unclaimed_isr_quench(void)
{
  MDMA_HandleTypeDef h0;
  os_result rc;
  const uint32_t ccr_mask =
      MDMA_CCR_EN | MDMA_IT_TE | MDMA_IT_CTC |
      MDMA_IT_BRT | MDMA_IT_BT | MDMA_IT_BFTC;
  const uint32_t cifcr_all =
      MDMA_FLAG_TE | MDMA_FLAG_CTC | MDMA_FLAG_BRT |
      MDMA_FLAG_BT | MDMA_FLAG_BFTC;

  h7_mock_env_reset();
  mdma_reset_driver_state();
  memset(&h0, 0, sizeof(h0));
  h0.Instance = MDMA_Channel0;

  /* Claim ch 0 so active_count == 1 while ch 3 remains unclaimed (NULL) */
  rc = stm32h7_mdma_claim(0u, &h0, NULL, 10u);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_mdma.active_count == 1u);
  TEST_CHECK(g_mdma.slots[3].hmdma == NULL);

  /* Arm stray interrupt on unclaimed ch 3 */
  MDMA_Channel3->CCR   = ccr_mask | UINT32_C(0x00010000);
  MDMA_Channel3->CIFCR = 0u;
  MDMA->GISR0          = (UINT32_C(1) << 3);

  stm32h7_mdma_isr(&g_mdma.irq_listener);

  TEST_CHECK((MDMA_Channel3->CCR & ccr_mask) == 0u);
  TEST_CHECK((MDMA_Channel3->CCR & UINT32_C(0x00010000)) == UINT32_C(0x00010000));
  TEST_CHECK(MDMA_Channel3->CIFCR == cifcr_all);

  stm32h7_mdma_release(0u, false);
  TEST_CHECK(g_mdma.active_count == 0u);
  return 0;
}

typedef struct mdma_stress_ctx
{
  uint8_t            ch_start;
  uint8_t            ch_count;
  uint32_t           iters;
  volatile uint32_t *violations;
} mdma_stress_ctx;

static volatile uint32_t g_mdma_clk_enabled = 0u;
static volatile uint32_t g_mdma_irq_attached = 0u;
static volatile uint32_t g_mdma_sentinel_active = 0u;
static volatile uint32_t g_mdma_clk_gated_under_active = 0u;

static bool mdma_mock_bus_clk(uint8_t bus_group,
                              uint32_t periph_mask,
                              bool enable,
                              bool pulse_reset)
{
  (void)bus_group;
  (void)periph_mask;
  if (!pulse_reset)
    {
      __atomic_store_n(&g_mdma_clk_enabled, enable ? 1u : 0u, __ATOMIC_SEQ_CST);
      if (!enable && __atomic_load_n(&g_mdma_sentinel_active, __ATOMIC_SEQ_CST) != 0u)
        {
          __atomic_fetch_add(&g_mdma_clk_gated_under_active, 1u, __ATOMIC_SEQ_CST);
        }
    }
  return true;
}

static void mdma_mock_irq_attach(IRQn_Type irqn, uint8_t prio)
{
  (void)irqn;
  (void)prio;
  __atomic_store_n(&g_mdma_irq_attached, 1u, __ATOMIC_SEQ_CST);
}

static void mdma_mock_irq_detach(IRQn_Type irqn)
{
  (void)irqn;
  __atomic_store_n(&g_mdma_irq_attached, 0u, __ATOMIC_SEQ_CST);
  if (__atomic_load_n(&g_mdma_sentinel_active, __ATOMIC_SEQ_CST) != 0u)
    {
      __atomic_fetch_add(&g_mdma_clk_gated_under_active, 1u, __ATOMIC_SEQ_CST);
    }
}

static void mdma_stress_worker(void *arg)
{
  mdma_stress_ctx *ctx = (mdma_stress_ctx *)arg;
  MDMA_HandleTypeDef handles[4];
  uint32_t iter;

  memset(handles, 0, sizeof(handles));
  for (iter = 0u; iter < ctx->iters; iter++)
    {
      uint8_t ch = (uint8_t)(ctx->ch_start + (iter % ctx->ch_count));
      MDMA_HandleTypeDef *h = &handles[iter % ctx->ch_count];
      os_result rc;

      h->Instance = stm32h7_mdma_channel_instance(ch);
      rc = stm32h7_mdma_claim(ch, h, NULL, 10u);
      if (rc.code != OS_OK)
        {
          __atomic_fetch_add(ctx->violations, 1u, __ATOMIC_SEQ_CST);
          continue;
        }

      if (__atomic_load_n(&g_mdma_clk_enabled, __ATOMIC_SEQ_CST) == 0u ||
          __atomic_load_n(&g_mdma_irq_attached, __ATOMIC_SEQ_CST) == 0u)
        {
          __atomic_fetch_add(ctx->violations, 1u, __ATOMIC_SEQ_CST);
        }

      stm32h7_mdma_release(ch, false);
    }
}

int test_s3_bug3_mdma_concurrent_claim_release_ecanceled(void)
{
  h7_thread threads[4];
  mdma_stress_ctx ctx[4];
  MDMA_HandleTypeDef sentinel_h;
  volatile uint32_t violations = 0u;
  uint32_t i;
  os_result rc;

  h7_mock_env_reset();
  mdma_reset_driver_state();

  g_mdma_clk_enabled = 0u;
  g_mdma_irq_attached = 0u;
  g_mdma_sentinel_active = 0u;
  g_mdma_clk_gated_under_active = 0u;

  g_h7_mock.on_bus_clk_ctrl = mdma_mock_bus_clk;
  g_h7_mock.on_irq_attach   = mdma_mock_irq_attach;
  g_h7_mock.on_irq_detach   = mdma_mock_irq_detach;

  /* Keep -ECANCELED fault injection armed: MDMA must use spinlock, never fail */
  host_fault_inject_reset();
  host_fault_inject_mutex_lock_err(-ECANCELED, 10000u);
  host_fault_inject_sem_wait_err(-ECANCELED, 10000u);

  /* Phase 1: Sentinel channel 15 stays active while 4 threads stress ch 0..11 */
  memset(&sentinel_h, 0, sizeof(sentinel_h));
  sentinel_h.Instance = MDMA_Channel15;
  rc = stm32h7_mdma_claim(15u, &sentinel_h, NULL, 10u);
  TEST_CHECK(rc.code == OS_OK);
  __atomic_store_n(&g_mdma_sentinel_active, 1u, __ATOMIC_SEQ_CST);

  for (i = 0u; i < 4u; i++)
    {
      ctx[i].ch_start   = (uint8_t)(i * 3u);
      ctx[i].ch_count   = 3u;
      ctx[i].iters      = 500u;
      ctx[i].violations = &violations;
      TEST_CHECK(h7_thread_start(&threads[i], mdma_stress_worker, &ctx[i]));
    }

  for (i = 0u; i < 4u; i++)
    {
      h7_thread_join(&threads[i]);
    }

  TEST_CHECK(violations == 0u);
  TEST_CHECK(__atomic_load_n(&g_mdma_clk_gated_under_active, __ATOMIC_SEQ_CST) == 0u);
  TEST_CHECK(g_mdma.active_count == 1u);
  TEST_CHECK(__atomic_load_n(&g_mdma_clk_enabled, __ATOMIC_SEQ_CST) == 1u);
  TEST_CHECK(__atomic_load_n(&g_mdma_irq_attached, __ATOMIC_SEQ_CST) == 1u);

  __atomic_store_n(&g_mdma_sentinel_active, 0u, __ATOMIC_SEQ_CST);
  stm32h7_mdma_release(15u, false);
  TEST_CHECK(g_mdma.active_count == 0u);
  TEST_CHECK(__atomic_load_n(&g_mdma_clk_enabled, __ATOMIC_SEQ_CST) == 0u);
  TEST_CHECK(__atomic_load_n(&g_mdma_irq_attached, __ATOMIC_SEQ_CST) == 0u);

  /* Phase 2: 0 <-> 1 transition boundary stress with 4 threads */
  for (i = 0u; i < 4u; i++)
    {
      ctx[i].ch_start   = (uint8_t)(i * 3u);
      ctx[i].ch_count   = 3u;
      ctx[i].iters      = 500u;
      ctx[i].violations = &violations;
      TEST_CHECK(h7_thread_start(&threads[i], mdma_stress_worker, &ctx[i]));
    }

  for (i = 0u; i < 4u; i++)
    {
      h7_thread_join(&threads[i]);
    }

  TEST_CHECK(violations == 0u);
  TEST_CHECK(g_mdma.active_count == 0u);
  TEST_CHECK(__atomic_load_n(&g_mdma_clk_enabled, __ATOMIC_SEQ_CST) == 0u);
  TEST_CHECK(__atomic_load_n(&g_mdma_irq_attached, __ATOMIC_SEQ_CST) == 0u);

  host_fault_inject_reset();
  return 0;
}
