#include "h7_test_common.h"

#include <string.h>

static uint32_t g_rng_init_calls;
static uint32_t g_rng_deinit_calls;
static uint32_t g_rng_dr_read_calls;
static uint32_t (*g_rng_on_read_dr)(RNG_TypeDef *inst);

static HAL_StatusTypeDef rng_test_init(RNG_HandleTypeDef *h)
{
  g_rng_init_calls++;
  if (h != NULL)
    {
      h->ErrorCode = HAL_RNG_ERROR_NONE;
      h->State     = 1u;
      if (h->Instance != NULL)
        {
          /* Simulate conditioning recovery clearing latched SEIS */
          h->Instance->SR &= ~RNG_SR_SEIS;
          h->Instance->SR |= RNG_SR_DRDY;
        }
    }
  return HAL_OK;
}

static HAL_StatusTypeDef rng_test_deinit(RNG_HandleTypeDef *h)
{
  g_rng_deinit_calls++;
  if (h != NULL)
    {
      h->State = 0u;
    }
  return HAL_OK;
}

static uint32_t rng_test_read_dr(const RNG_TypeDef *inst)
{
  g_rng_dr_read_calls++;
  if (g_rng_on_read_dr != NULL)
    {
      return g_rng_on_read_dr((RNG_TypeDef *)(uintptr_t)inst);
    }
  return inst->DR;
}

#define HAL_RNG_Init(h)           rng_test_init((h))
#define HAL_RNG_DeInit(h)         rng_test_deinit((h))
#define LL_RNG_ReadRandData32(r)  rng_test_read_dr((r))
#include <stm32h7_rng.c>
#undef LL_RNG_ReadRandData32
#undef HAL_RNG_DeInit
#undef HAL_RNG_Init

static uint32_t rng_post_read_inject_seis(RNG_TypeDef *inst)
{
  /* Simulate silicon asserting SEIS concurrently with DR read (H1 path) */
  inst->SR |= RNG_SR_SEIS;
  return UINT32_C(0x13572468);
}

static uint32_t g_rng_slice_seq;

static uint32_t rng_alternating_word_then_seis(RNG_TypeDef *inst)
{
  g_rng_slice_seq++;
  /* Every odd read produces a valid word; every even read injects SEIS */
  if ((g_rng_slice_seq & 1u) == 0u)
    {
      inst->SR |= RNG_SR_SEIS;
      return UINT32_C(0xBAD00000) + g_rng_slice_seq;
    }

  return UINT32_C(0xA1000000) + g_rng_slice_seq;
}

static uint32_t rng_constant_word(RNG_TypeDef *inst)
{
  (void)inst;
  return UINT32_C(0x42424242);
}

static uint32_t rng_distinct_words(RNG_TypeDef *inst)
{
  (void)inst;
  g_rng_slice_seq++;
  return UINT32_C(0x55000000) + g_rng_slice_seq;
}

int test_s4_bug1_rng_seis_drdy_immediate(void)
{
  static stm32h7_rng_state st;
  uint8_t buf[20];
  os_rng_slice_diag diag;
  os_result rc;

  /* Case 1: Pre-read SEIS | DRDY with SECS == 0 under OS_DEADLINE_IMMEDIATE */
  h7_mock_env_reset();
  g_rng_init_calls    = 0u;
  g_rng_deinit_calls  = 0u;
  g_rng_dr_read_calls = 0u;
  g_rng_on_read_dr    = NULL;
  memset(&st, 0, sizeof(st));
  memset(&diag, 0, sizeof(diag));
  memset(buf, 0x5A, sizeof(buf));

  st.hrng.Instance = RNG;
  st.hrng.State    = 2u; /* Verify handle reset deterministically on IMMEDIATE */
  st.clock_enabled = true;
  RNG->SR = RNG_SR_SEIS | RNG_SR_DRDY; /* SECS explicitly 0 */
  RNG->DR = UINT32_C(0xDEADBEEF);

  rc = stm32h7_rng_generate(&st.backend, buf, 4u,
                            OS_DEADLINE_IMMEDIATE, &diag);

  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(os_rng_result_detail(rc) == OS_RNG_ERR_SEED_ERROR);
  TEST_CHECK((RNG->SR & RNG_SR_SEIS) != 0u);  /* SEIS MUST NOT be cleared */
  TEST_CHECK(g_rng_dr_read_calls == 0u);      /* RNG->DR MUST NOT be read */
  TEST_CHECK(buf[0] == 0x5Au && buf[1] == 0x5Au &&
             buf[2] == 0x5Au && buf[3] == 0x5Au);
  TEST_CHECK(diag.seed_errors == 1u);
  TEST_CHECK(st.needs_recovery);
  TEST_CHECK(st.hrng.State == 0u);
  TEST_CHECK(st.hrng.Lock == HAL_UNLOCKED);

  /* Case 2: Post-read SEIS asserted during LL_RNG_ReadRandData32 (H1) */
  h7_mock_env_reset();
  g_rng_dr_read_calls = 0u;
  memset(&st, 0, sizeof(st));
  memset(&diag, 0, sizeof(diag));
  memset(buf, 0xA5, sizeof(buf));

  st.hrng.Instance = RNG;
  st.clock_enabled = true;
  RNG->SR          = RNG_SR_DRDY;
  g_rng_on_read_dr = rng_post_read_inject_seis;

  rc = stm32h7_rng_generate(&st.backend, buf, 4u,
                            OS_DEADLINE_IMMEDIATE, &diag);

  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(os_rng_result_detail(rc) == OS_RNG_ERR_SEED_ERROR);
  TEST_CHECK(g_rng_dr_read_calls == 1u);
  TEST_CHECK((RNG->SR & RNG_SR_SEIS) != 0u);  /* SEIS stays latched */
  TEST_CHECK(st.hrng.RandomNumber == 0u);     /* H8 forward-secrecy zeroized */
  TEST_CHECK(buf[0] == 0xA5u && buf[1] == 0xA5u &&
             buf[2] == 0xA5u && buf[3] == 0xA5u);
  TEST_CHECK(diag.seed_errors == 1u);
  TEST_CHECK(st.needs_recovery);

  /* Case 3 (RNG-P2-3): Explicit needs_recovery enforced even if SR looks clean */
  memset(&diag, 0, sizeof(diag));
  g_rng_dr_read_calls = 0u;
  g_rng_on_read_dr    = NULL;
  RNG->SR             = RNG_SR_DRDY;
  RNG->DR             = UINT32_C(0x11223344);
  rc = stm32h7_rng_generate(&st.backend, buf, 4u,
                            OS_DEADLINE_IMMEDIATE, &diag);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(os_rng_result_detail(rc) == OS_RNG_ERR_SEED_ERROR);
  TEST_CHECK(g_rng_dr_read_calls == 0u);
  TEST_CHECK(diag.seed_errors == 1u);
  TEST_CHECK(st.needs_recovery);

  /* Non-immediate call runs recovery and clears needs_recovery */
  g_rng_init_calls = 0u;
  rc = stm32h7_rng_generate(&st.backend, buf, 4u,
                            OS_DEADLINE_INFINITE, &diag);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_rng_init_calls == 1u);
  TEST_CHECK(g_rng_dr_read_calls == 1u);
  TEST_CHECK(!st.needs_recovery);

  /* Case 4 (RNG-P2-1): recover_budget is strictly PER-SLICE (never reset after
   * each 4-byte word!). Alternating valid word + SEIS across a 20-byte slice
   * must hit STM32H7_RNG_MAX_RECOVER_TRIES (3) and return RECOVER_FAIL.
   */
  h7_mock_env_reset();
  g_rng_init_calls    = 0u;
  g_rng_deinit_calls  = 0u;
  g_rng_dr_read_calls = 0u;
  g_rng_slice_seq     = 0u;
  memset(&st, 0, sizeof(st));
  memset(&diag, 0, sizeof(diag));
  st.hrng.Instance = RNG;
  st.clock_enabled = true;
  RNG->SR          = RNG_SR_DRDY;
  g_rng_on_read_dr = rng_alternating_word_then_seis;

  rc = stm32h7_rng_generate(&st.backend, buf, sizeof(buf),
                            OS_DEADLINE_INFINITE, &diag);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(os_rng_result_detail(rc) == OS_RNG_ERR_RECOVER_FAIL);
  TEST_CHECK(g_rng_init_calls == STM32H7_RNG_MAX_RECOVER_TRIES);
  TEST_CHECK(diag.seed_errors == STM32H7_RNG_MAX_RECOVER_TRIES + 1u);

  /* Case 5 (v3 RCT fault): 3 identical words zeroize state and latch
   * needs_recovery = true with OS_RNG_ERR_HW_FAULT.
   */
  h7_mock_env_reset();
  g_rng_init_calls    = 0u;
  g_rng_deinit_calls  = 0u;
  g_rng_dr_read_calls = 0u;
  memset(&st, 0, sizeof(st));
  memset(&diag, 0, sizeof(diag));
  st.hrng.Instance = RNG;
  st.clock_enabled = true;
  RNG->SR          = RNG_SR_DRDY;
  g_rng_on_read_dr = rng_constant_word;

  rc = stm32h7_rng_generate(&st.backend, buf, 12u,
                            OS_DEADLINE_INFINITE, &diag);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(os_rng_result_detail(rc) == OS_RNG_ERR_HW_FAULT);
  TEST_CHECK(st.needs_recovery);
  TEST_CHECK(st.prev_word == 0u);
  TEST_CHECK(!st.has_prev_word);
  TEST_CHECK(st.repeat_run == 0u);

  /* Subsequent IMMEDIATE call honors needs_recovery without reading DR */
  g_rng_dr_read_calls = 0u;
  rc = stm32h7_rng_generate(&st.backend, buf, 4u,
                            OS_DEADLINE_IMMEDIATE, &diag);
  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(os_rng_result_detail(rc) == OS_RNG_ERR_SEED_ERROR);
  TEST_CHECK(g_rng_dr_read_calls == 0u);

  /* Non-immediate recovery clears needs_recovery and resumes generation */
  g_rng_slice_seq  = 0u;
  g_rng_on_read_dr = rng_distinct_words;
  rc = stm32h7_rng_generate(&st.backend, buf, 8u,
                            OS_DEADLINE_INFINITE, &diag);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_rng_init_calls == 1u);
  TEST_CHECK(!st.needs_recovery);

  /* Case 6: stm32h7_rng_probe_silicon() uses shared LL helper */
  {
    static os_device_desc dev;

    h7_mock_env_reset();
    memset(&dev, 0, sizeof(dev));
    memset(&st, 0, sizeof(st));
    st.dev           = &dev;
    st.hrng.Instance = RNG;
    g_rng_slice_seq  = 0u;
    g_rng_on_read_dr = rng_distinct_words;
    TEST_CHECK(stm32h7_rng_probe_silicon(&st).code == OS_OK);

    g_rng_on_read_dr = rng_constant_word;
    rc = stm32h7_rng_probe_silicon(&st);
    TEST_CHECK(rc.code == OS_IO_ERROR);
    TEST_CHECK(os_rng_result_detail(rc) == OS_RNG_ERR_HW_FAULT);
  }

  g_rng_on_read_dr = NULL;
  return 0;
}
