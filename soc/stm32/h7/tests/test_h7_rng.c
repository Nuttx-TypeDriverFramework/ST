#include "h7_test_common.h"

#include <string.h>

#include <stm32h7_rng.c>

static HAL_StatusTypeDef rng_post_read_inject_seis(RNG_HandleTypeDef *hrng,
                                                   uint32_t *out)
{
  /* Simulate silicon asserting SEIS concurrently with DR read (H1 path) */
  hrng->Instance->SR |= RNG_SR_SEIS;
  *out = UINT32_C(0x13572468);
  hrng->RandomNumber = *out;
  return HAL_OK;
}

int test_s4_bug1_rng_seis_drdy_immediate(void)
{
  static stm32h7_rng_state st;
  uint8_t buf[4];
  os_rng_slice_diag diag;
  os_result rc;

  /* Case 1: Pre-read SEIS | DRDY with SECS == 0 under OS_DEADLINE_IMMEDIATE */
  h7_mock_env_reset();
  memset(&st, 0, sizeof(st));
  memset(&diag, 0, sizeof(diag));
  memset(buf, 0x5A, sizeof(buf));

  st.hrng.Instance = RNG;
  st.clock_enabled = true;
  RNG->SR = RNG_SR_SEIS | RNG_SR_DRDY; /* SECS explicitly 0 */
  RNG->DR = UINT32_C(0xDEADBEEF);

  rc = stm32h7_rng_generate(&st.backend, buf, sizeof(buf),
                            OS_DEADLINE_IMMEDIATE, &diag);

  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(os_rng_result_detail(rc) == OS_RNG_ERR_SEED_ERROR);
  TEST_CHECK((RNG->SR & RNG_SR_SEIS) != 0u);  /* SEIS MUST NOT be cleared */
  TEST_CHECK(g_h7_mock.rng_gen_calls == 0u);  /* RNG->DR MUST NOT be read */
  TEST_CHECK(buf[0] == 0x5Au && buf[1] == 0x5Au &&
             buf[2] == 0x5Au && buf[3] == 0x5Au);
  TEST_CHECK(diag.seed_errors == 1u);

  /* Case 2: Post-read SEIS asserted during HAL_RNG_GenerateRandomNumber (H1) */
  h7_mock_env_reset();
  memset(&st, 0, sizeof(st));
  memset(&diag, 0, sizeof(diag));
  memset(buf, 0xA5, sizeof(buf));

  st.hrng.Instance          = RNG;
  st.clock_enabled          = true;
  RNG->SR                   = RNG_SR_DRDY;
  g_h7_mock.on_rng_generate = rng_post_read_inject_seis;

  rc = stm32h7_rng_generate(&st.backend, buf, sizeof(buf),
                            OS_DEADLINE_IMMEDIATE, &diag);

  TEST_CHECK(rc.code == OS_IO_ERROR);
  TEST_CHECK(os_rng_result_detail(rc) == OS_RNG_ERR_SEED_ERROR);
  TEST_CHECK((RNG->SR & RNG_SR_SEIS) != 0u);  /* SEIS stays latched */
  TEST_CHECK(st.hrng.RandomNumber == 0u);     /* H8 forward-secrecy zeroized */
  TEST_CHECK(buf[0] == 0xA5u && buf[1] == 0xA5u &&
             buf[2] == 0xA5u && buf[3] == 0xA5u);
  TEST_CHECK(diag.seed_errors == 1u);

  return 0;
}
