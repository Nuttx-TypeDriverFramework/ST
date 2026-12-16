/* STM32H7 Typed Hardware True Random Number Generator Driver
 * (OS_FAMILY_RNG = 24u, OS_DOMAIN_RNG = 23u)
 *
 * Silicon & Architecture Contract (designs/rng.md §3-4):
 *  - Shared across STM32H743 (RM0433 classic TRNG) and STM32H723
 *    (RM0468 RNG_VER_3_2 NIST SP800-90B conditioned TRNG) via CMSIS IP feature
 *    macro RNG_CR_CONDRST (zero part-number #ifdefs).
 *  - 100% ST official HAL_RNG_* APIs & __HAL_RNG_* macros (zero raw register
 *    writes; defective stm32h7xx_hal_rng_ex.c is physically excluded at build).
 *  - Closes all 8 audited ST HAL RNG hazards (H1..H8), keeps recover_budget
 *    strictly per-slice (RNG-P2-1), and tracks explicit needs_recovery state
 *    instead of leaking implicit HAL_RNG_STATE_BUSY (RNG-P2-3).
 *  - Zero static g_*[MAX_N] pools (OS_DRIVER_WITH_PRIV); session-parked AHB2
 *    clock gating; forward-secrecy zeroization of entropy words.
 */
#include <nuttx/config.h>
#include <nuttx/typed/backend/rng.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/rng.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_rng.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_rng.h>

#define STM32H7_RNG_MAX_CLOCK_HZ       UINT32_C(48000000)
#define STM32H7_RNG_MAX_RECOVER_TRIES  3u
#define STM32H7_RNG_STALL_TIMEOUT_MS   UINT32_C(10)

#if defined(RNG_CR_CONDRST)
#  define STM32H7_RNG_CAPS \
     (OS_RNG_CAP_TRNG | \
      OS_RNG_CAP_HEALTH_MONITOR | \
      OS_RNG_CAP_CLOCK_MONITOR | \
      OS_RNG_CAP_FIPS_CONDITIONED)
#  define STM32H7_RNG_SEED_ERR_MASK \
     (HAL_RNG_ERROR_SEED | HAL_RNG_ERROR_RECOVERSEED)
#else
#  define STM32H7_RNG_CAPS \
     (OS_RNG_CAP_TRNG | \
      OS_RNG_CAP_HEALTH_MONITOR | \
      OS_RNG_CAP_CLOCK_MONITOR)
#  define STM32H7_RNG_SEED_ERR_MASK (HAL_RNG_ERROR_SEED)
#endif

typedef struct stm32h7_rng_state
{
  os_rng_backend        backend;
  const os_device_desc *dev;
  RNG_HandleTypeDef     hrng;
  uint32_t              prev_word;
  uint8_t               repeat_run;
  bool                  has_prev_word;
  bool                  clock_enabled;
  bool                  needs_recovery;
} stm32h7_rng_state;

_Static_assert(sizeof(stm32h7_rng_state) <= sizeof(stm32h7_rng_priv_storage),
               "stm32h7_rng_priv_storage too small for stm32h7_rng_state");
_Static_assert(_Alignof(stm32h7_rng_state) <= _Alignof(stm32h7_rng_priv_storage),
               "stm32h7_rng_priv_storage alignment insufficient");

static inline os_result rng_res(uint16_t code)
{
  return (os_result){ code, OS_DOMAIN_RNG, 0u, 0u };
}

static inline os_result rng_err(uint16_t code, os_rng_error_detail detail)
{
  return (os_result){ code, OS_DOMAIN_RNG, 0u, (uint32_t)detail };
}

/* H8: optimization-resistant forward-secrecy zeroize for 32-bit entropy words */
static inline void stm32h7_rng_zeroize_u32(volatile uint32_t *p)
{
  *p = 0u;
}

static inline bool rng_deadline_finite_expired(os_deadline deadline)
{
  return deadline.monotonic_ns != 0u && os_typed_deadline_expired(deadline);
}

/* H6: guarantee RNGEN cleared and handle reset/unlocked even if DeInit fails */
static void stm32h7_rng_deinit_safe(RNG_HandleTypeDef *hrng)
{
  if (HAL_RNG_DeInit(hrng) != HAL_OK)
    {
      __HAL_RNG_DISABLE(hrng);
      __HAL_RNG_RESET_HANDLE_STATE(hrng);
      __HAL_UNLOCK(hrng);
    }
}

/* Fault-first LL classifier: clock errors (CEIS/CECS) ALWAYS outrank seed errors. */
static os_rng_error_detail rng_check_fault_ll(const RNG_TypeDef *inst)
{
  if (LL_RNG_IsActiveFlag_CEIS(inst) != 0u ||
      LL_RNG_IsActiveFlag_CECS(inst) != 0u)
    {
      return OS_RNG_ERR_CLOCK_ERROR;
    }

  if (LL_RNG_IsActiveFlag_SEIS(inst) != 0u ||
      LL_RNG_IsActiveFlag_SECS(inst) != 0u)
    {
      return OS_RNG_ERR_SEED_ERROR;
    }

  return OS_RNG_ERR_NONE;
}

static os_rng_error_detail rng_check_fault(const RNG_HandleTypeDef *hrng,
                                           uint32_t hal_err)
{
  os_rng_error_detail ll_fault = rng_check_fault_ll(hrng->Instance);

  if (ll_fault != OS_RNG_ERR_NONE)
    {
      return ll_fault;
    }

  if ((hal_err & HAL_RNG_ERROR_CLOCK) != 0u)
    {
      return OS_RNG_ERR_CLOCK_ERROR;
    }

  if ((hal_err & STM32H7_RNG_SEED_ERR_MASK) != 0u)
    {
      return OS_RNG_ERR_SEED_ERROR;
    }

  return OS_RNG_ERR_NONE;
}

/* H5: inspect live CEI/CECS/SEI/SECS before DeInit can wipe CR/SR, and verify
 * clean status even when HAL_RNG_Init() returns HAL_OK.
 */
static os_result stm32h7_rng_init_checked(stm32h7_rng_state *st)
{
  HAL_StatusTypeDef hal_rc;
  os_rng_error_detail fault;

  __HAL_RNG_RESET_HANDLE_STATE(&st->hrng);
  __HAL_UNLOCK(&st->hrng);
  st->hrng.Init.ClockErrorDetection = RNG_CED_ENABLE;

  hal_rc = HAL_RNG_Init(&st->hrng);
  fault  = rng_check_fault(&st->hrng,
                           (hal_rc != HAL_OK) ? HAL_RNG_GetError(&st->hrng) : 0u);
  if (fault != OS_RNG_ERR_NONE)
    {
      return rng_err(OS_IO_ERROR, fault);
    }

  return (hal_rc == HAL_OK)
           ? OS_RESULT_OK
           : rng_err(OS_IO_ERROR, OS_RNG_ERR_HW_FAULT);
}

/* H2/H3/H5/H6: bounded per-slice DeInit + Init seed-error recovery
 * (never HAL_RNGEx_RecoverSeedError). Clears needs_recovery only on OS_OK.
 */
static os_result stm32h7_rng_recover(stm32h7_rng_state *st,
                                     os_deadline deadline,
                                     os_rng_slice_diag *diag,
                                     uint32_t *recover_budget)
{
  while (*recover_budget < STM32H7_RNG_MAX_RECOVER_TRIES)
    {
      os_result rc;
      os_rng_error_detail d;

      if (rng_deadline_finite_expired(deadline))
        {
          return rng_res(OS_TIMEOUT);
        }

      (*recover_budget)++;
      stm32h7_rng_deinit_safe(&st->hrng);
      rc = stm32h7_rng_init_checked(st);
      if (rc.code == OS_OK)
        {
          stm32h7_rng_zeroize_u32(&st->hrng.RandomNumber);
          st->needs_recovery = false;
          return OS_RESULT_OK;
        }

      d = os_rng_result_detail(rc);
      if (d == OS_RNG_ERR_CLOCK_ERROR)
        {
          if (diag != NULL)
            {
              diag->clock_errors++;
            }
          return rc;
        }

      if (d == OS_RNG_ERR_SEED_ERROR && diag != NULL)
        {
          diag->seed_errors++;
        }
    }

  return rng_err(OS_IO_ERROR, OS_RNG_ERR_RECOVER_FAIL);
}

static os_result rng_handle_fault(stm32h7_rng_state *st,
                                  os_rng_error_detail detail,
                                  os_deadline deadline,
                                  os_rng_slice_diag *diag,
                                  uint32_t *recover_budget)
{
  if (detail == OS_RNG_ERR_CLOCK_ERROR)
    {
      if (diag != NULL)
        {
          diag->clock_errors++;
        }
      return rng_err(OS_IO_ERROR, OS_RNG_ERR_CLOCK_ERROR);
    }

  if (diag != NULL)
    {
      diag->seed_errors++;
    }

  st->needs_recovery = true;
  if (deadline.monotonic_ns == 0u)
    {
      /* OS_DEADLINE_IMMEDIATE (RM0468 §36.3.7): never block in DeInit+Init
       * and never clear latched SEIS; reset/unlock handle deterministically
       * so implicit HAL_RNG_STATE_BUSY never leaks across calls (RNG-P2-3).
       */
      __HAL_RNG_RESET_HANDLE_STATE(&st->hrng);
      __HAL_UNLOCK(&st->hrng);
      return rng_err(OS_IO_ERROR, OS_RNG_ERR_SEED_ERROR);
    }

  return stm32h7_rng_recover(st, deadline, diag, recover_budget);
}

/* LL-only single-word TRNG extraction shared by runtime generation and
 * boot-time silicon CRNGT probe. Polls CEIS/CECS/SEIS/SECS/DRDY against
 * deadline (no block or SEIS clear if immediate), reads DR, re-checks fault
 * flags (H1), and zeroizes volatile locals on every exit.
 */
static os_result rng_read_word_ll(stm32h7_rng_state *st,
                                  os_deadline deadline,
                                  uint32_t *out_word)
{
  const RNG_TypeDef *inst = st->hrng.Instance;
  os_deadline stall_dl = OS_DEADLINE_MS(STM32H7_RNG_STALL_TIMEOUT_MS);
  volatile uint32_t raw = 0u;
  os_rng_error_detail fault;

  for (;;)
    {
      fault = rng_check_fault_ll(inst);
      if (fault != OS_RNG_ERR_NONE)
        {
          return rng_err(OS_IO_ERROR, fault);
        }

      if (rng_deadline_finite_expired(deadline))
        {
          return rng_res(OS_TIMEOUT);
        }

      if (LL_RNG_IsActiveFlag_DRDY(inst) != 0u)
        {
          break;
        }

      if (deadline.monotonic_ns == 0u)
        {
          return rng_res(OS_BUSY);
        }

      if (os_typed_deadline_expired(stall_dl))
        {
          return rng_err(OS_IO_ERROR, OS_RNG_ERR_HW_FAULT);
        }
    }

  raw = LL_RNG_ReadRandData32(inst);

  /* H1: post-read double check of CEIS/CECS and SEIS/SECS (crucial on H743) */
  fault = rng_check_fault_ll(inst);
  if (fault != OS_RNG_ERR_NONE)
    {
      stm32h7_rng_zeroize_u32(&raw);
      return rng_err(OS_IO_ERROR, fault);
    }

  *out_word = raw;
  stm32h7_rng_zeroize_u32(&raw);
  return OS_RESULT_OK;
}

static os_result stm32h7_rng_session_open(os_rng_backend *backend)
{
  stm32h7_rng_state *st =
      OS_CONTAINER_OF(backend, stm32h7_rng_state, backend);
  os_result rc;

  OS_TRY(os_device_clock_enable(st->dev));

  rc = stm32h7_rng_init_checked(st);
  if (rc.code != OS_OK)
    {
      stm32h7_rng_zeroize_u32(&st->hrng.RandomNumber);
      stm32h7_rng_deinit_safe(&st->hrng);
      os_device_clock_disable(st->dev);
      return rc;
    }

  stm32h7_rng_zeroize_u32(&st->prev_word);
  st->has_prev_word  = false;
  st->repeat_run     = 0u;
  st->needs_recovery = false;
  st->clock_enabled  = true;
  return OS_RESULT_OK;
}

static void stm32h7_rng_session_close(os_rng_backend *backend)
{
  stm32h7_rng_state *st =
      OS_CONTAINER_OF(backend, stm32h7_rng_state, backend);

  if (st->clock_enabled)
    {
      /* H4/H6: DeInit BEFORE gating off AHB2 RNG clock */
      stm32h7_rng_deinit_safe(&st->hrng);
      os_device_clock_disable(st->dev);
      st->clock_enabled = false;
    }

  /* H8: wipe cached entropy from .bss */
  stm32h7_rng_zeroize_u32(&st->hrng.RandomNumber);
  stm32h7_rng_zeroize_u32(&st->prev_word);
  st->has_prev_word  = false;
  st->repeat_run     = 0u;
  st->needs_recovery = false;
}

static os_result stm32h7_rng_generate(os_rng_backend *backend,
                                      uint8_t *buf,
                                      size_t len,
                                      os_deadline deadline,
                                      os_rng_slice_diag *diag)
{
  stm32h7_rng_state *st;
  size_t off = 0u;
  uint32_t recover_budget = 0u; /* Strictly per-slice (RNG-P2-1) */

  if (backend == NULL || buf == NULL || len == 0u)
    {
      return rng_res(OS_INVALID_ARGUMENT);
    }

  st = OS_CONTAINER_OF(backend, stm32h7_rng_state, backend);
  if (!st->clock_enabled)
    {
      return rng_res(OS_UNAVAILABLE);
    }

  while (off < len)
    {
      volatile uint32_t word = 0u;
      uint32_t clean_word;
      os_rng_error_detail fault;
      os_result rc;
      size_t take;

      /* 1. Fault-first check (clock > seed > pending needs_recovery) */
      fault = rng_check_fault_ll(st->hrng.Instance);
      if (fault == OS_RNG_ERR_NONE && st->needs_recovery)
        {
          fault = OS_RNG_ERR_SEED_ERROR;
        }
      if (fault != OS_RNG_ERR_NONE)
        {
          OS_TRY(rng_handle_fault(st, fault, deadline, diag, &recover_budget));
          continue;
        }

      /* 2. LL-only DRDY poll + DR read + post-read fault check */
      clean_word = 0u;
      rc = rng_read_word_ll(st, deadline, &clean_word);
      if (rc.code != OS_OK)
        {
          stm32h7_rng_zeroize_u32(&clean_word);
          fault = os_rng_result_detail(rc);
          if (rc.code == OS_IO_ERROR &&
              (fault == OS_RNG_ERR_CLOCK_ERROR ||
               fault == OS_RNG_ERR_SEED_ERROR))
            {
              OS_TRY(rng_handle_fault(st, fault, deadline, diag,
                                      &recover_budget));
              continue;
            }
          return rc;
        }

      word = clean_word;
      stm32h7_rng_zeroize_u32(&clean_word);

      /* NIST SP800-90B RCT stuck-output guard (C = 3 identical 32-bit words) */
      if (st->has_prev_word && word == st->prev_word)
        {
          st->repeat_run++;
          if (st->repeat_run >= 2u)
            {
              stm32h7_rng_zeroize_u32(&word);
              stm32h7_rng_zeroize_u32(&st->hrng.RandomNumber);
              stm32h7_rng_zeroize_u32(&st->prev_word);
              st->has_prev_word  = false;
              st->repeat_run     = 0u;
              st->needs_recovery = true;
              return rng_err(OS_IO_ERROR, OS_RNG_ERR_HW_FAULT);
            }
        }
      else
        {
          st->prev_word     = word;
          st->has_prev_word = true;
          st->repeat_run    = 0u;
        }

      clean_word = word;
      take = (len - off >= sizeof(clean_word)) ? sizeof(clean_word)
                                               : (len - off);
      memcpy(buf + off, &clean_word, take);

      /* H8: immediately zeroize local entropy words and HAL .bss cache */
      stm32h7_rng_zeroize_u32(&word);
      stm32h7_rng_zeroize_u32(&clean_word);
      stm32h7_rng_zeroize_u32(&st->hrng.RandomNumber);

      off += take;
    }

  return OS_RESULT_OK;
}

static const os_rng_backend_ops g_stm32h7_rng_ops =
{
  .session_open  = stm32h7_rng_session_open,
  .session_close = stm32h7_rng_session_close,
  .generate      = stm32h7_rng_generate
};

/* Boot-time FIPS 140-2 §4.9.2 CRNGT silicon self-test (2 words, w0 != w1),
 * followed by forward-secrecy zeroize and complete clock parking.
 */
static os_result stm32h7_rng_probe_silicon(stm32h7_rng_state *st)
{
  uint32_t w0 = 0u;
  uint32_t w1 = 0u;
  os_result rc;

  OS_TRY(os_device_clock_enable(st->dev));

  rc = stm32h7_rng_init_checked(st);
  if (rc.code != OS_OK && os_rng_result_detail(rc) == OS_RNG_ERR_SEED_ERROR)
    {
      /* Allow 1 bounded DeInit + Init retry on transient power-up seed error */
      stm32h7_rng_deinit_safe(&st->hrng);
      rc = stm32h7_rng_init_checked(st);
    }

  if (rc.code == OS_OK)
    {
      uint32_t *words[2] = { &w0, &w1 };
      os_deadline probe_dl = OS_DEADLINE_MS(20u);
      uint32_t i;

      for (i = 0u; i < 2u; i++)
        {
          rc = rng_read_word_ll(st, probe_dl, words[i]);
          if (rc.code != OS_OK)
            {
              break;
            }
        }

      if (rc.code == OS_OK && w0 == w1)
        {
          rc = rng_err(OS_IO_ERROR, OS_RNG_ERR_HW_FAULT);
        }
    }

  /* H8 + H4 + H6: unconditional zeroize, DeInit, then gate off AHB2 clock */
  stm32h7_rng_zeroize_u32(&w0);
  stm32h7_rng_zeroize_u32(&w1);
  stm32h7_rng_zeroize_u32(&st->hrng.RandomNumber);
  stm32h7_rng_deinit_safe(&st->hrng);
  os_device_clock_disable(st->dev);

  return rc;
}

static os_result stm32h7_rng_probe(
    const os_device_desc *dev,
    const struct stm32h7_rng_driver_config *cfg)
{
  stm32h7_rng_state *st;
  uint64_t hz = 0u;
  os_result rc;

  if (dev == NULL || cfg == NULL || dev->family != OS_FAMILY_RNG ||
      dev->family_config == NULL)
    {
      return rng_res(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return rng_res(OS_UNAVAILABLE);
    }

  if (cfg->instance != RNG)
    {
      return rng_res(OS_CONFIG_CONFLICT);
    }

  if (os_device_clock_rate_hz(dev, 0u, &hz).code != OS_OK ||
      hz == 0u || hz > (uint64_t)STM32H7_RNG_MAX_CLOCK_HZ)
    {
      return rng_err(OS_UNAVAILABLE, OS_RNG_ERR_CLOCK_ERROR);
    }

  st = (stm32h7_rng_state *)(uintptr_t)dev->drv_priv;
  memset(st, 0, sizeof(*st));
  st->dev           = dev;
  /* Must assign Instance before any HAL_RNG_* call */
  st->hrng.Instance = cfg->instance;

  rc = stm32h7_rng_probe_silicon(st);
  if (rc.code != OS_OK)
    {
      memset(st, 0, sizeof(*st));
      return rc;
    }

  st->backend.ops             = &g_stm32h7_rng_ops;
  st->backend.info.caps       = STM32H7_RNG_CAPS;
  st->backend.info.clock_hz   = (uint32_t)hz;
  st->backend.info.word_bytes = 4u;

  rc = os_rng_register_device(dev, &st->backend);
  if (rc.code != OS_OK)
    {
      memset(st, 0, sizeof(*st));
      return rc;
    }

  return OS_RESULT_OK;
}

static uintptr_t stm32h7_rng_exclusive_mmio(
    const struct stm32h7_rng_driver_config *cfg)
{
  return (uintptr_t)cfg->instance;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_rng_driver,
                       struct stm32h7_rng_driver_config,
                       stm32h7_rng_priv_storage,
                       stm32h7_rng_probe,
                       0u,
                       0u,
                       stm32h7_rng_exclusive_mmio);
