/* STM32H7 Typed Hardware True Random Number Generator Driver
 * (OS_FAMILY_RNG = 24u, OS_DOMAIN_RNG = 23u)
 *
 * Silicon & Architecture Contract (designs/rng.md §3-4):
 *  - Shared across STM32H743 (RM0433 classic TRNG) and STM32H723
 *    (RM0468 RNG_VER_3_2 NIST SP800-90B conditioned TRNG) via CMSIS IP feature
 *    macro RNG_CR_CONDRST (zero part-number #ifdefs).
 *  - 100% ST official HAL_RNG_* APIs & __HAL_RNG_* macros (zero raw register
 *    writes; defective stm32h7xx_hal_rng_ex.c is physically excluded at build).
 *  - Closes all 8 audited ST HAL RNG hazards (H1..H8) plus live HAL_ERROR with
 *    HAL_RNG_ERROR_TIMEOUT routing into the finite-deadline / 5x2ms stall
 *    watchdog.
 *  - Zero static g_*[MAX_N] pools (OS_DRIVER_WITH_PRIV); session-parked AHB2
 *    clock gating (0 standby power when open_sessions == 0); forward-secrecy
 *    zeroization of hrng.RandomNumber, prev_word, and stack temporaries.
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

#define STM32H7_RNG_MAX_CLOCK_HZ       UINT32_C(48000000)
#define STM32H7_RNG_MAX_RECOVER_TRIES  3u
#define STM32H7_RNG_MAX_STALL_RETRIES  5u /* 5 x 2 ms HAL tick timeout = 10 ms */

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
  os_rng_backend                          backend;
  const os_device_desc                   *dev;
  const struct stm32h7_rng_driver_config *cfg;
  RNG_HandleTypeDef                       hrng;
  uint32_t                                prev_word;
  uint8_t                                 repeat_run;
  bool                                    has_prev_word;
  bool                                    clock_enabled;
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

static inline bool stm32h7_rng_finite_expired(os_deadline deadline)
{
  return deadline.monotonic_ns != 0u &&
         deadline.monotonic_ns != UINT64_MAX &&
         os_typed_now_ns() >= deadline.monotonic_ns;
}

/* H6: guarantee RNGEN cleared and handle reset/unlocked even if HAL_RNG_DeInit fails */
static void stm32h7_rng_deinit_safe(RNG_HandleTypeDef *hrng)
{
  if (HAL_RNG_DeInit(hrng) != HAL_OK)
    {
      __HAL_RNG_DISABLE(hrng);
      __HAL_RNG_RESET_HANDLE_STATE(hrng);
      __HAL_UNLOCK(hrng);
    }
}

/* H5: inspect live CEI/CECS/SEI/SECS before DeInit can wipe CR/SR, and verify
 * clean status even when HAL_RNG_Init() returns HAL_OK.
 */
static os_result stm32h7_rng_init_checked(stm32h7_rng_state *st)
{
  HAL_StatusTypeDef hal_rc;

  __HAL_RNG_RESET_HANDLE_STATE(&st->hrng);
  __HAL_UNLOCK(&st->hrng);
  st->hrng.Init.ClockErrorDetection = RNG_CED_ENABLE;

  hal_rc = HAL_RNG_Init(&st->hrng);
  if (hal_rc != HAL_OK)
    {
      bool clk_fault =
          (__HAL_RNG_GET_IT(&st->hrng, RNG_IT_CEI) != RESET) ||
          (__HAL_RNG_GET_FLAG(&st->hrng, RNG_FLAG_CECS) != RESET);
      bool seed_fault =
          (__HAL_RNG_GET_IT(&st->hrng, RNG_IT_SEI) != RESET) ||
          (__HAL_RNG_GET_FLAG(&st->hrng, RNG_FLAG_SECS) != RESET);
      uint32_t hal_err = HAL_RNG_GetError(&st->hrng);

      if (clk_fault || (hal_err & HAL_RNG_ERROR_CLOCK) != 0u)
        {
          return rng_err(OS_IO_ERROR, OS_RNG_ERR_CLOCK_ERROR);
        }

      if (seed_fault || (hal_err & STM32H7_RNG_SEED_ERR_MASK) != 0u)
        {
          return rng_err(OS_IO_ERROR, OS_RNG_ERR_SEED_ERROR);
        }

      return rng_err(OS_IO_ERROR, OS_RNG_ERR_HW_FAULT);
    }

  if (__HAL_RNG_GET_IT(&st->hrng, RNG_IT_CEI) != RESET ||
      __HAL_RNG_GET_FLAG(&st->hrng, RNG_FLAG_CECS) != RESET)
    {
      return rng_err(OS_IO_ERROR, OS_RNG_ERR_CLOCK_ERROR);
    }

  if (__HAL_RNG_GET_IT(&st->hrng, RNG_IT_SEI) != RESET ||
      __HAL_RNG_GET_FLAG(&st->hrng, RNG_FLAG_SECS) != RESET)
    {
      return rng_err(OS_IO_ERROR, OS_RNG_ERR_SEED_ERROR);
    }

  return OS_RESULT_OK;
}

/* H2/H3/H5/H6: bounded DeInit + Init seed-error recovery (never HAL_RNGEx_RecoverSeedError) */
static os_result stm32h7_rng_recover(stm32h7_rng_state *st,
                                     os_deadline deadline,
                                     os_rng_slice_diag *diag,
                                     uint32_t *recover_budget)
{
  while (*recover_budget < STM32H7_RNG_MAX_RECOVER_TRIES)
    {
      os_result rc;

      if (stm32h7_rng_finite_expired(deadline))
        {
          return rng_res(OS_TIMEOUT);
        }

      (*recover_budget)++;
      stm32h7_rng_deinit_safe(&st->hrng);
      rc = stm32h7_rng_init_checked(st);
      if (rc.code == OS_OK)
        {
          stm32h7_rng_zeroize_u32(&st->hrng.RandomNumber);
          return OS_RESULT_OK;
        }

      if (os_rng_result_detail(rc) == OS_RNG_ERR_CLOCK_ERROR)
        {
          if (diag != NULL)
            {
              diag->clock_errors++;
            }
          return rc;
        }

      if (os_rng_result_detail(rc) == OS_RNG_ERR_SEED_ERROR && diag != NULL)
        {
          diag->seed_errors++;
        }
    }

  return rng_err(OS_IO_ERROR, OS_RNG_ERR_RECOVER_FAIL);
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
  st->has_prev_word = false;
  st->repeat_run    = 0u;
  st->clock_enabled = true;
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
  st->has_prev_word = false;
  st->repeat_run    = 0u;
}

static os_result stm32h7_rng_generate(os_rng_backend *backend,
                                      uint8_t *buf,
                                      size_t len,
                                      os_deadline deadline,
                                      os_rng_slice_diag *diag)
{
  stm32h7_rng_state *st;
  size_t off = 0u;
  uint32_t stall_retries = 0u;
  uint32_t recover_budget = 0u;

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
      uint32_t word = 0u;
      HAL_StatusTypeDef hal_rc;
      size_t take;

      /* 1. Fault-first: clock error (CEIS/CECS) NEVER masked as OS_BUSY */
      if (__HAL_RNG_GET_IT(&st->hrng, RNG_IT_CEI) != RESET ||
          __HAL_RNG_GET_FLAG(&st->hrng, RNG_FLAG_CECS) != RESET)
        {
          if (diag != NULL)
            {
              diag->clock_errors++;
            }
          return rng_err(OS_IO_ERROR, OS_RNG_ERR_CLOCK_ERROR);
        }

      /* 2. Fault-first: seed/health error (SEIS/SECS) */
      if (__HAL_RNG_GET_IT(&st->hrng, RNG_IT_SEI) != RESET ||
          __HAL_RNG_GET_FLAG(&st->hrng, RNG_FLAG_SECS) != RESET)
        {
          if (diag != NULL)
            {
              diag->seed_errors++;
            }

          if (deadline.monotonic_ns == 0u)
            {
              /* OS_DEADLINE_IMMEDIATE: NEVER block in DeInit+Init */
              if (__HAL_RNG_GET_FLAG(&st->hrng, RNG_FLAG_SECS) == RESET)
                {
                  __HAL_RNG_CLEAR_IT(&st->hrng, RNG_IT_SEI);
                }
              else
                {
                  return rng_err(OS_IO_ERROR, OS_RNG_ERR_SEED_ERROR);
                }
            }
          else
            {
              os_result rec = stm32h7_rng_recover(st,
                                                  deadline,
                                                  diag,
                                                  &recover_budget);
              if (rec.code != OS_OK)
                {
                  return rec;
                }
              continue;
            }
        }

      /* 3. Non-blocking DRDY check (IMMEDIATE) / finite deadline check */
      if (deadline.monotonic_ns == 0u)
        {
          if (__HAL_RNG_GET_FLAG(&st->hrng, RNG_FLAG_DRDY) == RESET)
            {
              return rng_res(OS_BUSY);
            }
        }
      else if (stm32h7_rng_finite_expired(deadline))
        {
          return rng_res(OS_TIMEOUT);
        }

      /* 4. Official HAL word extraction */
      hal_rc = HAL_RNG_GenerateRandomNumber(&st->hrng, &word);
      if (hal_rc != HAL_OK)
        {
          uint32_t hal_err = HAL_RNG_GetError(&st->hrng);
          bool live_clk =
              (__HAL_RNG_GET_IT(&st->hrng, RNG_IT_CEI) != RESET) ||
              (__HAL_RNG_GET_FLAG(&st->hrng, RNG_FLAG_CECS) != RESET);
          bool live_seed =
              (__HAL_RNG_GET_IT(&st->hrng, RNG_IT_SEI) != RESET) ||
              (__HAL_RNG_GET_FLAG(&st->hrng, RNG_FLAG_SECS) != RESET);

          stm32h7_rng_zeroize_u32(&word);
          stm32h7_rng_zeroize_u32(&st->hrng.RandomNumber);
          __HAL_UNLOCK(&st->hrng);

          /* Check live CEI/CECS FIRST */
          if (live_clk || (hal_err & HAL_RNG_ERROR_CLOCK) != 0u)
            {
              if (diag != NULL)
                {
                  diag->clock_errors++;
                }
              return rng_err(OS_IO_ERROR, OS_RNG_ERR_CLOCK_ERROR);
            }

          /* Check live SEI/SECS & H7 HAL_RNG_ERROR_SEED / RECOVERSEED */
          if (live_seed || (hal_err & STM32H7_RNG_SEED_ERR_MASK) != 0u)
            {
              if (diag != NULL)
                {
                  diag->seed_errors++;
                }

              if (deadline.monotonic_ns == 0u)
                {
                  return rng_err(OS_IO_ERROR, OS_RNG_ERR_SEED_ERROR);
                }

              {
                os_result rec = stm32h7_rng_recover(st,
                                                    deadline,
                                                    diag,
                                                    &recover_budget);
                if (rec.code != OS_OK)
                  {
                    return rec;
                  }
                continue;
              }
            }

          /* Live HAL_RNG_GenerateRandomNumber returns HAL_ERROR (never
           * HAL_TIMEOUT) with hrng->ErrorCode == HAL_RNG_ERROR_TIMEOUT.
           * Route both into finite-deadline check + 5x2 ms stall watchdog.
           */
          if (hal_rc == HAL_TIMEOUT ||
              (hal_err & HAL_RNG_ERROR_TIMEOUT) != 0u)
            {
              if (stm32h7_rng_finite_expired(deadline))
                {
                  return rng_res(OS_TIMEOUT);
                }

              if (deadline.monotonic_ns == 0u)
                {
                  return rng_res(OS_BUSY);
                }

              stall_retries++;
              if (stall_retries >= STM32H7_RNG_MAX_STALL_RETRIES)
                {
                  return rng_err(OS_IO_ERROR, OS_RNG_ERR_HW_FAULT);
                }
              continue;
            }

          /* Recover handle if a prior IMMEDIATE seed error left State=BUSY */
          if ((hal_err & HAL_RNG_ERROR_BUSY) != 0u)
            {
              if (deadline.monotonic_ns == 0u)
                {
                  return rng_err(OS_IO_ERROR, OS_RNG_ERR_SEED_ERROR);
                }
              {
                os_result rec = stm32h7_rng_recover(st,
                                                    deadline,
                                                    diag,
                                                    &recover_budget);
                if (rec.code != OS_OK)
                  {
                    return rec;
                  }
                continue;
              }
            }

          return rng_err(OS_IO_ERROR, OS_RNG_ERR_HW_FAULT);
        }

      /* H1: post-read double check of CEIS/CECS and SEIS/SECS (crucial on H743) */
      if (__HAL_RNG_GET_IT(&st->hrng, RNG_IT_CEI) != RESET ||
          __HAL_RNG_GET_FLAG(&st->hrng, RNG_FLAG_CECS) != RESET)
        {
          stm32h7_rng_zeroize_u32(&word);
          stm32h7_rng_zeroize_u32(&st->hrng.RandomNumber);
          if (diag != NULL)
            {
              diag->clock_errors++;
            }
          return rng_err(OS_IO_ERROR, OS_RNG_ERR_CLOCK_ERROR);
        }

      if (__HAL_RNG_GET_IT(&st->hrng, RNG_IT_SEI) != RESET ||
          __HAL_RNG_GET_FLAG(&st->hrng, RNG_FLAG_SECS) != RESET)
        {
          stm32h7_rng_zeroize_u32(&word);
          stm32h7_rng_zeroize_u32(&st->hrng.RandomNumber);
          if (diag != NULL)
            {
              diag->seed_errors++;
            }

          if (deadline.monotonic_ns == 0u)
            {
              if (__HAL_RNG_GET_FLAG(&st->hrng, RNG_FLAG_SECS) == RESET)
                {
                  __HAL_RNG_CLEAR_IT(&st->hrng, RNG_IT_SEI);
                }
              return rng_err(OS_IO_ERROR, OS_RNG_ERR_SEED_ERROR);
            }

          {
            os_result rec = stm32h7_rng_recover(st,
                                                deadline,
                                                diag,
                                                &recover_budget);
            if (rec.code != OS_OK)
              {
                return rec;
              }
            continue;
          }
        }

      /* NIST SP800-90B RCT stuck-output guard (C = 3 identical 32-bit words) */
      if (st->has_prev_word && word == st->prev_word)
        {
          st->repeat_run++;
          if (st->repeat_run >= 2u)
            {
              stm32h7_rng_zeroize_u32(&word);
              stm32h7_rng_zeroize_u32(&st->hrng.RandomNumber);
              stm32h7_rng_zeroize_u32(&st->prev_word);
              st->has_prev_word = false;
              st->repeat_run    = 0u;
              return rng_err(OS_IO_ERROR, OS_RNG_ERR_HW_FAULT);
            }
        }
      else
        {
          st->prev_word     = word;
          st->has_prev_word = true;
          st->repeat_run    = 0u;
        }

      take = (len - off >= sizeof(word)) ? sizeof(word) : (len - off);
      memcpy(buf + off, &word, take);

      /* H8: immediately zeroize local word and HAL .bss cache */
      stm32h7_rng_zeroize_u32(&word);
      stm32h7_rng_zeroize_u32(&st->hrng.RandomNumber);

      off += take;
      stall_retries = 0u;
      recover_budget = 0u;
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
      uint32_t i;

      for (i = 0u; i < 2u; i++)
        {
          HAL_StatusTypeDef hal_rc =
              HAL_RNG_GenerateRandomNumber(&st->hrng, words[i]);
          if (hal_rc != HAL_OK)
            {
              bool clk_fault =
                  (__HAL_RNG_GET_IT(&st->hrng, RNG_IT_CEI) != RESET) ||
                  (__HAL_RNG_GET_FLAG(&st->hrng, RNG_FLAG_CECS) != RESET) ||
                  ((HAL_RNG_GetError(&st->hrng) & HAL_RNG_ERROR_CLOCK) != 0u);
              bool seed_fault =
                  (__HAL_RNG_GET_IT(&st->hrng, RNG_IT_SEI) != RESET) ||
                  (__HAL_RNG_GET_FLAG(&st->hrng, RNG_FLAG_SECS) != RESET) ||
                  ((HAL_RNG_GetError(&st->hrng) & STM32H7_RNG_SEED_ERR_MASK) != 0u);
              rc = clk_fault
                     ? rng_err(OS_IO_ERROR, OS_RNG_ERR_CLOCK_ERROR)
                     : (seed_fault
                          ? rng_err(OS_IO_ERROR, OS_RNG_ERR_SEED_ERROR)
                          : rng_err(OS_IO_ERROR, OS_RNG_ERR_HW_FAULT));
              break;
            }

          if (__HAL_RNG_GET_IT(&st->hrng, RNG_IT_CEI) != RESET ||
              __HAL_RNG_GET_FLAG(&st->hrng, RNG_FLAG_CECS) != RESET)
            {
              rc = rng_err(OS_IO_ERROR, OS_RNG_ERR_CLOCK_ERROR);
              break;
            }

          if (__HAL_RNG_GET_IT(&st->hrng, RNG_IT_SEI) != RESET ||
              __HAL_RNG_GET_FLAG(&st->hrng, RNG_FLAG_SECS) != RESET)
            {
              rc = rng_err(OS_IO_ERROR, OS_RNG_ERR_SEED_ERROR);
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
  st->cfg           = cfg;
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

OS_DRIVER_WITH_PRIV(stm32h7_rng_driver,
                    struct stm32h7_rng_driver_config,
                    stm32h7_rng_priv_storage,
                    stm32h7_rng_probe);
