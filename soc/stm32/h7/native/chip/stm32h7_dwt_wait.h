/* Chip-private bounded DWT cycle / deadline wait helper for masked-IRQ loops.
 *
 * Uses free-running Cortex-M7 DWT->CYCCNT when enabled (core_hz != 0 and
 * CoreDebug->DEMCR.TRCENA & DWT->CTRL.CYCCNTENA set) with wrap-safe 32-bit
 * delta and a stall guard that resets on every DWT->CYCCNT advance, falling
 * back to fallback_iters if DWT is disabled or core_hz == 0. On host builds
 * (!defined(__NuttX__)), combines os_typed_deadline_expired() with the
 * caller's iteration bound.
 */
#ifndef __MODULES_ST_STM32H7_CHIP_STM32H7_DWT_WAIT_H
#define __MODULES_ST_STM32H7_CHIP_STM32H7_DWT_WAIT_H

#include <nuttx/typed/types.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct stm32h7_dwt_wait_t
{
#if defined(__NuttX__)
  uint32_t start_cyccnt;
  uint32_t last_cyccnt;
  uint32_t limit_cyc;
  uint32_t stall_limit;
  uint32_t iters_rem;
  bool     use_dwt;
#else
  os_deadline deadline;
  uint32_t    iters_rem;
#endif
} stm32h7_dwt_wait_t;

static inline void stm32h7_dwt_wait_begin(stm32h7_dwt_wait_t *w,
                                          uint32_t core_hz,
                                          uint32_t timeout_us,
                                          uint32_t fallback_iters)
{
  if (w == NULL)
    {
      return;
    }

#if defined(__NuttX__)
  w->start_cyccnt = 0u;
  w->last_cyccnt  = 0u;
  w->limit_cyc    = 0u;
  w->stall_limit  = 0u;
  w->iters_rem    = (timeout_us == 0u) ? 0u : fallback_iters;
  w->use_dwt      = false;

#  if defined(CoreDebug) && defined(DWT) && \
      defined(CoreDebug_DEMCR_TRCENA_Msk) && defined(DWT_CTRL_CYCCNTENA_Msk)
  if (timeout_us != 0u && core_hz != 0u &&
      ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) != 0u) &&
      ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0u))
    {
      uint64_t cycles =
          ((uint64_t)timeout_us * (uint64_t)core_hz + UINT64_C(999999)) /
          UINT64_C(1000000);
      uint32_t now = DWT->CYCCNT;
      uint32_t stall = (fallback_iters > 0u) ? fallback_iters : UINT32_C(64);

      if (cycles > (uint64_t)INT32_MAX)
        {
          cycles = (uint64_t)INT32_MAX;
        }

      w->start_cyccnt = now;
      w->last_cyccnt  = now;
      w->limit_cyc    = (uint32_t)cycles;
      w->stall_limit  = stall;
      w->iters_rem    = stall;
      w->use_dwt      = true;
    }
#  else
  (void)core_hz;
#  endif
#else
  (void)core_hz;
  w->iters_rem = (timeout_us == 0u) ? 0u : fallback_iters;
  if (timeout_us == 0u)
    {
      w->deadline = OS_DEADLINE_IMMEDIATE;
    }
  else
    {
      uint64_t now_ns = os_typed_now_ns();
      uint64_t add_ns = (uint64_t)timeout_us * UINT64_C(1000);

      w->deadline.monotonic_ns =
          (now_ns < (UINT64_MAX - UINT64_C(1)) - add_ns)
            ? (now_ns + add_ns)
            : (UINT64_MAX - UINT64_C(1));
    }
#endif
}

static inline bool stm32h7_dwt_wait_expired(stm32h7_dwt_wait_t *w)
{
  if (w == NULL)
    {
      return true;
    }

#if defined(__NuttX__)
#  if defined(CoreDebug) && defined(DWT) && \
      defined(CoreDebug_DEMCR_TRCENA_Msk) && defined(DWT_CTRL_CYCCNTENA_Msk)
  if (w->use_dwt)
    {
      uint32_t now = DWT->CYCCNT;

      if ((uint32_t)(now - w->start_cyccnt) >= w->limit_cyc)
        {
          return true;
        }

      if (now != w->last_cyccnt)
        {
          w->last_cyccnt = now;
          w->iters_rem   = w->stall_limit;
          return false;
        }

      if (w->iters_rem == 0u)
        {
          return true;
        }

      w->iters_rem--;
      return false;
    }
#  endif

  if (w->iters_rem == 0u)
    {
      return true;
    }

  w->iters_rem--;
  return false;
#else
  if (os_typed_deadline_expired(w->deadline))
    {
      return true;
    }

  if (w->iters_rem == 0u)
    {
      return true;
    }

  w->iters_rem--;
  return false;
#endif
}

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_CHIP_STM32H7_DWT_WAIT_H */
