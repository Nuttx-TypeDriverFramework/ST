/* STM32H7 On-Chip Internal Flash MTD Backend Driver
 * (OS_FAMILY_MTD = 4u; ST HAL for cross-bank RWW, pure zero-callee leaf
 *  .ramfunc for same-bank erase/program).
 *
 * Life-Safety & Silicon Invariants:
 *   1. Layer 3 (probe) & Layer 4 (pre-unlock): NEVER trusts DTB geometry;
 *      always verifies cfg->{reg_base,sector_size,flash_word_bytes} against
 *      compile-time silicon constants and passes FLASH_SECTOR_SIZE & 32 B
 *      verbatim into stm32h7_internal_flash_geom.h with strong linker symbols
 *      __os_flash_base, __os_flash_end, __os_firmware_flash_start,
 *      __os_firmware_flash_end (non-weak) and Per-Bank physical windows.
 *      Dual-bank chips require OPTCR.SWAP_BANK == 0.
 *   2. Zero-MAX_N cross-instance overlap rejection via os_platform_device_at().
 *   3. 256-bit (32 B) ECC Flash Word discipline (VDD >= 2.7 V required for
 *      32-bit FLASH_VOLTAGE_RANGE_3 / FLASH_PSIZE_WORD parallelism):
 *      - Strict 32 B offset & length alignment (OS_ALIGNMENT_ERROR otherwise).
 *      - Blank check (all 0xFF) -> all-0xFF skip -> MANDATORY second D-Cache
 *        invalidation before program (evicting cache line allocated by
 *        blank-check read) -> _Alignas(32) SRAM st->fw_buf[32] staging ->
 *        Per-Bank Unlock/Lock -> UNCONDITIONAL post-lock D-Cache invalidation
 *        before status inspection -> 32 B memcmp readback verify.
 *   4. Same-bank operations execute pure zero-callee leaf __ramfunc__ helpers
 *      in AXI SRAM RWX under up_irq_save() (because ISRs and arm_doirq live in
 *      Internal Flash unless CONFIG_ARCH_RAMVECTORS=y). IRQ blackout lasts
 *      1-4 s for a 128 KB sector erase (bounded at 7000 ms); callers must size
 *      IWDG accordingly. Dual-bank RWW uses unlocked ST HAL paths.
 *   5. Module-level g_iflash_hw_sem (thread-owned, default SEM_PRIO_INHERIT,
 *      50 ms bounded-slice abortable lock) + g_iflash_bank_xip_count[2]
 *      cross-partition Per-Bank XIP lease arbitration guarded by leaf spinlock
 *      g_iflash_xip_lock.
 */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <nuttx/irq.h>
#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/mtd.h>
#include <nuttx/typed/backend/sync.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_internal_flash.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <syslog.h>

#include <stm32h7_boot_internal.h>
#include <stm32h7_cmsis.h>
#include "stm32h7_internal_flash_geom.h"

#ifndef CONFIG_ARCH_RAMFUNCS
#  error "stm32h7_internal_flash requires CONFIG_ARCH_RAMFUNCS=y for same-bank RAMFUNC execution"
#endif

#if defined(__arm__) && defined(__NuttX__)
#  define STM32H7_IFLASH_RAMFUNC \
     __attribute__((section(".ramfunc"), long_call, noinline, no_instrument_function))
#else
#  define STM32H7_IFLASH_RAMFUNC __attribute__((noinline))
#endif

/* Compile-time silicon constants (never overridden by untrusted DTB) */
#define STM32H7_IFLASH_SECTOR_BYTES             ((uint32_t)FLASH_SECTOR_SIZE)
#define STM32H7_IFLASH_WORD_BYTES               ((uint32_t)(FLASH_NB_32BITWORD_IN_FLASHWORD * 4u))
#define STM32H7_IFLASH_LOCK_SLICE_MS            UINT32_C(50)
#define STM32H7_IFLASH_READ_CHUNK               UINT32_C(4096)
#define STM32H7_IFLASH_DCACHE_PROMOTE_BYTES     UINT32_C(32768)
/* < 7.809 s 32-bit DWT->CYCCNT wrap period at 550 MHz */
#define STM32H7_IFLASH_SAME_BANK_MAX_TIMEOUT_MS UINT32_C(7000)

#define STM32H7_IFLASH_SR_ERR_MASK \
  (FLASH_SR_WRPERR | FLASH_SR_PGSERR | FLASH_SR_STRBERR | FLASH_SR_INCERR | \
   FLASH_SR_OPERR  | FLASH_SR_RDPERR | FLASH_SR_RDSERR  | FLASH_SR_SNECCERR | \
   FLASH_SR_DBECCERR | FLASH_SR_CRCRDERR)

#define STM32H7_IFLASH_CCR_CLR_MASK \
  (FLASH_CCR_CLR_EOP     | FLASH_CCR_CLR_WRPERR   | FLASH_CCR_CLR_PGSERR  | \
   FLASH_CCR_CLR_STRBERR | FLASH_CCR_CLR_INCERR   | FLASH_CCR_CLR_OPERR   | \
   FLASH_CCR_CLR_RDPERR  | FLASH_CCR_CLR_RDSERR   | FLASH_CCR_CLR_SNECCERR | \
   FLASH_CCR_CLR_DBECCERR | FLASH_CCR_CLR_CRCRDERR)

_Static_assert(STM32H7_IFLASH_WORD_BYTES == 32u,
               "STM32H7 ECC Flash Word must be 32 bytes (256-bit)");
_Static_assert(STM32H7_DCACHE_LINE_BYTES == 32u,
               "STM32H7 D-Cache line must be 32 bytes");

#if defined(DUAL_BANK)
#  define STM32H7_IFLASH_IS_DUAL_BANK true
#  define STM32H7_IFLASH_BANK2_BASE   ((uint64_t)FLASH_BANK2_BASE)
#else
#  define STM32H7_IFLASH_IS_DUAL_BANK false
#  define STM32H7_IFLASH_BANK2_BASE   UINT64_C(0)
#endif

/* Strong (non-weak) linker boundary symbols from generated firmware_layout.ld.
 * Missing firmware_layout.ld fails link rather than degrading safety to 0.
 */
extern const uint8_t __os_flash_base[];
extern const uint8_t __os_flash_end[];
extern const uint8_t __os_firmware_flash_start[];
extern const uint8_t __os_firmware_flash_end[];

#define IFLASH_RES(c)    ((os_result){ (c), OS_DOMAIN_STORAGE, 0u, 0u })
#define IFLASH_ERR(c, d) ((os_result){ (c), OS_DOMAIN_STORAGE, 0u, (uint16_t)(d) })

typedef struct stm32h7_internal_flash_state
{
  _Alignas(32) uint8_t fw_buf[STM32H7_IFLASH_WORD_BYTES];
  os_mtd_info          info;
  os_mtd_backend       backend;
  uintptr_t            region_base;
  uint32_t             region_size;
  uint8_t              xip_bank_mask; /* Non-zero iff an XIP lease is held */
  bool                 allow_xip_execute;
  volatile bool        abort_requested;
} stm32h7_internal_flash_state;

typedef struct iflash_bank_op
{
  uint32_t bank_index;
  uint32_t sector_index;
  uint32_t hal_bank;
  bool     same_bank;
} iflash_bank_op;

typedef struct iflash_ram_timing
{
  uint64_t elapsed_cyc;
  uint32_t start_cyccnt;
  uint32_t end_cyccnt;
  bool     dwt_used;
} iflash_ram_timing;

_Static_assert(sizeof(stm32h7_internal_flash_state) <=
               sizeof(stm32h7_internal_flash_priv_storage),
               "stm32h7_internal_flash_priv_storage too small");
_Static_assert(_Alignof(stm32h7_internal_flash_state) <=
               _Alignof(stm32h7_internal_flash_priv_storage),
               "stm32h7_internal_flash_priv_storage alignment insufficient");

/* Module-level cross-partition Flash hardware mutex (SEM_PRIO_INHERIT) &
 * Per-Bank XIP lease counters.
 * Lock hierarchy: g_iflash_hw_sem -> g_iflash_xip_lock (strict leaf spinlock).
 */
static sem_t      g_iflash_hw_sem;
static bool       g_iflash_hw_sem_init = false;
static spinlock_t g_iflash_xip_lock = SP_UNLOCKED;
static uint32_t   g_iflash_bank_xip_count[2] = { 0u, 0u };

static inline stm32h7_internal_flash_state *iflash_from_backend(os_mtd_backend *hw)
{
  return OS_CONTAINER_OF(hw, stm32h7_internal_flash_state, backend);
}

static inline bool iflash_abort_is_set(const stm32h7_internal_flash_state *st)
{
  os_mtd_port *owner = __atomic_load_n(&st->backend.owner, __ATOMIC_ACQUIRE);

  return __atomic_load_n(&st->abort_requested, __ATOMIC_ACQUIRE) ||
         (owner != NULL && os_mtd_backend_is_closing(owner));
}

static inline void iflash_invalidate_dcache_range(uintptr_t start,
                                                  uintptr_t end)
{
  if (end <= start)
    {
      return;
    }

  if ((end - start) >= (uintptr_t)STM32H7_IFLASH_DCACHE_PROMOTE_BYTES)
    {
      /* Set/way clean+invalidate avoids multi-thousand DCIMVAC loops and
       * NEVER uses bare up_invalidate_dcache_all() (which discards dirty RAM).
       */
      up_flush_dcache_all();
    }
  else
    {
      up_invalidate_dcache(start, end);
    }
}

static inline bool iflash_finite_deadline_expired(os_deadline deadline)
{
  return deadline.monotonic_ns != 0u &&
         deadline.monotonic_ns != UINT64_MAX &&
         os_typed_now_ns() >= deadline.monotonic_ns;
}

typedef struct iflash_op_deadline
{
  os_deadline deadline;
  uint32_t    start_tick_ms;
  uint32_t    budget_ms;
  bool        has_tick_budget;
} iflash_op_deadline;

static void iflash_op_deadline_begin(iflash_op_deadline *d,
                                     os_deadline deadline)
{
  d->deadline        = deadline;
  d->start_tick_ms   = 0u;
  d->budget_ms       = 0u;
  d->has_tick_budget = false;

  if (deadline.monotonic_ns != 0u && deadline.monotonic_ns != UINT64_MAX)
    {
      uint64_t now_ns = os_typed_now_ns();
      uint64_t rem_ms = 0u;

      if (deadline.monotonic_ns > now_ns)
        {
          rem_ms = (deadline.monotonic_ns - now_ns + UINT64_C(999999)) /
                   UINT64_C(1000000);
        }

      if (rem_ms <= (uint64_t)(UINT32_MAX / 2u))
        {
          d->start_tick_ms   = HAL_GetTick();
          d->budget_ms       = (uint32_t)rem_ms;
          d->has_tick_budget = true;
        }
    }
}

static bool iflash_op_deadline_expired(const iflash_op_deadline *d)
{
  if (d->has_tick_budget &&
      (uint32_t)(HAL_GetTick() - d->start_tick_ms) >= d->budget_ms)
    {
      return true;
    }

  return iflash_finite_deadline_expired(d->deadline);
}

static os_result iflash_map_geom_err(stm32h7_iflash_geom_err err)
{
  switch (err)
    {
      case STM32H7_IFLASH_GEOM_OK:
        return OS_RESULT_OK;
      case STM32H7_IFLASH_GEOM_OUT_OF_FLASH:
        return IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
      case STM32H7_IFLASH_GEOM_SECTOR0_BANNED:
        return IFLASH_ERR(OS_PERMISSION_DENIED, STM32H7_IFLASH_ERR_SECTOR0_BANNED);
      case STM32H7_IFLASH_GEOM_FW_BOUNDS:
        return IFLASH_ERR(OS_CONFIG_CONFLICT, STM32H7_IFLASH_ERR_FW_BOUNDS);
      case STM32H7_IFLASH_GEOM_FW_OVERLAP:
        return IFLASH_ERR(OS_PERMISSION_DENIED, STM32H7_IFLASH_ERR_FW_OVERLAP);
      case STM32H7_IFLASH_GEOM_BAD_ARGS:
      default:
        return IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_BAD_GEOM);
    }
}

static os_result iflash_map_hal_status(HAL_StatusTypeDef status,
                                       stm32h7_iflash_err_detail detail)
{
  if (status == HAL_TIMEOUT)
    {
      return IFLASH_ERR(OS_TIMEOUT, detail);
    }

  if (status == HAL_BUSY)
    {
      return IFLASH_ERR(OS_BUSY, detail);
    }

  return IFLASH_ERR(OS_IO_ERROR, detail);
}

static os_result iflash_validate_span_live(uint64_t region_base,
                                           uint64_t region_size)
{
  stm32h7_iflash_geom_err gerr;

  gerr = stm32h7_iflash_validate_region(
      STM32H7_IFLASH_IS_DUAL_BANK,
      (uint64_t)FLASH_BANK1_BASE,
      STM32H7_IFLASH_BANK2_BASE,
      (uint64_t)FLASH_BANK_SIZE,
      (uint64_t)(uintptr_t)__os_flash_base,
      (uint64_t)(uintptr_t)__os_flash_end,
      STM32H7_IFLASH_SECTOR_BYTES,
      (uint64_t)(uintptr_t)__os_firmware_flash_start,
      (uint64_t)(uintptr_t)__os_firmware_flash_end,
      region_base,
      region_size);

  return iflash_map_geom_err(gerr);
}

static bool iflash_is_same_bank_addr(uint64_t addr)
{
  return stm32h7_iflash_addr_is_same_bank_as_fw(
      STM32H7_IFLASH_IS_DUAL_BANK,
      (uint64_t)FLASH_BANK1_BASE,
      STM32H7_IFLASH_BANK2_BASE,
      (uint64_t)FLASH_BANK_SIZE,
      (uint64_t)(uintptr_t)__os_firmware_flash_start,
      (uint64_t)(uintptr_t)__os_firmware_flash_end,
      addr);
}

/* 50 ms bounded-slice lock acquisition so abort(), session close, & deadline
 * cancel promptly even while another partition holds g_iflash_hw_sem.
 */
static os_result iflash_lock_hw(stm32h7_internal_flash_state *st,
                                os_deadline deadline)
{
  if (!g_iflash_hw_sem_init)
    {
      return IFLASH_RES(OS_UNAVAILABLE);
    }

  if (iflash_abort_is_set(st))
    {
      return IFLASH_RES(OS_CANCELLED);
    }

  if (deadline.monotonic_ns == 0u)
    {
      os_result imm = os_typed_sem_wait_deadline(&g_iflash_hw_sem,
                                                 OS_DEADLINE_IMMEDIATE,
                                                 OS_DOMAIN_STORAGE);
      if (imm.code == OS_OK && iflash_abort_is_set(st))
        {
          (void)nxsem_post(&g_iflash_hw_sem);
          return IFLASH_RES(OS_CANCELLED);
        }

      return imm;
    }

  for (;;)
    {
      os_deadline slice;
      os_result res;

      if (iflash_abort_is_set(st))
        {
          return IFLASH_RES(OS_CANCELLED);
        }

      if (os_typed_deadline_expired(deadline))
        {
          return IFLASH_RES(OS_TIMEOUT);
        }

      slice = OS_DEADLINE_MS(STM32H7_IFLASH_LOCK_SLICE_MS);
      if (deadline.monotonic_ns != UINT64_MAX &&
          deadline.monotonic_ns < slice.monotonic_ns)
        {
          slice = deadline;
        }

      res = os_typed_sem_wait_deadline(&g_iflash_hw_sem,
                                       slice,
                                       OS_DOMAIN_STORAGE);
      if (res.code == OS_OK)
        {
          if (iflash_abort_is_set(st))
            {
              (void)nxsem_post(&g_iflash_hw_sem);
              return IFLASH_RES(OS_CANCELLED);
            }

          return OS_RESULT_OK;
        }

      if (res.code != OS_TIMEOUT)
        {
          return res;
        }
    }
}

static inline void iflash_unlock_hw(void)
{
  (void)nxsem_post(&g_iflash_hw_sem);
}

/* Non-blocking atomic XIP lease release used by xip_exit() and close(). */
static void iflash_release_xip_lease_unconditional(stm32h7_internal_flash_state *st)
{
  irqstate_t flags;

  if (st == NULL)
    {
      return;
    }

  flags = spin_lock_irqsave(&g_iflash_xip_lock);
  if (st->xip_bank_mask != 0u)
    {
      if ((st->xip_bank_mask & 1u) != 0u && g_iflash_bank_xip_count[0] > 0u)
        {
          g_iflash_bank_xip_count[0]--;
        }

      if ((st->xip_bank_mask & 2u) != 0u && g_iflash_bank_xip_count[1] > 0u)
        {
          g_iflash_bank_xip_count[1]--;
        }

      st->xip_bank_mask = 0u;
    }
  spin_unlock_irqrestore(&g_iflash_xip_lock, flags);
}

static bool iflash_bank_has_xip_lease(uint32_t bank_index)
{
  irqstate_t flags;
  bool busy;

  flags = spin_lock_irqsave(&g_iflash_xip_lock);
  busy = (g_iflash_bank_xip_count[bank_index - 1u] != 0u);
  spin_unlock_irqrestore(&g_iflash_xip_lock, flags);
  return busy;
}

static uint8_t iflash_compute_region_bank_mask(uintptr_t region_base,
                                               uint32_t region_size)
{
  uint64_t addr;
  uint64_t end = (uint64_t)region_base + (uint64_t)region_size;
  uint8_t mask = 0u;

  for (addr = (uint64_t)region_base;
       addr < end;
       addr += (uint64_t)STM32H7_IFLASH_SECTOR_BYTES)
    {
      uint32_t bank_idx   = 0u;
      uint32_t sector_idx = 0u;

      if (stm32h7_iflash_addr_to_bank_sector(
              STM32H7_IFLASH_IS_DUAL_BANK,
              (uint64_t)FLASH_BANK1_BASE,
              STM32H7_IFLASH_BANK2_BASE,
              (uint64_t)FLASH_BANK_SIZE,
              STM32H7_IFLASH_SECTOR_BYTES,
              addr,
              &bank_idx,
              &sector_idx))
        {
          if (bank_idx == 1u)
            {
              mask |= 1u;
            }
#if defined(DUAL_BANK)
          else if (bank_idx == 2u)
            {
              mask |= 2u;
            }
#endif
        }
    }

  return mask;
}

static HAL_StatusTypeDef iflash_unlock_bank(uint32_t bank_index)
{
  if (bank_index == 1u)
    {
      return HAL_FLASHEx_Unlock_Bank1();
    }
#if defined(DUAL_BANK)
  if (bank_index == 2u)
    {
      return HAL_FLASHEx_Unlock_Bank2();
    }
#endif
  return HAL_ERROR;
}

static void iflash_lock_bank(uint32_t bank_index)
{
  if (bank_index == 1u)
    {
      (void)HAL_FLASHEx_Lock_Bank1();
    }
#if defined(DUAL_BANK)
  else if (bank_index == 2u)
    {
      (void)HAL_FLASHEx_Lock_Bank2();
    }
#endif
}

static void iflash_clear_bank_flags(uint32_t bank_index)
{
  if (bank_index == 1u)
    {
      __HAL_FLASH_CLEAR_FLAG_BANK1(FLASH_FLAG_EOP_BANK1 |
                                   FLASH_FLAG_ALL_ERRORS_BANK1);
    }
#if defined(DUAL_BANK)
  else if (bank_index == 2u)
    {
      __HAL_FLASH_CLEAR_FLAG_BANK2(FLASH_FLAG_EOP_BANK2 |
                                   FLASH_FLAG_ALL_ERRORS_BANK2);
    }
#endif
}

static uint32_t iflash_hal_bank_id(uint32_t bank_index)
{
  if (bank_index == 1u)
    {
      return FLASH_BANK_1;
    }
#if defined(DUAL_BANK)
  if (bank_index == 2u)
    {
      return FLASH_BANK_2;
    }
#endif
  return 0u;
}

/* Shared Layer-4 pre-unlock bank/sector/XIP validation for erase & program. */
static os_result iflash_prepare_bank_op(uint64_t target_addr,
                                        uint64_t sector_addr,
                                        iflash_bank_op *out)
{
  uint32_t bank_index   = 0u;
  uint32_t sector_index = 0u;
  uint32_t hal_bank;

  OS_TRY(iflash_validate_span_live(sector_addr, STM32H7_IFLASH_SECTOR_BYTES));

  if (!stm32h7_iflash_addr_to_bank_sector(
          STM32H7_IFLASH_IS_DUAL_BANK,
          (uint64_t)FLASH_BANK1_BASE,
          STM32H7_IFLASH_BANK2_BASE,
          (uint64_t)FLASH_BANK_SIZE,
          STM32H7_IFLASH_SECTOR_BYTES,
          target_addr,
          &bank_index,
          &sector_index))
    {
      return IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
    }

  hal_bank = iflash_hal_bank_id(bank_index);
  if (hal_bank == 0u)
    {
      return IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
    }

  if (iflash_bank_has_xip_lease(bank_index))
    {
      return IFLASH_ERR(OS_BUSY, STM32H7_IFLASH_ERR_BANK_XIP_BUSY);
    }

  out->bank_index   = bank_index;
  out->sector_index = sector_index;
  out->hal_bank     = hal_bank;
  out->same_bank    = iflash_is_same_bank_addr(target_addr);
  return OS_RESULT_OK;
}

static void iflash_compute_ram_budget(uint64_t *out_limit_cyc,
                                      uint32_t *out_fallback_iters)
{
  uint32_t core_hz = stm32h7_variant_core_clock_hz();
  uint32_t fallback;

  if (core_hz < 1000u)
    {
      core_hz = UINT32_C(64000000);
    }

  *out_limit_cyc =
      ((uint64_t)core_hz * (uint64_t)STM32H7_IFLASH_SAME_BANK_MAX_TIMEOUT_MS) /
      UINT64_C(1000);

  /* Conservative fallback (~14 cyc/iter -> ~7 s at core_hz when DWT is off). */
  fallback = (core_hz / 1000u) * 500u;
  *out_fallback_iters = (fallback > 0u) ? fallback : 1u;
}

/* Forced-inline poll helper exclusively for pure zero-callee .ramfunc leaves. */
static __attribute__((always_inline, no_instrument_function)) inline bool
iflash_ram_wait_idle(const volatile uint32_t *sr,
                     uint64_t limit_cyc,
                     uint32_t fallback_iters,
                     iflash_ram_timing *out_t)
{
  bool dwt_ok =
      ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) != 0u) &&
      ((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0u);

  out_t->elapsed_cyc  = 0u;
  out_t->start_cyccnt = 0u;
  out_t->end_cyccnt   = 0u;
  out_t->dwt_used     = dwt_ok;

  if (dwt_ok)
    {
      uint32_t start = DWT->CYCCNT;
      uint32_t prev  = start;
      uint64_t elapsed = 0u;
      bool timed_out = false;

      while ((READ_REG(*sr) & (FLASH_SR_BSY | FLASH_SR_QW)) != 0u)
        {
          uint32_t now = DWT->CYCCNT;
          elapsed += (uint32_t)(now - prev);
          prev = now;
          if (elapsed >= limit_cyc)
            {
              timed_out = (READ_REG(*sr) & (FLASH_SR_BSY | FLASH_SR_QW)) != 0u;
              break;
            }
        }

      {
        uint32_t end = DWT->CYCCNT;
        elapsed += (uint32_t)(end - prev);
        out_t->start_cyccnt = start;
        out_t->end_cyccnt   = end;
        out_t->elapsed_cyc  = elapsed;
      }
      return !timed_out;
    }

  {
    volatile uint32_t rem = fallback_iters;
    while ((READ_REG(*sr) & (FLASH_SR_BSY | FLASH_SR_QW)) != 0u)
      {
        uint32_t cur = rem;
        if (cur == 0u)
          {
            return (READ_REG(*sr) & (FLASH_SR_BSY | FLASH_SR_QW)) == 0u;
          }
        rem = cur - 1u;
      }
  }
  return true;
}

#if defined(__arm__) && defined(__NuttX__)
/* Pure zero-callee inline SCB->AIRCR SYSRESETREQ for stuck same-bank Flash.
 * Never calls Flash-resident __NVIC_SystemReset() and never returns into Flash
 * while (FLASH_SR_BSY | FLASH_SR_QW) != 0u.
 */
static __attribute__((always_inline, no_instrument_function, noreturn))
inline void iflash_ram_system_reset(void)
{
  __DSB();
  SCB->AIRCR = (UINT32_C(0x5FA) << SCB_AIRCR_VECTKEY_Pos) |
               (SCB->AIRCR & SCB_AIRCR_PRIGROUP_Msk) |
               SCB_AIRCR_SYSRESETREQ_Msk;
  __DSB();
  for (;;)
    {
      __NOP();
    }
}
#endif

static __attribute__((always_inline, no_instrument_function)) inline void
iflash_ram_combine_timing(const iflash_ram_timing *entry_t,
                          const iflash_ram_timing *post_t,
                          iflash_ram_timing *out_t)
{
  if (entry_t->dwt_used && post_t->dwt_used)
    {
      out_t->start_cyccnt = entry_t->start_cyccnt;
      out_t->end_cyccnt   = post_t->end_cyccnt;
      out_t->elapsed_cyc  = entry_t->elapsed_cyc +
          (uint64_t)(uint32_t)(post_t->start_cyccnt - entry_t->end_cyccnt) +
          post_t->elapsed_cyc;
      out_t->dwt_used     = true;
    }
  else
    {
      out_t->start_cyccnt = 0u;
      out_t->end_cyccnt   = 0u;
      out_t->elapsed_cyc  = 0u;
      out_t->dwt_used     = false;
    }
}

/* Pure zero-callee leaf RAMFUNC for same-bank sector erase.
 * Direct FLASH register access is unavoidable because ST HAL_FLASHEx_Erase()
 * resides in Internal Flash .text (RM0468 §4.3.9 / RM0433 §4.3.9).
 * Requires VDD >= 2.7 V for 32-bit FLASH_VOLTAGE_RANGE_3 parallelism.
 */
static STM32H7_IFLASH_RAMFUNC HAL_StatusTypeDef iflash_same_bank_erase_ram(
    uint32_t bank_index,
    uint32_t sector_index,
    uint64_t limit_cyc,
    uint32_t fallback_iters,
    uint32_t *out_sr_err,
    iflash_ram_timing *out_t)
{
  volatile uint32_t *cr  = &FLASH->CR1;
  volatile uint32_t *sr  = &FLASH->SR1;
  volatile uint32_t *ccr = &FLASH->CCR1;
  iflash_ram_timing entry_t;
  iflash_ram_timing post_t;
  uint32_t sr_err;
  bool idle_ok;

#if defined(DUAL_BANK)
  if (bank_index == 2u)
    {
      cr  = &FLASH->CR2;
      sr  = &FLASH->SR2;
      ccr = &FLASH->CCR2;
    }
#else
  (void)bank_index;
#endif

  if (!iflash_ram_wait_idle(sr, limit_cyc, fallback_iters, &entry_t))
    {
#if defined(__arm__) && defined(__NuttX__)
      iflash_ram_system_reset();
#else
      out_t->elapsed_cyc  = entry_t.elapsed_cyc;
      out_t->start_cyccnt = entry_t.start_cyccnt;
      out_t->end_cyccnt   = entry_t.end_cyccnt;
      out_t->dwt_used     = entry_t.dwt_used;
      *out_sr_err = 0u;
      return HAL_BUSY;
#endif
    }

  WRITE_REG(*ccr, STM32H7_IFLASH_CCR_CLR_MASK);
#if defined(FLASH_CR_PSIZE)
  MODIFY_REG(*cr, FLASH_CR_PSIZE, FLASH_VOLTAGE_RANGE_3);
#endif
  MODIFY_REG(*cr, FLASH_CR_SNB,
             (sector_index << FLASH_CR_SNB_Pos) & FLASH_CR_SNB);
  SET_BIT(*cr, FLASH_CR_SER);
  SET_BIT(*cr, FLASH_CR_START);
  __DSB();

  idle_ok = iflash_ram_wait_idle(sr, limit_cyc, fallback_iters, &post_t);
  iflash_ram_combine_timing(&entry_t, &post_t, out_t);

  if (!idle_ok && (READ_REG(*sr) & (FLASH_SR_BSY | FLASH_SR_QW)) != 0u)
    {
#if defined(__arm__) && defined(__NuttX__)
      iflash_ram_system_reset();
#endif
    }

  sr_err = READ_REG(*sr) & STM32H7_IFLASH_SR_ERR_MASK;
  CLEAR_BIT(*cr, FLASH_CR_SER | FLASH_CR_SNB);
  WRITE_REG(*ccr, STM32H7_IFLASH_CCR_CLR_MASK);
  __DSB();

  *out_sr_err = sr_err;
  if (!idle_ok)
    {
      return HAL_TIMEOUT;
    }

  return (sr_err != 0u) ? HAL_ERROR : HAL_OK;
}

/* Pure zero-callee leaf RAMFUNC for same-bank 256-bit Flash Word program.
 * Direct FLASH register access + explicit 8x volatile u32 stores prevent any
 * jump into Flash-resident HAL_FLASH_Program() or compiler memcpy() libcall.
 */
static STM32H7_IFLASH_RAMFUNC HAL_StatusTypeDef iflash_same_bank_program_ram(
    uint32_t bank_index,
    uintptr_t phys_addr,
    const uint32_t *src_words,
    uint64_t limit_cyc,
    uint32_t fallback_iters,
    uint32_t *out_sr_err,
    iflash_ram_timing *out_t)
{
  volatile uint32_t *cr  = &FLASH->CR1;
  volatile uint32_t *sr  = &FLASH->SR1;
  volatile uint32_t *ccr = &FLASH->CCR1;
  volatile uint32_t *dst = (volatile uint32_t *)phys_addr;
  const volatile uint32_t *src = (const volatile uint32_t *)src_words;
  iflash_ram_timing entry_t;
  iflash_ram_timing post_t;
  uint32_t w;
  uint32_t sr_err;
  bool idle_ok;

#if defined(DUAL_BANK)
  if (bank_index == 2u)
    {
      cr  = &FLASH->CR2;
      sr  = &FLASH->SR2;
      ccr = &FLASH->CCR2;
    }
#else
  (void)bank_index;
#endif

  if (!iflash_ram_wait_idle(sr, limit_cyc, fallback_iters, &entry_t))
    {
#if defined(__arm__) && defined(__NuttX__)
      iflash_ram_system_reset();
#else
      out_t->elapsed_cyc  = entry_t.elapsed_cyc;
      out_t->start_cyccnt = entry_t.start_cyccnt;
      out_t->end_cyccnt   = entry_t.end_cyccnt;
      out_t->dwt_used     = entry_t.dwt_used;
      *out_sr_err = 0u;
      return HAL_BUSY;
#endif
    }

  WRITE_REG(*ccr, STM32H7_IFLASH_CCR_CLR_MASK);
  SET_BIT(*cr, FLASH_CR_PG);
  __ISB();
  __DSB();

  for (w = 0u; w < 8u; w++)
    {
      dst[w] = src[w];
      __asm__ volatile ("" ::: "memory");
    }

  __ISB();
  __DSB();

  idle_ok = iflash_ram_wait_idle(sr, limit_cyc, fallback_iters, &post_t);
  iflash_ram_combine_timing(&entry_t, &post_t, out_t);

  if (!idle_ok && (READ_REG(*sr) & (FLASH_SR_BSY | FLASH_SR_QW)) != 0u)
    {
#if defined(__arm__) && defined(__NuttX__)
      iflash_ram_system_reset();
#endif
    }

  sr_err = READ_REG(*sr) & STM32H7_IFLASH_SR_ERR_MASK;
  CLEAR_BIT(*cr, FLASH_CR_PG);
  WRITE_REG(*ccr, STM32H7_IFLASH_CCR_CLR_MASK);
  __DSB();

  *out_sr_err = sr_err;
  if (!idle_ok)
    {
      return HAL_TIMEOUT;
    }

  return (sr_err != 0u) ? HAL_ERROR : HAL_OK;
}

/* Isolated noinline helper keeps FLASH_EraseInitTypeDef frame <= 128 B */
static __attribute__((noinline)) os_result iflash_erase_one_sector(
    stm32h7_internal_flash_state *st,
    uint64_t sector_addr)
{
  iflash_bank_op op;
  uint32_t sector_error = 0u;
  uint32_t err_bits = 0u;
  HAL_StatusTypeDef status;

  OS_TRY(iflash_prepare_bank_op(sector_addr, sector_addr, &op));

  /* Never read target sector before erase (self-heals any prior DBECCERR). */
  iflash_invalidate_dcache_range((uintptr_t)sector_addr,
                                 (uintptr_t)sector_addr +
                                 (uintptr_t)STM32H7_IFLASH_SECTOR_BYTES);
  __DSB();

  if (iflash_unlock_bank(op.bank_index) != HAL_OK)
    {
      return IFLASH_ERR(OS_IO_ERROR, STM32H7_IFLASH_ERR_UNLOCK_FAILED);
    }

  iflash_clear_bank_flags(op.bank_index);

  if (op.same_bank)
    {
      uint64_t limit_cyc = 0u;
      uint32_t fallback_iters = 0u;
      iflash_ram_timing timing;
#if defined(__arm__) && defined(__NuttX__)
      uint32_t primask;
#else
      irqstate_t flags;
#endif

      memset(&timing, 0, sizeof(timing));
      iflash_compute_ram_budget(&limit_cyc, &fallback_iters);
      /* Flush prior cycles into g_hal_last_cyccnt before masking IRQs. */
      (void)HAL_GetTick();
#if defined(__arm__) && defined(__NuttX__)
      primask = __get_PRIMASK();
      __disable_irq();
      __DSB();
      __ISB();
#else
      flags = up_irq_save();
#endif
      status = iflash_same_bank_erase_ram(op.bank_index, op.sector_index,
                                          limit_cyc, fallback_iters,
                                          &err_bits, &timing);
      if (timing.dwt_used)
        {
          stm32h7_tick_advance_cycles(timing.start_cyccnt,
                                      timing.end_cyccnt,
                                      timing.elapsed_cyc);
        }
#if defined(__arm__) && defined(__NuttX__)
      __set_PRIMASK(primask);
      __DSB();
      __ISB();
#else
      up_irq_restore(flags);
#endif
    }
  else
    {
      FLASH_EraseInitTypeDef erase_init;

      memset(&erase_init, 0, sizeof(erase_init));
      erase_init.TypeErase    = FLASH_TYPEERASE_SECTORS;
      erase_init.Banks        = op.hal_bank;
      erase_init.Sector       = op.sector_index;
      erase_init.NbSectors    = 1u;
#if defined(FLASH_CR_PSIZE)
      /* Requires VDD >= 2.7 V (32-bit Flash erase parallelism). */
      erase_init.VoltageRange = FLASH_VOLTAGE_RANGE_3;
#endif
      status = HAL_FLASHEx_Erase(&erase_init, &sector_error);
      if (status != HAL_OK)
        {
          err_bits = HAL_FLASH_GetError();
        }
    }

  iflash_lock_bank(op.bank_index);

  /* Unconditional post-lock D-Cache (and optional I-Cache) invalidation
   * BEFORE inspecting status, covering both HAL_OK and error/timeout paths.
   */
  iflash_invalidate_dcache_range((uintptr_t)sector_addr,
                                 (uintptr_t)sector_addr +
                                 (uintptr_t)STM32H7_IFLASH_SECTOR_BYTES);
  if (st->allow_xip_execute)
    {
      up_invalidate_icache_all();
    }

  __DSB();
  __ISB();

  if (status != HAL_OK)
    {
      syslog(LOG_ERR,
             "stm32h7_internal_flash: erase failed bank=%lu sector=%lu "
             "addr=0x%08lx status=%d err=0x%08lx sec_err=0x%08lx\n",
             (unsigned long)op.bank_index,
             (unsigned long)op.sector_index,
             (unsigned long)sector_addr,
             (int)status,
             (unsigned long)err_bits,
             (unsigned long)sector_error);
      return iflash_map_hal_status(status, STM32H7_IFLASH_ERR_ERASE_HAL);
    }

  return OS_RESULT_OK;
}

/* Isolated noinline helper keeps per-word program stack frame <= 128 B */
static __attribute__((noinline)) os_result iflash_program_one_word(
    stm32h7_internal_flash_state *st,
    uint64_t phys_addr,
    const uint8_t *src)
{
  uint64_t sector_addr =
      phys_addr & ~((uint64_t)STM32H7_IFLASH_SECTOR_BYTES - 1u);
  iflash_bank_op op;
  uint32_t err_bits = 0u;
  HAL_StatusTypeDef status;

  OS_TRY(iflash_prepare_bank_op(phys_addr, sector_addr, &op));

  /* Stage caller payload into 32 B aligned SRAM buffer (safe for unaligned,
   * DTCM, and Flash .rodata sources such as embedded default_dtb).
   */
  memcpy(st->fw_buf, src, STM32H7_IFLASH_WORD_BYTES);

  /* 1st pre-program D-Cache invalidation before blank-check read */
  iflash_invalidate_dcache_range((uintptr_t)phys_addr,
                                 (uintptr_t)phys_addr +
                                 (uintptr_t)STM32H7_IFLASH_WORD_BYTES);
  __DSB();

  if (!stm32h7_iflash_is_erased_word((const uint8_t *)(uintptr_t)phys_addr,
                                     STM32H7_IFLASH_WORD_BYTES))
    {
      return IFLASH_ERR(OS_IO_ERROR, STM32H7_IFLASH_ERR_NOT_ERASED);
    }

  /* All-0xFF payload onto erased word: skip hardware program (zero wear/ECC) */
  if (stm32h7_iflash_is_erased_word(st->fw_buf, STM32H7_IFLASH_WORD_BYTES))
    {
      return OS_RESULT_OK;
    }

  /* 2nd pre-program D-Cache invalidation (MANDATORY): evicts the cache line
   * allocated into Write-Through L1 D-Cache by the blank-check read above.
   */
  iflash_invalidate_dcache_range((uintptr_t)phys_addr,
                                 (uintptr_t)phys_addr +
                                 (uintptr_t)STM32H7_IFLASH_WORD_BYTES);
  __DSB();

  if (iflash_unlock_bank(op.bank_index) != HAL_OK)
    {
      return IFLASH_ERR(OS_IO_ERROR, STM32H7_IFLASH_ERR_UNLOCK_FAILED);
    }

#if defined(FLASH_CR_PSIZE)
  /* Requires VDD >= 2.7 V (32-bit Flash program parallelism). */
  __HAL_FLASH_SET_PSIZE(FLASH_PSIZE_WORD, op.hal_bank);
#endif
  iflash_clear_bank_flags(op.bank_index);

  if (op.same_bank)
    {
      uint64_t limit_cyc = 0u;
      uint32_t fallback_iters = 0u;
      iflash_ram_timing timing;
#if defined(__arm__) && defined(__NuttX__)
      uint32_t primask;
#else
      irqstate_t flags;
#endif

      memset(&timing, 0, sizeof(timing));
      iflash_compute_ram_budget(&limit_cyc, &fallback_iters);
      (void)HAL_GetTick();
#if defined(__arm__) && defined(__NuttX__)
      primask = __get_PRIMASK();
      __disable_irq();
      __DSB();
      __ISB();
#else
      flags = up_irq_save();
#endif
      status = iflash_same_bank_program_ram(
          op.bank_index,
          (uintptr_t)phys_addr,
          (const uint32_t *)(const void *)st->fw_buf,
          limit_cyc, fallback_iters,
          &err_bits, &timing);
      if (timing.dwt_used)
        {
          stm32h7_tick_advance_cycles(timing.start_cyccnt,
                                      timing.end_cyccnt,
                                      timing.elapsed_cyc);
        }
#if defined(__arm__) && defined(__NuttX__)
      __set_PRIMASK(primask);
      __DSB();
      __ISB();
#else
      up_irq_restore(flags);
#endif
    }
  else
    {
      status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                                 (uint32_t)phys_addr,
                                 (uint32_t)(uintptr_t)st->fw_buf);
      if (status != HAL_OK)
        {
          err_bits = HAL_FLASH_GetError();
        }
    }

  iflash_lock_bank(op.bank_index);

  /* Unconditional post-lock D-Cache invalidation BEFORE checking status */
  iflash_invalidate_dcache_range((uintptr_t)phys_addr,
                                 (uintptr_t)phys_addr +
                                 (uintptr_t)STM32H7_IFLASH_WORD_BYTES);
  __DSB();
  __ISB();

  if (status != HAL_OK)
    {
      syslog(LOG_ERR,
             "stm32h7_internal_flash: program failed bank=%lu sector=%lu "
             "addr=0x%08lx status=%d err=0x%08lx\n",
             (unsigned long)op.bank_index,
             (unsigned long)op.sector_index,
             (unsigned long)phys_addr,
             (int)status,
             (unsigned long)err_bits);
      return iflash_map_hal_status(status, STM32H7_IFLASH_ERR_PROGRAM_HAL);
    }

  /* Immediate 32 B readback verification */
  if (memcmp((const void *)(uintptr_t)phys_addr,
             st->fw_buf,
             STM32H7_IFLASH_WORD_BYTES) != 0)
    {
      syslog(LOG_ERR,
             "stm32h7_internal_flash: verify mismatch at addr=0x%08lx\n",
             (unsigned long)phys_addr);
      return IFLASH_ERR(OS_IO_ERROR, STM32H7_IFLASH_ERR_VERIFY);
    }

  return OS_RESULT_OK;
}

/* =========================================================================
 * os_mtd_backend_ops (9 callbacks)
 * =========================================================================
 */

static os_result iflash_op_open(os_mtd_backend *hw)
{
  stm32h7_internal_flash_state *st;

  if (hw == NULL)
    {
      return IFLASH_RES(OS_INVALID_ARGUMENT);
    }

  st = iflash_from_backend(hw);
  __atomic_store_n(&st->abort_requested, false, __ATOMIC_RELEASE);
  return OS_RESULT_OK;
}

static void iflash_op_close(os_mtd_backend *hw)
{
  stm32h7_internal_flash_state *st;

  if (hw == NULL)
    {
      return;
    }

  st = iflash_from_backend(hw);
  __atomic_store_n(&st->abort_requested, false, __ATOMIC_RELEASE);
  iflash_release_xip_lease_unconditional(st);
}

static void iflash_op_abort(os_mtd_backend *hw)
{
  stm32h7_internal_flash_state *st;

  if (hw == NULL)
    {
      return;
    }

  st = iflash_from_backend(hw);
  __atomic_store_n(&st->abort_requested, true, __ATOMIC_RELEASE);
}

static os_result iflash_op_get_info(os_mtd_backend *hw, os_mtd_info *out)
{
  stm32h7_internal_flash_state *st;

  if (hw == NULL || out == NULL)
    {
      return IFLASH_RES(OS_INVALID_ARGUMENT);
    }

  st = iflash_from_backend(hw);
  *out = st->info;
  return OS_RESULT_OK;
}

static os_result iflash_op_read(os_mtd_backend *hw,
                                uint64_t offset,
                                uint8_t *buf,
                                uint32_t len,
                                os_deadline deadline)
{
  const uintptr_t line_mask = (uintptr_t)(STM32H7_DCACHE_LINE_BYTES - 1u);
  stm32h7_internal_flash_state *st;
  uintptr_t phys_start;
  uintptr_t phys_end;
  uint32_t done = 0u;
  os_result res;

  if (hw == NULL || (len > 0u && buf == NULL))
    {
      return IFLASH_RES(OS_INVALID_ARGUMENT);
    }

  st = iflash_from_backend(hw);
  if (offset > (uint64_t)st->region_size ||
      (uint64_t)len > (uint64_t)st->region_size - offset)
    {
      return IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
    }

  if (len == 0u)
    {
      return OS_RESULT_OK;
    }

  res = iflash_lock_hw(st, deadline);
  if (res.code != OS_OK)
    {
      __atomic_store_n(&st->abort_requested, false, __ATOMIC_RELEASE);
      return res;
    }

  /* Partition is 128 KB aligned and MPU Region 2 is Normal Write-Through
   * (zero dirty cache lines), so outward line alignment stays strictly inside
   * [region_base, region_base + region_size).
   */
  phys_start = (uintptr_t)((uint64_t)st->region_base + offset);
  phys_end   = phys_start + (uintptr_t)len;
  iflash_invalidate_dcache_range(phys_start & ~line_mask,
                                 (phys_end + line_mask) & ~line_mask);
  __DSB();

  res = OS_RESULT_OK;
  while (done < len)
    {
      uint32_t chunk;

      if (iflash_abort_is_set(st))
        {
          res = IFLASH_RES(OS_CANCELLED);
          break;
        }

      if (done > 0u && iflash_finite_deadline_expired(deadline))
        {
          res = IFLASH_RES(OS_TIMEOUT);
          break;
        }

      chunk = len - done;
      if (chunk > STM32H7_IFLASH_READ_CHUNK)
        {
          chunk = STM32H7_IFLASH_READ_CHUNK;
        }

      memcpy(buf + done,
             (const void *)(phys_start + (uintptr_t)done),
             chunk);
      done += chunk;
    }

  iflash_unlock_hw();
  __atomic_store_n(&st->abort_requested, false, __ATOMIC_RELEASE);
  return res;
}

static os_result iflash_op_write(os_mtd_backend *hw,
                                 uint64_t offset,
                                 const uint8_t *buf,
                                 uint32_t len,
                                 os_deadline deadline)
{
  stm32h7_internal_flash_state *st;
  iflash_op_deadline op_dl;
  uint32_t done = 0u;
  os_result res;

  if (hw == NULL || (len > 0u && buf == NULL))
    {
      return IFLASH_RES(OS_INVALID_ARGUMENT);
    }

  st = iflash_from_backend(hw);
  if (offset > (uint64_t)st->region_size ||
      (uint64_t)len > (uint64_t)st->region_size - offset)
    {
      return IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
    }

  /* Enforce strict 256-bit (32 B) ECC Flash Word alignment */
  if (!stm32h7_iflash_validate_write_span((uint64_t)st->region_size,
                                          STM32H7_IFLASH_WORD_BYTES,
                                          offset,
                                          len))
    {
      return IFLASH_ERR(OS_ALIGNMENT_ERROR, STM32H7_IFLASH_ERR_WORD_ALIGNMENT);
    }

  if (len == 0u)
    {
      return OS_RESULT_OK;
    }

  res = iflash_lock_hw(st, deadline);
  if (res.code != OS_OK)
    {
      __atomic_store_n(&st->abort_requested, false, __ATOMIC_RELEASE);
      return res;
    }

  iflash_op_deadline_begin(&op_dl, deadline);
  res = OS_RESULT_OK;
  while (done < len)
    {
      uint64_t phys_addr;

      if (iflash_abort_is_set(st))
        {
          res = IFLASH_RES(OS_CANCELLED);
          break;
        }

      if (done > 0u && iflash_op_deadline_expired(&op_dl))
        {
          res = IFLASH_RES(OS_TIMEOUT);
          break;
        }

      phys_addr = (uint64_t)st->region_base + offset + (uint64_t)done;
      res = iflash_program_one_word(st, phys_addr, buf + done);
      if (res.code != OS_OK)
        {
          break;
        }

      done += STM32H7_IFLASH_WORD_BYTES;
    }

  if (st->allow_xip_execute)
    {
      up_invalidate_icache_all();
      __ISB();
    }

  iflash_unlock_hw();
  __atomic_store_n(&st->abort_requested, false, __ATOMIC_RELEASE);
  return res;
}

static os_result iflash_op_erase(os_mtd_backend *hw,
                                 uint64_t offset,
                                 uint64_t len,
                                 os_deadline deadline)
{
  stm32h7_internal_flash_state *st;
  iflash_op_deadline op_dl;
  uint64_t done = 0u;
  os_result res;

  if (hw == NULL)
    {
      return IFLASH_RES(OS_INVALID_ARGUMENT);
    }

  st = iflash_from_backend(hw);
  if (offset > (uint64_t)st->region_size ||
      len > (uint64_t)st->region_size - offset)
    {
      return IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
    }

  if ((offset % (uint64_t)STM32H7_IFLASH_SECTOR_BYTES) != 0u ||
      (len % (uint64_t)STM32H7_IFLASH_SECTOR_BYTES) != 0u)
    {
      return IFLASH_ERR(OS_ALIGNMENT_ERROR, STM32H7_IFLASH_ERR_BAD_GEOM);
    }

  if (len == 0u)
    {
      return OS_RESULT_OK;
    }

  res = iflash_lock_hw(st, deadline);
  if (res.code != OS_OK)
    {
      __atomic_store_n(&st->abort_requested, false, __ATOMIC_RELEASE);
      return res;
    }

  iflash_op_deadline_begin(&op_dl, deadline);
  res = OS_RESULT_OK;
  while (done < len)
    {
      uint64_t sector_addr;

      if (iflash_abort_is_set(st))
        {
          res = IFLASH_RES(OS_CANCELLED);
          break;
        }

      if (done > 0u && iflash_op_deadline_expired(&op_dl))
        {
          res = IFLASH_RES(OS_TIMEOUT);
          break;
        }

      sector_addr = (uint64_t)st->region_base + offset + done;
      res = iflash_erase_one_sector(st, sector_addr);
      if (res.code != OS_OK)
        {
          break;
        }

      done += (uint64_t)STM32H7_IFLASH_SECTOR_BYTES;
    }

  iflash_unlock_hw();
  __atomic_store_n(&st->abort_requested, false, __ATOMIC_RELEASE);
  return res;
}

static os_result iflash_op_xip_enter(os_mtd_backend *hw,
                                     os_mtd_xip_view *out,
                                     os_deadline deadline)
{
  stm32h7_internal_flash_state *st;
  uint8_t bank_mask;
  os_result res;

  if (hw == NULL || out == NULL)
    {
      return IFLASH_RES(OS_INVALID_ARGUMENT);
    }

  st = iflash_from_backend(hw);
  res = iflash_lock_hw(st, deadline);
  if (res.code != OS_OK)
    {
      __atomic_store_n(&st->abort_requested, false, __ATOMIC_RELEASE);
      return res;
    }

  bank_mask = iflash_compute_region_bank_mask(st->region_base, st->region_size);
  if (bank_mask == 0u)
    {
      res = IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
      goto out;
    }

  {
    irqstate_t flags = spin_lock_irqsave(&g_iflash_xip_lock);
    if (st->xip_bank_mask == 0u)
      {
        if ((bank_mask & 1u) != 0u)
          {
            g_iflash_bank_xip_count[0]++;
          }

        if ((bank_mask & 2u) != 0u)
          {
            g_iflash_bank_xip_count[1]++;
          }

        st->xip_bank_mask = bank_mask;
      }
    spin_unlock_irqrestore(&g_iflash_xip_lock, flags);
  }

  /* MPU Region 2 is NEVER touched; refresh caches for a coherent read-only view */
  iflash_invalidate_dcache_range(st->region_base,
                                 st->region_base + (uintptr_t)st->region_size);
  if (st->allow_xip_execute)
    {
      up_invalidate_icache_all();
    }

  __DSB();
  __ISB();

  out->base       = (const uint8_t *)st->region_base;
  out->bus_addr   = st->region_base;
  out->size_bytes = (uint64_t)st->region_size;
  out->executable = st->allow_xip_execute;

  res = OS_RESULT_OK;

out:
  iflash_unlock_hw();
  __atomic_store_n(&st->abort_requested, false, __ATOMIC_RELEASE);
  return res;
}

static os_result iflash_op_xip_exit(os_mtd_backend *hw)
{
  if (hw == NULL)
    {
      return IFLASH_RES(OS_INVALID_ARGUMENT);
    }

  iflash_release_xip_lease_unconditional(iflash_from_backend(hw));
  return OS_RESULT_OK;
}

static const os_mtd_backend_ops g_iflash_mtd_ops =
{
  .open      = iflash_op_open,
  .close     = iflash_op_close,
  .abort     = iflash_op_abort,
  .get_info  = iflash_op_get_info,
  .read      = iflash_op_read,
  .write     = iflash_op_write,
  .erase     = iflash_op_erase,
  .xip_enter = iflash_op_xip_enter,
  .xip_exit  = iflash_op_xip_exit
};

/* =========================================================================
 * Stage 30 Driver Probe (Layer 3 Untrusted DTB Defense)
 * =========================================================================
 */

static os_result iflash_check_no_peer_overlap(
    const os_device_desc *dev,
    const struct stm32h7_internal_flash_driver_config *cfg)
{
  uint32_t dev_count = os_platform_device_count();
  uint32_t i;

  for (i = 0u; i < dev_count; i++)
    {
      const os_device_desc *other = os_platform_device_at(i);
      const struct stm32h7_internal_flash_driver_config *ocfg;

      if (other == NULL || other == dev ||
          other->driver != &stm32h7_internal_flash_driver ||
          os_device_state_load_acq(other) != OS_DEVICE_STATE_READY ||
          other->hw_config == NULL)
        {
          continue;
        }

      ocfg = (const struct stm32h7_internal_flash_driver_config *)
             (uintptr_t)other->hw_config;
      if (stm32h7_iflash_regions_overlap((uint64_t)cfg->region_base,
                                         (uint64_t)cfg->region_size,
                                         (uint64_t)ocfg->region_base,
                                         (uint64_t)ocfg->region_size))
        {
          syslog(LOG_ERR,
                 "stm32h7_internal_flash: partition '%s' overlaps '%s'\n",
                 dev->name != NULL ? dev->name : "?",
                 other->name != NULL ? other->name : "?");
          return IFLASH_ERR(OS_CONFIG_CONFLICT, STM32H7_IFLASH_ERR_PART_OVERLAP);
        }
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_internal_flash_probe(
    const os_device_desc *dev,
    const struct stm32h7_internal_flash_driver_config *cfg)
{
  stm32h7_internal_flash_state *st;
  os_result res;
  bool same_bank;

  if (dev == NULL || cfg == NULL || dev->family != OS_FAMILY_MTD)
    {
      return IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_BAD_GEOM);
    }

  /* 1. Verify DTB hardware constants against compile-time silicon truth */
  if (cfg->reg_base != (uintptr_t)FLASH_R_BASE ||
      cfg->sector_size != STM32H7_IFLASH_SECTOR_BYTES ||
      cfg->flash_word_bytes != STM32H7_IFLASH_WORD_BYTES)
    {
      syslog(LOG_ERR,
             "stm32h7_internal_flash: bad DTB geometry reg=0x%08lx "
             "sector=%lu word=%lu\n",
             (unsigned long)cfg->reg_base,
             (unsigned long)cfg->sector_size,
             (unsigned long)cfg->flash_word_bytes);
      return IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_BAD_GEOM);
    }

#if defined(DUAL_BANK)
  /* Reject swapped Flash bank mapping so bank1/bank2 CR/SR/CCR match addresses */
  if (READ_BIT(FLASH->OPTCR, FLASH_OPTCR_SWAP_BANK) != 0u)
    {
      syslog(LOG_ERR,
             "stm32h7_internal_flash: FLASH->OPTCR.SWAP_BANK is set (unsupported)\n");
      return IFLASH_ERR(OS_CONFIG_CONFLICT, STM32H7_IFLASH_ERR_BAD_GEOM);
    }
#endif

  /* 2. Assert cache-line alignment of drv_priv for st->fw_buf[32] */
  if (dev->drv_priv == 0u ||
      (dev->drv_priv & (uintptr_t)(STM32H7_DCACHE_LINE_BYTES - 1u)) != 0u)
    {
      return IFLASH_ERR(OS_ALIGNMENT_ERROR, STM32H7_IFLASH_ERR_BAD_GEOM);
    }

  /* 3. Layer 3 Per-Bank, linker-clamped, Sector 0 & firmware-LMA validation */
  res = iflash_validate_span_live((uint64_t)cfg->region_base,
                                  (uint64_t)cfg->region_size);
  if (res.code != OS_OK)
    {
      syslog(LOG_ERR,
             "stm32h7_internal_flash: rejected partition '%s' "
             "[0x%08lx..0x%08lx) (code=%u detail=%lu)\n",
             dev->name != NULL ? dev->name : "?",
             (unsigned long)cfg->region_base,
             (unsigned long)((uint64_t)cfg->region_base + (uint64_t)cfg->region_size),
             (unsigned int)res.code,
             (unsigned long)res.detail);
      return res;
    }

  /* 4. Zero-MAX_N cross-instance partition overlap guard */
  OS_TRY(iflash_check_no_peer_overlap(dev, cfg));

  /* 5. Idempotent Stage 30 initialization of thread-owned hw mutex.
   *    Retains default SEM_PRIO_INHERIT (never posted from ISR).
   */
  if (!g_iflash_hw_sem_init)
    {
      if (nxsem_init(&g_iflash_hw_sem, 0, 1) < 0)
        {
          return IFLASH_RES(OS_NO_MEMORY);
        }

      g_iflash_bank_xip_count[0] = 0u;
      g_iflash_bank_xip_count[1] = 0u;
      g_iflash_hw_sem_init = true;
    }

  st = (stm32h7_internal_flash_state *)dev->drv_priv;
  memset(st, 0, sizeof(*st));

  st->backend.ops       = &g_iflash_mtd_ops;
  st->region_base       = cfg->region_base;
  st->region_size       = cfg->region_size;
  st->allow_xip_execute = cfg->allow_xip_execute;

  st->info.total_bytes  = (uint64_t)cfg->region_size;
  st->info.erase_size   = STM32H7_IFLASH_SECTOR_BYTES;
  st->info.page_size    = STM32H7_IFLASH_WORD_BYTES;
  st->info.jedec_id     = 0u;
  st->info.xip_base     = cfg->region_base;
  st->info.caps         = OS_MTD_CAP_XIP;

  res = os_mtd_register_device(dev, &st->backend);
  if (res.code != OS_OK)
    {
      syslog(LOG_ERR, "stm32h7_internal_flash: os_mtd_register_device failed\n");
      return IFLASH_RES(OS_NO_MEMORY);
    }

  same_bank = iflash_is_same_bank_addr((uint64_t)cfg->region_base) ||
              iflash_is_same_bank_addr((uint64_t)cfg->region_base +
                                       (uint64_t)cfg->region_size - 1u);

  syslog(LOG_INFO,
         "stm32h7_internal_flash: '%s' ready base=0x%08lx size=%luKB "
         "erase=%luKB word=%luB rww=%s\n",
         dev->name != NULL ? dev->name : "?",
         (unsigned long)cfg->region_base,
         (unsigned long)(cfg->region_size >> 10),
         (unsigned long)(STM32H7_IFLASH_SECTOR_BYTES >> 10),
         (unsigned long)STM32H7_IFLASH_WORD_BYTES,
         same_bank ? "no(same-bank)" : "yes(dual-bank)");

  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_internal_flash_driver,
                    struct stm32h7_internal_flash_driver_config,
                    stm32h7_internal_flash_priv_storage,
                    stm32h7_internal_flash_probe);
