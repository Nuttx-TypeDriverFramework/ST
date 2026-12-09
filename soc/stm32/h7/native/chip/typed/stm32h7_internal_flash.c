/* STM32H7 On-Chip Internal Flash MTD Backend Driver
 * (OS_FAMILY_MTD = 4u, 100% ST Official HAL — zero raw register writes).
 *
 * Life-Safety & Silicon Invariants:
 *   1. Layer 3 (probe) & Layer 4 (pre-unlock): NEVER trusts DTB geometry;
 *      always verifies cfg->{reg_base,sector_size,flash_word_bytes} against
 *      compile-time silicon constants and passes FLASH_SECTOR_SIZE & 32 B
 *      verbatim into stm32h7_internal_flash_geom.h with strong linker symbols
 *      __os_flash_base, __os_flash_end, __os_firmware_flash_start,
 *      __os_firmware_flash_end (non-weak) and Per-Bank physical windows.
 *   2. Zero-MAX_N cross-instance overlap rejection via os_platform_device_at().
 *   3. 256-bit (32 B) ECC Flash Word discipline:
 *      - Strict 32 B offset & length alignment (OS_ALIGNMENT_ERROR otherwise).
 *      - Blank check (all 0xFF) -> all-0xFF skip -> MANDATORY second D-Cache
 *        invalidation before HAL_FLASH_Program() (evicting cache line
 *        allocated by blank-check read) -> _Alignas(32) SRAM st->fw_buf[32]
 *        staging -> Per-Bank Unlock/Lock -> UNCONDITIONAL post-lock D-Cache
 *        invalidation before status inspection -> 32 B memcmp readback verify.
 *   4. Per-Bank hardware lock isolation (HAL_FLASHEx_Unlock_Bank{1,2} /
 *      Lock_Bank{1,2}, NEVER global HAL_FLASH_Unlock/Lock), sticky SR flag
 *      clear before every op, #if defined(FLASH_CR_PSIZE) 32-bit parallelism,
 *      #if defined(DUAL_BANK) clean gating for H723 Single-Bank.
 *   5. Module-level g_iflash_hw_sem (50 ms bounded-slice abortable lock) +
 *      g_iflash_bank_xip_count[2] cross-partition Per-Bank XIP lease
 *      arbitration guarded by leaf spinlock g_iflash_xip_lock. xip_exit() &
 *      close() release XIP leases atomically under g_iflash_xip_lock without
 *      blocking on g_iflash_hw_sem, so XIP bank refcounts are ALWAYS
 *      decremented even after abort() or thread cancellation (-ECANCELED).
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
#include <arch/chip/stm32h7_internal_flash.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <syslog.h>

#include "stm32h7_internal_flash_geom.h"
#include <stm32h7_cmsis.h>

/* Compile-time silicon constants (never overridden by untrusted DTB) */
#define STM32H7_IFLASH_SECTOR_BYTES  ((uint32_t)FLASH_SECTOR_SIZE)
#define STM32H7_IFLASH_WORD_BYTES    ((uint32_t)(FLASH_NB_32BITWORD_IN_FLASHWORD * 4u))
#define STM32H7_IFLASH_LOCK_SLICE_MS UINT32_C(50)
#define STM32H7_IFLASH_READ_CHUNK    UINT32_C(4096)

_Static_assert(STM32H7_IFLASH_WORD_BYTES == 32u,
               "STM32H7 ECC Flash Word must be 32 bytes (256-bit)");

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
#define IFLASH_ERR(c, d) ((os_result){ (c), OS_DOMAIN_STORAGE, 0u, (uint32_t)(d) })

typedef struct stm32h7_internal_flash_state
{
  _Alignas(32) uint8_t                                  fw_buf[STM32H7_IFLASH_WORD_BYTES];
  os_mtd_info                                           info;
  os_mtd_backend                                        backend;
  uintptr_t                                             region_base;
  uint32_t                                              region_size;
  uint32_t                                              last_hal_error;
  uint8_t                                               xip_bank_mask;
  bool                                                  xip_active;
  bool                                                  allow_xip_execute;
  volatile bool                                         abort_requested;
  bool                                                  probed;
} stm32h7_internal_flash_state;

_Static_assert(sizeof(stm32h7_internal_flash_state) <=
               sizeof(stm32h7_internal_flash_priv_storage),
               "stm32h7_internal_flash_priv_storage too small");
_Static_assert(_Alignof(stm32h7_internal_flash_state) <=
               _Alignof(stm32h7_internal_flash_priv_storage),
               "stm32h7_internal_flash_priv_storage alignment insufficient");

/* Module-level cross-partition Flash hardware mutex & Per-Bank XIP lease counters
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
  return __atomic_load_n(&st->abort_requested, __ATOMIC_ACQUIRE);
}

static inline bool iflash_finite_deadline_expired(os_deadline deadline)
{
  return deadline.monotonic_ns != 0u &&
         deadline.monotonic_ns != UINT64_MAX &&
         os_typed_now_ns() >= deadline.monotonic_ns;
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

/* 50 ms bounded-slice lock acquisition so abort() & deadline cancel promptly
 * even while another partition holds g_iflash_hw_sem during a multi-second erase.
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

/* Non-blocking atomic XIP lease release used strictly by xip_exit() and
 * close(). Uses leaf spinlock g_iflash_xip_lock (never blocks on
 * g_iflash_hw_sem), guaranteeing g_iflash_bank_xip_count[] and st->xip_active
 * are ALWAYS cleanly decremented/cleared even after abort() or -ECANCELED.
 */
static void iflash_release_xip_lease_unconditional(stm32h7_internal_flash_state *st)
{
  irqstate_t flags;

  if (st == NULL)
    {
      return;
    }

  flags = spin_lock_irqsave(&g_iflash_xip_lock);
  if (st->xip_active)
    {
      if ((st->xip_bank_mask & 1u) != 0u && g_iflash_bank_xip_count[0] > 0u)
        {
          g_iflash_bank_xip_count[0]--;
        }

      if ((st->xip_bank_mask & 2u) != 0u && g_iflash_bank_xip_count[1] > 0u)
        {
          g_iflash_bank_xip_count[1]--;
        }

      st->xip_active    = false;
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

/* Isolated noinline helper keeps FLASH_EraseInitTypeDef (20 B) frame <= 96 B */
static __attribute__((noinline)) os_result iflash_erase_one_sector(
    stm32h7_internal_flash_state *st,
    uint64_t sector_addr)
{
  FLASH_EraseInitTypeDef erase_init;
  uint32_t bank_index   = 0u;
  uint32_t sector_index = 0u;
  uint32_t sector_error = 0u;
  uint32_t hal_bank;
  bool same_bank;
  irqstate_t flags = 0u;
  HAL_StatusTypeDef status;
  os_result res;

  /* Layer 4 pre-unlock re-verification using compile-time FLASH_SECTOR_SIZE */
  res = iflash_validate_span_live(sector_addr, STM32H7_IFLASH_SECTOR_BYTES);
  if (res.code != OS_OK)
    {
      return res;
    }

  if (!stm32h7_iflash_addr_to_bank_sector(
          STM32H7_IFLASH_IS_DUAL_BANK,
          (uint64_t)FLASH_BANK1_BASE,
          STM32H7_IFLASH_BANK2_BASE,
          (uint64_t)FLASH_BANK_SIZE,
          STM32H7_IFLASH_SECTOR_BYTES,
          sector_addr,
          &bank_index,
          &sector_index))
    {
      return IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
    }

#if !defined(DUAL_BANK)
  if (bank_index != 1u)
    {
      return IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
    }
#endif

  if (bank_index < 1u || bank_index > 2u)
    {
      return IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
    }

  if (iflash_bank_has_xip_lease(bank_index))
    {
      return IFLASH_ERR(OS_BUSY, STM32H7_IFLASH_ERR_BANK_XIP_BUSY);
    }

  hal_bank = iflash_hal_bank_id(bank_index);
  if (hal_bank == 0u)
    {
      return IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
    }

  same_bank = stm32h7_iflash_addr_is_same_bank_as_fw(
      STM32H7_IFLASH_IS_DUAL_BANK,
      (uint64_t)FLASH_BANK1_BASE,
      STM32H7_IFLASH_BANK2_BASE,
      (uint64_t)FLASH_BANK_SIZE,
      (uint64_t)(uintptr_t)__os_firmware_flash_start,
      (uint64_t)(uintptr_t)__os_firmware_flash_end,
      sector_addr);

  /* Never read target sector before erase (self-heals any prior DBECCERR).
   * Invalidate D-Cache before erase, then unconditionally after re-locking.
   */
  up_invalidate_dcache((uintptr_t)sector_addr,
                       (uintptr_t)sector_addr +
                       (uintptr_t)STM32H7_IFLASH_SECTOR_BYTES);
  __DSB();

  if (iflash_unlock_bank(bank_index) != HAL_OK)
    {
      return IFLASH_ERR(OS_IO_ERROR, STM32H7_IFLASH_ERR_UNLOCK_FAILED);
    }

  iflash_clear_bank_flags(bank_index);

  memset(&erase_init, 0, sizeof(erase_init));
  erase_init.TypeErase    = FLASH_TYPEERASE_SECTORS;
  erase_init.Banks        = hal_bank;
  erase_init.Sector       = sector_index;
  erase_init.NbSectors    = 1u;
#if defined(FLASH_CR_PSIZE)
  erase_init.VoltageRange = FLASH_VOLTAGE_RANGE_3;
#endif

  if (same_bank)
    {
      flags = up_irq_save();
    }

  status = HAL_FLASHEx_Erase(&erase_init, &sector_error);

  if (same_bank)
    {
      up_irq_restore(flags);
    }

  iflash_lock_bank(bank_index);

  /* Unconditional post-lock D-Cache (and optional I-Cache) invalidation
   * BEFORE checking HAL status, covering both HAL_OK and error/timeout paths.
   */
  up_invalidate_dcache((uintptr_t)sector_addr,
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
      uint32_t hal_err = HAL_FLASH_GetError();
      st->last_hal_error = hal_err;
      syslog(LOG_ERR,
             "stm32h7_internal_flash: erase failed bank=%lu sector=%lu "
             "addr=0x%08lx status=%d hal_err=0x%08lx sec_err=0x%08lx\n",
             (unsigned long)bank_index,
             (unsigned long)sector_index,
             (unsigned long)sector_addr,
             (int)status,
             (unsigned long)hal_err,
             (unsigned long)sector_error);
      return iflash_map_hal_status(status, STM32H7_IFLASH_ERR_ERASE_HAL);
    }

  return OS_RESULT_OK;
}

/* Isolated noinline helper keeps per-word program stack frame <= 96 B */
static __attribute__((noinline)) os_result iflash_program_one_word(
    stm32h7_internal_flash_state *st,
    uint64_t phys_addr,
    const uint8_t *src)
{
  uint64_t sector_addr;
  uint32_t bank_index   = 0u;
  uint32_t sector_index = 0u;
  uint32_t hal_bank;
  bool same_bank;
  irqstate_t flags = 0u;
  HAL_StatusTypeDef status;
  os_result res;

  /* Layer 4 pre-unlock re-verification of the enclosing 128 KB sector */
  sector_addr = phys_addr & ~((uint64_t)STM32H7_IFLASH_SECTOR_BYTES - 1u);
  res = iflash_validate_span_live(sector_addr, STM32H7_IFLASH_SECTOR_BYTES);
  if (res.code != OS_OK)
    {
      return res;
    }

  if (!stm32h7_iflash_addr_to_bank_sector(
          STM32H7_IFLASH_IS_DUAL_BANK,
          (uint64_t)FLASH_BANK1_BASE,
          STM32H7_IFLASH_BANK2_BASE,
          (uint64_t)FLASH_BANK_SIZE,
          STM32H7_IFLASH_SECTOR_BYTES,
          phys_addr,
          &bank_index,
          &sector_index))
    {
      return IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
    }

#if !defined(DUAL_BANK)
  if (bank_index != 1u)
    {
      return IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
    }
#endif

  if (bank_index < 1u || bank_index > 2u)
    {
      return IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
    }

  if (iflash_bank_has_xip_lease(bank_index))
    {
      return IFLASH_ERR(OS_BUSY, STM32H7_IFLASH_ERR_BANK_XIP_BUSY);
    }

  hal_bank = iflash_hal_bank_id(bank_index);
  if (hal_bank == 0u)
    {
      return IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
    }

  /* Stage caller payload into 32 B aligned SRAM buffer (safe for unaligned,
   * DTCM, and Flash .rodata sources such as embedded default_dtb).
   */
  memcpy(st->fw_buf, src, STM32H7_IFLASH_WORD_BYTES);

  /* 1st pre-program D-Cache invalidation before blank-check read */
  up_invalidate_dcache((uintptr_t)phys_addr,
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
   * allocated into Write-Through L1 D-Cache by the blank-check read above so
   * the line is deterministically Non-Resident during HAL_FLASH_Program().
   */
  up_invalidate_dcache((uintptr_t)phys_addr,
                       (uintptr_t)phys_addr +
                       (uintptr_t)STM32H7_IFLASH_WORD_BYTES);
  __DSB();

  same_bank = stm32h7_iflash_addr_is_same_bank_as_fw(
      STM32H7_IFLASH_IS_DUAL_BANK,
      (uint64_t)FLASH_BANK1_BASE,
      STM32H7_IFLASH_BANK2_BASE,
      (uint64_t)FLASH_BANK_SIZE,
      (uint64_t)(uintptr_t)__os_firmware_flash_start,
      (uint64_t)(uintptr_t)__os_firmware_flash_end,
      phys_addr);

  if (iflash_unlock_bank(bank_index) != HAL_OK)
    {
      return IFLASH_ERR(OS_IO_ERROR, STM32H7_IFLASH_ERR_UNLOCK_FAILED);
    }

#if defined(FLASH_CR_PSIZE)
  __HAL_FLASH_SET_PSIZE(FLASH_PSIZE_WORD, hal_bank);
#endif
  iflash_clear_bank_flags(bank_index);

  if (same_bank)
    {
      flags = up_irq_save();
    }

  status = HAL_FLASH_Program(FLASH_TYPEPROGRAM_FLASHWORD,
                             (uint32_t)phys_addr,
                             (uint32_t)(uintptr_t)st->fw_buf);

  if (same_bank)
    {
      up_irq_restore(flags);
    }

  iflash_lock_bank(bank_index);

  /* Unconditional post-lock D-Cache invalidation BEFORE checking status */
  up_invalidate_dcache((uintptr_t)phys_addr,
                       (uintptr_t)phys_addr +
                       (uintptr_t)STM32H7_IFLASH_WORD_BYTES);
  __DSB();
  __ISB();

  if (status != HAL_OK)
    {
      uint32_t hal_err = HAL_FLASH_GetError();
      st->last_hal_error = hal_err;
      syslog(LOG_ERR,
             "stm32h7_internal_flash: program failed bank=%lu sector=%lu "
             "addr=0x%08lx status=%d hal_err=0x%08lx\n",
             (unsigned long)bank_index,
             (unsigned long)sector_index,
             (unsigned long)phys_addr,
             (int)status,
             (unsigned long)hal_err);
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
  if (!st->probed)
    {
      return IFLASH_RES(OS_UNAVAILABLE);
    }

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
  if (!st->probed)
    {
      return IFLASH_RES(OS_UNAVAILABLE);
    }

  *out = st->info;
  return OS_RESULT_OK;
}

static os_result iflash_op_read(os_mtd_backend *hw,
                                uint64_t offset,
                                uint8_t *buf,
                                uint32_t len,
                                os_deadline deadline)
{
  stm32h7_internal_flash_state *st;
  uintptr_t phys_start;
  uintptr_t phys_end;
  uintptr_t inv_start;
  uintptr_t inv_end;
  uint32_t done = 0u;
  bool locked = false;
  os_result res;

  if (hw == NULL)
    {
      return IFLASH_RES(OS_INVALID_ARGUMENT);
    }

  st = iflash_from_backend(hw);
  if (!st->probed)
    {
      return IFLASH_RES(OS_UNAVAILABLE);
    }

  if (len > 0u && buf == NULL)
    {
      res = IFLASH_RES(OS_INVALID_ARGUMENT);
      goto out;
    }

  if (offset > (uint64_t)st->region_size ||
      (uint64_t)len > (uint64_t)st->region_size - offset)
    {
      res = IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
      goto out;
    }

  if (len == 0u)
    {
      res = OS_RESULT_OK;
      goto out;
    }

  res = iflash_lock_hw(st, deadline);
  if (res.code != OS_OK)
    {
      goto out;
    }

  locked = true;

  /* Partition is 128 KB aligned and MPU Region 2 is Normal Write-Through
   * (zero dirty cache lines), so outward 32 B alignment stays strictly inside
   * [region_base, region_base + region_size) and is mathematically safe.
   */
  phys_start = (uintptr_t)((uint64_t)st->region_base + offset);
  phys_end   = phys_start + (uintptr_t)len;
  inv_start  = phys_start & ~(uintptr_t)31u;
  inv_end    = (phys_end + (uintptr_t)31u) & ~(uintptr_t)31u;
  up_invalidate_dcache(inv_start, inv_end);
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

out:
  if (locked)
    {
      iflash_unlock_hw();
    }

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
  uint32_t done = 0u;
  bool locked = false;
  os_result res;

  if (hw == NULL)
    {
      return IFLASH_RES(OS_INVALID_ARGUMENT);
    }

  st = iflash_from_backend(hw);
  if (!st->probed)
    {
      return IFLASH_RES(OS_UNAVAILABLE);
    }

  if (len > 0u && buf == NULL)
    {
      res = IFLASH_RES(OS_INVALID_ARGUMENT);
      goto out;
    }

  if (offset > (uint64_t)st->region_size ||
      (uint64_t)len > (uint64_t)st->region_size - offset)
    {
      res = IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
      goto out;
    }

  /* Enforce strict 256-bit (32 B) ECC Flash Word alignment using compile-time constant */
  if (!stm32h7_iflash_validate_write_span((uint64_t)st->region_size,
                                          STM32H7_IFLASH_WORD_BYTES,
                                          offset,
                                          len))
    {
      res = IFLASH_ERR(OS_ALIGNMENT_ERROR, STM32H7_IFLASH_ERR_WORD_ALIGNMENT);
      goto out;
    }

  if (len == 0u)
    {
      res = OS_RESULT_OK;
      goto out;
    }

  res = iflash_lock_hw(st, deadline);
  if (res.code != OS_OK)
    {
      goto out;
    }

  locked = true;

  res = OS_RESULT_OK;
  while (done < len)
    {
      uint64_t phys_addr;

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

out:
  if (locked)
    {
      iflash_unlock_hw();
    }

  __atomic_store_n(&st->abort_requested, false, __ATOMIC_RELEASE);
  return res;
}

static os_result iflash_op_erase(os_mtd_backend *hw,
                                 uint64_t offset,
                                 uint64_t len,
                                 os_deadline deadline)
{
  stm32h7_internal_flash_state *st;
  uint64_t done = 0u;
  bool locked = false;
  os_result res;

  if (hw == NULL)
    {
      return IFLASH_RES(OS_INVALID_ARGUMENT);
    }

  st = iflash_from_backend(hw);
  if (!st->probed)
    {
      return IFLASH_RES(OS_UNAVAILABLE);
    }

  if (offset > (uint64_t)st->region_size ||
      len > (uint64_t)st->region_size - offset)
    {
      res = IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
      goto out;
    }

  if ((offset % (uint64_t)STM32H7_IFLASH_SECTOR_BYTES) != 0u ||
      (len % (uint64_t)STM32H7_IFLASH_SECTOR_BYTES) != 0u)
    {
      res = IFLASH_ERR(OS_ALIGNMENT_ERROR, STM32H7_IFLASH_ERR_BAD_GEOM);
      goto out;
    }

  if (len == 0u)
    {
      res = OS_RESULT_OK;
      goto out;
    }

  res = iflash_lock_hw(st, deadline);
  if (res.code != OS_OK)
    {
      goto out;
    }

  locked = true;

  res = OS_RESULT_OK;
  while (done < len)
    {
      uint64_t sector_addr;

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

      sector_addr = (uint64_t)st->region_base + offset + done;
      res = iflash_erase_one_sector(st, sector_addr);
      if (res.code != OS_OK)
        {
          break;
        }

      done += (uint64_t)STM32H7_IFLASH_SECTOR_BYTES;
    }

out:
  if (locked)
    {
      iflash_unlock_hw();
    }

  __atomic_store_n(&st->abort_requested, false, __ATOMIC_RELEASE);
  return res;
}

static os_result iflash_op_xip_enter(os_mtd_backend *hw,
                                     os_mtd_xip_view *out,
                                     os_deadline deadline)
{
  stm32h7_internal_flash_state *st;
  uint8_t bank_mask;
  bool locked = false;
  os_result res;

  if (hw == NULL)
    {
      return IFLASH_RES(OS_INVALID_ARGUMENT);
    }

  st = iflash_from_backend(hw);
  if (!st->probed)
    {
      return IFLASH_RES(OS_UNAVAILABLE);
    }

  if (out == NULL)
    {
      res = IFLASH_RES(OS_INVALID_ARGUMENT);
      goto out;
    }

  res = iflash_lock_hw(st, deadline);
  if (res.code != OS_OK)
    {
      goto out;
    }

  locked = true;

  bank_mask = iflash_compute_region_bank_mask(st->region_base, st->region_size);
  if (bank_mask == 0u)
    {
      res = IFLASH_ERR(OS_INVALID_ARGUMENT, STM32H7_IFLASH_ERR_OUT_OF_FLASH);
      goto out;
    }

  {
    irqstate_t flags = spin_lock_irqsave(&g_iflash_xip_lock);
    if (!st->xip_active)
      {
        if ((bank_mask & 1u) != 0u)
          {
            g_iflash_bank_xip_count[0]++;
          }

        if ((bank_mask & 2u) != 0u)
          {
            g_iflash_bank_xip_count[1]++;
          }

        st->xip_active    = true;
        st->xip_bank_mask = bank_mask;
      }
    spin_unlock_irqrestore(&g_iflash_xip_lock, flags);
  }

  /* MPU Region 2 is NEVER touched; refresh caches for a coherent read-only view */
  up_invalidate_dcache(st->region_base,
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
  if (locked)
    {
      iflash_unlock_hw();
    }

  __atomic_store_n(&st->abort_requested, false, __ATOMIC_RELEASE);
  return res;
}

static os_result iflash_op_xip_exit(os_mtd_backend *hw)
{
  stm32h7_internal_flash_state *st;

  if (hw == NULL)
    {
      return IFLASH_RES(OS_INVALID_ARGUMENT);
    }

  st = iflash_from_backend(hw);
  iflash_release_xip_lease_unconditional(st);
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

static os_result stm32h7_internal_flash_probe(
    const os_device_desc *dev,
    const struct stm32h7_internal_flash_driver_config *cfg)
{
  stm32h7_internal_flash_state *st;
  os_mtd_port *mtd_port;
  uint32_t dev_count;
  uint32_t i;
  os_result res;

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

  /* 2. Assert 32 B alignment of drv_priv so st->fw_buf[32] is cache-line aligned */
  if (dev->drv_priv == 0u || (dev->drv_priv & (uintptr_t)31u) != 0u)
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
  dev_count = os_platform_device_count();
  for (i = 0u; i < dev_count; i++)
    {
      const os_device_desc *other = os_platform_device_at(i);
      const struct stm32h7_internal_flash_driver_config *ocfg;

      if (other == NULL ||
          other == dev ||
          other->driver != &stm32h7_internal_flash_driver ||
          other->state != OS_DEVICE_STATE_READY ||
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

  /* 5. Idempotent single-threaded Stage 30 initialization of module hw mutex */
  if (!g_iflash_hw_sem_init)
    {
      if (nxsem_init(&g_iflash_hw_sem, 0, 1) < 0)
        {
          return IFLASH_RES(OS_NO_MEMORY);
        }

      (void)nxsem_set_protocol(&g_iflash_hw_sem, SEM_PRIO_NONE);
      g_iflash_bank_xip_count[0] = 0u;
      g_iflash_bank_xip_count[1] = 0u;
      g_iflash_hw_sem_init = true;
    }

  st = (stm32h7_internal_flash_state *)dev->drv_priv;
  memset(st, 0, sizeof(*st));

  st->backend.ops        = &g_iflash_mtd_ops;
  st->region_base        = cfg->region_base;
  st->region_size        = cfg->region_size;
  st->allow_xip_execute  = cfg->allow_xip_execute;

  st->info.total_bytes   = (uint64_t)cfg->region_size;
  st->info.erase_size    = STM32H7_IFLASH_SECTOR_BYTES;
  st->info.page_size     = STM32H7_IFLASH_WORD_BYTES;
  st->info.jedec_id      = 0u;
  st->info.xip_base      = cfg->region_base;
  st->info.caps          = OS_MTD_CAP_XIP;
  st->probed             = true;

  mtd_port = os_mtd_backend_register(dev, &st->backend);
  if (mtd_port == NULL)
    {
      st->probed = false;
      syslog(LOG_ERR, "stm32h7_internal_flash: os_mtd_backend_register failed\n");
      return IFLASH_RES(OS_NO_MEMORY);
    }

  {
    bool same_bank = stm32h7_iflash_addr_is_same_bank_as_fw(
        STM32H7_IFLASH_IS_DUAL_BANK,
        (uint64_t)FLASH_BANK1_BASE,
        STM32H7_IFLASH_BANK2_BASE,
        (uint64_t)FLASH_BANK_SIZE,
        (uint64_t)(uintptr_t)__os_firmware_flash_start,
        (uint64_t)(uintptr_t)__os_firmware_flash_end,
        (uint64_t)cfg->region_base);

    syslog(LOG_INFO,
           "stm32h7_internal_flash: '%s' ready base=0x%08lx size=%luKB "
           "erase=%luKB word=%luB rww=%s\n",
           dev->name != NULL ? dev->name : "?",
           (unsigned long)cfg->region_base,
           (unsigned long)(cfg->region_size >> 10),
           (unsigned long)(STM32H7_IFLASH_SECTOR_BYTES >> 10),
           (unsigned long)STM32H7_IFLASH_WORD_BYTES,
           same_bank ? "no(same-bank)" : "yes(dual-bank)");
  }

  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_internal_flash_driver,
                    struct stm32h7_internal_flash_driver_config,
                    stm32h7_internal_flash_priv_storage,
                    stm32h7_internal_flash_probe);
