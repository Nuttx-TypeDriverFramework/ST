/* STM32H7 Cortex-M7 AN4838 base MPU & R0-preserving atomic external updates */
#include <nuttx/config.h>
#include <nuttx/cache.h>
#include <arch/chip/stm32h7_mpu.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>

#include "stm32h7_boot_internal.h"

#define MPU_RES_DET(c, d) ((os_result){ (c), OS_DOMAIN_MEMORY, 0u, (d) })

typedef struct mpu_region_snapshot
{
  uint32_t old_base;
  uint32_t old_size;
  bool     full_4g;
  bool     was_enabled;
  bool     was_cacheable;
  bool     was_exec;
} mpu_region_snapshot;

void stm32h7_mpu_apply_regions(const stm32h7_mpu_region_desc *regions,
                               size_t count)
{
  MPU_Region_InitTypeDef reg = { 0 };
  size_t i;

  if (regions == NULL)
    {
      return;
    }

  for (i = 0u; i < count; i++)
    {
      reg.Enable           = MPU_REGION_ENABLE;
      reg.Number           = regions[i].number;
      reg.BaseAddress      = regions[i].base;
      reg.Size             = regions[i].size;
      reg.SubRegionDisable = regions[i].srd;
      reg.TypeExtField     = regions[i].tex;
      reg.AccessPermission = regions[i].access;
      reg.DisableExec      = regions[i].exec;
      reg.IsShareable      = regions[i].shareable;
      reg.IsCacheable      = regions[i].cacheable;
      reg.IsBufferable     = regions[i].bufferable;
      HAL_MPU_ConfigRegion(&reg);
    }
}

/* ST AN4838 Cortex-M7 MPU table configured before enabling L1 I/D-Cache:
 * Region 0 guards 0x00000000..0xDFFFFFFF as No-Access / XN=1 to block
 * speculative linefills; SubRegion 7 (0xE0000000..0xFFFFFFFF PPB) falls
 * through to MPU_PRIVILEGED_DEFAULT. Sub-series Flash & SRAM regions
 * (R2/R5/R6/R7[/R14]) are returned by stm32h7_variant_mpu_regions().
 */
void stm32h7_mpu_init_base(void)
{
  static const stm32h7_mpu_region_desc k_common_regions[] =
  {
    /* R0: 4 GB background guard (SRD=0x80 leaves 0xE0000000..0xFFFFFFFF PPB) */
    { MPU_REGION_NUMBER0, 0x00000000u, MPU_REGION_SIZE_4GB,   0x80u,
      MPU_REGION_NO_ACCESS,   MPU_INSTRUCTION_ACCESS_DISABLE,
      MPU_TEX_LEVEL0, MPU_ACCESS_NOT_CACHEABLE, MPU_ACCESS_NOT_BUFFERABLE,
      MPU_ACCESS_SHAREABLE },

#ifdef CONFIG_ARMV7M_ITCM
    /* R1: ITCM 64 KB (0x00000000..0x0000FFFF) - Normal Non-Cacheable RWX */
    { MPU_REGION_NUMBER1, 0x00000000u, MPU_REGION_SIZE_64KB,  0x00u,
      MPU_REGION_FULL_ACCESS, MPU_INSTRUCTION_ACCESS_ENABLE,
      MPU_TEX_LEVEL1, MPU_ACCESS_NOT_CACHEABLE, MPU_ACCESS_NOT_BUFFERABLE,
      MPU_ACCESS_NOT_SHAREABLE },
#endif

    /* R3: System OTP / UID / Flash size (0x1FF00000..0x1FF1FFFF) - RO XN=1 */
    { MPU_REGION_NUMBER3, 0x1FF00000u, MPU_REGION_SIZE_128KB, 0x00u,
      MPU_REGION_PRIV_RO_URO, MPU_INSTRUCTION_ACCESS_DISABLE,
      MPU_TEX_LEVEL1, MPU_ACCESS_NOT_CACHEABLE, MPU_ACCESS_NOT_BUFFERABLE,
      MPU_ACCESS_NOT_SHAREABLE },

    /* R4: DTCM 128 KB (0x20000000..0x2001FFFF) - Normal Non-Cacheable XN=1 */
    { MPU_REGION_NUMBER4, 0x20000000u, MPU_REGION_SIZE_128KB, 0x00u,
      MPU_REGION_FULL_ACCESS, MPU_INSTRUCTION_ACCESS_DISABLE,
      MPU_TEX_LEVEL1, MPU_ACCESS_NOT_CACHEABLE, MPU_ACCESS_NOT_BUFFERABLE,
      MPU_ACCESS_NOT_SHAREABLE },

    /* R8: Backup SRAM 4 KB (0x38800000..0x38800FFF) - Device XN=1 */
    { MPU_REGION_NUMBER8, 0x38800000u, MPU_REGION_SIZE_4KB,   0x00u,
      MPU_REGION_FULL_ACCESS, MPU_INSTRUCTION_ACCESS_DISABLE,
      MPU_TEX_LEVEL0, MPU_ACCESS_NOT_CACHEABLE, MPU_ACCESS_BUFFERABLE,
      MPU_ACCESS_SHAREABLE },

    /* R9: Peripherals 512 MB (0x40000000..0x5FFFFFFF) - Device XN=1 */
    { MPU_REGION_NUMBER9, 0x40000000u, MPU_REGION_SIZE_512MB, 0x00u,
      MPU_REGION_FULL_ACCESS, MPU_INSTRUCTION_ACCESS_DISABLE,
      MPU_TEX_LEVEL0, MPU_ACCESS_NOT_CACHEABLE, MPU_ACCESS_BUFFERABLE,
      MPU_ACCESS_SHAREABLE }
  };
  const stm32h7_mpu_region_desc *variant_regions;
  size_t variant_count = 0u;

  stm32h7_mpu_apply_regions(
      k_common_regions,
      sizeof(k_common_regions) / sizeof(k_common_regions[0]));
  variant_regions = stm32h7_variant_mpu_regions(&variant_count);
  if (variant_regions != NULL && variant_count > 0u)
    {
      stm32h7_mpu_apply_regions(variant_regions, variant_count);
    }
}

static uint8_t mpu_size_encoding(uint32_t size_bytes, bool *out_ok)
{
  switch (size_bytes)
    {
      case (UINT32_C(1) << 20): *out_ok = true; return MPU_REGION_SIZE_1MB;
      case (UINT32_C(1) << 21): *out_ok = true; return MPU_REGION_SIZE_2MB;
      case (UINT32_C(1) << 22): *out_ok = true; return MPU_REGION_SIZE_4MB;
      case (UINT32_C(1) << 23): *out_ok = true; return MPU_REGION_SIZE_8MB;
      case (UINT32_C(1) << 24): *out_ok = true; return MPU_REGION_SIZE_16MB;
      case (UINT32_C(1) << 25): *out_ok = true; return MPU_REGION_SIZE_32MB;
      case (UINT32_C(1) << 26): *out_ok = true; return MPU_REGION_SIZE_64MB;
      case (UINT32_C(1) << 27): *out_ok = true; return MPU_REGION_SIZE_128MB;
      case (UINT32_C(1) << 28): *out_ok = true; return MPU_REGION_SIZE_256MB;
      default:
        *out_ok = false;
        return 0u;
    }
}

static void mpu_snapshot_region_locked(uint8_t region_number,
                                       mpu_region_snapshot *out)
{
  uint32_t old_rbar;
  uint32_t old_rasr;

  out->old_base      = 0u;
  out->old_size      = 0u;
  out->full_4g       = false;
  out->was_enabled   = false;
  out->was_cacheable = false;
  out->was_exec      = false;

  /* ARMv7-M §B3.5.5: direct MPU->RNR/RBAR/RASR read (no ST HAL getter) */
  MPU->RNR = region_number;
  old_rbar = MPU->RBAR;
  old_rasr = MPU->RASR;
  if ((old_rasr & MPU_RASR_ENABLE_Msk) != 0u)
    {
      uint32_t shift =
          ((old_rasr & MPU_RASR_SIZE_Msk) >> MPU_RASR_SIZE_Pos) + 1u;
      bool force_wt = (SCB->CACR & SCB_CACR_FORCEWT_Msk) != 0u;
      bool siwt = (SCB->CACR & SCB_CACR_SIWT_Msk) != 0u;
      bool was_accessible = stm32h7_mpu_ap_is_accessible(old_rasr);

      out->was_enabled = true;
      out->was_exec = was_accessible && ((old_rasr & MPU_RASR_XN_Msk) == 0u);
      out->was_cacheable =
          (stm32h7_mpu_decode_rasr_policy(old_rasr, force_wt, siwt) !=
           OS_CACHE_POLICY_NONE);
      if (shift == 32u)
        {
          out->full_4g = true;
        }
      else if (shift >= 5u && shift <= 31u)
        {
          out->old_size = UINT32_C(1) << shift;
          out->old_base = old_rbar & ~(out->old_size - 1u);
        }
    }
}

/* Update a single external region slot (R10..R13) atomically while keeping
 * MPU->CTRL ENABLED so Region 0 (NO_ACCESS) never drops during runtime.
 */
static void mpu_update_region_atomic(MPU_Region_InitTypeDef *reg)
{
  mpu_region_snapshot snap;
  uint32_t primask;
  uint32_t saved_rnr;
  bool dcache_on;
  bool icache_on;

  primask = __get_PRIMASK();
  __disable_irq();
  saved_rnr = MPU->RNR;
  dcache_on = (SCB->CCR & SCB_CCR_DC_Msk) != 0u;
  icache_on = (SCB->CCR & SCB_CCR_IC_Msk) != 0u;
  mpu_snapshot_region_locked(reg->Number, &snap);

  /* Clean dirty lines of previously cacheable RAM (R10/R11) while still
   * mapped Normal Cacheable and PRIMASK is set (promoting >= 32 KB or
   * wraparound to set/way clean_dcache_all to avoid long MVA loops).
   */
  if (dcache_on && snap.was_enabled && snap.was_cacheable &&
      (reg->Number == MPU_REGION_NUMBER10 ||
       reg->Number == MPU_REGION_NUMBER11))
    {
      if (snap.full_4g || snap.old_size >= UINT32_C(32768) ||
          (snap.old_size > 0u && snap.old_base > UINT32_MAX - snap.old_size))
        {
          up_clean_dcache_all();
        }
      else if (snap.old_size > 0u)
        {
          up_clean_dcache((uintptr_t)snap.old_base,
                          (uintptr_t)(snap.old_base + snap.old_size));
        }
    }

  /* ARMv7-M §B3.5.7: disable ONLY the target region slot before mutating
   * RBAR/RASR, leaving MPU->CTRL enabled to preserve R0 background guard.
   */
  __DMB();
  MPU->RNR = reg->Number;
  CLEAR_BIT(MPU->RASR, MPU_RASR_ENABLE_Msk);
  __DSB();
  __ISB();

  /* Purge cached linefills (for ALL R10..R13, incl. XIP Flash windows) via
   * fast set/way up_flush_dcache_all() (~5 us vs millions of DCIMVAC ops).
   */
  if (dcache_on && snap.was_enabled && snap.was_cacheable &&
      (snap.full_4g || snap.old_size > 0u))
    {
      up_flush_dcache_all();
    }

  if (icache_on && snap.was_enabled && snap.was_exec &&
      (snap.full_4g || snap.old_size > 0u))
    {
      up_invalidate_icache_all();
    }

  if (reg->Enable == MPU_REGION_ENABLE)
    {
      HAL_MPU_ConfigRegion(reg);
    }

  MPU->RNR = saved_rnr;
  __DSB();
  __ISB();
  __set_PRIMASK(primask);
}

static bool addr_in_live_region(uint8_t region_number,
                                uintptr_t addr_a,
                                uintptr_t addr_b)
{
  mpu_region_snapshot snap;
  uint32_t primask = __get_PRIMASK();
  uint32_t saved_rnr;
  uint64_t base64;
  uint64_t end64;

  __disable_irq();
  saved_rnr = MPU->RNR;
  mpu_snapshot_region_locked(region_number, &snap);
  MPU->RNR = saved_rnr;
  __set_PRIMASK(primask);

  if (!snap.was_enabled || (!snap.full_4g && snap.old_size == 0u))
    {
      return false;
    }

  base64 = snap.full_4g ? 0u : (uint64_t)snap.old_base;
  end64  = snap.full_4g ? (UINT64_C(1) << 32)
                        : (base64 + (uint64_t)snap.old_size);
  return ((uint64_t)addr_a >= base64 && (uint64_t)addr_a < end64) ||
         ((uint64_t)addr_b >= base64 && (uint64_t)addr_b < end64);
}

static os_result validate_external_window(uint32_t base_addr,
                                          uint32_t size_bytes,
                                          uint32_t win_start,
                                          uint64_t win_end,
                                          uint16_t detail_base,
                                          uint8_t *out_mpu_size)
{
  bool size_ok = false;
  uint8_t mpu_size = mpu_size_encoding(size_bytes, &size_ok);
  uint64_t end_addr;

  if (!size_ok)
    {
      return MPU_RES_DET(OS_INVALID_ARGUMENT, (uint16_t)(detail_base + 2u));
    }

  if ((base_addr & (size_bytes - 1u)) != 0u)
    {
      return MPU_RES_DET(OS_ALIGNMENT_ERROR, (uint16_t)(detail_base + 3u));
    }

  end_addr = (uint64_t)base_addr + (uint64_t)size_bytes;
  if (base_addr < win_start || end_addr > win_end)
    {
      return MPU_RES_DET(OS_INVALID_ARGUMENT, (uint16_t)(detail_base + 4u));
    }

  if (out_mpu_size != NULL)
    {
      *out_mpu_size = mpu_size;
    }

  return OS_RESULT_OK;
}

static os_result validate_external_flash_internal(uint8_t region_number,
                                                  uint32_t base_addr,
                                                  uint32_t size_bytes,
                                                  uint8_t *out_mpu_size)
{
  uint32_t win_start;
  uint64_t win_end;

  if (region_number == MPU_REGION_NUMBER12)
    {
      win_start = UINT32_C(0x90000000);
      win_end   = UINT64_C(0xA0000000);
    }
  else if (region_number == MPU_REGION_NUMBER13)
    {
      win_start = UINT32_C(0x70000000);
      win_end   = UINT64_C(0x80000000);
    }
  else
    {
      return MPU_RES_DET(OS_INVALID_ARGUMENT, 11u);
    }

  return validate_external_window(base_addr, size_bytes,
                                  win_start, win_end, 10u, out_mpu_size);
}

os_result stm32h7_mpu_config_external_ram(uint8_t region_number,
                                          uint32_t base_addr,
                                          uint32_t size_bytes,
                                          os_cache_policy cache_policy,
                                          bool allow_execute,
                                          bool read_only)
{
  MPU_Region_InitTypeDef reg = { 0 };
  uint8_t mpu_size = 0u;
  os_result rc;

  if (region_number != MPU_REGION_NUMBER10 &&
      region_number != MPU_REGION_NUMBER11)
    {
      return MPU_RES_DET(OS_INVALID_ARGUMENT, 1u);
    }

  rc = validate_external_window(base_addr, size_bytes,
                                UINT32_C(0xC0000000), UINT64_C(0xE0000000),
                                0u, &mpu_size);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  reg.Enable           = MPU_REGION_ENABLE;
  reg.Number           = region_number;
  reg.BaseAddress      = base_addr;
  reg.Size             = mpu_size;
  reg.SubRegionDisable = 0x00u;
  reg.AccessPermission = read_only ? MPU_REGION_PRIV_RO_URO :
                                     MPU_REGION_FULL_ACCESS;
  reg.DisableExec      = allow_execute ? MPU_INSTRUCTION_ACCESS_ENABLE :
                                         MPU_INSTRUCTION_ACCESS_DISABLE;
  reg.IsShareable      = MPU_ACCESS_NOT_SHAREABLE;

  switch (cache_policy)
    {
      case OS_CACHE_POLICY_WRITE_BACK:
        reg.TypeExtField = MPU_TEX_LEVEL1;
        reg.IsCacheable  = MPU_ACCESS_CACHEABLE;
        reg.IsBufferable = MPU_ACCESS_BUFFERABLE;
        break;
      case OS_CACHE_POLICY_WRITE_THROUGH:
        reg.TypeExtField = MPU_TEX_LEVEL0;
        reg.IsCacheable  = MPU_ACCESS_CACHEABLE;
        reg.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
        break;
      case OS_CACHE_POLICY_NONE:
        reg.TypeExtField = MPU_TEX_LEVEL1;
        reg.IsCacheable  = MPU_ACCESS_NOT_CACHEABLE;
        reg.IsBufferable = MPU_ACCESS_NOT_BUFFERABLE;
        break;
      default:
        return MPU_RES_DET(OS_INVALID_ARGUMENT, 5u);
    }

  mpu_update_region_atomic(&reg);
  return OS_RESULT_OK;
}

os_result stm32h7_mpu_validate_external_flash(uint8_t region_number,
                                              uint32_t base_addr,
                                              uint32_t size_bytes)
{
  return validate_external_flash_internal(region_number, base_addr,
                                          size_bytes, NULL);
}

os_result stm32h7_mpu_config_external_flash(uint8_t region_number,
                                            uint32_t base_addr,
                                            uint32_t size_bytes,
                                            bool allow_execute)
{
  MPU_Region_InitTypeDef reg = { 0 };
  uint8_t mpu_size = 0u;
  os_result res;

  res = validate_external_flash_internal(region_number, base_addr,
                                         size_bytes, &mpu_size);
  if (res.code != OS_OK)
    {
      return res;
    }

  reg.Enable           = MPU_REGION_ENABLE;
  reg.Number           = region_number;
  reg.BaseAddress      = base_addr;
  reg.Size             = mpu_size;
  reg.SubRegionDisable = 0x00u;
  reg.AccessPermission = MPU_REGION_PRIV_RO_URO;
  reg.DisableExec      = allow_execute ? MPU_INSTRUCTION_ACCESS_ENABLE :
                                         MPU_INSTRUCTION_ACCESS_DISABLE;
  /* Normal Write-Through, Not-Shareable (TEX=0, C=1, B=0, S=0), matching R2 */
  reg.TypeExtField     = MPU_TEX_LEVEL0;
  reg.IsCacheable      = MPU_ACCESS_CACHEABLE;
  reg.IsBufferable     = MPU_ACCESS_NOT_BUFFERABLE;
  reg.IsShareable      = MPU_ACCESS_NOT_SHAREABLE;

  mpu_update_region_atomic(&reg);
  return OS_RESULT_OK;
}

void stm32h7_mpu_disable_region(uint8_t region_number)
{
  MPU_Region_InitTypeDef reg = { 0 };

  if (region_number != MPU_REGION_NUMBER10 &&
      region_number != MPU_REGION_NUMBER11 &&
      region_number != MPU_REGION_NUMBER12 &&
      region_number != MPU_REGION_NUMBER13)
    {
      return;
    }

  reg.Enable = MPU_REGION_DISABLE;
  reg.Number = region_number;
  mpu_update_region_atomic(&reg);
}

void stm32h7_mpu_reset_external_regions(void)
{
  volatile uint8_t stack_anchor = 0u;
  uintptr_t sp_addr = (uintptr_t)&stack_anchor;
  uintptr_t self_pc =
      (uintptr_t)&stm32h7_mpu_reset_external_regions & ~(uintptr_t)1u;
  uintptr_t ret_pc =
      (uintptr_t)__builtin_return_address(0) & ~(uintptr_t)1u;

  if (!addr_in_live_region(MPU_REGION_NUMBER10, sp_addr, ret_pc))
    {
      stm32h7_mpu_disable_region(MPU_REGION_NUMBER10);
    }

  if (!addr_in_live_region(MPU_REGION_NUMBER11, sp_addr, ret_pc))
    {
      stm32h7_mpu_disable_region(MPU_REGION_NUMBER11);
    }

  if (!addr_in_live_region(MPU_REGION_NUMBER12, self_pc, ret_pc))
    {
      stm32h7_mpu_disable_region(MPU_REGION_NUMBER12);
    }

  if (!addr_in_live_region(MPU_REGION_NUMBER13, self_pc, ret_pc))
    {
      stm32h7_mpu_disable_region(MPU_REGION_NUMBER13);
    }
}
