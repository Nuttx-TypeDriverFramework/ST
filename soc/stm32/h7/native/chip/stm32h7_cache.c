/* STM32H7 Cortex-M7 D-Cache maintenance ops & live MPU/SCB policy inspection */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <arch/chip/stm32h7_cache.h>
#include <arch/chip/stm32h7_mpu.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>

#include "stm32h7_boot_internal.h"

#define CACHE_RES(c) ((os_result){ (c), OS_DOMAIN_MEMORY, 0u, 0u })

typedef enum mpu_subregion_match
{
  MPU_SUBREG_TRANSPARENT = 0u,
  MPU_SUBREG_ACTIVE_ALL  = 1u,
  MPU_SUBREG_PARTIAL     = 2u
} mpu_subregion_match;

static void stm32h7_dcache_clean(uintptr_t addr, size_t len)
{
#ifndef CONFIG_ARCH_DCACHE
  (void)addr;
#endif
  if (len > 0u && addr <= UINTPTR_MAX - len)
    {
      up_clean_dcache(addr, addr + len);
      __DSB();
    }
}

static void stm32h7_dcache_invalidate(uintptr_t addr, size_t len)
{
#ifndef CONFIG_ARCH_DCACHE
  (void)addr;
#endif
  if (len > 0u && addr <= UINTPTR_MAX - len)
    {
      up_invalidate_dcache(addr, addr + len);
      __DSB();
    }
}

static void stm32h7_dcache_clean_invalidate(uintptr_t addr, size_t len)
{
#ifndef CONFIG_ARCH_DCACHE
  (void)addr;
#endif
  if (len > 0u && addr <= UINTPTR_MAX - len)
    {
      up_flush_dcache(addr, addr + len);
      __DSB();
    }
}

const os_cache_ops g_stm32h7_cache_ops =
{
  .clean = stm32h7_dcache_clean,
  .invalidate = stm32h7_dcache_invalidate,
  .clean_invalidate = stm32h7_dcache_clean_invalidate
};

/* Decode ARMv7-M MPU RASR AP/XN per ARMv7-M ARM Table B3-15 (privileged) */
static uint8_t decode_mpu_rasr_access(uint32_t rasr)
{
  uint32_t ap = (rasr & MPU_RASR_AP_Msk) >> MPU_RASR_AP_Pos;
  bool xn = (rasr & MPU_RASR_XN_Msk) != 0u;
  uint8_t access;

  switch (ap)
    {
      case 0u: /* MPU_REGION_NO_ACCESS */
        return OS_MEMORY_ACCESS_NONE;
      case 1u: /* MPU_REGION_PRIV_RW */
      case 2u: /* MPU_REGION_PRIV_RW_URO */
      case 3u: /* MPU_REGION_FULL_ACCESS */
        access = OS_MEMORY_ACCESS_RW;
        break;
      case 5u: /* MPU_REGION_PRIV_RO */
      case 6u: /* MPU_REGION_PRIV_RO_URO */
      case 7u: /* RO */
        access = OS_MEMORY_ACCESS_READ;
        break;
      default:
        return OS_MEMORY_ACCESS_NONE;
    }

  if (!xn)
    {
      access |= OS_MEMORY_ACCESS_EXECUTE;
    }

  return access;
}

/* Decode ARMv7-M MPU RASR TEX/C/B per ARMv7-M ARM Table B3-13 */
uint8_t stm32h7_mpu_decode_rasr_policy(uint32_t rasr, bool force_wt, bool siwt)
{
  uint32_t tex = (rasr & MPU_RASR_TEX_Msk) >> MPU_RASR_TEX_Pos;
  bool c = (rasr & MPU_RASR_C_Msk) != 0u;
  bool b = (rasr & MPU_RASR_B_Msk) != 0u;
  bool shareable = (rasr & MPU_RASR_S_Msk) != 0u;
  uint8_t base_policy;

  /* Inaccessible regions (AP == 0 NO_ACCESS, AP == 4 Reserved) are not cacheable */
  if (!stm32h7_mpu_ap_is_accessible(rasr))
    {
      return OS_CACHE_POLICY_NONE;
    }

  if (tex == 0u)
    {
      if (!c)
        {
          return OS_CACHE_POLICY_NONE;
        }

      base_policy = b ? OS_CACHE_POLICY_WRITE_BACK :
                        OS_CACHE_POLICY_WRITE_THROUGH;
    }
  else if (tex == 1u)
    {
      if (!c || !b)
        {
          return OS_CACHE_POLICY_NONE;
        }

      base_policy = OS_CACHE_POLICY_WRITE_BACK;
    }
  else if ((tex & 4u) != 0u)
    {
      /* TEX = 0b1BB: Cortex-M7 L1 D-Cache policy is governed by Inner C,B */
      if (!c && !b)
        {
          return OS_CACHE_POLICY_NONE;
        }

      base_policy = (c && !b) ? OS_CACHE_POLICY_WRITE_THROUGH :
                                OS_CACHE_POLICY_WRITE_BACK;
    }
  else
    {
      /* tex == 2 (Non-shared Device) or tex == 3 (Reserved) */
      return OS_CACHE_POLICY_NONE;
    }

  /* On Cortex-M7, Shareable (S=1) cacheable Normal regions are Non-Cacheable
   * when CACR.SIWT == 0, or forced Write-Through when CACR.SIWT == 1.
   */
  if (shareable)
    {
      return siwt ? OS_CACHE_POLICY_WRITE_THROUGH : OS_CACHE_POLICY_NONE;
    }

  if (force_wt && base_policy == OS_CACHE_POLICY_WRITE_BACK)
    {
      return OS_CACHE_POLICY_WRITE_THROUGH;
    }

  return base_policy;
}

/* Decode ARMv7-M default system address map (Table B3-1) under PRIVDEFENA */
static uint8_t decode_default_map_policy(uintptr_t base, bool force_wt)
{
  switch ((uint32_t)base >> 29)
    {
      case 0u: /* 0x00000000..0x1FFFFFFF Code: WT */
      case 4u: /* 0x80000000..0x9FFFFFFF External RAM: WT */
        return OS_CACHE_POLICY_WRITE_THROUGH;
      case 1u: /* 0x20000000..0x3FFFFFFF SRAM: WBWA */
      case 3u: /* 0x60000000..0x7FFFFFFF External RAM: WBWA */
        return force_wt ? OS_CACHE_POLICY_WRITE_THROUGH :
                          OS_CACHE_POLICY_WRITE_BACK;
      default: /* 0x40000000..0x5FFFFFFF Periph, 0xA0000000..0xFFFFFFFF Dev/Sys */
        return OS_CACHE_POLICY_NONE;
    }
}

static uint8_t decode_default_map_access(uintptr_t base)
{
  switch ((uint32_t)base >> 29)
    {
      case 0u: /* 0x00000000..0x1FFFFFFF Code/ITCM */
      case 1u: /* 0x20000000..0x3FFFFFFF SRAM */
      case 3u: /* 0x60000000..0x7FFFFFFF External RAM */
      case 4u: /* 0x80000000..0x9FFFFFFF External RAM */
        return (uint8_t)(OS_MEMORY_ACCESS_RW | OS_MEMORY_ACCESS_EXECUTE);
      default:
        return OS_MEMORY_ACCESS_RW;
    }
}

static mpu_subregion_match classify_subregions(uint64_t base,
                                               uint64_t end64,
                                               uint64_t rbar,
                                               uint64_t rend,
                                               uint32_t shift,
                                               uint32_t rasr)
{
  uint32_t srd;
  uint64_t ov_start;
  uint64_t ov_end;
  uint32_t first_sub;
  uint32_t last_sub;
  uint32_t touched;

  if (shift < 8u)
    {
      return MPU_SUBREG_ACTIVE_ALL;
    }

  srd = (rasr & MPU_RASR_SRD_Msk) >> MPU_RASR_SRD_Pos;
  if (srd == 0u)
    {
      return MPU_SUBREG_ACTIVE_ALL;
    }

  ov_start = base > rbar ? base : rbar;
  ov_end = end64 < rend ? end64 : rend;
  first_sub = (uint32_t)((ov_start - rbar) >> (shift - 3u));
  last_sub = (uint32_t)(((ov_end - 1u) - rbar) >> (shift - 3u));
  touched = ((UINT32_C(1) << (last_sub - first_sub + 1u)) - 1u) << first_sub;

  if ((touched & ~srd) == 0u)
    {
      return MPU_SUBREG_TRANSPARENT;
    }

  return (touched & srd) != 0u ? MPU_SUBREG_PARTIAL : MPU_SUBREG_ACTIVE_ALL;
}

static os_result scan_mpu_regions_locked(uint64_t base,
                                         uint64_t end64,
                                         uint32_t ctrl,
                                         uint32_t *out_rasr,
                                         bool *out_matched)
{
  uint32_t dregions =
      (MPU->TYPE & MPU_TYPE_DREGION_Msk) >> MPU_TYPE_DREGION_Pos;
  uint32_t saved_rnr;
  uint32_t matched_rasr = 0u;
  bool has_match = false;
  bool partial_overlap = false;
  uint32_t i;

  if (dregions > 16u)
    {
      return CACHE_RES(OS_UNAVAILABLE);
    }

  saved_rnr = MPU->RNR;
  for (i = 0u; i < dregions; i++)
    {
      uint32_t rasr;
      uint32_t shift;
      uint64_t rbar;
      uint64_t rend;
      mpu_subregion_match sub;

      /* ARMv7-M §B3.5.5: direct MPU->RNR/RBAR/RASR read (no ST HAL getter) */
      MPU->RNR = i;
      rasr = MPU->RASR;
      if ((rasr & MPU_RASR_ENABLE_Msk) == 0u)
        {
          continue;
        }

      shift = ((rasr & MPU_RASR_SIZE_Msk) >> MPU_RASR_SIZE_Pos) + 1u;
      if (shift < 5u)
        {
          MPU->RNR = saved_rnr;
          return CACHE_RES(OS_CONFIG_CONFLICT);
        }

      if (shift >= 32u)
        {
          rbar = 0u;
          rend = UINT64_C(1) << 32;
        }
      else
        {
          uint64_t rsize = UINT64_C(1) << shift;
          rbar = (uint64_t)MPU->RBAR & ~(rsize - 1u);
          rend = rbar + rsize;
        }

      if (end64 <= rbar || base >= rend)
        {
          continue;
        }

      sub = classify_subregions(base, end64, rbar, rend, shift, rasr);
      if (sub == MPU_SUBREG_TRANSPARENT)
        {
          continue;
        }

      if (sub == MPU_SUBREG_ACTIVE_ALL && rbar <= base && end64 <= rend)
        {
          matched_rasr = rasr;
          has_match = true;
          partial_overlap = false;
        }
      else
        {
          partial_overlap = true;
        }
    }

  MPU->RNR = saved_rnr;
  if (partial_overlap ||
      (!has_match && (ctrl & MPU_CTRL_PRIVDEFENA_Msk) == 0u))
    {
      return CACHE_RES(OS_CONFIG_CONFLICT);
    }

  *out_rasr = matched_rasr;
  *out_matched = has_match;
  return OS_RESULT_OK;
}

os_result stm32h7_query_mpu_window_policy(uintptr_t base, size_t length,
                                          uint8_t *out_access,
                                          uint8_t *out_policy,
                                          uint16_t *out_line_bytes)
{
  uint32_t primask;
  uint64_t end64;
  uint32_t ctrl;
  uint32_t matched_rasr = 0u;
  bool has_mpu_match = false;
  bool dcache_on;
  bool force_wt;
  bool siwt;
  uint8_t access;
  uint8_t policy;

  if (out_policy == NULL || out_line_bytes == NULL || length == 0u ||
      base > UINTPTR_MAX - (length - 1u))
    {
      return CACHE_RES(OS_INVALID_ARGUMENT);
    }

  end64 = (uint64_t)base + length;
  primask = __get_PRIMASK();
  __disable_irq();
  ctrl = MPU->CTRL;
  if ((ctrl & MPU_CTRL_ENABLE_Msk) != 0u)
    {
      os_result scan_res = scan_mpu_regions_locked((uint64_t)base, end64, ctrl,
                                                   &matched_rasr,
                                                   &has_mpu_match);
      if (scan_res.code != OS_OK)
        {
          __set_PRIMASK(primask);
          return scan_res;
        }
    }

  if (!has_mpu_match &&
      ((uint32_t)base >> 29) != ((uint32_t)(end64 - 1u) >> 29))
    {
      __set_PRIMASK(primask);
      return CACHE_RES(OS_CONFIG_CONFLICT);
    }

  dcache_on = (SCB->CCR & SCB_CCR_DC_Msk) != 0u;
  force_wt = (SCB->CACR & SCB_CACR_FORCEWT_Msk) != 0u;
  siwt = (SCB->CACR & SCB_CACR_SIWT_Msk) != 0u;
  __set_PRIMASK(primask);

  access = has_mpu_match ?
           decode_mpu_rasr_access(matched_rasr) :
           decode_default_map_access(base);
  if (out_access != NULL)
    {
      *out_access = access;
    }

  if (access == OS_MEMORY_ACCESS_NONE || !dcache_on)
    {
      *out_policy = OS_CACHE_POLICY_NONE;
      *out_line_bytes = 0u;
      return OS_RESULT_OK;
    }

  policy = has_mpu_match ?
           stm32h7_mpu_decode_rasr_policy(matched_rasr, force_wt, siwt) :
           decode_default_map_policy(base, force_wt);

  *out_policy = policy;
  *out_line_bytes = policy == OS_CACHE_POLICY_NONE ?
                    0u : STM32H7_DCACHE_LINE_BYTES;
  return OS_RESULT_OK;
}
