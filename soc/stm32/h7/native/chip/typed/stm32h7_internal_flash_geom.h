/* Pure-C, zero-HAL STM32H7 on-chip Internal Flash safety geometry helpers.
 *
 * Shared directly between stm32h7_internal_flash.c and Host Clang ASan/UBSan
 * tests (nuttx/drivers/typed/tests/test_internal_flash_geom.c) so there is a
 * single source of truth for Per-Bank boundary checks, linker-symbol clamping,
 * Sector 0 exclusion, firmware LMA overlap defense, bank/sector mapping,
 * same-bank RWW detection, and 256-bit ECC Flash Word validation.
 */
#ifndef __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_INTERNAL_FLASH_GEOM_H
#define __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_INTERNAL_FLASH_GEOM_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum stm32h7_iflash_geom_err
{
  STM32H7_IFLASH_GEOM_OK             = 0u,
  STM32H7_IFLASH_GEOM_BAD_ARGS       = 1u,
  STM32H7_IFLASH_GEOM_OUT_OF_FLASH   = 2u,
  STM32H7_IFLASH_GEOM_SECTOR0_BANNED = 3u,
  STM32H7_IFLASH_GEOM_FW_BOUNDS      = 4u,
  STM32H7_IFLASH_GEOM_FW_OVERLAP     = 5u
} stm32h7_iflash_geom_err;

static inline bool stm32h7_iflash_regions_overlap(uint64_t a_base,
                                                  uint64_t a_size,
                                                  uint64_t b_base,
                                                  uint64_t b_size)
{
  uint64_t a_end;
  uint64_t b_end;

  if (a_size == 0u || b_size == 0u)
    {
      return false;
    }

  /* Fail-closed on 64-bit wrap-around */
  if (a_base > UINT64_MAX - a_size || b_base > UINT64_MAX - b_size)
    {
      return true;
    }

  a_end = a_base + a_size;
  b_end = b_base + b_size;
  return (a_base < b_end) && (b_base < a_end);
}

static inline stm32h7_iflash_geom_err stm32h7_iflash_validate_region(
    bool is_dual_bank,
    uint64_t bank1_base,
    uint64_t bank2_base,       /* ignored when !is_dual_bank */
    uint64_t bank_size,        /* per-bank physical bytes (FLASH_BANK_SIZE) */
    uint64_t linker_flash_base,/* __os_flash_base */
    uint64_t linker_flash_end, /* __os_flash_end */
    uint32_t sector_bytes,     /* compile-time FLASH_SECTOR_SIZE (131072u) */
    uint64_t fw_start,         /* __os_firmware_flash_start */
    uint64_t fw_end,           /* __os_firmware_flash_end */
    uint64_t region_base,
    uint64_t region_size)
{
  uint64_t sector_u64;
  uint64_t sector_mask;
  uint64_t b1_end;
  uint64_t b2_end = 0u;
  uint64_t max_bank_end;
  uint64_t region_end;
  uint64_t fw_prot_start;
  uint64_t fw_prot_end;
  bool in_bank;

  /* 1. Geometry and overflow sanity */
  if (sector_bytes == 0u || (sector_bytes & (sector_bytes - 1u)) != 0u)
    {
      return STM32H7_IFLASH_GEOM_BAD_ARGS;
    }

  sector_u64  = (uint64_t)sector_bytes;
  sector_mask = sector_u64 - 1u;

  if (bank_size == 0u ||
      (bank_size & sector_mask) != 0u ||
      (bank1_base & sector_mask) != 0u ||
      bank1_base > UINT64_MAX - bank_size)
    {
      return STM32H7_IFLASH_GEOM_BAD_ARGS;
    }

  b1_end = bank1_base + bank_size;
  max_bank_end = b1_end;

  if (is_dual_bank)
    {
      if ((bank2_base & sector_mask) != 0u ||
          bank2_base < b1_end ||
          bank2_base > UINT64_MAX - bank_size)
        {
          return STM32H7_IFLASH_GEOM_BAD_ARGS;
        }

      b2_end = bank2_base + bank_size;
      max_bank_end = b2_end;
    }

  if (region_size == 0u ||
      region_base > UINT64_MAX - region_size ||
      (region_base & sector_mask) != 0u ||
      (region_size & sector_mask) != 0u)
    {
      return STM32H7_IFLASH_GEOM_BAD_ARGS;
    }

  region_end = region_base + region_size;

  /* 2. Per-Bank physical window + strong linker symbol clamping */
  if (linker_flash_end <= linker_flash_base ||
      region_base < linker_flash_base ||
      region_end > linker_flash_end)
    {
      return STM32H7_IFLASH_GEOM_OUT_OF_FLASH;
    }

  if (!is_dual_bank)
    {
      in_bank = (region_base >= bank1_base) && (region_end <= b1_end);
    }
  else
    {
      bool in_b1 = (region_base >= bank1_base) && (region_end <= b1_end);
      bool in_b2 = (region_base >= bank2_base) && (region_end <= b2_end);
      bool contiguous = (b1_end == bank2_base) &&
                        (region_base >= bank1_base) &&
                        (region_end <= b2_end);
      in_bank = in_b1 || in_b2 || contiguous;
    }

  if (!in_bank)
    {
      return STM32H7_IFLASH_GEOM_OUT_OF_FLASH;
    }

  /* 3. Sector 0 vector-table ban */
  if (region_base < bank1_base + sector_u64)
    {
      return STM32H7_IFLASH_GEOM_SECTOR0_BANNED;
    }

  /* 4. Firmware LMA bounds and overflow-guarded sector-aligned protection */
  if (fw_end <= fw_start ||
      fw_end > UINT64_MAX - sector_mask ||
      fw_start < bank1_base ||
      fw_start < linker_flash_base ||
      fw_end > linker_flash_end ||
      fw_end > max_bank_end)
    {
      return STM32H7_IFLASH_GEOM_FW_BOUNDS;
    }

  fw_prot_start = fw_start & ~sector_mask;
  fw_prot_end   = (fw_end + sector_mask) & ~sector_mask;
  if (fw_prot_end <= fw_prot_start)
    {
      return STM32H7_IFLASH_GEOM_FW_BOUNDS;
    }

  if (stm32h7_iflash_regions_overlap(region_base,
                                     region_size,
                                     fw_prot_start,
                                     fw_prot_end - fw_prot_start))
    {
      return STM32H7_IFLASH_GEOM_FW_OVERLAP;
    }

  return STM32H7_IFLASH_GEOM_OK;
}

static inline bool stm32h7_iflash_addr_to_bank_sector(
    bool is_dual_bank,
    uint64_t bank1_base,
    uint64_t bank2_base,       /* ignored when !is_dual_bank */
    uint64_t bank_size,
    uint32_t sector_bytes,     /* compile-time FLASH_SECTOR_SIZE (131072u) */
    uint64_t phys_addr,
    uint32_t *out_bank_index,  /* 1 or 2 */
    uint32_t *out_sector_index)/* 0..7 */
{
  uint64_t sector_u64;
  uint64_t sector_mask;
  uint64_t b1_end;

  if (out_bank_index == NULL ||
      out_sector_index == NULL ||
      sector_bytes == 0u ||
      (sector_bytes & (sector_bytes - 1u)) != 0u)
    {
      return false;
    }

  sector_u64  = (uint64_t)sector_bytes;
  sector_mask = sector_u64 - 1u;

  if (bank_size == 0u ||
      (bank_size & sector_mask) != 0u ||
      bank1_base > UINT64_MAX - bank_size)
    {
      return false;
    }

  b1_end = bank1_base + bank_size;
  if (phys_addr >= bank1_base && phys_addr < b1_end)
    {
      *out_bank_index   = 1u;
      *out_sector_index = (uint32_t)((phys_addr - bank1_base) / sector_u64);
      return true;
    }

  if (is_dual_bank)
    {
      if (bank2_base < b1_end || bank2_base > UINT64_MAX - bank_size)
        {
          return false;
        }

      if (phys_addr >= bank2_base && phys_addr < bank2_base + bank_size)
        {
          *out_bank_index   = 2u;
          *out_sector_index = (uint32_t)((phys_addr - bank2_base) / sector_u64);
          return true;
        }
    }

  return false;
}

static inline bool stm32h7_iflash_addr_is_same_bank_as_fw(
    bool is_dual_bank,
    uint64_t bank1_base,
    uint64_t bank2_base,       /* ignored when !is_dual_bank */
    uint64_t bank_size,
    uint64_t fw_start,
    uint64_t fw_end,
    uint64_t phys_addr)
{
  uint64_t b1_end;
  uint64_t b2_end;
  uint8_t fw_mask = 0u;
  uint8_t addr_mask = 0u;

  if (!is_dual_bank)
    {
      return true;
    }

  if (bank_size == 0u ||
      bank1_base > UINT64_MAX - bank_size ||
      fw_end <= fw_start)
    {
      return true;
    }

  b1_end = bank1_base + bank_size;
  if (bank2_base < b1_end || bank2_base > UINT64_MAX - bank_size)
    {
      return true;
    }

  b2_end = bank2_base + bank_size;

  if (fw_start < b1_end && fw_end > bank1_base)
    {
      fw_mask |= 1u;
    }

  if (fw_start < b2_end && fw_end > bank2_base)
    {
      fw_mask |= 2u;
    }

  if (phys_addr >= bank1_base && phys_addr < b1_end)
    {
      addr_mask = 1u;
    }
  else if (phys_addr >= bank2_base && phys_addr < b2_end)
    {
      addr_mask = 2u;
    }
  else
    {
      /* Conservative fail-safe for out-of-window address */
      return true;
    }

  return (fw_mask & addr_mask) != 0u;
}

static inline bool stm32h7_iflash_validate_write_span(uint64_t region_size,
                                                      uint32_t word_bytes,
                                                      uint64_t offset,
                                                      uint32_t len)
{
  uint64_t word_mask;

  if (word_bytes == 0u || (word_bytes & (word_bytes - 1u)) != 0u)
    {
      return false;
    }

  word_mask = (uint64_t)(word_bytes - 1u);
  if (offset > UINT64_MAX - (uint64_t)len)
    {
      return false;
    }

  if (offset > region_size || (uint64_t)len > region_size - offset)
    {
      return false;
    }

  if ((offset & word_mask) != 0u || ((uint64_t)len & word_mask) != 0u)
    {
      return false;
    }

  return true;
}

static inline bool stm32h7_iflash_is_erased_word(const uint8_t *buf,
                                                 uint32_t word_bytes)
{
  uint32_t i;

  if (buf == NULL || word_bytes == 0u)
    {
      return false;
    }

  for (i = 0u; i < word_bytes; i++)
    {
      if (buf[i] != 0xFFu)
        {
          return false;
        }
    }

  return true;
}

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_INTERNAL_FLASH_GEOM_H */
