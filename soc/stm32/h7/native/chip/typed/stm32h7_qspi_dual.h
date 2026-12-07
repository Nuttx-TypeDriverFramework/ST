/* Pure-C, zero-HAL STM32H7 QUADSPI Dual-Flash geometry & interleaving helpers.
 *
 * Shared directly between stm32h7_qspi_flash.c and Host Clang ASan/UBSan tests
 * (nuttx/drivers/typed/tests/test_qspi_dual_geom.c) so there is a single source
 * of truth for Dual-Flash byte interleaving, even-address/even-length splitters,
 * and defensive boundary/overflow guards.
 */
#ifndef __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_QSPI_DUAL_H
#define __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_QSPI_DUAL_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct stm32h7_qspi_read_plan
{
  bool     has_head;     /* Dual-Flash odd start: read 2 B at head_hw_addr, take pair[1] */
  uint32_t head_hw_addr; /* Even logical address for 2-byte head read */
  uint32_t mid_addr;     /* Even logical address in Dual-Flash (exact offset in single-bank) */
  uint32_t mid_len;      /* Even byte count in Dual-Flash (full len in single-bank) */
  bool     has_tail;     /* Dual-Flash odd end: read 2 B at tail_hw_addr, take pair[0] */
  uint32_t tail_hw_addr; /* Even logical address for 2-byte tail read */
} stm32h7_qspi_read_plan;

typedef struct stm32h7_qspi_write_plan
{
  uint32_t hw_addr;      /* Even logical address in Dual-Flash (exact addr in single-bank) */
  uint32_t hw_len;       /* Even transfer length <= page_size in Dual-Flash (chunk_len in single) */
  uint32_t chunk_len;    /* Caller payload bytes consumed in this page slice */
  uint8_t  lead_pad;     /* 0 or 1 leading 0xFF pad byte (Dual-Flash odd addr) */
  uint8_t  trail_pad;    /* 0 or 1 trailing 0xFF pad byte (Dual-Flash odd end) */
} stm32h7_qspi_write_plan;

static inline bool stm32h7_qspi_decode_jedec(bool is_dual,
                                             const uint8_t *raw,
                                             uint32_t expected,
                                             uint32_t *out_b1,
                                             uint32_t *out_b2)
{
  uint32_t b1;
  uint32_t b2;

  if (raw == NULL)
    {
      return false;
    }

  if (is_dual)
    {
      /* RM0433: Dual-Flash RDID (0x9F) interleaves Bank 1 at even bytes and Bank 2 at odd bytes */
      b1 = ((uint32_t)raw[0] << 16) | ((uint32_t)raw[2] << 8) | (uint32_t)raw[4];
      b2 = ((uint32_t)raw[1] << 16) | ((uint32_t)raw[3] << 8) | (uint32_t)raw[5];
    }
  else
    {
      b1 = ((uint32_t)raw[0] << 16) | ((uint32_t)raw[1] << 8) | (uint32_t)raw[2];
      b2 = b1;
    }

  if (out_b1 != NULL)
    {
      *out_b1 = b1;
    }

  if (out_b2 != NULL)
    {
      *out_b2 = b2;
    }

  if (expected == 0u || (expected & UINT32_C(0xFF000000)) != 0u)
    {
      return false;
    }

  return is_dual ? (b1 == expected && b2 == expected) : (b1 == expected);
}

static inline bool stm32h7_qspi_sr_all_clear(bool is_dual,
                                             const uint8_t *sr,
                                             uint8_t mask)
{
  if (sr == NULL)
    {
      return false;
    }

  if (is_dual)
    {
      return ((uint8_t)((sr[0] | sr[1]) & mask)) == 0u;
    }

  return ((uint8_t)(sr[0] & mask)) == 0u;
}

static inline bool stm32h7_qspi_sr_all_set(bool is_dual,
                                           const uint8_t *sr,
                                           uint8_t mask)
{
  if (sr == NULL)
    {
      return false;
    }

  if (is_dual)
    {
      return ((uint8_t)((sr[0] & sr[1]) & mask)) == mask;
    }

  return ((uint8_t)(sr[0] & mask)) == mask;
}

static inline bool stm32h7_qspi_plan_read_split(bool is_dual,
                                                uint32_t total_bytes,
                                                uint32_t offset,
                                                uint32_t len,
                                                stm32h7_qspi_read_plan *out)
{
  if (out == NULL ||
      offset > total_bytes ||
      len > total_bytes - offset ||
      (is_dual && (total_bytes & 1u) != 0u))
    {
      return false;
    }

  memset(out, 0, sizeof(*out));
  if (len == 0u)
    {
      return true;
    }

  if (!is_dual)
    {
      out->mid_addr = offset;
      out->mid_len  = len;
      return true;
    }

  if ((offset & 1u) != 0u)
    {
      out->has_head     = true;
      out->head_hw_addr = offset & ~UINT32_C(1);
      offset++;
      len--;
    }

  out->mid_addr = offset;
  out->mid_len  = len & ~UINT32_C(1);

  if ((len & 1u) != 0u)
    {
      out->has_tail     = true;
      out->tail_hw_addr = offset + out->mid_len;
    }

  return true;
}

static inline bool stm32h7_qspi_plan_write_page(bool is_dual,
                                                uint32_t total_bytes,
                                                uint32_t page_size,
                                                uint32_t addr,
                                                uint32_t remaining,
                                                stm32h7_qspi_write_plan *out)
{
  uint32_t page_off;
  uint32_t chunk;
  uint32_t lead;
  uint32_t hw_addr;
  uint32_t hw_len;
  uint32_t trail;

  if (out == NULL ||
      page_size == 0u ||
      (page_size & (page_size - 1u)) != 0u ||
      (is_dual && page_size < 2u) ||
      (is_dual && (total_bytes & 1u) != 0u) ||
      addr > total_bytes ||
      remaining > total_bytes - addr)
    {
      return false;
    }

  memset(out, 0, sizeof(*out));
  if (remaining == 0u)
    {
      return true;
    }

  page_off = addr & (page_size - 1u);
  chunk    = page_size - page_off;
  if (chunk > remaining)
    {
      chunk = remaining;
    }

  out->chunk_len = chunk;
  if (!is_dual)
    {
      out->hw_addr   = addr;
      out->hw_len    = chunk;
      out->lead_pad  = 0u;
      out->trail_pad = 0u;
      return true;
    }

  lead    = addr & 1u;
  hw_addr = addr & ~UINT32_C(1);
  hw_len  = (lead + chunk + 1u) & ~UINT32_C(1);
  trail   = hw_len - lead - chunk;

  out->hw_addr   = hw_addr;
  out->hw_len    = hw_len;
  out->lead_pad  = (uint8_t)lead;
  out->trail_pad = (uint8_t)trail;
  return true;
}

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_QSPI_DUAL_H */
