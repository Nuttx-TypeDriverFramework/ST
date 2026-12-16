/* STM32H7 family Typed FMC SDRAM controller driver (Stage 10) */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_cache.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_fmc_sdram.h>
#include <arch/chip/stm32h7_mpu.h>
#include <arch/chip/stm32h7_syscfg.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <syslog.h>
#include <stm32h7_cmsis.h>

#include "stm32h7_res_helpers.h"

#define SDRAM_RES_DET(c, det) \
  ((os_result){ (c), OS_DOMAIN_MEMORY, 0u, (uint16_t)(det) })

#define STM32H7_SDRAM_BANK1_BASE       UINT32_C(0xC0000000)
#define STM32H7_SDRAM_BANK2_BASE       UINT32_C(0xD0000000)
#define STM32H7_SDRAM_MIN_BYTES        (UINT32_C(1) << 20)   /* 1 MB */
#define STM32H7_SDRAM_MAX_BYTES        (UINT32_C(256) << 20) /* 256 MB */
#define STM32H7_SDRAM_PWRUP_DELAY_US   UINT32_C(200)

/* JEDEC Mode Register: Burst Length=1, Sequential, Write Burst=Single (0x0200) */
#define STM32H7_SDRAM_MRD_SINGLE_WRITE UINT32_C(0x0200)

typedef enum stm32h7_sdram_err_detail
{
  SDRAM_ERR_DEV_NULL            = 0u,
  SDRAM_ERR_CFG_NULL            = 1u,
  SDRAM_ERR_BANK1_BASE          = 2u,
  SDRAM_ERR_BANK2_BASE          = 3u,
  SDRAM_ERR_BANK_RANGE          = 4u,
  SDRAM_ERR_BUS_WIDTH           = 6u,
  SDRAM_ERR_COL_BITS            = 7u,
  SDRAM_ERR_ROW_BITS            = 8u,
  SDRAM_ERR_INTERNAL_BANKS      = 9u,
  SDRAM_ERR_SIZE_RANGE          = 10u,
  SDRAM_ERR_SIZE_GEOMETRY       = 11u,
  SDRAM_ERR_CAS_LATENCY         = 12u,
  SDRAM_ERR_CLK_DIVIDER         = 13u,
  SDRAM_ERR_RPIPE_DELAY         = 14u,
  SDRAM_ERR_AUTO_REFRESH_NUM    = 15u,
  SDRAM_ERR_REFRESH_COUNT       = 16u,
  SDRAM_ERR_TIMING_RANGE        = 17u,
  SDRAM_ERR_TIMING_CONSTRAINT   = 18u,
  SDRAM_ERR_CACHE_POLICY        = 19u,
  SDRAM_ERR_SHARED_SDCR1        = 20u,
  SDRAM_ERR_CLOCK_QUERY         = 21u,
  SDRAM_ERR_SDCLK_LIMIT         = 22u,
  SDRAM_ERR_MERGED_TWR_CONFLICT = 23u,
  SDRAM_ERR_IO_COMP_TIMEOUT     = 29u,
  SDRAM_ERR_HAL_INIT            = 30u,
  SDRAM_ERR_CMD_CLK_ENABLE      = 31u,
  SDRAM_ERR_CMD_PALL            = 32u,
  SDRAM_ERR_CMD_AUTOREFRESH     = 33u,
  SDRAM_ERR_CMD_LOAD_MODE       = 34u,
  SDRAM_ERR_REFRESH_RATE        = 35u,
  SDRAM_ERR_SMOKE_TEST          = 36u,
  SDRAM_ERR_WRITE_PROTECT       = 37u
} stm32h7_sdram_err_detail;

typedef struct sdram_active_summary
{
  uint8_t  bank_mask;
  uint8_t  sd_clock_divider;
  uint8_t  read_pipe_delay;
  bool     read_burst;
  uint8_t  max_row_cycle;
  uint8_t  max_rp_delay;
  uint16_t min_refresh_count;
  uint32_t min_twr_plus_trcd;
} sdram_active_summary;

typedef struct sdram_merged_timing
{
  uint8_t  eff_row_cycle;
  uint8_t  eff_rp_delay;
  uint16_t eff_refresh_count;
} sdram_merged_timing;

/* Derive currently active SDRAM bank state strictly from the current boot's
 * READY device table (zero module-global state that could leak across DTB
 * fallback or os_platform_reset()).
 */
static void sdram_collect_active_banks(const os_device_desc *self_dev,
                                       sdram_active_summary *out)
{
  uint32_t count = os_platform_device_count();
  uint32_t i;

  memset(out, 0, sizeof(*out));
  out->min_refresh_count = UINT16_MAX;
  out->min_twr_plus_trcd = UINT32_MAX;

  for (i = 0u; i < count; i++)
    {
      const os_device_desc *other = os_platform_device_at(i);
      const struct stm32h7_fmc_sdram_hw_config *ocfg;
      uint32_t peer_twr_trcd;

      if (other == NULL || other == self_dev ||
          other->driver != &stm32h7_fmc_sdram_driver ||
          os_device_state_load_acq(other) != OS_DEVICE_STATE_READY ||
          other->hw_config == NULL)
        {
          continue;
        }

      ocfg = (const struct stm32h7_fmc_sdram_hw_config *)(uintptr_t)
             other->hw_config;
      if (ocfg->bank != 1u && ocfg->bank != 2u)
        {
          continue;
        }

      if (out->bank_mask == 0u)
        {
          out->sd_clock_divider = ocfg->sd_clock_divider;
          out->read_pipe_delay  = ocfg->read_pipe_delay;
          out->read_burst       = ocfg->read_burst;
        }

      out->bank_mask |= (uint8_t)(1u << (ocfg->bank - 1u));
      if (ocfg->row_cycle > out->max_row_cycle)
        {
          out->max_row_cycle = ocfg->row_cycle;
        }
      if (ocfg->rp_delay > out->max_rp_delay)
        {
          out->max_rp_delay = ocfg->rp_delay;
        }
      if (ocfg->refresh_count < out->min_refresh_count)
        {
          out->min_refresh_count = ocfg->refresh_count;
        }
      peer_twr_trcd = (uint32_t)ocfg->write_recovery + (uint32_t)ocfg->rcd_delay;
      if (peer_twr_trcd < out->min_twr_plus_trcd)
        {
          out->min_twr_plus_trcd = peer_twr_trcd;
        }
    }
}

static void sdram_compute_merged_timing(
    const struct stm32h7_fmc_sdram_hw_config *cfg,
    const sdram_active_summary *active,
    sdram_merged_timing *out)
{
  out->eff_row_cycle     = cfg->row_cycle;
  out->eff_rp_delay      = cfg->rp_delay;
  out->eff_refresh_count = cfg->refresh_count;

  if (active->bank_mask != 0u)
    {
      if (active->max_row_cycle > out->eff_row_cycle)
        {
          out->eff_row_cycle = active->max_row_cycle;
        }
      if (active->max_rp_delay > out->eff_rp_delay)
        {
          out->eff_rp_delay = active->max_rp_delay;
        }
      if (active->min_refresh_count < out->eff_refresh_count)
        {
          out->eff_refresh_count = active->min_refresh_count;
        }
    }
}

static uint8_t sdram_mpu_region_for_bank(uint8_t bank)
{
  return (bank == 1u) ? MPU_REGION_NUMBER10 : MPU_REGION_NUMBER11;
}

static bool timing_in_range(uint8_t v)
{
  return v >= 1u && v <= 16u;
}

static const char *cache_policy_name(uint8_t policy)
{
  switch (policy)
    {
      case OS_CACHE_POLICY_WRITE_BACK:    return "WBWA";
      case OS_CACHE_POLICY_WRITE_THROUGH: return "WT";
      case OS_CACHE_POLICY_NONE:          return "NC";
      default:                            return "UNKNOWN";
    }
}

static uint32_t map_column_bits(uint8_t cols)
{
  switch (cols)
    {
      case 8u:  return FMC_SDRAM_COLUMN_BITS_NUM_8;
      case 9u:  return FMC_SDRAM_COLUMN_BITS_NUM_9;
      case 10u: return FMC_SDRAM_COLUMN_BITS_NUM_10;
      default:  return FMC_SDRAM_COLUMN_BITS_NUM_11;
    }
}

static uint32_t map_row_bits(uint8_t rows)
{
  switch (rows)
    {
      case 11u: return FMC_SDRAM_ROW_BITS_NUM_11;
      case 12u: return FMC_SDRAM_ROW_BITS_NUM_12;
      default:  return FMC_SDRAM_ROW_BITS_NUM_13;
    }
}

static uint32_t map_bus_width(uint8_t width)
{
  switch (width)
    {
      case 8u:  return FMC_SDRAM_MEM_BUS_WIDTH_8;
      case 16u: return FMC_SDRAM_MEM_BUS_WIDTH_16;
      default:  return FMC_SDRAM_MEM_BUS_WIDTH_32;
    }
}

static uint32_t map_cas_latency(uint8_t cas)
{
  switch (cas)
    {
      case 1u: return FMC_SDRAM_CAS_LATENCY_1;
      case 2u: return FMC_SDRAM_CAS_LATENCY_2;
      default: return FMC_SDRAM_CAS_LATENCY_3;
    }
}

static uint32_t map_read_pipe_delay(uint8_t rpipe)
{
  switch (rpipe)
    {
      case 0u: return FMC_SDRAM_RPIPE_DELAY_0;
      case 1u: return FMC_SDRAM_RPIPE_DELAY_1;
      default: return FMC_SDRAM_RPIPE_DELAY_2;
    }
}

static os_result validate_geometry(
    const struct stm32h7_fmc_sdram_hw_config *cfg,
    const sdram_active_summary *active)
{
  uint64_t expected_size;
  uint8_t bank_bit;

  if (cfg->bank == 1u)
    {
      if (cfg->cpu_base != STM32H7_SDRAM_BANK1_BASE)
        {
          return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_BANK1_BASE);
        }
    }
  else if (cfg->bank == 2u)
    {
      if (cfg->cpu_base != STM32H7_SDRAM_BANK2_BASE)
        {
          return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_BANK2_BASE);
        }
    }
  else
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_BANK_RANGE);
    }

  bank_bit = (uint8_t)(1u << (cfg->bank - 1u));
  if ((active->bank_mask & bank_bit) != 0u)
    {
      return SDRAM_RES_DET(OS_ALREADY_EXISTS, cfg->bank);
    }

  if (cfg->bus_width != 8u && cfg->bus_width != 16u && cfg->bus_width != 32u)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_BUS_WIDTH);
    }

  if (cfg->column_bits < 8u || cfg->column_bits > 11u)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_COL_BITS);
    }

  if (cfg->row_bits < 11u || cfg->row_bits > 13u)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_ROW_BITS);
    }

  if (cfg->internal_banks != 2u && cfg->internal_banks != 4u)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_INTERNAL_BANKS);
    }

  if (!stm32h7_is_pow2_u32(cfg->size_bytes) ||
      cfg->size_bytes < STM32H7_SDRAM_MIN_BYTES ||
      cfg->size_bytes > STM32H7_SDRAM_MAX_BYTES)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_SIZE_RANGE);
    }

  expected_size =
      (UINT64_C(1) << ((uint32_t)cfg->row_bits + (uint32_t)cfg->column_bits)) *
      (uint64_t)cfg->internal_banks *
      (uint64_t)(cfg->bus_width / 8u);
  if ((uint64_t)cfg->size_bytes != expected_size)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_SIZE_GEOMETRY);
    }

  return OS_RESULT_OK;
}

static os_result validate_hw_config(
    const struct stm32h7_fmc_sdram_hw_config *cfg,
    const sdram_active_summary *active)
{
  uint32_t self_twr_trcd;
  sdram_merged_timing merged;

  if (cfg == NULL || active == NULL)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_CFG_NULL);
    }

  OS_TRY(validate_geometry(cfg, active));

  if (cfg->cas_latency < 1u || cfg->cas_latency > 3u)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_CAS_LATENCY);
    }

  if (cfg->sd_clock_divider != 2u && cfg->sd_clock_divider != 3u)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_CLK_DIVIDER);
    }

  if (cfg->read_pipe_delay > 2u)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_RPIPE_DELAY);
    }

  if (cfg->auto_refresh_num < 1u || cfg->auto_refresh_num > 16u)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_AUTO_REFRESH_NUM);
    }

  if (cfg->refresh_count < 41u || cfg->refresh_count > 8191u)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_REFRESH_COUNT);
    }

  if (!timing_in_range(cfg->load_to_active) ||
      !timing_in_range(cfg->exit_self_refresh) ||
      !timing_in_range(cfg->self_refresh) ||
      !timing_in_range(cfg->row_cycle) ||
      !timing_in_range(cfg->write_recovery) ||
      !timing_in_range(cfg->rp_delay) ||
      !timing_in_range(cfg->rcd_delay))
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_TIMING_RANGE);
    }

  /* RM0468 / RM0433 FMC_SDTRx constraints (additive form avoids underflow):
   *   tWR + tRCD       >= tRAS
   *   tWR + tRCD + tRP >= tRC
   */
  self_twr_trcd = (uint32_t)cfg->write_recovery + (uint32_t)cfg->rcd_delay;
  if (self_twr_trcd < (uint32_t)cfg->self_refresh ||
      self_twr_trcd + (uint32_t)cfg->rp_delay < (uint32_t)cfg->row_cycle)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_TIMING_CONSTRAINT);
    }

  if (cfg->cache_policy != OS_CACHE_POLICY_NONE &&
      cfg->cache_policy != OS_CACHE_POLICY_WRITE_THROUGH &&
      cfg->cache_policy != OS_CACHE_POLICY_WRITE_BACK)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_CACHE_POLICY);
    }

  /* Dual-bank shared SDCR1 (SDCLK, RBURST, RPIPE) and merged SDTR1 (tRC, tRP) */
  if (active->bank_mask != 0u)
    {
      if (cfg->sd_clock_divider != active->sd_clock_divider ||
          cfg->read_burst != active->read_burst ||
          cfg->read_pipe_delay != active->read_pipe_delay)
        {
          syslog(LOG_ERR,
                 "stm32h7_fmc_sdram: bank%u shared SDCR1 parameters conflict with active bank\n",
                 (unsigned int)cfg->bank);
          return SDRAM_RES_DET(OS_CONFIG_CONFLICT, SDRAM_ERR_SHARED_SDCR1);
        }

      sdram_compute_merged_timing(cfg, active, &merged);
      if (self_twr_trcd + (uint32_t)merged.eff_rp_delay <
              (uint32_t)merged.eff_row_cycle ||
          active->min_twr_plus_trcd + (uint32_t)merged.eff_rp_delay <
              (uint32_t)merged.eff_row_cycle)
        {
          syslog(LOG_ERR,
                 "stm32h7_fmc_sdram: bank%u merged SDTR1 tRC=%u tRP=%u violates tWR constraint\n",
                 (unsigned int)cfg->bank,
                 (unsigned int)merged.eff_row_cycle,
                 (unsigned int)merged.eff_rp_delay);
          return SDRAM_RES_DET(OS_CONFIG_CONFLICT,
                               SDRAM_ERR_MERGED_TWR_CONFLICT);
        }
    }

  return OS_RESULT_OK;
}

static uint32_t smoke_offset_at(uint32_t size_bytes, uint32_t idx, uint32_t p)
{
  if (idx == 0u)
    {
      return 0u;
    }

  if (idx + 1u == p)
    {
      return size_bytes - 4u;
    }

  /* idx in [1 .. p - 2] maps to 1 << (idx + 1): 4, 8, 16, ..., size / 2 */
  return UINT32_C(1) << (idx + 1u);
}

static uint32_t smoke_pattern(uint32_t off)
{
  return UINT32_C(0xA55A0000) ^ (off + UINT32_C(0x13579BDF));
}

static uint32_t smoke_pass_offset(uint32_t size_bytes,
                                  uint32_t p,
                                  bool key_only,
                                  uint32_t idx)
{
  if (!key_only)
    {
      return smoke_offset_at(size_bytes, idx, p);
    }

  if (idx == 0u)
    {
      return 0u;
    }

  return (idx == 1u) ? (size_bytes / 2u) : (size_bytes - 4u);
}

static void sdram_smoke_sync_word(uintptr_t addr,
                                  uint8_t cache_policy,
                                  bool invalidate)
{
  if (invalidate)
    {
      if (cache_policy == OS_CACHE_POLICY_WRITE_BACK)
        {
          g_stm32h7_cache_ops.clean_invalidate(addr, sizeof(uint32_t));
        }
      else if (cache_policy == OS_CACHE_POLICY_WRITE_THROUGH)
        {
          g_stm32h7_cache_ops.invalidate(addr, sizeof(uint32_t));
        }
      else
        {
          __DSB();
        }
    }
  else
    {
      if (cache_policy == OS_CACHE_POLICY_WRITE_BACK)
        {
          g_stm32h7_cache_ops.clean(addr, sizeof(uint32_t));
        }
      else
        {
          __DSB();
        }
    }
}

static bool smoke_run_pass(uint32_t base,
                           uint32_t size_bytes,
                           uint32_t p,
                           uint8_t bank,
                           uint8_t cache_policy,
                           bool key_only,
                           bool invert,
                           uint8_t pass_num)
{
  uint32_t count = key_only ? 3u : p;
  uint32_t i;

  for (i = 0u; i < count; i++)
    {
      uint32_t off = smoke_pass_offset(size_bytes, p, key_only, i);
      volatile uint32_t *word = (volatile uint32_t *)(uintptr_t)(base + off);
      uint32_t pat = smoke_pattern(off);

      *word = invert ? ~pat : pat;
    }

  for (i = 0u; i < count; i++)
    {
      uint32_t off = smoke_pass_offset(size_bytes, p, key_only, i);
      sdram_smoke_sync_word((uintptr_t)(base + off), cache_policy, true);
    }

  for (i = 0u; i < count; i++)
    {
      uint32_t off = smoke_pass_offset(size_bytes, p, key_only, i);
      volatile uint32_t *word = (volatile uint32_t *)(uintptr_t)(base + off);
      uint32_t pat = smoke_pattern(off);
      uint32_t exp = invert ? ~pat : pat;
      uint32_t got = *word;

      if (got != exp)
        {
          syslog(LOG_ERR,
                 "stm32h7_fmc_sdram: bank%u smoke pass%u mismatch at 0x%08lx (exp=0x%08lx got=0x%08lx)\n",
                 (unsigned int)bank,
                 (unsigned int)pass_num,
                 (unsigned long)(base + off),
                 (unsigned long)exp,
                 (unsigned long)got);
          return false;
        }
    }

  return true;
}

static bool stm32h7_fmc_sdram_smoke_test(uint32_t base,
                                         uint32_t size_bytes,
                                         uint8_t bank,
                                         uint8_t cache_policy)
{
  uint32_t p = stm32h7_log2_pow2_u32(size_bytes);
  uint32_t i;

  /* Pass 1: power-of-2 address lines; Pass 2: inverted stuck-bit check */
  if (!smoke_run_pass(base, size_bytes, p, bank, cache_policy, false, false, 1u) ||
      !smoke_run_pass(base, size_bytes, p, bank, cache_policy, true, true, 2u))
    {
      return false;
    }

  /* Leave touched locations zeroed and pushed to physical SDRAM */
  for (i = 0u; i < p; i++)
    {
      uint32_t off = smoke_offset_at(size_bytes, i, p);
      volatile uint32_t *word = (volatile uint32_t *)(uintptr_t)(base + off);

      *word = 0u;
    }

  for (i = 0u; i < p; i++)
    {
      uint32_t off = smoke_offset_at(size_bytes, i, p);
      sdram_smoke_sync_word((uintptr_t)(base + off), cache_policy, false);
    }

  return true;
}

static os_result sdram_send_cmd(SDRAM_HandleTypeDef *hsdram,
                                uint32_t mode,
                                uint32_t target,
                                uint32_t auto_refresh_num,
                                uint32_t mrd,
                                stm32h7_sdram_err_detail err_detail)
{
  FMC_SDRAM_CommandTypeDef cmd;

  memset(&cmd, 0, sizeof(cmd));
  cmd.CommandMode            = mode;
  cmd.CommandTarget          = target;
  cmd.AutoRefreshNumber      = auto_refresh_num;
  cmd.ModeRegisterDefinition = mrd;

  /* Note: ST STM32H7 HAL_SDRAM_SendCommand() performs UNUSED(Timeout) because
   * FMC_SDRAM_SendCommand() executes a single posted SDCMR register write.
   */
  if (HAL_SDRAM_SendCommand(hsdram, &cmd, 0u) != HAL_OK)
    {
      return SDRAM_RES_DET(OS_IO_ERROR, err_detail);
    }

  return OS_RESULT_OK;
}

static os_result sdram_send_jedec_init(
    SDRAM_HandleTypeDef *hsdram,
    const struct stm32h7_fmc_sdram_hw_config *cfg,
    uint16_t eff_refresh_count)
{
  uint32_t target = (cfg->bank == 1u) ? FMC_SDRAM_CMD_TARGET_BANK1 :
                                        FMC_SDRAM_CMD_TARGET_BANK2;
  uint32_t mrd = ((uint32_t)cfg->cas_latency << 4u) |
                 STM32H7_SDRAM_MRD_SINGLE_WRITE;

  OS_TRY(sdram_send_cmd(hsdram, FMC_SDRAM_CMD_CLK_ENABLE, target, 1u, 0u,
                        SDRAM_ERR_CMD_CLK_ENABLE));
  up_udelay(STM32H7_SDRAM_PWRUP_DELAY_US);
  OS_TRY(sdram_send_cmd(hsdram, FMC_SDRAM_CMD_PALL, target, 1u, 0u,
                        SDRAM_ERR_CMD_PALL));
  OS_TRY(sdram_send_cmd(hsdram, FMC_SDRAM_CMD_AUTOREFRESH_MODE, target,
                        cfg->auto_refresh_num, 0u,
                        SDRAM_ERR_CMD_AUTOREFRESH));
  OS_TRY(sdram_send_cmd(hsdram, FMC_SDRAM_CMD_LOAD_MODE, target, 1u, mrd,
                        SDRAM_ERR_CMD_LOAD_MODE));

  if (HAL_SDRAM_ProgramRefreshRate(hsdram, eff_refresh_count) != HAL_OK)
    {
      return SDRAM_RES_DET(OS_IO_ERROR, SDRAM_ERR_REFRESH_RATE);
    }

  return OS_RESULT_OK;
}

static void sdram_prepare_hal_config(
    const struct stm32h7_fmc_sdram_hw_config *cfg,
    const sdram_merged_timing *merged,
    SDRAM_HandleTypeDef *hsdram,
    FMC_SDRAM_TimingTypeDef *timing)
{
  memset(hsdram, 0, sizeof(*hsdram));
  hsdram->Instance                = FMC_SDRAM_DEVICE;
  hsdram->Init.SDBank             = (cfg->bank == 1u) ? FMC_SDRAM_BANK1 :
                                                        FMC_SDRAM_BANK2;
  hsdram->Init.ColumnBitsNumber   = map_column_bits(cfg->column_bits);
  hsdram->Init.RowBitsNumber      = map_row_bits(cfg->row_bits);
  hsdram->Init.MemoryDataWidth    = map_bus_width(cfg->bus_width);
  hsdram->Init.InternalBankNumber = (cfg->internal_banks == 2u) ?
      FMC_SDRAM_INTERN_BANKS_NUM_2 : FMC_SDRAM_INTERN_BANKS_NUM_4;
  hsdram->Init.CASLatency         = map_cas_latency(cfg->cas_latency);
  /* Keep write protection disabled until smoke test succeeds */
  hsdram->Init.WriteProtection    = FMC_SDRAM_WRITE_PROTECTION_DISABLE;
  hsdram->Init.SDClockPeriod      = (cfg->sd_clock_divider == 2u) ?
      FMC_SDRAM_CLOCK_PERIOD_2 : FMC_SDRAM_CLOCK_PERIOD_3;
  hsdram->Init.ReadBurst          = cfg->read_burst ?
      FMC_SDRAM_RBURST_ENABLE : FMC_SDRAM_RBURST_DISABLE;
  hsdram->Init.ReadPipeDelay      = map_read_pipe_delay(cfg->read_pipe_delay);

  memset(timing, 0, sizeof(*timing));
  timing->LoadToActiveDelay    = cfg->load_to_active;
  timing->ExitSelfRefreshDelay = cfg->exit_self_refresh;
  timing->SelfRefreshTime      = cfg->self_refresh;
  timing->RowCycleDelay        = merged->eff_row_cycle;
  timing->WriteRecoveryTime    = cfg->write_recovery;
  timing->RPDelay              = merged->eff_rp_delay;
  timing->RCDDelay             = cfg->rcd_delay;
}

static os_result sdram_map_window(
    const struct stm32h7_fmc_sdram_hw_config *cfg,
    uint8_t region,
    bool read_only)
{
  uint8_t base_access = read_only ? OS_MEMORY_ACCESS_READ : OS_MEMORY_ACCESS_RW;
  uint8_t access = (uint8_t)(base_access |
                             (cfg->allow_execute ? OS_MEMORY_ACCESS_EXECUTE : 0u));
  os_result res;

  res = stm32h7_mpu_config_external_ram(region,
                                        cfg->cpu_base,
                                        cfg->size_bytes,
                                        (os_cache_policy)cfg->cache_policy,
                                        cfg->allow_execute,
                                        read_only);
  if (res.code != OS_OK)
    {
      syslog(LOG_ERR,
             "stm32h7_fmc_sdram: bank%u MPU region %u config failed (code=%u)\n",
             (unsigned int)cfg->bank, (unsigned int)region,
             (unsigned int)res.code);
      return res;
    }

  res = stm32h7_memory_refresh_window((uintptr_t)cfg->cpu_base,
                                      (size_t)cfg->size_bytes,
                                      access);
  if (res.code != OS_OK)
    {
      syslog(LOG_ERR,
             "stm32h7_fmc_sdram: bank%u memory policy refresh failed (code=%u)\n",
             (unsigned int)cfg->bank, (unsigned int)res.code);
    }

  return res;
}

/* Isolated noinline helper keeps SDRAM_HandleTypeDef + TimingTypeDef off probe
 * stack and atomically snapshots/restores peer-bank FMC registers on rollback.
 */
static __attribute__((noinline)) os_result sdram_init_and_verify_hw(
    const struct stm32h7_fmc_sdram_hw_config *cfg,
    const sdram_merged_timing *merged,
    uint8_t region,
    bool has_peer_bank)
{
  SDRAM_HandleTypeDef hsdram;
  FMC_SDRAM_TimingTypeDef timing;
  uint32_t saved_sdcr[2];
  uint32_t saved_sdtr[2];
  uint32_t saved_sdrtr = 0u;
  os_result res;

  memset(saved_sdcr, 0, sizeof(saved_sdcr));
  memset(saved_sdtr, 0, sizeof(saved_sdtr));
  sdram_prepare_hal_config(cfg, merged, &hsdram, &timing);

  if (has_peer_bank)
    {
      saved_sdcr[0] = READ_REG(FMC_Bank5_6_R->SDCR[0]);
      saved_sdcr[1] = READ_REG(FMC_Bank5_6_R->SDCR[1]);
      saved_sdtr[0] = READ_REG(FMC_Bank5_6_R->SDTR[0]);
      saved_sdtr[1] = READ_REG(FMC_Bank5_6_R->SDTR[1]);
      /* Preserve COUNT | REIE strictly without setting W1C FMC_SDRTR_CRE */
      saved_sdrtr   = READ_REG(FMC_Bank5_6_R->SDRTR) &
                      (FMC_SDRTR_COUNT | FMC_SDRTR_REIE);
    }

  if (HAL_SDRAM_Init(&hsdram, &timing) != HAL_OK)
    {
      syslog(LOG_ERR, "stm32h7_fmc_sdram: bank%u HAL_SDRAM_Init failed\n",
             (unsigned int)cfg->bank);
      res = SDRAM_RES_DET(OS_IO_ERROR, SDRAM_ERR_HAL_INIT);
      goto err_deinit;
    }

  res = sdram_send_jedec_init(&hsdram, cfg, merged->eff_refresh_count);
  if (res.code != OS_OK)
    {
      goto err_deinit;
    }

  res = sdram_map_window(cfg, region, false);
  if (res.code != OS_OK)
    {
      goto err_mpu;
    }

  if (!stm32h7_fmc_sdram_smoke_test(cfg->cpu_base, cfg->size_bytes,
                                    cfg->bank, cfg->cache_policy))
    {
      res = SDRAM_RES_DET(OS_IO_ERROR, SDRAM_ERR_SMOKE_TEST);
      goto err_mpu;
    }

  if (cfg->write_protection)
    {
      if (HAL_SDRAM_WriteProtection_Enable(&hsdram) != HAL_OK)
        {
          res = SDRAM_RES_DET(OS_IO_ERROR, SDRAM_ERR_WRITE_PROTECT);
          goto err_mpu;
        }

      res = sdram_map_window(cfg, region, true);
      if (res.code != OS_OK)
        {
          goto err_mpu;
        }
    }

  return OS_RESULT_OK;

err_mpu:
  /* stm32h7_mpu_disable_region() atomically cleans/flushes D-Cache lines for
   * R10/R11 via mpu_update_region_atomic() without dropping R0 NO_ACCESS.
   */
  stm32h7_mpu_disable_region(region);
  (void)stm32h7_memory_refresh_window((uintptr_t)cfg->cpu_base,
                                      (size_t)cfg->size_bytes,
                                      (uint8_t)OS_MEMORY_ACCESS_NONE);
err_deinit:
  if (has_peer_bank)
    {
      WRITE_REG(FMC_Bank5_6_R->SDCR[0], saved_sdcr[0]);
      WRITE_REG(FMC_Bank5_6_R->SDCR[1], saved_sdcr[1]);
      WRITE_REG(FMC_Bank5_6_R->SDTR[0], saved_sdtr[0]);
      WRITE_REG(FMC_Bank5_6_R->SDTR[1], saved_sdtr[1]);
      WRITE_REG(FMC_Bank5_6_R->SDRTR, saved_sdrtr);
      __DSB();
    }
  else
    {
      (void)HAL_SDRAM_DeInit(&hsdram);
    }

  return res;
}

static os_result stm32h7_fmc_sdram_probe(
    const os_device_desc *dev,
    const struct stm32h7_fmc_sdram_hw_config *cfg)
{
  sdram_active_summary active;
  sdram_merged_timing merged;
  uint64_t fmc_hz = 0u;
  uint64_t sdclk_hz;
  uint64_t max_sdclk_hz;
  uint8_t region;
  bool has_peer_bank;
  os_result res;

  if (dev == NULL)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, SDRAM_ERR_DEV_NULL);
    }

  if (dev->family != OS_FAMILY_NONE || dev->family_config != NULL)
    {
      return SDRAM_RES_DET(OS_TYPE_MISMATCH, SDRAM_ERR_DEV_NULL);
    }

  sdram_collect_active_banks(dev, &active);
  has_peer_bank = (active.bank_mask != 0u);
  OS_TRY(validate_hw_config(cfg, &active));

  res = os_device_clock_rate_hz(dev, 0u, &fmc_hz);
  if (res.code != OS_OK || fmc_hz == 0u)
    {
      syslog(LOG_ERR,
             "stm32h7_fmc_sdram: bank%u failed to query FMC kernel clock (code=%u)\n",
             (unsigned int)cfg->bank, (unsigned int)res.code);
      return SDRAM_RES_DET(OS_CONFIG_CONFLICT, SDRAM_ERR_CLOCK_QUERY);
    }

  max_sdclk_hz = (uint64_t)stm32h7_variant_max_sdclk_hz(
      stm32h7_variant_active_vos());
  sdclk_hz = fmc_hz / (uint64_t)cfg->sd_clock_divider;
  if (sdclk_hz == 0u || sdclk_hz > max_sdclk_hz)
    {
      syslog(LOG_ERR,
             "stm32h7_fmc_sdram: bank%u SDCLK %lu Hz exceeds %lu Hz limit\n",
             (unsigned int)cfg->bank, (unsigned long)sdclk_hz,
             (unsigned long)max_sdclk_hz);
      return SDRAM_RES_DET(OS_CONFIG_CONFLICT, SDRAM_ERR_SDCLK_LIMIT);
    }

  region = sdram_mpu_region_for_bank(cfg->bank);
  sdram_compute_merged_timing(cfg, &active, &merged);

  /* Enable shared SYSCFG I/O compensation cell for high-speed FMC SDRAM pins */
  if (stm32h7_enable_io_compensation().code != OS_OK)
    {
      syslog(LOG_WARNING,
             "stm32h7_fmc_sdram: SYSCFG I/O compensation cell ready timeout\n");
      return SDRAM_RES_DET(OS_TIMEOUT, SDRAM_ERR_IO_COMP_TIMEOUT);
    }

  res = sdram_init_and_verify_hw(cfg, &merged, region, has_peer_bank);
  if (res.code != OS_OK)
    {
      return res;
    }

  syslog(LOG_INFO,
         "stm32h7_fmc_sdram: bank%u ready base=0x%08lx size=%luMB sdclk=%lu.%luMHz cache=%s\n",
         (unsigned int)cfg->bank,
         (unsigned long)cfg->cpu_base,
         (unsigned long)(cfg->size_bytes >> 20),
         (unsigned long)(sdclk_hz / UINT64_C(1000000)),
         (unsigned long)((sdclk_hz % UINT64_C(1000000)) / UINT64_C(100000)),
         cache_policy_name(cfg->cache_policy));

  return OS_RESULT_OK;
}

static uintptr_t stm32h7_fmc_sdram_exclusive_mmio(
    const struct stm32h7_fmc_sdram_hw_config *cfg)
{
  (void)cfg;
  return (uintptr_t)FMC_R_BASE;
}

OS_DRIVER_EX(stm32h7_fmc_sdram_driver,
             struct stm32h7_fmc_sdram_hw_config,
             stm32h7_fmc_sdram_probe,
             OS_DRIVER_FLAG_NO_OVERLAY,
             0u,
             stm32h7_fmc_sdram_exclusive_mmio);
