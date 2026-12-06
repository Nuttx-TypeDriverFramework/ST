/* STM32H7 family Typed FMC SDRAM controller driver (Stage 10) */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_fmc_sdram.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <syslog.h>
#include <stm32h7_cmsis.h>

#define SDRAM_RES(c)              ((os_result){ (c), OS_DOMAIN_MEMORY, 0u, 0u })
#define SDRAM_RES_DET(c, det)     ((os_result){ (c), OS_DOMAIN_MEMORY, 0u, (det) })

#define STM32H7_SDRAM_BANK1_BASE     UINT32_C(0xC0000000)
#define STM32H7_SDRAM_BANK2_BASE     UINT32_C(0xD0000000)
#define STM32H7_SDRAM_MIN_BYTES      (UINT32_C(1) << 20)   /* 1 MB */
#define STM32H7_SDRAM_MAX_BYTES      (UINT32_C(256) << 20) /* 256 MB */
#define STM32H7_SDRAM_CMD_TIMEOUT    UINT32_C(0xFFFF)

/* JEDEC Mode Register: Burst Length=1, Sequential, Write Burst=Single (0x0200) */
#define STM32H7_SDRAM_MRD_SINGLE_WRITE UINT32_C(0x0200)

typedef struct sdram_active_summary
{
  uint8_t  bank_mask;
  uint8_t  sd_clock_divider;
  uint8_t  read_pipe_delay;
  bool     read_burst;
  uint8_t  max_row_cycle;
  uint8_t  max_rp_delay;
  uint16_t min_refresh_count;
} sdram_active_summary;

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

  for (i = 0u; i < count; i++)
    {
      const os_device_desc *other = os_platform_device_at(i);
      const struct stm32h7_fmc_sdram_hw_config *ocfg;

      if (other == NULL || other == self_dev ||
          other->driver != &stm32h7_fmc_sdram_driver ||
          other->state != OS_DEVICE_STATE_READY ||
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
    }
}

static bool is_power_of_two_u32(uint32_t v)
{
  return v != 0u && (v & (v - 1u)) == 0u;
}

static uint32_t log2_pow2_u32(uint32_t v)
{
  uint32_t p = 0u;

  while (v > 1u)
    {
      v >>= 1u;
      p++;
    }

  return p;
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

static os_result validate_hw_config(
    const struct stm32h7_fmc_sdram_hw_config *cfg,
    const sdram_active_summary *active)
{
  uint64_t expected_size;
  uint8_t bank_bit;

  if (cfg == NULL || active == NULL)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 1u);
    }

  if (cfg->bank == 1u)
    {
      if (cfg->cpu_base != STM32H7_SDRAM_BANK1_BASE)
        {
          return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 2u);
        }
    }
  else if (cfg->bank == 2u)
    {
      if (cfg->cpu_base != STM32H7_SDRAM_BANK2_BASE)
        {
          return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 3u);
        }
    }
  else
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 4u);
    }

  bank_bit = (uint8_t)(1u << (cfg->bank - 1u));
  if ((active->bank_mask & bank_bit) != 0u)
    {
      return SDRAM_RES_DET(OS_ALREADY_EXISTS, cfg->bank);
    }

  if (cfg->bus_width != 8u && cfg->bus_width != 16u && cfg->bus_width != 32u)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 6u);
    }

  if (cfg->column_bits < 8u || cfg->column_bits > 11u)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 7u);
    }

  if (cfg->row_bits < 11u || cfg->row_bits > 13u)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 8u);
    }

  if (cfg->internal_banks != 2u && cfg->internal_banks != 4u)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 9u);
    }

  if (!is_power_of_two_u32(cfg->size_bytes) ||
      cfg->size_bytes < STM32H7_SDRAM_MIN_BYTES ||
      cfg->size_bytes > STM32H7_SDRAM_MAX_BYTES)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 10u);
    }

  expected_size =
      (UINT64_C(1) << ((uint32_t)cfg->row_bits + (uint32_t)cfg->column_bits)) *
      (uint64_t)cfg->internal_banks *
      (uint64_t)(cfg->bus_width / 8u);
  if ((uint64_t)cfg->size_bytes != expected_size)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 11u);
    }

  if (cfg->cas_latency < 1u || cfg->cas_latency > 3u)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 12u);
    }

  if (cfg->sd_clock_divider != 2u && cfg->sd_clock_divider != 3u)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 13u);
    }

  if (cfg->read_pipe_delay > 2u)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 14u);
    }

  if (cfg->auto_refresh_num < 1u || cfg->auto_refresh_num > 16u)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 15u);
    }

  if (cfg->refresh_count < 41u || cfg->refresh_count > 8191u)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 16u);
    }

  if (!timing_in_range(cfg->load_to_active) ||
      !timing_in_range(cfg->exit_self_refresh) ||
      !timing_in_range(cfg->self_refresh) ||
      !timing_in_range(cfg->row_cycle) ||
      !timing_in_range(cfg->write_recovery) ||
      !timing_in_range(cfg->rp_delay) ||
      !timing_in_range(cfg->rcd_delay))
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 17u);
    }

  /* RM0468 FMC_SDTRx constraints:
   *   tWR >= tRAS - tRCD
   *   tWR >= tRC  - tRCD - tRP
   */
  if ((int)cfg->write_recovery < (int)cfg->self_refresh - (int)cfg->rcd_delay ||
      (int)cfg->write_recovery < (int)cfg->row_cycle - (int)cfg->rcd_delay -
                                 (int)cfg->rp_delay)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 18u);
    }

  if (cfg->cache_policy != OS_CACHE_POLICY_NONE &&
      cfg->cache_policy != OS_CACHE_POLICY_WRITE_THROUGH &&
      cfg->cache_policy != OS_CACHE_POLICY_WRITE_BACK)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 19u);
    }

  /* Dual-bank shared SDCR1 fields (SDCLK, RBURST, RPIPE) must match */
  if (active->bank_mask != 0u)
    {
      if (cfg->sd_clock_divider != active->sd_clock_divider ||
          cfg->read_burst != active->read_burst ||
          cfg->read_pipe_delay != active->read_pipe_delay)
        {
          syslog(LOG_ERR,
                 "stm32h7_fmc_sdram: bank%u shared SDCR1 parameters conflict with active bank\n",
                 (unsigned int)cfg->bank);
          return SDRAM_RES_DET(OS_CONFIG_CONFLICT, 20u);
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

static void smoke_flush_line(uint32_t addr, os_cache_policy policy, bool do_invalidate)
{
  uintptr_t line = (uintptr_t)(addr & ~(STM32H7_DCACHE_LINE_BYTES - 1u));

  if (policy == OS_CACHE_POLICY_WRITE_BACK)
    {
      up_clean_dcache(line, line + STM32H7_DCACHE_LINE_BYTES);
      __DSB();
      if (do_invalidate)
        {
          up_invalidate_dcache(line, line + STM32H7_DCACHE_LINE_BYTES);
          __DSB();
        }
    }
  else if (policy == OS_CACHE_POLICY_WRITE_THROUGH)
    {
      __DSB();
      if (do_invalidate)
        {
          up_invalidate_dcache(line, line + STM32H7_DCACHE_LINE_BYTES);
          __DSB();
        }
    }
  else
    {
      __DSB();
    }
}

static bool stm32h7_fmc_sdram_smoke_test(uint32_t base,
                                         uint32_t size_bytes,
                                         uint8_t bank,
                                         os_cache_policy policy)
{
  uint32_t p = log2_pow2_u32(size_bytes);
  uint32_t i;
  uint32_t key_offsets[3];

  /* Pass 1: Write unique patterns to base, every power-of-2 address line
   * offset (including mid = size/2), and tail word to detect open/shorted
   * address lines, floating data pins, or missing refresh.
   */
  for (i = 0u; i < p; i++)
    {
      uint32_t off = smoke_offset_at(size_bytes, i, p);
      volatile uint32_t *word = (volatile uint32_t *)(uintptr_t)(base + off);

      *word = smoke_pattern(off);
    }

  for (i = 0u; i < p; i++)
    {
      uint32_t off = smoke_offset_at(size_bytes, i, p);
      smoke_flush_line(base + off, policy, true);
    }

  for (i = 0u; i < p; i++)
    {
      uint32_t off = smoke_offset_at(size_bytes, i, p);
      volatile uint32_t *word = (volatile uint32_t *)(uintptr_t)(base + off);
      uint32_t exp = smoke_pattern(off);
      uint32_t got = *word;

      if (got != exp)
        {
          syslog(LOG_ERR,
                 "stm32h7_fmc_sdram: bank%u smoke pass1 mismatch at 0x%08lx (exp=0x%08lx got=0x%08lx)\n",
                 (unsigned int)bank,
                 (unsigned long)(base + off),
                 (unsigned long)exp,
                 (unsigned long)got);
          return false;
        }
    }

  /* Pass 2: Inverted pattern check at first, mid, and last word for stuck bits */
  key_offsets[0] = 0u;
  key_offsets[1] = size_bytes / 2u;
  key_offsets[2] = size_bytes - 4u;

  for (i = 0u; i < 3u; i++)
    {
      volatile uint32_t *word =
          (volatile uint32_t *)(uintptr_t)(base + key_offsets[i]);
      *word = ~smoke_pattern(key_offsets[i]);
    }

  for (i = 0u; i < 3u; i++)
    {
      smoke_flush_line(base + key_offsets[i], policy, true);
    }

  for (i = 0u; i < 3u; i++)
    {
      volatile uint32_t *word =
          (volatile uint32_t *)(uintptr_t)(base + key_offsets[i]);
      uint32_t exp = ~smoke_pattern(key_offsets[i]);
      uint32_t got = *word;

      if (got != exp)
        {
          syslog(LOG_ERR,
                 "stm32h7_fmc_sdram: bank%u smoke pass2 mismatch at 0x%08lx (exp=0x%08lx got=0x%08lx)\n",
                 (unsigned int)bank,
                 (unsigned long)(base + key_offsets[i]),
                 (unsigned long)exp,
                 (unsigned long)got);
          return false;
        }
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
      smoke_flush_line(base + off, policy, false);
    }

  return true;
}

static void stm32h7_fmc_sdram_rollback(SDRAM_HandleTypeDef *hsdram,
                                       bool has_peer_bank,
                                       uint8_t region,
                                       uint32_t base,
                                       uint32_t size_bytes,
                                       os_cache_policy policy,
                                       bool flush_smoke_lines)
{
  if (flush_smoke_lines)
    {
      uint32_t p = log2_pow2_u32(size_bytes);
      uint32_t i;

      for (i = 0u; i < p; i++)
        {
          uint32_t off = smoke_offset_at(size_bytes, i, p);
          smoke_flush_line(base + off, policy, true);
        }
    }

  stm32h7_mpu_disable_region(region);
  (void)stm32h7_memory_refresh_window((uintptr_t)base,
                                      (size_t)size_bytes,
                                      (uint8_t)OS_MEMORY_ACCESS_NONE);
  if (!has_peer_bank && hsdram != NULL)
    {
      (void)HAL_SDRAM_DeInit(hsdram);
    }
}

static os_result stm32h7_fmc_sdram_probe(
    const os_device_desc *dev,
    const struct stm32h7_fmc_sdram_hw_config *cfg)
{
  sdram_active_summary active;
  SDRAM_HandleTypeDef hsdram;
  FMC_SDRAM_TimingTypeDef timing;
  FMC_SDRAM_CommandTypeDef cmd;
  uint64_t fmc_hz = 0u;
  uint64_t sdclk_hz;
  uint64_t max_sdclk_hz;
  uint32_t cmd_target;
  uint8_t region;
  uint8_t eff_row_cycle;
  uint8_t eff_rp_delay;
  uint16_t eff_refresh_count;
  bool has_peer_bank;
  os_result res;

  if (dev == NULL)
    {
      return SDRAM_RES_DET(OS_INVALID_ARGUMENT, 0u);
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
      return SDRAM_RES_DET(OS_CONFIG_CONFLICT, 21u);
    }

  max_sdclk_hz = (uint64_t)stm32h7_variant_max_sdclk_hz();
  sdclk_hz = fmc_hz / (uint64_t)cfg->sd_clock_divider;
  if (sdclk_hz == 0u || sdclk_hz > max_sdclk_hz)
    {
      syslog(LOG_ERR,
             "stm32h7_fmc_sdram: bank%u SDCLK %lu Hz exceeds %lu Hz limit\n",
             (unsigned int)cfg->bank, (unsigned long)sdclk_hz,
             (unsigned long)max_sdclk_hz);
      return SDRAM_RES_DET(OS_CONFIG_CONFLICT, 22u);
    }

  region = (cfg->bank == 1u) ? MPU_REGION_NUMBER10 : MPU_REGION_NUMBER11;
  cmd_target = (cfg->bank == 1u) ? FMC_SDRAM_CMD_TARGET_BANK1 :
                                   FMC_SDRAM_CMD_TARGET_BANK2;

  /* Preserve stricter shared timing/refresh when a second bank is initialized */
  eff_row_cycle = cfg->row_cycle;
  eff_rp_delay = cfg->rp_delay;
  eff_refresh_count = cfg->refresh_count;
  if (has_peer_bank)
    {
      if (active.max_row_cycle > eff_row_cycle)
        {
          eff_row_cycle = active.max_row_cycle;
        }
      if (active.max_rp_delay > eff_rp_delay)
        {
          eff_rp_delay = active.max_rp_delay;
        }
      if (active.min_refresh_count < eff_refresh_count)
        {
          eff_refresh_count = active.min_refresh_count;
        }
    }

  memset(&hsdram, 0, sizeof(hsdram));
  hsdram.Instance = FMC_SDRAM_DEVICE;
  hsdram.Init.SDBank = (cfg->bank == 1u) ? FMC_SDRAM_BANK1 : FMC_SDRAM_BANK2;
  hsdram.Init.ColumnBitsNumber = map_column_bits(cfg->column_bits);
  hsdram.Init.RowBitsNumber = map_row_bits(cfg->row_bits);
  hsdram.Init.MemoryDataWidth = map_bus_width(cfg->bus_width);
  hsdram.Init.InternalBankNumber = (cfg->internal_banks == 2u) ?
      FMC_SDRAM_INTERN_BANKS_NUM_2 : FMC_SDRAM_INTERN_BANKS_NUM_4;
  hsdram.Init.CASLatency = map_cas_latency(cfg->cas_latency);
  /* Keep write protection disabled until smoke test succeeds */
  hsdram.Init.WriteProtection = FMC_SDRAM_WRITE_PROTECTION_DISABLE;
  hsdram.Init.SDClockPeriod = (cfg->sd_clock_divider == 2u) ?
      FMC_SDRAM_CLOCK_PERIOD_2 : FMC_SDRAM_CLOCK_PERIOD_3;
  hsdram.Init.ReadBurst = cfg->read_burst ?
      FMC_SDRAM_RBURST_ENABLE : FMC_SDRAM_RBURST_DISABLE;
  hsdram.Init.ReadPipeDelay = map_read_pipe_delay(cfg->read_pipe_delay);

  memset(&timing, 0, sizeof(timing));
  timing.LoadToActiveDelay = cfg->load_to_active;
  timing.ExitSelfRefreshDelay = cfg->exit_self_refresh;
  timing.SelfRefreshTime = cfg->self_refresh;
  timing.RowCycleDelay = eff_row_cycle;
  timing.WriteRecoveryTime = cfg->write_recovery;
  timing.RPDelay = eff_rp_delay;
  timing.RCDDelay = cfg->rcd_delay;

  /* Enable shared SYSCFG I/O compensation cell for high-speed FMC SDRAM pins */
  stm32h7_enable_io_compensation();
  if ((SYSCFG->CCCSR & SYSCFG_CCCSR_READY) == 0u)
    {
      syslog(LOG_WARNING,
             "stm32h7_fmc_sdram: SYSCFG I/O compensation cell ready timeout\n");
      return SDRAM_RES_DET(OS_TIMEOUT, 29u);
    }

  if (HAL_SDRAM_Init(&hsdram, &timing) != HAL_OK)
    {
      syslog(LOG_ERR, "stm32h7_fmc_sdram: bank%u HAL_SDRAM_Init failed\n",
             (unsigned int)cfg->bank);
      return SDRAM_RES_DET(OS_IO_ERROR, 30u);
    }

  /* Standard JEDEC SDRAM power-up initialization sequence */

  /* 1. Clock Configuration Enable */
  memset(&cmd, 0, sizeof(cmd));
  cmd.CommandMode = FMC_SDRAM_CMD_CLK_ENABLE;
  cmd.CommandTarget = cmd_target;
  cmd.AutoRefreshNumber = 1u;
  cmd.ModeRegisterDefinition = 0u;
  if (HAL_SDRAM_SendCommand(&hsdram, &cmd, STM32H7_SDRAM_CMD_TIMEOUT) != HAL_OK)
    {
      if (!has_peer_bank)
        {
          (void)HAL_SDRAM_DeInit(&hsdram);
        }
      return SDRAM_RES_DET(OS_IO_ERROR, 31u);
    }

  /* 2. Wait >= 200 us for SDRAM power-up stabilization */
  up_udelay(200u);

  /* 3. Precharge All (PALL) */
  cmd.CommandMode = FMC_SDRAM_CMD_PALL;
  cmd.CommandTarget = cmd_target;
  cmd.AutoRefreshNumber = 1u;
  cmd.ModeRegisterDefinition = 0u;
  if (HAL_SDRAM_SendCommand(&hsdram, &cmd, STM32H7_SDRAM_CMD_TIMEOUT) != HAL_OK)
    {
      if (!has_peer_bank)
        {
          (void)HAL_SDRAM_DeInit(&hsdram);
        }
      return SDRAM_RES_DET(OS_IO_ERROR, 32u);
    }

  /* 4. Auto-Refresh cycles */
  cmd.CommandMode = FMC_SDRAM_CMD_AUTOREFRESH_MODE;
  cmd.CommandTarget = cmd_target;
  cmd.AutoRefreshNumber = cfg->auto_refresh_num;
  cmd.ModeRegisterDefinition = 0u;
  if (HAL_SDRAM_SendCommand(&hsdram, &cmd, STM32H7_SDRAM_CMD_TIMEOUT) != HAL_OK)
    {
      if (!has_peer_bank)
        {
          (void)HAL_SDRAM_DeInit(&hsdram);
        }
      return SDRAM_RES_DET(OS_IO_ERROR, 33u);
    }

  /* 5. Load Mode Register (BL=1, Sequential, CL=cas_latency, Single Write) */
  cmd.CommandMode = FMC_SDRAM_CMD_LOAD_MODE;
  cmd.CommandTarget = cmd_target;
  cmd.AutoRefreshNumber = 1u;
  cmd.ModeRegisterDefinition =
      ((uint32_t)cfg->cas_latency << 4u) | STM32H7_SDRAM_MRD_SINGLE_WRITE;
  if (HAL_SDRAM_SendCommand(&hsdram, &cmd, STM32H7_SDRAM_CMD_TIMEOUT) != HAL_OK)
    {
      if (!has_peer_bank)
        {
          (void)HAL_SDRAM_DeInit(&hsdram);
        }
      return SDRAM_RES_DET(OS_IO_ERROR, 34u);
    }

  /* 6. Program Auto-Refresh Counter */
  if (HAL_SDRAM_ProgramRefreshRate(&hsdram, eff_refresh_count) != HAL_OK)
    {
      if (!has_peer_bank)
        {
          (void)HAL_SDRAM_DeInit(&hsdram);
        }
      return SDRAM_RES_DET(OS_IO_ERROR, 35u);
    }

  /* Enable MPU region (RW for smoke test) and refresh DMA/cache topology */
  res = stm32h7_mpu_config_external_ram(region,
                                        cfg->cpu_base,
                                        cfg->size_bytes,
                                        (os_cache_policy)cfg->cache_policy,
                                        cfg->allow_execute,
                                        false);
  if (res.code != OS_OK)
    {
      if (!has_peer_bank)
        {
          (void)HAL_SDRAM_DeInit(&hsdram);
        }
      syslog(LOG_ERR,
             "stm32h7_fmc_sdram: bank%u MPU region %u config failed (code=%u)\n",
             (unsigned int)cfg->bank, (unsigned int)region,
             (unsigned int)res.code);
      return res;
    }

  {
    uint8_t rw_access = (uint8_t)(OS_MEMORY_ACCESS_RW |
                                  (cfg->allow_execute ? OS_MEMORY_ACCESS_EXECUTE : 0u));
    res = stm32h7_memory_refresh_window((uintptr_t)cfg->cpu_base,
                                        (size_t)cfg->size_bytes,
                                        rw_access);
  }
  if (res.code != OS_OK)
    {
      stm32h7_fmc_sdram_rollback(&hsdram, has_peer_bank, region, cfg->cpu_base,
                                 cfg->size_bytes,
                                 (os_cache_policy)cfg->cache_policy, false);
      syslog(LOG_ERR,
             "stm32h7_fmc_sdram: bank%u memory policy refresh failed (code=%u)\n",
             (unsigned int)cfg->bank, (unsigned int)res.code);
      return res;
    }

  /* Fast boot smoke test verifying physical SDRAM bus, refresh, and MPU */
  if (!stm32h7_fmc_sdram_smoke_test(cfg->cpu_base,
                                    cfg->size_bytes,
                                    cfg->bank,
                                    (os_cache_policy)cfg->cache_policy))
    {
      stm32h7_fmc_sdram_rollback(&hsdram, has_peer_bank, region, cfg->cpu_base,
                                 cfg->size_bytes,
                                 (os_cache_policy)cfg->cache_policy, true);
      return SDRAM_RES_DET(OS_IO_ERROR, 36u);
    }

  if (cfg->write_protection)
    {
      if (HAL_SDRAM_WriteProtection_Enable(&hsdram) != HAL_OK)
        {
          stm32h7_fmc_sdram_rollback(&hsdram, has_peer_bank, region,
                                     cfg->cpu_base, cfg->size_bytes,
                                     (os_cache_policy)cfg->cache_policy, true);
          return SDRAM_RES_DET(OS_IO_ERROR, 37u);
        }

      /* Lock MPU region to read-only as well so CPU writes fault deterministically */
      res = stm32h7_mpu_config_external_ram(region,
                                            cfg->cpu_base,
                                            cfg->size_bytes,
                                            (os_cache_policy)cfg->cache_policy,
                                            cfg->allow_execute,
                                            true);
      if (res.code != OS_OK)
        {
          stm32h7_fmc_sdram_rollback(&hsdram, has_peer_bank, region,
                                     cfg->cpu_base, cfg->size_bytes,
                                     (os_cache_policy)cfg->cache_policy, true);
          return res;
        }

      {
        uint8_t ro_access = (uint8_t)(OS_MEMORY_ACCESS_READ |
                                      (cfg->allow_execute ? OS_MEMORY_ACCESS_EXECUTE : 0u));
        res = stm32h7_memory_refresh_window((uintptr_t)cfg->cpu_base,
                                            (size_t)cfg->size_bytes,
                                            ro_access);
      }
      if (res.code != OS_OK)
        {
          stm32h7_fmc_sdram_rollback(&hsdram, has_peer_bank, region,
                                     cfg->cpu_base, cfg->size_bytes,
                                     (os_cache_policy)cfg->cache_policy, true);
          return res;
        }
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

OS_DRIVER(stm32h7_fmc_sdram_driver,
          struct stm32h7_fmc_sdram_hw_config,
          stm32h7_fmc_sdram_probe);
