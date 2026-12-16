/* Wave 2 Storage & DMA Regression Suite (Host Clang ASan/UBSan).
 *
 * Directly compiles and exercises the REAL Wave 2 drivers:
 *   - stm32h7_fmc_sdram.c       (P1-SDRAM-1, P2-SDRAM-1/2, P3-SDRAM-1)
 *   - stm32h7_xspi_nor_common.c (P1-QSPI-1, P1-OSPI-2/3, P2-QSPI-2/3/4, P2-OSPI-2/5/6)
 *   - stm32h7_qspi_flash.c      (P1-QSPI-1, P2-QSPI-1..4, Dual-Flash parity)
 *   - stm32h7_ospi_flash.c      (P1-OSPI-1..3, P2-OSPI-1..6)
 *   - stm32h7_sdmmc.c           (P1-SDMMC-1, P2-SDMMC-1..4, P3-SDMMC-1..5)
 * Plus verifies the existing Wave 2 test hooks for P1-IFLASH-1, P2-DMA-1/2,
 * and P2-MDMA-1 (compiled directly in test_h7_{internal_flash,dma,mdma}.c).
 */
#include "h7_test_common.h"

#include <nuttx/cache.h>
#include <nuttx/irq.h>
#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/block.h>
#include <nuttx/typed/backend/mtd.h>
#include <nuttx/typed/backend/sdmmc.h>
#include <nuttx/typed/backend/sync.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>

#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_fmc_sdram.h>
#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_mpu.h>
#include <arch/chip/stm32h7_ospi_flash.h>
#include <arch/chip/stm32h7_qspi_flash.h>
#include <arch/chip/stm32h7_rcc.h>
#define H7_MOCK_CUSTOM_LL_SDMMC
#include <arch/chip/stm32h7_sdmmc.h>
#undef H7_MOCK_CUSTOM_LL_SDMMC
#include <arch/chip/stm32h7_syscfg.h>
#include <arch/chip/stm32h7_variant.h>

#include <stm32h7xx_ll_bus.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define W2_ASSERT(cond) \
  do \
    { \
      if (!(cond)) \
        { \
          fprintf(stderr, "FAIL [test_h7_storage_dma]: %s (%s:%d)\n", \
                  #cond, __FILE__, __LINE__); \
          abort(); \
        } \
    } \
  while (0)

/* ==================== Shared Wave 2 Mock Environment ==================== */

static const os_device_desc *g_w2_devs[8];
static uint32_t              g_w2_dev_count = 0u;
static os_result             g_w2_iocomp_rc = OS_RESULT_OK;
static uint32_t              g_w2_clk_en_calls = 0u;
static uint32_t              g_w2_clk_dis_calls = 0u;
static uint32_t              g_w2_irq_en_calls = 0u;
static uint32_t              g_w2_irq_dis_calls = 0u;
static uint32_t              g_w2_irq_sync_calls = 0u;
static uint32_t              g_w2_irq_att_calls = 0u;
static uint32_t              g_w2_irq_det_calls = 0u;
static bool                  g_w2_fail_irq_en = false;
static bool                  g_w2_mtd_closing = false;
static uint32_t              g_w2_inv_dcache_calls = 0u;
static uint32_t              g_w2_mpu_cfg_flash_calls = 0u;
static uint32_t              g_w2_mpu_dis_calls = 0u;
static uint8_t               g_w2_last_rcc_group = 0u;
static uint32_t              g_w2_last_rcc_periph = 0u;
static uint32_t              g_w2_rcc_reset_calls = 0u;
static bool                  g_w2_fail_rcc_reset = false;
static void                (*g_w2_on_rcc_reset)(uint8_t grp, uint32_t periph) = NULL;
static uint32_t              g_w2_mpu_dis_at_rcc_reset = 0u;
static uint32_t              g_w2_gpio_od_calls = 0u;
static uint64_t              g_w2_clk_rate_hz = UINT64_C(200000000);
static uint32_t              g_w2_max_sdmmc_ker_hz = UINT32_C(200000000);
static os_result             g_w2_sdmmc_last_done = OS_RESULT_OK;
static uint32_t              g_w2_sdmmc_done_calls = 0u;

static void w2_reset_common(void)
{
  memset(g_w2_devs, 0, sizeof(g_w2_devs));
  g_w2_dev_count              = 0u;
  g_w2_iocomp_rc              = OS_RESULT_OK;
  g_w2_clk_en_calls           = 0u;
  g_w2_clk_dis_calls          = 0u;
  g_w2_irq_en_calls           = 0u;
  g_w2_irq_dis_calls          = 0u;
  g_w2_irq_sync_calls         = 0u;
  g_w2_irq_att_calls          = 0u;
  g_w2_irq_det_calls          = 0u;
  g_w2_fail_irq_en            = false;
  g_w2_mtd_closing            = false;
  g_w2_inv_dcache_calls       = 0u;
  g_w2_mpu_cfg_flash_calls    = 0u;
  g_w2_mpu_dis_calls          = 0u;
  g_w2_last_rcc_group         = 0u;
  g_w2_last_rcc_periph        = 0u;
  g_w2_rcc_reset_calls        = 0u;
  g_w2_fail_rcc_reset         = false;
  g_w2_on_rcc_reset           = NULL;
  g_w2_mpu_dis_at_rcc_reset   = 0u;
  g_w2_gpio_od_calls          = 0u;
  g_w2_clk_rate_hz            = UINT64_C(200000000);
  g_w2_max_sdmmc_ker_hz       = UINT32_C(200000000);
  g_w2_sdmmc_last_done        = OS_RESULT_OK;
  g_w2_sdmmc_done_calls       = 0u;
}

static uint32_t w2_platform_device_count(void)
{
  return g_w2_dev_count;
}

static const os_device_desc *w2_platform_device_at(uint32_t idx)
{
  return (idx < g_w2_dev_count) ? g_w2_devs[idx] : NULL;
}

static os_result w2_enable_io_comp(void)
{
  return g_w2_iocomp_rc;
}

static os_result w2_dev_clk_enable(const os_device_desc *dev)
{
  (void)dev;
  g_w2_clk_en_calls++;
  return OS_RESULT_OK;
}

static void w2_dev_clk_disable(const os_device_desc *dev)
{
  (void)dev;
  g_w2_clk_dis_calls++;
}

static os_result w2_dev_clk_rate_hz(const os_device_desc *dev,
                                    uint32_t idx,
                                    uint64_t *out_hz)
{
  (void)dev;
  (void)idx;
  *out_hz = g_w2_clk_rate_hz;
  return OS_RESULT_OK;
}

static os_result w2_dev_irq_attach(const os_device_desc *dev,
                                   uint32_t idx,
                                   os_irq_listener *l)
{
  (void)dev;
  (void)idx;
  (void)l;
  g_w2_irq_att_calls++;
  return OS_RESULT_OK;
}

static os_result w2_dev_irq_detach(const os_device_desc *dev, uint32_t idx)
{
  (void)dev;
  (void)idx;
  g_w2_irq_det_calls++;
  return OS_RESULT_OK;
}

static os_result w2_dev_irq_enable(const os_device_desc *dev)
{
  (void)dev;
  g_w2_irq_en_calls++;
  if (g_w2_fail_irq_en)
    {
      return (os_result){ OS_IO_ERROR, OS_DOMAIN_PLATFORM, 0u, 0u };
    }
  return OS_RESULT_OK;
}

static void w2_dev_irq_disable(const os_device_desc *dev)
{
  (void)dev;
  g_w2_irq_dis_calls++;
}

static os_result w2_dev_irq_sync_all(const os_device_desc *dev)
{
  (void)dev;
  g_w2_irq_sync_calls++;
  return OS_RESULT_OK;
}

static bool w2_mtd_is_closing(const os_mtd_port *port)
{
  (void)port;
  return g_w2_mtd_closing;
}

static os_result w2_mpu_validate_ext_flash(uint8_t r, uint32_t b, uint32_t sz)
{
  (void)r;
  (void)b;
  (void)sz;
  return OS_RESULT_OK;
}

static os_result w2_mpu_cfg_ext_flash(uint8_t r, uint32_t b, uint32_t sz, bool x)
{
  (void)r;
  (void)b;
  (void)sz;
  (void)x;
  g_w2_mpu_cfg_flash_calls++;
  return OS_RESULT_OK;
}

static os_result w2_mpu_cfg_ext_ram(uint8_t r, uint32_t b, uint32_t sz,
                                    os_cache_policy p, bool x, bool ro)
{
  (void)r;
  (void)b;
  (void)sz;
  (void)p;
  (void)x;
  (void)ro;
  return OS_RESULT_OK;
}

static void w2_mpu_disable_region(uint8_t r)
{
  (void)r;
  g_w2_mpu_dis_calls++;
}

static os_result w2_mem_refresh_window(uintptr_t b, size_t sz, uint8_t acc)
{
  (void)b;
  (void)sz;
  (void)acc;
  return OS_RESULT_OK;
}

static uint32_t w2_active_vos(void)
{
  return PWR_REGULATOR_VOLTAGE_SCALE0;
}

static uint32_t w2_max_sdclk_hz(uint32_t vos_scale)
{
  (void)vos_scale;
  return UINT32_C(110000000);
}

static uint32_t w2_max_sdmmc_ker_hz(void)
{
  return g_w2_max_sdmmc_ker_hz;
}

static uint32_t w2_core_clock_hz(void)
{
  return UINT32_C(480000000);
}

static bool w2_ll_bus_clk_ctrl(uint8_t grp, uint32_t periph,
                               bool en, bool pulse_reset)
{
  (void)en;
  if (pulse_reset)
    {
      g_w2_rcc_reset_calls++;
      g_w2_mpu_dis_at_rcc_reset = g_w2_mpu_dis_calls;
      g_w2_last_rcc_group  = grp;
      g_w2_last_rcc_periph = periph;
      if (g_w2_fail_rcc_reset)
        {
          return false;
        }
      if (g_w2_on_rcc_reset != NULL)
        {
          g_w2_on_rcc_reset(grp, periph);
        }
    }
  return true;
}

static os_result w2_gpio_set_od(uint8_t port, uint8_t line, bool od)
{
  (void)port;
  (void)line;
  (void)od;
  g_w2_gpio_od_calls++;
  return OS_RESULT_OK;
}

static void w2_sdmmc_notify_done(os_sdmmc_slot *slot, os_result status)
{
  (void)slot;
  g_w2_sdmmc_done_calls++;
  g_w2_sdmmc_last_done = status;
}

static os_result w2_sdmmc_slot_init(os_sdmmc_slot *slot,
                                    const os_device_desc *dev,
                                    os_sdmmc_hc_backend *hc,
                                    const os_sdmmc_slot_caps *caps)
{
  (void)slot;
  (void)dev;
  (void)hc;
  (void)caps;
  return OS_RESULT_OK;
}

#ifndef MPU_REGION_NUMBER10
#  define MPU_REGION_NUMBER10 10u
#  define MPU_REGION_NUMBER11 11u
#  define MPU_REGION_NUMBER12 12u
#  define MPU_REGION_NUMBER13 13u
#endif

/* Redirect platform & HAL hooks to TU-local mocks (zero duplicate linker symbols) */
#define os_platform_device_count              w2_platform_device_count
#define os_platform_device_at                 w2_platform_device_at
#define stm32h7_enable_io_compensation        w2_enable_io_comp
#define os_device_clock_enable                w2_dev_clk_enable
#define os_device_clock_disable               w2_dev_clk_disable
#define os_device_clock_rate_hz               w2_dev_clk_rate_hz
#define os_device_irq_attach                  w2_dev_irq_attach
#define os_device_irq_detach                  w2_dev_irq_detach
#define os_device_irq_enable                  w2_dev_irq_enable
#define os_device_irq_disable                 w2_dev_irq_disable
#define os_device_irq_synchronize_all         w2_dev_irq_sync_all
#define os_mtd_backend_is_closing             w2_mtd_is_closing
#define up_invalidate_dcache(s, e) \
  do { (void)(s); (void)(e); g_w2_inv_dcache_calls++; } while (0)
#define stm32h7_mpu_validate_external_flash   w2_mpu_validate_ext_flash
#define stm32h7_mpu_config_external_flash     w2_mpu_cfg_ext_flash
#define stm32h7_mpu_config_external_ram       w2_mpu_cfg_ext_ram
#define stm32h7_mpu_disable_region            w2_mpu_disable_region
#define stm32h7_memory_refresh_window         w2_mem_refresh_window
#define stm32h7_variant_active_vos            w2_active_vos
#define stm32h7_variant_max_sdclk_hz          w2_max_sdclk_hz
#define stm32h7_variant_max_sdmmc_ker_hz      w2_max_sdmmc_ker_hz
#define stm32h7_variant_core_clock_hz         w2_core_clock_hz
#define stm32h7_ll_bus_clock_control          w2_ll_bus_clk_ctrl
#define stm32h7_gpio_set_claimed_pin_open_drain w2_gpio_set_od
#define os_sdmmc_hc_notify_xfer_done          w2_sdmmc_notify_done
#define os_sdmmc_slot_init                    w2_sdmmc_slot_init

/* ==================== 1. FMC SDRAM Mock + Real Source ==================== */

typedef struct
{
  uint32_t SDBank;
  uint32_t ColumnBitsNumber;
  uint32_t RowBitsNumber;
  uint32_t MemoryDataWidth;
  uint32_t InternalBankNumber;
  uint32_t CASLatency;
  uint32_t WriteProtection;
  uint32_t SDClockPeriod;
  uint32_t ReadBurst;
  uint32_t ReadPipeDelay;
} FMC_SDRAM_InitTypeDef;

typedef struct
{
  uint32_t LoadToActiveDelay;
  uint32_t ExitSelfRefreshDelay;
  uint32_t SelfRefreshTime;
  uint32_t RowCycleDelay;
  uint32_t WriteRecoveryTime;
  uint32_t RPDelay;
  uint32_t RCDDelay;
} FMC_SDRAM_TimingTypeDef;

typedef struct
{
  uint32_t CommandMode;
  uint32_t CommandTarget;
  uint32_t AutoRefreshNumber;
  uint32_t ModeRegisterDefinition;
} FMC_SDRAM_CommandTypeDef;

typedef struct
{
  void                 *Instance;
  FMC_SDRAM_InitTypeDef Init;
} SDRAM_HandleTypeDef;

#define FMC_SDRAM_DEVICE                  ((void *)1)
#define FMC_SDRAM_BANK1                   0u
#define FMC_SDRAM_BANK2                   1u
#define FMC_SDRAM_COLUMN_BITS_NUM_8       0u
#define FMC_SDRAM_COLUMN_BITS_NUM_9       1u
#define FMC_SDRAM_COLUMN_BITS_NUM_10      2u
#define FMC_SDRAM_COLUMN_BITS_NUM_11      3u
#define FMC_SDRAM_ROW_BITS_NUM_11         0u
#define FMC_SDRAM_ROW_BITS_NUM_12         1u
#define FMC_SDRAM_ROW_BITS_NUM_13         2u
#define FMC_SDRAM_MEM_BUS_WIDTH_8         0u
#define FMC_SDRAM_MEM_BUS_WIDTH_16        1u
#define FMC_SDRAM_MEM_BUS_WIDTH_32        2u
#define FMC_SDRAM_INTERN_BANKS_NUM_2      0u
#define FMC_SDRAM_INTERN_BANKS_NUM_4      1u
#define FMC_SDRAM_CAS_LATENCY_1           1u
#define FMC_SDRAM_CAS_LATENCY_2           2u
#define FMC_SDRAM_CAS_LATENCY_3           3u
#define FMC_SDRAM_WRITE_PROTECTION_DISABLE 0u
#define FMC_SDRAM_CLOCK_PERIOD_2          2u
#define FMC_SDRAM_CLOCK_PERIOD_3          3u
#define FMC_SDRAM_RBURST_DISABLE          0u
#define FMC_SDRAM_RBURST_ENABLE           1u
#define FMC_SDRAM_RPIPE_DELAY_0           0u
#define FMC_SDRAM_RPIPE_DELAY_1           1u
#define FMC_SDRAM_RPIPE_DELAY_2           2u
#define FMC_SDRAM_CMD_TARGET_BANK1        1u
#define FMC_SDRAM_CMD_TARGET_BANK2        2u
#define FMC_SDRAM_CMD_CLK_ENABLE          1u
#define FMC_SDRAM_CMD_PALL                2u
#define FMC_SDRAM_CMD_AUTOREFRESH_MODE    3u
#define FMC_SDRAM_CMD_LOAD_MODE           4u

static uint32_t g_w2_sdram_hal_init_calls = 0u;
static bool     g_w2_sdram_fail_init = false;

static HAL_StatusTypeDef HAL_SDRAM_Init(SDRAM_HandleTypeDef *h,
                                        FMC_SDRAM_TimingTypeDef *t)
{
  (void)h;
  (void)t;
  g_w2_sdram_hal_init_calls++;
  if (g_w2_sdram_fail_init)
    {
      /* Clobber shared FMC registers to verify peer-bank rollback snapshot */
      FMC_Bank5_6_R->SDCR[0] = UINT32_C(0xDEADBEEF);
      FMC_Bank5_6_R->SDTR[0] = UINT32_C(0xCAFEBABE);
      FMC_Bank5_6_R->SDRTR   = UINT32_C(0x00000000);
      return HAL_ERROR;
    }
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_SDRAM_DeInit(SDRAM_HandleTypeDef *h)
{
  (void)h;
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_SDRAM_SendCommand(SDRAM_HandleTypeDef *h,
                                               FMC_SDRAM_CommandTypeDef *c,
                                               uint32_t to)
{
  (void)h;
  (void)c;
  (void)to;
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_SDRAM_ProgramRefreshRate(SDRAM_HandleTypeDef *h,
                                                      uint32_t cnt)
{
  (void)h;
  (void)cnt;
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_SDRAM_WriteProtection_Enable(SDRAM_HandleTypeDef *h)
{
  (void)h;
  return HAL_OK;
}

#ifndef LOG_WARNING
#  define LOG_WARNING 4
#endif

OS_DRIVER_DECLARE(w2_fmc_sdram_driver, struct stm32h7_fmc_sdram_hw_config);
#define stm32h7_fmc_sdram_driver w2_fmc_sdram_driver
#include <stm32h7_fmc_sdram.c>
#undef stm32h7_fmc_sdram_driver

static struct stm32h7_fmc_sdram_hw_config make_sdram_cfg(
    uint8_t bank, uint8_t trc, uint8_t trp, uint8_t twr, uint8_t trcd, uint8_t tras)
{
  struct stm32h7_fmc_sdram_hw_config c;
  memset(&c, 0, sizeof(c));
  c.bank              = bank;
  c.cpu_base          = (bank == 1u) ? UINT32_C(0xC0000000) : UINT32_C(0xD0000000);
  c.bus_width         = 16u;
  c.column_bits       = 9u;
  c.row_bits          = 13u;
  c.internal_banks    = 4u;
  c.size_bytes        = UINT32_C(32) << 20; /* 2^22 * 4 * 2 = 32 MB */
  c.cas_latency       = 2u;
  c.sd_clock_divider  = 2u;
  c.read_pipe_delay   = 1u;
  c.auto_refresh_num  = 8u;
  c.refresh_count     = 1000u;
  c.load_to_active    = 2u;
  c.exit_self_refresh = 7u;
  c.self_refresh      = tras;
  c.row_cycle         = trc;
  c.write_recovery    = twr;
  c.rp_delay          = trp;
  c.rcd_delay         = trcd;
  c.cache_policy      = OS_CACHE_POLICY_WRITE_BACK;
  c.read_burst        = true;
  return c;
}

static void test_sdram_dual_bank_twr_merged_sdtr1(void)
{
  struct stm32h7_fmc_sdram_hw_config b1 = make_sdram_cfg(1u, 6u, 2u, 2u, 2u, 4u);
  struct stm32h7_fmc_sdram_hw_config b2_bad = make_sdram_cfg(2u, 8u, 2u, 4u, 2u, 4u);
  struct stm32h7_fmc_sdram_hw_config b2_ok  = make_sdram_cfg(2u, 8u, 4u, 2u, 2u, 4u);
  struct stm32h7_fmc_sdram_hw_config b1_underflow = make_sdram_cfg(1u, 1u, 16u, 1u, 1u, 2u);
  os_device_desc dev1;
  os_device_desc dev2;
  sdram_active_summary active;
  os_result rc;

  w2_reset_common();
  g_w2_sdram_hal_init_calls = 0u;

  memset(&dev1, 0, sizeof(dev1));
  memset(&dev2, 0, sizeof(dev2));
  dev1.driver    = &w2_fmc_sdram_driver;
  dev1.state     = OS_DEVICE_STATE_READY;
  dev1.hw_config = (uint8_t *)&b1;
  dev2.driver    = &w2_fmc_sdram_driver;
  dev2.state     = OS_DEVICE_STATE_UNPROBED;
  dev2.hw_config = (uint8_t *)&b2_bad;

  g_w2_devs[0]   = &dev1;
  g_w2_devs[1]   = &dev2;
  g_w2_dev_count = 2u;

  /* P1-SDRAM-1: b2_bad raises merged SDTR1 tRC 6->8 while tRP stays 2,
   * breaking active Bank 1 (tWR+tRCD+eff_tRP = 2+2+2 = 6 < 8).
   */
  rc = stm32h7_fmc_sdram_probe(&dev2, &b2_bad);
  W2_ASSERT(rc.code == OS_CONFIG_CONFLICT);
  W2_ASSERT(rc.detail == (uint32_t)SDRAM_ERR_MERGED_TWR_CONFLICT);
  W2_ASSERT(g_w2_sdram_hal_init_calls == 0u);

  /* Reverse direction: Bank 1 has tRC=8, Bank 2 tries tWR+tRCD=4 with tRP=2 */
  dev1.hw_config = (uint8_t *)&b2_bad;
  b2_bad.bank = 1u;
  b2_bad.cpu_base = UINT32_C(0xC0000000);
  b1.bank = 2u;
  b1.cpu_base = UINT32_C(0xD0000000);
  rc = stm32h7_fmc_sdram_probe(&dev2, &b1);
  W2_ASSERT(rc.code == OS_CONFIG_CONFLICT);
  W2_ASSERT(rc.detail == (uint32_t)SDRAM_ERR_MERGED_TWR_CONFLICT);

  /* Valid merged timing: eff_tRP=4, min(tWR+tRCD)=4 => 4+4=8 >= eff_tRC=8 */
  b1 = make_sdram_cfg(1u, 6u, 2u, 2u, 2u, 4u);
  dev1.hw_config = (uint8_t *)&b1;
  sdram_collect_active_banks(&dev2, &active);
  W2_ASSERT(active.min_twr_plus_trcd == 4u);
  W2_ASSERT(validate_hw_config(&b2_ok, &active).code == OS_OK);

  /* Overflow-safe additive check: tRC(1) < tRP(16) must NOT underflow! */
  memset(&active, 0, sizeof(active));
  active.min_twr_plus_trcd = UINT32_MAX;
  W2_ASSERT(validate_hw_config(&b1_underflow, &active).code == OS_OK);

  /* [P3-2] Defense-in-depth family guard: SDRAM requires OS_FAMILY_NONE & NULL family_config */
  {
    os_device_desc bad_fam = dev1;
    uint8_t dummy_cfg = 0u;
    bad_fam.family = OS_FAMILY_MTD;
    W2_ASSERT(stm32h7_fmc_sdram_probe(&bad_fam, &b1).code == OS_TYPE_MISMATCH);
    bad_fam.family = OS_FAMILY_NONE;
    bad_fam.family_config = &dummy_cfg;
    W2_ASSERT(stm32h7_fmc_sdram_probe(&bad_fam, &b1).code == OS_TYPE_MISMATCH);
  }

  /* P3-SDRAM-1: IO compensation timeout fails probe before HAL_SDRAM_Init */
  g_w2_dev_count = 0u;
  g_w2_iocomp_rc = (os_result){ OS_TIMEOUT, OS_DOMAIN_PLATFORM, 0u, 0u };
  rc = stm32h7_fmc_sdram_probe(&dev1, &b1);
  W2_ASSERT(rc.code == OS_TIMEOUT);
  W2_ASSERT(rc.detail == (uint32_t)SDRAM_ERR_IO_COMP_TIMEOUT);
  W2_ASSERT(g_w2_sdram_hal_init_calls == 0u);

  /* Peer-bank HAL_SDRAM_Init rollback restores SDCR/SDTR/SDRTR without CRE */
  g_w2_iocomp_rc = OS_RESULT_OK;
  g_w2_devs[0]   = &dev1;
  g_w2_devs[1]   = &dev2;
  g_w2_dev_count = 2u;
  FMC_Bank5_6_R->SDCR[0] = UINT32_C(0x11112222);
  FMC_Bank5_6_R->SDCR[1] = UINT32_C(0x33334444);
  FMC_Bank5_6_R->SDTR[0] = UINT32_C(0x55556666);
  FMC_Bank5_6_R->SDTR[1] = UINT32_C(0x77778888);
  FMC_Bank5_6_R->SDRTR   = UINT32_C(0x00004320) | FMC_SDRTR_CRE;
  g_w2_sdram_fail_init   = true;
  rc = stm32h7_fmc_sdram_probe(&dev2, &b2_ok);
  g_w2_sdram_fail_init   = false;
  W2_ASSERT(rc.code == OS_IO_ERROR);
  W2_ASSERT(rc.detail == (uint32_t)SDRAM_ERR_HAL_INIT);
  W2_ASSERT(FMC_Bank5_6_R->SDCR[0] == UINT32_C(0x11112222));
  W2_ASSERT(FMC_Bank5_6_R->SDCR[1] == UINT32_C(0x33334444));
  W2_ASSERT(FMC_Bank5_6_R->SDTR[0] == UINT32_C(0x55556666));
  W2_ASSERT(FMC_Bank5_6_R->SDTR[1] == UINT32_C(0x77778888));
  W2_ASSERT(FMC_Bank5_6_R->SDRTR ==
            (UINT32_C(0x00004320) & (FMC_SDRTR_COUNT | FMC_SDRTR_REIE)));
}

/* ==================== 2. Unified XSPI + QSPI + OSPI ==================== */

typedef struct { volatile uint32_t CR; } QUADSPI_TypeDef;
typedef struct { volatile uint32_t CR; } OCTOSPI_TypeDef;

static QUADSPI_TypeDef g_mock_qspi;
static OCTOSPI_TypeDef g_mock_ospi1;
static OCTOSPI_TypeDef g_mock_ospi2;

#define QUADSPI      (&g_mock_qspi)
#define OCTOSPI1     (&g_mock_ospi1)
#define OCTOSPI2     (&g_mock_ospi2)
#define QUADSPI_IRQn ((IRQn_Type)92)
#define OCTOSPI1_IRQn ((IRQn_Type)92)
#define OCTOSPI2_IRQn ((IRQn_Type)150)

/* QSPI HAL mock types */
typedef struct
{
  uint32_t ClockPrescaler;
  uint32_t FifoThreshold;
  uint32_t SampleShifting;
  uint32_t FlashSize;
  uint32_t ChipSelectHighTime;
  uint32_t ClockMode;
  uint32_t FlashID;
  uint32_t DualFlash;
} QSPI_InitTypeDef;

typedef struct
{
  QUADSPI_TypeDef *Instance;
  QSPI_InitTypeDef Init;
  void            *hmdma;
  uint32_t         ErrorCode;
  uint32_t         State;
  uint32_t         Timeout;
} QSPI_HandleTypeDef;

typedef struct
{
  uint32_t Instruction;
  uint32_t Address;
  uint32_t AlternateBytes;
  uint32_t AddressSize;
  uint32_t AlternateBytesSize;
  uint32_t DummyCycles;
  uint32_t InstructionMode;
  uint32_t AddressMode;
  uint32_t AlternateByteMode;
  uint32_t DataMode;
  uint32_t NbData;
  uint32_t DdrMode;
  uint32_t DdrHoldHalfCycle;
  uint32_t SIOOMode;
} QSPI_CommandTypeDef;

typedef struct
{
  uint32_t Match;
  uint32_t Mask;
  uint32_t Interval;
  uint32_t StatusBytesSize;
  uint32_t MatchMode;
  uint32_t AutomaticStop;
} QSPI_AutoPollingTypeDef;

typedef struct
{
  uint32_t TimeOutPeriod;
  uint32_t TimeOutActivation;
} QSPI_MemoryMappedTypeDef;

#define HAL_QSPI_TIMEOUT_DEFAULT_VALUE 5000u
#define HAL_QSPI_STATE_READY           1u
#define HAL_QSPI_STATE_BUSY            2u
#define HAL_QSPI_ERROR_TIMEOUT         4u
#define QSPI_IT_TO                     1u
#define QSPI_IT_SM                     2u
#define QSPI_IT_FT                     4u
#define QSPI_IT_TC                     8u
#define QSPI_IT_TE                     16u
#define QSPI_FLAG_BUSY                 32u
#define QSPI_FLAG_TC                   8u
#define QSPI_FLAG_TE                   16u
#define QSPI_FLAG_SM                   2u
#define QSPI_FLAG_TO                   1u
#define QSPI_CS_HIGH_TIME_1_CYCLE      0u
#define QSPI_CS_HIGH_TIME_2_CYCLE      1u
#define QSPI_CS_HIGH_TIME_3_CYCLE      2u
#define QSPI_CS_HIGH_TIME_4_CYCLE      3u
#define QSPI_CS_HIGH_TIME_5_CYCLE      4u
#define QSPI_CS_HIGH_TIME_6_CYCLE      5u
#define QSPI_CS_HIGH_TIME_7_CYCLE      6u
#define QSPI_CS_HIGH_TIME_8_CYCLE      7u
#define QSPI_ADDRESS_24_BITS           0u
#define QSPI_ADDRESS_32_BITS           1u
#define QSPI_INSTRUCTION_1_LINE        1u
#define QSPI_ADDRESS_NONE              0u
#define QSPI_ADDRESS_1_LINE            1u
#define QSPI_ADDRESS_4_LINES           3u
#define QSPI_ALTERNATE_BYTES_NONE      0u
#define QSPI_ALTERNATE_BYTES_4_LINES   3u
#define QSPI_ALTERNATE_BYTES_8_BITS    0u
#define QSPI_DATA_NONE                 0u
#define QSPI_DATA_1_LINE               1u
#define QSPI_DATA_4_LINES              3u
#define QSPI_DDR_MODE_DISABLE          0u
#define QSPI_DDR_HHC_ANALOG_DELAY      0u
#define QSPI_SIOO_INST_EVERY_CMD       0u
#define QSPI_MATCH_MODE_AND            0u
#define QSPI_AUTOMATIC_STOP_ENABLE     1u
#define QSPI_TIMEOUT_COUNTER_DISABLE   0u
#define QSPI_SAMPLE_SHIFTING_NONE      0u
#define QSPI_SAMPLE_SHIFTING_HALFCYCLE 1u
#define QSPI_CLOCK_MODE_0              0u
#define QSPI_FLASH_ID_1                0u
#define QSPI_FLASH_ID_2                1u
#define QSPI_DUALFLASH_DISABLE         0u
#define QSPI_DUALFLASH_ENABLE          1u

#define __HAL_QSPI_DISABLE_IT(h, m)    ((void)(h), (void)(m))
#define __HAL_QSPI_CLEAR_FLAG(h, f)    ((void)(h), (void)(f))
#define __HAL_QSPI_GET_FLAG(h, f)      ((void)(h), (void)(f), RESET)

static uint8_t  g_q_last_op = 0u;
static uint32_t g_q_autopoll_calls = 0u;
static uint32_t g_q_rdsr1_calls = 0u;
static uint32_t g_q_abort_calls = 0u;
static uint32_t g_q_post_reset_busy_polls = 0u;
static uint32_t g_q_autopoll_timeout = 0u;
static uint8_t  g_q_fail_cmd_op = 0u;
static bool     g_q_tx_it_err = false;
static bool     g_q_ap_it_err = false;
static bool     g_q_fail_abort = false;

static HAL_StatusTypeDef HAL_QSPI_Init(QSPI_HandleTypeDef *h) { h->State = HAL_QSPI_STATE_READY; h->Timeout = HAL_QSPI_TIMEOUT_DEFAULT_VALUE; return HAL_OK; }
static HAL_StatusTypeDef HAL_QSPI_DeInit(QSPI_HandleTypeDef *h) { (void)h; return HAL_OK; }
static uint32_t HAL_QSPI_GetState(const QSPI_HandleTypeDef *h) { return h->State; }
static void HAL_QSPI_SetTimeout(QSPI_HandleTypeDef *h, uint32_t t) { h->Timeout = t; }
static void HAL_QSPI_IRQHandler(QSPI_HandleTypeDef *h) { (void)h; }
static HAL_StatusTypeDef HAL_QSPI_Abort(QSPI_HandleTypeDef *h)
{
  g_q_abort_calls++;
  if (g_q_fail_abort)
    {
      return HAL_ERROR;
    }
  h->State = HAL_QSPI_STATE_READY;
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_QSPI_Command(QSPI_HandleTypeDef *h, QSPI_CommandTypeDef *c, uint32_t t)
{
  (void)h; (void)t;
  g_q_last_op = (uint8_t)c->Instruction;
  if (g_q_fail_cmd_op != 0u && g_q_last_op == g_q_fail_cmd_op) { return HAL_ERROR; }
  if (g_q_last_op == 0x05u) { g_q_rdsr1_calls++; }
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_QSPI_Receive(QSPI_HandleTypeDef *h, uint8_t *buf, uint32_t t)
{
  (void)h; (void)t;
  if (g_q_last_op == 0x05u)
    {
      buf[0] = (g_q_post_reset_busy_polls > 0u) ? (g_q_post_reset_busy_polls--, 0x01u) : 0x00u;
    }
  else if (g_q_last_op == 0x9Fu)
    {
      buf[0] = 0xEFu; buf[1] = 0x40u; buf[2] = 0x20u;
    }
  else if (g_q_last_op == 0x35u)
    {
      buf[0] = 0x02u;
    }
  else
    {
      buf[0] = 0x5Au;
    }
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_QSPI_Transmit(QSPI_HandleTypeDef *h, uint8_t *buf, uint32_t t)
{
  (void)h; (void)buf; (void)t;
  return HAL_OK;
}
void w2_qspi_rx_cplt(QSPI_HandleTypeDef *hqspi);
void w2_qspi_tx_cplt(QSPI_HandleTypeDef *hqspi);
void w2_qspi_sm_cplt(QSPI_HandleTypeDef *hqspi);
void w2_qspi_err_cplt(QSPI_HandleTypeDef *hqspi);
static HAL_StatusTypeDef HAL_QSPI_Receive_IT(QSPI_HandleTypeDef *h, uint8_t *buf)
{
  buf[0] = 0x77u;
  w2_qspi_rx_cplt(h);
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_QSPI_Transmit_IT(QSPI_HandleTypeDef *h, uint8_t *buf)
{
  (void)buf;
  if (g_q_tx_it_err) { w2_qspi_err_cplt(h); }
  else { w2_qspi_tx_cplt(h); }
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_QSPI_AutoPolling_IT(QSPI_HandleTypeDef *h,
                                                 QSPI_CommandTypeDef *c,
                                                 QSPI_AutoPollingTypeDef *ap)
{
  (void)c; (void)ap;
  g_q_autopoll_timeout = h->Timeout;
  g_q_autopoll_calls++;
  if (g_q_ap_it_err) { w2_qspi_err_cplt(h); }
  else { w2_qspi_sm_cplt(h); }
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_QSPI_MemoryMapped(QSPI_HandleTypeDef *h,
                                               QSPI_CommandTypeDef *c,
                                               QSPI_MemoryMappedTypeDef *m)
{
  (void)h; (void)c; (void)m;
  return HAL_OK;
}

/* OSPI HAL mock types */
typedef struct
{
  uint32_t FifoThreshold;
  uint32_t DualQuad;
  uint32_t MemoryType;
  uint32_t DeviceSize;
  uint32_t ChipSelectHighTime;
  uint32_t FreeRunningClock;
  uint32_t ClockMode;
  uint32_t WrapSize;
  uint32_t ClockPrescaler;
  uint32_t SampleShifting;
  uint32_t DelayHoldQuarterCycle;
  uint32_t ChipSelectBoundary;
  uint32_t DelayBlockBypass;
  uint32_t MaxTran;
  uint32_t Refresh;
} OSPI_InitTypeDef;

typedef struct
{
  OCTOSPI_TypeDef *Instance;
  OSPI_InitTypeDef Init;
  uint32_t         ErrorCode;
  uint32_t         State;
  uint32_t         Timeout;
} OSPI_HandleTypeDef;

typedef struct
{
  uint32_t OperationType;
  uint32_t FlashId;
  uint32_t Instruction;
  uint32_t InstructionMode;
  uint32_t InstructionSize;
  uint32_t InstructionDtrMode;
  uint32_t Address;
  uint32_t AddressMode;
  uint32_t AddressSize;
  uint32_t AddressDtrMode;
  uint32_t AlternateBytes;
  uint32_t AlternateBytesMode;
  uint32_t AlternateBytesSize;
  uint32_t AlternateBytesDtrMode;
  uint32_t DataMode;
  uint32_t NbData;
  uint32_t DataDtrMode;
  uint32_t DummyCycles;
  uint32_t DQSMode;
  uint32_t SIOOMode;
} OSPI_RegularCmdTypeDef;

typedef struct
{
  uint32_t Match;
  uint32_t Mask;
  uint32_t MatchMode;
  uint32_t AutomaticStop;
  uint32_t Interval;
} OSPI_AutoPollingTypeDef;

typedef struct
{
  uint32_t TimeOutActivation;
  uint32_t TimeOutPeriod;
} OSPI_MemoryMappedTypeDef;

typedef struct
{
  uint32_t ClkPort;
  uint32_t DQSPort;
  uint32_t NCSPort;
  uint32_t IOLowPort;
  uint32_t IOHighPort;
  uint32_t Req2AckTime;
} OSPIM_CfgTypeDef;

#define HAL_OSPI_TIMEOUT_DEFAULT_VALUE     5000u
#define HAL_OSPI_STATE_READY               1u
#define HAL_OSPI_ERROR_TIMEOUT             4u
#define HAL_OSPI_IT_TO                     1u
#define HAL_OSPI_IT_SM                     2u
#define HAL_OSPI_IT_FT                     4u
#define HAL_OSPI_IT_TC                     8u
#define HAL_OSPI_IT_TE                     16u
#define HAL_OSPI_FLAG_BUSY                 32u
#define HAL_OSPI_FLAG_TC                   8u
#define HAL_OSPI_FLAG_TE                   16u
#define HAL_OSPI_FLAG_SM                   2u
#define HAL_OSPI_FLAG_TO                   1u
#define HAL_OSPI_OPTYPE_COMMON_CFG         0u
#define HAL_OSPI_OPTYPE_READ_CFG           1u
#define HAL_OSPI_OPTYPE_WRITE_CFG          2u
#define HAL_OSPI_FLASH_ID_1                0u
#define HAL_OSPI_INSTRUCTION_1_LINE        1u
#define HAL_OSPI_INSTRUCTION_8_BITS        0u
#define HAL_OSPI_INSTRUCTION_DTR_DISABLE   0u
#define HAL_OSPI_ADDRESS_NONE              0u
#define HAL_OSPI_ADDRESS_1_LINE            1u
#define HAL_OSPI_ADDRESS_4_LINES           3u
#define HAL_OSPI_ADDRESS_32_BITS           3u
#define HAL_OSPI_ADDRESS_DTR_DISABLE       0u
#define HAL_OSPI_ALTERNATE_BYTES_NONE      0u
#define HAL_OSPI_ALTERNATE_BYTES_4_LINES   3u
#define HAL_OSPI_ALTERNATE_BYTES_8_BITS    0u
#define HAL_OSPI_ALTERNATE_BYTES_DTR_DISABLE 0u
#define HAL_OSPI_DATA_NONE                 0u
#define HAL_OSPI_DATA_1_LINE               1u
#define HAL_OSPI_DATA_4_LINES              3u
#define HAL_OSPI_DATA_DTR_DISABLE          0u
#define HAL_OSPI_DQS_DISABLE               0u
#define HAL_OSPI_SIOO_INST_EVERY_CMD       0u
#define HAL_OSPI_MATCH_MODE_AND            0u
#define HAL_OSPI_AUTOMATIC_STOP_ENABLE     1u
#define HAL_OSPI_TIMEOUT_COUNTER_DISABLE   0u
#define HAL_OSPIM_IOPORT_1_LOW             1u
#define HAL_OSPIM_IOPORT_2_LOW             2u
#define HAL_OSPIM_IOPORT_NONE              0u
#define HAL_OSPI_DUALQUAD_DISABLE          0u
#define HAL_OSPI_MEMTYPE_MICRON            0u
#define HAL_OSPI_FREERUNCLK_DISABLE        0u
#define HAL_OSPI_CLOCK_MODE_0              0u
#define HAL_OSPI_WRAP_NOT_SUPPORTED        0u
#define HAL_OSPI_SAMPLE_SHIFTING_NONE      0u
#define HAL_OSPI_SAMPLE_SHIFTING_HALFCYCLE 1u
#define HAL_OSPI_DHQC_DISABLE              0u
#define HAL_OSPI_DELAY_BLOCK_BYPASSED      1u

#define __HAL_OSPI_DISABLE_IT(h, m)        ((void)(h), (void)(m))
#define __HAL_OSPI_CLEAR_FLAG(h, f)        ((void)(h), (void)(f))
#define __HAL_OSPI_GET_FLAG(h, f)          ((void)(h), (void)(f), RESET)

static uint8_t  g_o_last_op = 0u;
static uint32_t g_o_sr2_read_idx = 0u;
static uint8_t  g_o_wrsr2_vals[4];
static uint32_t g_o_wrsr2_cnt = 0u;
static uint32_t g_o_last_csht = 0u;
static uint32_t g_o_rdsr1_calls = 0u;
static uint32_t g_o_autopoll_calls = 0u;
static uint32_t g_o_autopoll_timeout = 0u;
static uint32_t g_o_mm_timeout = 0u;
static uint8_t  g_o_fail_cmd_op = 0u;
static bool     g_o_fail_abort = false;

static HAL_StatusTypeDef HAL_OSPIM_Config(OSPI_HandleTypeDef *h, OSPIM_CfgTypeDef *c, uint32_t t)
{
  (void)h; (void)c; (void)t;
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_OSPI_Init(OSPI_HandleTypeDef *h)
{
  h->State = HAL_OSPI_STATE_READY;
  h->Timeout = HAL_OSPI_TIMEOUT_DEFAULT_VALUE;
  g_o_last_csht = h->Init.ChipSelectHighTime;
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_OSPI_DeInit(OSPI_HandleTypeDef *h) { (void)h; return HAL_OK; }
static uint32_t HAL_OSPI_GetState(const OSPI_HandleTypeDef *h) { return h->State; }
static HAL_StatusTypeDef HAL_OSPI_SetTimeout(OSPI_HandleTypeDef *h, uint32_t t) { h->Timeout = t; return HAL_OK; }
static void HAL_OSPI_IRQHandler(OSPI_HandleTypeDef *h) { (void)h; }
static HAL_StatusTypeDef HAL_OSPI_Abort(OSPI_HandleTypeDef *h)
{
  if (g_o_fail_abort)
    {
      return HAL_ERROR;
    }
  h->State = HAL_OSPI_STATE_READY;
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_OSPI_Command(OSPI_HandleTypeDef *h, OSPI_RegularCmdTypeDef *c, uint32_t t)
{
  (void)h; (void)t;
  g_o_last_op = (uint8_t)c->Instruction;
  if (g_o_fail_cmd_op != 0u && g_o_last_op == g_o_fail_cmd_op) { return HAL_ERROR; }
  if (g_o_last_op == 0x05u) { g_o_rdsr1_calls++; }
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_OSPI_Receive(OSPI_HandleTypeDef *h, uint8_t *buf, uint32_t t)
{
  (void)h; (void)t;
  if (g_o_last_op == 0x05u)
    {
      buf[0] = 0x00u;
    }
  else if (g_o_last_op == 0x9Fu)
    {
      buf[0] = 0xEFu; buf[1] = 0x40u; buf[2] = 0x20u;
    }
  else if (g_o_last_op == 0x35u)
    {
      /* P1-OSPI-2 probe test:
       *   read 0 (initial):          0x40 (CMP/BP bit set, QE=0)
       *   read 1 (volatile verify):  0x00 (corrupted/volatile ignored, QE=0)
       *   read 2 (NV verify):        0x42 (QE=1 preserved original 0x40!)
       */
      if (g_o_sr2_read_idx == 0u)      { buf[0] = 0x40u; }
      else if (g_o_sr2_read_idx == 1u) { buf[0] = 0x00u; }
      else                             { buf[0] = 0x42u; }
      g_o_sr2_read_idx++;
    }
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_OSPI_Transmit(OSPI_HandleTypeDef *h, uint8_t *buf, uint32_t t)
{
  (void)h; (void)t;
  if (g_o_last_op == 0x31u && g_o_wrsr2_cnt < 4u)
    {
      g_o_wrsr2_vals[g_o_wrsr2_cnt++] = buf[0];
    }
  return HAL_OK;
}
void w2_ospi_rx_cplt(OSPI_HandleTypeDef *hospi);
void w2_ospi_tx_cplt(OSPI_HandleTypeDef *hospi);
void w2_ospi_sm_cplt(OSPI_HandleTypeDef *hospi);
static HAL_StatusTypeDef HAL_OSPI_Receive_IT(OSPI_HandleTypeDef *h, uint8_t *buf)
{
  buf[0] = 0x33u;
  w2_ospi_rx_cplt(h);
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_OSPI_Transmit_IT(OSPI_HandleTypeDef *h, uint8_t *buf)
{
  (void)buf;
  w2_ospi_tx_cplt(h);
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_OSPI_AutoPolling_IT(OSPI_HandleTypeDef *h,
                                                 OSPI_AutoPollingTypeDef *ap)
{
  (void)ap;
  g_o_autopoll_timeout = h->Timeout;
  g_o_autopoll_calls++;
  w2_ospi_sm_cplt(h);
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_OSPI_MemoryMapped(OSPI_HandleTypeDef *h,
                                               OSPI_MemoryMappedTypeDef *m)
{
  (void)m;
  g_o_mm_timeout = h->Timeout;
  return HAL_OK;
}

#define stm32h7_qspi_flash_driver     w2_qspi_flash_driver
#define stm32h7_ospi_flash_driver     w2_ospi_flash_driver
#define HAL_QSPI_RxCpltCallback       w2_qspi_rx_cplt
#define HAL_QSPI_TxCpltCallback       w2_qspi_tx_cplt
#define HAL_QSPI_CmdCpltCallback      w2_qspi_cmd_cplt
#define HAL_QSPI_StatusMatchCallback  w2_qspi_sm_cplt
#define HAL_QSPI_TimeOutCallback      w2_qspi_to_cplt
#define HAL_QSPI_ErrorCallback        w2_qspi_err_cplt
#define HAL_QSPI_AbortCpltCallback    w2_qspi_ab_cplt
#define HAL_OSPI_RxCpltCallback       w2_ospi_rx_cplt
#define HAL_OSPI_TxCpltCallback       w2_ospi_tx_cplt
#define HAL_OSPI_CmdCpltCallback      w2_ospi_cmd_cplt
#define HAL_OSPI_StatusMatchCallback  w2_ospi_sm_cplt
#define HAL_OSPI_TimeOutCallback      w2_ospi_to_cplt
#define HAL_OSPI_ErrorCallback        w2_ospi_err_cplt
#define HAL_OSPI_AbortCpltCallback    w2_ospi_ab_cplt

#include <stm32h7_xspi_nor_common.c>
#include <stm32h7_qspi_flash.c>
#include <stm32h7_ospi_flash.c>

#undef stm32h7_qspi_flash_driver
#undef stm32h7_ospi_flash_driver

static void test_xspi_qspi_and_ospi_regressions(void)
{
  static stm32h7_qspi_flash_priv_storage q_priv;
  static stm32h7_ospi_flash_priv_storage o_priv;
  struct stm32h7_rcc_config rcc_cfg;
  struct stm32h7_irq_config irq_cfg;
  os_resource res_list[2];
  os_device_desc dev;
  struct stm32h7_qspi_flash_driver_config qcfg;
  struct stm32h7_ospi_flash_driver_config ocfg;
  stm32h7_qspi_flash_state *qst;
  stm32h7_ospi_flash_state *ost;
  os_mtd_xip_view view;
  uint8_t buf[16] = { 0u };
  os_result rc;

  /* --- QSPI --- */
  w2_reset_common();
  g_q_autopoll_calls = 0u;
  g_q_rdsr1_calls = 0u;
  g_q_abort_calls = 0u;
  g_q_post_reset_busy_polls = 2u;
  g_q_autopoll_timeout = 0u;
  g_q_fail_cmd_op = 0u;
  g_q_tx_it_err = false;
  g_q_ap_it_err = false;
  g_q_fail_abort = false;

  memset(&rcc_cfg, 0, sizeof(rcc_cfg));
  rcc_cfg.bus_group     = 3u;
  rcc_cfg.ll_bus_periph = UINT32_C(0x00004000);
  memset(&irq_cfg, 0, sizeof(irq_cfg));
  irq_cfg.irqn          = QUADSPI_IRQn;
  irq_cfg.priority      = 10u;

  memset(res_list, 0, sizeof(res_list));
  res_list[0].kind        = OS_RESOURCE_CLOCK;
  res_list[0].config      = (const uint8_t *)&rcc_cfg;
  res_list[0].config_size = sizeof(rcc_cfg);
  res_list[1].kind        = OS_RESOURCE_IRQ;
  res_list[1].config      = (const uint8_t *)&irq_cfg;
  res_list[1].config_size = sizeof(irq_cfg);

  memset(&dev, 0, sizeof(dev));
  dev.name           = "qspi0";
  dev.family         = OS_FAMILY_MTD;
  dev.resources      = res_list;
  dev.resource_count = 2u;
  dev.drv_priv       = (uintptr_t)&q_priv;

  memset(&qcfg, 0, sizeof(qcfg));
  qcfg.reg_base            = (uintptr_t)QUADSPI;
  qcfg.xip_base            = UINT32_C(0x90000000);
  qcfg.total_bytes         = UINT32_C(32) << 20;
  qcfg.erase_size          = 4096u;
  qcfg.block_erase_size    = 65536u;
  qcfg.page_size           = 256u;
  qcfg.expected_jedec_id   = UINT32_C(0x00EF4020);
  qcfg.clock_divider       = 2u;
  qcfg.flash_mode          = STM32H7_QSPI_MODE_BANK1;
  qcfg.mpu_region          = MPU_REGION_NUMBER12;
  qcfg.fsize_reg           = 25u;
  qcfg.cs_high_time_cycles = 6u;
  qcfg.address_size_bits   = 32u;
  qcfg.quad_read_cmd       = 0x6Cu;
  qcfg.quad_read_dummy     = 8u;
  qcfg.quad_prog_cmd       = 0x34u;
  qcfg.sector_erase_cmd    = 0x21u;
  qcfg.block_erase_cmd     = 0xDCu;
  qcfg.transport_mode      = OS_TRANSPORT_IRQ;
  qcfg.irqn                = QUADSPI_IRQn;
  qcfg.volatile_qe_write   = true;

  /* [P3-2] Defense-in-depth family guard: XSPI/QSPI requires OS_FAMILY_MTD */
  dev.family = OS_FAMILY_NONE;
  W2_ASSERT(stm32h7_qspi_flash_probe(&dev, &qcfg).code == OS_TYPE_MISMATCH);
  dev.family = OS_FAMILY_MTD;

  /* P2-QSPI-3: page_size > 512 and opcode<->addr_bits mismatch rejected */
  qcfg.page_size = 1024u;
  W2_ASSERT(stm32h7_qspi_flash_probe(&dev, &qcfg).code == OS_INVALID_ARGUMENT);
  qcfg.page_size = 256u;
  qcfg.address_size_bits = 24u;
  W2_ASSERT(stm32h7_qspi_flash_probe(&dev, &qcfg).code == OS_INVALID_ARGUMENT);
  qcfg.quad_read_cmd = 0x6Bu; /* 32 MB > 16 MB 24-bit die limit */
  W2_ASSERT(stm32h7_qspi_flash_probe(&dev, &qcfg).code == OS_INVALID_ARGUMENT);
  qcfg.address_size_bits = 32u;
  qcfg.quad_read_cmd = 0x6Cu;

  /* P2-QSPI-4: probe() runs post-reset WIP poll with allow_irq=false & no IRQ attach */
  rc = stm32h7_qspi_flash_probe(&dev, &qcfg);
  W2_ASSERT(rc.code == OS_OK);
  W2_ASSERT(g_q_autopoll_calls == 0u);
  W2_ASSERT(g_q_rdsr1_calls == 3u); /* 2 busy + 1 clear post-reset WIP polls */
  W2_ASSERT(g_w2_irq_att_calls == 0u);
  qst = (stm32h7_qspi_flash_state *)(uintptr_t)dev.drv_priv;
  W2_ASSERT(!qst->nor.session_open);

  /* open() rollback when os_device_irq_enable fails */
  g_w2_fail_irq_en = true;
  rc = qst->nor.backend.ops->open(&qst->nor.backend);
  W2_ASSERT(rc.code == OS_IO_ERROR);
  W2_ASSERT(!qst->nor.session_open);
  W2_ASSERT(g_w2_irq_det_calls == 1u);
  W2_ASSERT(g_w2_clk_dis_calls == 1u);
  g_w2_fail_irq_en = false;

  /* open() succeeds; defensive irq_disable ran before attach */
  rc = qst->nor.backend.ops->open(&qst->nor.backend);
  W2_ASSERT(rc.code == OS_OK);
  W2_ASSERT(qst->nor.session_open);
  W2_ASSERT(g_w2_irq_dis_calls >= 1u);

  /* P1-QSPI-1: os_mtd_backend_is_closing cancels xip_enter */
  g_w2_mtd_closing = true;
  rc = qst->nor.backend.ops->xip_enter(&qst->nor.backend, &view, OS_DEADLINE_MS(100));
  W2_ASSERT(rc.code == OS_CANCELLED);
  g_w2_mtd_closing = false;

  /* Non-sticky abort_requested & invalid-arg preservation */
  qst->nor.backend.ops->abort(&qst->nor.backend);
  W2_ASSERT(qst->nor.abort_requested);
  /* OOB read with len==0 checked BEFORE len==0 early exit */
  rc = qst->nor.backend.ops->read(&qst->nor.backend, (uint64_t)qcfg.total_bytes + 1u,
                                  buf, 0u, OS_DEADLINE_MS(100));
  W2_ASSERT(rc.code == OS_INVALID_ARGUMENT);
  W2_ASSERT(qst->nor.abort_requested);
  /* OOB erase returns OS_INVALID_ARGUMENT (NOT OS_ALIGNMENT_ERROR) */
  rc = qst->nor.backend.ops->erase(&qst->nor.backend, qcfg.total_bytes,
                                   4096u, OS_DEADLINE_MS(100));
  W2_ASSERT(rc.code == OS_INVALID_ARGUMENT);
  /* Post-abort read cancels once, clears abort_requested, then next read succeeds */
  rc = qst->nor.backend.ops->read(&qst->nor.backend, 0u, buf, 4u, OS_DEADLINE_MS(100));
  W2_ASSERT(rc.code == OS_CANCELLED);
  W2_ASSERT(!__atomic_load_n(&qst->nor.abort_requested, __ATOMIC_ACQUIRE));
  rc = qst->nor.backend.ops->read(&qst->nor.backend, 0u, buf, 4u, OS_DEADLINE_MS(100));
  W2_ASSERT(rc.code == OS_OK);
  W2_ASSERT(!__atomic_load_n(&qst->nor.abort_requested, __ATOMIC_ACQUIRE));

  /* P2-QSPI-2: xip_enter skips DCIMVAC loop (unmap flushes inside MPU helper) */
  g_w2_inv_dcache_calls = 0u;
  rc = qst->nor.backend.ops->xip_enter(&qst->nor.backend, &view, OS_DEADLINE_MS(100));
  W2_ASSERT(rc.code == OS_OK);
  W2_ASSERT(g_w2_inv_dcache_calls == 0u);

  /* xip_exit disables MPU region (unconditional cache flush lives inside MPU helper) */
  g_w2_mpu_dis_calls = 0u;
  rc = qst->nor.backend.ops->xip_exit(&qst->nor.backend);
  W2_ASSERT(rc.code == OS_OK);
  W2_ASSERT(g_w2_mpu_dis_calls == 1u);
  W2_ASSERT(g_w2_inv_dcache_calls == 0u);

  /* R1-QSPI-P3-1: autopolling_wip_it restores default timeout on success */
  g_q_autopoll_timeout = 0u;
  rc = qspi_hw_autopolling_wip_it(&qst->nor, 25u);
  W2_ASSERT(rc.code == OS_OK);
  W2_ASSERT(g_q_autopoll_timeout == 25u);
  W2_ASSERT(qst->hqspi.Timeout == HAL_QSPI_TIMEOUT_DEFAULT_VALUE);

  /* R1-XSPI-P3-2: xspi_wait_irq_xfer preserves per-operation err_detail */
  g_q_tx_it_err = true;
  rc = qst->nor.backend.ops->write(&qst->nor.backend, 0u, buf, 4u, OS_DEADLINE_MS(100));
  g_q_tx_it_err = false;
  W2_ASSERT(rc.code == OS_IO_ERROR);
  W2_ASSERT(rc.detail == (uint32_t)XSPI_ERR_PROG_IT);

  g_q_ap_it_err = true;
  rc = qst->nor.backend.ops->erase(&qst->nor.backend, 0u, 4096u, OS_DEADLINE_MS(100));
  g_q_ap_it_err = false;
  W2_ASSERT(rc.code == OS_IO_ERROR);
  W2_ASSERT(rc.detail == (uint32_t)XSPI_ERR_AUTOPOLL_IT);

  /* R1-XSPI-P3-3: QSPI raw-opcode failure details encode XSPI_ERR_OPCODE_BASE */
  g_q_fail_cmd_op = STM32H7_XSPI_CMD_WRITE_ENABLE;
  rc = qspi_hw_cmd_simple(&qst->nor, STM32H7_XSPI_CMD_WRITE_ENABLE, 50u);
  W2_ASSERT(rc.code == OS_IO_ERROR);
  W2_ASSERT(rc.detail == ((uint32_t)XSPI_ERR_OPCODE_BASE | STM32H7_XSPI_CMD_WRITE_ENABLE));
  g_q_fail_cmd_op = STM32H7_XSPI_CMD_READ_SR1;
  rc = qspi_hw_cmd_read_reg(&qst->nor, STM32H7_XSPI_CMD_READ_SR1, buf, 1u, 50u);
  W2_ASSERT(rc.code == OS_IO_ERROR);
  W2_ASSERT(rc.detail == ((uint32_t)XSPI_ERR_OPCODE_BASE | STM32H7_XSPI_CMD_READ_SR1));
  g_q_fail_cmd_op = STM32H7_XSPI_CMD_WRITE_SR2;
  rc = qspi_hw_cmd_write_reg(&qst->nor, STM32H7_XSPI_CMD_WRITE_SR2, buf, 1u, 50u);
  g_q_fail_cmd_op = 0u;
  W2_ASSERT(rc.code == OS_IO_ERROR);
  W2_ASSERT(rc.detail == ((uint32_t)XSPI_ERR_OPCODE_BASE | STM32H7_XSPI_CMD_WRITE_SR2));

  /* Gate B: XSPI close() while xip_active unmaps MPU BEFORE hw_reinit_reset()
   * and latches hw_dirty on reset failure until a subsequent reset succeeds.
   */
  W2_ASSERT(qst->nor.backend.ops->xip_enter(&qst->nor.backend, &view,
                                            OS_DEADLINE_MS(100)).code == OS_OK);
  W2_ASSERT(qst->nor.xip_active);
  g_w2_mpu_dis_calls        = 0u;
  g_w2_mpu_dis_at_rcc_reset = 0u;
  g_w2_fail_rcc_reset       = true;
  qst->nor.backend.ops->close(&qst->nor.backend);
  W2_ASSERT(!qst->nor.session_open);
  W2_ASSERT(!qst->nor.xip_active);
  W2_ASSERT(g_w2_mpu_dis_calls == 1u);
  W2_ASSERT(g_w2_mpu_dis_at_rcc_reset == 1u);
  W2_ASSERT(qst->nor.hw_dirty);

  /* Re-open fails with OS_IO_ERROR while reset still fails, then recovers */
  rc = qst->nor.backend.ops->open(&qst->nor.backend);
  W2_ASSERT(rc.code == OS_IO_ERROR);
  W2_ASSERT(qst->nor.hw_dirty);
  W2_ASSERT(!qst->nor.session_open);

  g_w2_fail_rcc_reset = false;
  rc = qst->nor.backend.ops->open(&qst->nor.backend);
  W2_ASSERT(rc.code == OS_OK);
  W2_ASSERT(!qst->nor.hw_dirty);
  W2_ASSERT(qst->nor.session_open);

  /* H-C4 (QSPI): failed abort_hw() -> qspi_hw_reinit_reset() latches hw_dirty = true */
  qst->hqspi.State    = HAL_QSPI_STATE_BUSY;
  g_q_fail_abort      = true;
  g_w2_fail_rcc_reset = true;
  rc = qspi_hw_abort(&qst->nor);
  g_q_fail_abort      = false;
  g_w2_fail_rcc_reset = false;
  W2_ASSERT(rc.code == OS_IO_ERROR);
  W2_ASSERT(qst->nor.hw_dirty);
  /* Next MTD read triggers xspi_ensure_clean_hw() and clears hw_dirty */
  W2_ASSERT(qst->nor.backend.ops->read(&qst->nor.backend, 0u, buf, 4u,
                                       OS_DEADLINE_MS(100)).code == OS_OK);
  W2_ASSERT(!qst->nor.hw_dirty);

  /* R2-P3-2: void close() is idempotent */
  qst->nor.backend.ops->close(&qst->nor.backend);
  qst->nor.backend.ops->close(&qst->nor.backend);
  W2_ASSERT(!qst->nor.session_open);

  /* --- OSPI --- */
  w2_reset_common();
  g_o_sr2_read_idx = 0u;
  g_o_wrsr2_cnt = 0u;
  g_o_last_csht = 0u;
  g_o_rdsr1_calls = 0u;
  g_o_autopoll_calls = 0u;
  g_o_autopoll_timeout = 0u;
  g_o_mm_timeout = 0u;
  g_o_fail_cmd_op = 0u;
  g_o_fail_abort = false;

  rcc_cfg.bus_group     = 7u; /* Custom marker verifying no hardcoded AHB3_GRP1 */
  rcc_cfg.ll_bus_periph = UINT32_C(0x12340000);
  irq_cfg.irqn          = OCTOSPI1_IRQn;
  dev.name              = "ospi0";
  dev.drv_priv          = (uintptr_t)&o_priv;

  memset(&ocfg, 0, sizeof(ocfg));
  ocfg.reg_base            = (uintptr_t)OCTOSPI1;
  ocfg.xip_base            = UINT32_C(0x90000000);
  ocfg.total_bytes         = UINT32_C(64) << 20;
  ocfg.erase_size          = 4096u;
  ocfg.block_erase_size    = 65536u;
  ocfg.page_size           = 256u;
  ocfg.expected_jedec_id   = UINT32_C(0x00EF4020);
  ocfg.clock_prescaler     = 2u;
  ocfg.io_port             = 1u;
  ocfg.mpu_region          = MPU_REGION_NUMBER12;
  ocfg.device_size_pow2    = 26u;
  ocfg.cs_high_time_cycles = 6u;
  ocfg.quad_read_cmd       = 0x6Cu;
  ocfg.quad_read_dummy     = 0u; /* Valid for 0x6C (P2-OSPI-5) */
  ocfg.quad_prog_cmd       = 0x34u;
  ocfg.sector_erase_cmd    = 0x21u;
  ocfg.block_erase_cmd     = 0xDCu;
  ocfg.transport_mode      = OS_TRANSPORT_IRQ;
  ocfg.irqn                = OCTOSPI1_IRQn;
  ocfg.volatile_qe_write   = true;

  /* [P3-2] Defense-in-depth family guard: XSPI/OSPI requires OS_FAMILY_MTD */
  dev.family = OS_FAMILY_BLOCK;
  W2_ASSERT(stm32h7_ospi_flash_probe(&dev, &ocfg).code == OS_TYPE_MISMATCH);
  dev.family = OS_FAMILY_MTD;

  /* P2-OSPI-5 / G2-P2-7: block_erase_cmd==0 and 24-bit opcode 0x6B rejected */
  ocfg.block_erase_cmd = 0u;
  W2_ASSERT(stm32h7_ospi_flash_probe(&dev, &ocfg).code == OS_INVALID_ARGUMENT);
  ocfg.block_erase_cmd = 0xDCu;
  ocfg.quad_read_cmd = 0x6Bu;
  W2_ASSERT(stm32h7_ospi_flash_probe(&dev, &ocfg).code == OS_INVALID_ARGUMENT);
  ocfg.quad_read_cmd = 0x6Cu;

  /* P1-OSPI-1: cs_high_time_cycles range 1..8 enforced */
  ocfg.cs_high_time_cycles = 0u;
  W2_ASSERT(stm32h7_ospi_flash_probe(&dev, &ocfg).code == OS_INVALID_ARGUMENT);
  ocfg.cs_high_time_cycles = 6u;

  rc = stm32h7_ospi_flash_probe(&dev, &ocfg);
  W2_ASSERT(rc.code == OS_OK);
  /* P1-OSPI-1: honored in hospi.Init.ChipSelectHighTime */
  W2_ASSERT(g_o_last_csht == 6u);
  /* P2-OSPI-3: pulse-reset used cached RCC resource */
  W2_ASSERT(g_w2_rcc_reset_calls == 1u);
  W2_ASSERT(g_w2_last_rcc_group == 7u);
  W2_ASSERT(g_w2_last_rcc_periph == UINT32_C(0x12340000));
  /* P1-OSPI-2: NV fallback wrote 0x42 (preserving 0x40 despite 0x00 verify_sr2!) */
  W2_ASSERT(g_o_wrsr2_cnt == 2u);
  W2_ASSERT(g_o_wrsr2_vals[0] == 0x42u);
  W2_ASSERT(g_o_wrsr2_vals[1] == 0x42u);

  ost = (stm32h7_ospi_flash_state *)(uintptr_t)dev.drv_priv;
  W2_ASSERT(ost->nor.backend.ops->open(&ost->nor.backend).code == OS_OK);

  /* P1-OSPI-3: closing aborts xip_enter */
  g_w2_mtd_closing = true;
  W2_ASSERT(ost->nor.backend.ops->xip_enter(&ost->nor.backend, &view,
                                            OS_DEADLINE_MS(100)).code == OS_CANCELLED);
  g_w2_mtd_closing = false;

  /* P2-OSPI-4: IRQ erase invokes HAL_OSPI_AutoPolling_IT */
  g_o_autopoll_calls = 0u;
  W2_ASSERT(ost->nor.backend.ops->erase(&ost->nor.backend, 0u, 4096u,
                                        OS_DEADLINE_MS(100)).code == OS_OK);
  W2_ASSERT(g_o_autopoll_calls == 1u);

  /* P2-OSPI-2: xip_exit issues trailing RDSR1 (0x05) after abort */
  W2_ASSERT(ost->nor.backend.ops->xip_enter(&ost->nor.backend, &view,
                                            OS_DEADLINE_MS(100)).code == OS_OK);
  g_o_rdsr1_calls = 0u;
  W2_ASSERT(ost->nor.backend.ops->xip_exit(&ost->nor.backend).code == OS_OK);
  W2_ASSERT(g_o_rdsr1_calls == 1u);

  /* R1-OSPI-P2-1: autopolling_wip_it & enter_mem_mapped bracket & restore timeout */
  g_o_autopoll_timeout = 0u;
  rc = ospi_hw_autopolling_wip_it(&ost->nor, 25u);
  W2_ASSERT(rc.code == OS_OK);
  W2_ASSERT(g_o_autopoll_timeout == 25u);
  W2_ASSERT(ost->hospi.Timeout == HAL_OSPI_TIMEOUT_DEFAULT_VALUE);

  g_o_mm_timeout = 0u;
  ost->hospi.Timeout = 123u;
  rc = ospi_hw_enter_mem_mapped(&ost->nor);
  W2_ASSERT(rc.code == OS_OK);
  W2_ASSERT(g_o_mm_timeout == STM32H7_XSPI_PROBE_TIMEOUT_MS);
  W2_ASSERT(ost->hospi.Timeout == HAL_OSPI_TIMEOUT_DEFAULT_VALUE);
  W2_ASSERT(ospi_hw_abort(&ost->nor).code == OS_OK);

  /* R1-XSPI-P3-3: OSPI raw-opcode failure details encode XSPI_ERR_OPCODE_BASE */
  g_o_fail_cmd_op = STM32H7_XSPI_CMD_WRITE_ENABLE;
  rc = ospi_hw_cmd_simple(&ost->nor, STM32H7_XSPI_CMD_WRITE_ENABLE, 50u);
  W2_ASSERT(rc.code == OS_IO_ERROR);
  W2_ASSERT(rc.detail == ((uint32_t)XSPI_ERR_OPCODE_BASE | STM32H7_XSPI_CMD_WRITE_ENABLE));
  g_o_fail_cmd_op = STM32H7_XSPI_CMD_READ_SR1;
  rc = ospi_hw_cmd_read_reg(&ost->nor, STM32H7_XSPI_CMD_READ_SR1, buf, 1u, 50u);
  W2_ASSERT(rc.code == OS_IO_ERROR);
  W2_ASSERT(rc.detail == ((uint32_t)XSPI_ERR_OPCODE_BASE | STM32H7_XSPI_CMD_READ_SR1));
  g_o_fail_cmd_op = STM32H7_XSPI_CMD_WRITE_SR2;
  rc = ospi_hw_cmd_write_reg(&ost->nor, STM32H7_XSPI_CMD_WRITE_SR2, buf, 1u, 50u);
  g_o_fail_cmd_op = 0u;
  W2_ASSERT(rc.code == OS_IO_ERROR);
  W2_ASSERT(rc.detail == ((uint32_t)XSPI_ERR_OPCODE_BASE | STM32H7_XSPI_CMD_WRITE_SR2));

  /* H-C4 (OSPI): failed abort_hw() -> ospi_hw_reinit_reset() latches hw_dirty = true */
  ost->hospi.State    = 2u; /* non-READY triggers HAL_OSPI_Abort */
  g_o_fail_abort      = true;
  g_w2_fail_rcc_reset = true;
  rc = ospi_hw_abort(&ost->nor);
  g_o_fail_abort      = false;
  g_w2_fail_rcc_reset = false;
  W2_ASSERT(rc.code == OS_IO_ERROR);
  W2_ASSERT(ost->nor.hw_dirty);
  /* Next MTD read triggers xspi_ensure_clean_hw() and clears hw_dirty */
  W2_ASSERT(ost->nor.backend.ops->read(&ost->nor.backend, 0u, buf, 4u,
                                       OS_DEADLINE_MS(100)).code == OS_OK);
  W2_ASSERT(!ost->nor.hw_dirty);

  ost->nor.backend.ops->close(&ost->nor.backend);
}

/* ==================== 3. SDMMC Mock + Real Source ==================== */

static SDMMC_TypeDef g_mock_sdmmc1;
static SDMMC_TypeDef g_mock_sdmmc2;
static GPIO_TypeDef  g_sd_dummy_gpio;

#define SDMMC1                (&g_mock_sdmmc1)
#define SDMMC2                (&g_mock_sdmmc2)
#define SDMMC1_IRQn           ((IRQn_Type)49)
#define SDMMC2_IRQn           ((IRQn_Type)124)
#define W2_SDMMC1_RCC_PERIPH  LL_AHB3_GRP1_PERIPH_SDMMC1
#ifndef RCC_PERIPHCLK_SDMMC
#  define RCC_PERIPHCLK_SDMMC UINT64_C(0x1000)
#endif

typedef enum w2_sd_evt
{
  SD_EVT_DCTRL_ZERO  = 1,
  SD_EVT_IDMA_OFF    = 2,
  SD_EVT_FIFORST_SET = 3,
  SD_EVT_CMD12_STOP  = 4,
  SD_EVT_RCC_RESET   = 5
} w2_sd_evt;

static w2_sd_evt g_sd_trace[32];
static uint32_t  g_sd_trace_len = 0u;

static void w2_sd_trace_push(w2_sd_evt e)
{
  if (g_sd_trace_len < 32u)
    {
      g_sd_trace[g_sd_trace_len++] = e;
    }
}

typedef struct w2_sd_sim
{
  bool     stuck_dpsmact;
  bool     stuck_after_rcc_reset;
  bool     cmd_timeout;
  bool     cmd_crcfail;
  bool     cmd_leave_cmdact_stuck;
  bool     cmd_stall_cpsmen_only;
  bool     cmd12_leave_cmdact_stuck;
  bool     cmd12_stall_silent;
  bool     cdc_armed;
  bool     cdc_saw_active;
  uint32_t cdc_idle_reads;
  uint32_t cdc_active_reads;
  uint32_t cdc_complete_flags;
  volatile bool *abort_flag_on_cmd;
  bool     set_busyd0end_on_cmd;
  bool     inject_late_idmate_on_idma_off;
  uint32_t cmdact_clear_after_reads;
  uint32_t next_resp[4];
  uint8_t  next_respcmd;
  bool     start_dpsm_on_cmdtrans;
  bool     auto_complete_poll_rx;
  bool     auto_complete_poll_tx;
  uint32_t poll_end_err_flags;

  uint32_t rx_fifo_words[256];
  uint32_t rx_fifo_pos;
  uint32_t rx_fifo_len;
  uint32_t tx_fifo_words[256];
  uint32_t tx_fifo_len;

  uint32_t reserved_mask27_writes;
  uint32_t ignored_active_writes;
  uint32_t invalid_fiforst_writes;
  uint32_t valid_fiforst_writes;
  uint32_t clkcr_active_violations;
  uint32_t cmd_active_violations;
  uint32_t cmd12_stop_cmds;
  uint32_t isr_inject_sta;
  uint32_t isr_cleared_busyd0end;
  uint32_t last_cmd_reg;
  uint32_t last_cmd_index;
  uint32_t last_cmd_arg;
  uint32_t last_clkcr_init;

  bool     cd_pin_high;
  bool     wp_pin_high;
  uint32_t exti_attach_calls;
  uint32_t exti_detach_calls;
  uint32_t work_queue_calls;
  uint32_t work_cancel_calls;
  uint32_t cd_notify_calls;
  bool     cd_notify_last_inserted;
  stm32h7_exti_listener *attached_exti;
} w2_sd_sim;

static w2_sd_sim g_sd_sim;
static _Thread_local bool g_sd_in_isr = false;

static void w2_sd_sim_reset(void)
{
  memset(&g_sd_sim, 0, sizeof(g_sd_sim));
  g_sd_sim.next_respcmd = 0xFFu;
  g_sd_trace_len        = 0u;
}

static void w2_sd_on_rcc_reset(uint8_t grp, uint32_t periph)
{
  if (grp == (uint8_t)STM32H7_LL_BUS_AHB3_GRP1 &&
      periph == W2_SDMMC1_RCC_PERIPH)
    {
      w2_sd_trace_push(SD_EVT_RCC_RESET);
      if (!g_sd_sim.stuck_after_rcc_reset)
        {
          memset(&g_mock_sdmmc1, 0, sizeof(g_mock_sdmmc1));
        }
    }
}

/* Silicon-faithful RM0468 register write model for SDMMC1:
 *  - Rejects any write setting reserved MASKR[27] (SDMMC_STA_IDMATE).
 *  - Rejects any write to CMD while CMDACT == 1 || CMD.CPSMEN == 1 (RM0468 §55.9.5).
 *  - Rejects any write to CLKCR while CMDACT == 1 || CMD.CPSMEN == 1 || DPSMACT == 1.
 *  - Enforces RM0468 §55.9.8/§55.9.9/§55.9.16 write-ignore on DLEN,
 *    DCTRL (DTEN/DTDIR/DTMODE/DBLOCKSIZE), and IDMACTRL while DPSMACT == 1.
 *  - Enforces RM0468 §55.9.9 FIFORST validity strictly when
 *    POWER == Power-On (0b11) && DPSMACT == 1 && IDMAEN == 0.
 */
static void w2_sd_write_reg(volatile uint32_t *reg, uint32_t val)
{
  const uint32_t active_ro = SDMMC_DCTRL_DTEN | SDMMC_DCTRL_DTDIR |
                             SDMMC_DCTRL_DTMODE | SDMMC_DCTRL_DBLOCKSIZE;
  uint32_t sta   = __atomic_load_n(&g_mock_sdmmc1.STA, __ATOMIC_ACQUIRE);
  uint32_t cmd_r = __atomic_load_n(&g_mock_sdmmc1.CMD, __ATOMIC_ACQUIRE);
  bool dpsm_act  = (sta & SDMMC_FLAG_DPSMACT) != 0u;
  bool cmd_act   = (sta & SDMMC_FLAG_CMDACT)  != 0u ||
                   (cmd_r & SDMMC_CMD_CPSMEN) != 0u;

  if (reg == &g_mock_sdmmc1.MASK)
    {
      if ((val & SDMMC_STA_IDMATE) != 0u)
        {
          g_sd_sim.reserved_mask27_writes++;
          W2_ASSERT((val & SDMMC_STA_IDMATE) == 0u);
        }
      __atomic_store_n(reg, val, __ATOMIC_RELEASE);
      return;
    }

  if (reg == &g_mock_sdmmc1.CMD)
    {
      if (cmd_act)
        {
          g_sd_sim.cmd_active_violations++;
          W2_ASSERT(false);
        }
      __atomic_store_n(reg, val, __ATOMIC_RELEASE);
      return;
    }

  if (reg == &g_mock_sdmmc1.CLKCR)
    {
      if (cmd_act || dpsm_act)
        {
          g_sd_sim.clkcr_active_violations++;
          W2_ASSERT(false);
        }
      *reg = val;
      return;
    }

  if (reg == &g_mock_sdmmc1.DLEN)
    {
      if (dpsm_act)
        {
          g_sd_sim.ignored_active_writes++;
          return;
        }
      *reg = val;
      return;
    }

  if (reg == &g_mock_sdmmc1.DCTRL)
    {
      if ((val & SDMMC_DCTRL_FIFORST) != 0u)
        {
          bool powered = (g_mock_sdmmc1.POWER & SDMMC_POWER_PWRCTRL) ==
                         SDMMC_POWER_PWRCTRL;
          if (powered && dpsm_act &&
              (g_mock_sdmmc1.IDMACTRL & SDMMC_IDMA_IDMAEN) == 0u)
            {
              g_sd_sim.valid_fiforst_writes++;
              w2_sd_trace_push(SD_EVT_FIFORST_SET);
              g_sd_sim.rx_fifo_pos = 0u;
              g_sd_sim.rx_fifo_len = 0u;
              val &= ~SDMMC_DCTRL_FIFORST;
            }
          else
            {
              g_sd_sim.invalid_fiforst_writes++;
              W2_ASSERT(false);
            }
        }
      if (dpsm_act)
        {
          if ((val & active_ro) != (*reg & active_ro))
            {
              g_sd_sim.ignored_active_writes++;
            }
          *reg = (*reg & active_ro) | (val & ~active_ro);
          return;
        }
      *reg = val;
      if (val == 0u)
        {
          w2_sd_trace_push(SD_EVT_DCTRL_ZERO);
        }
      return;
    }

  if (reg == &g_mock_sdmmc1.IDMACTRL)
    {
      if (dpsm_act)
        {
          g_sd_sim.ignored_active_writes++;
          return;
        }
      *reg = val;
      if (val == SDMMC_DISABLE_IDMA)
        {
          w2_sd_trace_push(SD_EVT_IDMA_OFF);
          if (g_sd_sim.inject_late_idmate_on_idma_off)
            {
              g_sd_sim.inject_late_idmate_on_idma_off = false;
              __atomic_fetch_or(&g_mock_sdmmc1.STA, SDMMC_FLAG_IDMATE,
                                __ATOMIC_ACQ_REL);
            }
        }
      return;
    }

  *reg = val;
}

static inline void w2_sd_enable_it(SDMMC_TypeDef *s, uint32_t it)
{
  if ((it & SDMMC_STA_IDMATE) != 0u)
    {
      g_sd_sim.reserved_mask27_writes++;
      W2_ASSERT((it & SDMMC_STA_IDMATE) == 0u);
    }
  __atomic_fetch_or(&s->MASK, it, __ATOMIC_ACQ_REL);
}

static inline uint32_t w2_sd_read_reg(const volatile uint32_t *reg)
{
  uint32_t val = __atomic_load_n(reg, __ATOMIC_ACQUIRE);

  if (reg == &g_mock_sdmmc1.STA)
    {
      if (g_sd_in_isr)
        {
          uint32_t inject = __atomic_exchange_n(&g_sd_sim.isr_inject_sta, 0u,
                                                __ATOMIC_ACQ_REL);
          if (inject != 0u)
            {
              __atomic_store_n(&g_mock_sdmmc1.STA, inject, __ATOMIC_RELEASE);
              val = inject;
            }
        }
      if (g_sd_sim.cdc_armed)
        {
          if (g_sd_sim.cdc_idle_reads > 0u)
            {
              g_sd_sim.cdc_idle_reads--;
              if (g_sd_sim.cdc_idle_reads == 0u &&
                  g_sd_sim.cdc_active_reads > 0u)
                {
                  __atomic_fetch_or(&g_mock_sdmmc1.STA, SDMMC_FLAG_CMDACT,
                                    __ATOMIC_ACQ_REL);
                }
            }
          else if (g_sd_sim.cdc_active_reads > 0u)
            {
              g_sd_sim.cdc_saw_active = true;
              g_sd_sim.cdc_active_reads--;
              if (g_sd_sim.cdc_active_reads == 0u)
                {
                  __atomic_fetch_and(&g_mock_sdmmc1.STA, ~SDMMC_FLAG_CMDACT,
                                     __ATOMIC_ACQ_REL);
                  __atomic_fetch_and(&g_mock_sdmmc1.CMD, ~SDMMC_CMD_CPSMEN,
                                     __ATOMIC_ACQ_REL);
                  __atomic_fetch_or(&g_mock_sdmmc1.STA,
                                    g_sd_sim.cdc_complete_flags,
                                    __ATOMIC_ACQ_REL);
                  g_sd_sim.cdc_armed = false;
                }
            }
        }
      else if ((val & SDMMC_FLAG_CMDACT) != 0u &&
               g_sd_sim.cmdact_clear_after_reads > 0u)
        {
          g_sd_sim.cmdact_clear_after_reads--;
          if (g_sd_sim.cmdact_clear_after_reads == 0u)
            {
              __atomic_fetch_and(&g_mock_sdmmc1.STA, ~SDMMC_FLAG_CMDACT,
                                 __ATOMIC_ACQ_REL);
              val &= ~SDMMC_FLAG_CMDACT;
            }
        }
    }

  return val;
}

static inline bool w2_sd_get_flag(const SDMMC_TypeDef *s, uint32_t f)
{
  return (w2_sd_read_reg(&s->STA) & f) != 0u;
}

#define __SDMMC_GET_FLAG(inst, f)     w2_sd_get_flag((inst), (f))
#define __SDMMC_CLEAR_FLAG(inst, f) \
  do \
    { \
      if (g_sd_in_isr && (((f) & SDMMC_FLAG_BUSYD0END) != 0u)) \
        { \
          __atomic_fetch_add(&g_sd_sim.isr_cleared_busyd0end, 1u, __ATOMIC_ACQ_REL); \
        } \
      __atomic_fetch_or(&(inst)->ICR, (f), __ATOMIC_ACQ_REL); \
      __atomic_fetch_and(&(inst)->STA, ~(f), __ATOMIC_ACQ_REL); \
    } \
  while (0)
#define __SDMMC_ENABLE_IT(inst, it)   w2_sd_enable_it((inst), (it))
#define __SDMMC_DISABLE_IT(inst, it)  __atomic_fetch_and(&(inst)->MASK, ~(it), __ATOMIC_ACQ_REL)
#define __SDMMC_CMDTRANS_ENABLE(inst)  w2_sd_write_reg(&(inst)->CMD, (inst)->CMD | SDMMC_CMD_CMDTRANS)
#define __SDMMC_CMDTRANS_DISABLE(inst) w2_sd_write_reg(&(inst)->CMD, (inst)->CMD & ~SDMMC_CMD_CMDTRANS)
#define __SDMMC_CMDSTOP_ENABLE(inst)   w2_sd_write_reg(&(inst)->CMD, (inst)->CMD | SDMMC_CMD_CMDSTOP)
#define __SDMMC_CMDSTOP_DISABLE(inst)  w2_sd_write_reg(&(inst)->CMD, (inst)->CMD & ~SDMMC_CMD_CMDSTOP)

static inline uint32_t SDMMC_Init(SDMMC_TypeDef *s, SDMMC_InitTypeDef i)
{
  uint32_t clkcr = (i.ClockDiv & UINT32_C(0x3FF)) |
                   (i.ClockPowerSave << 12u) |
                   (i.BusWide << 14u) |
                   (i.HardwareFlowControl << 17u);

  w2_sd_write_reg(&s->CLKCR, clkcr);
  g_sd_sim.last_clkcr_init = s->CLKCR;
  return 0u;
}

static inline uint32_t SDMMC_PowerState_ON(SDMMC_TypeDef *s)
{
  s->POWER = 3u;
  return 0u;
}

static inline uint32_t SDMMC_PowerState_OFF(SDMMC_TypeDef *s)
{
  s->POWER = 0u;
  return 0u;
}

static inline uint32_t SDMMC_ConfigData(SDMMC_TypeDef *s,
                                        SDMMC_DataInitTypeDef *d)
{
  w2_sd_write_reg(&s->DTIMER, d->DataTimeOut);
  w2_sd_write_reg(&s->DLEN, d->DataLength);
  w2_sd_write_reg(&s->DCTRL,
                  (d->DataBlockSize << 4u) |
                  (d->TransferDir << 1u) |
                  (d->TransferMode << 2u) |
                  d->DPSM);
  return 0u;
}

static inline uint32_t SDMMC_SendCommand(SDMMC_TypeDef *s,
                                         SDMMC_CmdInitTypeDef *c)
{
  uint32_t cmd_val;

  s->ARG = c->Argument;
  cmd_val = (s->CMD & (SDMMC_CMD_CMDTRANS | SDMMC_CMD_CMDSTOP)) |
            (c->CmdIndex & UINT32_C(0x3F)) |
            (c->Response << 8u) |
            (c->CPSM << 12u);
  w2_sd_write_reg(&s->CMD, cmd_val);
  g_sd_sim.last_cmd_reg   = cmd_val;
  g_sd_sim.last_cmd_index = c->CmdIndex;
  g_sd_sim.last_cmd_arg   = c->Argument;

  if (c->CmdIndex == SDMMC_CMD_STOP_TRANSMISSION &&
      (cmd_val & SDMMC_CMD_CMDSTOP) != 0u)
    {
      g_sd_sim.cmd12_stop_cmds++;
      w2_sd_trace_push(SD_EVT_CMD12_STOP);
      if (g_sd_sim.cmd12_stall_silent)
        {
          __atomic_fetch_and(&s->STA,
                             ~(SDMMC_FLAG_DPSMACT | SDMMC_FLAG_CMDACT |
                               SDMMC_FLAG_CMDREND | SDMMC_FLAG_CCRCFAIL |
                               SDMMC_FLAG_CTIMEOUT),
                             __ATOMIC_ACQ_REL);
          return 0u;
        }
      if (g_sd_sim.cdc_idle_reads > 0u ||
          g_sd_sim.cdc_active_reads > 0u)
        {
          __atomic_fetch_and(&s->STA,
                             ~(SDMMC_FLAG_DPSMACT | SDMMC_FLAG_CMDACT |
                               SDMMC_FLAG_CMDREND | SDMMC_FLAG_CCRCFAIL |
                               SDMMC_FLAG_CTIMEOUT),
                             __ATOMIC_ACQ_REL);
          g_sd_sim.cdc_complete_flags = SDMMC_FLAG_CMDREND | SDMMC_FLAG_DABORT;
          g_sd_sim.cdc_armed          = true;
          g_sd_sim.cdc_saw_active     = false;
          return 0u;
        }
      if (g_sd_sim.cmd12_leave_cmdact_stuck)
        {
          __atomic_fetch_or(&s->STA, SDMMC_FLAG_CMDACT, __ATOMIC_ACQ_REL);
          return 0u;
        }
      if (!g_sd_sim.stuck_dpsmact)
        {
          __atomic_fetch_and(&s->STA,
                             ~(SDMMC_FLAG_DPSMACT | SDMMC_FLAG_CMDACT),
                             __ATOMIC_ACQ_REL);
          __atomic_fetch_or(&s->STA, SDMMC_FLAG_DABORT, __ATOMIC_ACQ_REL);
        }
    }

  if (g_sd_sim.cmd_stall_cpsmen_only)
    {
      /* Hold CMD.CPSMEN == 1 with STA.CMDACT == 0 (mid-CDC stall) */
      __atomic_fetch_and(&s->STA,
                         ~(SDMMC_FLAG_CMDACT | SDMMC_FLAG_CMDREND |
                           SDMMC_FLAG_CMDSENT | SDMMC_FLAG_CCRCFAIL |
                           SDMMC_FLAG_CTIMEOUT),
                         __ATOMIC_ACQ_REL);
      if (g_sd_sim.abort_flag_on_cmd != NULL)
        {
          __atomic_store_n(g_sd_sim.abort_flag_on_cmd, true, __ATOMIC_RELEASE);
        }
      return 0u;
    }

  if (g_sd_sim.cdc_idle_reads > 0u || g_sd_sim.cdc_active_reads > 0u)
    {
      __atomic_fetch_and(&s->STA,
                         ~(SDMMC_FLAG_CMDACT | SDMMC_FLAG_CMDREND |
                           SDMMC_FLAG_CMDSENT | SDMMC_FLAG_CCRCFAIL |
                           SDMMC_FLAG_CTIMEOUT),
                         __ATOMIC_ACQ_REL);
      g_sd_sim.cdc_complete_flags = (c->Response == SDMMC_RESPONSE_NO) ?
                                    SDMMC_FLAG_CMDSENT : SDMMC_FLAG_CMDREND;
      g_sd_sim.cdc_armed          = true;
      g_sd_sim.cdc_saw_active     = false;
      if (g_sd_sim.abort_flag_on_cmd != NULL)
        {
          __atomic_store_n(g_sd_sim.abort_flag_on_cmd, true, __ATOMIC_RELEASE);
        }
      return 0u;
    }

  if (g_sd_sim.cmd_leave_cmdact_stuck)
    {
      __atomic_fetch_or(&s->STA, SDMMC_FLAG_CMDACT, __ATOMIC_ACQ_REL);
      if (g_sd_sim.abort_flag_on_cmd != NULL)
        {
          __atomic_store_n(g_sd_sim.abort_flag_on_cmd, true, __ATOMIC_RELEASE);
        }
      return 0u;
    }

  /* RM0468 §55.9.5: hardware clears CPSMEN when CPSM returns to Idle */
  __atomic_fetch_and(&s->CMD, ~SDMMC_CMD_CPSMEN, __ATOMIC_ACQ_REL);

  s->RESP1   = g_sd_sim.next_resp[0];
  s->RESP2   = g_sd_sim.next_resp[1];
  s->RESP3   = g_sd_sim.next_resp[2];
  s->RESP4   = g_sd_sim.next_resp[3];
  s->RESPCMD = (g_sd_sim.next_respcmd == 0xFFu) ?
               c->CmdIndex : g_sd_sim.next_respcmd;

  if (g_sd_sim.cmd_timeout)
    {
      __atomic_fetch_or(&s->STA, SDMMC_FLAG_CTIMEOUT, __ATOMIC_ACQ_REL);
      return 0u;
    }
  if (g_sd_sim.cmd_crcfail)
    {
      __atomic_fetch_or(&s->STA, SDMMC_FLAG_CCRCFAIL, __ATOMIC_ACQ_REL);
      return 0u;
    }

  __atomic_fetch_or(&s->STA,
                    (c->Response == SDMMC_RESPONSE_NO ?
                     SDMMC_FLAG_CMDSENT : SDMMC_FLAG_CMDREND) |
                    (g_sd_sim.set_busyd0end_on_cmd ? SDMMC_FLAG_BUSYD0END : 0u),
                    __ATOMIC_ACQ_REL);

  if ((cmd_val & SDMMC_CMD_CMDTRANS) != 0u && g_sd_sim.start_dpsm_on_cmdtrans)
    {
      uint32_t dsta = SDMMC_FLAG_DPSMACT | g_sd_sim.poll_end_err_flags;

      if (g_sd_sim.poll_end_err_flags != 0u)
        {
          dsta |= SDMMC_FLAG_RXFIFOE;
        }
      else if (g_sd_sim.auto_complete_poll_rx)
        {
          uint32_t rem = g_sd_sim.rx_fifo_len - g_sd_sim.rx_fifo_pos;
          if (rem >= 8u)
            {
              dsta |= SDMMC_FLAG_RXFIFOHF;
            }
          if (rem == 0u)
            {
              dsta |= SDMMC_FLAG_RXFIFOE;
            }
        }
      else if (g_sd_sim.auto_complete_poll_tx &&
               g_sd_sim.poll_end_err_flags == 0u)
        {
          dsta |= SDMMC_FLAG_TXFIFOHE;
        }
      __atomic_fetch_or(&s->STA, dsta, __ATOMIC_ACQ_REL);
    }

  return 0u;
}

static inline uint32_t SDMMC_ReadFIFO(SDMMC_TypeDef *s)
{
  if (g_sd_sim.rx_fifo_len > 0u)
    {
      uint32_t word = 0u;
      uint32_t rem;

      if (g_sd_sim.rx_fifo_pos < g_sd_sim.rx_fifo_len)
        {
          word = g_sd_sim.rx_fifo_words[g_sd_sim.rx_fifo_pos++];
        }
      rem = g_sd_sim.rx_fifo_len - g_sd_sim.rx_fifo_pos;
      if (rem < 8u)
        {
          __atomic_fetch_and(&s->STA, ~SDMMC_FLAG_RXFIFOHF, __ATOMIC_ACQ_REL);
        }
      if (rem == 0u)
        {
          if (g_sd_sim.auto_complete_poll_rx)
            {
              /* Real STM32H7 SDMMC v2: FIFO fully drained -> DATAEND and Idle
               * (DPSMACT == 0, RXFIFOE == 0).
               */
              __atomic_fetch_and(&s->STA,
                                 ~(SDMMC_FLAG_DPSMACT | SDMMC_FLAG_RXFIFOHF |
                                   SDMMC_FLAG_RXFIFOE),
                                 __ATOMIC_ACQ_REL);
              __atomic_fetch_or(&s->STA, SDMMC_FLAG_DATAEND, __ATOMIC_ACQ_REL);
            }
          else
            {
              __atomic_fetch_or(&s->STA, SDMMC_FLAG_RXFIFOE, __ATOMIC_ACQ_REL);
            }
        }
      return word;
    }

  return s->FIFO;
}

static inline uint32_t SDMMC_WriteFIFO(SDMMC_TypeDef *s, uint32_t *w)
{
  s->FIFO = *w;
  if (g_sd_sim.auto_complete_poll_tx && g_sd_sim.tx_fifo_len < 256u)
    {
      g_sd_sim.tx_fifo_words[g_sd_sim.tx_fifo_len++] = *w;
      if (g_sd_sim.tx_fifo_len * 4u >= s->DLEN)
        {
          __atomic_fetch_and(&s->STA,
                             ~(SDMMC_FLAG_DPSMACT | SDMMC_FLAG_TXFIFOHE),
                             __ATOMIC_ACQ_REL);
          __atomic_fetch_or(&s->STA, SDMMC_FLAG_DATAEND, __ATOMIC_ACQ_REL);
        }
    }
  return 0u;
}

static inline uint32_t SDMMC_GetResponse(const SDMMC_TypeDef *s, uint32_t r)
{
  switch (r)
    {
      case SDMMC_RESP1: return s->RESP1;
      case SDMMC_RESP2: return s->RESP2;
      case SDMMC_RESP3: return s->RESP3;
      default:          return s->RESP4;
    }
}

static inline uint8_t SDMMC_GetCommandResponse(const SDMMC_TypeDef *s)
{
  return (uint8_t)s->RESPCMD;
}

#define CONFIG_SCHED_LPWORK 1
#include <nuttx/wqueue.h>

static bool w2_sd_pin_spec_valid(stm32h7_pin_spec spec)
{
  return (spec & STM32H7_PIN_SPEC_RESERVED_MASK) == 0u &&
         stm32h7_pin_port(spec) < STM32H7_GPIO_PORT_COUNT &&
         stm32h7_pin_mode(spec) <= STM32H7_PIN_MODE_ANALOG;
}

static GPIO_TypeDef *w2_sd_gpio_port_by_index(uint32_t port_index)
{
  return port_index < STM32H7_GPIO_PORT_COUNT ? &g_sd_dummy_gpio : NULL;
}

static os_result w2_sd_gpio_read_pin(uint32_t port_index,
                                     uint32_t line,
                                     bool *out_high)
{
  if (out_high == NULL)
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_PLATFORM, 0u, 0u };
    }
  /* CD mock pin is port 3 line 7; WP mock pin is port 3 line 8 */
  *out_high = (port_index == 3u && line == 8u) ?
              g_sd_sim.wp_pin_high : g_sd_sim.cd_pin_high;
  return OS_RESULT_OK;
}

static os_result w2_sd_exti_attach(uint32_t port_index,
                                   uint32_t line,
                                   stm32h7_exti_edge edge,
                                   uint8_t irq_priority,
                                   stm32h7_exti_listener *listener)
{
  (void)port_index;
  (void)line;
  (void)edge;
  (void)irq_priority;
  g_sd_sim.exti_attach_calls++;
  g_sd_sim.attached_exti = listener;
  return OS_RESULT_OK;
}

static void w2_sd_exti_detach(uint32_t port_index, uint32_t line)
{
  (void)port_index;
  (void)line;
  g_sd_sim.exti_detach_calls++;
  g_sd_sim.attached_exti = NULL;
}

static void w2_sd_notify_cd(os_sdmmc_slot *slot, bool inserted)
{
  (void)slot;
  g_sd_sim.cd_notify_calls++;
  g_sd_sim.cd_notify_last_inserted = inserted;
}

static int w2_sd_work_queue(int qid, struct work_s *work, worker_t worker,
                            void *arg, clock_t delay)
{
  (void)delay;
  if (work != NULL)
    {
      work->qid    = qid;
      work->worker = worker;
      work->arg    = arg;
      work->queued = true;
    }
  g_sd_sim.work_queue_calls++;
  return 0;
}

static int w2_sd_work_cancel_sync(int qid, struct work_s *work)
{
  (void)qid;
  if (work != NULL)
    {
      work->queued = false;
    }
  g_sd_sim.work_cancel_calls++;
  return 0;
}

#undef READ_REG
#undef WRITE_REG
#undef SET_BIT
#define READ_REG(REG)       w2_sd_read_reg(&(REG))
#define WRITE_REG(REG, VAL) w2_sd_write_reg(&(REG), (uint32_t)(VAL))
#define SET_BIT(REG, BIT)   w2_sd_write_reg(&(REG), (uint32_t)((REG) | (uint32_t)(BIT)))

#define stm32h7_pin_spec_valid         w2_sd_pin_spec_valid
#define stm32h7_gpio_port_by_index     w2_sd_gpio_port_by_index
#define stm32h7_gpio_read_claimed_pin  w2_sd_gpio_read_pin
#define stm32h7_gpio_exti_attach       w2_sd_exti_attach
#define stm32h7_gpio_exti_detach       w2_sd_exti_detach
#define os_sdmmc_hc_notify_card_detect w2_sd_notify_cd
#define work_queue                     w2_sd_work_queue
#define work_cancel_sync               w2_sd_work_cancel_sync

OS_DRIVER_DECLARE(w2_sdmmc_driver, struct stm32h7_sdmmc_driver_config);
#define stm32h7_sdmmc_driver w2_sdmmc_driver
#define validate_hw_config   w2_sdmmc_validate_hw_config
#include <stm32h7_sdmmc_xfer.c>
#include <stm32h7_sdmmc.c>
#undef validate_hw_config
#undef stm32h7_sdmmc_driver
#undef work_cancel_sync
#undef work_queue
#undef os_sdmmc_hc_notify_card_detect
#undef stm32h7_gpio_exti_detach
#undef stm32h7_gpio_exti_attach
#undef stm32h7_gpio_read_claimed_pin
#undef stm32h7_gpio_port_by_index
#undef stm32h7_pin_spec_valid
#undef CONFIG_SCHED_LPWORK
#undef READ_REG
#undef WRITE_REG
#undef SET_BIT

typedef struct w2_sd_busy_helper_ctx
{
  stm32h7_sdmmc_port *port;
  bool                fire_irq;
  bool                isr_handled_busyd0end;
  uint32_t            delay_ms;
} w2_sd_busy_helper_ctx;

static void w2_sd_busy_helper_thread(void *arg)
{
  w2_sd_busy_helper_ctx *ctx = (w2_sd_busy_helper_ctx *)arg;
  uint32_t spins = 0u;

  while ((__atomic_load_n(&g_mock_sdmmc1.MASK, __ATOMIC_ACQUIRE) &
          SDMMC_IT_BUSYD0END) == 0u && spins < 200u)
    {
      h7_sleep_ms(1u);
      spins++;
    }
  if (ctx->delay_ms > 0u)
    {
      h7_sleep_ms(ctx->delay_ms);
    }
  if (ctx->fire_irq)
    {
      /* Serialize strictly AFTER sdmmc_wait_busy_irq() unlocks port->lock
       * past its pre-sleep sdmmc_d0_is_ready() check, then verify pre-ISR
       * MASK/ICR state before injecting BUSYD0END into the ISR.
       */
      irqstate_t flags = spin_lock_irqsave(&ctx->port->lock);
      bool armed_waiting = (ctx->port->busy_state == SDMMC_BUSY_WAITING);
      spin_unlock_irqrestore(&ctx->port->lock, flags);

      bool pre_ok = armed_waiting &&
          ((__atomic_load_n(&g_mock_sdmmc1.MASK, __ATOMIC_ACQUIRE) &
            SDMMC_IT_BUSYD0END) != 0u) &&
          ((__atomic_load_n(&g_mock_sdmmc1.ICR, __ATOMIC_ACQUIRE) &
            SDMMC_FLAG_BUSYD0END) == 0u);
      __atomic_store_n(&g_sd_sim.isr_inject_sta, SDMMC_FLAG_BUSYD0END,
                       __ATOMIC_RELEASE);
      g_sd_in_isr = true;
      stm32h7_sdmmc_irq_handler(&ctx->port->irq_listener);
      g_sd_in_isr = false;
      ctx->isr_handled_busyd0end = pre_ok &&
          ((__atomic_load_n(&g_mock_sdmmc1.ICR, __ATOMIC_ACQUIRE) &
            SDMMC_FLAG_BUSYD0END) != 0u) &&
          ((__atomic_load_n(&g_mock_sdmmc1.MASK, __ATOMIC_ACQUIRE) &
            SDMMC_IT_BUSYD0END) == 0u);
    }
  else
    {
      /* Non-R1b busy drop (CMD24 / sync): D0 goes ready WITHOUT BUSYD0END */
      __atomic_store_n(&g_mock_sdmmc1.STA, 0u, __ATOMIC_RELEASE);
    }
}

static void test_sdmmc_regressions(void)
{
  static _Alignas(64) stm32h7_sdmmc_priv_storage sd_priv;
  static uint8_t s_rx_buf[512];
  static uint8_t s_tx_buf[512];
  static const stm32h7_pin_spec k_sd_cd_pin =
      (stm32h7_pin_spec)(STM32H7_PIN_SPEC(3u, 7u, STM32H7_PIN_MODE_INPUT,
                                          1u, 0u, 0u, false, false) |
                         STM32H7_PIN_SPEC_EXTI);
  static const stm32h7_pin_spec k_sd_wp_pin =
      STM32H7_PIN_SPEC(3u, 8u, STM32H7_PIN_MODE_INPUT,
                       1u, 0u, 0u, false, false);
  static const stm32h7_pin_spec k_sd_pins[8] =
  {
    STM32H7_PIN_SPEC(2u, 12u, STM32H7_PIN_MODE_AF_PP, 0u, 3u, 12u, false, false),
    STM32H7_PIN_SPEC(3u,  2u, STM32H7_PIN_MODE_AF_PP, 1u, 3u, 12u, false, false),
    STM32H7_PIN_SPEC(2u,  8u, STM32H7_PIN_MODE_AF_PP, 1u, 3u, 12u, false, false),
    STM32H7_PIN_SPEC(2u,  9u, STM32H7_PIN_MODE_AF_PP, 1u, 3u, 12u, false, false),
    STM32H7_PIN_SPEC(2u, 10u, STM32H7_PIN_MODE_AF_PP, 1u, 3u, 12u, false, false),
    STM32H7_PIN_SPEC(2u, 11u, STM32H7_PIN_MODE_AF_PP, 1u, 3u, 12u, false, false),
    (stm32h7_pin_spec)(STM32H7_PIN_SPEC(3u, 7u, STM32H7_PIN_MODE_INPUT,
                                        1u, 0u, 0u, false, false) |
                       STM32H7_PIN_SPEC_EXTI),
    STM32H7_PIN_SPEC(3u,  8u, STM32H7_PIN_MODE_INPUT, 1u, 0u,  0u, false, false)
  };
  struct stm32h7_rcc_config rcc_cfg;
  struct stm32h7_gpio_config pin_cfg;
  struct stm32h7_irq_config irq_cfg;
  os_resource res_list[3];
  struct stm32h7_sdmmc_driver_config hw_cfg;
  os_block_family_config_t fam_cfg;
  os_device_desc dev;
  stm32h7_sdmmc_port *port;
  os_sdmmc_bus_config bcfg;
  os_sdmmc_cmd cmd;
  os_result rc;

  w2_reset_common();
  w2_sd_sim_reset();
  g_w2_on_rcc_reset = w2_sd_on_rcc_reset;
  memset(&g_mock_sdmmc1, 0, sizeof(g_mock_sdmmc1));
  memset(&sd_priv, 0, sizeof(sd_priv));
  memset(&hw_cfg, 0, sizeof(hw_cfg));
  memset(&fam_cfg, 0, sizeof(fam_cfg));
  memset(&dev, 0, sizeof(dev));

  rcc_cfg.bus_group      = STM32H7_LL_BUS_AHB3_GRP1;
  rcc_cfg.ll_bus_periph  = W2_SDMMC1_RCC_PERIPH;
  rcc_cfg.hal_periph_clk = RCC_PERIPHCLK_SDMMC;

  pin_cfg.pins      = k_sd_pins;
  pin_cfg.pin_count = 8u;

  irq_cfg.irqn     = SDMMC1_IRQn;
  irq_cfg.priority = 10u;

  res_list[0].kind        = OS_RESOURCE_CLOCK;
  res_list[0].provider    = NULL;
  res_list[0].config      = (const uint8_t *)&rcc_cfg;
  res_list[0].config_size = (uint32_t)sizeof(rcc_cfg);

  res_list[1].kind        = OS_RESOURCE_PIN;
  res_list[1].provider    = NULL;
  res_list[1].config      = (const uint8_t *)&pin_cfg;
  res_list[1].config_size = (uint32_t)sizeof(pin_cfg);

  res_list[2].kind        = OS_RESOURCE_IRQ;
  res_list[2].provider    = NULL;
  res_list[2].config      = (const uint8_t *)&irq_cfg;
  res_list[2].config_size = (uint32_t)sizeof(irq_cfg);

  hw_cfg.instance        = SDMMC1;
  hw_cfg.instance_number = 1u;
  hw_cfg.idma_master_id  = STM32H7_SDMMC1_IDMA_MASTER_ID;
  hw_cfg.bus_width       = (uint8_t)OS_SDMMC_BUS_WIDTH_4B;
  hw_cfg.media_policy    = (uint8_t)OS_SDMMC_MEDIA_SD_ONLY;
  hw_cfg.irq_priority    = 10u;
  hw_cfg.removable       = true;
  hw_cfg.cd_active_low   = true;
  hw_cfg.wp_active_low   = false;
  hw_cfg.cd_pin          = k_sd_cd_pin;
  hw_cfg.wp_pin          = k_sd_wp_pin;

  fam_cfg.max_hz           = UINT32_C(50000000);
  fam_cfg.dma.tx_mode      = OS_TRANSPORT_DMA;
  fam_cfg.dma.rx_mode      = OS_TRANSPORT_DMA;
  fam_cfg.dma.tx_master_id = STM32H7_SDMMC1_IDMA_MASTER_ID;
  fam_cfg.dma.rx_master_id = STM32H7_SDMMC1_IDMA_MASTER_ID;

  dev.name           = "sdmmc1";
  dev.family         = OS_FAMILY_BLOCK;
  dev.driver         = &w2_sdmmc_driver;
  dev.resources      = res_list;
  dev.resource_count = 3u;
  dev.hw_config      = (uint8_t *)&hw_cfg;
  dev.family_config  = (uint8_t *)&fam_cfg;
  dev.drv_priv       = (uintptr_t)&sd_priv;

  /* F-4 / F-9: validate_hw_config() & probe() negative checks */
  {
    struct stm32h7_sdmmc_driver_config bad_cfg = hw_cfg;

    bad_cfg.instance_number = 3u;
    W2_ASSERT(stm32h7_sdmmc_probe(&dev, &bad_cfg).code == OS_CONFIG_CONFLICT);

    bad_cfg = hw_cfg;
    bad_cfg.bus_width = (uint8_t)OS_SDMMC_BUS_WIDTH_8B; /* SD_ONLY forbids 8B */
    W2_ASSERT(stm32h7_sdmmc_probe(&dev, &bad_cfg).code == OS_CONFIG_CONFLICT);

    rcc_cfg.bus_group = 0u; /* Missing RCC bus_group rejected */
    W2_ASSERT(stm32h7_sdmmc_probe(&dev, &hw_cfg).code == OS_CONFIG_CONFLICT);
    rcc_cfg.bus_group = (stm32h7_ll_bus_group)0x103u; /* Out-of-range uint8 truncation rejected (F-4) */
    W2_ASSERT(stm32h7_sdmmc_probe(&dev, &hw_cfg).code == OS_CONFIG_CONFLICT);
    rcc_cfg.bus_group = STM32H7_LL_BUS_AHB2_GRP1; /* Wrong bus_group on SDMMC1 rejected (F2) */
    W2_ASSERT(stm32h7_sdmmc_probe(&dev, &hw_cfg).code == OS_CONFIG_CONFLICT);
    rcc_cfg.bus_group = STM32H7_LL_BUS_AHB3_GRP1;

    /* F2: Forged RCC ll_bus_periph on SDMMC1 (e.g. 0xFFFFFFFF or SDMMC2 bit) rejected */
    rcc_cfg.ll_bus_periph = UINT32_C(0xFFFFFFFF);
    W2_ASSERT(stm32h7_sdmmc_probe(&dev, &hw_cfg).code == OS_CONFIG_CONFLICT);
    rcc_cfg.ll_bus_periph = LL_AHB2_GRP1_PERIPH_SDMMC2;
    W2_ASSERT(stm32h7_sdmmc_probe(&dev, &hw_cfg).code == OS_CONFIG_CONFLICT);
    rcc_cfg.ll_bus_periph = LL_AHB3_GRP1_PERIPH_SDMMC1;

    irq_cfg.irqn = SDMMC2_IRQn; /* Mismatched IRQn rejected */
    W2_ASSERT(stm32h7_sdmmc_probe(&dev, &hw_cfg).code == OS_CONFIG_CONFLICT);
    irq_cfg.irqn = SDMMC1_IRQn;

    fam_cfg.dma.rx_master_id = STM32H7_SDMMC2_IDMA_MASTER_ID;
    W2_ASSERT(stm32h7_sdmmc_probe(&dev, &hw_cfg).code == OS_CONFIG_CONFLICT);
    fam_cfg.dma.rx_master_id = STM32H7_SDMMC1_IDMA_MASTER_ID;

    /* F-A3: Out-of-range transport mode rejected BEFORE touching hardware */
    fam_cfg.dma.tx_mode = 99u;
    fam_cfg.dma.rx_mode = 99u;
    W2_ASSERT(stm32h7_sdmmc_probe(&dev, &hw_cfg).code == OS_CONFIG_CONFLICT);
    fam_cfg.dma.tx_mode = OS_TRANSPORT_DMA;
    fam_cfg.dma.rx_mode = OS_TRANSPORT_DMA;

    /* Overlay CD/WP pin membership & EXTI bit-22 cross-checks */
    pin_cfg.pin_count = 6u; /* CD & WP absent from pin_cfg->pins[] -> rejected */
    W2_ASSERT(stm32h7_sdmmc_probe(&dev, &hw_cfg).code == OS_CONFIG_CONFLICT);
    pin_cfg.pin_count = 7u; /* WP absent from pin_cfg->pins[] -> rejected */
    W2_ASSERT(stm32h7_sdmmc_probe(&dev, &hw_cfg).code == OS_CONFIG_CONFLICT);
    pin_cfg.pin_count = 8u;

    /* Removable CD lacking EXTI bit (even if present in pins[]) -> rejected */
    {
      stm32h7_pin_spec no_exti_pins[8];
      memcpy(no_exti_pins, k_sd_pins, sizeof(no_exti_pins));
      no_exti_pins[6] = (stm32h7_pin_spec)(k_sd_cd_pin & ~STM32H7_PIN_SPEC_EXTI);
      pin_cfg.pins = no_exti_pins;
      bad_cfg = hw_cfg;
      bad_cfg.cd_pin = no_exti_pins[6];
      W2_ASSERT(stm32h7_sdmmc_probe(&dev, &bad_cfg).code == OS_CONFIG_CONFLICT);
      /* Exact flag mismatch between hw_cfg.cd_pin and pin_cfg->pins[] -> rejected */
      W2_ASSERT(stm32h7_sdmmc_probe(&dev, &hw_cfg).code == OS_CONFIG_CONFLICT);
      pin_cfg.pins = k_sd_pins;
    }
  }

  /* F-4 / F-8 / F-9 / F2: Real probe() clears bootloader-residual MASKR bits
   * (e.g. CMDRENDIE | DBCKENDIE) to 0 -> idle deinit_hw() SMP sync + cleanup.
   */
  g_mock_sdmmc1.MASK   = (UINT32_C(1) << 6) | (UINT32_C(1) << 10);
  g_sd_sim.cd_pin_high = false; /* Active-low CD -> card initially present */
  g_sd_sim.wp_pin_high = false;
  W2_ASSERT(stm32h7_sdmmc_probe(&dev, &hw_cfg).code == OS_OK);
  W2_ASSERT(g_mock_sdmmc1.MASK == 0u);
  port = (stm32h7_sdmmc_port *)(uintptr_t)&sd_priv;
  W2_ASSERT(port->dev == &dev);
  W2_ASSERT(port->rcc_bus_group == (uint8_t)STM32H7_LL_BUS_AHB3_GRP1);
  W2_ASSERT(port->rcc_bus_periph == W2_SDMMC1_RCC_PERIPH);
  W2_ASSERT(port->cd_state == SDMMC_CD_READY);
  W2_ASSERT(port->cd_last_present);
  W2_ASSERT(g_sd_sim.exti_attach_calls == 1u);

  /* Idle-slot deinit_hw() MUST still invoke os_device_irq_synchronize_all() */
  g_w2_irq_sync_calls = 0u;
  g_w2_irq_dis_calls  = 0u;
  g_w2_irq_det_calls  = 0u;
  stm32h7_sdmmc_deinit_hw(&port->hc);
  W2_ASSERT(g_w2_irq_sync_calls >= 1u);
  W2_ASSERT(g_w2_irq_dis_calls >= 1u);
  W2_ASSERT(g_w2_irq_det_calls == 1u);
  W2_ASSERT(g_sd_sim.exti_detach_calls == 1u);
  W2_ASSERT(g_sd_sim.work_cancel_calls == 1u);
  W2_ASSERT(port->dev == NULL);

  /* Re-probe real device (initializes live busy_sem — zero -EINVAL on drain) */
  w2_sd_sim_reset();
  g_sd_sim.cd_pin_high = false; /* card present */
  g_sd_sim.wp_pin_high = true;  /* write protected */
  W2_ASSERT(stm32h7_sdmmc_probe(&dev, &hw_cfg).code == OS_OK);
  W2_ASSERT(stm32h7_sdmmc_acquire_bus_hw(&port->hc).code == OS_OK);

  /* F-2: CD EXTI debounce & race-free cd_last_present isolation from port->flags */
  {
    bool present = false;
    bool wp = false;
    uint8_t flags_before = port->flags;

    W2_ASSERT(stm32h7_sdmmc_get_slot_signals(&port->hc, &present, &wp).code == OS_OK);
    W2_ASSERT(present && wp);

    W2_ASSERT(g_sd_sim.attached_exti != NULL);
    g_sd_sim.work_queue_calls = 0u;
    g_sd_sim.cd_notify_calls  = 0u;
    g_sd_sim.attached_exti->on_exti(g_sd_sim.attached_exti, 7u);
    W2_ASSERT(g_sd_sim.work_queue_calls == 1u);
    W2_ASSERT(port->cd_debounce_work.queued);

    /* Simulate card removal (active-low -> high = absent) and run LPWORK */
    g_sd_sim.cd_pin_high = true;
    port->cd_debounce_work.worker(port->cd_debounce_work.arg);
    W2_ASSERT(!port->cd_last_present);
    W2_ASSERT(g_sd_sim.cd_notify_calls == 1u);
    W2_ASSERT(!g_sd_sim.cd_notify_last_inserted);
    W2_ASSERT(port->flags == flags_before); /* port->flags NEVER mutated by LPWORK */

    /* Re-running debounce worker without state change emits zero duplicate */
    port->cd_debounce_work.worker(port->cd_debounce_work.arg);
    W2_ASSERT(g_sd_sim.cd_notify_calls == 1u);
  }

  /* F-9: power_up_clocks() & set_bus() happy paths + clkdiv overflow guard */
  {
    uint32_t actual_hz = 0u;

    g_w2_clk_rate_hz = UINT64_C(200000000);
    W2_ASSERT(stm32h7_sdmmc_power_up_clocks(&port->hc).code == OS_OK);
    W2_ASSERT(g_mock_sdmmc1.POWER == 3u);
    W2_ASSERT(port->bus_powered);
    W2_ASSERT(port->bus_hz <= STM32H7_SDMMC_IDENT_MAX_HZ);
    W2_ASSERT(port->saved_clkcr == g_mock_sdmmc1.CLKCR);

    /* 400 kHz ident */
    memset(&bcfg, 0, sizeof(bcfg));
    bcfg.width     = OS_SDMMC_BUS_WIDTH_1B;
    bcfg.timing    = OS_SDMMC_TIMING_IDENT;
    bcfg.target_hz = 400000u;
    W2_ASSERT(stm32h7_sdmmc_set_bus(&port->hc, &bcfg, &actual_hz).code == OS_OK);
    W2_ASSERT(actual_hz == 400000u);
    W2_ASSERT((g_mock_sdmmc1.CLKCR & SDMMC_CLKCR_BUSSPEED) == 0u);

    /* 240 MHz -> 24 MHz (4B): rejected under H723 200 MHz ceiling, accepted on H743 240 MHz */
    g_w2_clk_rate_hz      = UINT64_C(240000000);
    g_w2_max_sdmmc_ker_hz = UINT32_C(200000000);
    bcfg.width     = OS_SDMMC_BUS_WIDTH_4B;
    bcfg.timing    = OS_SDMMC_TIMING_DS;
    bcfg.target_hz = 25000000u;
    W2_ASSERT(stm32h7_sdmmc_set_bus(&port->hc, &bcfg, &actual_hz).code == OS_CONFIG_CONFLICT);
    g_w2_max_sdmmc_ker_hz = UINT32_C(240000000);
    W2_ASSERT(stm32h7_sdmmc_set_bus(&port->hc, &bcfg, &actual_hz).code == OS_OK);
    W2_ASSERT(actual_hz == 24000000u);
    W2_ASSERT((g_mock_sdmmc1.CLKCR & UINT32_C(0x3FF)) == 5u);
    W2_ASSERT((g_mock_sdmmc1.CLKCR & SDMMC_CLKCR_BUSSPEED) == 0u);

    /* 200 MHz -> 50 MHz (HS) */
    g_w2_clk_rate_hz = UINT64_C(200000000);
    bcfg.timing    = OS_SDMMC_TIMING_HS;
    bcfg.target_hz = 50000000u;
    W2_ASSERT(stm32h7_sdmmc_set_bus(&port->hc, &bcfg, &actual_hz).code == OS_OK);
    W2_ASSERT(actual_hz == 50000000u);
    W2_ASSERT((g_mock_sdmmc1.CLKCR & UINT32_C(0x3FF)) == 2u);
    W2_ASSERT((g_mock_sdmmc1.CLKCR & SDMMC_CLKCR_BUSSPEED) == 0u);

    /* > 50 MHz sets CLKCR.BUSSPEED */
    bcfg.target_hz = 100000000u;
    W2_ASSERT(stm32h7_sdmmc_set_bus(&port->hc, &bcfg, &actual_hz).code == OS_OK);
    W2_ASSERT(actual_hz == 100000000u);
    W2_ASSERT((g_mock_sdmmc1.CLKCR & SDMMC_CLKCR_BUSSPEED) != 0u);
    W2_ASSERT(port->saved_clkcr == g_mock_sdmmc1.CLKCR);

    /* B-2: Step back down from > 50 MHz to <= 50 MHz clears CLKCR.BUSSPEED */
    bcfg.target_hz = 25000000u;
    W2_ASSERT(stm32h7_sdmmc_set_bus(&port->hc, &bcfg, &actual_hz).code == OS_OK);
    W2_ASSERT(actual_hz == 25000000u);
    W2_ASSERT((g_mock_sdmmc1.CLKCR & SDMMC_CLKCR_BUSSPEED) == 0u);
    W2_ASSERT(port->saved_clkcr == g_mock_sdmmc1.CLKCR);

    /* P2-SDMMC-2: set_bus() fails clkdiv BEFORE toggling CMD pin open-drain */
    bcfg.target_hz      = 1000u;
    bcfg.open_drain_cmd = true;
    g_w2_gpio_od_calls  = 0u;
    rc = stm32h7_sdmmc_set_bus(&port->hc, &bcfg, NULL);
    W2_ASSERT(rc.code == OS_CONFIG_CONFLICT);
    W2_ASSERT(g_w2_gpio_od_calls == 0u);

    /* F-2 (c): set_bus() while DPSMACT==1 returns OS_BUSY before mutating CMD/CLKCR */
    bcfg.target_hz      = 25000000u;
    bcfg.open_drain_cmd = true;
    g_w2_gpio_od_calls  = 0u;
    g_mock_sdmmc1.STA   = SDMMC_FLAG_DPSMACT;
    rc = stm32h7_sdmmc_set_bus(&port->hc, &bcfg, NULL);
    W2_ASSERT(rc.code == OS_BUSY);
    W2_ASSERT(g_w2_gpio_od_calls == 0u);
    W2_ASSERT(g_sd_sim.clkcr_active_violations == 0u);
    g_mock_sdmmc1.STA   = 0u;
  }

  /* F-9: exec_cmd() across NONE, R1, R1B (preserves BUSYD0END), R2, R3, CMD12 */
  {
    /* CMD0 (RESP_NONE) */
    memset(&cmd, 0, sizeof(cmd));
    cmd.cmd_index = 0u;
    cmd.resp_kind = OS_SDMMC_RESP_NONE;
    W2_ASSERT(stm32h7_sdmmc_exec_cmd(&port->hc, &cmd,
                                     OS_DEADLINE_MS(50u), NULL).code == OS_OK);

    /* CMD13 (R1) */
    memset(&cmd, 0, sizeof(cmd));
    cmd.cmd_index       = 13u;
    cmd.arg             = UINT32_C(0x12340000);
    cmd.resp_kind       = OS_SDMMC_RESP_R1;
    g_sd_sim.next_resp[0] = UINT32_C(0x00000900);
    W2_ASSERT(stm32h7_sdmmc_exec_cmd(&port->hc, &cmd,
                                     OS_DEADLINE_MS(50u), NULL).code == OS_OK);
    W2_ASSERT(cmd.resp[0] == UINT32_C(0x00000900));

    /* CMD7 (R1B): BUSYD0END asserted during response MUST NOT be cleared */
    memset(&cmd, 0, sizeof(cmd));
    cmd.cmd_index = 7u;
    cmd.resp_kind = OS_SDMMC_RESP_R1B;
    g_mock_sdmmc1.STA = 0u;
    g_sd_sim.set_busyd0end_on_cmd = true;
    W2_ASSERT(stm32h7_sdmmc_exec_cmd(&port->hc, &cmd,
                                     OS_DEADLINE_MS(50u), NULL).code == OS_OK);
    W2_ASSERT((g_mock_sdmmc1.STA & SDMMC_FLAG_BUSYD0END) != 0u);
    g_sd_sim.set_busyd0end_on_cmd = false;
    g_mock_sdmmc1.STA = 0u;

    /* CMD2 (R2 128-bit response) */
    memset(&cmd, 0, sizeof(cmd));
    cmd.cmd_index         = 2u;
    cmd.resp_kind         = OS_SDMMC_RESP_R2;
    g_sd_sim.next_resp[0] = UINT32_C(0x11111111);
    g_sd_sim.next_resp[1] = UINT32_C(0x22222222);
    g_sd_sim.next_resp[2] = UINT32_C(0x33333333);
    g_sd_sim.next_resp[3] = UINT32_C(0x44444444);
    W2_ASSERT(stm32h7_sdmmc_exec_cmd(&port->hc, &cmd,
                                     OS_DEADLINE_MS(50u), NULL).code == OS_OK);
    W2_ASSERT(cmd.resp[0] == UINT32_C(0x11111111) &&
              cmd.resp[3] == UINT32_C(0x44444444));

    /* ACMD41 (R3): ignores CCRCFAIL and RESPCMD=0x3F */
    memset(&cmd, 0, sizeof(cmd));
    cmd.cmd_index         = 41u;
    cmd.resp_kind         = OS_SDMMC_RESP_R3;
    g_sd_sim.cmd_crcfail  = true;
    g_sd_sim.next_respcmd = 0x3Fu;
    g_sd_sim.next_resp[0] = UINT32_C(0xC0FF8000);
    W2_ASSERT(stm32h7_sdmmc_exec_cmd(&port->hc, &cmd,
                                     OS_DEADLINE_MS(50u), NULL).code == OS_OK);
    W2_ASSERT(cmd.resp[0] == UINT32_C(0xC0FF8000));
    g_sd_sim.cmd_crcfail  = false;
    g_sd_sim.next_respcmd = 0xFFu;

    /* CMD12 with ABORT_XFER sets CMDSTOP during send and clears it after */
    memset(&cmd, 0, sizeof(cmd));
    cmd.cmd_index = 12u;
    cmd.resp_kind = OS_SDMMC_RESP_R1B;
    cmd.flags     = OS_SDMMC_CMD_FLAG_ABORT_XFER;
    g_sd_sim.next_resp[0] = UINT32_C(0x00000B00);
    g_sd_sim.cmd12_stop_cmds = 0u;
    W2_ASSERT(stm32h7_sdmmc_exec_cmd(&port->hc, &cmd,
                                     OS_DEADLINE_MS(50u), NULL).code == OS_OK);
    W2_ASSERT(g_sd_sim.cmd12_stop_cmds == 1u);
    W2_ASSERT((g_sd_sim.last_cmd_reg & SDMMC_CMD_CMDSTOP) != 0u);
    W2_ASSERT((g_mock_sdmmc1.CMD & SDMMC_CMD_CMDSTOP) == 0u);

    /* CTIMEOUT -> OS_TIMEOUT */
    g_sd_sim.cmd_timeout = true;
    cmd.flags = 0u;
    W2_ASSERT(stm32h7_sdmmc_exec_cmd(&port->hc, &cmd,
                                     OS_DEADLINE_MS(50u), NULL).code == OS_TIMEOUT);
    g_sd_sim.cmd_timeout = false;
    g_sd_sim.next_resp[0] = 0u;
  }

  /* F-3 / F-9: xfer_poll() clean RX & TX (ZERO invalid FIFORST) + active error FIFORST */
  {
    uint32_t i;

    /* Clean 64B poll RX (F2/F-3: masks ALL stale bits incl. CMDRENDIE on IRQ/DMA slot) */
    g_sd_sim.rx_fifo_pos            = 0u;
    g_sd_sim.rx_fifo_len            = 16u;
    g_sd_sim.start_dpsm_on_cmdtrans = true;
    g_sd_sim.auto_complete_poll_rx  = true;
    g_sd_sim.auto_complete_poll_tx  = false;
    g_sd_sim.poll_end_err_flags     = 0u;
    g_mock_sdmmc1.MASK              = STM32H7_SDMMC_DATA_XFER_IT |
                                      SDMMC_FLAG_CMDREND | SDMMC_FLAG_DBCKEND;
    for (i = 0u; i < 16u; i++)
      {
        g_sd_sim.rx_fifo_words[i] = UINT32_C(0xA5000000) | i;
      }
    memset(s_rx_buf, 0, 64u);
    memset(&cmd, 0, sizeof(cmd));
    cmd.cmd_index = 13u;
    cmd.resp_kind = OS_SDMMC_RESP_R1;
    W2_ASSERT(stm32h7_sdmmc_xfer_poll(&port->hc, &cmd, NULL, s_rx_buf, 64u, 6u,
                                      100u, OS_DEADLINE_MS(100u), NULL).code == OS_OK);
    W2_ASSERT(g_mock_sdmmc1.MASK == 0u);
    for (i = 0u; i < 16u; i++)
      {
        uint32_t w = 0u;
        memcpy(&w, &s_rx_buf[i * 4u], 4u);
        W2_ASSERT(w == (UINT32_C(0xA5000000) | i));
      }
    W2_ASSERT(g_sd_sim.invalid_fiforst_writes == 0u);
    W2_ASSERT(g_sd_sim.ignored_active_writes == 0u);
    W2_ASSERT(g_mock_sdmmc1.CMD == 0u && g_mock_sdmmc1.DLEN == 0u &&
              g_mock_sdmmc1.DCTRL == 0u);

    /* B-2: Sub-32B 8-byte poll RX (matching real ACMD51 SCR read via tail path) */
    g_sd_sim.rx_fifo_pos            = 0u;
    g_sd_sim.rx_fifo_len            = 2u;
    g_sd_sim.rx_fifo_words[0]       = UINT32_C(0x02358000);
    g_sd_sim.rx_fifo_words[1]       = UINT32_C(0x11223344);
    memset(s_rx_buf, 0, 8u);
    cmd.cmd_index = 51u;
    W2_ASSERT(stm32h7_sdmmc_xfer_poll(&port->hc, &cmd, NULL, s_rx_buf, 8u, 3u,
                                      100u, OS_DEADLINE_MS(100u), NULL).code == OS_OK);
    {
      uint32_t w0 = 0u;
      uint32_t w1 = 0u;
      memcpy(&w0, &s_rx_buf[0], 4u);
      memcpy(&w1, &s_rx_buf[4], 4u);
      W2_ASSERT(w0 == UINT32_C(0x02358000) && w1 == UINT32_C(0x11223344));
    }
    W2_ASSERT(g_sd_sim.invalid_fiforst_writes == 0u);
    W2_ASSERT(g_sd_sim.ignored_active_writes == 0u);

    /* Clean 64B poll TX */
    g_sd_sim.rx_fifo_len           = 0u;
    g_sd_sim.tx_fifo_len           = 0u;
    g_sd_sim.auto_complete_poll_rx = false;
    g_sd_sim.auto_complete_poll_tx = true;
    for (i = 0u; i < 16u; i++)
      {
        uint32_t w = UINT32_C(0x5A000000) | i;
        memcpy(&s_tx_buf[i * 4u], &w, 4u);
      }
    cmd.cmd_index = 24u;
    W2_ASSERT(stm32h7_sdmmc_xfer_poll(&port->hc, &cmd, s_tx_buf, NULL, 64u, 6u,
                                      100u, OS_DEADLINE_MS(100u), NULL).code == OS_OK);
    W2_ASSERT(g_sd_sim.tx_fifo_len == 16u);
    W2_ASSERT(g_sd_sim.tx_fifo_words[15] == UINT32_C(0x5A00000F));
    W2_ASSERT(g_sd_sim.invalid_fiforst_writes == 0u);

    /* Poll RX error with active DPSMACT -> abort_halt sets valid FIFORST
     * (IDMAEN==0 && DPSMACT==1) and issues CMD12 (CMDSTOP=1)!
     */
    g_sd_sim.auto_complete_poll_tx = false;
    g_sd_sim.poll_end_err_flags    = SDMMC_FLAG_DCRCFAIL;
    g_sd_sim.valid_fiforst_writes  = 0u;
    g_sd_sim.cmd12_stop_cmds       = 0u;
    rc = stm32h7_sdmmc_xfer_poll(&port->hc, &cmd, NULL, s_rx_buf, 64u, 6u,
                                 100u, OS_DEADLINE_MS(100u), NULL);
    W2_ASSERT(rc.code == OS_IO_ERROR);
    W2_ASSERT(g_sd_sim.valid_fiforst_writes == 1u);
    W2_ASSERT(g_sd_sim.invalid_fiforst_writes == 0u);
    W2_ASSERT(g_sd_sim.cmd12_stop_cmds == 1u);
    W2_ASSERT(g_sd_sim.ignored_active_writes == 0u);
    W2_ASSERT(!port->hw_fault);

    g_sd_sim.start_dpsm_on_cmdtrans = false;
    g_sd_sim.poll_end_err_flags     = 0u;
  }

  /* F-5 / F-7 / F-9: xfer_irq() non-32B RX rejection + happy 512B RX & TX */
  {
    uint32_t i;

    memset(&cmd, 0, sizeof(cmd));
    cmd.cmd_index = 17u;
    cmd.resp_kind = OS_SDMMC_RESP_R1;

    /* F-5: IRQ RX rejects non-32B-multiple byte_len (prevents RXFIFOHF stall) */
    rc = stm32h7_sdmmc_xfer_irq(&port->hc, &cmd, NULL, s_rx_buf, 16u, 4u,
                                100u, OS_DEADLINE_MS(100u));
    W2_ASSERT(rc.code == OS_INVALID_ARGUMENT);

    /* Happy 512B IRQ RX */
    g_sd_sim.rx_fifo_pos            = 0u;
    g_sd_sim.rx_fifo_len            = 128u;
    g_sd_sim.start_dpsm_on_cmdtrans = true;
    g_sd_sim.auto_complete_poll_rx  = true;
    g_sd_sim.auto_complete_poll_tx  = false;
    for (i = 0u; i < 128u; i++)
      {
        g_sd_sim.rx_fifo_words[i] = UINT32_C(0xC0DE0000) | i;
      }
    memset(s_rx_buf, 0, sizeof(s_rx_buf));
    g_w2_sdmmc_done_calls = 0u;
    W2_ASSERT(stm32h7_sdmmc_xfer_irq(&port->hc, &cmd, NULL, s_rx_buf, 512u, 9u,
                                     100u, OS_DEADLINE_MS(100u)).code == OS_OK);
    W2_ASSERT((g_mock_sdmmc1.MASK & SDMMC_STA_IDMATE) == 0u);
    W2_ASSERT((g_mock_sdmmc1.MASK & SDMMC_IT_RXFIFOHF) != 0u);
    stm32h7_sdmmc_irq_handler(&port->irq_listener);
    W2_ASSERT(g_w2_sdmmc_done_calls == 1u);
    W2_ASSERT(g_w2_sdmmc_last_done.code == OS_OK);
    W2_ASSERT(port->xfer_mode == SDMMC_XFER_IDLE);
    for (i = 0u; i < 128u; i++)
      {
        uint32_t w = 0u;
        memcpy(&w, &s_rx_buf[i * 4u], 4u);
        W2_ASSERT(w == (UINT32_C(0xC0DE0000) | i));
      }

    /* Happy 512B IRQ TX */
    g_sd_sim.rx_fifo_len           = 0u;
    g_sd_sim.tx_fifo_len           = 0u;
    g_sd_sim.auto_complete_poll_rx = false;
    g_sd_sim.auto_complete_poll_tx = true;
    for (i = 0u; i < 128u; i++)
      {
        uint32_t w = UINT32_C(0xBEEF0000) | i;
        memcpy(&s_tx_buf[i * 4u], &w, 4u);
      }
    cmd.cmd_index = 24u;
    g_w2_sdmmc_done_calls = 0u;
    W2_ASSERT(stm32h7_sdmmc_xfer_irq(&port->hc, &cmd, s_tx_buf, NULL, 512u, 9u,
                                     100u, OS_DEADLINE_MS(100u)).code == OS_OK);
    W2_ASSERT((g_mock_sdmmc1.MASK & SDMMC_IT_TXFIFOHE) != 0u);
    stm32h7_sdmmc_irq_handler(&port->irq_listener);
    W2_ASSERT(g_w2_sdmmc_done_calls == 1u);
    W2_ASSERT(g_w2_sdmmc_last_done.code == OS_OK);
    W2_ASSERT(g_sd_sim.tx_fifo_len == 128u);
    W2_ASSERT(g_sd_sim.tx_fifo_words[127] == UINT32_C(0xBEEF007F));

    g_sd_sim.start_dpsm_on_cmdtrans = false;
    g_sd_sim.auto_complete_poll_tx  = false;
  }

  /* P1-SDMMC-1 (a): Full xfer_dma() RX start + clean DATAEND on STM32H7 v2
   * (RM0468 §55.6.3 / §55.9.10: RXFIFOE == 0, DPSMACT == 0, reserved MASK[27] == 0)
   */
  memset(&cmd, 0, sizeof(cmd));
  cmd.cmd_index = 17u;
  cmd.resp_kind = OS_SDMMC_RESP_R1;
  W2_ASSERT(stm32h7_sdmmc_xfer_dma(&port->hc, &cmd, UINT32_C(0x24000000),
                                   true, 512u, 9u, 100u,
                                   OS_DEADLINE_MS(100u)).code == OS_OK);
  W2_ASSERT(g_mock_sdmmc1.IDMABASE0 == UINT32_C(0x24000000));
  W2_ASSERT(g_mock_sdmmc1.IDMACTRL == SDMMC_ENABLE_IDMA_SINGLE_BUFF);
  W2_ASSERT((g_mock_sdmmc1.MASK & SDMMC_STA_IDMATE) == 0u);
  W2_ASSERT(g_sd_sim.reserved_mask27_writes == 0u);
  g_mock_sdmmc1.STA     = SDMMC_FLAG_DATAEND; /* RXFIFOE == 0, DPSMACT == 0 */
  g_w2_sdmmc_done_calls = 0u;
  stm32h7_sdmmc_irq_handler(&port->irq_listener);
  W2_ASSERT(g_w2_sdmmc_done_calls == 1u);
  W2_ASSERT(g_w2_sdmmc_last_done.code == OS_OK);
  W2_ASSERT(port->xfer_mode == SDMMC_XFER_IDLE);
  W2_ASSERT(!port->hw_fault);
  W2_ASSERT(g_mock_sdmmc1.CMD == 0u && g_mock_sdmmc1.DLEN == 0u &&
            g_mock_sdmmc1.DCTRL == 0u &&
            g_mock_sdmmc1.IDMACTRL == SDMMC_DISABLE_IDMA);
  W2_ASSERT((g_mock_sdmmc1.MASK & STM32H7_SDMMC_DATA_XFER_IT) == 0u);
  W2_ASSERT((g_mock_sdmmc1.STA & SDMMC_FLAG_DATAEND) == 0u);

  /* P1-SDMMC-1 (b): Full xfer_dma() TX start + clean DATAEND -> OS_OK */
  cmd.cmd_index = 24u;
  W2_ASSERT(stm32h7_sdmmc_xfer_dma(&port->hc, &cmd, UINT32_C(0x24000200),
                                   false, 512u, 9u, 100u,
                                   OS_DEADLINE_MS(100u)).code == OS_OK);
  g_mock_sdmmc1.STA     = SDMMC_FLAG_DATAEND;
  g_w2_sdmmc_done_calls = 0u;
  stm32h7_sdmmc_irq_handler(&port->irq_listener);
  W2_ASSERT(g_w2_sdmmc_done_calls == 1u);
  W2_ASSERT(g_w2_sdmmc_last_done.code == OS_OK);
  W2_ASSERT(port->xfer_mode == SDMMC_XFER_IDLE);
  W2_ASSERT(!port->hw_fault);
  W2_ASSERT(g_mock_sdmmc1.IDMACTRL == SDMMC_DISABLE_IDMA);

  /* P1-SDMMC-1 (c): Simultaneous DATAEND | <ERR> (incl. TXUNDERR) -> non-blocking
   * ISR fail-closed + thread-context abort_halt() cleanup.
   */
  {
    static const struct
    {
      uint32_t err_flag;
      uint16_t exp_code;
    } k_err_cases[] =
    {
      { SDMMC_FLAG_IDMATE,   OS_IO_ERROR },
      { SDMMC_FLAG_RXOVERR,  OS_IO_ERROR },
      { SDMMC_FLAG_TXUNDERR, OS_IO_ERROR },
      { SDMMC_FLAG_DCRCFAIL, OS_IO_ERROR },
      { SDMMC_FLAG_DTIMEOUT, OS_TIMEOUT  }
    };
    size_t i;

    for (i = 0u; i < sizeof(k_err_cases) / sizeof(k_err_cases[0]); i++)
      {
        uint32_t sta_in = SDMMC_FLAG_DATAEND | k_err_cases[i].err_flag;
        port->hw_fault         = false;
        port->xfer_mode        = SDMMC_XFER_DMA_RX;
        port->xfer_len         = 512u;
        g_mock_sdmmc1.IDMACTRL = SDMMC_ENABLE_IDMA_SINGLE_BUFF;
        g_mock_sdmmc1.MASK     = STM32H7_SDMMC_DATA_XFER_IT;
        g_mock_sdmmc1.STA      = sta_in;
        g_w2_sdmmc_done_calls  = 0u;
        stm32h7_sdmmc_irq_handler(&port->irq_listener);
        W2_ASSERT(g_w2_sdmmc_done_calls == 1u);
        W2_ASSERT(g_w2_sdmmc_last_done.code == k_err_cases[i].exp_code);
        W2_ASSERT(g_w2_sdmmc_last_done.detail == sta_in);
        W2_ASSERT(port->xfer_mode == SDMMC_XFER_IDLE);
        W2_ASSERT((g_mock_sdmmc1.MASK & STM32H7_SDMMC_DATA_XFER_IT) == 0u);
        W2_ASSERT(!port->hw_fault);

        /* Thread-context abort_halt() synchronizes IRQs & disables IDMA */
        g_w2_irq_sync_calls = 0u;
        W2_ASSERT(stm32h7_sdmmc_abort_halt(&port->hc));
        W2_ASSERT(g_w2_irq_sync_calls == 1u);
        W2_ASSERT(g_mock_sdmmc1.IDMACTRL == SDMMC_DISABLE_IDMA);
        W2_ASSERT(!port->hw_fault);
      }
  }

  /* F-1 (a): Active-DPSM DMA error -> non-spinning ISR -> abort_halt() issues
   * CMD12 (CMDSTOP=1), does NOT write FIFORST (IDMAEN==1), clears DPSMACT,
   * then disables IDMA with ZERO RM0468 ignored writes!
   */
  g_sd_sim.stuck_dpsmact         = false;
  g_sd_sim.stuck_after_rcc_reset = false;
  g_sd_sim.cmd12_stop_cmds       = 0u;
  g_sd_sim.valid_fiforst_writes  = 0u;
  W2_ASSERT(g_sd_sim.ignored_active_writes == 0u);
  g_sd_trace_len                 = 0u;
  port->hw_fault         = false;
  port->xfer_mode        = SDMMC_XFER_DMA_RX;
  port->xfer_len         = 512u;
  g_mock_sdmmc1.POWER    = 3u;
  g_mock_sdmmc1.DLEN     = 512u;
  g_mock_sdmmc1.DCTRL    = UINT32_C(0x92);
  g_mock_sdmmc1.IDMACTRL = SDMMC_ENABLE_IDMA_SINGLE_BUFF;
  g_mock_sdmmc1.MASK     = STM32H7_SDMMC_DATA_XFER_IT;
  g_mock_sdmmc1.STA      = SDMMC_FLAG_IDMATE | SDMMC_FLAG_DPSMACT;
  g_w2_sdmmc_done_calls  = 0u;
  stm32h7_sdmmc_irq_handler(&port->irq_listener);
  W2_ASSERT(g_w2_sdmmc_done_calls == 1u);
  W2_ASSERT(g_w2_sdmmc_last_done.code == OS_IO_ERROR);
  W2_ASSERT(port->xfer_mode == SDMMC_XFER_IDLE);
  W2_ASSERT(g_sd_sim.ignored_active_writes == 0u);
  /* Now thread-context abort_halt() quiesces via CMD12/CMDSTOP */
  g_w2_irq_sync_calls = 0u;
  W2_ASSERT(stm32h7_sdmmc_abort_halt(&port->hc));
  W2_ASSERT(g_w2_irq_sync_calls == 1u);
  W2_ASSERT(g_sd_sim.cmd12_stop_cmds == 1u);
  W2_ASSERT(g_sd_sim.valid_fiforst_writes == 0u); /* IDMAEN was 1 -> no FIFORST */
  W2_ASSERT(g_sd_sim.invalid_fiforst_writes == 0u);
  W2_ASSERT(g_sd_sim.ignored_active_writes == 0u);
  W2_ASSERT(g_mock_sdmmc1.IDMACTRL == SDMMC_DISABLE_IDMA);
  W2_ASSERT(g_mock_sdmmc1.DLEN == 0u && g_mock_sdmmc1.DCTRL == 0u);
  W2_ASSERT(!port->hw_fault);
  W2_ASSERT(g_sd_trace_len >= 3u &&
            g_sd_trace[0] == SD_EVT_CMD12_STOP &&
            g_sd_trace[1] == SD_EVT_DCTRL_ZERO &&
            g_sd_trace[2] == SD_EVT_IDMA_OFF);

  /* F-1 (b): Stuck DPSMACT after CMD12 -> RCC peripheral reset fallback
   * restores saved CLKCR + POWER and returns true (session stays healthy)!
   */
  g_sd_sim.stuck_dpsmact         = true;
  g_sd_sim.stuck_after_rcc_reset = false;
  g_w2_rcc_reset_calls           = 0u;
  g_sd_sim.cmd12_stop_cmds       = 0u;
  W2_ASSERT(g_sd_sim.ignored_active_writes == 0u);
  port->bus_powered      = true;
  port->saved_clkcr      = UINT32_C(0x00024002);
  g_mock_sdmmc1.CLKCR    = port->saved_clkcr;
  g_mock_sdmmc1.POWER    = 3u;
  g_mock_sdmmc1.IDMACTRL = SDMMC_ENABLE_IDMA_SINGLE_BUFF;
  g_mock_sdmmc1.STA      = SDMMC_FLAG_DPSMACT;
  W2_ASSERT(stm32h7_sdmmc_abort_halt(&port->hc));
  W2_ASSERT(g_sd_sim.cmd12_stop_cmds == 1u);
  W2_ASSERT(g_w2_rcc_reset_calls == 1u);
  W2_ASSERT(g_w2_last_rcc_group == (uint8_t)STM32H7_LL_BUS_AHB3_GRP1);
  W2_ASSERT(g_w2_last_rcc_periph == W2_SDMMC1_RCC_PERIPH);
  W2_ASSERT(g_sd_sim.ignored_active_writes == 0u);
  W2_ASSERT(g_mock_sdmmc1.CLKCR == UINT32_C(0x00024002));
  W2_ASSERT(g_mock_sdmmc1.POWER == 3u);
  W2_ASSERT(g_mock_sdmmc1.IDMACTRL == SDMMC_DISABLE_IDMA);
  W2_ASSERT(!port->hw_fault);

  /* F-1 (c): Unrecoverable DPSMACT even after RCC reset -> abort_halt()
   * returns false (caller withholds DMA mapping release) & latches hw_fault!
   */
  g_sd_sim.stuck_dpsmact         = true;
  g_sd_sim.stuck_after_rcc_reset = true;
  g_w2_rcc_reset_calls           = 0u;
  W2_ASSERT(g_sd_sim.ignored_active_writes == 0u);
  g_mock_sdmmc1.POWER    = 3u;
  g_mock_sdmmc1.IDMACTRL = SDMMC_ENABLE_IDMA_SINGLE_BUFF;
  g_mock_sdmmc1.STA      = SDMMC_FLAG_DPSMACT;
  W2_ASSERT(!stm32h7_sdmmc_abort_halt(&port->hc));
  W2_ASSERT(g_w2_rcc_reset_calls == 1u);
  W2_ASSERT(port->hw_fault);
  W2_ASSERT(g_mock_sdmmc1.IDMACTRL == SDMMC_ENABLE_IDMA_SINGLE_BUFF);
  W2_ASSERT(g_sd_sim.ignored_active_writes == 0u);
  /* Faulted session rejects exec_cmd() immediately */
  W2_ASSERT(stm32h7_sdmmc_exec_cmd(&port->hc, &cmd,
                                   OS_DEADLINE_MS(10u), NULL).code == OS_IO_ERROR);
  g_sd_sim.stuck_dpsmact         = false;
  g_sd_sim.stuck_after_rcc_reset = false;
  g_mock_sdmmc1.STA              = 0u;
  g_mock_sdmmc1.IDMACTRL         = 0u;
  port->hw_fault                 = false;

  /* F-1 (d) / A-1 / B-1 / F1: Unexpected DATAEND while DPSMACT==1 OR CMDACT==1
   * in ISR fails closed non-blockingly with ZERO writes to CMD/DLEN/DCTRL/IDMACTRL!
   */
  port->xfer_mode        = SDMMC_XFER_DMA_RX;
  port->xfer_len         = 512u;
  g_mock_sdmmc1.DLEN     = 512u;
  g_mock_sdmmc1.DCTRL    = UINT32_C(0x92);
  g_mock_sdmmc1.IDMACTRL = SDMMC_ENABLE_IDMA_SINGLE_BUFF;
  g_mock_sdmmc1.STA      = SDMMC_FLAG_DATAEND | SDMMC_FLAG_DPSMACT;
  g_w2_sdmmc_done_calls  = 0u;
  stm32h7_sdmmc_irq_handler(&port->irq_listener);
  W2_ASSERT(g_w2_sdmmc_done_calls == 1u);
  W2_ASSERT(g_w2_sdmmc_last_done.code == OS_IO_ERROR);
  W2_ASSERT(port->xfer_mode == SDMMC_XFER_IDLE);
  W2_ASSERT(g_sd_sim.ignored_active_writes == 0u);

  port->xfer_mode        = SDMMC_XFER_DMA_RX;
  port->xfer_len         = 512u;
  g_mock_sdmmc1.STA      = SDMMC_FLAG_DATAEND | SDMMC_FLAG_CMDACT;
  g_w2_sdmmc_done_calls  = 0u;
  stm32h7_sdmmc_irq_handler(&port->irq_listener);
  W2_ASSERT(g_w2_sdmmc_done_calls == 1u);
  W2_ASSERT(g_w2_sdmmc_last_done.code == OS_IO_ERROR);
  W2_ASSERT(port->xfer_mode == SDMMC_XFER_IDLE);
  W2_ASSERT(g_sd_sim.cmd_active_violations == 0u);
  W2_ASSERT(g_sd_sim.ignored_active_writes == 0u);
  g_mock_sdmmc1.STA      = 0u;
  g_mock_sdmmc1.DLEN     = 0u;
  g_mock_sdmmc1.DCTRL    = 0u;
  g_mock_sdmmc1.IDMACTRL = 0u;

  /* A-1 (b) / B-1: Late IDMATE latching during DATAEND teardown (between
   * initial STA read and IDMACTRL=0) MUST be caught BEFORE ICR clears it.
   */
  port->hw_fault         = false;
  port->xfer_mode        = SDMMC_XFER_DMA_RX;
  port->xfer_len         = 512u;
  g_mock_sdmmc1.DLEN     = 512u;
  g_mock_sdmmc1.DCTRL    = UINT32_C(0x92);
  g_mock_sdmmc1.IDMACTRL = SDMMC_ENABLE_IDMA_SINGLE_BUFF;
  g_mock_sdmmc1.MASK     = STM32H7_SDMMC_DATA_XFER_IT;
  g_mock_sdmmc1.STA      = SDMMC_FLAG_DATAEND;
  g_sd_sim.inject_late_idmate_on_idma_off = true;
  g_w2_sdmmc_done_calls  = 0u;
  stm32h7_sdmmc_irq_handler(&port->irq_listener);
  W2_ASSERT(g_w2_sdmmc_done_calls == 1u);
  W2_ASSERT(g_w2_sdmmc_last_done.code == OS_IO_ERROR);
  W2_ASSERT((g_w2_sdmmc_last_done.detail & SDMMC_FLAG_IDMATE) != 0u);
  W2_ASSERT((g_mock_sdmmc1.STA & SDMMC_FLAG_IDMATE) == 0u);
  W2_ASSERT(g_mock_sdmmc1.IDMACTRL == SDMMC_DISABLE_IDMA);
  W2_ASSERT(g_sd_sim.ignored_active_writes == 0u);

  /* A-2 / B-2: CMDACT == 1 quiesce (transient clear + wedged RCC reset fallback)
   * and exec_cmd() pre-send CMDACT wait / timeout without violating CMD write guard.
   */
  g_w2_rcc_reset_calls               = 0u;
  g_sd_sim.cmd12_stop_cmds           = 0u;
  g_mock_sdmmc1.POWER                = 3u;
  g_mock_sdmmc1.STA                  = SDMMC_FLAG_CMDACT;
  g_sd_sim.cmdact_clear_after_reads  = 3u;
  W2_ASSERT(stm32h7_sdmmc_abort_halt(&port->hc));
  W2_ASSERT(g_w2_rcc_reset_calls == 0u);
  W2_ASSERT((g_mock_sdmmc1.STA & SDMMC_FLAG_CMDACT) == 0u);
  W2_ASSERT(!port->hw_fault);

  /* Wedged CMDACT==1 + DPSMACT==1 skips CMD12 (zero cmd_active_violations) and
   * falls through to RCC peripheral reset, restoring saved CLKCR + POWER.
   */
  g_w2_rcc_reset_calls               = 0u;
  g_sd_sim.cmd12_stop_cmds           = 0u;
  g_sd_sim.cmdact_clear_after_reads  = 0u;
  port->bus_powered                  = true;
  port->saved_clkcr                  = UINT32_C(0x00024004);
  g_mock_sdmmc1.CLKCR                = port->saved_clkcr;
  g_mock_sdmmc1.POWER                = 3u;
  g_mock_sdmmc1.STA                  = SDMMC_FLAG_CMDACT | SDMMC_FLAG_DPSMACT;
  W2_ASSERT(stm32h7_sdmmc_abort_halt(&port->hc));
  W2_ASSERT(g_sd_sim.cmd12_stop_cmds == 0u);
  W2_ASSERT(g_w2_rcc_reset_calls == 1u);
  W2_ASSERT(g_mock_sdmmc1.CLKCR == UINT32_C(0x00024004));
  W2_ASSERT(g_mock_sdmmc1.POWER == 3u);
  W2_ASSERT(!port->hw_fault);

  /* exec_cmd() waits for transient CMDACT==1 before SendCommand, and returns
   * OS_TIMEOUT cleanly if CMDACT remains wedged (zero CMD writes while active).
   */
  memset(&cmd, 0, sizeof(cmd));
  cmd.cmd_index                      = 13u;
  cmd.resp_kind                      = OS_SDMMC_RESP_R1;
  g_mock_sdmmc1.STA                  = SDMMC_FLAG_CMDACT;
  g_sd_sim.cmdact_clear_after_reads  = 2u;
  W2_ASSERT(stm32h7_sdmmc_exec_cmd(&port->hc, &cmd,
                                   OS_DEADLINE_MS(50u), NULL).code == OS_OK);
  g_mock_sdmmc1.STA                  = SDMMC_FLAG_CMDACT;
  g_sd_sim.cmdact_clear_after_reads  = 0u;
  W2_ASSERT(stm32h7_sdmmc_exec_cmd(&port->hc, &cmd,
                                   OS_DEADLINE_MS(2u), NULL).code == OS_TIMEOUT);
  g_mock_sdmmc1.STA                  = 0u;

  /* F1 / F3 (a): Mid-command timeout & cancel while CMDACT==1 stays latched
   * after SDMMC_SendCommand MUST NOT write SDMMC_CMDR (cmd_active_violations==0).
   */
  {
    volatile bool abort_now = false;
    g_sd_sim.cmd_leave_cmdact_stuck = true;
    g_sd_sim.abort_flag_on_cmd      = NULL;
    W2_ASSERT(stm32h7_sdmmc_exec_cmd(&port->hc, &cmd,
                                     OS_DEADLINE_MS(2u), &abort_now).code == OS_TIMEOUT);
    W2_ASSERT(g_mock_sdmmc1.CMD == g_sd_sim.last_cmd_reg);
    W2_ASSERT(g_sd_sim.cmd_active_violations == 0u);
    g_mock_sdmmc1.STA = 0u;
    g_mock_sdmmc1.CMD = 0u;

    /* Mid-command cancellation while CMDACT==1 stays latched */
    abort_now                  = false;
    g_sd_sim.abort_flag_on_cmd = &abort_now;
    W2_ASSERT(stm32h7_sdmmc_exec_cmd(&port->hc, &cmd,
                                     OS_DEADLINE_MS(50u), &abort_now).code == OS_CANCELLED);
    W2_ASSERT(g_mock_sdmmc1.CMD == g_sd_sim.last_cmd_reg);
    W2_ASSERT(g_sd_sim.cmd_active_violations == 0u);
    g_sd_sim.abort_flag_on_cmd      = NULL;
    g_sd_sim.cmd_leave_cmdact_stuck = false;
    g_mock_sdmmc1.STA               = 0u;
    g_mock_sdmmc1.CMD               = 0u;

    /* F-A1 / F-B1: Mid-CDC cancel (CMD.CPSMEN==1, STA.CMDACT==0) MUST NOT write
     * CMD=0 in exec_cmd; subsequent abort_halt() waits for CDC settle -> clean
     * exit with 0 cmd_active_violations and 0 RCC resets!
     */
    abort_now                  = false;
    g_w2_rcc_reset_calls       = 0u;
    g_sd_sim.abort_flag_on_cmd = &abort_now;
    g_sd_sim.cdc_idle_reads    = 4u;
    g_sd_sim.cdc_active_reads  = 2u;
    g_sd_sim.cdc_saw_active    = false;
    port->bus_powered          = true;
    g_mock_sdmmc1.POWER        = 3u;
    W2_ASSERT(stm32h7_sdmmc_exec_cmd(&port->hc, &cmd,
                                     OS_DEADLINE_MS(50u), &abort_now).code == OS_CANCELLED);
    W2_ASSERT((g_mock_sdmmc1.CMD & SDMMC_CMD_CPSMEN) != 0u);
    W2_ASSERT((g_mock_sdmmc1.STA & SDMMC_FLAG_CMDACT) == 0u);
    W2_ASSERT(g_sd_sim.cmd_active_violations == 0u);
    g_sd_sim.abort_flag_on_cmd = NULL;
    W2_ASSERT(stm32h7_sdmmc_abort_halt(&port->hc));
    W2_ASSERT(g_sd_sim.cdc_saw_active && !g_sd_sim.cdc_armed);
    W2_ASSERT(g_sd_sim.cmd_active_violations == 0u);
    W2_ASSERT(g_w2_rcc_reset_calls == 0u);
    W2_ASSERT(g_mock_sdmmc1.CMD == 0u);

    /* F-A1 / F-B1: Mid-CDC timeout with permanently stalled CMD.CPSMEN==1,
     * STA.CMDACT==0 -> exec_cmd() skips CMD=0, abort_halt() skips fast-exit
     * and falls through to RCC reset fallback with 0 cmd_active_violations!
     */
    g_w2_rcc_reset_calls           = 0u;
    g_sd_sim.cmd_stall_cpsmen_only = true;
    port->bus_powered              = true;
    port->saved_clkcr              = UINT32_C(0x0002400A);
    g_mock_sdmmc1.CLKCR            = port->saved_clkcr;
    g_mock_sdmmc1.POWER            = 3u;
    W2_ASSERT(stm32h7_sdmmc_exec_cmd(&port->hc, &cmd,
                                     OS_DEADLINE_MS(2u), NULL).code == OS_TIMEOUT);
    W2_ASSERT((g_mock_sdmmc1.CMD & SDMMC_CMD_CPSMEN) != 0u);
    W2_ASSERT((g_mock_sdmmc1.STA & SDMMC_FLAG_CMDACT) == 0u);
    W2_ASSERT(g_sd_sim.cmd_active_violations == 0u);
    g_sd_sim.cmd_stall_cpsmen_only = false;
    W2_ASSERT(stm32h7_sdmmc_abort_halt(&port->hc));
    W2_ASSERT(g_sd_sim.cmd_active_violations == 0u);
    W2_ASSERT(g_w2_rcc_reset_calls == 1u);
    W2_ASSERT(g_mock_sdmmc1.CLKCR == UINT32_C(0x0002400A));
    W2_ASSERT(g_mock_sdmmc1.POWER == 3u);
    W2_ASSERT(g_mock_sdmmc1.CMD == 0u);
    W2_ASSERT(!port->hw_fault);
  }

  /* F1 / F3 (b): CMD12 leaving CMDACT==1 wedged inside quiesce_hw_sync()
   * skips __SDMMC_CMDSTOP_DISABLE (zero cmd_active_violations) -> RCC reset.
   */
  g_w2_rcc_reset_calls              = 0u;
  g_sd_sim.cmd12_stop_cmds          = 0u;
  g_sd_sim.cmd12_leave_cmdact_stuck = true;
  port->bus_powered                 = true;
  port->saved_clkcr                 = UINT32_C(0x00024006);
  g_mock_sdmmc1.CLKCR               = port->saved_clkcr;
  g_mock_sdmmc1.POWER               = 3u;
  g_mock_sdmmc1.STA                 = SDMMC_FLAG_DPSMACT;
  W2_ASSERT(stm32h7_sdmmc_abort_halt(&port->hc));
  W2_ASSERT(g_sd_sim.cmd12_stop_cmds == 1u);
  W2_ASSERT(g_w2_rcc_reset_calls == 1u);
  W2_ASSERT(g_sd_sim.cmd_active_violations == 0u);
  W2_ASSERT(g_mock_sdmmc1.CLKCR == UINT32_C(0x00024006));
  W2_ASSERT(g_mock_sdmmc1.POWER == 3u);
  W2_ASSERT(!port->hw_fault);
  g_sd_sim.cmd12_leave_cmdact_stuck = false;

  /* F-1 / F-2 (a): RM0468 CMD12 CDC propagation window (STA==0 for N reads ->
   * CMDACT==1 -> CMDACT==0, CMDREND|DABORT): MUST wait through CDC window,
   * exit cleanly with ZERO cmd_active_violations and ZERO RCC resets!
   */
  g_w2_rcc_reset_calls      = 0u;
  g_sd_sim.cmd12_stop_cmds  = 0u;
  g_sd_sim.cdc_idle_reads   = 3u;
  g_sd_sim.cdc_active_reads = 2u;
  g_sd_sim.cdc_saw_active   = false;
  port->bus_powered         = true;
  g_mock_sdmmc1.POWER       = 3u;
  g_mock_sdmmc1.IDMACTRL    = SDMMC_ENABLE_IDMA_SINGLE_BUFF;
  g_mock_sdmmc1.STA         = SDMMC_FLAG_DPSMACT;
  W2_ASSERT(stm32h7_sdmmc_abort_halt(&port->hc));
  W2_ASSERT(g_sd_sim.cmd12_stop_cmds == 1u);
  W2_ASSERT(g_sd_sim.cdc_saw_active && !g_sd_sim.cdc_armed);
  W2_ASSERT(g_sd_sim.cmd_active_violations == 0u);
  W2_ASSERT(g_w2_rcc_reset_calls == 0u);
  W2_ASSERT(g_mock_sdmmc1.IDMACTRL == SDMMC_DISABLE_IDMA);
  W2_ASSERT(!port->hw_fault);

  /* F-1 / F-2 (b): Stalled CMD12 (DPSMACT=0, CMDACT=0, CMDREND=0 forever) ->
   * stop_settled==false skips CMDSTOP_DISABLE & fast-exit -> RCC reset fallback!
   */
  g_w2_rcc_reset_calls        = 0u;
  g_sd_sim.cmd12_stop_cmds    = 0u;
  g_sd_sim.cmd12_stall_silent = true;
  port->bus_powered           = true;
  port->saved_clkcr           = UINT32_C(0x00024008);
  g_mock_sdmmc1.CLKCR         = port->saved_clkcr;
  g_mock_sdmmc1.POWER         = 3u;
  g_mock_sdmmc1.IDMACTRL      = SDMMC_ENABLE_IDMA_SINGLE_BUFF;
  g_mock_sdmmc1.STA           = SDMMC_FLAG_DPSMACT;
  W2_ASSERT(stm32h7_sdmmc_abort_halt(&port->hc));
  W2_ASSERT(g_sd_sim.cmd12_stop_cmds == 1u);
  W2_ASSERT(g_sd_sim.cmd_active_violations == 0u);
  W2_ASSERT(g_w2_rcc_reset_calls == 1u);
  W2_ASSERT(g_mock_sdmmc1.CLKCR == UINT32_C(0x00024008));
  W2_ASSERT(g_mock_sdmmc1.POWER == 3u);
  W2_ASSERT(g_mock_sdmmc1.IDMACTRL == SDMMC_DISABLE_IDMA);
  W2_ASSERT(!port->hw_fault);
  g_sd_sim.cmd12_stall_silent = false;

  /* F3 (c) / F4 / F-1: Powered-off (POWER==0) AND Power-Cycle (POWER==0b10)
   * with wedged DPSMACT|CMDACT skip FIFORST & CMD12, pulse RCC reset, leave POWER==0.
   */
  {
    static const uint32_t k_off_modes[2] = { 0u, UINT32_C(2) };
    size_t m;
    for (m = 0u; m < 2u; m++)
      {
        g_w2_rcc_reset_calls          = 0u;
        g_sd_sim.cmd12_stop_cmds      = 0u;
        g_sd_sim.valid_fiforst_writes = 0u;
        port->bus_powered             = false;
        g_mock_sdmmc1.POWER           = k_off_modes[m];
        g_mock_sdmmc1.STA             = SDMMC_FLAG_DPSMACT | SDMMC_FLAG_CMDACT;
        W2_ASSERT(stm32h7_sdmmc_abort_halt_internal(port, false));
        W2_ASSERT(g_sd_sim.cmd12_stop_cmds == 0u);
        W2_ASSERT(g_sd_sim.valid_fiforst_writes == 0u);
        W2_ASSERT(g_w2_rcc_reset_calls == 1u);
        W2_ASSERT(g_mock_sdmmc1.POWER == 0u);
        W2_ASSERT(!port->hw_fault);
      }
  }

  /* F4: Simultaneous OS_SDMMC_CMD_FLAG_DATA_XFER | ABORT_XFER rejected */
  memset(&cmd, 0, sizeof(cmd));
  cmd.cmd_index = 12u;
  cmd.resp_kind = OS_SDMMC_RESP_R1B;
  cmd.flags     = OS_SDMMC_CMD_FLAG_DATA_XFER | OS_SDMMC_CMD_FLAG_ABORT_XFER;
  W2_ASSERT(stm32h7_sdmmc_exec_cmd(&port->hc, &cmd,
                                   OS_DEADLINE_MS(10u), NULL).code == OS_INVALID_ARGUMENT);

  /* P1-SDMMC-1 (e): IRQ RX short transfer at Idle DATAEND (DPSMACT == 0,
   * RXFIFOE == 0) must NOT read idle FIFO garbage or mask short xfer_offset.
   */
  {
    uint8_t rx_buf[32];
    memset(rx_buf, 0xCC, sizeof(rx_buf));
    port->hw_fault        = false;
    port->xfer_mode       = SDMMC_XFER_IRQ_RX;
    port->rx_buf          = rx_buf;
    port->xfer_len        = sizeof(rx_buf);
    port->xfer_offset     = 0u;
    g_sd_sim.rx_fifo_len  = 0u;
    g_mock_sdmmc1.FIFO    = UINT32_C(0x11223344);
    g_mock_sdmmc1.STA     = SDMMC_FLAG_DATAEND;
    g_w2_sdmmc_done_calls = 0u;
    stm32h7_sdmmc_irq_handler(&port->irq_listener);
    W2_ASSERT(g_w2_sdmmc_done_calls == 1u);
    W2_ASSERT(g_w2_sdmmc_last_done.code == OS_IO_ERROR);
    W2_ASSERT(!port->hw_fault);
    W2_ASSERT(rx_buf[0] == 0xCCu && rx_buf[31] == 0xCCu);
  }

  /* F-10 / F2 / F3 (d): Idle ISR quenches stray/bootloader MASKR bits
   * (CMDRENDIE | DBCKENDIE | DATAENDIE) while preserving BUSYD0END when
   * busy_state == SDMMC_BUSY_WAITING.
   */
  port->xfer_mode        = SDMMC_XFER_IDLE;
  port->busy_state       = SDMMC_BUSY_WAITING;
  g_mock_sdmmc1.MASK     = SDMMC_IT_BUSYD0END | (UINT32_C(1) << 6) | (UINT32_C(1) << 10);
  g_mock_sdmmc1.STA      = SDMMC_FLAG_BUSYD0 | SDMMC_FLAG_CMDREND;
  g_w2_sdmmc_done_calls  = 0u;
  stm32h7_sdmmc_irq_handler(&port->irq_listener);
  W2_ASSERT(g_w2_sdmmc_done_calls == 0u);
  W2_ASSERT(g_mock_sdmmc1.MASK == SDMMC_IT_BUSYD0END);
  W2_ASSERT((g_mock_sdmmc1.STA & SDMMC_FLAG_CMDREND) == 0u);
  W2_ASSERT(port->busy_state == SDMMC_BUSY_WAITING);

  port->busy_state       = SDMMC_BUSY_IDLE;
  g_mock_sdmmc1.MASK     = SDMMC_IT_DATAEND | SDMMC_IT_RXFIFOHF | (UINT32_C(1) << 6);
  g_mock_sdmmc1.STA      = SDMMC_FLAG_DATAEND | SDMMC_FLAG_CMDREND;
  g_w2_sdmmc_done_calls  = 0u;
  stm32h7_sdmmc_irq_handler(&port->irq_listener);
  W2_ASSERT(g_w2_sdmmc_done_calls == 0u);
  W2_ASSERT(g_mock_sdmmc1.MASK == 0u);
  W2_ASSERT((g_mock_sdmmc1.STA & (SDMMC_FLAG_DATAEND | SDMMC_FLAG_CMDREND)) == 0u);

  /* P1-SDMMC-1 (f): Tail FIFO helpers require DPSMACT == 1 when checking
   * inverted RXFIFOE / TXFIFOF flags (0 at Idle per RM0468 §55.9.10).
   */
  {
    uint8_t rx_buf[8] = { 0u };
    uint8_t tx_buf[8] = { 0x11u, 0x22u, 0x33u, 0x44u, 0x55u, 0x66u, 0x77u, 0x88u };
    uint32_t off = 0u;

    g_sd_sim.rx_fifo_len           = 0u;
    g_sd_sim.auto_complete_poll_tx = false;
    g_mock_sdmmc1.FIFO = UINT32_C(0xAABBCCDD);
    g_mock_sdmmc1.STA  = 0u; /* Idle: DPSMACT == 0 */
    W2_ASSERT(!sdmmc_fifo_read_tail(SDMMC1, rx_buf, sizeof(rx_buf), &off));
    W2_ASSERT(off == 0u);
    W2_ASSERT(!sdmmc_fifo_write_tail(SDMMC1, tx_buf, sizeof(tx_buf), &off, false));
    W2_ASSERT(off == 0u);
    W2_ASSERT(g_mock_sdmmc1.FIFO == UINT32_C(0xAABBCCDD));

    g_mock_sdmmc1.STA = SDMMC_FLAG_DPSMACT;
    W2_ASSERT(sdmmc_fifo_read_tail(SDMMC1, rx_buf, sizeof(rx_buf), &off));
    W2_ASSERT(off == sizeof(rx_buf));
    W2_ASSERT(rx_buf[0] == 0xDDu && rx_buf[3] == 0xAAu);

    off = 0u;
    W2_ASSERT(sdmmc_fifo_write_tail(SDMMC1, tx_buf, sizeof(tx_buf), &off, false));
    W2_ASSERT(off == sizeof(tx_buf));
    W2_ASSERT(g_mock_sdmmc1.FIFO == UINT32_C(0x88776655));
    g_mock_sdmmc1.STA = 0u;
  }

  /* P2-SDMMC-3 & Gate B: xfer_dma rejects unaligned byte_len & abort_requested */
  memset(&cmd, 0, sizeof(cmd));
  cmd.cmd_index = 17u;
  cmd.resp_kind = OS_SDMMC_RESP_R1;
  rc = stm32h7_sdmmc_xfer_dma(&port->hc, &cmd, UINT32_C(0x24000000),
                              true, 6u, 1u, 100u, OS_DEADLINE_MS(100u));
  W2_ASSERT(rc.code == OS_INVALID_ARGUMENT);

  __atomic_store_n(&port->slot.abort_requested, true, __ATOMIC_RELEASE);
  rc = stm32h7_sdmmc_xfer_dma(&port->hc, &cmd, UINT32_C(0x24000000),
                              true, 512u, 9u, 100u, OS_DEADLINE_MS(100u));
  W2_ASSERT(rc.code == OS_CANCELLED);
  __atomic_store_n(&port->slot.abort_requested, false, __ATOMIC_RELEASE);

  /* F-6: wait_busy() instant R1b BUSYD0END wakeup + non-R1b 2 ms slice backstop */
  {
    h7_thread th;
    w2_sd_busy_helper_ctx ctx;

    /* (1) Instant R1b BUSYD0END IRQ wakeup (F-B2 / F3: prove ISR cleared BUSYD0END) */
    ctx.port                  = port;
    ctx.fire_irq              = true;
    ctx.isr_handled_busyd0end = false;
    ctx.delay_ms              = 0u;
    __atomic_store_n(&g_sd_sim.isr_cleared_busyd0end, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&g_mock_sdmmc1.ICR, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&g_mock_sdmmc1.STA, SDMMC_FLAG_BUSYD0, __ATOMIC_RELEASE);
    W2_ASSERT(h7_thread_start(&th, w2_sd_busy_helper_thread, &ctx));
    rc = stm32h7_sdmmc_wait_busy(&port->hc, OS_DEADLINE_MS(500u), NULL);
    h7_thread_join(&th);
    W2_ASSERT(rc.code == OS_OK);
    W2_ASSERT(ctx.isr_handled_busyd0end);
    W2_ASSERT(__atomic_load_n(&g_sd_sim.isr_cleared_busyd0end, __ATOMIC_ACQUIRE) == 1u);
    W2_ASSERT((g_mock_sdmmc1.ICR & SDMMC_FLAG_BUSYD0END) != 0u);
    W2_ASSERT((g_mock_sdmmc1.MASK & SDMMC_IT_BUSYD0END) == 0u);

    /* (2) Non-R1b BUSYD0 drop (CMD24 / sync) with OS_DEADLINE_INFINITE:
     * MUST NOT hang — wakes on 2 ms slice backstop (0 ISR clears) and returns OS_OK!
     */
    ctx.port                  = port;
    ctx.fire_irq              = false;
    ctx.isr_handled_busyd0end = false;
    ctx.delay_ms              = 5u;
    __atomic_store_n(&g_sd_sim.isr_cleared_busyd0end, 0u, __ATOMIC_RELEASE);
    __atomic_store_n(&g_mock_sdmmc1.STA, SDMMC_FLAG_BUSYD0, __ATOMIC_RELEASE);
    W2_ASSERT(h7_thread_start(&th, w2_sd_busy_helper_thread, &ctx));
    rc = stm32h7_sdmmc_wait_busy(&port->hc, OS_DEADLINE_INFINITE, NULL);
    h7_thread_join(&th);
    W2_ASSERT(rc.code == OS_OK);
    W2_ASSERT(__atomic_load_n(&g_sd_sim.isr_cleared_busyd0end, __ATOMIC_ACQUIRE) == 0u);
    W2_ASSERT((g_mock_sdmmc1.MASK & SDMMC_IT_BUSYD0END) == 0u);

    /* (3) Persistent BUSYD0 expires cleanly on finite outer deadline */
    __atomic_store_n(&g_mock_sdmmc1.STA, SDMMC_FLAG_BUSYD0, __ATOMIC_RELEASE);
    rc = stm32h7_sdmmc_wait_busy(&port->hc, OS_DEADLINE_MS(12u), NULL);
    W2_ASSERT(rc.code == OS_TIMEOUT);
    W2_ASSERT((g_mock_sdmmc1.MASK & SDMMC_IT_BUSYD0END) == 0u);
    __atomic_store_n(&g_mock_sdmmc1.STA, 0u, __ATOMIC_RELEASE);
  }

  /* Gate B: SDMMC_PF_CLK_HELD fails closed on unrecoverable stuck DPSMACT,
   * then recovers cleanly once cleared (with SMP irq_synchronize_all).
   */
  stm32h7_sdmmc_release_bus_hw(&port->hc);
  port->hw_fault                 = false;
  g_w2_clk_en_calls              = 0u;
  g_w2_clk_dis_calls             = 0u;
  g_sd_sim.stuck_dpsmact         = true;
  g_sd_sim.stuck_after_rcc_reset = true;
  g_mock_sdmmc1.STA              = SDMMC_FLAG_DPSMACT;
  rc = stm32h7_sdmmc_acquire_bus_hw(&port->hc);
  W2_ASSERT(rc.code == OS_IO_ERROR);
  W2_ASSERT(port->hw_fault);
  W2_ASSERT(!sdmmc_flag_get(port, SDMMC_PF_BUS_ACQUIRED));
  W2_ASSERT(sdmmc_flag_get(port, SDMMC_PF_CLK_HELD));
  W2_ASSERT(g_w2_clk_en_calls == 1u && g_w2_clk_dis_calls == 0u);

  stm32h7_sdmmc_release_bus_hw(&port->hc);
  W2_ASSERT(port->hw_fault);
  W2_ASSERT(sdmmc_flag_get(port, SDMMC_PF_CLK_HELD));
  W2_ASSERT(g_w2_clk_dis_calls == 0u);

  g_sd_sim.stuck_dpsmact         = false;
  g_sd_sim.stuck_after_rcc_reset = false;
  g_mock_sdmmc1.STA              = 0u;
  g_w2_irq_sync_calls            = 0u;
  stm32h7_sdmmc_release_bus_hw(&port->hc);
  W2_ASSERT(!port->hw_fault);
  W2_ASSERT(!sdmmc_flag_get(port, SDMMC_PF_CLK_HELD));
  W2_ASSERT(g_w2_clk_dis_calls == 1u);
  W2_ASSERT(g_w2_irq_sync_calls >= 1u);

  /* H-C6: Variant-aware SDMMC max kernel clock (200 MHz H723 vs 240 MHz H743) */
  g_w2_clk_rate_hz      = UINT64_C(240000000);
  g_w2_max_sdmmc_ker_hz = UINT32_C(200000000); /* H723 rejects 240 MHz */
  W2_ASSERT(stm32h7_sdmmc_acquire_bus_hw(&port->hc).code == OS_CONFIG_CONFLICT);
  W2_ASSERT(!sdmmc_flag_get(port, SDMMC_PF_BUS_ACQUIRED));
  W2_ASSERT(!sdmmc_flag_get(port, SDMMC_PF_CLK_HELD));

  g_w2_max_sdmmc_ker_hz = UINT32_C(240000000); /* H743 accepts 240 MHz */
  W2_ASSERT(stm32h7_sdmmc_acquire_bus_hw(&port->hc).code == OS_OK);
  W2_ASSERT(sdmmc_flag_get(port, SDMMC_PF_BUS_ACQUIRED));
  g_w2_irq_sync_calls = 0u;
  stm32h7_sdmmc_release_bus_hw(&port->hc);
  W2_ASSERT(g_w2_irq_sync_calls >= 2u); /* abort_halt + release_bus_hw post-disable */

  /* H-7: acquire_bus_hw(), wait_busy() & sdmmc_wait_busy_irq() fail closed on hw_fault */
  {
    W2_ASSERT(stm32h7_sdmmc_acquire_bus_hw(&port->hc).code == OS_OK);
    W2_ASSERT(stm32h7_sdmmc_acquire_bus_hw(&port->hc).code == OS_OK); /* Re-acquire when healthy */
    port->hw_fault     = true;
    W2_ASSERT(stm32h7_sdmmc_acquire_bus_hw(&port->hc).code == OS_IO_ERROR); /* F-3: re-acquire fails closed */
    port->busy_state   = SDMMC_BUSY_IDLE;
    g_mock_sdmmc1.MASK = 0u;
    g_mock_sdmmc1.STA  = 0u;
    rc = stm32h7_sdmmc_wait_busy(&port->hc, OS_DEADLINE_MS(50u), NULL);
    W2_ASSERT(rc.code == OS_IO_ERROR);
    W2_ASSERT((g_mock_sdmmc1.MASK & SDMMC_IT_BUSYD0END) == 0u);

    g_mock_sdmmc1.STA = SDMMC_FLAG_BUSYD0;
    rc = stm32h7_sdmmc_wait_busy(&port->hc, OS_DEADLINE_MS(50u), NULL);
    W2_ASSERT(rc.code == OS_IO_ERROR);
    W2_ASSERT((g_mock_sdmmc1.MASK & SDMMC_IT_BUSYD0END) == 0u);

    rc = sdmmc_wait_busy_irq(port, OS_DEADLINE_MS(50u), NULL);
    W2_ASSERT(rc.code == OS_IO_ERROR);
    W2_ASSERT(port->busy_state == SDMMC_BUSY_IDLE);
    W2_ASSERT((g_mock_sdmmc1.MASK & SDMMC_IT_BUSYD0END) == 0u);

    port->hw_fault    = false;
    g_mock_sdmmc1.STA = 0u;
    stm32h7_sdmmc_release_bus_hw(&port->hc);
  }

  /* H1 P2-2: stm32h7_sdmmc_power_off() fails closed when port->hw_fault is latched */
  {
    W2_ASSERT(stm32h7_sdmmc_acquire_bus_hw(&port->hc).code == OS_OK);
    g_mock_sdmmc1.POWER = 3u;
    port->bus_hz        = UINT32_C(25000000);
    port->hw_fault      = true;

    stm32h7_sdmmc_power_off(&port->hc);
    W2_ASSERT(g_mock_sdmmc1.POWER == 3u);
    W2_ASSERT(port->bus_hz == UINT32_C(25000000));

    port->hw_fault = false;
    stm32h7_sdmmc_power_off(&port->hc);
    W2_ASSERT(g_mock_sdmmc1.POWER == 0u);
    W2_ASSERT(port->bus_hz == 0u);
    W2_ASSERT(!port->bus_powered);

    stm32h7_sdmmc_release_bus_hw(&port->hc);
  }

  /* M2: sdmmc_fifo_write_tail(..., require_he_only=true) writes 0 words
   * whenever (total_len - *offset) >= 32 even if TXFIFOHE == 1.
   */
  {
    uint8_t tx_buf[64];
    uint32_t off = 0u;
    memset(tx_buf, 0x5A, sizeof(tx_buf));
    g_sd_sim.auto_complete_poll_tx = false;
    g_mock_sdmmc1.STA  = SDMMC_FLAG_TXFIFOHE;
    g_mock_sdmmc1.FIFO = UINT32_C(0xDEADBEEF);
    W2_ASSERT(!sdmmc_fifo_write_tail(SDMMC1, tx_buf, 64u, &off, true));
    W2_ASSERT(off == 0u);
    W2_ASSERT(g_mock_sdmmc1.FIFO == UINT32_C(0xDEADBEEF));

    off = 32u;
    W2_ASSERT(!sdmmc_fifo_write_tail(SDMMC1, tx_buf, 64u, &off, true));
    W2_ASSERT(off == 32u);
    W2_ASSERT(g_mock_sdmmc1.FIFO == UINT32_C(0xDEADBEEF));

    off = 36u;
    W2_ASSERT(sdmmc_fifo_write_tail(SDMMC1, tx_buf, 64u, &off, true));
    W2_ASSERT(off == 64u);
    W2_ASSERT(g_mock_sdmmc1.FIFO == UINT32_C(0x5A5A5A5A));
  }

  /* Final global RM0468 invariant assertions + clean probe teardown */
  W2_ASSERT(g_sd_sim.reserved_mask27_writes == 0u);
  W2_ASSERT(g_sd_sim.invalid_fiforst_writes == 0u);
  W2_ASSERT(g_sd_sim.ignored_active_writes == 0u);
  W2_ASSERT(g_sd_sim.clkcr_active_violations == 0u);
  W2_ASSERT(g_sd_sim.cmd_active_violations == 0u);
  stm32h7_sdmmc_deinit_hw(&port->hc);
  g_w2_on_rcc_reset = NULL;
}

void run_h7_storage_dma_tests(void)
{
  test_sdram_dual_bank_twr_merged_sdtr1();
  test_xspi_qspi_and_ospi_regressions();
  test_sdmmc_regressions();
}
