#ifndef CONFIG_ARCH_RAMFUNCS
#  define CONFIG_ARCH_RAMFUNCS 1
#endif

#include "h7_test_common.h"

#include <nuttx/typed/backend/mtd.h>
#include <arch/chip/stm32h7_internal_flash.h>
#include <errno.h>
#include <host_fault_inject.h>
#include <string.h>

/* Real ASan-guarded 2-bank (4 x 4 KB sector) mock internal flash arena */
#define MOCK_IFLASH_SECTOR_BYTES  UINT32_C(4096)
#define MOCK_IFLASH_BANK_BYTES    UINT32_C(8192)

static _Alignas(4096) uint8_t g_mock_iflash_mem[2u * MOCK_IFLASH_BANK_BYTES];
static _Alignas(32) stm32h7_internal_flash_priv_storage g_mock_iflash_priv;

const uint8_t __os_flash_base[1]           = { 0u };
const uint8_t __os_flash_end[1]            = { 0u };
const uint8_t __os_firmware_flash_start[1] = { 0u };
const uint8_t __os_firmware_flash_end[1]   = { 0u };

/* Local mock FLASH, CoreDebug, and DWT registers for pure-leaf RAMFUNC tests */
typedef struct mock_flash_regs
{
  volatile uint32_t CR1;
  volatile uint32_t SR1;
  volatile uint32_t CCR1;
  volatile uint32_t OPTCR;
  volatile uint32_t CR2;
  volatile uint32_t SR2;
  volatile uint32_t CCR2;
} mock_flash_regs;

typedef struct mock_coredebug_regs
{
  volatile uint32_t DEMCR;
} mock_coredebug_regs;

typedef struct mock_dwt_regs
{
  volatile uint32_t CTRL;
  volatile uint32_t CYCCNT;
} mock_dwt_regs;

static mock_flash_regs     g_test_flash;
static mock_coredebug_regs g_test_coredebug;
static mock_dwt_regs       g_test_dwt;
static uint32_t            g_test_iflash_core_hz = UINT32_C(100000);
static bool                g_test_iflash_closing = false;
static uint32_t            g_test_tick_adv_calls = 0u;
static uint32_t            g_test_tick_start     = 0u;
static uint32_t            g_test_tick_end       = 0u;
static uint64_t            g_test_tick_elapsed   = 0u;

#ifndef MODIFY_REG
#  define MODIFY_REG(REG, CLEARMASK, SETMASK) \
     WRITE_REG((REG), (((READ_REG(REG)) & (~(CLEARMASK))) | (SETMASK)))
#endif

#define FLASH                     (&g_test_flash)
#define CoreDebug                 (&g_test_coredebug)
#define DWT                       (&g_test_dwt)
#define CoreDebug_DEMCR_TRCENA_Msk UINT32_C(0x01000000)
#define DWT_CTRL_CYCCNTENA_Msk     UINT32_C(0x00000001)

#define FLASH_CR_LOCK             (UINT32_C(1) << 0)
#define FLASH_CR_PG               (UINT32_C(1) << 1)
#define FLASH_CR_SER              (UINT32_C(1) << 2)
#define FLASH_CR_PSIZE            (UINT32_C(3) << 4)
#define FLASH_CR_START            (UINT32_C(1) << 7)
#define FLASH_CR_SNB_Pos          8u
#define FLASH_CR_SNB              (UINT32_C(7) << 8)
#define FLASH_OPTCR_SWAP_BANK     (UINT32_C(1) << 31)

#ifndef FLASH_VOLTAGE_RANGE_3
#  define FLASH_VOLTAGE_RANGE_3   (UINT32_C(2) << 4)
#endif
#ifndef FLASH_PSIZE_WORD
#  define FLASH_PSIZE_WORD        (UINT32_C(2) << 4)
#endif
#ifndef __HAL_FLASH_SET_PSIZE
#  define __HAL_FLASH_SET_PSIZE(p, b) ((void)(p), (void)(b))
#endif

#define FLASH_SR_BSY              (UINT32_C(1) << 0)
#define FLASH_SR_QW               (UINT32_C(1) << 2)
#define FLASH_SR_WRPERR           (UINT32_C(1) << 17)
#define FLASH_SR_PGSERR           (UINT32_C(1) << 18)
#define FLASH_SR_STRBERR          (UINT32_C(1) << 19)
#define FLASH_SR_INCERR           (UINT32_C(1) << 21)
#define FLASH_SR_OPERR            (UINT32_C(1) << 22)
#define FLASH_SR_RDPERR           (UINT32_C(1) << 23)
#define FLASH_SR_RDSERR           (UINT32_C(1) << 24)
#define FLASH_SR_SNECCERR         (UINT32_C(1) << 25)
#define FLASH_SR_DBECCERR         (UINT32_C(1) << 26)
#define FLASH_SR_CRCRDERR         (UINT32_C(1) << 28)

#define FLASH_CCR_CLR_EOP         (UINT32_C(1) << 16)
#define FLASH_CCR_CLR_WRPERR      (UINT32_C(1) << 17)
#define FLASH_CCR_CLR_PGSERR      (UINT32_C(1) << 18)
#define FLASH_CCR_CLR_STRBERR     (UINT32_C(1) << 19)
#define FLASH_CCR_CLR_INCERR      (UINT32_C(1) << 21)
#define FLASH_CCR_CLR_OPERR       (UINT32_C(1) << 22)
#define FLASH_CCR_CLR_RDPERR      (UINT32_C(1) << 23)
#define FLASH_CCR_CLR_RDSERR      (UINT32_C(1) << 24)
#define FLASH_CCR_CLR_SNECCERR    (UINT32_C(1) << 25)
#define FLASH_CCR_CLR_DBECCERR    (UINT32_C(1) << 26)
#define FLASH_CCR_CLR_CRCRDERR    (UINT32_C(1) << 28)

#define DUAL_BANK         1
#define FLASH_SECTOR_SIZE MOCK_IFLASH_SECTOR_BYTES
#define FLASH_BANK_SIZE   MOCK_IFLASH_BANK_BYTES
#define FLASH_BANK1_BASE  ((uintptr_t)&g_mock_iflash_mem[0])
#define FLASH_BANK2_BASE  ((uintptr_t)&g_mock_iflash_mem[MOCK_IFLASH_BANK_BYTES])

static uint32_t test_iflash_core_clock_hz(void)
{
  return g_test_iflash_core_hz;
}

static bool test_iflash_is_closing(const os_mtd_port *port)
{
  (void)port;
  return g_test_iflash_closing;
}

static void test_iflash_tick_advance_cycles(uint32_t start_cyccnt,
                                            uint32_t end_cyccnt,
                                            uint64_t elapsed_cyc)
{
  g_test_tick_adv_calls++;
  g_test_tick_start   = start_cyccnt;
  g_test_tick_end     = end_cyccnt;
  g_test_tick_elapsed = elapsed_cyc;
}

#include <stm32h7_internal_flash_geom.h>

/* Redirect the 4 dummy linker symbol addresses to our real aligned host arena
 * while still executing the real stm32h7_iflash_validate_region() and
 * stm32h7_iflash_addr_is_same_bank_as_fw() geometry functions verbatim.
 */
#define stm32h7_iflash_validate_region(dual, b1, b2, bsz, lb, le, sec, fws, fwe, rb, rsz) \
  (stm32h7_iflash_validate_region)( \
      (dual), (b1), (b2), (bsz), \
      (uint64_t)(uintptr_t)&g_mock_iflash_mem[0], \
      (uint64_t)(uintptr_t)&g_mock_iflash_mem[sizeof(g_mock_iflash_mem)], \
      (sec), \
      (uint64_t)(uintptr_t)&g_mock_iflash_mem[0], \
      (uint64_t)(uintptr_t)&g_mock_iflash_mem[MOCK_IFLASH_SECTOR_BYTES], \
      (rb), (rsz))

#define stm32h7_iflash_addr_is_same_bank_as_fw(dual, b1, b2, bsz, fws, fwe, addr) \
  (stm32h7_iflash_addr_is_same_bank_as_fw)( \
      (dual), (b1), (b2), (bsz), \
      (uint64_t)(uintptr_t)&g_mock_iflash_mem[0], \
      (uint64_t)(uintptr_t)&g_mock_iflash_mem[MOCK_IFLASH_SECTOR_BYTES], \
      (addr))

#define stm32h7_variant_core_clock_hz test_iflash_core_clock_hz
#define os_mtd_backend_is_closing     test_iflash_is_closing
#define stm32h7_tick_advance_cycles   test_iflash_tick_advance_cycles
#define nxsem_set_protocol(s, p)      h7_test_record_sem_protocol((s), (p))
#include <stm32h7_internal_flash.c>
#undef nxsem_set_protocol
#undef stm32h7_tick_advance_cycles
#undef os_mtd_backend_is_closing
#undef stm32h7_variant_core_clock_hz
#undef stm32h7_iflash_validate_region
#undef stm32h7_iflash_addr_is_same_bank_as_fw

static HAL_StatusTypeDef mock_iflash_erase(FLASH_EraseInitTypeDef *init,
                                           uint32_t *sec_err)
{
  uint8_t *base;
  if (init->Banks == FLASH_BANK_1)
    {
      base = &g_mock_iflash_mem[0];
    }
  else if (init->Banks == FLASH_BANK_2)
    {
      base = &g_mock_iflash_mem[MOCK_IFLASH_BANK_BYTES];
    }
  else
    {
      return HAL_ERROR;
    }

  if (init->Sector >= 2u)
    {
      return HAL_ERROR;
    }

  memset(base + (size_t)init->Sector * MOCK_IFLASH_SECTOR_BYTES,
         0xFF,
         MOCK_IFLASH_SECTOR_BYTES);
  if (sec_err != NULL)
    {
      *sec_err = 0xFFFFFFFFu;
    }
  return HAL_OK;
}

static HAL_StatusTypeDef mock_iflash_program(uint32_t type,
                                             uint32_t flash_addr_lo,
                                             uint32_t data_addr_lo)
{
  uintptr_t flash_hi = ((uintptr_t)&g_mock_iflash_mem[0]) & ~(uintptr_t)UINT32_MAX;
  uintptr_t priv_hi  = ((uintptr_t)&g_mock_iflash_priv) & ~(uintptr_t)UINT32_MAX;
  uint8_t *dst = (uint8_t *)(flash_hi | (uintptr_t)flash_addr_lo);
  const uint8_t *src = (const uint8_t *)(priv_hi | (uintptr_t)data_addr_lo);

  (void)type;
  memcpy(dst, src, STM32H7_IFLASH_WORD_BYTES);
  return HAL_OK;
}

static int test_iflash_wave2_regressions(void)
{
  static struct stm32h7_internal_flash_driver_config hw_cfg;
  static os_device_desc dev;
  stm32h7_internal_flash_state *st;
  os_mtd_xip_view view;
  uint8_t payload[32];
  uint8_t rx_buf[32];
  uint32_t i;
  os_result rc;

  memset(&g_test_flash, 0, sizeof(g_test_flash));
  memset(&g_test_coredebug, 0, sizeof(g_test_coredebug));
  memset(&g_test_dwt, 0, sizeof(g_test_dwt));
  memset(g_mock_iflash_mem, 0xFF, sizeof(g_mock_iflash_mem));
  memset(&g_mock_iflash_priv, 0, sizeof(g_mock_iflash_priv));
  memset(&hw_cfg, 0, sizeof(hw_cfg));
  memset(&dev, 0, sizeof(dev));
  g_test_iflash_closing = false;
  g_test_tick_adv_calls = 0u;
  g_test_iflash_core_hz = UINT32_C(10000);

  /* Same-bank partition in Bank 1 Sector 1 (FW lives in Bank 1 Sector 0) */
  hw_cfg.reg_base         = FLASH_R_BASE;
  hw_cfg.region_base      = FLASH_BANK1_BASE + MOCK_IFLASH_SECTOR_BYTES;
  hw_cfg.region_size      = MOCK_IFLASH_SECTOR_BYTES;
  hw_cfg.sector_size      = MOCK_IFLASH_SECTOR_BYTES;
  hw_cfg.flash_word_bytes = 32u;

  dev.name      = "iflash_b1";
  dev.family    = OS_FAMILY_MTD;
  dev.hw_config = (uint8_t *)&hw_cfg;
  dev.drv_priv  = (uintptr_t)&g_mock_iflash_priv;

  /* P3-IFLASH-3: OPTCR.SWAP_BANK != 0 must fail probe with OS_CONFIG_CONFLICT */
  g_test_flash.OPTCR = FLASH_OPTCR_SWAP_BANK;
  rc = stm32h7_internal_flash_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_CONFIG_CONFLICT);
  g_test_flash.OPTCR = 0u;

  rc = stm32h7_internal_flash_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_OK);
  st = (stm32h7_internal_flash_state *)(uintptr_t)dev.drv_priv;
  TEST_CHECK(__atomic_load_n(&st->backend.owner, __ATOMIC_ACQUIRE) != NULL);

  /* P1-IFLASH-1: os_mtd_backend_is_closing() aborts xip_enter with OS_CANCELLED */
  g_test_iflash_closing = true;
  rc = iflash_op_xip_enter(&st->backend, &view, OS_DEADLINE_MS(100));
  TEST_CHECK(rc.code == OS_CANCELLED);
  g_test_iflash_closing = false;

  /* P2-IFLASH-3: invalid args / len==0 must NOT clear pending abort_requested */
  iflash_op_abort(&st->backend);
  rc = iflash_op_read(&st->backend, 0u, NULL, 32u, OS_DEADLINE_MS(100));
  TEST_CHECK(rc.code == OS_INVALID_ARGUMENT);
  TEST_CHECK(__atomic_load_n(&st->abort_requested, __ATOMIC_ACQUIRE));
  rc = iflash_op_read(&st->backend, 0u, rx_buf, 0u, OS_DEADLINE_MS(100));
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(__atomic_load_n(&st->abort_requested, __ATOMIC_ACQUIRE));
  rc = iflash_op_write(&st->backend, 1u, payload, 32u, OS_DEADLINE_MS(100));
  TEST_CHECK(rc.code == OS_ALIGNMENT_ERROR);
  TEST_CHECK(__atomic_load_n(&st->abort_requested, __ATOMIC_ACQUIRE));
  rc = iflash_op_read(&st->backend, 0u, rx_buf, 32u, OS_DEADLINE_MS(100));
  TEST_CHECK(rc.code == OS_CANCELLED);
  TEST_CHECK(!__atomic_load_n(&st->abort_requested, __ATOMIC_ACQUIRE));

  /* P2-IFLASH-1: same-bank leaf RAMFUNC program + erase with DWT enabled */
  g_test_coredebug.DEMCR = CoreDebug_DEMCR_TRCENA_Msk;
  g_test_dwt.CTRL        = DWT_CTRL_CYCCNTENA_Msk;
  g_test_dwt.CYCCNT      = UINT32_C(0xFFFFFF00);

  for (i = 0u; i < sizeof(payload); i++)
    {
      payload[i] = (uint8_t)(0xA0u + i);
    }

  rc = iflash_op_write(&st->backend, 0u, payload, sizeof(payload), OS_DEADLINE_MS(100));
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(memcmp((const void *)hw_cfg.region_base, payload, sizeof(payload)) == 0);
  TEST_CHECK((g_test_flash.CR1 & FLASH_CR_PG) == 0u);
  TEST_CHECK(g_test_tick_adv_calls == 1u);
  TEST_CHECK(g_test_tick_start == UINT32_C(0xFFFFFF00));

  /* Same-bank erase clears SER | SNB cleanly and calls tick_advance_cycles */
  rc = iflash_op_erase(&st->backend, 0u, MOCK_IFLASH_SECTOR_BYTES, OS_DEADLINE_MS(100));
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK((g_test_flash.CR1 & (FLASH_CR_SER | FLASH_CR_SNB)) == 0u);
  TEST_CHECK(g_test_tick_adv_calls == 2u);

  /* DWT disabled fallback: pre-launch stuck BSY returns OS_BUSY without launching */
  g_test_dwt.CTRL   = 0u;
  g_test_flash.CR1  = 0u;
  g_test_flash.SR1  = FLASH_SR_BSY;
  rc = iflash_op_erase(&st->backend, 0u, MOCK_IFLASH_SECTOR_BYTES, OS_DEADLINE_MS(100));
  TEST_CHECK(rc.code == OS_BUSY);
  TEST_CHECK((g_test_flash.CR1 & (FLASH_CR_SER | FLASH_CR_SNB | FLASH_CR_START)) == 0u);
  TEST_CHECK(g_test_tick_adv_calls == 2u);
  g_test_flash.SR1  = 0u;

  nxsem_destroy(&g_iflash_hw_sem);
  g_iflash_hw_sem_init = false;
  return 0;
}

int test_s4_bug3_iflash_xip_exit_under_held_sem_ecanceled(void)
{
  static struct stm32h7_internal_flash_driver_config hw_cfg;
  static os_device_desc dev;
  stm32h7_internal_flash_state *st;
  os_mtd_xip_view view;
  uint8_t payload[32];
  uint32_t i;
  os_result rc;

  h7_mock_env_reset();
  memset(&g_test_flash, 0, sizeof(g_test_flash));
  memset(g_mock_iflash_mem, 0xFF, sizeof(g_mock_iflash_mem));
  memset(&g_mock_iflash_priv, 0, sizeof(g_mock_iflash_priv));
  memset(&hw_cfg, 0, sizeof(hw_cfg));
  memset(&dev, 0, sizeof(dev));
  g_test_iflash_closing = false;

  if (g_iflash_hw_sem_init)
    {
      nxsem_destroy(&g_iflash_hw_sem);
      g_iflash_hw_sem_init = false;
    }
  spin_lock_init(&g_iflash_xip_lock);
  g_iflash_bank_xip_count[0] = 0u;
  g_iflash_bank_xip_count[1] = 0u;

  g_h7_mock.on_iflash_erase   = mock_iflash_erase;
  g_h7_mock.on_iflash_program = mock_iflash_program;

  /* Partition in Bank 2 Sector 1 (outside firmware in Bank 1 Sector 0) */
  hw_cfg.reg_base          = FLASH_R_BASE;
  hw_cfg.region_base       = FLASH_BANK2_BASE + MOCK_IFLASH_SECTOR_BYTES;
  hw_cfg.region_size       = MOCK_IFLASH_SECTOR_BYTES;
  hw_cfg.sector_size       = MOCK_IFLASH_SECTOR_BYTES;
  hw_cfg.flash_word_bytes  = 32u;
  hw_cfg.allow_xip_execute = false;

  dev.name      = "iflash_dtb";
  dev.family    = OS_FAMILY_MTD;
  dev.hw_config = (uint8_t *)&hw_cfg;
  dev.drv_priv  = (uintptr_t)&g_mock_iflash_priv;

  rc = stm32h7_internal_flash_probe(&dev, &hw_cfg);
  TEST_CHECK(rc.code == OS_OK);

  /* P2-IFLASH-2: thread-owned g_iflash_hw_sem keeps default SEM_PRIO_INHERIT */
  TEST_CHECK(g_h7_mock.sem_prio_none_calls == 0u);

  st = (stm32h7_internal_flash_state *)(uintptr_t)dev.drv_priv;

  /* Enter XIP on Bank 2 */
  memset(&view, 0, sizeof(view));
  rc = iflash_op_xip_enter(&st->backend, &view, OS_DEADLINE_MS(100));
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(st->xip_bank_mask == 2u);
  TEST_CHECK(g_iflash_bank_xip_count[0] == 0u);
  TEST_CHECK(g_iflash_bank_xip_count[1] == 1u);

  /* While XIP lease is active, erase MUST fail with BANK_XIP_BUSY */
  rc = iflash_op_erase(&st->backend, 0u, MOCK_IFLASH_SECTOR_BYTES, OS_DEADLINE_MS(100));
  TEST_CHECK(rc.code == OS_BUSY);
  TEST_CHECK(rc.detail == (uint32_t)STM32H7_IFLASH_ERR_BANK_XIP_BUSY);

  /* S4-BUG-3: Hold g_iflash_hw_sem AND inject -ECANCELED, then call xip_exit()! */
  TEST_CHECK(nxsem_trywait(&g_iflash_hw_sem) == 0);
  host_fault_inject_reset();
  host_fault_inject_sem_wait_err(-ECANCELED, 10u);

  rc = iflash_op_xip_exit(&st->backend);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(st->xip_bank_mask == 0u);
  TEST_CHECK(g_iflash_bank_xip_count[0] == 0u);
  TEST_CHECK(g_iflash_bank_xip_count[1] == 0u);

  /* Release held g_iflash_hw_sem and clear fault injection */
  TEST_CHECK(nxsem_post(&g_iflash_hw_sem) == 0);
  host_fault_inject_reset();

  /* Subsequent erase + program MUST succeed without BANK_XIP_BUSY */
  rc = iflash_op_erase(&st->backend, 0u, MOCK_IFLASH_SECTOR_BYTES, OS_DEADLINE_MS(100));
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_h7_mock.iflash_erase_calls == 1u);

  for (i = 0u; i < sizeof(payload); i++)
    {
      payload[i] = (uint8_t)(0x30u + i);
    }

  rc = iflash_op_write(&st->backend, 0u, payload, sizeof(payload), OS_DEADLINE_MS(100));
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(g_h7_mock.iflash_prog_calls == 1u);
  TEST_CHECK(memcmp((const void *)hw_cfg.region_base, payload, sizeof(payload)) == 0);

  nxsem_destroy(&g_iflash_hw_sem);
  g_iflash_hw_sem_init = false;

  TEST_CHECK(test_iflash_wave2_regressions() == 0);
  return 0;
}
