#include "h7_test_common.h"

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

#define DUAL_BANK         1
#define FLASH_SECTOR_SIZE MOCK_IFLASH_SECTOR_BYTES
#define FLASH_BANK_SIZE   MOCK_IFLASH_BANK_BYTES
#define FLASH_BANK1_BASE  ((uintptr_t)&g_mock_iflash_mem[0])
#define FLASH_BANK2_BASE  ((uintptr_t)&g_mock_iflash_mem[MOCK_IFLASH_BANK_BYTES])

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

#define nxsem_set_protocol(s, p) h7_test_record_sem_protocol((s), (p))
#include <stm32h7_internal_flash.c>
#undef nxsem_set_protocol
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
  memset(g_mock_iflash_mem, 0xFF, sizeof(g_mock_iflash_mem));
  memset(&g_mock_iflash_priv, 0, sizeof(g_mock_iflash_priv));
  memset(&hw_cfg, 0, sizeof(hw_cfg));
  memset(&dev, 0, sizeof(dev));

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

  /* Verify SEM_PRIO_NONE was configured during probe */
  TEST_CHECK(g_h7_mock.sem_prio_none_calls == 1u);
  TEST_CHECK(g_h7_mock.sem_prio_none_last == &g_iflash_hw_sem);

  st = (stm32h7_internal_flash_state *)(uintptr_t)dev.drv_priv;

  /* Enter XIP on Bank 2 */
  memset(&view, 0, sizeof(view));
  rc = iflash_op_xip_enter(&st->backend, &view, OS_DEADLINE_MS(100));
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(st->xip_active);
  TEST_CHECK(g_iflash_bank_xip_count[0] == 0u);
  TEST_CHECK(g_iflash_bank_xip_count[1] == 1u);

  /* While XIP lease is active, erase MUST fail with BANK_XIP_BUSY */
  rc = iflash_op_erase(&st->backend, 0u, MOCK_IFLASH_SECTOR_BYTES, OS_DEADLINE_MS(100));
  TEST_CHECK(rc.code == OS_BUSY);
  TEST_CHECK(rc.detail == (uint32_t)STM32H7_IFLASH_ERR_BANK_XIP_BUSY);

  /* S4-BUG-3: Hold g_iflash_hw_sem AND inject -ECANCELED, then call xip_exit()!
   * Must release XIP bank refcount unconditionally under leaf spinlock.
   */
  TEST_CHECK(nxsem_trywait(&g_iflash_hw_sem) == 0);
  host_fault_inject_reset();
  host_fault_inject_sem_wait_err(-ECANCELED, 10u);

  rc = iflash_op_xip_exit(&st->backend);
  TEST_CHECK(rc.code == OS_OK);
  TEST_CHECK(!st->xip_active);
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
  return 0;
}
