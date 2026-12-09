/* STM32H7 QUADSPI Quad-SPI NOR Flash (Single-Bank & Dual-Flash) + XIP Driver
 * (OS_FAMILY_MTD = 4u, 100% ST HAL/LL — zero raw register writes).
 *
 * Silicon & Cortex-M7 safety invariants:
 *   1. Init.ClockPrescaler = cfg->clock_divider - 1u (HAL writes CR.PRESCALER verbatim).
 *   2. ES0392 "Memory-mapped read of last memory byte fails":
 *      DCR.FSIZE = cfg->fsize_reg = log2(total_bytes) in [20..27] (total_bytes <= 128 MiB
 *      so 2^(FSIZE+1) <= 256 MiB inside 0x90000000..0x9FFFFFFF), while MPU R12 and
 *      xip_view.size_bytes strictly bound CPU access to total_bytes.
 *   3. ES0392 "Wrong data can be read in memory-mapped after an indirect mode operation":
 *      xip_enter() runs qspi_wait_wip_clear() (RDSR1 0x05, AddressMode=NONE) before
 *      HAL_QSPI_MemoryMapped(), guaranteeing QUADSPI_AR == 0.
 *   4. ST HAL HAL_QSPI_Abort() (State & 0x2U) gate & FMODE=11 empty-read exit:
 *      All error/timeout/abort/XIP-exit paths funnel through qspi_recover_abort() and
 *      qspi_leave_mem_mapped() (HAL/LL DeInit + stm32h7_ll_bus_clock_control reset +
 *      Init fallback + 1/2-byte RDSR1 to guarantee FMODE leaves Memory-Mapped).
 *   5. Dual-Flash (CR.DFM=1) invariants:
 *      - Logical geometry doubled by Host (64 MB / 8 KB / 128 KB / 512 B); software
 *        passes merged even logical addresses (hardware shifts QUADSPI_AR[31:1]).
 *      - 6-byte interleaved RDID (0x9F) verifies BOTH Bank 1 and Bank 2 JEDEC IDs.
 *      - 2-byte RDSR1/RDSR2/WRSR2 (never NbData=1 in Dual-Flash!) + AutoPolling_IT
 *        with StatusBytesSize=2, Mask=0x0101, Match=0x0000.
 *      - Transparent odd-offset/odd-length Indirect Read & Write via stm32h7_qspi_dual.h
 *        using non-ECC NOR 0xFF lossless padding in per-instance st->tx_page_buf[512].
 *   6. Strict Cortex-M7 speculative-prefetch MPU Region 12 order on xip_enter/xip_exit,
 *      and abort() never touches QUADSPI while st->xip_active is true.
 */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/cache.h>
#include <nuttx/irq.h>
#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/mtd.h>
#include <nuttx/typed/backend/sync.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_qspi_flash.h>
#include <arch/chip/stm32h7_rcc.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <syslog.h>

#include "stm32h7_qspi_dual.h"
#include "stm32h7_res_helpers.h"
#include <stm32h7_cmsis.h>

#define STM32H7_QSPI_MIN_BYTES            (UINT32_C(1) << 20)   /* 1 MB */
#define STM32H7_QSPI_MAX_BYTES            (UINT32_C(128) << 20) /* 128 MB (ES0392 FSIZE+1 <= 256 MB) */
#define STM32H7_QSPI_MAX_24BIT_CHIP_BYTES (UINT32_C(16) << 20)  /* 16 MB per physical die */
#define STM32H7_QSPI_MAX_PAGE_BYTES       512u
#define STM32H7_QSPI_IRQ_CHUNK_BYTES      UINT32_C(65536)       /* Even: valid for Dual-Flash */
#define STM32H7_QSPI_POLL_CHUNK_BYTES     UINT32_C(4096)        /* Even: valid for Dual-Flash */
#define STM32H7_QSPI_PROBE_TIMEOUT_MS     UINT32_C(200)
#define STM32H7_QSPI_AUTOPOLL_INTERVAL    UINT32_C(0x0100)

/* Standard JEDEC Quad-SPI NOR opcodes */
#define QSPI_CMD_ENABLE_RESET             0x66u
#define QSPI_CMD_RESET_DEVICE             0x99u
#define QSPI_CMD_READ_JEDEC_ID            0x9Fu
#define QSPI_CMD_WRITE_ENABLE             0x06u
#define QSPI_CMD_WRITE_ENABLE_VSR         0x50u
#define QSPI_CMD_READ_SR1                 0x05u
#define QSPI_CMD_READ_SR2                 0x35u
#define QSPI_CMD_WRITE_SR2                0x31u
#define QSPI_CMD_QUAD_OUT_READ_3B         0x6Bu
#define QSPI_CMD_QUAD_IO_READ_3B          0xEBu
#define QSPI_CMD_QUAD_OUT_READ_4B         0x6Cu
#define QSPI_CMD_QUAD_IO_READ_4B          0xECu

#define QSPI_SR1_WIP                      0x01u
#define QSPI_SR2_QE                       0x02u

#define QSPI_RES(c)                       ((os_result){ (c), OS_DOMAIN_STORAGE, 0u, 0u })
#define QSPI_ERR(c, d)                    ((os_result){ (c), OS_DOMAIN_STORAGE, 0u, (uint32_t)(d) })

typedef struct stm32h7_qspi_flash_state
{
  os_mtd_backend                                backend;
  os_irq_listener                               irq_listener;
  const os_device_desc                         *dev;
  const struct stm32h7_qspi_flash_driver_config *cfg;
  os_mtd_port                                  *mtd_port;
  QSPI_HandleTypeDef                            hqspi;
  os_mtd_info                                   info;
  spinlock_t                                    lock;
  sem_t                                         xfer_sem;
  uint8_t                                       tx_page_buf[STM32H7_QSPI_MAX_PAGE_BYTES];
  uint32_t                                      rcc_bus_periph;
  IRQn_Type                                     attached_irqn;
  uint8_t                                       rcc_bus_group;
  volatile bool                                 xfer_done;
  volatile bool                                 xfer_error;
  volatile bool                                 abort_requested;
  bool                                          xip_active;
  bool                                          irq_attached;
  bool                                          sem_init;
  bool                                          probed;
} stm32h7_qspi_flash_state;

_Static_assert(sizeof(stm32h7_qspi_flash_state) <=
               sizeof(stm32h7_qspi_flash_priv_storage),
               "stm32h7_qspi_flash_priv_storage too small");
_Static_assert(_Alignof(stm32h7_qspi_flash_state) <=
               _Alignof(stm32h7_qspi_flash_priv_storage),
               "stm32h7_qspi_flash_priv_storage alignment insufficient");

static bool is_power_of_two_u32(uint32_t v)
{
  return v != 0u && (v & (v - 1u)) == 0u;
}

static uint8_t log2_pow2_u32(uint32_t v)
{
  uint8_t p = 0u;

  while (v > 1u)
    {
      v >>= 1u;
      p++;
    }

  return p;
}

static inline bool qspi_is_dual(
    const struct stm32h7_qspi_flash_driver_config *cfg)
{
  return cfg->flash_mode == STM32H7_QSPI_MODE_DUAL_FLASH;
}

static uint32_t qspi_map_cs_high_time(uint8_t cycles)
{
  switch (cycles)
    {
      case 1u:
        return QSPI_CS_HIGH_TIME_1_CYCLE;
      case 2u:
        return QSPI_CS_HIGH_TIME_2_CYCLE;
      case 3u:
        return QSPI_CS_HIGH_TIME_3_CYCLE;
      case 4u:
        return QSPI_CS_HIGH_TIME_4_CYCLE;
      case 5u:
        return QSPI_CS_HIGH_TIME_5_CYCLE;
      case 6u:
        return QSPI_CS_HIGH_TIME_6_CYCLE;
      case 7u:
        return QSPI_CS_HIGH_TIME_7_CYCLE;
      default:
        return QSPI_CS_HIGH_TIME_8_CYCLE;
    }
}

static uint32_t qspi_address_size(
    const struct stm32h7_qspi_flash_driver_config *cfg)
{
  return (cfg->address_size_bits == 24u) ?
         QSPI_ADDRESS_24_BITS : QSPI_ADDRESS_32_BITS;
}

static uint32_t deadline_to_hal_ms(os_deadline deadline, bool *out_expired)
{
  uint64_t now_ns;
  uint64_t rem_ms;

  if (deadline.monotonic_ns == UINT64_MAX)
    {
      *out_expired = false;
      return HAL_QSPI_TIMEOUT_DEFAULT_VALUE;
    }

  if (deadline.monotonic_ns == 0u)
    {
      *out_expired = true;
      return 0u;
    }

  now_ns = os_typed_now_ns();
  if (now_ns >= deadline.monotonic_ns)
    {
      *out_expired = true;
      return 0u;
    }

  *out_expired = false;
  rem_ms = (deadline.monotonic_ns - now_ns + UINT64_C(999999)) /
           UINT64_C(1000000);
  if (rem_ms == 0u)
    {
      return 1u;
    }

  if (rem_ms > (uint64_t)HAL_QSPI_TIMEOUT_DEFAULT_VALUE)
    {
      return HAL_QSPI_TIMEOUT_DEFAULT_VALUE;
    }

  return (uint32_t)rem_ms;
}

static void qspi_init_base_cmd(QSPI_CommandTypeDef *cmd, uint8_t opcode)
{
  memset(cmd, 0, sizeof(*cmd));
  cmd->Instruction        = opcode;
  cmd->InstructionMode    = QSPI_INSTRUCTION_1_LINE;
  cmd->AddressMode        = QSPI_ADDRESS_NONE;
  cmd->AddressSize        = QSPI_ADDRESS_32_BITS;
  cmd->AlternateByteMode  = QSPI_ALTERNATE_BYTES_NONE;
  cmd->AlternateBytesSize = QSPI_ALTERNATE_BYTES_8_BITS;
  cmd->DataMode           = QSPI_DATA_NONE;
  cmd->DummyCycles        = 0u;
  cmd->DdrMode            = QSPI_DDR_MODE_DISABLE;
  cmd->DdrHoldHalfCycle   = QSPI_DDR_HHC_ANALOG_DELAY;
  cmd->SIOOMode           = QSPI_SIOO_INST_EVERY_CMD;
}

static void qspi_build_quad_read_cmd(
    const struct stm32h7_qspi_flash_driver_config *cfg,
    QSPI_CommandTypeDef *cmd,
    uint32_t address,
    uint32_t nb_data)
{
  qspi_init_base_cmd(cmd, cfg->quad_read_cmd);
  cmd->Address     = address;
  cmd->AddressSize = qspi_address_size(cfg);
  cmd->DataMode    = QSPI_DATA_4_LINES;
  cmd->NbData      = nb_data;

  if (cfg->quad_read_cmd == QSPI_CMD_QUAD_IO_READ_4B ||
      cfg->quad_read_cmd == QSPI_CMD_QUAD_IO_READ_3B)
    {
      /* 0xEC / 0xEB (1-4-4): 4-line address + 1-byte Mode 0x00 (2 cycles) + dummy */
      cmd->AddressMode        = QSPI_ADDRESS_4_LINES;
      cmd->AlternateByteMode  = QSPI_ALTERNATE_BYTES_4_LINES;
      cmd->AlternateBytesSize = QSPI_ALTERNATE_BYTES_8_BITS;
      cmd->AlternateBytes     = 0x00u;
      cmd->DummyCycles        = cfg->quad_read_dummy >= 2u ?
                                (uint32_t)(cfg->quad_read_dummy - 2u) : 0u;
    }
  else
    {
      /* 0x6C / 0x6B (1-1-4): 1-line address + dummy cycles (default 8) */
      cmd->AddressMode       = QSPI_ADDRESS_1_LINE;
      cmd->AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
      cmd->DummyCycles       = cfg->quad_read_dummy;
    }
}

static void qspi_signal_complete(stm32h7_qspi_flash_state *st, bool is_error)
{
  irqstate_t flags;

  if (st == NULL || !st->sem_init)
    {
      return;
    }

  flags = spin_lock_irqsave(&st->lock);
  if (is_error)
    {
      st->xfer_error = true;
    }
  st->xfer_done = true;
  spin_unlock_irqrestore(&st->lock, flags);
  nxsem_post(&st->xfer_sem);
}

static void stm32h7_qspi_isr(os_irq_listener *self)
{
  stm32h7_qspi_flash_state *st =
      OS_CONTAINER_OF(self, stm32h7_qspi_flash_state, irq_listener);

  if (st->probed && st->hqspi.Instance != NULL)
    {
      HAL_QSPI_IRQHandler(&st->hqspi);
      /* ARM AN321 §4.2: drain posted QUADSPI FCR clears before IRQ exit. */
      __DSB();
    }
}

void HAL_QSPI_RxCpltCallback(QSPI_HandleTypeDef *hqspi)
{
  stm32h7_qspi_flash_state *st =
      OS_CONTAINER_OF(hqspi, stm32h7_qspi_flash_state, hqspi);
  qspi_signal_complete(st, false);
}

void HAL_QSPI_TxCpltCallback(QSPI_HandleTypeDef *hqspi)
{
  stm32h7_qspi_flash_state *st =
      OS_CONTAINER_OF(hqspi, stm32h7_qspi_flash_state, hqspi);
  qspi_signal_complete(st, false);
}

void HAL_QSPI_CmdCpltCallback(QSPI_HandleTypeDef *hqspi)
{
  stm32h7_qspi_flash_state *st =
      OS_CONTAINER_OF(hqspi, stm32h7_qspi_flash_state, hqspi);
  qspi_signal_complete(st, false);
}

void HAL_QSPI_StatusMatchCallback(QSPI_HandleTypeDef *hqspi)
{
  stm32h7_qspi_flash_state *st =
      OS_CONTAINER_OF(hqspi, stm32h7_qspi_flash_state, hqspi);
  qspi_signal_complete(st, false);
}

void HAL_QSPI_TimeOutCallback(QSPI_HandleTypeDef *hqspi)
{
  stm32h7_qspi_flash_state *st =
      OS_CONTAINER_OF(hqspi, stm32h7_qspi_flash_state, hqspi);
  qspi_signal_complete(st, true);
}

void HAL_QSPI_ErrorCallback(QSPI_HandleTypeDef *hqspi)
{
  stm32h7_qspi_flash_state *st =
      OS_CONTAINER_OF(hqspi, stm32h7_qspi_flash_state, hqspi);
  qspi_signal_complete(st, true);
}

void HAL_QSPI_AbortCpltCallback(QSPI_HandleTypeDef *hqspi)
{
  stm32h7_qspi_flash_state *st =
      OS_CONTAINER_OF(hqspi, stm32h7_qspi_flash_state, hqspi);
  qspi_signal_complete(st, true);
}

/* Unified 100% HAL/LL recovery helper addressing ST HAL_QSPI_Abort() limitations:
 *   1. Masks all QSPI interrupts first to prevent IRQ storms.
 *   2. Calls HAL_QSPI_Abort() when (State & 0x2U) != 0.
 *   3. Falls back to HAL_QSPI_DeInit() -> RCC pulse reset -> HAL_QSPI_Init() if
 *      HAL_QSPI_Abort() fails, State != READY (e.g. ERROR=0x04), or SR.BUSY stays 1.
 */
static __attribute__((noinline)) os_result qspi_recover_abort(
    stm32h7_qspi_flash_state *st)
{
  irqstate_t flags;
  HAL_StatusTypeDef abort_rc = HAL_OK;
  bool need_reset;

  flags = spin_lock_irqsave(&st->lock);
  __HAL_QSPI_DISABLE_IT(&st->hqspi,
                        QSPI_IT_TO | QSPI_IT_SM |
                        QSPI_IT_FT | QSPI_IT_TC | QSPI_IT_TE);
  __DSB();
  spin_unlock_irqrestore(&st->lock, flags);

  HAL_QSPI_SetTimeout(&st->hqspi, HAL_QSPI_TIMEOUT_DEFAULT_VALUE);
  if (((uint32_t)HAL_QSPI_GetState(&st->hqspi) & 0x2u) != 0u)
    {
      abort_rc = HAL_QSPI_Abort(&st->hqspi);
    }

  need_reset = (abort_rc != HAL_OK) ||
               (HAL_QSPI_GetState(&st->hqspi) != HAL_QSPI_STATE_READY) ||
               (__HAL_QSPI_GET_FLAG(&st->hqspi, QSPI_FLAG_BUSY) != RESET);
  if (need_reset)
    {
      (void)HAL_QSPI_DeInit(&st->hqspi);
      (void)stm32h7_ll_bus_clock_control(st->rcc_bus_group,
                                         st->rcc_bus_periph,
                                         true,
                                         true);
      if (HAL_QSPI_Init(&st->hqspi) != HAL_OK)
        {
          return QSPI_ERR(OS_IO_ERROR, 46u);
        }
    }

  __HAL_QSPI_CLEAR_FLAG(&st->hqspi,
                        QSPI_FLAG_TC | QSPI_FLAG_TE |
                        QSPI_FLAG_SM | QSPI_FLAG_TO);
  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result qspi_send_simple_cmd(
    stm32h7_qspi_flash_state *st,
    uint8_t opcode,
    uint32_t timeout_ms)
{
  QSPI_CommandTypeDef cmd;

  qspi_init_base_cmd(&cmd, opcode);
  if (HAL_QSPI_Command(&st->hqspi, &cmd, timeout_ms) != HAL_OK)
    {
      (void)qspi_recover_abort(st);
      return QSPI_ERR(OS_IO_ERROR, opcode);
    }

  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result qspi_read_reg(
    stm32h7_qspi_flash_state *st,
    uint8_t opcode,
    uint8_t *buf,
    uint32_t len,
    uint32_t timeout_ms)
{
  QSPI_CommandTypeDef cmd;

  qspi_init_base_cmd(&cmd, opcode);
  cmd.DataMode = QSPI_DATA_1_LINE;
  cmd.NbData   = len;

  if (HAL_QSPI_Command(&st->hqspi, &cmd, timeout_ms) != HAL_OK)
    {
      (void)qspi_recover_abort(st);
      return QSPI_ERR(OS_IO_ERROR, opcode);
    }

  if (HAL_QSPI_Receive(&st->hqspi, buf, timeout_ms) != HAL_OK)
    {
      (void)qspi_recover_abort(st);
      return QSPI_ERR(OS_IO_ERROR, opcode);
    }

  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result qspi_write_reg(
    stm32h7_qspi_flash_state *st,
    uint8_t opcode,
    uint8_t *buf,
    uint32_t len,
    uint32_t timeout_ms)
{
  QSPI_CommandTypeDef cmd;

  qspi_init_base_cmd(&cmd, opcode);
  cmd.DataMode = QSPI_DATA_1_LINE;
  cmd.NbData   = len;

  if (HAL_QSPI_Command(&st->hqspi, &cmd, timeout_ms) != HAL_OK)
    {
      (void)qspi_recover_abort(st);
      return QSPI_ERR(OS_IO_ERROR, opcode);
    }

  if (HAL_QSPI_Transmit(&st->hqspi, buf, timeout_ms) != HAL_OK)
    {
      (void)qspi_recover_abort(st);
      return QSPI_ERR(OS_IO_ERROR, opcode);
    }

  return OS_RESULT_OK;
}

/* Exit Memory-Mapped mode deterministically even when SR.BUSY == 0 (empty read),
 * where HAL_QSPI_Abort() leaves CCR.FMODE=11. Follow recovery with a 1/2-byte
 * RDSR1 (0x05) indirect read to overwrite CCR.FMODE cleanly and verify chips online.
 */
static __attribute__((noinline)) os_result qspi_leave_mem_mapped(
    stm32h7_qspi_flash_state *st)
{
  uint8_t sr1[2];
  uint32_t reg_len = qspi_is_dual(st->cfg) ? 2u : 1u;
  os_result res;

  res = qspi_recover_abort(st);
  if (res.code != OS_OK)
    {
      return res;
    }

  memset(sr1, 0, sizeof(sr1));
  return qspi_read_reg(st, QSPI_CMD_READ_SR1, sr1, reg_len,
                       STM32H7_QSPI_PROBE_TIMEOUT_MS);
}

static void qspi_prepare_irq_xfer(stm32h7_qspi_flash_state *st)
{
  irqstate_t flags;

  os_typed_sem_drain(&st->xfer_sem);
  flags = spin_lock_irqsave(&st->lock);
  st->xfer_done  = false;
  st->xfer_error = false;
  spin_unlock_irqrestore(&st->lock, flags);
}

static __attribute__((noinline)) os_result qspi_wait_irq_xfer(
    stm32h7_qspi_flash_state *st,
    os_deadline deadline)
{
  for (;;)
    {
      irqstate_t flags;
      bool done;
      bool err;
      bool aborted;
      os_result wres;

      flags = spin_lock_irqsave(&st->lock);
      done    = st->xfer_done;
      err     = st->xfer_error;
      aborted = st->abort_requested;
      spin_unlock_irqrestore(&st->lock, flags);

      if (done)
        {
          if (aborted)
            {
              (void)qspi_recover_abort(st);
              return QSPI_RES(OS_CANCELLED);
            }

          if (err)
            {
              uint32_t hal_err = st->hqspi.ErrorCode;
              (void)qspi_recover_abort(st);
              return QSPI_ERR(OS_IO_ERROR, hal_err);
            }

          return OS_RESULT_OK;
        }

      if (aborted)
        {
          (void)qspi_recover_abort(st);
          return QSPI_RES(OS_CANCELLED);
        }

      wres = os_typed_sem_wait_deadline(&st->xfer_sem, deadline,
                                        OS_DOMAIN_STORAGE);
      if (wres.code != OS_OK)
        {
          (void)qspi_recover_abort(st);
          return st->abort_requested ? QSPI_RES(OS_CANCELLED) : wres;
        }
    }
}

static __attribute__((noinline)) os_result qspi_wait_wip_clear_irq(
    stm32h7_qspi_flash_state *st,
    os_deadline deadline)
{
  QSPI_CommandTypeDef cmd;
  QSPI_AutoPollingTypeDef ap;
  bool is_dual = qspi_is_dual(st->cfg);
  bool expired = false;
  uint32_t hal_ms;

  if (st->abort_requested)
    {
      return QSPI_RES(OS_CANCELLED);
    }

  hal_ms = deadline_to_hal_ms(deadline, &expired);
  if (expired)
    {
      return QSPI_RES(OS_TIMEOUT);
    }

  HAL_QSPI_SetTimeout(&st->hqspi, hal_ms);

  qspi_init_base_cmd(&cmd, QSPI_CMD_READ_SR1);
  cmd.DataMode = QSPI_DATA_1_LINE;

  memset(&ap, 0, sizeof(ap));
  ap.Match           = 0x0000u;
  ap.Mask            = is_dual ? 0x0101u : 0x0001u;
  ap.Interval        = STM32H7_QSPI_AUTOPOLL_INTERVAL;
  ap.StatusBytesSize = is_dual ? 2u : 1u;
  ap.MatchMode       = QSPI_MATCH_MODE_AND;
  ap.AutomaticStop   = QSPI_AUTOMATIC_STOP_ENABLE;

  qspi_prepare_irq_xfer(st);
  if (HAL_QSPI_AutoPolling_IT(&st->hqspi, &cmd, &ap) != HAL_OK)
    {
      (void)qspi_recover_abort(st);
      HAL_QSPI_SetTimeout(&st->hqspi, HAL_QSPI_TIMEOUT_DEFAULT_VALUE);
      return QSPI_ERR(OS_IO_ERROR, 35u);
    }

  {
    os_result res = qspi_wait_irq_xfer(st, deadline);
    HAL_QSPI_SetTimeout(&st->hqspi, HAL_QSPI_TIMEOUT_DEFAULT_VALUE);
    return res;
  }
}

static __attribute__((noinline)) os_result qspi_wait_wip_clear(
    stm32h7_qspi_flash_state *st,
    os_deadline deadline)
{
  bool is_dual = qspi_is_dual(st->cfg);
  uint32_t reg_len = is_dual ? 2u : 1u;
  uint32_t polls = 0u;
  uint32_t backoff_us = 50u;

  /* In runtime IRQ mode (after probe NVIC attach/enable), use hardware
   * AutoPolling_IT for zero CPU busy-wait across multi-millisecond erases.
   * During probe() (NVIC not yet enabled) or OS_TRANSPORT_POLL, use
   * cooperative RDSR1 polling with exponential sleep backoff.
   */
  if (st->probed && st->cfg->transport_mode == OS_TRANSPORT_IRQ)
    {
      return qspi_wait_wip_clear_irq(st, deadline);
    }

  for (;;)
    {
      uint8_t sr1[2];
      bool expired = false;
      uint32_t hal_ms;
      os_result res;

      if (st->abort_requested)
        {
          return QSPI_RES(OS_CANCELLED);
        }

      hal_ms = deadline_to_hal_ms(deadline, &expired);
      if (expired)
        {
          return QSPI_RES(OS_TIMEOUT);
        }

      sr1[0] = QSPI_SR1_WIP;
      sr1[1] = QSPI_SR1_WIP;
      res = qspi_read_reg(st, QSPI_CMD_READ_SR1, sr1, reg_len, hal_ms);
      if (res.code != OS_OK)
        {
          return res;
        }

      if (stm32h7_qspi_sr_all_clear(is_dual, sr1, QSPI_SR1_WIP))
        {
          return OS_RESULT_OK;
        }

      if (st->abort_requested)
        {
          return QSPI_RES(OS_CANCELLED);
        }

      if (os_typed_deadline_expired(deadline))
        {
          return QSPI_RES(OS_TIMEOUT);
        }

      if (polls < 2u)
        {
          polls++;
          continue;
        }

      {
        uint32_t wait_us = backoff_us;
        if (deadline.monotonic_ns != UINT64_MAX)
          {
            uint64_t now_ns = os_typed_now_ns();
            if (now_ns >= deadline.monotonic_ns)
              {
                return QSPI_RES(OS_TIMEOUT);
              }

            uint64_t rem_us = (deadline.monotonic_ns - now_ns) / UINT64_C(1000);
            if (rem_us == 0u)
              {
                wait_us = 1u;
              }
            else if (rem_us < (uint64_t)wait_us)
              {
                wait_us = (uint32_t)rem_us;
              }
          }

        os_typed_sleep_us(wait_us);
        if (backoff_us < 1000u)
          {
            backoff_us *= 2u;
            if (backoff_us > 1000u)
              {
                backoff_us = 1000u;
              }
          }
      }
    }
}

static __attribute__((noinline)) os_result qspi_read_hw_block(
    stm32h7_qspi_flash_state *st,
    uint32_t hw_addr,
    uint8_t *dst,
    uint32_t hw_len,
    os_deadline deadline)
{
  QSPI_CommandTypeDef cmd;
  bool expired = false;
  uint32_t hal_ms;

  if (st->abort_requested)
    {
      return QSPI_RES(OS_CANCELLED);
    }

  hal_ms = deadline_to_hal_ms(deadline, &expired);
  if (expired)
    {
      return QSPI_RES(OS_TIMEOUT);
    }

  qspi_build_quad_read_cmd(st->cfg, &cmd, hw_addr, hw_len);
  if (HAL_QSPI_Command(&st->hqspi, &cmd, hal_ms) != HAL_OK)
    {
      (void)qspi_recover_abort(st);
      return QSPI_ERR(OS_IO_ERROR, 10u);
    }

  if (st->cfg->transport_mode == OS_TRANSPORT_IRQ)
    {
      qspi_prepare_irq_xfer(st);
      if (HAL_QSPI_Receive_IT(&st->hqspi, dst) != HAL_OK)
        {
          (void)qspi_recover_abort(st);
          return QSPI_ERR(OS_IO_ERROR, 11u);
        }

      return qspi_wait_irq_xfer(st, deadline);
    }

  if (HAL_QSPI_Receive(&st->hqspi, dst, hal_ms) != HAL_OK)
    {
      uint32_t err = st->hqspi.ErrorCode;
      (void)qspi_recover_abort(st);
      return (err & HAL_QSPI_ERROR_TIMEOUT) != 0u ?
             QSPI_RES(OS_TIMEOUT) : QSPI_ERR(OS_IO_ERROR, 12u);
    }

  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result qspi_program_hw_page(
    stm32h7_qspi_flash_state *st,
    uint32_t hw_addr,
    uint32_t hw_len,
    os_deadline deadline)
{
  QSPI_CommandTypeDef cmd;
  bool expired = false;
  uint32_t hal_ms;
  os_result res;

  hal_ms = deadline_to_hal_ms(deadline, &expired);
  if (expired)
    {
      return QSPI_RES(OS_TIMEOUT);
    }

  res = qspi_send_simple_cmd(st, QSPI_CMD_WRITE_ENABLE, hal_ms);
  if (res.code != OS_OK)
    {
      return res;
    }

  qspi_init_base_cmd(&cmd, st->cfg->quad_prog_cmd);
  cmd.AddressMode = QSPI_ADDRESS_1_LINE;
  cmd.AddressSize = qspi_address_size(st->cfg);
  cmd.Address     = hw_addr;
  cmd.DataMode    = QSPI_DATA_4_LINES;
  cmd.NbData      = hw_len;

  if (HAL_QSPI_Command(&st->hqspi, &cmd, hal_ms) != HAL_OK)
    {
      (void)qspi_recover_abort(st);
      return QSPI_ERR(OS_IO_ERROR, 20u);
    }

  if (st->cfg->transport_mode == OS_TRANSPORT_IRQ)
    {
      qspi_prepare_irq_xfer(st);
      if (HAL_QSPI_Transmit_IT(&st->hqspi, st->tx_page_buf) != HAL_OK)
        {
          (void)qspi_recover_abort(st);
          return QSPI_ERR(OS_IO_ERROR, 21u);
        }

      res = qspi_wait_irq_xfer(st, deadline);
      if (res.code != OS_OK)
        {
          return res;
        }
    }
  else
    {
      if (HAL_QSPI_Transmit(&st->hqspi, st->tx_page_buf, hal_ms) != HAL_OK)
        {
          uint32_t err = st->hqspi.ErrorCode;
          (void)qspi_recover_abort(st);
          return (err & HAL_QSPI_ERROR_TIMEOUT) != 0u ?
                 QSPI_RES(OS_TIMEOUT) : QSPI_ERR(OS_IO_ERROR, 22u);
        }
    }

  return qspi_wait_wip_clear(st, deadline);
}

static os_result stm32h7_qspi_open(os_mtd_backend *hw)
{
  stm32h7_qspi_flash_state *st =
      OS_CONTAINER_OF(hw, stm32h7_qspi_flash_state, backend);

  if (!st->probed)
    {
      return QSPI_RES(OS_UNAVAILABLE);
    }

  st->abort_requested = false;
  return OS_RESULT_OK;
}

static void stm32h7_qspi_close(os_mtd_backend *hw)
{
  stm32h7_qspi_flash_state *st =
      OS_CONTAINER_OF(hw, stm32h7_qspi_flash_state, backend);

  st->abort_requested = false;
}

static void stm32h7_qspi_abort(os_mtd_backend *hw)
{
  stm32h7_qspi_flash_state *st =
      OS_CONTAINER_OF(hw, stm32h7_qspi_flash_state, backend);
  irqstate_t flags;
  bool in_xip;

  /* Safety invariant: NEVER touch QUADSPI or set abort_requested while XIP MPU R12 is active */
  flags = spin_lock_irqsave(&st->lock);
  in_xip = st->xip_active;
  if (!in_xip)
    {
      st->abort_requested = true;
    }
  spin_unlock_irqrestore(&st->lock, flags);

  if (in_xip)
    {
      return;
    }

  if (st->cfg != NULL &&
      st->cfg->transport_mode == OS_TRANSPORT_IRQ &&
      st->sem_init)
    {
      nxsem_post(&st->xfer_sem);
    }
}

static os_result stm32h7_qspi_get_info(os_mtd_backend *hw, os_mtd_info *out)
{
  stm32h7_qspi_flash_state *st =
      OS_CONTAINER_OF(hw, stm32h7_qspi_flash_state, backend);

  if (out == NULL)
    {
      return QSPI_RES(OS_INVALID_ARGUMENT);
    }

  *out = st->info;
  return OS_RESULT_OK;
}

static os_result stm32h7_qspi_read(os_mtd_backend *hw,
                                   uint64_t offset,
                                   uint8_t *buf,
                                   uint32_t len,
                                   os_deadline deadline)
{
  stm32h7_qspi_flash_state *st =
      OS_CONTAINER_OF(hw, stm32h7_qspi_flash_state, backend);
  stm32h7_qspi_read_plan plan;
  uint32_t max_chunk;
  uint32_t out_pos = 0u;
  uint32_t mid_done = 0u;
  os_result res;

  if (!st->probed || st->cfg == NULL)
    {
      return QSPI_RES(OS_UNAVAILABLE);
    }

  if (st->xip_active)
    {
      return QSPI_RES(OS_BUSY);
    }

  if (len == 0u)
    {
      return OS_RESULT_OK;
    }

  if (buf == NULL || offset >= (uint64_t)st->cfg->total_bytes ||
      (uint64_t)len > (uint64_t)st->cfg->total_bytes - offset)
    {
      return QSPI_RES(OS_INVALID_ARGUMENT);
    }

  if (!stm32h7_qspi_plan_read_split(qspi_is_dual(st->cfg),
                                    st->cfg->total_bytes,
                                    (uint32_t)offset,
                                    len,
                                    &plan))
    {
      return QSPI_RES(OS_INVALID_ARGUMENT);
    }

  if (plan.has_head)
    {
      uint8_t pair[2];

      res = qspi_read_hw_block(st, plan.head_hw_addr, pair, 2u, deadline);
      if (res.code != OS_OK)
        {
          return res;
        }

      buf[out_pos++] = pair[1];
    }

  max_chunk = (st->cfg->transport_mode == OS_TRANSPORT_IRQ) ?
              STM32H7_QSPI_IRQ_CHUNK_BYTES : STM32H7_QSPI_POLL_CHUNK_BYTES;

  while (mid_done < plan.mid_len)
    {
      uint32_t chunk = plan.mid_len - mid_done;

      if (chunk > max_chunk)
        {
          chunk = max_chunk;
        }

      res = qspi_read_hw_block(st,
                               plan.mid_addr + mid_done,
                               buf + out_pos,
                               chunk,
                               deadline);
      if (res.code != OS_OK)
        {
          return res;
        }

      mid_done += chunk;
      out_pos  += chunk;
    }

  if (plan.has_tail)
    {
      uint8_t pair[2];

      res = qspi_read_hw_block(st, plan.tail_hw_addr, pair, 2u, deadline);
      if (res.code != OS_OK)
        {
          return res;
        }

      buf[out_pos++] = pair[0];
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_qspi_write(os_mtd_backend *hw,
                                    uint64_t offset,
                                    const uint8_t *buf,
                                    uint32_t len,
                                    os_deadline deadline)
{
  stm32h7_qspi_flash_state *st =
      OS_CONTAINER_OF(hw, stm32h7_qspi_flash_state, backend);
  bool is_dual;
  uint32_t done = 0u;

  if (!st->probed || st->cfg == NULL)
    {
      return QSPI_RES(OS_UNAVAILABLE);
    }

  if (st->xip_active)
    {
      return QSPI_RES(OS_BUSY);
    }

  if (len == 0u)
    {
      return OS_RESULT_OK;
    }

  if (buf == NULL || offset >= (uint64_t)st->cfg->total_bytes ||
      (uint64_t)len > (uint64_t)st->cfg->total_bytes - offset)
    {
      return QSPI_RES(OS_INVALID_ARGUMENT);
    }

  is_dual = qspi_is_dual(st->cfg);

  while (done < len)
    {
      stm32h7_qspi_write_plan plan;
      os_result res;

      if (st->abort_requested)
        {
          return QSPI_RES(OS_CANCELLED);
        }

      if (!stm32h7_qspi_plan_write_page(is_dual,
                                        st->cfg->total_bytes,
                                        st->cfg->page_size,
                                        (uint32_t)(offset + done),
                                        len - done,
                                        &plan))
        {
          return QSPI_RES(OS_INVALID_ARGUMENT);
        }

      /* Non-ECC NOR 0xFF lossless padding in per-instance scratch buffer
       * (zero task-stack overhead, preserves caller constness).
       */
      if (plan.lead_pad != 0u)
        {
          st->tx_page_buf[0] = 0xFFu;
        }

      memcpy(st->tx_page_buf + plan.lead_pad, buf + done, plan.chunk_len);

      if (plan.trail_pad != 0u)
        {
          st->tx_page_buf[plan.lead_pad + plan.chunk_len] = 0xFFu;
        }

      res = qspi_program_hw_page(st, plan.hw_addr, plan.hw_len, deadline);
      if (res.code != OS_OK)
        {
          return res;
        }

      done += plan.chunk_len;
    }

  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result qspi_erase_unit(
    stm32h7_qspi_flash_state *st,
    uint8_t opcode,
    uint32_t addr,
    os_deadline deadline)
{
  QSPI_CommandTypeDef cmd;
  bool expired = false;
  uint32_t hal_ms;
  os_result res;

  hal_ms = deadline_to_hal_ms(deadline, &expired);
  if (expired)
    {
      return QSPI_RES(OS_TIMEOUT);
    }

  res = qspi_send_simple_cmd(st, QSPI_CMD_WRITE_ENABLE, hal_ms);
  if (res.code != OS_OK)
    {
      return res;
    }

  qspi_init_base_cmd(&cmd, opcode);
  cmd.AddressMode = QSPI_ADDRESS_1_LINE;
  cmd.AddressSize = qspi_address_size(st->cfg);
  cmd.Address     = addr;
  cmd.DataMode    = QSPI_DATA_NONE;

  if (HAL_QSPI_Command(&st->hqspi, &cmd, hal_ms) != HAL_OK)
    {
      (void)qspi_recover_abort(st);
      return QSPI_ERR(OS_IO_ERROR, 30u);
    }

  return qspi_wait_wip_clear(st, deadline);
}

static os_result stm32h7_qspi_erase(os_mtd_backend *hw,
                                    uint64_t offset,
                                    uint64_t len,
                                    os_deadline deadline)
{
  stm32h7_qspi_flash_state *st =
      OS_CONTAINER_OF(hw, stm32h7_qspi_flash_state, backend);
  uint32_t erase_size;
  uint32_t block_size;
  uint64_t pos;
  uint64_t remaining;

  if (!st->probed || st->cfg == NULL)
    {
      return QSPI_RES(OS_UNAVAILABLE);
    }

  if (st->xip_active)
    {
      return QSPI_RES(OS_BUSY);
    }

  if (len == 0u)
    {
      return OS_RESULT_OK;
    }

  erase_size = st->cfg->erase_size;
  block_size = st->cfg->block_erase_size;
  if (offset >= (uint64_t)st->cfg->total_bytes ||
      len > (uint64_t)st->cfg->total_bytes - offset ||
      (offset % erase_size) != 0u ||
      (len % erase_size) != 0u)
    {
      return QSPI_RES(OS_ALIGNMENT_ERROR);
    }

  pos       = offset;
  remaining = len;

  while (remaining > 0u)
    {
      bool use_block = (block_size > 0u) &&
                       (st->cfg->block_erase_cmd != 0u) &&
                       ((pos % block_size) == 0u) &&
                       (remaining >= (uint64_t)block_size);
      uint8_t opcode = use_block ? st->cfg->block_erase_cmd :
                                   st->cfg->sector_erase_cmd;
      uint32_t step = use_block ? block_size : erase_size;
      os_result res;

      if (st->abort_requested)
        {
          return QSPI_RES(OS_CANCELLED);
        }

      res = qspi_erase_unit(st, opcode, (uint32_t)pos, deadline);
      if (res.code != OS_OK)
        {
          return res;
        }

      pos       += step;
      remaining -= step;
    }

  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result qspi_enter_hw_mem_mapped(
    stm32h7_qspi_flash_state *st,
    uint32_t hal_ms)
{
  QSPI_CommandTypeDef cmd;
  QSPI_MemoryMappedTypeDef mm_cfg;

  HAL_QSPI_SetTimeout(&st->hqspi, hal_ms);
  qspi_build_quad_read_cmd(st->cfg, &cmd, 0u, 0u);

  memset(&mm_cfg, 0, sizeof(mm_cfg));
  mm_cfg.TimeOutActivation = QSPI_TIMEOUT_COUNTER_DISABLE;
  mm_cfg.TimeOutPeriod     = 0u;

  if (HAL_QSPI_MemoryMapped(&st->hqspi, &cmd, &mm_cfg) != HAL_OK)
    {
      (void)qspi_recover_abort(st);
      HAL_QSPI_SetTimeout(&st->hqspi, HAL_QSPI_TIMEOUT_DEFAULT_VALUE);
      return QSPI_ERR(OS_IO_ERROR, 42u);
    }

  HAL_QSPI_SetTimeout(&st->hqspi, HAL_QSPI_TIMEOUT_DEFAULT_VALUE);
  return OS_RESULT_OK;
}

static os_result stm32h7_qspi_xip_enter(os_mtd_backend *hw,
                                        os_mtd_xip_view *out,
                                        os_deadline deadline)
{
  stm32h7_qspi_flash_state *st =
      OS_CONTAINER_OF(hw, stm32h7_qspi_flash_state, backend);
  bool expired = false;
  uint32_t hal_ms;
  uint8_t xip_access;
  irqstate_t flags;
  os_result res;

  if (!st->probed || st->cfg == NULL)
    {
      return QSPI_RES(OS_UNAVAILABLE);
    }

  if (out == NULL)
    {
      return QSPI_RES(OS_INVALID_ARGUMENT);
    }

  if (st->xip_active)
    {
      return QSPI_RES(OS_BUSY);
    }

  /* 1. Confirm Flash SR1.WIP == 0 (on both banks in Dual-Flash); RDSR1 has
   *    AddressMode == NONE, which also clears QUADSPI_AR == 0 (ES0392 guard).
   */
  res = qspi_wait_wip_clear(st, deadline);
  if (res.code != OS_OK)
    {
      return res;
    }

  hal_ms = deadline_to_hal_ms(deadline, &expired);
  if (expired)
    {
      return QSPI_RES(OS_TIMEOUT);
    }

  /* 2. Switch QUADSPI controller into Memory-Mapped read-only mode */
  res = qspi_enter_hw_mem_mapped(st, hal_ms);
  if (res.code != OS_OK)
    {
      return res;
    }

  /* 3. Invalidate stale L1 D-Cache & I-Cache BEFORE exposing MPU Region 12 */
  up_invalidate_dcache(st->cfg->xip_base,
                       st->cfg->xip_base + (uintptr_t)st->cfg->total_bytes);
  up_invalidate_icache_all();
  __DSB();
  __ISB();

  /* 4. Enable MPU Region 12 (RO + WT + optional Exec) */
  res = stm32h7_mpu_config_external_flash(st->cfg->mpu_region,
                                          (uint32_t)st->cfg->xip_base,
                                          st->cfg->total_bytes,
                                          st->cfg->allow_xip_execute);
  if (res.code != OS_OK)
    {
      (void)qspi_leave_mem_mapped(st);
      return res;
    }

  /* 5. In-place refresh of QUADSPI memory window policy */
  xip_access = (uint8_t)(OS_MEMORY_ACCESS_READ |
                         (st->cfg->allow_xip_execute ?
                          OS_MEMORY_ACCESS_EXECUTE : 0u));
  res = stm32h7_memory_refresh_window(st->cfg->xip_base,
                                      (size_t)st->cfg->total_bytes,
                                      xip_access);
  if (res.code != OS_OK)
    {
      /* Full rollback in strict XIP-exit order (disable MPU R12 BEFORE leaving MM!) */
      stm32h7_mpu_disable_region(st->cfg->mpu_region);
      __DSB();
      __ISB();
      (void)stm32h7_memory_refresh_window(st->cfg->xip_base,
                                          (size_t)st->cfg->total_bytes,
                                          (uint8_t)OS_MEMORY_ACCESS_NONE);
      up_invalidate_dcache(st->cfg->xip_base,
                           st->cfg->xip_base + (uintptr_t)st->cfg->total_bytes);
      up_invalidate_icache_all();
      __DSB();
      __ISB();
      (void)qspi_leave_mem_mapped(st);
      return res;
    }

  flags = spin_lock_irqsave(&st->lock);
  st->xip_active = true;
  spin_unlock_irqrestore(&st->lock, flags);

  out->base       = (const uint8_t *)st->cfg->xip_base;
  out->bus_addr   = st->cfg->xip_base;
  out->size_bytes = (uint64_t)st->cfg->total_bytes;
  out->executable = st->cfg->allow_xip_execute;
  return OS_RESULT_OK;
}

static os_result stm32h7_qspi_xip_exit(os_mtd_backend *hw)
{
  stm32h7_qspi_flash_state *st =
      OS_CONTAINER_OF(hw, stm32h7_qspi_flash_state, backend);
  os_result res;
  irqstate_t flags;

  if (!st->probed || st->cfg == NULL)
    {
      return QSPI_RES(OS_UNAVAILABLE);
    }

  if (!st->xip_active)
    {
      return OS_RESULT_OK;
    }

  /* 1. MANDATORY FIRST: Disable MPU Region 12 (fall back to R0 NO_ACCESS+XN)
   *    before aborting QUADSPI to prevent Cortex-M7 speculative BusFault!
   */
  stm32h7_mpu_disable_region(st->cfg->mpu_region);
  __DSB();
  __ISB();

  /* 2. In-place refresh of QUADSPI window back to OS_MEMORY_ACCESS_NONE */
  (void)stm32h7_memory_refresh_window(st->cfg->xip_base,
                                      (size_t)st->cfg->total_bytes,
                                      (uint8_t)OS_MEMORY_ACCESS_NONE);

  /* 3. Invalidate cached XIP lines before leaving memory-mapped mode */
  up_invalidate_dcache(st->cfg->xip_base,
                       st->cfg->xip_base + (uintptr_t)st->cfg->total_bytes);
  up_invalidate_icache_all();
  __DSB();
  __ISB();

  /* 4. Recover/abort and issue RDSR1 to guarantee CCR.FMODE leaves MM mode */
  res = qspi_leave_mem_mapped(st);
  if (res.code == OS_OK)
    {
      flags = spin_lock_irqsave(&st->lock);
      st->xip_active = false;
      spin_unlock_irqrestore(&st->lock, flags);
      return OS_RESULT_OK;
    }

  return QSPI_ERR(OS_IO_ERROR, 45u);
}

static const os_mtd_backend_ops g_stm32h7_qspi_mtd_ops =
{
  .open      = stm32h7_qspi_open,
  .close     = stm32h7_qspi_close,
  .abort     = stm32h7_qspi_abort,
  .get_info  = stm32h7_qspi_get_info,
  .read      = stm32h7_qspi_read,
  .write     = stm32h7_qspi_write,
  .erase     = stm32h7_qspi_erase,
  .xip_enter = stm32h7_qspi_xip_enter,
  .xip_exit  = stm32h7_qspi_xip_exit
};

static bool validate_qspi_instance_binding(
    const struct stm32h7_qspi_flash_driver_config *cfg)
{
  const QUADSPI_TypeDef *inst = (const QUADSPI_TypeDef *)cfg->reg_base;

#if defined(QUADSPI)
  if (inst == QUADSPI)
    {
      return cfg->mpu_region == MPU_REGION_NUMBER12 &&
             (IRQn_Type)cfg->irqn == QUADSPI_IRQn;
    }
#endif

  (void)inst;
  return false;
}

static os_result validate_hw_config(
    const struct stm32h7_qspi_flash_driver_config *cfg)
{
  bool is_dual;
  uint32_t min_bytes;
  uint32_t min_erase;
  uint32_t per_chip_bytes;
  os_result mpu_res;

  if (cfg == NULL)
    {
      return QSPI_ERR(OS_INVALID_ARGUMENT, 1u);
    }

  if (!validate_qspi_instance_binding(cfg) || cfg->xip_base == 0u)
    {
      return QSPI_ERR(OS_INVALID_ARGUMENT, 2u);
    }

  if (cfg->flash_mode > STM32H7_QSPI_MODE_DUAL_FLASH)
    {
      return QSPI_ERR(OS_INVALID_ARGUMENT, 18u);
    }

  is_dual   = qspi_is_dual(cfg);
  min_bytes = is_dual ? (STM32H7_QSPI_MIN_BYTES * 2u) : STM32H7_QSPI_MIN_BYTES;
  min_erase = is_dual ? 8192u : 4096u;

  if (!is_power_of_two_u32(cfg->total_bytes) ||
      cfg->total_bytes < min_bytes ||
      cfg->total_bytes > STM32H7_QSPI_MAX_BYTES)
    {
      return QSPI_ERR(OS_INVALID_ARGUMENT, 3u);
    }

  mpu_res = stm32h7_mpu_validate_external_flash(cfg->mpu_region,
                                                (uint32_t)cfg->xip_base,
                                                cfg->total_bytes);
  if (mpu_res.code != OS_OK)
    {
      return QSPI_ERR(mpu_res.code, 19u);
    }

  if (cfg->fsize_reg != log2_pow2_u32(cfg->total_bytes) ||
      cfg->fsize_reg < 20u ||
      cfg->fsize_reg > 27u)
    {
      return QSPI_ERR(OS_INVALID_ARGUMENT, 4u);
    }

  if (cfg->erase_size < min_erase ||
      !is_power_of_two_u32(cfg->erase_size) ||
      (cfg->total_bytes % cfg->erase_size) != 0u)
    {
      return QSPI_ERR(OS_INVALID_ARGUMENT, 5u);
    }

  if (cfg->page_size < (is_dual ? 2u : 1u) ||
      !is_power_of_two_u32(cfg->page_size) ||
      cfg->page_size > cfg->erase_size ||
      cfg->page_size > STM32H7_QSPI_MAX_PAGE_BYTES)
    {
      return QSPI_ERR(OS_INVALID_ARGUMENT, 6u);
    }

  if (cfg->block_erase_size != 0u)
    {
      if (!is_power_of_two_u32(cfg->block_erase_size) ||
          cfg->block_erase_size < cfg->erase_size ||
          (cfg->total_bytes % cfg->block_erase_size) != 0u ||
          cfg->block_erase_cmd == 0u)
        {
          return QSPI_ERR(OS_INVALID_ARGUMENT, 7u);
        }
    }

  if (cfg->clock_divider < 1u || cfg->clock_divider > 256u)
    {
      return QSPI_ERR(OS_INVALID_ARGUMENT, 8u);
    }

  if (cfg->cs_high_time_cycles < 1u || cfg->cs_high_time_cycles > 8u)
    {
      return QSPI_ERR(OS_INVALID_ARGUMENT, 22u);
    }

  per_chip_bytes = is_dual ? (cfg->total_bytes / 2u) : cfg->total_bytes;

  if (cfg->quad_read_cmd == QSPI_CMD_QUAD_OUT_READ_4B ||
      cfg->quad_read_cmd == QSPI_CMD_QUAD_IO_READ_4B)
    {
      if (cfg->address_size_bits != 32u)
        {
          return QSPI_ERR(OS_INVALID_ARGUMENT, 9u);
        }
    }
  else if (cfg->quad_read_cmd == QSPI_CMD_QUAD_OUT_READ_3B ||
           cfg->quad_read_cmd == QSPI_CMD_QUAD_IO_READ_3B)
    {
      if (cfg->address_size_bits != 24u ||
          per_chip_bytes > STM32H7_QSPI_MAX_24BIT_CHIP_BYTES)
        {
          return QSPI_ERR(OS_INVALID_ARGUMENT, 9u);
        }
    }
  else
    {
      return QSPI_ERR(OS_INVALID_ARGUMENT, 9u);
    }

  if (cfg->quad_read_cmd == QSPI_CMD_QUAD_IO_READ_4B ||
      cfg->quad_read_cmd == QSPI_CMD_QUAD_IO_READ_3B)
    {
      if (cfg->quad_read_dummy < 2u || cfg->quad_read_dummy > 31u)
        {
          return QSPI_ERR(OS_INVALID_ARGUMENT, 10u);
        }
    }
  else if (cfg->quad_read_dummy > 31u)
    {
      return QSPI_ERR(OS_INVALID_ARGUMENT, 10u);
    }

  if (cfg->quad_prog_cmd == 0u || cfg->sector_erase_cmd == 0u)
    {
      return QSPI_ERR(OS_INVALID_ARGUMENT, 10u);
    }

  if (cfg->transport_mode != OS_TRANSPORT_POLL &&
      cfg->transport_mode != OS_TRANSPORT_IRQ)
    {
      return QSPI_ERR(OS_INVALID_ARGUMENT, 11u);
    }

  if (cfg->expected_jedec_id == 0u ||
      (cfg->expected_jedec_id & UINT32_C(0xFF000000)) != 0u)
    {
      return QSPI_ERR(OS_INVALID_ARGUMENT, 12u);
    }

  return OS_RESULT_OK;
}

static void qspi_probe_rollback(stm32h7_qspi_flash_state *st)
{
  if (st->irq_attached)
    {
      stm32h7_irq_detach(st->attached_irqn);
      st->irq_attached = false;
    }

  if (st->hqspi.Instance != NULL)
    {
      (void)HAL_QSPI_DeInit(&st->hqspi);
    }

  if (st->sem_init)
    {
      nxsem_destroy(&st->xfer_sem);
      st->sem_init = false;
    }

  memset(st, 0, sizeof(*st));
}

static __attribute__((noinline)) os_result qspi_enable_quad_mode(
    stm32h7_qspi_flash_state *st)
{
  bool is_dual = qspi_is_dual(st->cfg);
  uint32_t reg_len = is_dual ? 2u : 1u;
  uint8_t sr2[2];
  uint8_t wval[2];
  uint8_t verify_sr2[2];
  os_result res;

  memset(sr2, 0, sizeof(sr2));
  res = qspi_read_reg(st, QSPI_CMD_READ_SR2, sr2, reg_len,
                      STM32H7_QSPI_PROBE_TIMEOUT_MS);
  if (res.code != OS_OK)
    {
      return res;
    }

  if (stm32h7_qspi_sr_all_set(is_dual, sr2, QSPI_SR2_QE))
    {
      return OS_RESULT_OK;
    }

  /* Prefer volatile QE write (0x50 + 0x31): zero NV wear & zero t_W delay.
   * Always write reg_len (2 bytes in Dual-Flash, preserving each die's other SR2 bits).
   */
  if (st->cfg->volatile_qe_write)
    {
      wval[0] = (uint8_t)(sr2[0] | QSPI_SR2_QE);
      wval[1] = (uint8_t)(sr2[1] | QSPI_SR2_QE);

      res = qspi_send_simple_cmd(st, QSPI_CMD_WRITE_ENABLE_VSR,
                                 STM32H7_QSPI_PROBE_TIMEOUT_MS);
      if (res.code == OS_OK)
        {
          res = qspi_write_reg(st, QSPI_CMD_WRITE_SR2, wval, reg_len,
                               STM32H7_QSPI_PROBE_TIMEOUT_MS);
        }

      if (res.code == OS_OK)
        {
          memset(verify_sr2, 0, sizeof(verify_sr2));
          res = qspi_read_reg(st, QSPI_CMD_READ_SR2, verify_sr2, reg_len,
                              STM32H7_QSPI_PROBE_TIMEOUT_MS);
          if (res.code == OS_OK &&
              stm32h7_qspi_sr_all_set(is_dual, verify_sr2, QSPI_SR2_QE))
            {
              return OS_RESULT_OK;
            }
        }
    }

  /* Fallback to non-volatile WREN (0x06) + Write SR2 (0x31) + wait WIP == 0 */
  wval[0] = (uint8_t)(sr2[0] | QSPI_SR2_QE);
  wval[1] = (uint8_t)(sr2[1] | QSPI_SR2_QE);

  res = qspi_send_simple_cmd(st, QSPI_CMD_WRITE_ENABLE,
                             STM32H7_QSPI_PROBE_TIMEOUT_MS);
  if (res.code != OS_OK)
    {
      return res;
    }

  res = qspi_write_reg(st, QSPI_CMD_WRITE_SR2, wval, reg_len,
                       STM32H7_QSPI_PROBE_TIMEOUT_MS);
  if (res.code != OS_OK)
    {
      return res;
    }

  res = qspi_wait_wip_clear(st, OS_DEADLINE_MS(200));
  if (res.code != OS_OK)
    {
      return res;
    }

  res = qspi_read_reg(st, QSPI_CMD_READ_SR2, sr2, reg_len,
                      STM32H7_QSPI_PROBE_TIMEOUT_MS);
  if (res.code != OS_OK)
    {
      return res;
    }

  if (!stm32h7_qspi_sr_all_set(is_dual, sr2, QSPI_SR2_QE))
    {
      return QSPI_ERR(OS_IO_ERROR, 53u);
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_qspi_flash_probe(
    const os_device_desc *dev,
    const struct stm32h7_qspi_flash_driver_config *cfg)
{
  stm32h7_qspi_flash_state *st;
  const struct stm32h7_rcc_config *rcc_cfg;
  uint64_t qspi_ker_hz = 0u;
  uint8_t jedec_raw[6];
  uint32_t jedec_b1 = 0u;
  uint32_t jedec_b2 = 0u;
  bool is_dual;
  os_result res;

  if (dev == NULL)
    {
      return QSPI_ERR(OS_INVALID_ARGUMENT, 0u);
    }

  if (dev->drv_priv == 0u)
    {
      return QSPI_RES(OS_UNAVAILABLE);
    }

  st = (stm32h7_qspi_flash_state *)dev->drv_priv;
  if (st->probed)
    {
      return QSPI_RES(OS_ALREADY_EXISTS);
    }

  OS_TRY(validate_hw_config(cfg));

  rcc_cfg = stm32h7_find_rcc_config(dev);
  if (rcc_cfg == NULL ||
      rcc_cfg->bus_group == 0u ||
      rcc_cfg->ll_bus_periph == 0u)
    {
      syslog(LOG_ERR, "stm32h7_qspi_flash: missing RCC clock resource\n");
      return QSPI_ERR(OS_CONFIG_CONFLICT, 23u);
    }

  res = os_device_clock_rate_hz(dev, 0u, &qspi_ker_hz);
  if (res.code != OS_OK || qspi_ker_hz == 0u)
    {
      syslog(LOG_ERR,
             "stm32h7_qspi_flash: failed to query QSPI kernel clock (code=%u)\n",
             (unsigned int)res.code);
      return QSPI_ERR(OS_CONFIG_CONFLICT, 13u);
    }

  memset(st, 0, sizeof(*st));
  st->backend.ops         = &g_stm32h7_qspi_mtd_ops;
  st->irq_listener.on_irq = stm32h7_qspi_isr;
  st->dev                 = dev;
  st->cfg                 = cfg;
  st->lock                = SP_UNLOCKED;
  st->rcc_bus_group       = (uint8_t)rcc_cfg->bus_group;
  st->rcc_bus_periph      = rcc_cfg->ll_bus_periph;

  if (nxsem_init(&st->xfer_sem, 0, 0) < 0)
    {
      memset(st, 0, sizeof(*st));
      return QSPI_ERR(OS_UNAVAILABLE, 14u);
    }
  (void)nxsem_set_protocol(&st->xfer_sem, SEM_PRIO_NONE);
  st->sem_init = true;

  is_dual = qspi_is_dual(cfg);

  /* 1. Pulse-reset QUADSPI peripheral via cached RCC resource (clears warm-reset
   *    busy state) and enable shared I/O compensation for 100 MHz SDR signals.
   */
  (void)stm32h7_ll_bus_clock_control(st->rcc_bus_group,
                                     st->rcc_bus_periph,
                                     true,
                                     true);
  stm32h7_enable_io_compensation();

  /* 2. Initialize QUADSPI controller via ST HAL (ClockPrescaler = divider - 1) */
  st->hqspi.Instance                = (QUADSPI_TypeDef *)cfg->reg_base;
  st->hqspi.hmdma                   = NULL;
  st->hqspi.Init.ClockPrescaler     = cfg->clock_divider - 1u;
  st->hqspi.Init.FifoThreshold      = 4u;
  st->hqspi.Init.SampleShifting     = cfg->sample_shift_half ?
      QSPI_SAMPLE_SHIFTING_HALFCYCLE : QSPI_SAMPLE_SHIFTING_NONE;
  st->hqspi.Init.FlashSize          = cfg->fsize_reg;
  st->hqspi.Init.ChipSelectHighTime = qspi_map_cs_high_time(cfg->cs_high_time_cycles);
  st->hqspi.Init.ClockMode          = QSPI_CLOCK_MODE_0;
  st->hqspi.Init.FlashID            = (cfg->flash_mode == STM32H7_QSPI_MODE_BANK2) ?
      QSPI_FLASH_ID_2 : QSPI_FLASH_ID_1;
  st->hqspi.Init.DualFlash          = is_dual ?
      QSPI_DUALFLASH_ENABLE : QSPI_DUALFLASH_DISABLE;

  if (HAL_QSPI_Init(&st->hqspi) != HAL_OK)
    {
      syslog(LOG_ERR, "stm32h7_qspi_flash: HAL_QSPI_Init failed\n");
      qspi_probe_rollback(st);
      return QSPI_ERR(OS_IO_ERROR, 16u);
    }

  /* 3. Attach QUADSPI IRQ via shared IRQ provider (boot enables after probe) */
  if (cfg->transport_mode == OS_TRANSPORT_IRQ)
    {
      const struct stm32h7_irq_config *irq_cfg =
          stm32h7_find_irq_config(dev, 0u);

      if (irq_cfg == NULL || irq_cfg->irqn != (IRQn_Type)cfg->irqn)
        {
          syslog(LOG_ERR,
                 "stm32h7_qspi_flash: IRQ resource mismatch (cfg=%u)\n",
                 (unsigned int)cfg->irqn);
          qspi_probe_rollback(st);
          return QSPI_ERR(OS_INVALID_ARGUMENT, 21u);
        }

      res = os_device_irq_attach(dev, 0u, &st->irq_listener);
      if (res.code != OS_OK)
        {
          syslog(LOG_ERR,
                 "stm32h7_qspi_flash: os_device_irq_attach failed (code=%u)\n",
                 (unsigned int)res.code);
          qspi_probe_rollback(st);
          return res;
        }
      st->attached_irqn = irq_cfg->irqn;
      st->irq_attached  = true;
    }

  /* 4. 1-line soft reset broadcast to attached bank(s): 0x66 -> 0x99 -> 50 us */
  res = qspi_send_simple_cmd(st, QSPI_CMD_ENABLE_RESET,
                             STM32H7_QSPI_PROBE_TIMEOUT_MS);
  if (res.code == OS_OK)
    {
      res = qspi_send_simple_cmd(st, QSPI_CMD_RESET_DEVICE,
                                 STM32H7_QSPI_PROBE_TIMEOUT_MS);
    }

  if (res.code != OS_OK)
    {
      syslog(LOG_ERR, "stm32h7_qspi_flash: soft reset failed\n");
      qspi_probe_rollback(st);
      return res;
    }

  os_typed_sleep_us(50u);

  /* 5. Read & strictly verify 24-bit JEDEC ID (both banks verified in Dual-Flash) */
  memset(jedec_raw, 0, sizeof(jedec_raw));
  res = qspi_read_reg(st, QSPI_CMD_READ_JEDEC_ID, jedec_raw,
                      is_dual ? 6u : 3u, STM32H7_QSPI_PROBE_TIMEOUT_MS);
  if (res.code != OS_OK)
    {
      syslog(LOG_ERR, "stm32h7_qspi_flash: JEDEC ID read failed\n");
      qspi_probe_rollback(st);
      return res;
    }

  if (!stm32h7_qspi_decode_jedec(is_dual, jedec_raw, cfg->expected_jedec_id,
                                 &jedec_b1, &jedec_b2))
    {
      syslog(LOG_ERR,
             "stm32h7_qspi_flash: JEDEC ID mismatch (b1=0x%06lx b2=0x%06lx exp=0x%06lx)\n",
             (unsigned long)jedec_b1,
             (unsigned long)jedec_b2,
             (unsigned long)cfg->expected_jedec_id);
      qspi_probe_rollback(st);
      return QSPI_ERR(OS_NOT_FOUND,
                      (jedec_b1 != cfg->expected_jedec_id) ? jedec_b1 : jedec_b2);
    }

  /* 6. Ensure Quad Enable (SR2.QE = 1) on target bank(s) */
  res = qspi_enable_quad_mode(st);
  if (res.code != OS_OK)
    {
      syslog(LOG_ERR,
             "stm32h7_qspi_flash: failed to enable Quad mode (code=%u)\n",
             (unsigned int)res.code);
      qspi_probe_rollback(st);
      return res;
    }

  st->info.total_bytes = (uint64_t)cfg->total_bytes;
  st->info.erase_size  = cfg->erase_size;
  st->info.page_size   = cfg->page_size;
  st->info.jedec_id    = jedec_b1;
  st->info.xip_base    = cfg->xip_base;
  st->info.caps        = OS_MTD_CAP_XIP;
  st->probed           = true;

  /* 7. Register backend into OS_FAMILY_MTD */
  st->mtd_port = os_mtd_backend_register(dev, &st->backend);
  if (st->mtd_port == NULL)
    {
      syslog(LOG_ERR, "stm32h7_qspi_flash: os_mtd_backend_register failed\n");
      qspi_probe_rollback(st);
      return QSPI_ERR(OS_NO_MEMORY, 17u);
    }

  {
    uint64_t bus_hz = qspi_ker_hz / (uint64_t)cfg->clock_divider;
    const char *mode_str = is_dual ? "dual" :
        ((cfg->flash_mode == STM32H7_QSPI_MODE_BANK2) ? "bank2" : "bank1");
    syslog(LOG_INFO,
           "stm32h7_qspi_flash: ready wiring=%s mpu=%u jedec=0x%06lx size=%luMB "
           "erase=%luB page=%luB xip=0x%08lx clk=%lu.%luMHz io=%s\n",
           mode_str,
           (unsigned int)cfg->mpu_region,
           (unsigned long)jedec_b1,
           (unsigned long)(cfg->total_bytes >> 20),
           (unsigned long)cfg->erase_size,
           (unsigned long)cfg->page_size,
           (unsigned long)cfg->xip_base,
           (unsigned long)(bus_hz / UINT64_C(1000000)),
           (unsigned long)((bus_hz % UINT64_C(1000000)) / UINT64_C(100000)),
           cfg->transport_mode == OS_TRANSPORT_IRQ ? "irq" : "poll");
  }

  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_qspi_flash_driver,
                    struct stm32h7_qspi_flash_driver_config,
                    stm32h7_qspi_flash_priv_storage,
                    stm32h7_qspi_flash_probe);
