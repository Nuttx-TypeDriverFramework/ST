/* STM32H7 OCTOSPI1/2 Quad-SPI NOR Flash & XIP Typed MTD Driver (OS_FAMILY_MTD)
 *
 * Silicon & Cortex-M7 safety invariants:
 *   1. Explicit HAL_OSPI_DELAY_BLOCK_BYPASSED for 100 MHz SDR stability.
 *   2. Volatile QE=1 via 0x50 + 0x31 (zero non-volatile wear, fallback 0x06+0x31).
 *   3. Native 4-Byte command set (0x6C/0xEC read, 0x34 prog, 0x21/0xDC erase).
 *   4. Strict Cortex-M7 speculative-prefetch MPU Region (R12/R13) order:
 *      - xip_enter: WIP==0 -> HAL_OSPI_MemoryMapped -> D/I-Cache invalidate ->
 *                   MPU cfg->mpu_region enable (RO+WT) -> stm32h7_memory_refresh_window()
 *      - xip_exit : MPU cfg->mpu_region disable + DSB/ISB FIRST -> refresh window (NONE) ->
 *                   D/I-Cache invalidate -> HAL_OSPI_Abort()
 *   5. abort() never invokes HAL_OSPI_Abort() while the XIP MPU region is active.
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
#include <arch/chip/stm32h7_ospi_flash.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <syslog.h>

#include "stm32h7_res_helpers.h"
#include <stm32h7_cmsis.h>

#define STM32H7_OSPI_MIN_BYTES        (UINT32_C(1) << 20)   /* 1 MB */
#define STM32H7_OSPI_MAX_BYTES        (UINT32_C(256) << 20) /* 256 MB */
#define STM32H7_OSPI_MAX_PAGE_BYTES   512u
#define STM32H7_OSPI_IRQ_CHUNK_BYTES  UINT32_C(65536)
#define STM32H7_OSPI_POLL_CHUNK_BYTES UINT32_C(4096)
#define STM32H7_OSPI_PROBE_TIMEOUT_MS UINT32_C(200)

/* Standard JEDEC quad/octal SPI NOR 1-line control commands */
#define OSPI_CMD_ENABLE_RESET         0x66u
#define OSPI_CMD_RESET_DEVICE         0x99u
#define OSPI_CMD_READ_JEDEC_ID        0x9Fu
#define OSPI_CMD_WRITE_ENABLE         0x06u
#define OSPI_CMD_WRITE_ENABLE_VSR     0x50u
#define OSPI_CMD_READ_SR1             0x05u
#define OSPI_CMD_READ_SR2             0x35u
#define OSPI_CMD_WRITE_SR2            0x31u
#define OSPI_CMD_QUAD_IO_READ_4B      0xECu

#define OSPI_SR1_WIP                  0x01u
#define OSPI_SR2_QE                   0x02u

#define OSPI_RES(c)                   ((os_result){ (c), OS_DOMAIN_STORAGE, 0u, 0u })
#define OSPI_ERR(c, d)                ((os_result){ (c), OS_DOMAIN_STORAGE, 0u, (uint32_t)(d) })

typedef struct stm32h7_ospi_flash_state
{
  os_mtd_backend                                backend;
  os_irq_listener                               irq_listener;
  const os_device_desc                         *dev;
  const struct stm32h7_ospi_flash_driver_config *cfg;
  os_mtd_port                                  *mtd_port;
  OSPI_HandleTypeDef                            hospi;
  os_mtd_info                                   info;
  spinlock_t                                    lock;
  sem_t                                         xfer_sem;
  uint8_t                                       tx_page_buf[STM32H7_OSPI_MAX_PAGE_BYTES];
  IRQn_Type                                     attached_irqn;
  volatile bool                                 xfer_done;
  volatile bool                                 xfer_error;
  volatile bool                                 abort_requested;
  bool                                          xip_active;
  bool                                          irq_attached;
  bool                                          sem_init;
  bool                                          probed;
} stm32h7_ospi_flash_state;

_Static_assert(sizeof(stm32h7_ospi_flash_state) <=
               sizeof(stm32h7_ospi_flash_priv_storage),
               "stm32h7_ospi_flash_priv_storage too small");
_Static_assert(_Alignof(stm32h7_ospi_flash_state) <=
               _Alignof(stm32h7_ospi_flash_priv_storage),
               "stm32h7_ospi_flash_priv_storage alignment insufficient");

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

static uint32_t deadline_to_hal_ms(os_deadline deadline, bool *out_expired)
{
  uint64_t now_ns;
  uint64_t rem_ms;

  if (deadline.monotonic_ns == UINT64_MAX)
    {
      *out_expired = false;
      return HAL_OSPI_TIMEOUT_DEFAULT_VALUE;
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

  if (rem_ms > (uint64_t)HAL_OSPI_TIMEOUT_DEFAULT_VALUE)
    {
      return HAL_OSPI_TIMEOUT_DEFAULT_VALUE;
    }

  return (uint32_t)rem_ms;
}

static void ospi_init_base_cmd(OSPI_RegularCmdTypeDef *cmd, uint8_t opcode)
{
  memset(cmd, 0, sizeof(*cmd));
  cmd->OperationType      = HAL_OSPI_OPTYPE_COMMON_CFG;
  cmd->FlashId            = HAL_OSPI_FLASH_ID_1;
  cmd->Instruction        = opcode;
  cmd->InstructionMode    = HAL_OSPI_INSTRUCTION_1_LINE;
  cmd->InstructionSize    = HAL_OSPI_INSTRUCTION_8_BITS;
  cmd->InstructionDtrMode = HAL_OSPI_INSTRUCTION_DTR_DISABLE;
  cmd->AddressMode        = HAL_OSPI_ADDRESS_NONE;
  cmd->AddressSize        = HAL_OSPI_ADDRESS_32_BITS;
  cmd->AddressDtrMode     = HAL_OSPI_ADDRESS_DTR_DISABLE;
  cmd->AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
  cmd->AlternateBytesSize = HAL_OSPI_ALTERNATE_BYTES_8_BITS;
  cmd->AlternateBytesDtrMode = HAL_OSPI_ALTERNATE_BYTES_DTR_DISABLE;
  cmd->DataMode           = HAL_OSPI_DATA_NONE;
  cmd->DataDtrMode        = HAL_OSPI_DATA_DTR_DISABLE;
  cmd->DummyCycles        = 0u;
  cmd->DQSMode            = HAL_OSPI_DQS_DISABLE;
  cmd->SIOOMode           = HAL_OSPI_SIOO_INST_EVERY_CMD;
}

static void ospi_build_quad_read_cmd(const struct stm32h7_ospi_flash_driver_config *cfg,
                                     OSPI_RegularCmdTypeDef *cmd,
                                     uint32_t op_type,
                                     uint32_t address,
                                     uint32_t nb_data)
{
  ospi_init_base_cmd(cmd, cfg->quad_read_cmd);
  cmd->OperationType = op_type;
  cmd->Address       = address;
  cmd->AddressSize   = HAL_OSPI_ADDRESS_32_BITS;
  cmd->DataMode      = HAL_OSPI_DATA_4_LINES;
  cmd->NbData        = nb_data;

  if (cfg->quad_read_cmd == OSPI_CMD_QUAD_IO_READ_4B)
    {
      /* 0xEC (1-4-4 4B): 4-line address + 1-byte Mode 0x00 (2 cycles) + dummy */
      cmd->AddressMode        = HAL_OSPI_ADDRESS_4_LINES;
      cmd->AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_4_LINES;
      cmd->AlternateBytesSize = HAL_OSPI_ALTERNATE_BYTES_8_BITS;
      cmd->AlternateBytes     = 0x00u;
      cmd->DummyCycles        = cfg->quad_read_dummy >= 2u ?
                                (uint32_t)(cfg->quad_read_dummy - 2u) : 0u;
    }
  else
    {
      /* 0x6C (1-1-4 4B): 1-line address + dummy cycles (default 8) */
      cmd->AddressMode        = HAL_OSPI_ADDRESS_1_LINE;
      cmd->AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
      cmd->DummyCycles        = cfg->quad_read_dummy;
    }
}

static void ospi_signal_complete(stm32h7_ospi_flash_state *st, bool is_error)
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

static void stm32h7_ospi_isr(os_irq_listener *self)
{
  stm32h7_ospi_flash_state *st =
      OS_CONTAINER_OF(self, stm32h7_ospi_flash_state, irq_listener);

  if (st->probed && st->hospi.Instance != NULL)
    {
      HAL_OSPI_IRQHandler(&st->hospi);
      /* ARM AN321 §4.2: drain posted OCTOSPI FCR clears before IRQ exit. */
      __DSB();
    }
}

void HAL_OSPI_RxCpltCallback(OSPI_HandleTypeDef *hospi)
{
  stm32h7_ospi_flash_state *st =
      OS_CONTAINER_OF(hospi, stm32h7_ospi_flash_state, hospi);
  ospi_signal_complete(st, false);
}

void HAL_OSPI_TxCpltCallback(OSPI_HandleTypeDef *hospi)
{
  stm32h7_ospi_flash_state *st =
      OS_CONTAINER_OF(hospi, stm32h7_ospi_flash_state, hospi);
  ospi_signal_complete(st, false);
}

void HAL_OSPI_CmdCpltCallback(OSPI_HandleTypeDef *hospi)
{
  stm32h7_ospi_flash_state *st =
      OS_CONTAINER_OF(hospi, stm32h7_ospi_flash_state, hospi);
  ospi_signal_complete(st, false);
}

void HAL_OSPI_ErrorCallback(OSPI_HandleTypeDef *hospi)
{
  stm32h7_ospi_flash_state *st =
      OS_CONTAINER_OF(hospi, stm32h7_ospi_flash_state, hospi);
  ospi_signal_complete(st, true);
}

void HAL_OSPI_AbortCpltCallback(OSPI_HandleTypeDef *hospi)
{
  stm32h7_ospi_flash_state *st =
      OS_CONTAINER_OF(hospi, stm32h7_ospi_flash_state, hospi);
  ospi_signal_complete(st, true);
}

/* Unified 100% HAL/LL recovery helper matching qspi_recover_abort() rigor:
 *   1. Mask all OCTOSPI interrupts + __DSB() before HAL_OSPI_Abort().
 *   2. Run HAL_OSPI_Abort() whenever State != READY or SR.BUSY != 0.
 *   3. Fall back to HAL_OSPI_DeInit() -> AHB3 RCC pulse-reset -> HAL_OSPI_Init()
 *      if HAL_OSPI_Abort() fails or State/BUSY fails to clear.
 */
static __attribute__((noinline)) bool ospi_abort_irq_xfer(
    stm32h7_ospi_flash_state *st)
{
  irqstate_t flags;
  HAL_StatusTypeDef abort_rc = HAL_OK;
  bool need_abort;
  bool need_reset;

  flags = spin_lock_irqsave(&st->lock);
  __HAL_OSPI_DISABLE_IT(&st->hospi,
                        HAL_OSPI_IT_TO | HAL_OSPI_IT_SM |
                        HAL_OSPI_IT_FT | HAL_OSPI_IT_TC | HAL_OSPI_IT_TE);
  __DSB();
  need_abort = (HAL_OSPI_GetState(&st->hospi) != HAL_OSPI_STATE_READY) ||
               (__HAL_OSPI_GET_FLAG(&st->hospi, HAL_OSPI_FLAG_BUSY) != RESET);
  spin_unlock_irqrestore(&st->lock, flags);

  if (need_abort)
    {
      abort_rc = HAL_OSPI_Abort(&st->hospi);
    }

  need_reset = (abort_rc != HAL_OK) ||
               (HAL_OSPI_GetState(&st->hospi) != HAL_OSPI_STATE_READY) ||
               (__HAL_OSPI_GET_FLAG(&st->hospi, HAL_OSPI_FLAG_BUSY) != RESET);
  if (need_reset)
    {
      uint32_t periph_mask = (st->cfg != NULL &&
                              st->cfg->reg_base == (uintptr_t)OCTOSPI2_R_BASE) ?
                             LL_AHB3_GRP1_PERIPH_OSPI2 :
                             LL_AHB3_GRP1_PERIPH_OSPI1;
      (void)HAL_OSPI_DeInit(&st->hospi);
      (void)stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_AHB3_GRP1,
                                         periph_mask,
                                         true,
                                         true);
      __DSB();
      if (HAL_OSPI_Init(&st->hospi) != HAL_OK)
        {
          return false;
        }
    }

  __HAL_OSPI_CLEAR_FLAG(&st->hospi,
                        HAL_OSPI_FLAG_TC | HAL_OSPI_FLAG_TE |
                        HAL_OSPI_FLAG_SM | HAL_OSPI_FLAG_TO);

  return (HAL_OSPI_GetState(&st->hospi) == HAL_OSPI_STATE_READY) &&
         (__HAL_OSPI_GET_FLAG(&st->hospi, HAL_OSPI_FLAG_BUSY) == RESET);
}

static os_result ospi_send_simple_cmd(stm32h7_ospi_flash_state *st,
                                      uint8_t opcode,
                                      uint32_t timeout_ms)
{
  OSPI_RegularCmdTypeDef cmd;

  ospi_init_base_cmd(&cmd, opcode);
  if (HAL_OSPI_Command(&st->hospi, &cmd, timeout_ms) != HAL_OK)
    {
      (void)ospi_abort_irq_xfer(st);
      return OSPI_ERR(OS_IO_ERROR, opcode);
    }

  return OS_RESULT_OK;
}

static os_result ospi_read_reg(stm32h7_ospi_flash_state *st,
                               uint8_t opcode,
                               uint8_t *buf,
                               uint32_t len,
                               uint32_t timeout_ms)
{
  OSPI_RegularCmdTypeDef cmd;

  ospi_init_base_cmd(&cmd, opcode);
  cmd.DataMode = HAL_OSPI_DATA_1_LINE;
  cmd.NbData   = len;

  if (HAL_OSPI_Command(&st->hospi, &cmd, timeout_ms) != HAL_OK)
    {
      (void)ospi_abort_irq_xfer(st);
      return OSPI_ERR(OS_IO_ERROR, opcode);
    }

  if (HAL_OSPI_Receive(&st->hospi, buf, timeout_ms) != HAL_OK)
    {
      (void)ospi_abort_irq_xfer(st);
      return OSPI_ERR(OS_IO_ERROR, opcode);
    }

  return OS_RESULT_OK;
}

static os_result ospi_write_reg1(stm32h7_ospi_flash_state *st,
                                 uint8_t opcode,
                                 uint8_t val,
                                 uint32_t timeout_ms)
{
  OSPI_RegularCmdTypeDef cmd;
  uint8_t data = val;

  ospi_init_base_cmd(&cmd, opcode);
  cmd.DataMode = HAL_OSPI_DATA_1_LINE;
  cmd.NbData   = 1u;

  if (HAL_OSPI_Command(&st->hospi, &cmd, timeout_ms) != HAL_OK)
    {
      (void)ospi_abort_irq_xfer(st);
      return OSPI_ERR(OS_IO_ERROR, opcode);
    }

  if (HAL_OSPI_Transmit(&st->hospi, &data, timeout_ms) != HAL_OK)
    {
      (void)ospi_abort_irq_xfer(st);
      return OSPI_ERR(OS_IO_ERROR, opcode);
    }

  return OS_RESULT_OK;
}

static os_result ospi_wait_wip_clear(stm32h7_ospi_flash_state *st,
                                     os_deadline deadline)
{
  uint32_t polls = 0u;
  uint32_t backoff_us = 50u;

  for (;;)
    {
      uint8_t sr1 = OSPI_SR1_WIP;
      bool expired = false;
      uint32_t hal_ms;
      os_result res;

      if (st->abort_requested)
        {
          return OSPI_RES(OS_CANCELLED);
        }

      hal_ms = deadline_to_hal_ms(deadline, &expired);
      if (expired)
        {
          return OSPI_RES(OS_TIMEOUT);
        }

      res = ospi_read_reg(st, OSPI_CMD_READ_SR1, &sr1, 1u, hal_ms);
      if (res.code != OS_OK)
        {
          return res;
        }

      if ((sr1 & OSPI_SR1_WIP) == 0u)
        {
          return OS_RESULT_OK;
        }

      if (st->abort_requested)
        {
          return OSPI_RES(OS_CANCELLED);
        }

      if (os_typed_deadline_expired(deadline))
        {
          return OSPI_RES(OS_TIMEOUT);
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
                return OSPI_RES(OS_TIMEOUT);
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

static os_result ospi_wait_irq_xfer(stm32h7_ospi_flash_state *st,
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
          uint32_t err_code = st->hospi.ErrorCode;

          if (err || aborted)
            {
              (void)ospi_abort_irq_xfer(st);
            }

          if (aborted)
            {
              return OSPI_RES(OS_CANCELLED);
            }

          return err ? OSPI_ERR(OS_IO_ERROR, err_code) : OS_RESULT_OK;
        }

      if (aborted)
        {
          (void)ospi_abort_irq_xfer(st);
          return OSPI_RES(OS_CANCELLED);
        }

      wres = os_typed_sem_wait_deadline(&st->xfer_sem, deadline, OS_DOMAIN_STORAGE);
      if (wres.code != OS_OK)
        {
          (void)ospi_abort_irq_xfer(st);
          return st->abort_requested ? OSPI_RES(OS_CANCELLED) : wres;
        }
    }
}

static os_result ospi_prepare_irq_xfer(stm32h7_ospi_flash_state *st)
{
  irqstate_t flags;

  os_typed_sem_drain(&st->xfer_sem);
  flags = spin_lock_irqsave(&st->lock);
  st->xfer_done  = false;
  st->xfer_error = false;
  spin_unlock_irqrestore(&st->lock, flags);
  return OS_RESULT_OK;
}

static os_result stm32h7_ospi_open(os_mtd_backend *hw)
{
  stm32h7_ospi_flash_state *st =
      OS_CONTAINER_OF(hw, stm32h7_ospi_flash_state, backend);

  if (!st->probed)
    {
      return OSPI_RES(OS_UNAVAILABLE);
    }

  st->abort_requested = false;
  return OS_RESULT_OK;
}

static void stm32h7_ospi_close(os_mtd_backend *hw)
{
  stm32h7_ospi_flash_state *st =
      OS_CONTAINER_OF(hw, stm32h7_ospi_flash_state, backend);

  st->abort_requested = false;
}

static void stm32h7_ospi_abort(os_mtd_backend *hw)
{
  stm32h7_ospi_flash_state *st =
      OS_CONTAINER_OF(hw, stm32h7_ospi_flash_state, backend);
  irqstate_t flags;
  bool in_xip;

  /* Safety invariant: NEVER invoke HAL_OSPI_Abort() while XIP MPU region is active */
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

static os_result stm32h7_ospi_get_info(os_mtd_backend *hw, os_mtd_info *out)
{
  stm32h7_ospi_flash_state *st =
      OS_CONTAINER_OF(hw, stm32h7_ospi_flash_state, backend);

  if (out == NULL)
    {
      return OSPI_RES(OS_INVALID_ARGUMENT);
    }

  *out = st->info;
  return OS_RESULT_OK;
}

static os_result stm32h7_ospi_read(os_mtd_backend *hw,
                                   uint64_t offset,
                                   uint8_t *buf,
                                   uint32_t len,
                                   os_deadline deadline)
{
  stm32h7_ospi_flash_state *st =
      OS_CONTAINER_OF(hw, stm32h7_ospi_flash_state, backend);
  uint32_t max_chunk;
  uint32_t done = 0u;

  if (!st->probed || st->cfg == NULL)
    {
      return OSPI_RES(OS_UNAVAILABLE);
    }

  if (st->xip_active)
    {
      return OSPI_RES(OS_BUSY);
    }

  if (len == 0u)
    {
      return OS_RESULT_OK;
    }

  if (buf == NULL || offset >= (uint64_t)st->cfg->total_bytes ||
      (uint64_t)len > (uint64_t)st->cfg->total_bytes - offset)
    {
      return OSPI_RES(OS_INVALID_ARGUMENT);
    }

  max_chunk = (st->cfg->transport_mode == OS_TRANSPORT_IRQ) ?
              STM32H7_OSPI_IRQ_CHUNK_BYTES : STM32H7_OSPI_POLL_CHUNK_BYTES;

  while (done < len)
    {
      OSPI_RegularCmdTypeDef cmd;
      uint32_t chunk = len - done;
      bool expired = false;
      uint32_t hal_ms;

      if (st->abort_requested)
        {
          return OSPI_RES(OS_CANCELLED);
        }

      if (chunk > max_chunk)
        {
          chunk = max_chunk;
        }

      hal_ms = deadline_to_hal_ms(deadline, &expired);
      if (expired)
        {
          return OSPI_RES(OS_TIMEOUT);
        }

      ospi_build_quad_read_cmd(st->cfg,
                               &cmd,
                               HAL_OSPI_OPTYPE_COMMON_CFG,
                               (uint32_t)(offset + done),
                               chunk);

      if (HAL_OSPI_Command(&st->hospi, &cmd, hal_ms) != HAL_OK)
        {
          (void)ospi_abort_irq_xfer(st);
          return OSPI_ERR(OS_IO_ERROR, 10u);
        }

      if (st->cfg->transport_mode == OS_TRANSPORT_IRQ)
        {
          os_result xres;

          (void)ospi_prepare_irq_xfer(st);
          if (HAL_OSPI_Receive_IT(&st->hospi, buf + done) != HAL_OK)
            {
              (void)ospi_abort_irq_xfer(st);
              return OSPI_ERR(OS_IO_ERROR, 11u);
            }

          xres = ospi_wait_irq_xfer(st, deadline);
          if (xres.code != OS_OK)
            {
              return xres;
            }
        }
      else
        {
          if (HAL_OSPI_Receive(&st->hospi, buf + done, hal_ms) != HAL_OK)
            {
              uint32_t err = st->hospi.ErrorCode;
              (void)ospi_abort_irq_xfer(st);
              return (err & HAL_OSPI_ERROR_TIMEOUT) != 0u ?
                     OSPI_RES(OS_TIMEOUT) : OSPI_ERR(OS_IO_ERROR, 12u);
            }
        }

      done += chunk;
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_ospi_write(os_mtd_backend *hw,
                                    uint64_t offset,
                                    const uint8_t *buf,
                                    uint32_t len,
                                    os_deadline deadline)
{
  stm32h7_ospi_flash_state *st =
      OS_CONTAINER_OF(hw, stm32h7_ospi_flash_state, backend);
  uint32_t page_size;
  uint32_t done = 0u;

  if (!st->probed || st->cfg == NULL)
    {
      return OSPI_RES(OS_UNAVAILABLE);
    }

  if (st->xip_active)
    {
      return OSPI_RES(OS_BUSY);
    }

  if (len == 0u)
    {
      return OS_RESULT_OK;
    }

  if (buf == NULL || offset >= (uint64_t)st->cfg->total_bytes ||
      (uint64_t)len > (uint64_t)st->cfg->total_bytes - offset)
    {
      return OSPI_RES(OS_INVALID_ARGUMENT);
    }

  page_size = st->cfg->page_size;

  while (done < len)
    {
      OSPI_RegularCmdTypeDef cmd;
      uint32_t addr = (uint32_t)(offset + done);
      uint32_t page_off = addr & (page_size - 1u);
      uint32_t chunk = page_size - page_off;
      bool expired = false;
      uint32_t hal_ms;
      os_result res;

      if (st->abort_requested)
        {
          return OSPI_RES(OS_CANCELLED);
        }

      if (chunk > len - done)
        {
          chunk = len - done;
        }

      hal_ms = deadline_to_hal_ms(deadline, &expired);
      if (expired)
        {
          return OSPI_RES(OS_TIMEOUT);
        }

      res = ospi_send_simple_cmd(st, OSPI_CMD_WRITE_ENABLE, hal_ms);
      if (res.code != OS_OK)
        {
          return res;
        }

      /* Copy into static per-instance scratch to preserve caller constness
       * with zero task-stack overhead.
       */
      memcpy(st->tx_page_buf, buf + done, chunk);

      ospi_init_base_cmd(&cmd, st->cfg->quad_prog_cmd);
      cmd.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
      cmd.AddressSize = HAL_OSPI_ADDRESS_32_BITS;
      cmd.Address     = addr;
      cmd.DataMode    = HAL_OSPI_DATA_4_LINES;
      cmd.NbData      = chunk;

      if (HAL_OSPI_Command(&st->hospi, &cmd, hal_ms) != HAL_OK)
        {
          (void)ospi_abort_irq_xfer(st);
          return OSPI_ERR(OS_IO_ERROR, 20u);
        }

      if (st->cfg->transport_mode == OS_TRANSPORT_IRQ)
        {
          (void)ospi_prepare_irq_xfer(st);
          if (HAL_OSPI_Transmit_IT(&st->hospi, st->tx_page_buf) != HAL_OK)
            {
              (void)ospi_abort_irq_xfer(st);
              return OSPI_ERR(OS_IO_ERROR, 21u);
            }

          res = ospi_wait_irq_xfer(st, deadline);
          if (res.code != OS_OK)
            {
              return res;
            }
        }
      else
        {
          if (HAL_OSPI_Transmit(&st->hospi, st->tx_page_buf, hal_ms) != HAL_OK)
            {
              uint32_t err = st->hospi.ErrorCode;
              (void)ospi_abort_irq_xfer(st);
              return (err & HAL_OSPI_ERROR_TIMEOUT) != 0u ?
                     OSPI_RES(OS_TIMEOUT) : OSPI_ERR(OS_IO_ERROR, 22u);
            }
        }

      res = ospi_wait_wip_clear(st, deadline);
      if (res.code != OS_OK)
        {
          return res;
        }

      done += chunk;
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_ospi_erase(os_mtd_backend *hw,
                                    uint64_t offset,
                                    uint64_t len,
                                    os_deadline deadline)
{
  stm32h7_ospi_flash_state *st =
      OS_CONTAINER_OF(hw, stm32h7_ospi_flash_state, backend);
  uint32_t erase_size;
  uint32_t block_size;
  uint64_t pos;
  uint64_t remaining;

  if (!st->probed || st->cfg == NULL)
    {
      return OSPI_RES(OS_UNAVAILABLE);
    }

  if (st->xip_active)
    {
      return OSPI_RES(OS_BUSY);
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
      return OSPI_RES(OS_ALIGNMENT_ERROR);
    }

  pos = offset;
  remaining = len;

  while (remaining > 0u)
    {
      OSPI_RegularCmdTypeDef cmd;
      bool use_block = (block_size > 0u) &&
                       (st->cfg->block_erase_cmd != 0u) &&
                       ((pos % block_size) == 0u) &&
                       (remaining >= (uint64_t)block_size);
      uint8_t opcode = use_block ? st->cfg->block_erase_cmd :
                                   st->cfg->sector_erase_cmd;
      uint32_t step = use_block ? block_size : erase_size;
      bool expired = false;
      uint32_t hal_ms;
      os_result res;

      if (st->abort_requested)
        {
          return OSPI_RES(OS_CANCELLED);
        }

      hal_ms = deadline_to_hal_ms(deadline, &expired);
      if (expired)
        {
          return OSPI_RES(OS_TIMEOUT);
        }

      res = ospi_send_simple_cmd(st, OSPI_CMD_WRITE_ENABLE, hal_ms);
      if (res.code != OS_OK)
        {
          return res;
        }

      ospi_init_base_cmd(&cmd, opcode);
      cmd.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
      cmd.AddressSize = HAL_OSPI_ADDRESS_32_BITS;
      cmd.Address     = (uint32_t)pos;
      cmd.DataMode    = HAL_OSPI_DATA_NONE;

      if (HAL_OSPI_Command(&st->hospi, &cmd, hal_ms) != HAL_OK)
        {
          (void)ospi_abort_irq_xfer(st);
          return OSPI_ERR(OS_IO_ERROR, 30u);
        }

      res = ospi_wait_wip_clear(st, deadline);
      if (res.code != OS_OK)
        {
          return res;
        }

      pos += step;
      remaining -= step;
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_ospi_xip_enter(os_mtd_backend *hw,
                                        os_mtd_xip_view *out,
                                        os_deadline deadline)
{
  stm32h7_ospi_flash_state *st =
      OS_CONTAINER_OF(hw, stm32h7_ospi_flash_state, backend);
  OSPI_RegularCmdTypeDef cmd;
  OSPI_MemoryMappedTypeDef mm_cfg;
  bool expired = false;
  uint32_t hal_ms;
  uint8_t xip_access;
  irqstate_t flags;
  os_result res;

  if (!st->probed || st->cfg == NULL)
    {
      return OSPI_RES(OS_UNAVAILABLE);
    }

  if (out == NULL)
    {
      return OSPI_RES(OS_INVALID_ARGUMENT);
    }

  if (st->xip_active)
    {
      return OSPI_RES(OS_BUSY);
    }

  /* 1. Confirm Flash SR1.WIP == 0 before switching to memory-mapped mode */
  res = ospi_wait_wip_clear(st, deadline);
  if (res.code != OS_OK)
    {
      return res;
    }

  hal_ms = deadline_to_hal_ms(deadline, &expired);
  if (expired)
    {
      return OSPI_RES(OS_TIMEOUT);
    }

  /* 2. Program READ_CFG + WRITE_CFG and enter HAL_OSPI_MemoryMapped()
   *    (STM32H7 HAL requires both READ_CFG and WRITE_CFG to reach CMD_CFG;
   *    the XIP MPU region is strictly RO so CPU writes fault before reaching OCTOSPI).
   */
  ospi_build_quad_read_cmd(st->cfg,
                           &cmd,
                           HAL_OSPI_OPTYPE_READ_CFG,
                           0u,
                           1u);
  if (HAL_OSPI_Command(&st->hospi, &cmd, hal_ms) != HAL_OK)
    {
      (void)ospi_abort_irq_xfer(st);
      return OSPI_ERR(OS_IO_ERROR, 40u);
    }

  ospi_init_base_cmd(&cmd, st->cfg->quad_prog_cmd);
  cmd.OperationType = HAL_OSPI_OPTYPE_WRITE_CFG;
  cmd.AddressMode   = HAL_OSPI_ADDRESS_1_LINE;
  cmd.AddressSize   = HAL_OSPI_ADDRESS_32_BITS;
  cmd.DataMode      = HAL_OSPI_DATA_4_LINES;
  cmd.NbData        = 1u;
  if (HAL_OSPI_Command(&st->hospi, &cmd, hal_ms) != HAL_OK)
    {
      (void)ospi_abort_irq_xfer(st);
      return OSPI_ERR(OS_IO_ERROR, 41u);
    }

  memset(&mm_cfg, 0, sizeof(mm_cfg));
  mm_cfg.TimeOutActivation = HAL_OSPI_TIMEOUT_COUNTER_DISABLE;
  mm_cfg.TimeOutPeriod     = 0u;
  if (HAL_OSPI_MemoryMapped(&st->hospi, &mm_cfg) != HAL_OK)
    {
      (void)ospi_abort_irq_xfer(st);
      return OSPI_ERR(OS_IO_ERROR, 42u);
    }

  /* 3. Invalidate stale L1 D-Cache & I-Cache BEFORE exposing the XIP MPU region.
   *    Latency note: walking 64 MB in 32-byte DCIMVAC steps takes ~15-30 ms
   *    at 550 MHz (acceptable on infrequent XIP enter/exit transitions).
   *    On ARMv7-M, DCIMVAC is permitted over MPU NO_ACCESS regions (does not
   *    generate a MemManage fault and performs no external bus transaction).
   */
  up_invalidate_dcache(st->cfg->xip_base,
                       st->cfg->xip_base + (uintptr_t)st->cfg->total_bytes);
  up_invalidate_icache_all();
  __DSB();
  __ISB();

  /* 4. Enable instance MPU region (R12=OCTOSPI1 / R13=OCTOSPI2, RO + WT + optional Exec) */
  res = stm32h7_mpu_config_external_flash(st->cfg->mpu_region,
                                          (uint32_t)st->cfg->xip_base,
                                          st->cfg->total_bytes,
                                          st->cfg->allow_xip_execute);
  if (res.code != OS_OK)
    {
      (void)ospi_abort_irq_xfer(st);
      return res;
    }

  /* 5. In-place refresh of OCTOSPI memory window policy (zero OS_BUSY) */
  xip_access = (uint8_t)(OS_MEMORY_ACCESS_READ |
                         (st->cfg->allow_xip_execute ?
                          OS_MEMORY_ACCESS_EXECUTE : 0u));
  res = stm32h7_memory_refresh_window(st->cfg->xip_base,
                                      (size_t)st->cfg->total_bytes,
                                      xip_access);
  if (res.code != OS_OK)
    {
      /* Full rollback in strict XIP-exit order (disable MPU region BEFORE Abort!).
       * DCIMVAC over the window is legal on ARMv7-M even while guarded by MPU R0 NO_ACCESS.
       */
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
      (void)ospi_abort_irq_xfer(st);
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

static os_result stm32h7_ospi_xip_exit(os_mtd_backend *hw)
{
  stm32h7_ospi_flash_state *st =
      OS_CONTAINER_OF(hw, stm32h7_ospi_flash_state, backend);
  irqstate_t flags;

  if (!st->probed || st->cfg == NULL)
    {
      return OSPI_RES(OS_UNAVAILABLE);
    }

  if (!st->xip_active)
    {
      return OS_RESULT_OK;
    }

  /* 1. MANDATORY FIRST: Disable instance MPU region (fall back to R0 NO_ACCESS+XN)
   *    before aborting OCTOSPI to prevent Cortex-M7 speculative BusFault!
   */
  stm32h7_mpu_disable_region(st->cfg->mpu_region);
  __DSB();
  __ISB();

  /* 2. In-place refresh of OCTOSPI window back to OS_MEMORY_ACCESS_NONE */
  (void)stm32h7_memory_refresh_window(st->cfg->xip_base,
                                      (size_t)st->cfg->total_bytes,
                                      (uint8_t)OS_MEMORY_ACCESS_NONE);

  /* 3. Invalidate cached XIP lines before leaving memory-mapped mode.
   *    DCIMVAC over the window is legal on ARMv7-M after the region is disabled
   *    (under MPU R0 NO_ACCESS).
   */
  up_invalidate_dcache(st->cfg->xip_base,
                       st->cfg->xip_base + (uintptr_t)st->cfg->total_bytes);
  up_invalidate_icache_all();
  __DSB();
  __ISB();

  /* 4. Abort/recover memory-mapped mode back to Indirect READY && !BUSY.
   * 5. Clear active flag ONLY on full recovery so a retry of os_mtd_xip_exit()
   *    will not short-circuit after a transient failure.
   */
  if (ospi_abort_irq_xfer(st))
    {
      flags = spin_lock_irqsave(&st->lock);
      st->xip_active = false;
      spin_unlock_irqrestore(&st->lock, flags);
      return OS_RESULT_OK;
    }

  return OSPI_ERR(OS_IO_ERROR, 45u);
}

static const os_mtd_backend_ops g_stm32h7_ospi_mtd_ops =
{
  .open      = stm32h7_ospi_open,
  .close     = stm32h7_ospi_close,
  .abort     = stm32h7_ospi_abort,
  .get_info  = stm32h7_ospi_get_info,
  .read      = stm32h7_ospi_read,
  .write     = stm32h7_ospi_write,
  .erase     = stm32h7_ospi_erase,
  .xip_enter = stm32h7_ospi_xip_enter,
  .xip_exit  = stm32h7_ospi_xip_exit
};

static bool validate_ospi_instance_binding(
    const struct stm32h7_ospi_flash_driver_config *cfg)
{
  const OCTOSPI_TypeDef *inst = (const OCTOSPI_TypeDef *)cfg->reg_base;

#if defined(OCTOSPI1)
  if (inst == OCTOSPI1)
    {
      return cfg->mpu_region == MPU_REGION_NUMBER12 &&
             (IRQn_Type)cfg->irqn == OCTOSPI1_IRQn;
    }
#endif
#if defined(OCTOSPI2)
  if (inst == OCTOSPI2)
    {
      return cfg->mpu_region == MPU_REGION_NUMBER13 &&
             (IRQn_Type)cfg->irqn == OCTOSPI2_IRQn;
    }
#endif

  (void)inst;
  return false;
}

static os_result validate_hw_config(
    const struct stm32h7_ospi_flash_driver_config *cfg)
{
  os_result mpu_res;

  if (cfg == NULL)
    {
      return OSPI_ERR(OS_INVALID_ARGUMENT, 1u);
    }

  if (!validate_ospi_instance_binding(cfg) || cfg->xip_base == 0u)
    {
      return OSPI_ERR(OS_INVALID_ARGUMENT, 2u);
    }

  if (cfg->io_port != 1u && cfg->io_port != 2u)
    {
      return OSPI_ERR(OS_INVALID_ARGUMENT, 18u);
    }

  if (!is_power_of_two_u32(cfg->total_bytes) ||
      cfg->total_bytes < STM32H7_OSPI_MIN_BYTES ||
      cfg->total_bytes > STM32H7_OSPI_MAX_BYTES)
    {
      return OSPI_ERR(OS_INVALID_ARGUMENT, 3u);
    }

  mpu_res = stm32h7_mpu_validate_external_flash(cfg->mpu_region,
                                                (uint32_t)cfg->xip_base,
                                                cfg->total_bytes);
  if (mpu_res.code != OS_OK)
    {
      return OSPI_ERR(mpu_res.code, 19u);
    }

  if (cfg->device_size_pow2 != log2_pow2_u32(cfg->total_bytes))
    {
      return OSPI_ERR(OS_INVALID_ARGUMENT, 4u);
    }

  if (cfg->erase_size < 4096u || !is_power_of_two_u32(cfg->erase_size) ||
      (cfg->total_bytes % cfg->erase_size) != 0u)
    {
      return OSPI_ERR(OS_INVALID_ARGUMENT, 5u);
    }

  if (cfg->page_size == 0u || !is_power_of_two_u32(cfg->page_size) ||
      cfg->page_size > cfg->erase_size ||
      cfg->page_size > STM32H7_OSPI_MAX_PAGE_BYTES)
    {
      return OSPI_ERR(OS_INVALID_ARGUMENT, 6u);
    }

  if (cfg->block_erase_size != 0u &&
      (!is_power_of_two_u32(cfg->block_erase_size) ||
       cfg->block_erase_size < cfg->erase_size ||
       (cfg->total_bytes % cfg->block_erase_size) != 0u))
    {
      return OSPI_ERR(OS_INVALID_ARGUMENT, 7u);
    }

  if (cfg->clock_prescaler < 1u || cfg->clock_prescaler > 256u)
    {
      return OSPI_ERR(OS_INVALID_ARGUMENT, 8u);
    }

  if (cfg->quad_read_cmd != 0x6Cu && cfg->quad_read_cmd != 0xECu)
    {
      return OSPI_ERR(OS_INVALID_ARGUMENT, 9u);
    }

  if (cfg->quad_read_dummy < 2u || cfg->quad_read_dummy > 31u ||
      cfg->quad_prog_cmd == 0u ||
      cfg->sector_erase_cmd == 0u)
    {
      return OSPI_ERR(OS_INVALID_ARGUMENT, 10u);
    }

  if (cfg->transport_mode != OS_TRANSPORT_POLL &&
      cfg->transport_mode != OS_TRANSPORT_IRQ)
    {
      return OSPI_ERR(OS_INVALID_ARGUMENT, 11u);
    }

  if (cfg->expected_jedec_id == 0u ||
      (cfg->expected_jedec_id & UINT32_C(0xFF000000)) != 0u)
    {
      return OSPI_ERR(OS_INVALID_ARGUMENT, 12u);
    }

  return OS_RESULT_OK;
}

static void ospi_probe_rollback(stm32h7_ospi_flash_state *st)
{
  if (st->irq_attached)
    {
      stm32h7_irq_detach(st->attached_irqn);
      st->irq_attached = false;
    }

  if (st->hospi.Instance != NULL)
    {
      (void)HAL_OSPI_DeInit(&st->hospi);
    }

  if (st->sem_init)
    {
      nxsem_destroy(&st->xfer_sem);
      st->sem_init = false;
    }

  memset(st, 0, sizeof(*st));
}

static os_result ospi_enable_quad_mode(stm32h7_ospi_flash_state *st)
{
  uint8_t sr2 = 0u;
  os_result res;

  res = ospi_read_reg(st, OSPI_CMD_READ_SR2, &sr2, 1u,
                      STM32H7_OSPI_PROBE_TIMEOUT_MS);
  if (res.code != OS_OK)
    {
      return res;
    }

  if ((sr2 & OSPI_SR2_QE) != 0u)
    {
      return OS_RESULT_OK;
    }

  /* Prefer volatile QE write (0x50 + 0x31): zero NV wear & zero t_W delay */
  if (st->cfg->volatile_qe_write)
    {
      res = ospi_send_simple_cmd(st, OSPI_CMD_WRITE_ENABLE_VSR,
                                 STM32H7_OSPI_PROBE_TIMEOUT_MS);
      if (res.code == OS_OK)
        {
          res = ospi_write_reg1(st, OSPI_CMD_WRITE_SR2,
                                (uint8_t)(sr2 | OSPI_SR2_QE),
                                STM32H7_OSPI_PROBE_TIMEOUT_MS);
        }

      if (res.code == OS_OK)
        {
          res = ospi_read_reg(st, OSPI_CMD_READ_SR2, &sr2, 1u,
                              STM32H7_OSPI_PROBE_TIMEOUT_MS);
          if (res.code == OS_OK && (sr2 & OSPI_SR2_QE) != 0u)
            {
              return OS_RESULT_OK;
            }
        }
    }

  /* Fallback to non-volatile WREN (0x06) + Write SR2 (0x31) + wait WIP == 0 */
  res = ospi_send_simple_cmd(st, OSPI_CMD_WRITE_ENABLE,
                             STM32H7_OSPI_PROBE_TIMEOUT_MS);
  if (res.code != OS_OK)
    {
      return res;
    }

  res = ospi_write_reg1(st, OSPI_CMD_WRITE_SR2,
                        (uint8_t)(sr2 | OSPI_SR2_QE),
                        STM32H7_OSPI_PROBE_TIMEOUT_MS);
  if (res.code != OS_OK)
    {
      return res;
    }

  res = ospi_wait_wip_clear(st, OS_DEADLINE_MS(200));
  if (res.code != OS_OK)
    {
      return res;
    }

  res = ospi_read_reg(st, OSPI_CMD_READ_SR2, &sr2, 1u,
                      STM32H7_OSPI_PROBE_TIMEOUT_MS);
  if (res.code != OS_OK)
    {
      return res;
    }

  if ((sr2 & OSPI_SR2_QE) == 0u)
    {
      return OSPI_ERR(OS_IO_ERROR, 53u);
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_ospi_flash_probe(
    const os_device_desc *dev,
    const struct stm32h7_ospi_flash_driver_config *cfg)
{
  stm32h7_ospi_flash_state *st;
  OSPIM_CfgTypeDef ospim_cfg;
  uint64_t ospi_ker_hz = 0u;
  uint8_t jedec_raw[3];
  uint32_t jedec_id;
  os_result res;

  if (dev == NULL)
    {
      return OSPI_ERR(OS_INVALID_ARGUMENT, 0u);
    }

  if (dev->drv_priv == 0u)
    {
      return OSPI_RES(OS_UNAVAILABLE);
    }

  st = (stm32h7_ospi_flash_state *)dev->drv_priv;
  if (st->probed)
    {
      return OSPI_RES(OS_ALREADY_EXISTS);
    }

  OS_TRY(validate_hw_config(cfg));

  res = os_device_clock_rate_hz(dev, 0u, &ospi_ker_hz);
  if (res.code != OS_OK || ospi_ker_hz == 0u)
    {
      syslog(LOG_ERR,
             "stm32h7_ospi_flash: failed to query OSPI kernel clock (code=%u)\n",
             (unsigned int)res.code);
      return OSPI_ERR(OS_CONFIG_CONFLICT, 13u);
    }

  memset(st, 0, sizeof(*st));
  st->backend.ops         = &g_stm32h7_ospi_mtd_ops;
  st->irq_listener.on_irq = stm32h7_ospi_isr;
  st->dev                 = dev;
  st->cfg                 = cfg;
  st->lock                = SP_UNLOCKED;

  if (nxsem_init(&st->xfer_sem, 0, 0) < 0)
    {
      memset(st, 0, sizeof(*st));
      return OSPI_ERR(OS_UNAVAILABLE, 14u);
    }
  (void)nxsem_set_protocol(&st->xfer_sem, SEM_PRIO_NONE);
  st->sem_init = true;

  /* 1. Enable shared I/O compensation (OCTOSPIx & OCTOSPIM AHB3 clocks are
   *    managed centrally via Stm32H7OspiFlashNode.Resources / stm32h7_rcc).
   */
  stm32h7_enable_io_compensation();

  /* 2. Configure OCTOSPIM I/O manager Port 1 or Port 2 (IO[3:0], CLK, NCS, no DQS) */
  st->hospi.Instance = (OCTOSPI_TypeDef *)cfg->reg_base;
  memset(&ospim_cfg, 0, sizeof(ospim_cfg));
  ospim_cfg.ClkPort     = cfg->io_port;
  ospim_cfg.DQSPort     = 0u;
  ospim_cfg.NCSPort     = cfg->io_port;
  ospim_cfg.IOLowPort   = (cfg->io_port == 1u) ?
                          HAL_OSPIM_IOPORT_1_LOW : HAL_OSPIM_IOPORT_2_LOW;
  ospim_cfg.IOHighPort  = HAL_OSPIM_IOPORT_NONE;
  ospim_cfg.Req2AckTime = 1u;

  if (HAL_OSPIM_Config(&st->hospi, &ospim_cfg,
                       STM32H7_OSPI_PROBE_TIMEOUT_MS) != HAL_OK)
    {
      syslog(LOG_ERR, "stm32h7_ospi_flash: HAL_OSPIM_Config failed (port=%u)\n",
             (unsigned int)cfg->io_port);
      ospi_probe_rollback(st);
      return OSPI_ERR(OS_IO_ERROR, 15u);
    }

  /* 3. Initialize OCTOSPI controller (explicit DelayBlockBypass for 100 MHz SDR) */
  st->hospi.Init.FifoThreshold         = 4u;
  st->hospi.Init.DualQuad              = HAL_OSPI_DUALQUAD_DISABLE;
  st->hospi.Init.MemoryType            = HAL_OSPI_MEMTYPE_MICRON;
  st->hospi.Init.DeviceSize            = cfg->device_size_pow2;
  st->hospi.Init.ChipSelectHighTime    = 2u;
  st->hospi.Init.FreeRunningClock      = HAL_OSPI_FREERUNCLK_DISABLE;
  st->hospi.Init.ClockMode             = HAL_OSPI_CLOCK_MODE_0;
  st->hospi.Init.WrapSize              = HAL_OSPI_WRAP_NOT_SUPPORTED;
  st->hospi.Init.ClockPrescaler        = cfg->clock_prescaler;
  st->hospi.Init.SampleShifting        = cfg->sample_shift_half ?
      HAL_OSPI_SAMPLE_SHIFTING_HALFCYCLE : HAL_OSPI_SAMPLE_SHIFTING_NONE;
  st->hospi.Init.DelayHoldQuarterCycle = HAL_OSPI_DHQC_DISABLE;
  st->hospi.Init.ChipSelectBoundary    = 0u;
  st->hospi.Init.DelayBlockBypass      = HAL_OSPI_DELAY_BLOCK_BYPASSED;
  st->hospi.Init.MaxTran               = 0u;
  st->hospi.Init.Refresh               = 0u;

  if (HAL_OSPI_Init(&st->hospi) != HAL_OK)
    {
      syslog(LOG_ERR, "stm32h7_ospi_flash: HAL_OSPI_Init failed\n");
      ospi_probe_rollback(st);
      return OSPI_ERR(OS_IO_ERROR, 16u);
    }

  /* 4. Attach OCTOSPI IRQ via shared IRQ provider (boot enables after probe) */
  if (cfg->transport_mode == OS_TRANSPORT_IRQ)
    {
      const struct stm32h7_irq_config *irq_cfg =
          stm32h7_find_irq_config(dev, 0u);

      if (irq_cfg == NULL || irq_cfg->irqn != (IRQn_Type)cfg->irqn)
        {
          syslog(LOG_ERR,
                 "stm32h7_ospi_flash: IRQ resource mismatch (cfg=%u)\n",
                 (unsigned int)cfg->irqn);
          ospi_probe_rollback(st);
          return OSPI_ERR(OS_INVALID_ARGUMENT, 21u);
        }

      res = os_device_irq_attach(dev, 0u, &st->irq_listener);
      if (res.code != OS_OK)
        {
          syslog(LOG_ERR,
                 "stm32h7_ospi_flash: os_device_irq_attach failed (code=%u)\n",
                 (unsigned int)res.code);
          ospi_probe_rollback(st);
          return res;
        }
      st->attached_irqn = irq_cfg->irqn;
      st->irq_attached  = true;
    }

  /* 5. 1-line soft reset: 0x66 -> 0x99 -> 50 us */
  res = ospi_send_simple_cmd(st, OSPI_CMD_ENABLE_RESET,
                             STM32H7_OSPI_PROBE_TIMEOUT_MS);
  if (res.code == OS_OK)
    {
      res = ospi_send_simple_cmd(st, OSPI_CMD_RESET_DEVICE,
                                 STM32H7_OSPI_PROBE_TIMEOUT_MS);
    }

  if (res.code != OS_OK)
    {
      syslog(LOG_ERR, "stm32h7_ospi_flash: soft reset failed\n");
      ospi_probe_rollback(st);
      return res;
    }

  os_typed_sleep_us(50u);

  /* 6. Read & strictly verify 24-bit JEDEC ID (0x9F) */
  memset(jedec_raw, 0, sizeof(jedec_raw));
  res = ospi_read_reg(st, OSPI_CMD_READ_JEDEC_ID, jedec_raw, 3u,
                      STM32H7_OSPI_PROBE_TIMEOUT_MS);
  if (res.code != OS_OK)
    {
      syslog(LOG_ERR, "stm32h7_ospi_flash: JEDEC ID read failed\n");
      ospi_probe_rollback(st);
      return res;
    }

  jedec_id = ((uint32_t)jedec_raw[0] << 16) |
             ((uint32_t)jedec_raw[1] << 8) |
             (uint32_t)jedec_raw[2];
  if (jedec_id != cfg->expected_jedec_id)
    {
      syslog(LOG_ERR,
             "stm32h7_ospi_flash: JEDEC ID mismatch (got=0x%06lx exp=0x%06lx)\n",
             (unsigned long)jedec_id,
             (unsigned long)cfg->expected_jedec_id);
      ospi_probe_rollback(st);
      return OSPI_ERR(OS_NOT_FOUND, jedec_id);
    }

  /* 7. Ensure Quad Enable (SR2.QE = 1), preferring volatile 0x50 + 0x31 */
  res = ospi_enable_quad_mode(st);
  if (res.code != OS_OK)
    {
      syslog(LOG_ERR,
             "stm32h7_ospi_flash: failed to enable Quad mode (code=%u)\n",
             (unsigned int)res.code);
      ospi_probe_rollback(st);
      return res;
    }

  st->info.total_bytes = (uint64_t)cfg->total_bytes;
  st->info.erase_size  = cfg->erase_size;
  st->info.page_size   = cfg->page_size;
  st->info.jedec_id    = jedec_id;
  st->info.xip_base    = cfg->xip_base;
  st->info.caps        = OS_MTD_CAP_XIP;
  st->probed           = true;

  /* 8. Register backend into OS_FAMILY_MTD */
  st->mtd_port = os_mtd_backend_register(dev, &st->backend);
  if (st->mtd_port == NULL)
    {
      syslog(LOG_ERR, "stm32h7_ospi_flash: os_mtd_backend_register failed\n");
      ospi_probe_rollback(st);
      return OSPI_ERR(OS_NO_MEMORY, 17u);
    }

  {
    uint64_t bus_hz = ospi_ker_hz / (uint64_t)cfg->clock_prescaler;
    syslog(LOG_INFO,
           "stm32h7_ospi_flash: ready port=%u mpu=%u jedec=0x%06lx size=%luMB xip=0x%08lx clk=%lu.%luMHz mode=%s\n",
           (unsigned int)cfg->io_port,
           (unsigned int)cfg->mpu_region,
           (unsigned long)jedec_id,
           (unsigned long)(cfg->total_bytes >> 20),
           (unsigned long)cfg->xip_base,
           (unsigned long)(bus_hz / UINT64_C(1000000)),
           (unsigned long)((bus_hz % UINT64_C(1000000)) / UINT64_C(100000)),
           cfg->transport_mode == OS_TRANSPORT_IRQ ? "irq" : "poll");
  }

  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_ospi_flash_driver,
                    struct stm32h7_ospi_flash_driver_config,
                    stm32h7_ospi_flash_priv_storage,
                    stm32h7_ospi_flash_probe);
