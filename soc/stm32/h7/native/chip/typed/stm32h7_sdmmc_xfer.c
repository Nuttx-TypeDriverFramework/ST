/* STM32H7 SDMMC Command, Data Transfer (Poll / IRQ / IDMA) & Quiesce Engine
 *
 * Strictly downward support TU (zero calls into stm32h7_sdmmc.c):
 *  - DWT-bounded DPSMACT / FIFORST / RXFIFOE waits via <stm32h7_dwt_wait.h>.
 *  - RM0468 §55.9.9 & §55.9.16 exact FIFORST sequence:
 *      DLEN=0 -> DCTRL=0 -> wait DPSMACT==0 -> (iff idle: IDMACTRL=DISABLE ->
 *      SET_BIT(DCTRL, FIFORST) -> wait FIFORST self-clear).
 *  - Any quiesce/halt failure latches port->hw_fault = true under port->lock
 *    (fail-closed rejecting exec_cmd / xfer_{poll,irq,dma} until cleared).
 *  - ISR exit __DSB() runs centrally in stm32h7_irq_trampoline() (ARM AN321).
 */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/sdmmc.h>
#include <nuttx/typed/backend/sync.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_clock.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7_dwt_wait.h>
#include <stm32h7xx_ll_sdmmc.h>

#include "stm32h7_sdmmc_internal.h"

#define STM32H7_SDMMC_QUIESCE_TIMEOUT_US     UINT32_C(2000)
#define STM32H7_SDMMC_QUIESCE_FALLBACK_ITERS UINT32_C(8192)

_Static_assert(STM32H7_SDMMC_MAX_DATA_BYTES == 65535u * OS_SDMMC_SECTOR_BYTES,
               "STM32H7_SDMMC_MAX_DATA_BYTES must equal 65535 * 512");
_Static_assert(STM32H7_SDMMC_MAX_DATA_BYTES <= SDMMC_MAX_DATA_LENGTH,
               "STM32H7_SDMMC_MAX_DATA_BYTES must fit 25-bit SDMMC DLEN");
_Static_assert(STM32H7_SDMMC_IT_IDMATE == 0x08000000UL,
               "STM32H7_SDMMC_IT_IDMATE must be bit 27");

typedef enum sdmmc_fifo_wait_rc
{
  SDMMC_WAIT_OK       = 0u,
  SDMMC_WAIT_DATA_ERR = 1u,
  SDMMC_WAIT_TIMEOUT  = 2u
} sdmmc_fifo_wait_rc;

typedef struct sdmmc_async_req
{
  os_sdmmc_cmd  *cmd;
  const uint8_t *tx_buf;
  uint8_t       *rx_buf;
  uintptr_t      dma_addr;
  uint32_t       byte_len;
  uint32_t       data_timeout_ms;
  os_deadline    deadline;
  uint8_t        block_size_log2;
  bool           use_dma;
  bool           is_rx;
} sdmmc_async_req;

static inline bool sdmmc_abort_flag_is_set(const volatile bool *abort_flag)
{
  return abort_flag != NULL && __atomic_load_n(abort_flag, __ATOMIC_ACQUIRE);
}

static os_result sdmmc_data_err_result(uint32_t sta)
{
  return (sta & SDMMC_FLAG_DTIMEOUT) != 0u ?
         SDMMC_HW_RES_DET(OS_TIMEOUT, sta) :
         SDMMC_HW_RES_DET(OS_IO_ERROR, sta);
}

/* Bounded RXFIFOE wait for IDMA RX DATAEND (RM0468 §55.9.10).
 * Inspects DATA_ERR_FLAGS first so simultaneous error + RXFIFOE is never masked.
 */
static sdmmc_fifo_wait_rc wait_sdmmc_rxfifo_empty_locked(SDMMC_TypeDef *sdmmcx)
{
  stm32h7_dwt_wait_t wait;

  stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                         STM32H7_SDMMC_QUIESCE_TIMEOUT_US,
                         STM32H7_SDMMC_QUIESCE_FALLBACK_ITERS);
  for (;;)
    {
      uint32_t sta = READ_REG(sdmmcx->STA);
      if ((sta & STM32H7_SDMMC_DATA_ERR_FLAGS) != 0u)
        {
          return SDMMC_WAIT_DATA_ERR;
        }
      if ((sta & SDMMC_FLAG_RXFIFOE) != 0u)
        {
          return SDMMC_WAIT_OK;
        }
      if (stm32h7_dwt_wait_expired(&wait))
        {
          return SDMMC_WAIT_TIMEOUT;
        }
    }
}

static bool wait_sdmmc_dpsm_idle_locked(SDMMC_TypeDef *sdmmcx)
{
  stm32h7_dwt_wait_t wait;

  stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                         STM32H7_SDMMC_QUIESCE_TIMEOUT_US,
                         STM32H7_SDMMC_QUIESCE_FALLBACK_ITERS);
  for (;;)
    {
      if (!__SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_DPSMACT))
        {
          return true;
        }
      if (stm32h7_dwt_wait_expired(&wait))
        {
          return false;
        }
    }
}

/* ST ll_sdmmc.h omits DPSM-reset and IDMACTRL APIs; RM0468 §55.9.16 requires
 * DPSMACT == 0 strictly BEFORE clearing IDMAEN.
 */
static bool quiesce_dpsm_idma_locked(SDMMC_TypeDef *sdmmcx)
{
  bool idle;

  WRITE_REG(sdmmcx->DLEN, 0u);
  WRITE_REG(sdmmcx->DCTRL, 0u);
  idle = wait_sdmmc_dpsm_idle_locked(sdmmcx);
  if (idle)
    {
      WRITE_REG(sdmmcx->IDMACTRL, SDMMC_DISABLE_IDMA);
    }

  return idle;
}

/* RM0468 §55.9.9 & §55.9.16 exact FIFORST sequence:
 *   DCTRL = 0 -> wait DPSMACT == 0 -> (iff idle: IDMACTRL = DISABLE ->
 *   SET_BIT(DCTRL, FIFORST) -> wait self-clear).
 */
static bool sdmmc_reset_dpsm_and_fifo_locked(SDMMC_TypeDef *sdmmcx)
{
  stm32h7_dwt_wait_t wait;

  if (!quiesce_dpsm_idma_locked(sdmmcx))
    {
      return false;
    }

  SET_BIT(sdmmcx->DCTRL, SDMMC_DCTRL_FIFORST);
  stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                         STM32H7_SDMMC_QUIESCE_TIMEOUT_US,
                         STM32H7_SDMMC_QUIESCE_FALLBACK_ITERS);
  for (;;)
    {
      if ((READ_REG(sdmmcx->DCTRL) & SDMMC_DCTRL_FIFORST) == 0u)
        {
          return true;
        }
      if (stm32h7_dwt_wait_expired(&wait))
        {
          return false;
        }
    }
}

bool stm32h7_sdmmc_abort_halt_hw_locked(SDMMC_TypeDef *sdmmcx)
{
  bool halted;

  __SDMMC_DISABLE_IT(sdmmcx, STM32H7_SDMMC_ALL_XFER_IT);
  WRITE_REG(sdmmcx->CMD, 0u);
  halted = sdmmc_reset_dpsm_and_fifo_locked(sdmmcx);
  __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_FLAGS);
  __DSB();
  return halted;
}

static bool reset_poll_dpsm(SDMMC_TypeDef *sdmmcx)
{
  bool halted;

  WRITE_REG(sdmmcx->CMD, 0u);
  halted = sdmmc_reset_dpsm_and_fifo_locked(sdmmcx);
  __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_DATA_FLAGS);
  return halted;
}

bool stm32h7_sdmmc_abort_halt_internal(stm32h7_sdmmc_port *port)
{
  irqstate_t flags;
  bool halted;
  bool wake_busy;

  flags = spin_lock_irqsave(&port->lock);
  halted = stm32h7_sdmmc_abort_halt_hw_locked(port->sdmmcx);
  port->hw_fault = !halted;
  sdmmc_clear_xfer_locked(port);
  wake_busy = (port->busy_state == SDMMC_BUSY_WAITING);
  port->busy_state = SDMMC_BUSY_IDLE;
  spin_unlock_irqrestore(&port->lock, flags);

  if (wake_busy)
    {
      (void)nxsem_post(&port->busy_sem);
    }

  return halted;
}

void stm32h7_sdmmc_abort_halt(os_sdmmc_hc_backend *hc)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);

  if (!sdmmc_flag_get(port, SDMMC_PF_BUS_ACQUIRED) || port->sdmmcx == NULL)
    {
      return;
    }

  (void)stm32h7_sdmmc_abort_halt_internal(port);
}

/* Pure semaphore wakeup hook (zero hardware register access) */
void stm32h7_sdmmc_wake_waiters(os_sdmmc_hc_backend *hc)
{
  stm32h7_sdmmc_port *port;
  irqstate_t flags;
  bool wake_busy;

  if (hc == NULL)
    {
      return;
    }

  port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  flags = spin_lock_irqsave(&port->lock);
  wake_busy = (port->busy_state == SDMMC_BUSY_WAITING);
  spin_unlock_irqrestore(&port->lock, flags);

  if (wake_busy)
    {
      (void)nxsem_post(&port->busy_sem);
    }
}

/* Shared 8-word (32 B) FIFO burst & tail helpers (zero SDMMC_GetFIFOCount). */
static bool sdmmc_fifo_read_burst(SDMMC_TypeDef *sdmmcx,
                                  uint8_t *rx_buf,
                                  uint32_t total_len,
                                  uint32_t *offset)
{
  bool progressed = false;

  while ((total_len - *offset) >= 32u &&
         __SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_RXFIFOHF))
    {
      uint32_t i;
      for (i = 0u; i < 8u; i++)
        {
          uint32_t word = SDMMC_ReadFIFO(sdmmcx);
          memcpy(&rx_buf[*offset], &word, 4u);
          *offset += 4u;
        }
      progressed = true;
    }

  return progressed;
}

static bool sdmmc_fifo_read_tail(SDMMC_TypeDef *sdmmcx,
                                 uint8_t *rx_buf,
                                 uint32_t total_len,
                                 uint32_t *offset)
{
  bool progressed = false;

  while (*offset < total_len &&
         !__SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_RXFIFOE))
    {
      uint32_t word = SDMMC_ReadFIFO(sdmmcx);
      uint32_t chunk = (total_len - *offset) >= 4u ? 4u : (total_len - *offset);
      memcpy(&rx_buf[*offset], &word, chunk);
      *offset += chunk;
      progressed = true;
    }

  return progressed;
}

static bool sdmmc_fifo_write_burst(SDMMC_TypeDef *sdmmcx,
                                   const uint8_t *tx_buf,
                                   uint32_t total_len,
                                   uint32_t *offset)
{
  bool progressed = false;

  while ((total_len - *offset) >= 32u &&
         __SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_TXFIFOHE))
    {
      uint32_t i;
      for (i = 0u; i < 8u; i++)
        {
          uint32_t word = 0u;
          memcpy(&word, &tx_buf[*offset], 4u);
          (void)SDMMC_WriteFIFO(sdmmcx, &word);
          *offset += 4u;
        }
      progressed = true;
    }

  return progressed;
}

static bool sdmmc_fifo_write_tail(SDMMC_TypeDef *sdmmcx,
                                  const uint8_t *tx_buf,
                                  uint32_t total_len,
                                  uint32_t *offset,
                                  bool require_he_only)
{
  bool progressed = false;

  if (require_he_only)
    {
      /* When < 8 words remain and TXFIFOHE guarantees >= 8 free FIFO slots */
      if (*offset < total_len &&
          (total_len - *offset) < 32u &&
          __SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_TXFIFOHE))
        {
          while (*offset < total_len)
            {
              uint32_t word = 0u;
              memcpy(&word, &tx_buf[*offset], 4u);
              (void)SDMMC_WriteFIFO(sdmmcx, &word);
              *offset += 4u;
              progressed = true;
            }
        }
      return progressed;
    }

  while (*offset < total_len &&
         !__SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_TXFIFOF))
    {
      uint32_t word = 0u;
      uint32_t chunk = (total_len - *offset) >= 4u ? 4u : (total_len - *offset);
      memcpy(&word, &tx_buf[*offset], chunk);
      (void)SDMMC_WriteFIFO(sdmmcx, &word);
      *offset += chunk;
      progressed = true;
    }

  return progressed;
}

static bool map_block_size(uint8_t block_size_log2, uint32_t *out_dblocksize)
{
  static const uint32_t k_block_sizes[15] =
  {
    SDMMC_DATABLOCK_SIZE_1B,     SDMMC_DATABLOCK_SIZE_2B,
    SDMMC_DATABLOCK_SIZE_4B,     SDMMC_DATABLOCK_SIZE_8B,
    SDMMC_DATABLOCK_SIZE_16B,    SDMMC_DATABLOCK_SIZE_32B,
    SDMMC_DATABLOCK_SIZE_64B,    SDMMC_DATABLOCK_SIZE_128B,
    SDMMC_DATABLOCK_SIZE_256B,   SDMMC_DATABLOCK_SIZE_512B,
    SDMMC_DATABLOCK_SIZE_1024B,  SDMMC_DATABLOCK_SIZE_2048B,
    SDMMC_DATABLOCK_SIZE_4096B,  SDMMC_DATABLOCK_SIZE_8192B,
    SDMMC_DATABLOCK_SIZE_16384B
  };

  if (block_size_log2 >= 15u)
    {
      return false;
    }

  *out_dblocksize = k_block_sizes[block_size_log2];
  return true;
}

static uint32_t compute_dtimer_cycles(uint32_t bus_hz, uint32_t timeout_ms)
{
  uint32_t eff_hz = bus_hz > 0u ? bus_hz : STM32H7_SDMMC_IDENT_MAX_HZ;
  uint32_t eff_ms = timeout_ms > 0u ? timeout_ms : 500u;
  uint64_t cycles = ((uint64_t)eff_hz * (uint64_t)eff_ms + 999ULL) / 1000ULL;

  return (cycles == 0ULL || cycles > 0xFFFFFFFFULL) ?
         0xFFFFFFFFu : (uint32_t)cycles;
}

static void config_block_dpsm(SDMMC_TypeDef *sdmmcx,
                              uint32_t bus_hz,
                              uint32_t data_timeout_ms,
                              uint32_t byte_len,
                              uint32_t dblocksize,
                              bool is_rx)
{
  SDMMC_DataInitTypeDef dcfg;

  memset(&dcfg, 0, sizeof(dcfg));
  dcfg.DataTimeOut   = compute_dtimer_cycles(bus_hz, data_timeout_ms);
  dcfg.DataLength    = byte_len;
  dcfg.DataBlockSize = dblocksize;
  dcfg.TransferDir   = is_rx ? SDMMC_TRANSFER_DIR_TO_SDMMC :
                               SDMMC_TRANSFER_DIR_TO_CARD;
  dcfg.TransferMode  = SDMMC_TRANSFER_MODE_BLOCK;
  dcfg.DPSM          = SDMMC_DPSM_DISABLE;
  (void)SDMMC_ConfigData(sdmmcx, &dcfg);
}

static os_result decode_data_r1_error(uint32_t r1)
{
  /* SD Spec §4.3.5.1: informational ERASE_RESET is non-fatal on data commands */
  uint32_t err = r1 & (SDMMC_OCR_ERRORBITS & ~SDMMC_OCR_ERASE_RESET);

  if (err == 0u)
    {
      return OS_RESULT_OK;
    }
  if ((err & SDMMC_OCR_WRITE_PROT_VIOLATION) != 0u)
    {
      return SDMMC_HW_RES_DET(OS_PERMISSION_DENIED, err);
    }
  if ((err & (SDMMC_OCR_ADDR_OUT_OF_RANGE |
              SDMMC_OCR_ADDR_MISALIGNED |
              SDMMC_OCR_BLOCK_LEN_ERR)) != 0u)
    {
      return SDMMC_HW_RES_DET(OS_INVALID_ARGUMENT, err);
    }

  return SDMMC_HW_RES_DET(OS_IO_ERROR, err);
}

static bool sdmmc_map_resp_kind(os_sdmmc_resp_kind kind,
                                uint32_t *out_resp,
                                uint32_t *out_wait_flags)
{
  switch (kind)
    {
      case OS_SDMMC_RESP_NONE:
        *out_resp = SDMMC_RESPONSE_NO;
        *out_wait_flags = SDMMC_FLAG_CMDSENT | SDMMC_FLAG_CTIMEOUT;
        return true;

      case OS_SDMMC_RESP_R2:
        *out_resp = SDMMC_RESPONSE_LONG;
        *out_wait_flags = SDMMC_FLAG_CMDREND | SDMMC_FLAG_CCRCFAIL |
                          SDMMC_FLAG_CTIMEOUT;
        return true;

      case OS_SDMMC_RESP_R1:
      case OS_SDMMC_RESP_R1B:
      case OS_SDMMC_RESP_R3:
      case OS_SDMMC_RESP_R6:
      case OS_SDMMC_RESP_R7:
        *out_resp = SDMMC_RESPONSE_SHORT;
        *out_wait_flags = SDMMC_FLAG_CMDREND | SDMMC_FLAG_CCRCFAIL |
                          SDMMC_FLAG_CTIMEOUT;
        return true;

      default:
        return false;
    }
}

static os_result send_cmd_and_wait_resp(SDMMC_TypeDef *sdmmcx,
                                        os_sdmmc_cmd *cmd,
                                        bool is_data_cmd,
                                        os_deadline deadline,
                                        const volatile bool *abort_flag)
{
  SDMMC_CmdInitTypeDef ccfg;
  uint32_t resp_type = 0u;
  uint32_t wait_flags = 0u;
  uint32_t sta;
  bool is_abort_cmd;

  if (cmd == NULL || cmd->cmd_index >= 64u ||
      !sdmmc_map_resp_kind(cmd->resp_kind, &resp_type, &wait_flags))
    {
      return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (sdmmc_abort_flag_is_set(abort_flag))
    {
      return SDMMC_HW_RES(OS_CANCELLED);
    }

  memset(&ccfg, 0, sizeof(ccfg));
  ccfg.Argument         = cmd->arg;
  ccfg.CmdIndex         = cmd->cmd_index;
  ccfg.Response         = resp_type;
  ccfg.WaitForInterrupt = SDMMC_WAIT_NO;
  ccfg.CPSM             = SDMMC_CPSM_ENABLE;

  is_abort_cmd = (cmd->flags & OS_SDMMC_CMD_FLAG_ABORT_XFER) != 0u;

  /* Clear SDMMC_STATIC_CMD_FLAGS (incl. BUSYD0END) BEFORE sending command */
  __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_CMD_FLAGS | SDMMC_FLAG_DABORT);

  if (is_data_cmd)
    {
      __SDMMC_CMDTRANS_ENABLE(sdmmcx);
    }
  else
    {
      __SDMMC_CMDTRANS_DISABLE(sdmmcx);
    }

  if (is_abort_cmd)
    {
      __SDMMC_CMDSTOP_ENABLE(sdmmcx);
    }
  else
    {
      __SDMMC_CMDSTOP_DISABLE(sdmmcx);
    }

  (void)SDMMC_SendCommand(sdmmcx, &ccfg);

  for (;;)
    {
      sta = READ_REG(sdmmcx->STA);
      if ((sta & wait_flags) != 0u && (sta & SDMMC_FLAG_CMDACT) == 0u)
        {
          break;
        }
      if (sdmmc_abort_flag_is_set(abort_flag))
        {
          WRITE_REG(sdmmcx->CMD, 0u);
          __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_CMD_FLAGS | SDMMC_FLAG_DABORT);
          return SDMMC_HW_RES(OS_CANCELLED);
        }
      if (os_typed_deadline_expired(deadline))
        {
          WRITE_REG(sdmmcx->CMD, 0u);
          __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_CMD_FLAGS | SDMMC_FLAG_DABORT);
          return SDMMC_HW_RES(OS_TIMEOUT);
        }
    }

  if (is_abort_cmd)
    {
      __SDMMC_CMDSTOP_DISABLE(sdmmcx);
    }

  /* Clear ONLY command completion flags — NEVER SDMMC_FLAG_BUSYD0END */
  __SDMMC_CLEAR_FLAG(sdmmcx, STM32H7_SDMMC_CMD_DONE_FLAGS);

  if ((sta & SDMMC_FLAG_CTIMEOUT) != 0u)
    {
      return SDMMC_HW_RES_DET(OS_TIMEOUT, sta);
    }
  if ((sta & SDMMC_FLAG_CCRCFAIL) != 0u && cmd->resp_kind != OS_SDMMC_RESP_R3)
    {
      return SDMMC_HW_RES_DET(OS_IO_ERROR, sta);
    }
  if (cmd->resp_kind == OS_SDMMC_RESP_NONE)
    {
      return OS_RESULT_OK;
    }
  if (cmd->resp_kind == OS_SDMMC_RESP_R2)
    {
      cmd->resp[0] = SDMMC_GetResponse(sdmmcx, SDMMC_RESP1);
      cmd->resp[1] = SDMMC_GetResponse(sdmmcx, SDMMC_RESP2);
      cmd->resp[2] = SDMMC_GetResponse(sdmmcx, SDMMC_RESP3);
      cmd->resp[3] = SDMMC_GetResponse(sdmmcx, SDMMC_RESP4);
      return OS_RESULT_OK;
    }
  if (cmd->resp_kind != OS_SDMMC_RESP_R3 &&
      SDMMC_GetCommandResponse(sdmmcx) != cmd->cmd_index)
    {
      return SDMMC_HW_RES_DET(OS_IO_ERROR, SDMMC_GetCommandResponse(sdmmcx));
    }

  cmd->resp[0] = SDMMC_GetResponse(sdmmcx, SDMMC_RESP1);
  return OS_RESULT_OK;
}

os_result stm32h7_sdmmc_exec_cmd(os_sdmmc_hc_backend *hc,
                                 os_sdmmc_cmd *cmd,
                                 os_deadline deadline,
                                 const volatile bool *abort_flag)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  irqstate_t flags;
  bool faulted;

  if (!sdmmc_flag_get(port, SDMMC_PF_BUS_ACQUIRED))
    {
      return SDMMC_HW_RES(OS_INVALID_CONTEXT);
    }

  flags = spin_lock_irqsave(&port->lock);
  faulted = port->hw_fault;
  spin_unlock_irqrestore(&port->lock, flags);
  if (faulted)
    {
      return SDMMC_HW_RES(OS_IO_ERROR);
    }

  return send_cmd_and_wait_resp(
      port->sdmmcx,
      cmd,
      (cmd != NULL && (cmd->flags & OS_SDMMC_CMD_FLAG_DATA_XFER) != 0u),
      deadline,
      abort_flag);
}

static inline bool sdmmc_d0_is_ready(SDMMC_TypeDef *sdmmcx)
{
  return !__SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0) ||
         __SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0END);
}

static os_result sdmmc_poll_d0_until(SDMMC_TypeDef *sdmmcx,
                                     os_deadline deadline,
                                     const volatile bool *abort_flag,
                                     uint64_t spin_until_ns,
                                     uint32_t sleep_us,
                                     bool *out_done)
{
  *out_done = false;
  for (;;)
    {
      if (sdmmc_abort_flag_is_set(abort_flag))
        {
          return SDMMC_HW_RES(OS_CANCELLED);
        }
      if (sdmmc_d0_is_ready(sdmmcx))
        {
          __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0END);
          *out_done = true;
          return OS_RESULT_OK;
        }
      if (os_typed_deadline_expired(deadline))
        {
          return SDMMC_HW_RES(OS_TIMEOUT);
        }
      if (sleep_us == 0u)
        {
          if (os_typed_now_ns() >= spin_until_ns)
            {
              return OS_RESULT_OK;
            }
        }
      else
        {
          os_typed_sleep_us(sleep_us);
        }
    }
}

static os_result sdmmc_wait_busy_irq(stm32h7_sdmmc_port *port,
                                     os_deadline deadline,
                                     const volatile bool *abort_flag)
{
  SDMMC_TypeDef *sdmmcx = port->sdmmcx;
  irqstate_t flags;

  os_typed_sem_drain(&port->busy_sem);

  flags = spin_lock_irqsave(&port->lock);
  if (port->hw_fault)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SDMMC_HW_RES(OS_IO_ERROR);
    }
  if (sdmmc_abort_flag_is_set(abort_flag))
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SDMMC_HW_RES(OS_CANCELLED);
    }

  port->busy_state = SDMMC_BUSY_WAITING;
  __SDMMC_ENABLE_IT(sdmmcx, SDMMC_IT_BUSYD0END);
  if (sdmmc_d0_is_ready(sdmmcx))
    {
      __SDMMC_DISABLE_IT(sdmmcx, SDMMC_IT_BUSYD0END);
      __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0END);
      port->busy_state = SDMMC_BUSY_IDLE;
      spin_unlock_irqrestore(&port->lock, flags);
      return OS_RESULT_OK;
    }
  spin_unlock_irqrestore(&port->lock, flags);

  for (;;)
    {
      os_result wait_res = os_typed_sem_wait_deadline(&port->busy_sem,
                                                      deadline,
                                                      OS_DOMAIN_STORAGE);
      os_result done_res = OS_RESULT_OK;
      bool finish = true;

      flags = spin_lock_irqsave(&port->lock);
      if (port->hw_fault)
        {
          done_res = SDMMC_HW_RES(OS_IO_ERROR);
        }
      else if (sdmmc_abort_flag_is_set(abort_flag) ||
               port->busy_state == SDMMC_BUSY_IDLE)
        {
          done_res = SDMMC_HW_RES(OS_CANCELLED);
        }
      else if (port->busy_state == SDMMC_BUSY_DONE || sdmmc_d0_is_ready(sdmmcx))
        {
          __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0END);
          done_res = OS_RESULT_OK;
        }
      else if (wait_res.code != OS_OK)
        {
          done_res = wait_res;
        }
      else
        {
          finish = false;
        }

      if (finish)
        {
          __SDMMC_DISABLE_IT(sdmmcx, SDMMC_IT_BUSYD0END);
          port->busy_state = SDMMC_BUSY_IDLE;
          spin_unlock_irqrestore(&port->lock, flags);
          os_typed_sem_drain(&port->busy_sem);
          return done_res;
        }
      spin_unlock_irqrestore(&port->lock, flags);
    }
}

os_result stm32h7_sdmmc_wait_busy(os_sdmmc_hc_backend *hc,
                                  os_deadline deadline,
                                  const volatile bool *abort_flag)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  SDMMC_TypeDef *sdmmcx = port->sdmmcx;
  irqstate_t flags;
  bool faulted;
  bool done = false;

  if (!sdmmc_flag_get(port, SDMMC_PF_BUS_ACQUIRED))
    {
      return SDMMC_HW_RES(OS_INVALID_CONTEXT);
    }

  flags = spin_lock_irqsave(&port->lock);
  faulted = port->hw_fault;
  spin_unlock_irqrestore(&port->lock, flags);
  if (faulted)
    {
      return SDMMC_HW_RES(OS_IO_ERROR);
    }

  if (sdmmc_abort_flag_is_set(abort_flag))
    {
      return SDMMC_HW_RES(OS_CANCELLED);
    }

  if (!__SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0))
    {
      __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0END);
      return OS_RESULT_OK;
    }

  /* <= 50 us fast spin before sleeping / arming BUSYD0END IRQ */
  OS_TRY(sdmmc_poll_d0_until(sdmmcx, deadline, abort_flag,
                             os_typed_now_ns() + UINT64_C(50000), 0u, &done));
  if (done)
    {
      return OS_RESULT_OK;
    }

  if (port->transport_mode == OS_TRANSPORT_POLL)
    {
      return sdmmc_poll_d0_until(sdmmcx, deadline, abort_flag, 0u, 200u, &done);
    }

  return sdmmc_wait_busy_irq(port, deadline, abort_flag);
}

static os_result sdmmc_poll_fifo_loop(SDMMC_TypeDef *sdmmcx,
                                      const uint8_t *tx_buf,
                                      uint8_t *rx_buf,
                                      uint32_t byte_len,
                                      os_deadline deadline,
                                      const volatile bool *abort_flag,
                                      uint32_t *out_offset)
{
  uint32_t offset = 0u;

  for (;;)
    {
      bool progressed;

      if (rx_buf != NULL)
        {
          progressed = sdmmc_fifo_read_burst(sdmmcx, rx_buf, byte_len, &offset);
          progressed |= sdmmc_fifo_read_tail(sdmmcx, rx_buf, byte_len, &offset);
        }
      else
        {
          progressed = sdmmc_fifo_write_burst(sdmmcx, tx_buf, byte_len, &offset);
          progressed |= sdmmc_fifo_write_tail(sdmmcx, tx_buf, byte_len, &offset,
                                              false);
        }

      if (__SDMMC_GET_FLAG(sdmmcx,
                           STM32H7_SDMMC_DATA_ERR_FLAGS | SDMMC_FLAG_DATAEND))
        {
          if (rx_buf != NULL)
            {
              (void)sdmmc_fifo_read_tail(sdmmcx, rx_buf, byte_len, &offset);
            }
          *out_offset = offset;
          return OS_RESULT_OK;
        }

      if (!progressed)
        {
          if (sdmmc_abort_flag_is_set(abort_flag))
            {
              return SDMMC_HW_RES(OS_CANCELLED);
            }
          if (os_typed_deadline_expired(deadline))
            {
              return SDMMC_HW_RES(OS_TIMEOUT);
            }
        }
    }
}

os_result stm32h7_sdmmc_xfer_poll(os_sdmmc_hc_backend *hc,
                                  os_sdmmc_cmd *cmd,
                                  const uint8_t *tx_buf,
                                  uint8_t *rx_buf,
                                  uint32_t byte_len,
                                  uint8_t block_size_log2,
                                  uint32_t data_timeout_ms,
                                  os_deadline deadline,
                                  const volatile bool *abort_flag)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  SDMMC_TypeDef *sdmmcx = port->sdmmcx;
  uint32_t dblocksize = 0u;
  uint32_t offset = 0u;
  uint32_t sta;
  irqstate_t flags;
  os_result res;

  if (!sdmmc_flag_get(port, SDMMC_PF_BUS_ACQUIRED) ||
      cmd == NULL || byte_len == 0u ||
      byte_len > STM32H7_SDMMC_MAX_DATA_BYTES ||
      ((tx_buf == NULL) == (rx_buf == NULL)) ||
      !map_block_size(block_size_log2, &dblocksize) ||
      (byte_len % (UINT32_C(1) << block_size_log2)) != 0u)
    {
      return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&port->lock);
  if (port->hw_fault)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SDMMC_HW_RES(OS_IO_ERROR);
    }
  if (!quiesce_dpsm_idma_locked(sdmmcx))
    {
      port->hw_fault = true;
      sdmmc_clear_xfer_locked(port);
      spin_unlock_irqrestore(&port->lock, flags);
      return SDMMC_HW_RES(OS_IO_ERROR);
    }
  __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_FLAGS);
  spin_unlock_irqrestore(&port->lock, flags);

  config_block_dpsm(sdmmcx, port->bus_hz, data_timeout_ms,
                    byte_len, dblocksize, rx_buf != NULL);

  res = send_cmd_and_wait_resp(sdmmcx, cmd, true, deadline, abort_flag);
  if (res.code == OS_OK)
    {
      res = decode_data_r1_error(cmd->resp[0]);
    }
  if (res.code == OS_OK)
    {
      res = sdmmc_poll_fifo_loop(sdmmcx, tx_buf, rx_buf, byte_len,
                                 deadline, abort_flag, &offset);
    }
  if (res.code != OS_OK)
    {
      if (!reset_poll_dpsm(sdmmcx))
        {
          flags = spin_lock_irqsave(&port->lock);
          port->hw_fault = true;
          spin_unlock_irqrestore(&port->lock, flags);
        }
      return res;
    }

  sta = READ_REG(sdmmcx->STA);
  if (!reset_poll_dpsm(sdmmcx))
    {
      flags = spin_lock_irqsave(&port->lock);
      port->hw_fault = true;
      spin_unlock_irqrestore(&port->lock, flags);
      return SDMMC_HW_RES_DET(OS_IO_ERROR, sta);
    }

  if ((sta & STM32H7_SDMMC_DATA_ERR_FLAGS) != 0u)
    {
      return sdmmc_data_err_result(sta);
    }
  if (offset < byte_len)
    {
      return SDMMC_HW_RES_DET(OS_IO_ERROR, sta);
    }

  return OS_RESULT_OK;
}

static os_result sdmmc_start_async_xfer(stm32h7_sdmmc_port *port,
                                        const sdmmc_async_req *req)
{
  SDMMC_TypeDef *sdmmcx = port->sdmmcx;
  uint32_t dblocksize = 0u;
  uint32_t it_mask;
  os_deadline cmd_dl;
  irqstate_t flags;
  os_result res;

  if (!sdmmc_flag_get(port, SDMMC_PF_BUS_ACQUIRED) ||
      req->cmd == NULL || req->byte_len == 0u ||
      req->byte_len > STM32H7_SDMMC_MAX_DATA_BYTES ||
      (req->byte_len & 3u) != 0u ||
      !map_block_size(req->block_size_log2, &dblocksize) ||
      (req->byte_len % (UINT32_C(1) << req->block_size_log2)) != 0u)
    {
      return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (req->use_dma)
    {
      if (req->dma_addr == 0u || (req->dma_addr & 3u) != 0u)
        {
          return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
        }
    }
  else if ((req->tx_buf == NULL) == (req->rx_buf == NULL))
    {
      return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&port->lock);
  if (port->hw_fault)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SDMMC_HW_RES(OS_IO_ERROR);
    }
  if (port->xfer_mode != SDMMC_XFER_IDLE)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SDMMC_HW_RES(OS_BUSY);
    }
  if (__atomic_load_n(&port->slot.abort_requested, __ATOMIC_ACQUIRE))
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SDMMC_HW_RES(OS_CANCELLED);
    }

  __SDMMC_DISABLE_IT(sdmmcx, STM32H7_SDMMC_ALL_XFER_IT);
  if (!quiesce_dpsm_idma_locked(sdmmcx))
    {
      port->hw_fault = true;
      sdmmc_clear_xfer_locked(port);
      spin_unlock_irqrestore(&port->lock, flags);
      return SDMMC_HW_RES(OS_IO_ERROR);
    }

  port->xfer_mode   = req->use_dma ?
                      (req->is_rx ? SDMMC_XFER_DMA_RX : SDMMC_XFER_DMA_TX) :
                      (req->is_rx ? SDMMC_XFER_IRQ_RX : SDMMC_XFER_IRQ_TX);
  port->tx_buf      = req->use_dma ? NULL : req->tx_buf;
  port->rx_buf      = req->use_dma ? NULL : req->rx_buf;
  port->xfer_len    = req->byte_len;
  port->xfer_offset = 0u;
  __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_FLAGS);
  spin_unlock_irqrestore(&port->lock, flags);

  config_block_dpsm(sdmmcx, port->bus_hz, req->data_timeout_ms,
                    req->byte_len, dblocksize, req->is_rx);

  if (req->use_dma)
    {
      /* Match ST HAL ordering: enable CMDTRANS before IDMABASE0 & IDMAEN */
      __SDMMC_CMDTRANS_ENABLE(sdmmcx);
      WRITE_REG(sdmmcx->IDMABASE0, (uint32_t)req->dma_addr);
      WRITE_REG(sdmmcx->IDMACTRL, SDMMC_ENABLE_IDMA_SINGLE_BUFF);
      __DSB();
    }

  cmd_dl = OS_DEADLINE_MS(req->data_timeout_ms > 0u ? req->data_timeout_ms : 500u);
  if (req->deadline.monotonic_ns < cmd_dl.monotonic_ns)
    {
      cmd_dl = req->deadline;
    }

  res = send_cmd_and_wait_resp(sdmmcx, req->cmd, true, cmd_dl,
                               &port->slot.abort_requested);
  if (res.code == OS_OK)
    {
      res = decode_data_r1_error(req->cmd->resp[0]);
    }
  if (res.code != OS_OK)
    {
      flags = spin_lock_irqsave(&port->lock);
      if (!stm32h7_sdmmc_abort_halt_hw_locked(sdmmcx))
        {
          port->hw_fault = true;
        }
      sdmmc_clear_xfer_locked(port);
      spin_unlock_irqrestore(&port->lock, flags);
      return res;
    }

  it_mask = SDMMC_IT_DCRCFAIL | SDMMC_IT_DTIMEOUT |
            SDMMC_IT_RXOVERR  | SDMMC_IT_TXUNDERR | SDMMC_IT_DATAEND;
  it_mask |= req->use_dma ? STM32H7_SDMMC_IT_IDMATE :
             (req->is_rx ? SDMMC_IT_RXFIFOHF : SDMMC_IT_TXFIFOHE);

  flags = spin_lock_irqsave(&port->lock);
  if (port->xfer_mode == SDMMC_XFER_IDLE ||
      __atomic_load_n(&port->slot.abort_requested, __ATOMIC_ACQUIRE))
    {
      if (!stm32h7_sdmmc_abort_halt_hw_locked(sdmmcx))
        {
          port->hw_fault = true;
        }
      sdmmc_clear_xfer_locked(port);
      spin_unlock_irqrestore(&port->lock, flags);
      return SDMMC_HW_RES(OS_CANCELLED);
    }
  __SDMMC_ENABLE_IT(sdmmcx, it_mask);
  spin_unlock_irqrestore(&port->lock, flags);
  return OS_RESULT_OK;
}

os_result stm32h7_sdmmc_xfer_irq(os_sdmmc_hc_backend *hc,
                                 os_sdmmc_cmd *cmd,
                                 const uint8_t *tx_buf,
                                 uint8_t *rx_buf,
                                 uint32_t byte_len,
                                 uint8_t block_size_log2,
                                 uint32_t data_timeout_ms,
                                 os_deadline deadline)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  sdmmc_async_req req;

  memset(&req, 0, sizeof(req));
  req.cmd             = cmd;
  req.tx_buf          = tx_buf;
  req.rx_buf          = rx_buf;
  req.byte_len        = byte_len;
  req.data_timeout_ms = data_timeout_ms;
  req.deadline        = deadline;
  req.block_size_log2 = block_size_log2;
  req.use_dma         = false;
  req.is_rx           = (rx_buf != NULL);
  return sdmmc_start_async_xfer(port, &req);
}

os_result stm32h7_sdmmc_xfer_dma(os_sdmmc_hc_backend *hc,
                                 os_sdmmc_cmd *cmd,
                                 uintptr_t safe_dma_addr,
                                 bool is_rx,
                                 uint32_t byte_len,
                                 uint8_t block_size_log2,
                                 uint32_t data_timeout_ms,
                                 os_deadline deadline)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  sdmmc_async_req req;

  memset(&req, 0, sizeof(req));
  req.cmd             = cmd;
  req.dma_addr        = safe_dma_addr;
  req.byte_len        = byte_len;
  req.data_timeout_ms = data_timeout_ms;
  req.deadline        = deadline;
  req.block_size_log2 = block_size_log2;
  req.use_dma         = true;
  req.is_rx           = is_rx;
  return sdmmc_start_async_xfer(port, &req);
}

static void sdmmc_irq_pump_fifo_locked(stm32h7_sdmmc_port *port)
{
  SDMMC_TypeDef *sdmmcx = port->sdmmcx;

  if (port->xfer_mode == SDMMC_XFER_IRQ_RX && port->rx_buf != NULL)
    {
      (void)sdmmc_fifo_read_burst(sdmmcx, port->rx_buf,
                                  port->xfer_len, &port->xfer_offset);
      if (port->xfer_offset >= port->xfer_len)
        {
          __SDMMC_DISABLE_IT(sdmmcx, SDMMC_IT_RXFIFOHF);
        }
    }
  else if (port->xfer_mode == SDMMC_XFER_IRQ_TX && port->tx_buf != NULL)
    {
      (void)sdmmc_fifo_write_burst(sdmmcx, port->tx_buf,
                                   port->xfer_len, &port->xfer_offset);
      (void)sdmmc_fifo_write_tail(sdmmcx, port->tx_buf,
                                  port->xfer_len, &port->xfer_offset, true);
      if (port->xfer_offset >= port->xfer_len)
        {
          __SDMMC_DISABLE_IT(sdmmcx, SDMMC_IT_TXFIFOHE);
        }
    }
}

static os_result sdmmc_irq_finish_dataend_locked(stm32h7_sdmmc_port *port)
{
  SDMMC_TypeDef *sdmmcx = port->sdmmcx;
  bool is_dma = sdmmc_xfer_is_dma(port->xfer_mode);
  uint32_t sta;

  if (port->xfer_mode == SDMMC_XFER_IRQ_RX && port->rx_buf != NULL)
    {
      (void)sdmmc_fifo_read_tail(sdmmcx, port->rx_buf,
                                 port->xfer_len, &port->xfer_offset);
    }
  else if (port->xfer_mode == SDMMC_XFER_DMA_RX)
    {
      sdmmc_fifo_wait_rc wrc = wait_sdmmc_rxfifo_empty_locked(sdmmcx);
      if (wrc != SDMMC_WAIT_OK)
        {
          sta = READ_REG(sdmmcx->STA);
          if (!stm32h7_sdmmc_abort_halt_hw_locked(sdmmcx))
            {
              port->hw_fault = true;
            }
          return (wrc == SDMMC_WAIT_TIMEOUT) ?
                 SDMMC_HW_RES_DET(OS_TIMEOUT, sta) :
                 sdmmc_data_err_result(sta);
        }
    }

  sta = READ_REG(sdmmcx->STA);
  if ((sta & STM32H7_SDMMC_DATA_ERR_FLAGS) != 0u)
    {
      if (!stm32h7_sdmmc_abort_halt_hw_locked(sdmmcx))
        {
          port->hw_fault = true;
        }
      return sdmmc_data_err_result(sta);
    }

  __SDMMC_DISABLE_IT(sdmmcx, STM32H7_SDMMC_DATA_XFER_IT);
  WRITE_REG(sdmmcx->CMD, 0u);
  if (!quiesce_dpsm_idma_locked(sdmmcx))
    {
      sta = READ_REG(sdmmcx->STA);
      if (!stm32h7_sdmmc_abort_halt_hw_locked(sdmmcx))
        {
          port->hw_fault = true;
        }
      return SDMMC_HW_RES_DET(OS_TIMEOUT, sta);
    }

  __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_DATA_FLAGS);
  (void)READ_REG(sdmmcx->IDMACTRL);

  if (!is_dma && port->xfer_offset != port->xfer_len)
    {
      return SDMMC_HW_RES_DET(OS_IO_ERROR, sta);
    }

  return OS_RESULT_OK;
}

void stm32h7_sdmmc_irq_handler(os_irq_listener *self)
{
  stm32h7_sdmmc_port *port =
      OS_CONTAINER_OF(self, stm32h7_sdmmc_port, irq_listener);
  SDMMC_TypeDef *sdmmcx = port->sdmmcx;
  irqstate_t flags;
  uint32_t sta;
  uint32_t mask;
  bool wake_busy = false;
  bool notify_xfer = false;
  os_result xfer_res = OS_RESULT_OK;

  flags = spin_lock_irqsave(&port->lock);
  sta  = READ_REG(sdmmcx->STA);
  mask = READ_REG(sdmmcx->MASK);

  if ((mask & SDMMC_IT_BUSYD0END) != 0u &&
      ((sta & SDMMC_FLAG_BUSYD0END) != 0u || (sta & SDMMC_FLAG_BUSYD0) == 0u))
    {
      __SDMMC_DISABLE_IT(sdmmcx, SDMMC_IT_BUSYD0END);
      __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0END);
      if (port->busy_state == SDMMC_BUSY_WAITING)
        {
          port->busy_state = SDMMC_BUSY_DONE;
          wake_busy = true;
        }
    }

  if (port->xfer_mode != SDMMC_XFER_IDLE)
    {
      sdmmc_irq_pump_fifo_locked(port);
      sta = READ_REG(sdmmcx->STA);
      if ((sta & STM32H7_SDMMC_DATA_ERR_FLAGS) != 0u)
        {
          xfer_res = sdmmc_data_err_result(sta);
          if (!stm32h7_sdmmc_abort_halt_hw_locked(sdmmcx))
            {
              port->hw_fault = true;
            }
          sdmmc_clear_xfer_locked(port);
          notify_xfer = true;
        }
      else if ((sta & SDMMC_FLAG_DATAEND) != 0u)
        {
          xfer_res = sdmmc_irq_finish_dataend_locked(port);
          sdmmc_clear_xfer_locked(port);
          notify_xfer = true;
        }
    }
  spin_unlock_irqrestore(&port->lock, flags);

  /* AN321 ISR-exit __DSB() runs centrally in stm32h7_irq_trampoline(). */
  if (wake_busy)
    {
      (void)nxsem_post(&port->busy_sem);
    }
  if (notify_xfer)
    {
      os_sdmmc_hc_notify_xfer_done(&port->slot, xfer_res);
    }
}
