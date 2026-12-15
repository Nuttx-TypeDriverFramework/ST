/* STM32H7 SDMMC Command, Data Transfer (Poll / IRQ / IDMA) & Quiesce Engine
 *
 * Strictly downward support TU (zero calls into stm32h7_sdmmc.c):
 *  - DWT-bounded DPSMACT / CMDACT waits via <stm32h7_dwt_wait.h>.
 *  - RM0468 §55.9.8/§55.9.9/§55.9.16 active-DPSM quiesce sequence (thread
 *    context only): mask ITs -> os_device_irq_synchronize_all() -> if DPSMACT:
 *    clear CMDTRANS, optional FIFORST (only when IDMAEN==0 && DPSMACT==1),
 *    issue CMD12 (CMDSTOP=1), wait DPSMACT==0 && CMDACT==0 -> if still stuck:
 *    pulse RCC peripheral reset and restore CLKCR/POWER if bus was powered.
 *  - Any unrecoverable quiesce failure latches port->hw_fault = true under
 *    port->lock and returns false from abort_halt() so caller never recycles
 *    active DMA mappings.
 *  - ISR exit __DSB() runs centrally in stm32h7_irq_trampoline() (ARM AN321).
 */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/sdmmc.h>
#include <nuttx/typed/backend/sync.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_variant.h>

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
#define STM32H7_SDMMC_BUSY_IRQ_SLICE_MS      UINT32_C(2)

_Static_assert(STM32H7_SDMMC_MAX_DATA_BYTES == 65535u * OS_SDMMC_SECTOR_BYTES,
               "STM32H7_SDMMC_MAX_DATA_BYTES must equal 65535 * 512");
_Static_assert(STM32H7_SDMMC_MAX_DATA_BYTES <= SDMMC_MAX_DATA_LENGTH,
               "STM32H7_SDMMC_MAX_DATA_BYTES must fit 25-bit SDMMC DLEN");
_Static_assert((STM32H7_SDMMC_DATA_XFER_IT & SDMMC_STA_IDMATE) == 0u,
               "Reserved MASKR bit 27 (IDMATE) must never be set in MASKR");

typedef struct sdmmc_data_req
{
  os_sdmmc_cmd        *cmd;
  const uint8_t       *tx_buf;
  uint8_t             *rx_buf;
  const volatile bool *abort_flag;
  uintptr_t            dma_addr;
  uint32_t             byte_len;
  uint32_t             data_timeout_ms;
  os_deadline          deadline;
  uint8_t              block_size_log2;
  sdmmc_xfer_mode      mode; /* SDMMC_XFER_IDLE == Poll */
} sdmmc_data_req;

bool stm32h7_sdmmc_sm_busy(const SDMMC_TypeDef *sdmmcx, uint32_t sta_busy_mask)
{
  return __SDMMC_GET_FLAG(sdmmcx, sta_busy_mask | SDMMC_FLAG_CMDACT) ||
         ((READ_REG(sdmmcx->CMD) & SDMMC_CMD_CPSMEN) != 0u);
}

bool stm32h7_sdmmc_is_hw_faulted(stm32h7_sdmmc_port *port)
{
  irqstate_t flags = spin_lock_irqsave(&port->lock);
  bool faulted = port->hw_fault;
  spin_unlock_irqrestore(&port->lock, flags);
  return faulted;
}

static os_result sdmmc_data_err_result(uint32_t sta)
{
  return (sta & SDMMC_FLAG_DTIMEOUT) != 0u ?
         SDMMC_HW_RES_DET(OS_TIMEOUT, sta) :
         SDMMC_HW_RES_DET(OS_IO_ERROR, sta);
}

static bool sdmmc_hw_idle(const SDMMC_TypeDef *sdmmcx)
{
  return !sdmmc_sm_busy(sdmmcx) &&
         (READ_REG(sdmmcx->IDMACTRL) & SDMMC_IDMA_IDMAEN) == 0u;
}

static void sdmmc_clear_xfer_regs(SDMMC_TypeDef *sdmmcx)
{
  WRITE_REG(sdmmcx->CMD, 0u);
  WRITE_REG(sdmmcx->DLEN, 0u);
  WRITE_REG(sdmmcx->DCTRL, 0u);
  WRITE_REG(sdmmcx->IDMACTRL, SDMMC_DISABLE_IDMA);
}

static bool wait_sdmmc_cpsm_idle(const SDMMC_TypeDef *sdmmcx,
                                 uint32_t require_any,
                                 uint32_t forbid_sta)
{
  stm32h7_dwt_wait_t wait;

  stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                         STM32H7_SDMMC_QUIESCE_TIMEOUT_US,
                         STM32H7_SDMMC_QUIESCE_FALLBACK_ITERS);
  for (;;)
    {
      uint32_t sta = READ_REG(sdmmcx->STA);
      if ((require_any == 0u || (sta & require_any) != 0u) &&
          (sta & (forbid_sta | SDMMC_FLAG_CMDACT)) == 0u &&
          (READ_REG(sdmmcx->CMD) & SDMMC_CMD_CPSMEN) == 0u)
        {
          return true;
        }
      if (stm32h7_dwt_wait_expired(&wait))
        {
          return false;
        }
    }
}

/* RM0468 §55.9.8/§55.9.9/§55.9.16 & ST HAL_SD_Abort (stm32h7xx_hal_sd.c:2892):
 *  - Writes to DLEN, DCTRL (DTEN/DTDIR/DTMODE/DBLOCKSIZE), and IDMACTRL
 *    (IDMAEN) are IGNORED by hardware while DPSMACT == 1.
 *  - FIFORST takes effect only while IDMAEN == 0 && DPSMACT == 1.
 *  - Thread-context only: waits for CPSM idle (CMDACT==0 && CMD.CPSMEN==0)
 *    before issuing CMD12 (CMDSTOP=1) to force DPSM idle, requiring a CMD12
 *    completion flag AND idle CPSM/DPSM (RM0468 CDC window); skips 2 ms spin
 *    when powered off; if CMD12 does not settle or DPSM/CPSM remains busy,
 *    pulses RCC peripheral reset and optionally restores CLKCR + POWER.
 */
bool stm32h7_sdmmc_quiesce_hw_sync(SDMMC_TypeDef *sdmmcx,
                                   uint8_t rcc_bus_group,
                                   uint32_t rcc_bus_periph,
                                   bool restore_bus,
                                   uint32_t saved_clkcr)
{
  /* RM0468 §55.9.1: only PWRCTRL==0b11 (Power-On) drives SDMMC_CK (0b10 is Power-Cycle). */
  bool powered = (READ_REG(sdmmcx->POWER) & SDMMC_POWER_PWRCTRL) ==
                 SDMMC_POWER_PWRCTRL;
  bool stop_settled = true;

  WRITE_REG(sdmmcx->MASK, 0u);

  if (powered && sdmmc_cpsm_busy(sdmmcx))
    {
      (void)wait_sdmmc_cpsm_idle(sdmmcx, 0u, 0u);
    }

  if (powered && __SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_DPSMACT))
    {
      /* RM0468 §55.9.9: FIFORST is effective only while IDMAEN==0 && DPSMACT==1 */
      if ((READ_REG(sdmmcx->IDMACTRL) & SDMMC_IDMA_IDMAEN) == 0u)
        {
          SET_BIT(sdmmcx->DCTRL, SDMMC_DCTRL_FIFORST);
        }

      if (!sdmmc_cpsm_busy(sdmmcx))
        {
          SDMMC_CmdInitTypeDef stop_cmd =
          {
            .Argument         = 0u,
            .CmdIndex         = SDMMC_CMD_STOP_TRANSMISSION,
            .Response         = SDMMC_RESPONSE_SHORT,
            .WaitForInterrupt = SDMMC_WAIT_NO,
            .CPSM             = SDMMC_CPSM_ENABLE
          };

          __SDMMC_CMDTRANS_DISABLE(sdmmcx);
          __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_CMD_FLAGS | SDMMC_FLAG_DABORT);
          __SDMMC_CMDSTOP_ENABLE(sdmmcx);
          (void)SDMMC_SendCommand(sdmmcx, &stop_cmd);
          /* RM0468 CDC: wait for a CMD12 completion flag AND idle CPSM/DPSM
           * so we never exit during the clock-domain window before CMDACT rises.
           */
          stop_settled = wait_sdmmc_cpsm_idle(
              sdmmcx,
              SDMMC_FLAG_CMDREND | SDMMC_FLAG_CCRCFAIL | SDMMC_FLAG_CTIMEOUT,
              SDMMC_FLAG_DPSMACT);
          if (stop_settled)
            {
              __SDMMC_CMDSTOP_DISABLE(sdmmcx);
            }
        }
    }

  if (stop_settled && !sdmmc_sm_busy(sdmmcx))
    {
      sdmmc_clear_xfer_regs(sdmmcx);
      __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_FLAGS);
      __DSB();
      if (sdmmc_hw_idle(sdmmcx))
        {
          return true;
        }
    }

  /* Hard fallback: card pulled / bus hung / wedged DPSM or CPSM — pulse RCC reset. */
  if (rcc_bus_group != 0u && rcc_bus_periph != 0u &&
      stm32h7_ll_bus_clock_control(rcc_bus_group, rcc_bus_periph, true, true))
    {
      __DSB();
      WRITE_REG(sdmmcx->MASK, 0u);
      __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_FLAGS);
      if (restore_bus && sdmmc_hw_idle(sdmmcx))
        {
          WRITE_REG(sdmmcx->CLKCR, saved_clkcr);
          (void)SDMMC_PowerState_ON(sdmmcx);
          __DSB();
          /* RM0468 §55.9.1: allow >= 7 SDMMC_CK cycles (25 us covers 400 kHz) */
          os_typed_sleep_us(25u);
        }
    }

  return sdmmc_hw_idle(sdmmcx);
}

bool stm32h7_sdmmc_abort_halt_internal(stm32h7_sdmmc_port *port,
                                       bool restore_bus)
{
  irqstate_t flags;
  bool halted;
  bool wake_busy;
  bool do_restore;
  uint32_t saved_clkcr;

  flags = spin_lock_irqsave(&port->lock);
  WRITE_REG(port->sdmmcx->MASK, 0u);
  sdmmc_clear_xfer_locked(port);
  wake_busy = (port->busy_state == SDMMC_BUSY_WAITING);
  port->busy_state = SDMMC_BUSY_IDLE;
  do_restore = restore_bus && port->bus_powered;
  saved_clkcr = port->saved_clkcr;
  spin_unlock_irqrestore(&port->lock, flags);

  if (wake_busy)
    {
      (void)nxsem_post(&port->busy_sem);
    }

  /* SMP contract (backend/sdmmc.h:151-155): drain in-flight ISR on peer CPUs
   * before stopping DPSM/IDMA or allowing caller to release DMA mappings.
   */
  if (port->dev != NULL)
    {
      (void)os_device_irq_synchronize_all(port->dev);
    }

  halted = stm32h7_sdmmc_quiesce_hw_sync(port->sdmmcx,
                                         port->rcc_bus_group,
                                         port->rcc_bus_periph,
                                         do_restore,
                                         saved_clkcr);

  flags = spin_lock_irqsave(&port->lock);
  if (!halted)
    {
      port->hw_fault = true;
    }
  else if (!restore_bus)
    {
      port->hw_fault = false;
    }
  spin_unlock_irqrestore(&port->lock, flags);

  return halted;
}

bool stm32h7_sdmmc_abort_halt(os_sdmmc_hc_backend *hc)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);

  if (!sdmmc_flag_get(port, SDMMC_PF_BUS_ACQUIRED) || port->sdmmcx == NULL)
    {
      return !stm32h7_sdmmc_is_hw_faulted(port);
    }

  return stm32h7_sdmmc_abort_halt_internal(port, true);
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

  /* RM0468 §55.9.10: RXFIFOE resets to 0 when DPSM is idle (DPSMACT == 0);
   * require DPSMACT == 1 so idle/error states never read empty FIFO garbage.
   */
  while (*offset < total_len &&
         __SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_DPSMACT) &&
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

  if (require_he_only &&
      ((total_len - *offset) >= 32u ||
       !__SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_TXFIFOHE)))
    {
      return false;
    }

  /* RM0468 §55.9.10: TXFIFOF is 0 when DPSM is idle; require DPSMACT == 1. */
  while (*offset < total_len &&
         (require_he_only ||
          (__SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_DPSMACT) &&
           !__SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_TXFIFOF))))
    {
      uint32_t word = 0u;
      uint32_t rem = total_len - *offset;
      uint32_t chunk = rem >= 4u ? 4u : rem;
      memcpy(&word, &tx_buf[*offset], chunk);
      (void)SDMMC_WriteFIFO(sdmmcx, &word);
      *offset += chunk;
      progressed = true;
    }

  return progressed;
}

static bool map_block_size(uint8_t block_size_log2, uint32_t *out_dblocksize)
{
  _Static_assert(SDMMC_DATABLOCK_SIZE_1B == 0u &&
                 SDMMC_DATABLOCK_SIZE_512B == 9u * SDMMC_DATABLOCK_SIZE_2B &&
                 SDMMC_DATABLOCK_SIZE_16384B == 14u * SDMMC_DATABLOCK_SIZE_2B,
                 "SDMMC_DATABLOCK_SIZE_* must be linear in block_size_log2");
  if (block_size_log2 >= 15u)
    {
      return false;
    }

  *out_dblocksize = (uint32_t)block_size_log2 * SDMMC_DATABLOCK_SIZE_2B;
  return true;
}

static uint32_t compute_dtimer_cycles(uint32_t bus_hz, uint32_t timeout_ms)
{
  uint32_t eff_hz = bus_hz > 0u ? bus_hz : STM32H7_SDMMC_IDENT_MAX_HZ;
  uint32_t eff_ms = timeout_ms > 0u ? timeout_ms : 500u;
  uint64_t cycles = (uint64_t)((eff_hz + 999u) / 1000u) * (uint64_t)eff_ms;

  return cycles > 0xFFFFFFFFULL ? 0xFFFFFFFFu : (uint32_t)cycles;
}

static void config_block_dpsm(SDMMC_TypeDef *sdmmcx,
                              uint32_t bus_hz,
                              uint32_t data_timeout_ms,
                              uint32_t byte_len,
                              uint32_t dblocksize,
                              bool is_rx)
{
  SDMMC_DataInitTypeDef dcfg =
  {
    .DataTimeOut   = compute_dtimer_cycles(bus_hz, data_timeout_ms),
    .DataLength    = byte_len,
    .DataBlockSize = dblocksize,
    .TransferDir   = is_rx ? SDMMC_TRANSFER_DIR_TO_SDMMC :
                             SDMMC_TRANSFER_DIR_TO_CARD,
    .TransferMode  = SDMMC_TRANSFER_MODE_BLOCK,
    .DPSM          = SDMMC_DPSM_DISABLE
  };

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
  *out_wait_flags = SDMMC_FLAG_CMDREND | SDMMC_FLAG_CCRCFAIL |
                    SDMMC_FLAG_CTIMEOUT;
  switch (kind)
    {
      case OS_SDMMC_RESP_NONE:
        *out_resp = SDMMC_RESPONSE_NO;
        *out_wait_flags = SDMMC_FLAG_CMDSENT | SDMMC_FLAG_CTIMEOUT;
        return true;

      case OS_SDMMC_RESP_R2:
        *out_resp = SDMMC_RESPONSE_LONG;
        return true;

      case OS_SDMMC_RESP_R1:
      case OS_SDMMC_RESP_R1B:
      case OS_SDMMC_RESP_R3:
      case OS_SDMMC_RESP_R6:
      case OS_SDMMC_RESP_R7:
        *out_resp = SDMMC_RESPONSE_SHORT;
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

  is_abort_cmd = (cmd != NULL &&
                  (cmd->flags & OS_SDMMC_CMD_FLAG_ABORT_XFER) != 0u);
  if (cmd == NULL || cmd->cmd_index >= 64u ||
      (is_data_cmd && is_abort_cmd) ||
      !sdmmc_map_resp_kind(cmd->resp_kind, &resp_type, &wait_flags))
    {
      return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (os_typed_abort_requested(abort_flag))
    {
      return SDMMC_HW_RES(OS_CANCELLED);
    }

  /* Never mutate CMD/CMDTRANS/CMDSTOP while CPSM is busy (CMDACT==1 or CPSMEN==1). */
  while (sdmmc_cpsm_busy(sdmmcx))
    {
      bool cancelled = os_typed_abort_requested(abort_flag);
      if (cancelled || os_typed_deadline_expired(deadline))
        {
          return SDMMC_HW_RES(cancelled ? OS_CANCELLED : OS_TIMEOUT);
        }
    }

  ccfg.Argument         = cmd->arg;
  ccfg.CmdIndex         = cmd->cmd_index;
  ccfg.Response         = resp_type;
  ccfg.WaitForInterrupt = SDMMC_WAIT_NO;
  ccfg.CPSM             = SDMMC_CPSM_ENABLE;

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
      bool cancelled;

      sta = READ_REG(sdmmcx->STA);
      if ((sta & wait_flags) != 0u &&
          (sta & SDMMC_FLAG_CMDACT) == 0u &&
          (READ_REG(sdmmcx->CMD) & SDMMC_CMD_CPSMEN) == 0u)
        {
          break;
        }
      cancelled = os_typed_abort_requested(abort_flag);
      if (cancelled || os_typed_deadline_expired(deadline))
        {
          /* RM0468 §55.9.5: never mutate SDMMC_CMDR while CMDACT==1 or CPSMEN==1 */
          if (!sdmmc_cpsm_busy(sdmmcx))
            {
              WRITE_REG(sdmmcx->CMD, 0u);
              __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_CMD_FLAGS | SDMMC_FLAG_DABORT);
            }
          return SDMMC_HW_RES(cancelled ? OS_CANCELLED : OS_TIMEOUT);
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

  if (!sdmmc_flag_get(port, SDMMC_PF_BUS_ACQUIRED))
    {
      return SDMMC_HW_RES(OS_INVALID_CONTEXT);
    }

  if (stm32h7_sdmmc_is_hw_faulted(port))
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
  if (os_typed_abort_requested(abort_flag))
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
      os_deadline slice_dl = OS_DEADLINE_MS(STM32H7_SDMMC_BUSY_IRQ_SLICE_MS);
      os_result wait_res;
      os_result done_res = OS_RESULT_OK;
      bool finish = true;

      if (slice_dl.monotonic_ns > deadline.monotonic_ns)
        {
          slice_dl = deadline;
        }
      wait_res = os_typed_sem_wait_deadline(&port->busy_sem,
                                            slice_dl,
                                            OS_DOMAIN_STORAGE);

      flags = spin_lock_irqsave(&port->lock);
      if (port->hw_fault)
        {
          done_res = SDMMC_HW_RES(OS_IO_ERROR);
        }
      else if (os_typed_abort_requested(abort_flag) ||
               port->busy_state == SDMMC_BUSY_IDLE)
        {
          done_res = SDMMC_HW_RES(OS_CANCELLED);
        }
      else if (port->busy_state == SDMMC_BUSY_DONE || sdmmc_d0_is_ready(sdmmcx))
        {
          __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0END);
          done_res = OS_RESULT_OK;
        }
      else if (wait_res.code == OS_TIMEOUT &&
               !os_typed_deadline_expired(deadline))
        {
          /* Bounded backstop slice expired while D0 is still busy (non-R1b
           * CMD24 write busy does not assert BUSYD0END); keep BUSYD0END armed
           * and re-poll D0 on the next slice until outer deadline expires.
           */
          finish = false;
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

  if (!sdmmc_flag_get(port, SDMMC_PF_BUS_ACQUIRED))
    {
      return SDMMC_HW_RES(OS_INVALID_CONTEXT);
    }

  if (stm32h7_sdmmc_is_hw_faulted(port))
    {
      return SDMMC_HW_RES(OS_IO_ERROR);
    }

  /* Fast check on iteration 0, <= 50 us spin, then IRQ or 200 us poll sleep */
  {
    uint64_t spin_until_ns = 0u;
    bool poll_only = (port->transport_mode == OS_TRANSPORT_POLL);

    for (;;)
      {
        uint64_t now;

        if (os_typed_abort_requested(abort_flag))
          {
            return SDMMC_HW_RES(OS_CANCELLED);
          }
        if (sdmmc_d0_is_ready(sdmmcx))
          {
            __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0END);
            return OS_RESULT_OK;
          }
        if (os_typed_deadline_expired(deadline))
          {
            return SDMMC_HW_RES(OS_TIMEOUT);
          }
        now = os_typed_now_ns();
        if (spin_until_ns == 0u)
          {
            spin_until_ns = now + UINT64_C(50000);
          }
        else if (now >= spin_until_ns)
          {
            if (!poll_only)
              {
                break;
              }
            os_typed_sleep_us(200u);
          }
      }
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
          if (rx_buf != NULL &&
              !__SDMMC_GET_FLAG(sdmmcx, STM32H7_SDMMC_DATA_ERR_FLAGS))
            {
              (void)sdmmc_fifo_read_tail(sdmmcx, rx_buf, byte_len, &offset);
            }
          *out_offset = offset;
          return OS_RESULT_OK;
        }

      if (!progressed)
        {
          if (os_typed_abort_requested(abort_flag))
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

/* Unified Poll / IRQ / IDMA transfer startup: validates geometry, ensures
 * DPSM/IDMA idle (thread-context quiesce once if needed), configures DPSM
 * (+ IDMA if DMA), and issues the data command + R1 error check.
 */
static os_result sdmmc_start_data_cmd(stm32h7_sdmmc_port *port,
                                      const sdmmc_data_req *req)
{
  SDMMC_TypeDef *sdmmcx = port->sdmmcx;
  bool is_poll = (req->mode == SDMMC_XFER_IDLE);
  bool use_dma = sdmmc_xfer_is_dma(req->mode);
  bool is_rx   = use_dma ? (req->mode == SDMMC_XFER_DMA_RX) : (req->rx_buf != NULL);
  const volatile bool *abort_flag = is_poll ? req->abort_flag :
                                              &port->slot.abort_requested;
  uint32_t dblocksize = 0u;
  os_deadline cmd_dl;
  irqstate_t flags;
  bool tried_quiesce = false;
  os_result res;

  if (!sdmmc_flag_get(port, SDMMC_PF_BUS_ACQUIRED) ||
      req->cmd == NULL || req->byte_len == 0u ||
      req->byte_len > STM32H7_SDMMC_MAX_DATA_BYTES ||
      !map_block_size(req->block_size_log2, &dblocksize) ||
      (req->byte_len % (UINT32_C(1) << req->block_size_log2)) != 0u)
    {
      return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
    }

  if (use_dma)
    {
      if ((req->byte_len & 3u) != 0u ||
          req->dma_addr == 0u || (req->dma_addr & 3u) != 0u)
        {
          return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
        }
    }
  else
    {
      /* IRQ RX relies on 32-byte RXFIFOHF bursts before DPSM signals DATAEND */
      if (((req->tx_buf == NULL) == (req->rx_buf == NULL)) ||
          (!is_poll && ((req->byte_len & 3u) != 0u ||
                        (is_rx && (req->byte_len & 31u) != 0u))))
        {
          return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
        }
    }

  for (;;)
    {
      uint16_t err_code = OS_OK;
      bool ready = false;

      flags = spin_lock_irqsave(&port->lock);
      if (port->hw_fault)
        {
          err_code = OS_IO_ERROR;
        }
      else if (port->xfer_mode != SDMMC_XFER_IDLE)
        {
          err_code = OS_BUSY;
        }
      else if (os_typed_abort_requested(abort_flag))
        {
          err_code = OS_CANCELLED;
        }
      else if (sdmmc_hw_idle(sdmmcx))
        {
          WRITE_REG(sdmmcx->MASK, 0u);
          if (!is_poll)
            {
              port->xfer_mode   = req->mode;
              port->tx_buf      = use_dma ? NULL : req->tx_buf;
              port->rx_buf      = use_dma ? NULL : req->rx_buf;
              port->xfer_len    = req->byte_len;
              port->xfer_offset = 0u;
            }
          sdmmc_clear_xfer_regs(sdmmcx);
          __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_FLAGS);
          ready = true;
        }
      else if (tried_quiesce)
        {
          port->hw_fault = true;
          err_code = OS_IO_ERROR;
        }
      spin_unlock_irqrestore(&port->lock, flags);

      if (ready)
        {
          break;
        }
      if (err_code != OS_OK)
        {
          return SDMMC_HW_RES(err_code);
        }
      if (!stm32h7_sdmmc_abort_halt_internal(port, true))
        {
          return SDMMC_HW_RES(OS_IO_ERROR);
        }
      tried_quiesce = true;
    }

  config_block_dpsm(sdmmcx, port->bus_hz, req->data_timeout_ms,
                    req->byte_len, dblocksize, is_rx);

  if (use_dma)
    {
      /* Match ST HAL ordering: enable CMDTRANS before IDMABASE0 & IDMAEN */
      __SDMMC_CMDTRANS_ENABLE(sdmmcx);
      WRITE_REG(sdmmcx->IDMABASE0, (uint32_t)req->dma_addr);
      WRITE_REG(sdmmcx->IDMACTRL, SDMMC_ENABLE_IDMA_SINGLE_BUFF);
      __DSB();
    }

  cmd_dl = req->deadline;
  if (!is_poll)
    {
      os_deadline data_dl =
          OS_DEADLINE_MS(req->data_timeout_ms > 0u ? req->data_timeout_ms : 500u);
      if (data_dl.monotonic_ns < cmd_dl.monotonic_ns)
        {
          cmd_dl = data_dl;
        }
    }

  res = send_cmd_and_wait_resp(sdmmcx, req->cmd, true, cmd_dl, abort_flag);
  if (res.code == OS_OK)
    {
      res = decode_data_r1_error(req->cmd->resp[0]);
    }
  if (res.code != OS_OK)
    {
      (void)stm32h7_sdmmc_abort_halt_internal(port, true);
      return res;
    }

  if (!is_poll)
    {
      uint32_t it_mask = SDMMC_IT_DCRCFAIL | SDMMC_IT_DTIMEOUT |
                         SDMMC_IT_RXOVERR  | SDMMC_IT_TXUNDERR |
                         SDMMC_IT_DATAEND;
      if (!use_dma)
        {
          it_mask |= is_rx ? SDMMC_IT_RXFIFOHF : SDMMC_IT_TXFIFOHE;
        }

      flags = spin_lock_irqsave(&port->lock);
      if (port->xfer_mode == SDMMC_XFER_IDLE ||
          os_typed_abort_requested(&port->slot.abort_requested))
        {
          spin_unlock_irqrestore(&port->lock, flags);
          (void)stm32h7_sdmmc_abort_halt_internal(port, true);
          return SDMMC_HW_RES(OS_CANCELLED);
        }
      __SDMMC_ENABLE_IT(sdmmcx, it_mask);
      spin_unlock_irqrestore(&port->lock, flags);
    }

  return OS_RESULT_OK;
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
  const sdmmc_data_req req =
  {
    .cmd             = cmd,
    .tx_buf          = tx_buf,
    .rx_buf          = rx_buf,
    .abort_flag      = abort_flag,
    .dma_addr        = 0u,
    .byte_len        = byte_len,
    .data_timeout_ms = data_timeout_ms,
    .deadline        = deadline,
    .block_size_log2 = block_size_log2,
    .mode            = SDMMC_XFER_IDLE
  };
  uint32_t offset = 0u;
  uint32_t sta;
  os_result res;

  OS_TRY(sdmmc_start_data_cmd(port, &req));

  res = sdmmc_poll_fifo_loop(sdmmcx, tx_buf, rx_buf, byte_len,
                             deadline, abort_flag, &offset);
  if (res.code != OS_OK)
    {
      (void)stm32h7_sdmmc_abort_halt_internal(port, true);
      return res;
    }

  sta = READ_REG(sdmmcx->STA);
  if ((sta & STM32H7_SDMMC_DATA_ERR_FLAGS) != 0u || sdmmc_sm_busy(sdmmcx))
    {
      (void)stm32h7_sdmmc_abort_halt_internal(port, true);
      return sdmmc_data_err_result(sta);
    }

  /* Clean DATAEND (DPSMACT == 0): clear registers directly without no-op FIFORST */
  sdmmc_clear_xfer_regs(sdmmcx);
  __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_DATA_FLAGS);

  return offset < byte_len ? SDMMC_HW_RES_DET(OS_IO_ERROR, sta) : OS_RESULT_OK;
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
  const sdmmc_data_req req =
  {
    .cmd             = cmd,
    .tx_buf          = tx_buf,
    .rx_buf          = rx_buf,
    .abort_flag      = NULL,
    .dma_addr        = 0u,
    .byte_len        = byte_len,
    .data_timeout_ms = data_timeout_ms,
    .deadline        = deadline,
    .block_size_log2 = block_size_log2,
    .mode            = rx_buf != NULL ? SDMMC_XFER_IRQ_RX : SDMMC_XFER_IRQ_TX
  };

  return sdmmc_start_data_cmd(port, &req);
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
  const sdmmc_data_req req =
  {
    .cmd             = cmd,
    .tx_buf          = NULL,
    .rx_buf          = NULL,
    .abort_flag      = NULL,
    .dma_addr        = safe_dma_addr,
    .byte_len        = byte_len,
    .data_timeout_ms = data_timeout_ms,
    .deadline        = deadline,
    .block_size_log2 = block_size_log2,
    .mode            = is_rx ? SDMMC_XFER_DMA_RX : SDMMC_XFER_DMA_TX
  };

  return sdmmc_start_data_cmd(port, &req);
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

static os_result sdmmc_irq_finish_dataend_locked(stm32h7_sdmmc_port *port,
                                                 uint32_t sta)
{
  SDMMC_TypeDef *sdmmcx = port->sdmmcx;
  bool is_dma = sdmmc_xfer_is_dma(port->xfer_mode);
  uint32_t sta_after;
  uint32_t idma_after;

  /* RM0468 §55.6.3 / §55.9.10 & ST HAL_SD_IRQHandler (stm32h7xx_hal_sd.c:1541-1595):
   * On clean DATAEND, DPSM has already drained the FIFO and transitioned to
   * Idle (DPSMACT == 0, RXFIFOE == 0). If DPSMACT is unexpectedly still set,
   * fail closed immediately WITHOUT writing DLEN/DCTRL/IDMACTRL (ignored by
   * hardware while DPSMACT == 1) so thread-context abort_halt() quiesces.
   * Otherwise clear registers, read back STA & IDMACTRL BEFORE clearing static
   * data flags (so late IDMATE/DCRCFAIL/RXOVERR is never masked), then clear.
   */
  __SDMMC_DISABLE_IT(sdmmcx, STM32H7_SDMMC_DATA_XFER_IT);
  if (sdmmc_sm_busy(sdmmcx))
    {
      __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_DATA_FLAGS);
      return SDMMC_HW_RES_DET(OS_IO_ERROR, sta);
    }

  sdmmc_clear_xfer_regs(sdmmcx);
  sta_after  = READ_REG(sdmmcx->STA);
  idma_after = READ_REG(sdmmcx->IDMACTRL);
  __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_DATA_FLAGS);

  if ((sta_after & STM32H7_SDMMC_DATA_ERR_FLAGS) != 0u)
    {
      return sdmmc_data_err_result(sta_after);
    }
  if (sdmmc_sm_busy(sdmmcx) ||
      (is_dma && (idma_after & SDMMC_IDMA_IDMAEN) != 0u))
    {
      return SDMMC_HW_RES_DET(OS_IO_ERROR, sta_after);
    }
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
      mask &= ~SDMMC_IT_BUSYD0END;
      if (port->busy_state == SDMMC_BUSY_WAITING)
        {
          port->busy_state = SDMMC_BUSY_DONE;
          wake_busy = true;
        }
    }

  if (port->xfer_mode != SDMMC_XFER_IDLE)
    {
      if ((sta & STM32H7_SDMMC_DATA_ERR_FLAGS) == 0u)
        {
          sdmmc_irq_pump_fifo_locked(port);
          sta = READ_REG(sdmmcx->STA);
        }
      if ((sta & STM32H7_SDMMC_DATA_ERR_FLAGS) != 0u)
        {
          /* Non-blocking ISR error path: NEVER spin waiting for DPSMACT in
           * ISR. Mask data ITs, clear static flags, and notify caller so
           * thread-context abort_halt() runs CMD12/CMDSTOP (+ RCC reset)
           * before releasing any DMA mapping.
           */
          __SDMMC_DISABLE_IT(sdmmcx, STM32H7_SDMMC_DATA_XFER_IT);
          __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_DATA_FLAGS);
          xfer_res = sdmmc_data_err_result(sta);
          sdmmc_clear_xfer_locked(port);
          notify_xfer = true;
        }
      else if ((sta & SDMMC_FLAG_DATAEND) != 0u)
        {
          xfer_res = sdmmc_irq_finish_dataend_locked(port, sta);
          sdmmc_clear_xfer_locked(port);
          notify_xfer = true;
        }
    }
  else
    {
      /* Quench any stray/bootloader-residual IRQ bit outside active BUSYD0END */
      uint32_t keep = (port->busy_state == SDMMC_BUSY_WAITING) ?
                      SDMMC_IT_BUSYD0END : 0u;
      if ((mask & ~keep) != 0u)
        {
          WRITE_REG(sdmmcx->MASK, mask & keep);
          __SDMMC_CLEAR_FLAG(sdmmcx,
                             SDMMC_STATIC_FLAGS & ~SDMMC_FLAG_BUSYD0END);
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
