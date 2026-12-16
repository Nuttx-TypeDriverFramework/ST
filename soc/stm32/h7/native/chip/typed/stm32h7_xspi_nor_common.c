/* Unified STM32H7 QUADSPI + OCTOSPI Quad-SPI NOR Flash & XIP MTD Core
 *
 * Key Invariants:
 *  - Zero bare void *; typed stm32h7_xspi_nor + 11-op stm32h7_xspi_hw_ops.
 *  - Session-scoped lifecycle (paired with MtdFamily.IsSessionParked => true):
 *    open() enables clock, drains xfer_sem (initialized once with SEM_PRIO_NONE
 *    in probe), defensively disables NVIC before attach (ARMv7-M §B3.4.9), and
 *    enables IRQ with full goto rollback; close() is idempotent void returning
 *    early when !session_open.
 *  - probe() executes strictly with allow_irq=false (peripheral IRQs masked).
 *  - xspi_is_aborted() honors both abort_requested and os_mtd_backend_is_closing().
 *  - Cache maintenance avoids multi-megabyte DCIMVAC loops: xip_exit() /
 *    rollback calls stm32h7_mpu_disable_region() (which unconditionally performs
 *    ~5 us set/way up_flush_dcache_all() + conditional I-Cache invalidate inside
 *    mpu_update_region_atomic()), so xip_enter() needs no extra flush.
 *  - Quad Enable assumes standard Winbond / GigaDevice SR2 bit 1 (0x02) contract
 *    (RDSR2 0x35, VSR WREN 0x50 + WRSR2 0x31, fallback WREN 0x06 + WRSR2 0x31).
 */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/typed/backend/sync.h>
#include <arch/chip/stm32h7_mpu.h>
#include <arch/chip/stm32h7_syscfg.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <syslog.h>
#include <stm32h7_cmsis.h>

#include "stm32h7_qspi_dual.h"
#include "stm32h7_res_helpers.h"
#include "stm32h7_xspi_nor_common.h"

#define XSPI_IRQ_CHUNK_BYTES     UINT32_C(65536) /* Even: valid for Dual-Flash */
#define XSPI_POLL_CHUNK_BYTES    UINT32_C(4096)  /* Even: valid for Dual-Flash */
#define XSPI_WAIT_SLICE_MS       UINT32_C(50)
#define XSPI_HAL_MAX_TIMEOUT_MS  UINT32_C(5000)

static inline stm32h7_xspi_nor *xspi_from_backend(os_mtd_backend *hw)
{
  return OS_CONTAINER_OF(hw, stm32h7_xspi_nor, backend);
}

static inline bool xspi_is_aborted(const stm32h7_xspi_nor *nor)
{
  os_mtd_port *owner = __atomic_load_n(&nor->backend.owner, __ATOMIC_ACQUIRE);

  return __atomic_load_n(&nor->abort_requested, __ATOMIC_ACQUIRE) ||
         (owner != NULL && os_mtd_backend_is_closing(owner));
}

static inline void xspi_clear_abort(stm32h7_xspi_nor *nor)
{
  __atomic_store_n(&nor->abort_requested, false, __ATOMIC_RELEASE);
}

/* Shared blocking dirty-controller recovery (called with nor->lock NOT held,
 * serialized by caller MTD FIFO gate L3c).
 */
static os_result xspi_ensure_clean_hw(stm32h7_xspi_nor *nor)
{
  os_result res;

  if (!nor->hw_dirty)
    {
      return OS_RESULT_OK;
    }

  res = nor->hw_ops->hw_reinit_reset(nor);
  if (res.code != OS_OK)
    {
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_REINIT_RESET);
    }

  nor->hw_dirty = false;
  return OS_RESULT_OK;
}

static uint32_t xspi_deadline_to_hal_ms(os_deadline deadline, bool *out_expired)
{
  uint64_t now_ns;
  uint64_t rem_ms;

  if (deadline.monotonic_ns == UINT64_MAX)
    {
      *out_expired = false;
      return XSPI_HAL_MAX_TIMEOUT_MS;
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

  return (rem_ms > (uint64_t)XSPI_HAL_MAX_TIMEOUT_MS) ?
         XSPI_HAL_MAX_TIMEOUT_MS : (uint32_t)rem_ms;
}

static void xspi_irq_trampoline(os_irq_listener *self)
{
  stm32h7_xspi_nor *nor =
      OS_CONTAINER_OF(self, stm32h7_xspi_nor, irq_listener);

  if (nor->session_open && nor->hw_ops != NULL && nor->hw_ops->on_irq != NULL)
    {
      nor->hw_ops->on_irq(nor);
    }
}

void stm32h7_xspi_prepare_irq_xfer(stm32h7_xspi_nor *nor)
{
  irqstate_t flags;

  os_typed_sem_drain(&nor->xfer_sem);
  flags = spin_lock_irqsave(&nor->lock);
  nor->xfer_state = XSPI_XFER_BUSY;
  spin_unlock_irqrestore(&nor->lock, flags);
}

void stm32h7_xspi_signal_complete(stm32h7_xspi_nor *nor, bool is_error)
{
  irqstate_t flags;
  bool should_post;

  if (nor == NULL)
    {
      return;
    }

  flags = spin_lock_irqsave(&nor->lock);
  should_post = nor->session_open &&
                (nor->cfg.transport_mode == OS_TRANSPORT_IRQ);
  if (should_post)
    {
      nor->xfer_state = is_error ? XSPI_XFER_ERROR : XSPI_XFER_DONE;
    }
  spin_unlock_irqrestore(&nor->lock, flags);

  if (should_post)
    {
      (void)nxsem_post(&nor->xfer_sem);
    }
}

static os_result xspi_wait_irq_xfer(stm32h7_xspi_nor *nor,
                                    os_deadline deadline,
                                    stm32h7_xspi_err_detail err_detail)
{
  for (;;)
    {
      irqstate_t flags;
      stm32h7_xspi_xfer_state st;
      bool aborted;
      os_deadline slice;
      os_result wres;

      flags = spin_lock_irqsave(&nor->lock);
      st    = nor->xfer_state;
      spin_unlock_irqrestore(&nor->lock, flags);
      aborted = xspi_is_aborted(nor);

      if (st == XSPI_XFER_DONE || st == XSPI_XFER_ERROR)
        {
          if (aborted)
            {
              (void)nor->hw_ops->abort_hw(nor);
              return STM32H7_XSPI_RES(OS_CANCELLED);
            }
          if (st == XSPI_XFER_ERROR)
            {
              (void)nor->hw_ops->abort_hw(nor);
              return STM32H7_XSPI_ERR(OS_IO_ERROR, err_detail);
            }
          return OS_RESULT_OK;
        }

      if (aborted)
        {
          (void)nor->hw_ops->abort_hw(nor);
          return STM32H7_XSPI_RES(OS_CANCELLED);
        }

      if (os_typed_deadline_expired(deadline))
        {
          (void)nor->hw_ops->abort_hw(nor);
          return STM32H7_XSPI_RES(OS_TIMEOUT);
        }

      slice = OS_DEADLINE_MS(XSPI_WAIT_SLICE_MS);
      if (deadline.monotonic_ns != UINT64_MAX &&
          deadline.monotonic_ns < slice.monotonic_ns)
        {
          slice = deadline;
        }

      wres = os_typed_sem_wait_deadline(&nor->xfer_sem, slice,
                                        OS_DOMAIN_STORAGE);
      if (wres.code != OS_OK && wres.code != OS_TIMEOUT)
        {
          (void)nor->hw_ops->abort_hw(nor);
          return xspi_is_aborted(nor) ?
                 STM32H7_XSPI_RES(OS_CANCELLED) : wres;
        }
    }
}

static os_result xspi_sleep_backoff(os_deadline deadline, uint32_t *backoff_us)
{
  uint32_t wait_us = *backoff_us;

  if (deadline.monotonic_ns != UINT64_MAX)
    {
      uint64_t now_ns = os_typed_now_ns();
      uint64_t rem_us;

      if (now_ns >= deadline.monotonic_ns)
        {
          return STM32H7_XSPI_RES(OS_TIMEOUT);
        }

      rem_us = (deadline.monotonic_ns - now_ns) / UINT64_C(1000);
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
  if (*backoff_us < 1000u)
    {
      *backoff_us *= 2u;
      if (*backoff_us > 1000u)
        {
          *backoff_us = 1000u;
        }
    }

  return OS_RESULT_OK;
}

static os_result xspi_wait_wip_clear(stm32h7_xspi_nor *nor,
                                     os_deadline deadline,
                                     bool allow_irq)
{
  bool is_dual = nor->cfg.is_dual_flash;
  uint32_t reg_len = is_dual ? 2u : 1u;
  uint32_t polls = 0u;
  uint32_t backoff_us = 50u;

  if (allow_irq && nor->session_open &&
      nor->cfg.transport_mode == OS_TRANSPORT_IRQ &&
      nor->hw_ops->autopolling_wip_it != NULL)
    {
      bool expired = false;
      uint32_t hal_ms;
      os_result res;

      if (xspi_is_aborted(nor))
        {
          return STM32H7_XSPI_RES(OS_CANCELLED);
        }

      hal_ms = xspi_deadline_to_hal_ms(deadline, &expired);
      if (expired)
        {
          return STM32H7_XSPI_RES(OS_TIMEOUT);
        }

      res = nor->hw_ops->autopolling_wip_it(nor, hal_ms);
      if (res.code != OS_OK)
        {
          return res;
        }

      return xspi_wait_irq_xfer(nor, deadline, XSPI_ERR_AUTOPOLL_IT);
    }

  for (;;)
    {
      uint8_t sr1[2] = { STM32H7_XSPI_SR1_WIP, STM32H7_XSPI_SR1_WIP };
      bool expired = false;
      uint32_t hal_ms;
      os_result res;

      if (xspi_is_aborted(nor))
        {
          return STM32H7_XSPI_RES(OS_CANCELLED);
        }

      hal_ms = xspi_deadline_to_hal_ms(deadline, &expired);
      if (expired)
        {
          return STM32H7_XSPI_RES(OS_TIMEOUT);
        }

      res = nor->hw_ops->cmd_read_reg(nor, STM32H7_XSPI_CMD_READ_SR1,
                                      sr1, reg_len, hal_ms);
      if (res.code != OS_OK)
        {
          return res;
        }

      if (stm32h7_qspi_sr_all_clear(is_dual, sr1, STM32H7_XSPI_SR1_WIP))
        {
          return OS_RESULT_OK;
        }

      if (xspi_is_aborted(nor))
        {
          return STM32H7_XSPI_RES(OS_CANCELLED);
        }

      if (os_typed_deadline_expired(deadline))
        {
          return STM32H7_XSPI_RES(OS_TIMEOUT);
        }

      if (polls < 2u)
        {
          polls++;
          continue;
        }

      OS_TRY(xspi_sleep_backoff(deadline, &backoff_us));
    }
}

/* Exit Memory-Mapped mode deterministically: abort -> RCC pulse-reset fallback
 * -> trailing RDSR1 (0x05) to prove FMODE transitioned back to Indirect mode.
 */
static os_result xspi_leave_mem_mapped(stm32h7_xspi_nor *nor)
{
  uint8_t sr1[2] = { 0u, 0u };
  uint32_t reg_len = nor->cfg.is_dual_flash ? 2u : 1u;
  os_result res;

  res = nor->hw_ops->abort_hw(nor);
  if (res.code != OS_OK)
    {
      res = nor->hw_ops->hw_reinit_reset(nor);
      if (res.code != OS_OK)
        {
          return res;
        }
    }

  return nor->hw_ops->cmd_read_reg(nor, STM32H7_XSPI_CMD_READ_SR1,
                                   sr1, reg_len,
                                   STM32H7_XSPI_PROBE_TIMEOUT_MS);
}

/* Shared XIP unmap path (used by both xip_exit() and xip_enter() rollback).
 * Disables MPU R12/R13 BEFORE leaving memory-mapped mode to prevent Cortex-M7
 * speculative BusFaults; stm32h7_mpu_disable_region() performs atomic set/way
 * up_flush_dcache_all() (~5 us) + conditional I-Cache invalidate (no DCIMVAC loop).
 */
static os_result xspi_unmap_xip_window(stm32h7_xspi_nor *nor)
{
  stm32h7_mpu_disable_region(nor->cfg.mpu_region);
  __DSB();
  __ISB();

  (void)stm32h7_memory_refresh_window(nor->cfg.xip_base,
                                      (size_t)nor->cfg.total_bytes,
                                      (uint8_t)OS_MEMORY_ACCESS_NONE);

  return xspi_leave_mem_mapped(nor);
}

static os_result xspi_check_range(const stm32h7_xspi_nor *nor,
                                  uint64_t offset,
                                  uint64_t len)
{
  if (offset > (uint64_t)nor->cfg.total_bytes ||
      len > (uint64_t)nor->cfg.total_bytes - offset)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_OUT_OF_RANGE);
    }

  return OS_RESULT_OK;
}

static os_result xspi_read_hw_block(stm32h7_xspi_nor *nor,
                                    uint32_t hw_addr,
                                    uint8_t *dst,
                                    uint32_t hw_len,
                                    os_deadline deadline)
{
  bool use_irq = (nor->cfg.transport_mode == OS_TRANSPORT_IRQ);
  bool expired = false;
  uint32_t hal_ms;
  os_result res;

  if (xspi_is_aborted(nor))
    {
      return STM32H7_XSPI_RES(OS_CANCELLED);
    }

  hal_ms = xspi_deadline_to_hal_ms(deadline, &expired);
  if (expired)
    {
      return STM32H7_XSPI_RES(OS_TIMEOUT);
    }

  res = nor->hw_ops->read_chunk(nor, hw_addr, dst, hw_len, use_irq, hal_ms);
  if (res.code != OS_OK)
    {
      return res;
    }

  return use_irq ? xspi_wait_irq_xfer(nor, deadline, XSPI_ERR_READ_IT) :
                   OS_RESULT_OK;
}

static os_result xspi_program_hw_page(stm32h7_xspi_nor *nor,
                                      uint32_t hw_addr,
                                      uint32_t hw_len,
                                      os_deadline deadline)
{
  bool use_irq = (nor->cfg.transport_mode == OS_TRANSPORT_IRQ);
  bool expired = false;
  uint32_t hal_ms;
  os_result res;

  hal_ms = xspi_deadline_to_hal_ms(deadline, &expired);
  if (expired)
    {
      return STM32H7_XSPI_RES(OS_TIMEOUT);
    }

  OS_TRY(nor->hw_ops->cmd_simple(nor, STM32H7_XSPI_CMD_WRITE_ENABLE, hal_ms));

  if (xspi_is_aborted(nor))
    {
      return STM32H7_XSPI_RES(OS_CANCELLED);
    }

  /* Recompute fresh remaining timeout after WREN */
  hal_ms = xspi_deadline_to_hal_ms(deadline, &expired);
  if (expired)
    {
      return STM32H7_XSPI_RES(OS_TIMEOUT);
    }

  res = nor->hw_ops->write_page(nor, hw_addr, nor->tx_page_buf, hw_len,
                                use_irq, hal_ms);
  if (res.code != OS_OK)
    {
      return res;
    }

  if (use_irq)
    {
      OS_TRY(xspi_wait_irq_xfer(nor, deadline, XSPI_ERR_PROG_IT));
    }

  return xspi_wait_wip_clear(nor, deadline, true);
}

static os_result xspi_erase_unit(stm32h7_xspi_nor *nor,
                                 uint8_t opcode,
                                 uint32_t addr,
                                 os_deadline deadline)
{
  bool expired = false;
  uint32_t hal_ms;

  hal_ms = xspi_deadline_to_hal_ms(deadline, &expired);
  if (expired)
    {
      return STM32H7_XSPI_RES(OS_TIMEOUT);
    }

  OS_TRY(nor->hw_ops->cmd_simple(nor, STM32H7_XSPI_CMD_WRITE_ENABLE, hal_ms));

  if (xspi_is_aborted(nor))
    {
      return STM32H7_XSPI_RES(OS_CANCELLED);
    }

  /* Recompute fresh remaining timeout after WREN */
  hal_ms = xspi_deadline_to_hal_ms(deadline, &expired);
  if (expired)
    {
      return STM32H7_XSPI_RES(OS_TIMEOUT);
    }

  OS_TRY(nor->hw_ops->cmd_erase(nor, opcode, addr, hal_ms));
  return xspi_wait_wip_clear(nor, deadline, true);
}

/* =========================================================================
 * os_mtd_backend_ops (Session-Scoped Open / Close & I/O)
 * =========================================================================
 */

static os_result xspi_mtd_open(os_mtd_backend *hw)
{
  stm32h7_xspi_nor *nor = xspi_from_backend(hw);
  os_result res;

  res = os_device_clock_enable(nor->dev);
  if (res.code != OS_OK)
    {
      return res;
    }

  res = xspi_ensure_clean_hw(nor);
  if (res.code != OS_OK)
    {
      goto err_clk;
    }

  nor->xfer_state = XSPI_XFER_IDLE;
  xspi_clear_abort(nor);

  if (nor->cfg.transport_mode == OS_TRANSPORT_IRQ)
    {
      os_typed_sem_drain(&nor->xfer_sem);

      /* ARMv7-M §B3.4.9: ensure NVIC IRQ is disabled before attach/SetPriority */
      os_device_irq_disable(nor->dev);
      res = os_device_irq_attach(nor->dev, 0u, &nor->irq_listener);
      if (res.code != OS_OK)
        {
          goto err_clk;
        }

      res = os_device_irq_enable(nor->dev);
      if (res.code != OS_OK)
        {
          goto err_detach;
        }
    }

  nor->session_open = true;
  return OS_RESULT_OK;

err_detach:
  (void)os_device_irq_detach(nor->dev, 0u);
err_clk:
  os_device_clock_disable(nor->dev);
  return res;
}

static void xspi_mtd_close(os_mtd_backend *hw)
{
  stm32h7_xspi_nor *nor = xspi_from_backend(hw);
  irqstate_t flags;

  if (!nor->session_open)
    {
      return;
    }

  if (nor->xip_active)
    {
      /* Unmap MPU region and memory window BEFORE controller reset while
       * clocks are still enabled to prevent Cortex-M7 speculative BusFaults.
       */
      stm32h7_mpu_disable_region(nor->cfg.mpu_region);
      __DSB();
      __ISB();
      (void)stm32h7_memory_refresh_window(nor->cfg.xip_base,
                                          (size_t)nor->cfg.total_bytes,
                                          (uint8_t)OS_MEMORY_ACCESS_NONE);
      if (nor->hw_ops->hw_reinit_reset(nor).code != OS_OK)
        {
          nor->hw_dirty = true;
        }
      else
        {
          nor->hw_dirty = false;
        }
    }

  if (nor->cfg.transport_mode == OS_TRANSPORT_IRQ)
    {
      os_device_irq_disable(nor->dev);
      (void)os_device_irq_detach(nor->dev, 0u);
    }

  flags = spin_lock_irqsave(&nor->lock);
  nor->xip_active   = false;
  nor->session_open = false;
  nor->xfer_state   = XSPI_XFER_IDLE;
  spin_unlock_irqrestore(&nor->lock, flags);
  xspi_clear_abort(nor);

  os_device_clock_disable(nor->dev);
}

static void xspi_mtd_abort(os_mtd_backend *hw)
{
  stm32h7_xspi_nor *nor = xspi_from_backend(hw);
  irqstate_t flags;
  bool should_post = false;

  /* Safety invariant: NEVER touch controller or latch abort while XIP is active */
  flags = spin_lock_irqsave(&nor->lock);
  if (!nor->xip_active)
    {
      __atomic_store_n(&nor->abort_requested, true, __ATOMIC_RELEASE);
      should_post = nor->session_open &&
                    (nor->cfg.transport_mode == OS_TRANSPORT_IRQ);
    }
  spin_unlock_irqrestore(&nor->lock, flags);

  if (should_post)
    {
      (void)nxsem_post(&nor->xfer_sem);
    }
}

static os_result xspi_mtd_get_info(os_mtd_backend *hw, os_mtd_info *out)
{
  stm32h7_xspi_nor *nor = xspi_from_backend(hw);

  if (out == NULL)
    {
      return STM32H7_XSPI_RES(OS_INVALID_ARGUMENT);
    }

  *out = nor->info;
  return OS_RESULT_OK;
}

static os_result xspi_mtd_read(os_mtd_backend *hw,
                               uint64_t offset,
                               uint8_t *buf,
                               uint32_t len,
                               os_deadline deadline)
{
  stm32h7_xspi_nor *nor = xspi_from_backend(hw);
  stm32h7_qspi_read_plan plan;
  uint32_t max_chunk;
  uint32_t out_pos = 0u;
  uint32_t mid_done = 0u;
  os_result res;

  if (nor->xip_active)
    {
      return STM32H7_XSPI_RES(OS_BUSY);
    }

  if (len > 0u && buf == NULL)
    {
      return STM32H7_XSPI_RES(OS_INVALID_ARGUMENT);
    }

  /* Range check BEFORE len == 0 early exit */
  OS_TRY(xspi_check_range(nor, offset, (uint64_t)len));
  if (len == 0u)
    {
      return OS_RESULT_OK;
    }

  if (!stm32h7_qspi_plan_read_split(nor->cfg.is_dual_flash,
                                    nor->cfg.total_bytes,
                                    (uint32_t)offset,
                                    len,
                                    &plan))
    {
      return STM32H7_XSPI_RES(OS_INVALID_ARGUMENT);
    }

  res = xspi_ensure_clean_hw(nor);
  if (res.code != OS_OK)
    {
      goto out;
    }

  if (plan.has_head)
    {
      uint8_t pair[2];
      res = xspi_read_hw_block(nor, plan.head_hw_addr, pair, 2u, deadline);
      if (res.code != OS_OK)
        {
          goto out;
        }
      buf[out_pos++] = pair[1];
    }

  max_chunk = (nor->cfg.transport_mode == OS_TRANSPORT_IRQ) ?
              XSPI_IRQ_CHUNK_BYTES : XSPI_POLL_CHUNK_BYTES;

  while (mid_done < plan.mid_len)
    {
      uint32_t chunk = plan.mid_len - mid_done;
      if (chunk > max_chunk)
        {
          chunk = max_chunk;
        }

      res = xspi_read_hw_block(nor, plan.mid_addr + mid_done,
                               buf + out_pos, chunk, deadline);
      if (res.code != OS_OK)
        {
          goto out;
        }
      mid_done += chunk;
      out_pos  += chunk;
    }

  if (plan.has_tail)
    {
      uint8_t pair[2];
      res = xspi_read_hw_block(nor, plan.tail_hw_addr, pair, 2u, deadline);
      if (res.code != OS_OK)
        {
          goto out;
        }
      buf[out_pos++] = pair[0];
    }

  res = OS_RESULT_OK;

out:
  xspi_clear_abort(nor);
  return res;
}

static os_result xspi_mtd_write(os_mtd_backend *hw,
                                uint64_t offset,
                                const uint8_t *buf,
                                uint32_t len,
                                os_deadline deadline)
{
  stm32h7_xspi_nor *nor = xspi_from_backend(hw);
  uint32_t done = 0u;
  os_result res;

  if (nor->xip_active)
    {
      return STM32H7_XSPI_RES(OS_BUSY);
    }

  if (len > 0u && buf == NULL)
    {
      return STM32H7_XSPI_RES(OS_INVALID_ARGUMENT);
    }

  OS_TRY(xspi_check_range(nor, offset, (uint64_t)len));
  if (len == 0u)
    {
      return OS_RESULT_OK;
    }

  res = xspi_ensure_clean_hw(nor);
  if (res.code != OS_OK)
    {
      goto out;
    }

  while (done < len)
    {
      stm32h7_qspi_write_plan plan;

      if (xspi_is_aborted(nor))
        {
          res = STM32H7_XSPI_RES(OS_CANCELLED);
          goto out;
        }

      if (!stm32h7_qspi_plan_write_page(nor->cfg.is_dual_flash,
                                        nor->cfg.total_bytes,
                                        nor->cfg.page_size,
                                        (uint32_t)(offset + done),
                                        len - done,
                                        &plan))
        {
          res = STM32H7_XSPI_RES(OS_INVALID_ARGUMENT);
          goto out;
        }

      /* Non-ECC NOR 0xFF lossless padding in per-instance tx_page_buf */
      if (plan.lead_pad != 0u)
        {
          nor->tx_page_buf[0] = 0xFFu;
        }
      memcpy(nor->tx_page_buf + plan.lead_pad, buf + done, plan.chunk_len);
      if (plan.trail_pad != 0u)
        {
          nor->tx_page_buf[plan.lead_pad + plan.chunk_len] = 0xFFu;
        }

      res = xspi_program_hw_page(nor, plan.hw_addr, plan.hw_len, deadline);
      if (res.code != OS_OK)
        {
          goto out;
        }
      done += plan.chunk_len;
    }

  res = OS_RESULT_OK;

out:
  xspi_clear_abort(nor);
  return res;
}

static os_result xspi_mtd_erase(os_mtd_backend *hw,
                                uint64_t offset,
                                uint64_t len,
                                os_deadline deadline)
{
  stm32h7_xspi_nor *nor = xspi_from_backend(hw);
  uint32_t erase_size = nor->cfg.erase_size;
  uint32_t block_size = nor->cfg.block_erase_size;
  uint64_t pos;
  uint64_t remaining;
  os_result res;

  if (nor->xip_active)
    {
      return STM32H7_XSPI_RES(OS_BUSY);
    }

  /* Range check BEFORE alignment and BEFORE len == 0 (OOB -> INVALID_ARGUMENT) */
  OS_TRY(xspi_check_range(nor, offset, len));

  if ((offset % erase_size) != 0u || (len % erase_size) != 0u)
    {
      return STM32H7_XSPI_RES(OS_ALIGNMENT_ERROR);
    }

  if (len == 0u)
    {
      return OS_RESULT_OK;
    }

  res = xspi_ensure_clean_hw(nor);
  if (res.code != OS_OK)
    {
      goto out;
    }

  pos       = offset;
  remaining = len;
  while (remaining > 0u)
    {
      bool use_block = (block_size > 0u) &&
                       (nor->cfg.block_erase_cmd != 0u) &&
                       ((pos % block_size) == 0u) &&
                       (remaining >= (uint64_t)block_size);
      uint8_t opcode = use_block ? nor->cfg.block_erase_cmd :
                                   nor->cfg.sector_erase_cmd;
      uint32_t step = use_block ? block_size : erase_size;

      if (xspi_is_aborted(nor))
        {
          res = STM32H7_XSPI_RES(OS_CANCELLED);
          goto out;
        }

      res = xspi_erase_unit(nor, opcode, (uint32_t)pos, deadline);
      if (res.code != OS_OK)
        {
          goto out;
        }
      pos       += step;
      remaining -= step;
    }

  res = OS_RESULT_OK;

out:
  xspi_clear_abort(nor);
  return res;
}

static os_result xspi_mtd_xip_enter(os_mtd_backend *hw,
                                    os_mtd_xip_view *out,
                                    os_deadline deadline)
{
  stm32h7_xspi_nor *nor = xspi_from_backend(hw);
  uint8_t xip_access;
  irqstate_t flags;
  os_result res;

  if (out == NULL)
    {
      return STM32H7_XSPI_RES(OS_INVALID_ARGUMENT);
    }

  if (nor->xip_active)
    {
      return STM32H7_XSPI_RES(OS_BUSY);
    }

  res = xspi_ensure_clean_hw(nor);
  if (res.code != OS_OK)
    {
      goto out;
    }

  /* 1. Confirm SR1.WIP == 0 (RDSR1 AddressMode=NONE also satisfies QSPI ES0392) */
  res = xspi_wait_wip_clear(nor, deadline, true);
  if (res.code != OS_OK)
    {
      goto out;
    }

  if (xspi_is_aborted(nor))
    {
      res = STM32H7_XSPI_RES(OS_CANCELLED);
      goto out;
    }

  /* 2. Switch controller into Memory-Mapped mode */
  res = nor->hw_ops->enter_mem_mapped(nor);
  if (res.code != OS_OK)
    {
      goto out;
    }

  /* 3. No extra flush needed: stm32h7_mpu_disable_region() ->
   *    mpu_update_region_atomic() unconditionally flushes D-cache (and
   *    invalidates I-cache when executable) on unmap.
   */

  /* 4. Enable instance MPU region (RO + WT + optional Exec) */
  res = stm32h7_mpu_config_external_flash(nor->cfg.mpu_region,
                                          (uint32_t)nor->cfg.xip_base,
                                          nor->cfg.total_bytes,
                                          nor->cfg.allow_xip_execute);
  if (res.code != OS_OK)
    {
      if (xspi_leave_mem_mapped(nor).code != OS_OK)
        {
          nor->hw_dirty = true;
        }
      goto out;
    }

  /* 5. In-place refresh of memory window policy */
  xip_access = (uint8_t)(OS_MEMORY_ACCESS_READ |
                         (nor->cfg.allow_xip_execute ?
                          OS_MEMORY_ACCESS_EXECUTE : 0u));
  res = stm32h7_memory_refresh_window(nor->cfg.xip_base,
                                      (size_t)nor->cfg.total_bytes,
                                      xip_access);
  if (res.code != OS_OK)
    {
      if (xspi_unmap_xip_window(nor).code != OS_OK)
        {
          nor->hw_dirty = true;
        }
      goto out;
    }

  flags = spin_lock_irqsave(&nor->lock);
  nor->xip_active = true;
  spin_unlock_irqrestore(&nor->lock, flags);

  out->base       = (const uint8_t *)nor->cfg.xip_base;
  out->bus_addr   = nor->cfg.xip_base;
  out->size_bytes = (uint64_t)nor->cfg.total_bytes;
  out->executable = nor->cfg.allow_xip_execute;
  res = OS_RESULT_OK;

out:
  xspi_clear_abort(nor);
  return res;
}

static os_result xspi_mtd_xip_exit(os_mtd_backend *hw)
{
  stm32h7_xspi_nor *nor = xspi_from_backend(hw);
  os_result res;
  irqstate_t flags;

  if (!nor->xip_active)
    {
      return OS_RESULT_OK;
    }

  res = xspi_unmap_xip_window(nor);
  if (res.code == OS_OK)
    {
      flags = spin_lock_irqsave(&nor->lock);
      nor->xip_active = false;
      spin_unlock_irqrestore(&nor->lock, flags);
      nor->hw_dirty = false;
      return OS_RESULT_OK;
    }

  nor->hw_dirty = true;
  return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_MM_EXIT);
}

static const os_mtd_backend_ops g_xspi_mtd_ops =
{
  .open      = xspi_mtd_open,
  .close     = xspi_mtd_close,
  .abort     = xspi_mtd_abort,
  .get_info  = xspi_mtd_get_info,
  .read      = xspi_mtd_read,
  .write     = xspi_mtd_write,
  .erase     = xspi_mtd_erase,
  .xip_enter = xspi_mtd_xip_enter,
  .xip_exit  = xspi_mtd_xip_exit
};

/* =========================================================================
 * Shared Probe Validation & NOR Identification / Quad Enable
 * =========================================================================
 */

os_result stm32h7_xspi_validate_common_config(const os_device_desc *dev,
                                              const stm32h7_xspi_nor_cfg *cfg,
                                              uint32_t max_bytes)
{
  bool is_dual;
  uint32_t min_bytes;
  uint32_t min_erase;
  uint32_t per_chip_bytes;
  os_result mpu_res;

  if (dev == NULL || cfg == NULL)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_CFG_NULL);
    }

  if (dev->family != OS_FAMILY_MTD)
    {
      return STM32H7_XSPI_RES(OS_TYPE_MISMATCH);
    }

  is_dual   = cfg->is_dual_flash;
  min_bytes = is_dual ? (STM32H7_XSPI_MIN_BYTES * 2u) : STM32H7_XSPI_MIN_BYTES;
  min_erase = is_dual ? 8192u : 4096u;

  if (!stm32h7_is_pow2_u32(cfg->total_bytes) ||
      cfg->total_bytes < min_bytes ||
      cfg->total_bytes > max_bytes)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_TOTAL_BYTES);
    }

  mpu_res = stm32h7_mpu_validate_external_flash(cfg->mpu_region,
                                                (uint32_t)cfg->xip_base,
                                                cfg->total_bytes);
  if (mpu_res.code != OS_OK)
    {
      return STM32H7_XSPI_ERR(mpu_res.code, XSPI_ERR_MPU_VALIDATE);
    }

  if (cfg->erase_size < min_erase ||
      !stm32h7_is_pow2_u32(cfg->erase_size) ||
      (cfg->total_bytes % cfg->erase_size) != 0u)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_ERASE_SIZE);
    }

  if (cfg->page_size < (is_dual ? 2u : 1u) ||
      !stm32h7_is_pow2_u32(cfg->page_size) ||
      cfg->page_size > cfg->erase_size ||
      cfg->page_size > STM32H7_XSPI_MAX_PAGE_BYTES)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_PAGE_SIZE);
    }

  if (cfg->block_erase_size != 0u &&
      (!stm32h7_is_pow2_u32(cfg->block_erase_size) ||
       cfg->block_erase_size < cfg->erase_size ||
       (cfg->total_bytes % cfg->block_erase_size) != 0u ||
       cfg->block_erase_cmd == 0u))
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_BLOCK_ERASE);
    }

  if (cfg->cs_high_time_cycles < 1u || cfg->cs_high_time_cycles > 8u)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_CS_HIGH_TIME);
    }

  /* Strict opcode <-> address_size_bits coupling */
  per_chip_bytes = is_dual ? (cfg->total_bytes / 2u) : cfg->total_bytes;
  if (cfg->quad_read_cmd == STM32H7_XSPI_CMD_QUAD_OUT_READ_4B ||
      cfg->quad_read_cmd == STM32H7_XSPI_CMD_QUAD_IO_READ_4B)
    {
      if (cfg->address_size_bits != 32u)
        {
          return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_READ_OPCODE);
        }
    }
  else if (cfg->quad_read_cmd == STM32H7_XSPI_CMD_QUAD_OUT_READ_3B ||
           cfg->quad_read_cmd == STM32H7_XSPI_CMD_QUAD_IO_READ_3B)
    {
      if (cfg->address_size_bits != 24u ||
          per_chip_bytes > STM32H7_XSPI_MAX_24BIT_CHIP_BYTES)
        {
          return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_READ_OPCODE);
        }
    }
  else
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_READ_OPCODE);
    }

  if (cfg->quad_read_cmd == STM32H7_XSPI_CMD_QUAD_IO_READ_4B ||
      cfg->quad_read_cmd == STM32H7_XSPI_CMD_QUAD_IO_READ_3B)
    {
      if (cfg->quad_read_dummy < 2u || cfg->quad_read_dummy > 31u)
        {
          return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_CMD_PARAMS);
        }
    }
  else if (cfg->quad_read_dummy > 31u)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_CMD_PARAMS);
    }

  if (cfg->quad_prog_cmd == 0u || cfg->sector_erase_cmd == 0u)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_CMD_PARAMS);
    }

  if (cfg->transport_mode != OS_TRANSPORT_POLL &&
      cfg->transport_mode != OS_TRANSPORT_IRQ)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_TRANSPORT);
    }

  if (cfg->transport_mode == OS_TRANSPORT_IRQ)
    {
      if (stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 1u ||
          !stm32h7_probe_check_irq(dev, 0u, cfg->irqn))
        {
          return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_IRQ_RESOURCE);
        }
    }
  else if (stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 0u)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_IRQ_RESOURCE);
    }

  if (cfg->expected_jedec_id == 0u ||
      (cfg->expected_jedec_id & UINT32_C(0xFF000000)) != 0u)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_JEDEC_CFG);
    }

  return OS_RESULT_OK;
}

os_result stm32h7_xspi_nor_init_base(stm32h7_xspi_nor *nor,
                                     const os_device_desc *dev,
                                     const stm32h7_xspi_hw_ops *hw_ops,
                                     const stm32h7_xspi_nor_cfg *cfg,
                                     uint64_t *out_ker_hz)
{
  const struct stm32h7_rcc_config *rcc_cfg;
  uint64_t ker_hz = 0u;
  os_result res;

  rcc_cfg = stm32h7_find_rcc_config(dev);
  if (rcc_cfg == NULL ||
      rcc_cfg->bus_group == 0u ||
      rcc_cfg->ll_bus_periph == 0u)
    {
      syslog(LOG_ERR, "stm32h7_xspi: missing RCC clock resource\n");
      return STM32H7_XSPI_ERR(OS_CONFIG_CONFLICT, XSPI_ERR_RCC_RESOURCE);
    }

  res = os_device_clock_rate_hz(dev, 0u, &ker_hz);
  if (res.code != OS_OK || ker_hz == 0u)
    {
      syslog(LOG_ERR, "stm32h7_xspi: failed to query kernel clock (code=%u)\n",
             (unsigned int)res.code);
      return STM32H7_XSPI_ERR(OS_CONFIG_CONFLICT, XSPI_ERR_CLOCK_QUERY);
    }

  if (!stm32h7_ll_bus_clock_control((uint8_t)rcc_cfg->bus_group,
                                    rcc_cfg->ll_bus_periph,
                                    true, true))
    {
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_RCC_RESET);
    }
  __DSB();

  if (stm32h7_enable_io_compensation().code != OS_OK)
    {
      syslog(LOG_ERR, "stm32h7_xspi: I/O compensation cell timeout\n");
      return STM32H7_XSPI_ERR(OS_TIMEOUT, XSPI_ERR_IO_COMP);
    }

  if (nxsem_init(&nor->xfer_sem, 0, 0) < 0)
    {
      return STM32H7_XSPI_ERR(OS_UNAVAILABLE, XSPI_ERR_SEM_INIT);
    }
  (void)nxsem_set_protocol(&nor->xfer_sem, SEM_PRIO_NONE);

  nor->backend.ops         = &g_xspi_mtd_ops;
  nor->irq_listener.on_irq = xspi_irq_trampoline;
  nor->hw_ops              = hw_ops;
  nor->dev                 = dev;
  nor->cfg                 = *cfg;
  spin_lock_init(&nor->lock);
  nor->rcc_bus_group       = (uint8_t)rcc_cfg->bus_group;
  nor->rcc_bus_periph      = rcc_cfg->ll_bus_periph;
  nor->xfer_state          = XSPI_XFER_IDLE;
  nor->hw_dirty            = false;

  if (out_ker_hz != NULL)
    {
      *out_ker_hz = ker_hz;
    }

  return OS_RESULT_OK;
}

void stm32h7_xspi_nor_deinit_base(stm32h7_xspi_nor *nor)
{
  if (nor == NULL)
    {
      return;
    }

  (void)nxsem_destroy(&nor->xfer_sem);
}

/* Winbond / GigaDevice Quad-SPI NOR SR2.QE (bit 1, 0x02) enable sequence.
 * Uses a separate verify_sr2 buffer on volatile 0x50+0x31 readback so original
 * sr2 bits are NEVER clobbered prior to non-volatile 0x06+0x31 fallback.
 */
static os_result xspi_enable_quad_mode(stm32h7_xspi_nor *nor)
{
  bool is_dual = nor->cfg.is_dual_flash;
  uint32_t reg_len = is_dual ? 2u : 1u;
  uint8_t sr2[2] = { 0u, 0u };
  uint8_t wval[2];
  uint8_t verify_sr2[2];
  os_result res;

  OS_TRY(nor->hw_ops->cmd_read_reg(nor, STM32H7_XSPI_CMD_READ_SR2,
                                   sr2, reg_len,
                                   STM32H7_XSPI_PROBE_TIMEOUT_MS));

  if (stm32h7_qspi_sr_all_set(is_dual, sr2, STM32H7_XSPI_SR2_QE))
    {
      return OS_RESULT_OK;
    }

  if (nor->cfg.volatile_qe_write)
    {
      wval[0] = (uint8_t)(sr2[0] | STM32H7_XSPI_SR2_QE);
      wval[1] = (uint8_t)(sr2[1] | STM32H7_XSPI_SR2_QE);

      res = nor->hw_ops->cmd_simple(nor, STM32H7_XSPI_CMD_WRITE_ENABLE_VSR,
                                    STM32H7_XSPI_PROBE_TIMEOUT_MS);
      if (res.code == OS_OK)
        {
          res = nor->hw_ops->cmd_write_reg(nor, STM32H7_XSPI_CMD_WRITE_SR2,
                                           wval, reg_len,
                                           STM32H7_XSPI_PROBE_TIMEOUT_MS);
        }

      if (res.code == OS_OK)
        {
          verify_sr2[0] = 0u;
          verify_sr2[1] = 0u;
          res = nor->hw_ops->cmd_read_reg(nor, STM32H7_XSPI_CMD_READ_SR2,
                                          verify_sr2, reg_len,
                                          STM32H7_XSPI_PROBE_TIMEOUT_MS);
          if (res.code == OS_OK &&
              stm32h7_qspi_sr_all_set(is_dual, verify_sr2, STM32H7_XSPI_SR2_QE))
            {
              return OS_RESULT_OK;
            }
        }
    }

  /* Non-volatile fallback: WREN (0x06) + WRSR2 (0x31) + WIP poll (no IRQ) */
  wval[0] = (uint8_t)(sr2[0] | STM32H7_XSPI_SR2_QE);
  wval[1] = (uint8_t)(sr2[1] | STM32H7_XSPI_SR2_QE);

  OS_TRY(nor->hw_ops->cmd_simple(nor, STM32H7_XSPI_CMD_WRITE_ENABLE,
                                 STM32H7_XSPI_PROBE_TIMEOUT_MS));
  OS_TRY(nor->hw_ops->cmd_write_reg(nor, STM32H7_XSPI_CMD_WRITE_SR2,
                                    wval, reg_len,
                                    STM32H7_XSPI_PROBE_TIMEOUT_MS));
  OS_TRY(xspi_wait_wip_clear(nor, OS_DEADLINE_MS(STM32H7_XSPI_PROBE_TIMEOUT_MS),
                             false));

  verify_sr2[0] = 0u;
  verify_sr2[1] = 0u;
  OS_TRY(nor->hw_ops->cmd_read_reg(nor, STM32H7_XSPI_CMD_READ_SR2,
                                   verify_sr2, reg_len,
                                   STM32H7_XSPI_PROBE_TIMEOUT_MS));

  if (!stm32h7_qspi_sr_all_set(is_dual, verify_sr2, STM32H7_XSPI_SR2_QE))
    {
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_QE_VERIFY);
    }

  return OS_RESULT_OK;
}

os_result stm32h7_xspi_nor_probe_finish(stm32h7_xspi_nor *nor,
                                        uint32_t *out_jedec_b1)
{
  uint8_t jedec_raw[6] = { 0u, 0u, 0u, 0u, 0u, 0u };
  uint32_t jedec_b1 = 0u;
  uint32_t jedec_b2 = 0u;
  bool is_dual = nor->cfg.is_dual_flash;

  /* 1. 1-line soft reset: 0x66 -> 0x99 -> 50 us -> bounded post-reset WIP wait */
  OS_TRY(nor->hw_ops->cmd_simple(nor, STM32H7_XSPI_CMD_ENABLE_RESET,
                                 STM32H7_XSPI_PROBE_TIMEOUT_MS));
  OS_TRY(nor->hw_ops->cmd_simple(nor, STM32H7_XSPI_CMD_RESET_DEVICE,
                                 STM32H7_XSPI_PROBE_TIMEOUT_MS));
  os_typed_sleep_us(50u);
  OS_TRY(xspi_wait_wip_clear(nor, OS_DEADLINE_MS(STM32H7_XSPI_PROBE_TIMEOUT_MS),
                             false));

  /* 2. Read & verify 24-bit JEDEC ID (both banks checked in Dual-Flash) */
  OS_TRY(nor->hw_ops->cmd_read_reg(nor, STM32H7_XSPI_CMD_READ_JEDEC_ID,
                                   jedec_raw, is_dual ? 6u : 3u,
                                   STM32H7_XSPI_PROBE_TIMEOUT_MS));

  if (!stm32h7_qspi_decode_jedec(is_dual, jedec_raw,
                                 nor->cfg.expected_jedec_id,
                                 &jedec_b1, &jedec_b2))
    {
      syslog(LOG_ERR,
             "stm32h7_xspi: JEDEC ID mismatch (b1=0x%06lx b2=0x%06lx exp=0x%06lx)\n",
             (unsigned long)jedec_b1,
             (unsigned long)jedec_b2,
             (unsigned long)nor->cfg.expected_jedec_id);
      return STM32H7_XSPI_ERR(OS_NOT_FOUND,
                              (jedec_b1 != nor->cfg.expected_jedec_id) ?
                              jedec_b1 : jedec_b2);
    }

  /* 3. Ensure Quad Enable (SR2.QE = 1) */
  OS_TRY(xspi_enable_quad_mode(nor));

  /* 4. Populate metadata and register into OS_FAMILY_MTD */
  nor->info.total_bytes = (uint64_t)nor->cfg.total_bytes;
  nor->info.erase_size  = nor->cfg.erase_size;
  nor->info.page_size   = nor->cfg.page_size;
  nor->info.jedec_id    = jedec_b1;
  nor->info.xip_base    = nor->cfg.xip_base;
  nor->info.caps        = OS_MTD_CAP_XIP;

  if (os_mtd_register_device(nor->dev, &nor->backend).code != OS_OK)
    {
      syslog(LOG_ERR, "stm32h7_xspi: os_mtd_register_device failed\n");
      return STM32H7_XSPI_ERR(OS_NO_MEMORY, XSPI_ERR_REGISTER);
    }

  if (out_jedec_b1 != NULL)
    {
      *out_jedec_b1 = jedec_b1;
    }

  return OS_RESULT_OK;
}
