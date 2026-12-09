/* STM32H7 family LL/IDMA three-tier (Poll / Irq / Dma) Typed SDMMC host controller driver */
#include <nuttx/config.h>
#include <nuttx/clock.h>
#include <nuttx/irq.h>
#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>
#ifdef CONFIG_SCHED_LPWORK
#  include <nuttx/wqueue.h>
#endif
#include <nuttx/typed/backend/block.h>
#include <nuttx/typed/backend/sdmmc.h>
#include <nuttx/typed/backend/sync.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_rcc.h>
#include <arch/chip/stm32h7_sdmmc.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_sdmmc.h>

#include "stm32h7_res_helpers.h"

#define STM32H7_SDMMC_MAX_KER_HZ      200000000u
#define STM32H7_SDMMC_IDENT_MAX_HZ    400000u
#define STM32H7_SDMMC_MAX_CLKDIV      0x3FFu
#define STM32H7_SDMMC_POWERUP_US      2500u
#define STM32H7_SDMMC_CD_DEBOUNCE_MS  80u

/* [ARCH-B2-3] Sector-aligned 25-bit DLEN ceiling: 65535u * 512u (never 0x01FFFF00u) */
#define STM32H7_SDMMC_MAX_DATA_BYTES  0x01FFFE00u

/* RM0468 §55.9.13 bit 27: IDMA transfer error interrupt enable omitted by CMSIS */
#define STM32H7_SDMMC_IT_IDMATE       SDMMC_STA_IDMATE

/* Command completion flags cleared AFTER response — excludes SDMMC_FLAG_BUSYD0END ([D-12]) */
#define STM32H7_SDMMC_CMD_DONE_FLAGS \
  (SDMMC_FLAG_CCRCFAIL | SDMMC_FLAG_CTIMEOUT | SDMMC_FLAG_CMDREND | \
   SDMMC_FLAG_CMDSENT  | SDMMC_FLAG_DABORT)

#define STM32H7_SDMMC_DATA_ERR_FLAGS \
  (SDMMC_FLAG_DCRCFAIL | SDMMC_FLAG_DTIMEOUT | SDMMC_FLAG_RXOVERR | \
   SDMMC_FLAG_TXUNDERR | SDMMC_FLAG_IDMATE)

#define STM32H7_SDMMC_ALL_XFER_IT \
  (SDMMC_IT_DCRCFAIL | SDMMC_IT_DTIMEOUT | SDMMC_IT_RXOVERR | \
   SDMMC_IT_TXUNDERR | SDMMC_IT_DATAEND  | SDMMC_IT_RXFIFOHF | \
   SDMMC_IT_TXFIFOHE | SDMMC_IT_IDMABTC  | SDMMC_IT_BUSYD0END | \
   STM32H7_SDMMC_IT_IDMATE)

#define SDMMC_HW_RES(c)               ((os_result){ (c), OS_DOMAIN_STORAGE, 0u, 0u })
#define SDMMC_HW_RES_DET(c, det)      ((os_result){ (c), OS_DOMAIN_STORAGE, 0u, (det) })

_Static_assert(STM32H7_SDMMC_MAX_DATA_BYTES == 65535u * OS_SDMMC_SECTOR_BYTES,
               "STM32H7_SDMMC_MAX_DATA_BYTES must equal 65535 * 512");
_Static_assert(STM32H7_SDMMC_MAX_DATA_BYTES <= SDMMC_MAX_DATA_LENGTH,
               "STM32H7_SDMMC_MAX_DATA_BYTES must fit 25-bit SDMMC DLEN");
_Static_assert(STM32H7_SDMMC_IT_IDMATE == 0x08000000UL,
               "STM32H7_SDMMC_IT_IDMATE must be bit 27");

typedef struct stm32h7_sdmmc_port
{
  os_sdmmc_slot                             slot;
  os_sdmmc_hc_backend                       hc;
  struct stm32h7_sdmmc_port                *next;
  os_irq_listener                           irq_listener;
  stm32h7_exti_listener                     cd_exti_listener;
  const os_device_desc                     *dev;
  const struct stm32h7_sdmmc_driver_config *hw_cfg;
  SDMMC_TypeDef                            *sdmmcx;
  spinlock_t                                lock;
  sem_t                                     busy_sem;
#ifdef CONFIG_SCHED_LPWORK
  struct work_s                             cd_debounce_work;
#endif
  const uint8_t                            *tx_buf;
  uint8_t                                  *rx_buf;
  uint32_t                                  xfer_len;
  uint32_t                                  xfer_offset;
  uint32_t                                  bus_hz;
  IRQn_Type                                 attached_irqn;
  uint8_t                                   transport_mode;
  uint8_t                                   cmd_port_index;
  uint8_t                                   cmd_line;
  uint8_t                                   cd_port_index;
  uint8_t                                   cd_line;
  uint8_t                                   wp_port_index;
  uint8_t                                   wp_line;
  bool                                      has_cd_pin;
  bool                                      has_wp_pin;
  bool                                      cd_active_low;
  bool                                      cd_irq_attached;
  bool                                      cd_irq_ready;
  bool                                      last_cd_present;
  bool                                      active_is_dma;
  bool                                      active_is_rx;
  bool                                      xfer_active;
  bool                                      waiting_busy;
  bool                                      busy_done;
  bool                                      bus_acquired;
  bool                                      irq_attached;
  bool                                      busy_sem_inited;
  bool                                      in_use;
} stm32h7_sdmmc_port;

_Static_assert(sizeof(stm32h7_sdmmc_port) <= sizeof(stm32h7_sdmmc_priv_storage),
               "stm32h7_sdmmc_priv_storage too small");
_Static_assert(_Alignof(stm32h7_sdmmc_port) <= _Alignof(stm32h7_sdmmc_priv_storage),
               "stm32h7_sdmmc_priv_storage alignment insufficient");

static stm32h7_sdmmc_port *g_sdmmc_port_head = NULL;

static void sdmmc_unlink_port(stm32h7_sdmmc_port *port)
{
  stm32h7_sdmmc_port **pp = &g_sdmmc_port_head;

  while (*pp != NULL)
    {
      if (*pp == port)
        {
          *pp = port->next;
          port->next = NULL;
          return;
        }

      pp = &(*pp)->next;
    }
}

static bool extract_pin_port_line(stm32h7_pin_spec spec,
                                  uint8_t *out_port,
                                  uint8_t *out_line)
{
  uint8_t port_idx;
  uint8_t line;

  if (!stm32h7_pin_spec_valid(spec))
    {
      return false;
    }

  port_idx = stm32h7_pin_port(spec);
  line = stm32h7_pin_line(spec);
  if (stm32h7_gpio_port_by_index(port_idx) == NULL)
    {
      return false;
    }

  if (out_port != NULL)
    {
      *out_port = port_idx;
    }
  if (out_line != NULL)
    {
      *out_line = line;
    }

  return true;
}

static uint32_t read_sdmmc_kernel_hz(const os_device_desc *dev)
{
  uint64_t rate_hz = 0u;

  if (os_device_clock_rate_hz(dev, 0u, &rate_hz).code != OS_OK ||
      rate_hz > UINT32_MAX)
    {
      return 0u;
    }

  return (uint32_t)rate_hz;
}

/* Bounded spin helpers for STM32H7 SDMMC2 (RM0468 §55.9.10 & §55.9.16):
 * 1) On IDMA RX DATAEND, wait briefly for RXFIFOE == 1 before disabling
 *    DCTRL/IDMACTRL so any final AHB2->AXI write burst drains cleanly.
 * 2) After clearing CMD/DLEN/DCTRL, wait briefly for DPSMACT == 0 before
 *    clearing IDMAEN (IDMACTRL cannot be modified while DPSMACT == 1).
 */
static void wait_sdmmc_rxfifo_empty_locked(SDMMC_TypeDef *sdmmcx)
{
  uint32_t spins;

  for (spins = 0u; spins < 8192u; spins++)
    {
      if (__SDMMC_GET_FLAG(sdmmcx,
                           SDMMC_FLAG_RXFIFOE | STM32H7_SDMMC_DATA_ERR_FLAGS))
        {
          return;
        }
    }
}

static void wait_sdmmc_dpsm_idle_locked(SDMMC_TypeDef *sdmmcx)
{
  uint32_t spins;

  for (spins = 0u; spins < 8192u; spins++)
    {
      if (!__SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_DPSMACT))
        {
          return;
        }
    }
}

/* ST ll_sdmmc.h omits DPSM-reset and IDMACTRL APIs; RM0468 §55.9.16 requires
 * DPSMACT == 0 before clearing IDMAEN.
 */
static void quiesce_dpsm_idma_locked(SDMMC_TypeDef *sdmmcx)
{
  WRITE_REG(sdmmcx->DLEN, 0u);
  WRITE_REG(sdmmcx->DCTRL, 0u);
  wait_sdmmc_dpsm_idle_locked(sdmmcx);
  WRITE_REG(sdmmcx->IDMACTRL, SDMMC_DISABLE_IDMA);
}

/* Silicon Law 6 & [B4-4]: Atomic CMD=0u halt, DLEN/DCTRL/FIFORST reset BEFORE
 * IDMA disable (RM0468 §55.9.16: IDMAEN requires DPSMACT == 0), & flag clear.
 */
static void abort_halt_hw_locked(SDMMC_TypeDef *sdmmcx)
{
  __SDMMC_DISABLE_IT(sdmmcx, STM32H7_SDMMC_ALL_XFER_IT);
  WRITE_REG(sdmmcx->CMD, 0u);
  WRITE_REG(sdmmcx->DLEN, 0u);
  WRITE_REG(sdmmcx->DCTRL, SDMMC_DCTRL_FIFORST);
  WRITE_REG(sdmmcx->DCTRL, 0u);
  wait_sdmmc_dpsm_idle_locked(sdmmcx);
  WRITE_REG(sdmmcx->IDMACTRL, SDMMC_DISABLE_IDMA);
  __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_FLAGS);
  __DSB();
}

/* Silicon Law 1: Ceiling CLKDIV computation (prevents ST HAL truncation overclock) */
static os_result compute_clkdiv(uint32_t kernel_hz,
                                uint32_t target_hz,
                                uint32_t *out_clkdiv,
                                uint32_t *out_actual_hz)
{
  uint32_t clkdiv;
  uint32_t actual_hz;

  if (kernel_hz == 0u || target_hz == 0u)
    {
      return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
    }

  if (target_hz >= kernel_hz)
    {
      clkdiv = 0u;
      actual_hz = kernel_hz;
    }
  else
    {
      uint64_t denom = 2ULL * (uint64_t)target_hz;
      uint64_t div = ((uint64_t)kernel_hz + denom - 1ULL) / denom;

      if (div == 0ULL)
        {
          div = 1ULL;
        }
      if (div > (uint64_t)STM32H7_SDMMC_MAX_CLKDIV)
        {
          return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
        }

      clkdiv = (uint32_t)div;
      actual_hz = kernel_hz / (2u * clkdiv);
    }

  if (out_clkdiv != NULL)
    {
      *out_clkdiv = clkdiv;
    }
  if (out_actual_hz != NULL)
    {
      *out_actual_hz = actual_hz;
    }

  return OS_RESULT_OK;
}

static bool map_bus_wide(os_sdmmc_bus_width width, uint32_t *out_wide)
{
  switch (width)
    {
      case OS_SDMMC_BUS_WIDTH_1B:
        *out_wide = SDMMC_BUS_WIDE_1B;
        return true;
      case OS_SDMMC_BUS_WIDTH_4B:
        *out_wide = SDMMC_BUS_WIDE_4B;
        return true;
      case OS_SDMMC_BUS_WIDTH_8B:
        *out_wide = SDMMC_BUS_WIDE_8B;
        return true;
      default:
        return false;
    }
}

static bool map_block_size(uint8_t block_size_log2, uint32_t *out_dblocksize)
{
  switch (block_size_log2)
    {
      case 0u:  *out_dblocksize = SDMMC_DATABLOCK_SIZE_1B;     return true;
      case 1u:  *out_dblocksize = SDMMC_DATABLOCK_SIZE_2B;     return true;
      case 2u:  *out_dblocksize = SDMMC_DATABLOCK_SIZE_4B;     return true;
      case 3u:  *out_dblocksize = SDMMC_DATABLOCK_SIZE_8B;     return true;
      case 4u:  *out_dblocksize = SDMMC_DATABLOCK_SIZE_16B;    return true;
      case 5u:  *out_dblocksize = SDMMC_DATABLOCK_SIZE_32B;    return true;
      case 6u:  *out_dblocksize = SDMMC_DATABLOCK_SIZE_64B;    return true;
      case 7u:  *out_dblocksize = SDMMC_DATABLOCK_SIZE_128B;   return true;
      case 8u:  *out_dblocksize = SDMMC_DATABLOCK_SIZE_256B;   return true;
      case 9u:  *out_dblocksize = SDMMC_DATABLOCK_SIZE_512B;   return true;
      case 10u: *out_dblocksize = SDMMC_DATABLOCK_SIZE_1024B;  return true;
      case 11u: *out_dblocksize = SDMMC_DATABLOCK_SIZE_2048B;  return true;
      case 12u: *out_dblocksize = SDMMC_DATABLOCK_SIZE_4096B;  return true;
      case 13u: *out_dblocksize = SDMMC_DATABLOCK_SIZE_8192B;  return true;
      case 14u: *out_dblocksize = SDMMC_DATABLOCK_SIZE_16384B; return true;
      default:  return false;
    }
}

static uint32_t compute_dtimer_cycles(uint32_t bus_hz, uint32_t timeout_ms)
{
  uint32_t eff_hz = bus_hz > 0u ? bus_hz : STM32H7_SDMMC_IDENT_MAX_HZ;
  uint32_t eff_ms = timeout_ms > 0u ? timeout_ms : 500u;
  uint64_t cycles = ((uint64_t)eff_hz * (uint64_t)eff_ms + 999ULL) / 1000ULL;

  if (cycles == 0ULL || cycles > 0xFFFFFFFFULL)
    {
      return 0xFFFFFFFFu;
    }

  return (uint32_t)cycles;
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

static void reset_poll_dpsm(SDMMC_TypeDef *sdmmcx)
{
  WRITE_REG(sdmmcx->CMD, 0u);
  WRITE_REG(sdmmcx->DCTRL, SDMMC_DCTRL_FIFORST);
  WRITE_REG(sdmmcx->DCTRL, 0u);
  WRITE_REG(sdmmcx->DLEN, 0u);
  __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_DATA_FLAGS);
}

static os_result decode_data_r1_error(uint32_t r1)
{
  /* [R2-01] SD Spec §4.3.5.1 & JEDEC JESD84-B51 §6.6.9: informational
   * ERASE_RESET indicates an earlier incomplete erase sequence was cleared
   * prior to executing this data transfer normally.
   */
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

static os_result send_cmd_and_wait_resp(SDMMC_TypeDef *sdmmcx,
                                        os_sdmmc_cmd *cmd,
                                        bool is_data_cmd,
                                        os_deadline deadline,
                                        const volatile bool *abort_flag)
{
  SDMMC_CmdInitTypeDef ccfg;
  uint32_t wait_flags;
  uint32_t sta;
  bool is_abort_cmd;

  if (cmd == NULL || cmd->cmd_index >= 64u)
    {
      return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
    }

  memset(&ccfg, 0, sizeof(ccfg));
  ccfg.Argument = cmd->arg;
  ccfg.CmdIndex = cmd->cmd_index;
  ccfg.WaitForInterrupt = SDMMC_WAIT_NO;
  ccfg.CPSM = SDMMC_CPSM_ENABLE;

  switch (cmd->resp_kind)
    {
      case OS_SDMMC_RESP_NONE:
        ccfg.Response = SDMMC_RESPONSE_NO;
        wait_flags = SDMMC_FLAG_CMDSENT | SDMMC_FLAG_CTIMEOUT;
        break;

      case OS_SDMMC_RESP_R2:
        ccfg.Response = SDMMC_RESPONSE_LONG;
        wait_flags = SDMMC_FLAG_CMDREND | SDMMC_FLAG_CCRCFAIL |
                     SDMMC_FLAG_CTIMEOUT;
        break;

      case OS_SDMMC_RESP_R1:
      case OS_SDMMC_RESP_R1B:
      case OS_SDMMC_RESP_R3:
      case OS_SDMMC_RESP_R6:
      case OS_SDMMC_RESP_R7:
        ccfg.Response = SDMMC_RESPONSE_SHORT;
        wait_flags = SDMMC_FLAG_CMDREND | SDMMC_FLAG_CCRCFAIL |
                     SDMMC_FLAG_CTIMEOUT;
        break;

      default:
        return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
    }

  is_abort_cmd = (cmd->flags & OS_SDMMC_CMD_FLAG_ABORT_XFER) != 0u;

  /* [D-12]: Clear SDMMC_STATIC_CMD_FLAGS (including BUSYD0END) ONLY BEFORE
   * issuing the command so R1b post-response D0 rising-edge latch is never wiped.
   */
  __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_CMD_FLAGS | SDMMC_FLAG_DABORT);

  /* [EXP-16]: Explicitly pair CMDTRANS and CMDSTOP on every command because
   * ST LL SDMMC_SendCommand's CMD_CLEAR_MASK omits both bits.
   */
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
      sta = sdmmcx->STA;
      if ((sta & wait_flags) != 0u && (sta & SDMMC_FLAG_CMDACT) == 0u)
        {
          break;
        }

      if (abort_flag != NULL && *abort_flag)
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

  /* [D-12]: Clear ONLY command completion flags — NEVER SDMMC_FLAG_BUSYD0END! */
  __SDMMC_CLEAR_FLAG(sdmmcx, STM32H7_SDMMC_CMD_DONE_FLAGS);

  if ((sta & SDMMC_FLAG_CTIMEOUT) != 0u)
    {
      return SDMMC_HW_RES_DET(OS_TIMEOUT, sta);
    }

  if ((sta & SDMMC_FLAG_CCRCFAIL) != 0u &&
      cmd->resp_kind != OS_SDMMC_RESP_R3)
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

static void stm32h7_sdmmc_abort_halt(os_sdmmc_hc_backend *hc)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  irqstate_t flags;
  bool wake_busy = false;

  if (!port->bus_acquired || port->sdmmcx == NULL)
    {
      return;
    }

  flags = spin_lock_irqsave(&port->lock);
  abort_halt_hw_locked(port->sdmmcx);
  port->xfer_active = false;
  port->active_is_dma = false;
  port->active_is_rx = false;
  port->tx_buf = NULL;
  port->rx_buf = NULL;
  port->xfer_len = 0u;
  port->xfer_offset = 0u;
  port->busy_done = false;
  if (port->waiting_busy)
    {
      port->waiting_busy = false;
      wake_busy = true;
    }
  spin_unlock_irqrestore(&port->lock, flags);

  if (wake_busy)
    {
      (void)nxsem_post(&port->busy_sem);
    }
}

/* [B4-3]: Pure semaphore wakeup hook (zero hardware register access) */
static void stm32h7_sdmmc_wake_waiters(os_sdmmc_hc_backend *hc)
{
  stm32h7_sdmmc_port *port;
  irqstate_t flags;
  bool wake_busy = false;

  if (hc == NULL)
    {
      return;
    }

  port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  flags = spin_lock_irqsave(&port->lock);
  if (port->waiting_busy)
    {
      wake_busy = true;
    }
  spin_unlock_irqrestore(&port->lock, flags);

  if (wake_busy)
    {
      (void)nxsem_post(&port->busy_sem);
    }
}

static void stm32h7_sdmmc_power_off(os_sdmmc_hc_backend *hc)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);

  if (!port->bus_acquired || port->sdmmcx == NULL)
    {
      return;
    }

  (void)SDMMC_PowerState_OFF(port->sdmmcx);
  port->bus_hz = 0u;
}

/* [D-3]: Paired peripheral clock + NVIC IRQ session acquisition */
static os_result stm32h7_sdmmc_acquire_bus_hw(os_sdmmc_hc_backend *hc)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  uint32_t kernel_hz;
  irqstate_t flags;
  os_result res;

  if (port->bus_acquired)
    {
      return OS_RESULT_OK;
    }

  OS_TRY(os_device_clock_enable(port->dev));

  kernel_hz = read_sdmmc_kernel_hz(port->dev);
  if (kernel_hz == 0u || kernel_hz > STM32H7_SDMMC_MAX_KER_HZ)
    {
      os_device_clock_disable(port->dev);
      return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
    }

  flags = spin_lock_irqsave(&port->lock);
  abort_halt_hw_locked(port->sdmmcx);
  (void)SDMMC_PowerState_OFF(port->sdmmcx);
  port->xfer_active = false;
  port->waiting_busy = false;
  port->busy_done = false;
  port->bus_hz = 0u;
  spin_unlock_irqrestore(&port->lock, flags);

  os_typed_sem_drain(&port->busy_sem);

  if (port->transport_mode != OS_TRANSPORT_POLL)
    {
      res = os_device_irq_enable(port->dev);
      if (res.code != OS_OK)
        {
          os_device_clock_disable(port->dev);
          return res;
        }
    }

  port->bus_acquired = true;
  return OS_RESULT_OK;
}

/* [D-3]: Symmetric quiesce + PowerState_OFF + NVIC disable + peripheral clock park */
static void stm32h7_sdmmc_release_bus_hw(os_sdmmc_hc_backend *hc)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);

  if (!port->bus_acquired)
    {
      return;
    }

  stm32h7_sdmmc_abort_halt(hc);
  stm32h7_sdmmc_power_off(hc);

  if (port->transport_mode != OS_TRANSPORT_POLL)
    {
      os_device_irq_disable(port->dev);
    }

  port->bus_acquired = false;
  os_device_clock_disable(port->dev);
}

/* Silicon Law 2 & 3: >= 74 clocks at <= 400 kHz with PWRSAV=DISABLE & HWFC_EN=ENABLE */
static os_result stm32h7_sdmmc_power_up_clocks(os_sdmmc_hc_backend *hc)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  SDMMC_InitTypeDef init;
  uint32_t kernel_hz;
  uint32_t clkdiv = 0u;
  uint32_t actual_hz = 0u;

  if (!port->bus_acquired)
    {
      return SDMMC_HW_RES(OS_INVALID_CONTEXT);
    }

  OS_TRY(stm32h7_gpio_set_claimed_pin_open_drain(
      port->cmd_port_index, port->cmd_line, false));

  kernel_hz = read_sdmmc_kernel_hz(port->dev);
  OS_TRY(compute_clkdiv(kernel_hz, STM32H7_SDMMC_IDENT_MAX_HZ,
                        &clkdiv, &actual_hz));
  if (actual_hz > STM32H7_SDMMC_IDENT_MAX_HZ)
    {
      return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
    }

  memset(&init, 0, sizeof(init));
  init.ClockEdge           = SDMMC_CLOCK_EDGE_RISING;
  init.ClockPowerSave      = SDMMC_CLOCK_POWER_SAVE_DISABLE;
  init.BusWide             = SDMMC_BUS_WIDE_1B;
  init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_ENABLE;
  init.ClockDiv            = clkdiv;
  (void)SDMMC_Init(port->sdmmcx, init);

  (void)SDMMC_PowerState_ON(port->sdmmcx);
  port->bus_hz = actual_hz;

  os_typed_sleep_us(STM32H7_SDMMC_POWERUP_US);
  return OS_RESULT_OK;
}

static os_result stm32h7_sdmmc_set_bus(os_sdmmc_hc_backend *hc,
                                       const os_sdmmc_bus_config *cfg,
                                       uint32_t *out_actual_hz)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  SDMMC_InitTypeDef init;
  uint32_t kernel_hz;
  uint32_t bus_wide = SDMMC_BUS_WIDE_1B;
  uint32_t clkdiv = 0u;
  uint32_t actual_hz = 0u;

  if (!port->bus_acquired || cfg == NULL)
    {
      return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
    }

  if ((uint8_t)cfg->width > port->hw_cfg->bus_width ||
      !map_bus_wide(cfg->width, &bus_wide))
    {
      return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
    }

  /* [D-11]: Switch CMD pin between AF_OD (eMMC CMD1..CMD3) and AF_PP */
  OS_TRY(stm32h7_gpio_set_claimed_pin_open_drain(
      port->cmd_port_index, port->cmd_line, cfg->open_drain_cmd));

  kernel_hz = read_sdmmc_kernel_hz(port->dev);
  OS_TRY(compute_clkdiv(kernel_hz, cfg->target_hz, &clkdiv, &actual_hz));
  if (cfg->timing == OS_SDMMC_TIMING_IDENT &&
      actual_hz > STM32H7_SDMMC_IDENT_MAX_HZ)
    {
      return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
    }

  /* [EXP-16]: Bounded wait for CPSM/DPSM idle before modifying CLKCR */
  {
    uint64_t idle_until_ns = os_typed_now_ns() + UINT64_C(5000000);
    while (__SDMMC_GET_FLAG(port->sdmmcx,
                            SDMMC_FLAG_CMDACT | SDMMC_FLAG_DPSMACT))
      {
        if (os_typed_now_ns() >= idle_until_ns)
          {
            return SDMMC_HW_RES(OS_BUSY);
          }
      }
  }

  memset(&init, 0, sizeof(init));
  init.ClockEdge           = SDMMC_CLOCK_EDGE_RISING;
  init.ClockPowerSave      = cfg->power_save ? SDMMC_CLOCK_POWER_SAVE_ENABLE :
                                               SDMMC_CLOCK_POWER_SAVE_DISABLE;
  init.BusWide             = bus_wide;
  init.HardwareFlowControl = SDMMC_HARDWARE_FLOW_CONTROL_ENABLE;
  init.ClockDiv            = clkdiv;
  (void)SDMMC_Init(port->sdmmcx, init);
  /* SDMMC_Init() clears CLKCR.BUSSPEED via CLKCR_CLEAR_MASK (SDMMC_InitTypeDef
   * has no BusSpeed field); set BUSSPEED directly only when > 50 MHz.
   */
  if (actual_hz > 50000000u)
    {
      SET_BIT(port->sdmmcx->CLKCR, SDMMC_CLKCR_BUSSPEED);
    }

  port->bus_hz = actual_hz;
  if (out_actual_hz != NULL)
    {
      *out_actual_hz = actual_hz;
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_sdmmc_get_slot_signals(os_sdmmc_hc_backend *hc,
                                                bool *out_card_present,
                                                bool *out_write_protected)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  bool present = true;
  bool wp = false;

  if (port->has_cd_pin)
    {
      bool high = false;
      OS_TRY(stm32h7_gpio_read_claimed_pin(
          port->cd_port_index, port->cd_line, &high));
      present = port->hw_cfg->cd_active_low ? !high : high;
    }

  if (port->has_wp_pin)
    {
      bool high = false;
      OS_TRY(stm32h7_gpio_read_claimed_pin(
          port->wp_port_index, port->wp_line, &high));
      wp = port->hw_cfg->wp_active_low ? !high : high;
    }

  if (out_card_present != NULL)
    {
      *out_card_present = present;
    }
  if (out_write_protected != NULL)
    {
      *out_write_protected = wp;
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_sdmmc_exec_cmd(os_sdmmc_hc_backend *hc,
                                        os_sdmmc_cmd *cmd,
                                        os_deadline deadline,
                                        const volatile bool *abort_flag)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);

  if (!port->bus_acquired)
    {
      return SDMMC_HW_RES(OS_INVALID_CONTEXT);
    }

  return send_cmd_and_wait_resp(
      port->sdmmcx,
      cmd,
      (cmd != NULL && (cmd->flags & OS_SDMMC_CMD_FLAG_DATA_XFER) != 0u),
      deadline,
      abort_flag);
}

/* [D-12] & [B4-3]: Race-free BUSYD0END edge-latch busy wait with <= 50 us fast
 * probe, busy_done vs abort_halt separation, and exact deadline semaphore wait.
 */
static os_result stm32h7_sdmmc_wait_busy(os_sdmmc_hc_backend *hc,
                                         os_deadline deadline,
                                         const volatile bool *abort_flag)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  SDMMC_TypeDef *sdmmcx = port->sdmmcx;
  uint64_t spin_until_ns;
  irqstate_t flags;

  if (!port->bus_acquired)
    {
      return SDMMC_HW_RES(OS_INVALID_CONTEXT);
    }

  if (abort_flag != NULL && *abort_flag)
    {
      return SDMMC_HW_RES(OS_CANCELLED);
    }

  if (!__SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0))
    {
      __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0END);
      return OS_RESULT_OK;
    }

  spin_until_ns = os_typed_now_ns() + UINT64_C(50000);
  for (;;)
    {
      if (abort_flag != NULL && *abort_flag)
        {
          return SDMMC_HW_RES(OS_CANCELLED);
        }

      if (!__SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0) ||
          __SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0END))
        {
          __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0END);
          return OS_RESULT_OK;
        }

      if (os_typed_deadline_expired(deadline))
        {
          return SDMMC_HW_RES(OS_TIMEOUT);
        }

      if (os_typed_now_ns() >= spin_until_ns)
        {
          break;
        }
    }

  if (port->transport_mode == OS_TRANSPORT_POLL)
    {
      for (;;)
        {
          if (abort_flag != NULL && *abort_flag)
            {
              return SDMMC_HW_RES(OS_CANCELLED);
            }

          if (!__SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0) ||
              __SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0END))
            {
              __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0END);
              return OS_RESULT_OK;
            }

          if (os_typed_deadline_expired(deadline))
            {
              return SDMMC_HW_RES(OS_TIMEOUT);
            }

          os_typed_sleep_us(200u);
        }
    }

  os_typed_sem_drain(&port->busy_sem);

  flags = spin_lock_irqsave(&port->lock);
  if (abort_flag != NULL && *abort_flag)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SDMMC_HW_RES(OS_CANCELLED);
    }

  port->waiting_busy = true;
  port->busy_done = false;
  __SDMMC_ENABLE_IT(sdmmcx, SDMMC_IT_BUSYD0END);
  if (!__SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0) ||
      __SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0END))
    {
      __SDMMC_DISABLE_IT(sdmmcx, SDMMC_IT_BUSYD0END);
      __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0END);
      port->waiting_busy = false;
      spin_unlock_irqrestore(&port->lock, flags);
      return OS_RESULT_OK;
    }
  spin_unlock_irqrestore(&port->lock, flags);

  for (;;)
    {
      os_result wait_res = os_typed_sem_wait_deadline(&port->busy_sem,
                                                      deadline,
                                                      OS_DOMAIN_STORAGE);

      flags = spin_lock_irqsave(&port->lock);
      if ((abort_flag != NULL && *abort_flag) ||
          (!port->waiting_busy && !port->busy_done))
        {
          __SDMMC_DISABLE_IT(sdmmcx, SDMMC_IT_BUSYD0END);
          port->waiting_busy = false;
          port->busy_done = false;
          spin_unlock_irqrestore(&port->lock, flags);
          os_typed_sem_drain(&port->busy_sem);
          return SDMMC_HW_RES(OS_CANCELLED);
        }

      if (port->busy_done ||
          !__SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0) ||
          __SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0END))
        {
          __SDMMC_DISABLE_IT(sdmmcx, SDMMC_IT_BUSYD0END);
          __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0END);
          port->waiting_busy = false;
          port->busy_done = false;
          spin_unlock_irqrestore(&port->lock, flags);
          os_typed_sem_drain(&port->busy_sem);
          return OS_RESULT_OK;
        }

      if (wait_res.code != OS_OK)
        {
          __SDMMC_DISABLE_IT(sdmmcx, SDMMC_IT_BUSYD0END);
          port->waiting_busy = false;
          port->busy_done = false;
          spin_unlock_irqrestore(&port->lock, flags);
          os_typed_sem_drain(&port->busy_sem);
          return wait_res;
        }

      spin_unlock_irqrestore(&port->lock, flags);
    }
}

/* Silicon Law 4 & 5: Atomic CMDTRANS + 32-bit FIFO polling (zero SDMMC_GetFIFOCount) */
static os_result stm32h7_sdmmc_xfer_poll(os_sdmmc_hc_backend *hc,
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
  os_result res;

  if (!port->bus_acquired || cmd == NULL || byte_len == 0u ||
      byte_len > STM32H7_SDMMC_MAX_DATA_BYTES ||
      ((tx_buf == NULL) == (rx_buf == NULL)) ||
      !map_block_size(block_size_log2, &dblocksize) ||
      (byte_len % (UINT32_C(1) << block_size_log2)) != 0u)
    {
      return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
    }

  quiesce_dpsm_idma_locked(sdmmcx);
  __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_FLAGS);

  config_block_dpsm(sdmmcx, port->bus_hz, data_timeout_ms,
                    byte_len, dblocksize, rx_buf != NULL);

  res = send_cmd_and_wait_resp(sdmmcx, cmd, true, deadline, abort_flag);
  if (res.code != OS_OK)
    {
      reset_poll_dpsm(sdmmcx);
      return res;
    }

  res = decode_data_r1_error(cmd->resp[0]);
  if (res.code != OS_OK)
    {
      reset_poll_dpsm(sdmmcx);
      return res;
    }

  if (rx_buf != NULL)
    {
      for (;;)
        {
          bool progressed = false;
          uint32_t i;

          while ((byte_len - offset) >= 32u &&
                 __SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_RXFIFOHF))
            {
              for (i = 0u; i < 8u; i++)
                {
                  uint32_t word = SDMMC_ReadFIFO(sdmmcx);
                  memcpy(&rx_buf[offset], &word, 4u);
                  offset += 4u;
                }
              progressed = true;
            }

          while (offset < byte_len &&
                 !__SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_RXFIFOE))
            {
              uint32_t word = SDMMC_ReadFIFO(sdmmcx);
              uint32_t chunk = (byte_len - offset) >= 4u ? 4u : (byte_len - offset);
              memcpy(&rx_buf[offset], &word, chunk);
              offset += chunk;
              progressed = true;
            }

          if (__SDMMC_GET_FLAG(sdmmcx,
                               STM32H7_SDMMC_DATA_ERR_FLAGS | SDMMC_FLAG_DATAEND))
            {
              while (offset < byte_len &&
                     !__SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_RXFIFOE))
                {
                  uint32_t word = SDMMC_ReadFIFO(sdmmcx);
                  uint32_t chunk = (byte_len - offset) >= 4u ? 4u : (byte_len - offset);
                  memcpy(&rx_buf[offset], &word, chunk);
                  offset += chunk;
                }
              break;
            }

          if (!progressed)
            {
              if (abort_flag != NULL && *abort_flag)
                {
                  reset_poll_dpsm(sdmmcx);
                  return SDMMC_HW_RES(OS_CANCELLED);
                }

              if (os_typed_deadline_expired(deadline))
                {
                  reset_poll_dpsm(sdmmcx);
                  return SDMMC_HW_RES(OS_TIMEOUT);
                }
            }
        }
    }
  else
    {
      for (;;)
        {
          bool progressed = false;
          uint32_t i;

          while ((byte_len - offset) >= 32u &&
                 __SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_TXFIFOHE))
            {
              for (i = 0u; i < 8u; i++)
                {
                  uint32_t word = 0u;
                  memcpy(&word, &tx_buf[offset], 4u);
                  (void)SDMMC_WriteFIFO(sdmmcx, &word);
                  offset += 4u;
                }
              progressed = true;
            }

          while (offset < byte_len &&
                 !__SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_TXFIFOF))
            {
              uint32_t word = 0u;
              uint32_t chunk = (byte_len - offset) >= 4u ? 4u : (byte_len - offset);
              memcpy(&word, &tx_buf[offset], chunk);
              (void)SDMMC_WriteFIFO(sdmmcx, &word);
              offset += chunk;
              progressed = true;
            }

          if (__SDMMC_GET_FLAG(sdmmcx,
                               STM32H7_SDMMC_DATA_ERR_FLAGS | SDMMC_FLAG_DATAEND))
            {
              break;
            }

          if (!progressed)
            {
              if (abort_flag != NULL && *abort_flag)
                {
                  reset_poll_dpsm(sdmmcx);
                  return SDMMC_HW_RES(OS_CANCELLED);
                }

              if (os_typed_deadline_expired(deadline))
                {
                  reset_poll_dpsm(sdmmcx);
                  return SDMMC_HW_RES(OS_TIMEOUT);
                }
            }
        }
    }

  sta = sdmmcx->STA;
  reset_poll_dpsm(sdmmcx);

  if ((sta & SDMMC_FLAG_DTIMEOUT) != 0u)
    {
      return SDMMC_HW_RES_DET(OS_TIMEOUT, sta);
    }
  if ((sta & STM32H7_SDMMC_DATA_ERR_FLAGS) != 0u || offset < byte_len)
    {
      return SDMMC_HW_RES_DET(OS_IO_ERROR, sta);
    }

  return OS_RESULT_OK;
}

/* Silicon Law 4 & 5: IRQ fixed 8-word (32B) half-FIFO bursts (zero SDMMC_GetFIFOCount) */
static os_result stm32h7_sdmmc_xfer_irq(os_sdmmc_hc_backend *hc,
                                        os_sdmmc_cmd *cmd,
                                        const uint8_t *tx_buf,
                                        uint8_t *rx_buf,
                                        uint32_t byte_len,
                                        uint8_t block_size_log2,
                                        uint32_t data_timeout_ms)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  SDMMC_TypeDef *sdmmcx = port->sdmmcx;
  uint32_t dblocksize = 0u;
  uint32_t it_mask;
  os_deadline cmd_dl;
  irqstate_t flags;
  os_result res;

  if (!port->bus_acquired || cmd == NULL || byte_len == 0u ||
      byte_len > STM32H7_SDMMC_MAX_DATA_BYTES ||
      (byte_len & 3u) != 0u ||
      ((tx_buf == NULL) == (rx_buf == NULL)) ||
      !map_block_size(block_size_log2, &dblocksize) ||
      (byte_len % (UINT32_C(1) << block_size_log2)) != 0u)
    {
      return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&port->lock);
  if (port->xfer_active)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SDMMC_HW_RES(OS_BUSY);
    }
  port->xfer_active = true;
  port->active_is_dma = false;
  port->active_is_rx = (rx_buf != NULL);
  port->tx_buf = tx_buf;
  port->rx_buf = rx_buf;
  port->xfer_len = byte_len;
  port->xfer_offset = 0u;
  __SDMMC_DISABLE_IT(sdmmcx, STM32H7_SDMMC_ALL_XFER_IT);
  quiesce_dpsm_idma_locked(sdmmcx);
  __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_FLAGS);
  spin_unlock_irqrestore(&port->lock, flags);

  config_block_dpsm(sdmmcx, port->bus_hz, data_timeout_ms,
                    byte_len, dblocksize, rx_buf != NULL);

  cmd_dl = OS_DEADLINE_MS(data_timeout_ms > 0u ? data_timeout_ms : 500u);
  res = send_cmd_and_wait_resp(
      sdmmcx, cmd, true, cmd_dl, &port->slot.abort_requested);
  if (res.code == OS_OK)
    {
      res = decode_data_r1_error(cmd->resp[0]);
    }

  if (res.code != OS_OK)
    {
      flags = spin_lock_irqsave(&port->lock);
      abort_halt_hw_locked(sdmmcx);
      port->xfer_active = false;
      port->tx_buf = NULL;
      port->rx_buf = NULL;
      port->xfer_len = 0u;
      spin_unlock_irqrestore(&port->lock, flags);
      return res;
    }

  it_mask = SDMMC_IT_DCRCFAIL | SDMMC_IT_DTIMEOUT |
            SDMMC_IT_RXOVERR  | SDMMC_IT_TXUNDERR |
            SDMMC_IT_DATAEND  |
            (rx_buf != NULL ? SDMMC_IT_RXFIFOHF : SDMMC_IT_TXFIFOHE);

  flags = spin_lock_irqsave(&port->lock);
  if (port->xfer_active)
    {
      __SDMMC_ENABLE_IT(sdmmcx, it_mask);
    }
  spin_unlock_irqrestore(&port->lock, flags);
  return OS_RESULT_OK;
}

/* Silicon Law 4 & 6: Single-buffer IDMA + CMDTRANS + STM32H7_SDMMC_IT_IDMATE */
static os_result stm32h7_sdmmc_xfer_dma(os_sdmmc_hc_backend *hc,
                                        os_sdmmc_cmd *cmd,
                                        uintptr_t safe_dma_addr,
                                        bool is_rx,
                                        uint32_t byte_len,
                                        uint8_t block_size_log2,
                                        uint32_t data_timeout_ms)
{
  stm32h7_sdmmc_port *port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);
  SDMMC_TypeDef *sdmmcx = port->sdmmcx;
  uint32_t dblocksize = 0u;
  uint32_t it_mask;
  os_deadline cmd_dl;
  irqstate_t flags;
  os_result res;

  if (!port->bus_acquired || cmd == NULL || safe_dma_addr == 0u ||
      (safe_dma_addr & 3u) != 0u ||
      byte_len == 0u || byte_len > STM32H7_SDMMC_MAX_DATA_BYTES ||
      !map_block_size(block_size_log2, &dblocksize) ||
      (byte_len % (UINT32_C(1) << block_size_log2)) != 0u)
    {
      return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&port->lock);
  if (port->xfer_active)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return SDMMC_HW_RES(OS_BUSY);
    }
  port->xfer_active = true;
  port->active_is_dma = true;
  port->active_is_rx = is_rx;
  port->tx_buf = NULL;
  port->rx_buf = NULL;
  port->xfer_len = byte_len;
  port->xfer_offset = 0u;
  __SDMMC_DISABLE_IT(sdmmcx, STM32H7_SDMMC_ALL_XFER_IT);
  quiesce_dpsm_idma_locked(sdmmcx);
  __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_FLAGS);
  spin_unlock_irqrestore(&port->lock, flags);

  config_block_dpsm(sdmmcx, port->bus_hz, data_timeout_ms,
                    byte_len, dblocksize, is_rx);

  /* Match ST HAL HAL_SD_ReadBlocks_DMA/WriteBlocks_DMA ordering: enable
   * CMDTRANS before programming IDMABASE0 & IDMAEN (no ST LL API exists for
   * IDMA registers), then issue data command.
   */
  __SDMMC_CMDTRANS_ENABLE(sdmmcx);
  WRITE_REG(sdmmcx->IDMABASE0, (uint32_t)safe_dma_addr);
  WRITE_REG(sdmmcx->IDMACTRL, SDMMC_ENABLE_IDMA_SINGLE_BUFF);
  __DSB();

  cmd_dl = OS_DEADLINE_MS(data_timeout_ms > 0u ? data_timeout_ms : 500u);
  res = send_cmd_and_wait_resp(
      sdmmcx, cmd, true, cmd_dl, &port->slot.abort_requested);
  if (res.code == OS_OK)
    {
      res = decode_data_r1_error(cmd->resp[0]);
    }

  if (res.code != OS_OK)
    {
      flags = spin_lock_irqsave(&port->lock);
      abort_halt_hw_locked(sdmmcx);
      port->xfer_active = false;
      port->active_is_dma = false;
      port->active_is_rx = false;
      port->xfer_len = 0u;
      spin_unlock_irqrestore(&port->lock, flags);
      return res;
    }

  it_mask = SDMMC_IT_DCRCFAIL | SDMMC_IT_DTIMEOUT |
            SDMMC_IT_RXOVERR  | SDMMC_IT_TXUNDERR |
            SDMMC_IT_DATAEND  | STM32H7_SDMMC_IT_IDMATE;

  flags = spin_lock_irqsave(&port->lock);
  if (port->xfer_active)
    {
      __SDMMC_ENABLE_IT(sdmmcx, it_mask);
    }
  spin_unlock_irqrestore(&port->lock, flags);
  return OS_RESULT_OK;
}

static void stm32h7_sdmmc_irq_handler(os_irq_listener *self)
{
  stm32h7_sdmmc_port *port =
      OS_CONTAINER_OF(self, stm32h7_sdmmc_port, irq_listener);
  SDMMC_TypeDef *sdmmcx = port->sdmmcx;
  irqstate_t flags;
  uint32_t sta;
  uint32_t mask;
  bool wake_busy = false;
  bool notify_xfer = false;
  bool hw_cleared = false;
  os_result xfer_res = OS_RESULT_OK;

  flags = spin_lock_irqsave(&port->lock);
  sta = sdmmcx->STA;
  mask = sdmmcx->MASK;

  if ((mask & SDMMC_IT_BUSYD0END) != 0u &&
      ((sta & SDMMC_FLAG_BUSYD0END) != 0u ||
       (sta & SDMMC_FLAG_BUSYD0) == 0u))
    {
      __SDMMC_DISABLE_IT(sdmmcx, SDMMC_IT_BUSYD0END);
      __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_FLAG_BUSYD0END);
      hw_cleared = true;
      if (port->waiting_busy)
        {
          port->busy_done = true;
          port->waiting_busy = false;
          wake_busy = true;
        }
    }

  if (port->xfer_active)
    {
      if (!port->active_is_dma)
        {
          uint32_t i;

          if (port->rx_buf != NULL)
            {
              while ((port->xfer_len - port->xfer_offset) >= 32u &&
                     __SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_RXFIFOHF))
                {
                  for (i = 0u; i < 8u; i++)
                    {
                      uint32_t word = SDMMC_ReadFIFO(sdmmcx);
                      memcpy(&port->rx_buf[port->xfer_offset], &word, 4u);
                      port->xfer_offset += 4u;
                    }
                }
              if (port->xfer_offset >= port->xfer_len)
                {
                  __SDMMC_DISABLE_IT(sdmmcx, SDMMC_IT_RXFIFOHF);
                  hw_cleared = true;
                }
            }
          else if (port->tx_buf != NULL)
            {
              while ((port->xfer_len - port->xfer_offset) >= 32u &&
                     __SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_TXFIFOHE))
                {
                  for (i = 0u; i < 8u; i++)
                    {
                      uint32_t word = 0u;
                      memcpy(&word, &port->tx_buf[port->xfer_offset], 4u);
                      (void)SDMMC_WriteFIFO(sdmmcx, &word);
                      port->xfer_offset += 4u;
                    }
                }
              /* [B4-2]: When < 8 words (< 32B) remain and TXFIFOHE guarantees
               * >= 8 free FIFO slots, drain remaining 4B-aligned tail words.
               */
              if (port->xfer_offset < port->xfer_len &&
                  __SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_TXFIFOHE))
                {
                  while (port->xfer_offset < port->xfer_len)
                    {
                      uint32_t word = 0u;
                      memcpy(&word, &port->tx_buf[port->xfer_offset], 4u);
                      (void)SDMMC_WriteFIFO(sdmmcx, &word);
                      port->xfer_offset += 4u;
                    }
                }
              if (port->xfer_offset >= port->xfer_len)
                {
                  __SDMMC_DISABLE_IT(sdmmcx, SDMMC_IT_TXFIFOHE);
                  hw_cleared = true;
                }
            }
        }

      sta = sdmmcx->STA;
      if ((sta & STM32H7_SDMMC_DATA_ERR_FLAGS) != 0u)
        {
          xfer_res = (sta & SDMMC_FLAG_DTIMEOUT) != 0u
                       ? SDMMC_HW_RES_DET(OS_TIMEOUT, sta)
                       : SDMMC_HW_RES_DET(OS_IO_ERROR, sta);
          abort_halt_hw_locked(sdmmcx);
          hw_cleared = true;
          port->xfer_active = false;
          port->active_is_dma = false;
          port->active_is_rx = false;
          port->tx_buf = NULL;
          port->rx_buf = NULL;
          notify_xfer = true;
        }
      else if ((sta & SDMMC_FLAG_DATAEND) != 0u)
        {
          /* [B4-2]: Drain any residual !RXFIFOE words BEFORE resetting DCTRL
           * or comparing xfer_offset against xfer_len.
           */
          if (!port->active_is_dma && port->rx_buf != NULL)
            {
              while (port->xfer_offset < port->xfer_len &&
                     !__SDMMC_GET_FLAG(sdmmcx, SDMMC_FLAG_RXFIFOE))
                {
                  uint32_t word = SDMMC_ReadFIFO(sdmmcx);
                  uint32_t chunk = (port->xfer_len - port->xfer_offset) >= 4u
                                     ? 4u
                                     : (port->xfer_len - port->xfer_offset);
                  memcpy(&port->rx_buf[port->xfer_offset], &word, chunk);
                  port->xfer_offset += chunk;
                }
            }
          else if (port->active_is_dma && port->active_is_rx)
            {
              /* Wait for IDMA to drain the final RX FIFO burst before clearing
               * DCTRL / IDMACTRL (DPSMACT clears only after CMD/DCTRL = 0).
               */
              wait_sdmmc_rxfifo_empty_locked(sdmmcx);
            }

          sta = sdmmcx->STA;
          if ((sta & STM32H7_SDMMC_DATA_ERR_FLAGS) != 0u)
            {
              xfer_res = (sta & SDMMC_FLAG_DTIMEOUT) != 0u
                           ? SDMMC_HW_RES_DET(OS_TIMEOUT, sta)
                           : SDMMC_HW_RES_DET(OS_IO_ERROR, sta);
              abort_halt_hw_locked(sdmmcx);
              hw_cleared = true;
            }
          else
            {
              __SDMMC_DISABLE_IT(sdmmcx,
                                 SDMMC_IT_DATAEND  | SDMMC_IT_DCRCFAIL |
                                 SDMMC_IT_DTIMEOUT | SDMMC_IT_RXOVERR  |
                                 SDMMC_IT_TXUNDERR | SDMMC_IT_RXFIFOHF |
                                 SDMMC_IT_TXFIFOHE | SDMMC_IT_IDMABTC  |
                                 STM32H7_SDMMC_IT_IDMATE);
              WRITE_REG(sdmmcx->CMD, 0u);
              quiesce_dpsm_idma_locked(sdmmcx);
              __SDMMC_CLEAR_FLAG(sdmmcx, SDMMC_STATIC_DATA_FLAGS);
              (void)READ_REG(sdmmcx->IDMACTRL);
              hw_cleared = true;

              if (!port->active_is_dma && port->xfer_offset != port->xfer_len)
                {
                  xfer_res = SDMMC_HW_RES_DET(OS_IO_ERROR, sta);
                }
              else
                {
                  xfer_res = OS_RESULT_OK;
                }
            }

          port->xfer_active = false;
          port->active_is_dma = false;
          port->active_is_rx = false;
          port->tx_buf = NULL;
          port->rx_buf = NULL;
          notify_xfer = true;
        }
    }

  if (hw_cleared)
    {
      /* ARM AN321 §4.2: drain posted ICR/MASK writes before IRQ exit. */
      __DSB();
    }
  spin_unlock_irqrestore(&port->lock, flags);

  if (wake_busy)
    {
      (void)nxsem_post(&port->busy_sem);
    }

  if (notify_xfer)
    {
      os_sdmmc_hc_notify_xfer_done(&port->slot, xfer_res);
    }
}

#ifdef CONFIG_SCHED_LPWORK
static void stm32h7_sdmmc_cd_debounce_worker(void *arg)
{
  stm32h7_sdmmc_port *port = (stm32h7_sdmmc_port *)arg;
  irqstate_t flags;
  uint8_t cd_port_index;
  uint8_t cd_line;
  bool cd_active_low;
  bool high = false;
  bool present;

  if (port == NULL)
    {
      return;
    }

  flags = spin_lock_irqsave(&port->lock);
  if (!port->in_use || !port->cd_irq_attached || !port->cd_irq_ready)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }
  cd_port_index = port->cd_port_index;
  cd_line       = port->cd_line;
  cd_active_low = port->cd_active_low;
  spin_unlock_irqrestore(&port->lock, flags);

  if (stm32h7_gpio_read_claimed_pin(cd_port_index, cd_line, &high).code != OS_OK)
    {
      return;
    }

  present = cd_active_low ? !high : high;

  flags = spin_lock_irqsave(&port->lock);
  if (!port->in_use || !port->cd_irq_attached || !port->cd_irq_ready ||
      present == port->last_cd_present)
    {
      spin_unlock_irqrestore(&port->lock, flags);
      return;
    }
  port->last_cd_present = present;
  spin_unlock_irqrestore(&port->lock, flags);

  os_sdmmc_hc_notify_card_detect(&port->slot, present);
}

static void stm32h7_sdmmc_cd_exti_isr(stm32h7_exti_listener *self,
                                      uint32_t line)
{
  stm32h7_sdmmc_port *port;
  irqstate_t flags;

  (void)line;
  if (self == NULL)
    {
      return;
    }

  port = OS_CONTAINER_OF(self, stm32h7_sdmmc_port, cd_exti_listener);
  flags = spin_lock_irqsave(&port->lock);
  if (port->in_use && port->cd_irq_attached && port->cd_irq_ready)
    {
      (void)work_queue(LPWORK,
                       &port->cd_debounce_work,
                       stm32h7_sdmmc_cd_debounce_worker,
                       port,
                       (clock_t)MSEC2TICK(STM32H7_SDMMC_CD_DEBOUNCE_MS));
    }
  spin_unlock_irqrestore(&port->lock, flags);
}
#endif /* CONFIG_SCHED_LPWORK */

/* [ARCH-B4-1]: Tear down controller port before config_arena is wiped on
 * cross-DTB reboot (or on probe failure rollback). Never dereferences hw_cfg.
 */
static void stm32h7_sdmmc_deinit_hw(os_sdmmc_hc_backend *hc)
{
  stm32h7_sdmmc_port *port;
  irqstate_t flags;
  bool detach_cd = false;
  uint8_t cd_port_index = 0u;
  uint8_t cd_line = 0u;

  if (hc == NULL)
    {
      return;
    }

  port = OS_CONTAINER_OF(hc, stm32h7_sdmmc_port, hc);

  flags = spin_lock_irqsave(&port->lock);
  detach_cd = port->cd_irq_attached;
  cd_port_index = port->cd_port_index;
  cd_line = port->cd_line;
  port->cd_irq_ready = false;
  port->cd_irq_attached = false;
  spin_unlock_irqrestore(&port->lock, flags);

#ifdef CONFIG_SCHED_LPWORK
  if (detach_cd)
    {
      stm32h7_gpio_exti_detach(cd_port_index, cd_line);
      (void)work_cancel_sync(LPWORK, &port->cd_debounce_work);
    }
#else
  (void)detach_cd;
  (void)cd_port_index;
  (void)cd_line;
#endif

  if (port->bus_acquired)
    {
      stm32h7_sdmmc_release_bus_hw(&port->hc);
    }

  if (port->irq_attached)
    {
      stm32h7_irq_detach(port->attached_irqn);
      port->irq_attached = false;
    }

  if (port->busy_sem_inited)
    {
      (void)nxsem_destroy(&port->busy_sem);
      port->busy_sem_inited = false;
    }

#ifdef CONFIG_SCHED_LPWORK
  memset(&port->cd_debounce_work, 0, sizeof(port->cd_debounce_work));
#endif
  port->hc.ops                  = NULL;
  port->irq_listener.on_irq     = NULL;
  port->cd_exti_listener.on_exti = NULL;
  port->dev                = NULL;
  port->hw_cfg             = NULL;
  port->sdmmcx             = NULL;
  port->tx_buf             = NULL;
  port->rx_buf             = NULL;
  port->xfer_len           = 0u;
  port->xfer_offset        = 0u;
  port->bus_hz             = 0u;
  port->attached_irqn      = (IRQn_Type)0;
  port->transport_mode     = 0u;
  port->cmd_port_index     = 0u;
  port->cmd_line           = 0u;
  port->cd_port_index      = 0u;
  port->cd_line            = 0u;
  port->wp_port_index      = 0u;
  port->wp_line            = 0u;
  port->has_cd_pin         = false;
  port->has_wp_pin         = false;
  port->cd_active_low      = false;
  port->cd_irq_attached    = false;
  port->cd_irq_ready       = false;
  port->last_cd_present    = false;
  port->active_is_dma      = false;
  port->active_is_rx       = false;
  port->xfer_active        = false;
  port->waiting_busy       = false;
  port->busy_done          = false;
  port->bus_acquired       = false;
  port->in_use             = false;
  sdmmc_unlink_port(port);
}

static const os_sdmmc_hc_backend_ops g_stm32h7_sdmmc_ops =
{
  .acquire_bus_hw   = stm32h7_sdmmc_acquire_bus_hw,
  .release_bus_hw   = stm32h7_sdmmc_release_bus_hw,
  .set_bus          = stm32h7_sdmmc_set_bus,
  .power_up_clocks  = stm32h7_sdmmc_power_up_clocks,
  .power_off        = stm32h7_sdmmc_power_off,
  .get_slot_signals = stm32h7_sdmmc_get_slot_signals,
  .exec_cmd         = stm32h7_sdmmc_exec_cmd,
  .wait_busy        = stm32h7_sdmmc_wait_busy,
  .xfer_poll        = stm32h7_sdmmc_xfer_poll,
  .xfer_irq         = stm32h7_sdmmc_xfer_irq,
  .xfer_dma         = stm32h7_sdmmc_xfer_dma,
  .abort_halt       = stm32h7_sdmmc_abort_halt,
  .wake_waiters     = stm32h7_sdmmc_wake_waiters,
  .deinit_hw        = stm32h7_sdmmc_deinit_hw
};

static bool validate_hw_config(const os_device_desc *dev,
                               const struct stm32h7_sdmmc_driver_config *cfg,
                               const os_block_family_config_t *fam_cfg,
                               IRQn_Type *out_irqn,
                               uint8_t *out_cmd_port,
                               uint8_t *out_cmd_line,
                               bool *out_has_cd,
                               uint8_t *out_cd_port,
                               uint8_t *out_cd_line,
                               bool *out_has_wp,
                               uint8_t *out_wp_port,
                               uint8_t *out_wp_line)
{
  const struct stm32h7_rcc_config *rcc_cfg;
  const struct stm32h7_gpio_config *pin_cfg;
  IRQn_Type expected_irqn;

  if (cfg == NULL || cfg->instance == NULL)
    {
      return false;
    }

  if (cfg->instance_number == 1u)
    {
      if (cfg->instance != SDMMC1 ||
          cfg->idma_master_id != STM32H7_SDMMC1_IDMA_MASTER_ID)
        {
          return false;
        }
      expected_irqn = SDMMC1_IRQn;
    }
  else if (cfg->instance_number == 2u)
    {
      if (cfg->instance != SDMMC2 ||
          cfg->idma_master_id != STM32H7_SDMMC2_IDMA_MASTER_ID)
        {
          return false;
        }
      expected_irqn = SDMMC2_IRQn;
    }
  else
    {
      return false;
    }

  rcc_cfg = stm32h7_find_rcc_config(dev);
  if (rcc_cfg == NULL ||
      rcc_cfg->hal_periph_clk != RCC_PERIPHCLK_SDMMC ||
      cfg->irq_priority < 8u || cfg->irq_priority > 15u ||
      cfg->media_policy > (uint8_t)OS_SDMMC_MEDIA_EMMC_ONLY)
    {
      return false;
    }

  if (fam_cfg->dma.tx_mode != OS_TRANSPORT_POLL)
    {
      const struct stm32h7_irq_config *irq_cfg =
          stm32h7_find_irq_config(dev, 0u);
      if (irq_cfg == NULL ||
          irq_cfg->irqn != expected_irqn ||
          irq_cfg->priority < 8u || irq_cfg->priority > 15u)
        {
          return false;
        }
    }

  if (cfg->bus_width != (uint8_t)OS_SDMMC_BUS_WIDTH_1B &&
      cfg->bus_width != (uint8_t)OS_SDMMC_BUS_WIDTH_4B &&
      cfg->bus_width != (uint8_t)OS_SDMMC_BUS_WIDTH_8B)
    {
      return false;
    }

  if (cfg->media_policy == (uint8_t)OS_SDMMC_MEDIA_SD_ONLY &&
      cfg->bus_width == (uint8_t)OS_SDMMC_BUS_WIDTH_8B)
    {
      return false;
    }

  pin_cfg = stm32h7_find_gpio_config(dev);
  if (pin_cfg == NULL || pin_cfg->pins == NULL ||
      pin_cfg->pin_count < 2u + (uint32_t)cfg->bus_width ||
      !extract_pin_port_line(pin_cfg->pins[1], out_cmd_port, out_cmd_line))
    {
      return false;
    }

  *out_irqn = expected_irqn;
  *out_has_cd = false;
  *out_cd_port = 0u;
  *out_cd_line = 0u;
  if (cfg->cd_pin != STM32H7_PIN_SPEC_NONE)
    {
      if (!extract_pin_port_line(cfg->cd_pin, out_cd_port, out_cd_line))
        {
          return false;
        }
      *out_has_cd = true;
    }

  *out_has_wp = false;
  *out_wp_port = 0u;
  *out_wp_line = 0u;
  if (cfg->wp_pin != STM32H7_PIN_SPEC_NONE)
    {
      if (!extract_pin_port_line(cfg->wp_pin, out_wp_port, out_wp_line))
        {
          return false;
        }
      *out_has_wp = true;
    }

  return true;
}

static os_result stm32h7_sdmmc_probe(
    const os_device_desc *dev,
    const struct stm32h7_sdmmc_driver_config *cfg)
{
  const os_block_family_config_t *fam_cfg;
  stm32h7_sdmmc_port *port;
  os_sdmmc_slot_caps caps;
  uint32_t kernel_hz;
  IRQn_Type expected_irqn = (IRQn_Type)0;
  uint8_t cmd_port = 0u;
  uint8_t cmd_line = 0u;
  bool has_cd_pin = false;
  uint8_t cd_port = 0u;
  uint8_t cd_line = 0u;
  bool has_wp_pin = false;
  uint8_t wp_port = 0u;
  uint8_t wp_line = 0u;
  os_result res;

  if (dev == NULL || dev->family != OS_FAMILY_BLOCK)
    {
      return SDMMC_HW_RES(OS_INVALID_ARGUMENT);
    }

  fam_cfg = (const os_block_family_config_t *)(uintptr_t)dev->family_config;
  if (fam_cfg == NULL ||
      fam_cfg->dma.tx_mode != fam_cfg->dma.rx_mode ||
      !validate_hw_config(dev, cfg, fam_cfg, &expected_irqn,
                          &cmd_port, &cmd_line,
                          &has_cd_pin, &cd_port, &cd_line,
                          &has_wp_pin, &wp_port, &wp_line))
    {
      return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
    }

#ifndef CONFIG_OS_DMA
  if (fam_cfg->dma.tx_mode == OS_TRANSPORT_DMA)
    {
      return SDMMC_HW_RES(OS_UNSUPPORTED);
    }
#else
  if (fam_cfg->dma.tx_mode == OS_TRANSPORT_DMA &&
      (fam_cfg->dma.tx_master_id != cfg->idma_master_id ||
       fam_cfg->dma.rx_master_id != cfg->idma_master_id))
    {
      return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
    }
#endif

  kernel_hz = read_sdmmc_kernel_hz(dev);
  if (kernel_hz == 0u || kernel_hz > STM32H7_SDMMC_MAX_KER_HZ)
    {
      return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
    }

  /* [EXP-13]: Pre-validate both <= 400 kHz identification clock and requested
   * fam_cfg->max_hz against STM32H7 10-bit CLKDIV ceiling (0x3FFu) at probe().
   */
  {
    uint32_t probe_div = 0u;
    uint32_t probe_hz = 0u;

    OS_TRY(compute_clkdiv(
        kernel_hz, STM32H7_SDMMC_IDENT_MAX_HZ, &probe_div, &probe_hz));
    if (probe_hz > STM32H7_SDMMC_IDENT_MAX_HZ)
      {
        return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
      }

    OS_TRY(compute_clkdiv(kernel_hz, fam_cfg->max_hz, &probe_div, &probe_hz));
  }

  /* [ARCH-B4-1]: Cross-DTB reboot already tore down prior ports via
   * os_sdmmc_reset_all() -> deinit_hw(); reject duplicate controller instances
   * within the same DTB!
   */
  if (dev->drv_priv == 0u)
    {
      return SDMMC_HW_RES(OS_UNAVAILABLE);
    }

  port = (stm32h7_sdmmc_port *)dev->drv_priv;
  if (port->in_use)
    {
      return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
    }

  {
    stm32h7_sdmmc_port **pp = &g_sdmmc_port_head;

    while (*pp != NULL)
      {
        stm32h7_sdmmc_port *other = *pp;
        if (!other->in_use || other == port || other->hw_cfg == NULL)
          {
            *pp = other->next;
            continue;
          }

        if (other->hw_cfg->instance_number == cfg->instance_number)
          {
            return SDMMC_HW_RES(OS_CONFIG_CONFLICT);
          }

        pp = &other->next;
      }
  }

  /* Boot stage holds SDMMCx AHB clock enabled during probe(); reset hardware
   * into parked PowerState_OFF without issuing any card bus commands.
   */
  abort_halt_hw_locked(cfg->instance);
  (void)SDMMC_PowerState_OFF(cfg->instance);

  spin_lock_init(&port->lock);
  if (nxsem_init(&port->busy_sem, 0, 0) != 0)
    {
      return SDMMC_HW_RES(OS_NO_MEMORY);
    }
  (void)nxsem_set_protocol(&port->busy_sem, SEM_PRIO_NONE);
#ifdef CONFIG_SCHED_LPWORK
  memset(&port->cd_debounce_work, 0, sizeof(port->cd_debounce_work));
#endif
  port->busy_sem_inited     = true;
  port->in_use              = true;
  port->dev                 = dev;
  port->hw_cfg              = cfg;
  port->sdmmcx              = cfg->instance;
  port->hc.ops              = &g_stm32h7_sdmmc_ops;
  port->irq_listener.on_irq = stm32h7_sdmmc_irq_handler;
  port->attached_irqn       = expected_irqn;
  port->transport_mode      = fam_cfg->dma.tx_mode;
  port->cmd_port_index      = cmd_port;
  port->cmd_line            = cmd_line;
  port->has_cd_pin          = has_cd_pin;
  port->cd_port_index       = cd_port;
  port->cd_line             = cd_line;
  port->has_wp_pin          = has_wp_pin;
  port->wp_port_index       = wp_port;
  port->wp_line             = wp_line;
  port->cd_active_low       = cfg->cd_active_low;
  port->cd_irq_attached     = false;
  port->cd_irq_ready        = false;
  port->last_cd_present     = false;

  if (port->transport_mode != OS_TRANSPORT_POLL)
    {
      res = os_device_irq_attach(dev, 0u, &port->irq_listener);
      if (res.code != OS_OK)
        {
          stm32h7_sdmmc_deinit_hw(&port->hc);
          return res;
        }
      port->irq_attached = true;
    }

  memset(&caps, 0, sizeof(caps));
  caps.max_bus_width          = (os_sdmmc_bus_width)cfg->bus_width;
  caps.media_policy           = (os_sdmmc_media_policy)cfg->media_policy;
  caps.max_data_bytes         = STM32H7_SDMMC_MAX_DATA_BYTES;
  caps.removable              = cfg->removable;
  caps.has_card_detect        = has_cd_pin;
  caps.has_card_detect_irq    = false;
  caps.has_write_protect      = has_wp_pin;
  caps.supports_1v8_signaling = false;

#ifdef CONFIG_SCHED_LPWORK
  if (has_cd_pin && cfg->removable)
    {
      bool high = false;

      res = stm32h7_gpio_read_claimed_pin(
          port->cd_port_index, port->cd_line, &high);
      if (res.code != OS_OK)
        {
          stm32h7_sdmmc_deinit_hw(&port->hc);
          return res;
        }

      port->last_cd_present = cfg->cd_active_low ? !high : high;

      /* Attach EXTI before os_sdmmc_slot_init() with cd_irq_ready == false so
       * any failure in either step rolls back cleanly via deinit_hw() without
       * leaving a registered slot or firing into an uninitialized slot.
       */
      port->cd_exti_listener.on_exti = stm32h7_sdmmc_cd_exti_isr;
      res = stm32h7_gpio_exti_attach(port->cd_port_index,
                                     port->cd_line,
                                     STM32H7_EXTI_BOTH,
                                     cfg->irq_priority,
                                     &port->cd_exti_listener);
      if (res.code != OS_OK)
        {
          stm32h7_sdmmc_deinit_hw(&port->hc);
          return res;
        }

      port->cd_irq_attached    = true;
      caps.has_card_detect_irq = true;
    }
#endif /* CONFIG_SCHED_LPWORK */

  res = os_sdmmc_slot_init(&port->slot, dev, &port->hc, &caps);
  if (res.code != OS_OK)
    {
      /* [D-3] & [ARCH-B4-1]: Roll back EXTI, IRQ listener, & semaphore */
      stm32h7_sdmmc_deinit_hw(&port->hc);
      return res;
    }

#ifdef CONFIG_SCHED_LPWORK
  if (port->cd_irq_attached)
    {
      bool cur_high = false;
      irqstate_t flags;

      flags = spin_lock_irqsave(&port->lock);
      port->cd_irq_ready = true;
      spin_unlock_irqrestore(&port->lock, flags);

      /* Catch any CD edge that arrived while os_sdmmc_slot_init() was running */
      if (stm32h7_gpio_read_claimed_pin(
              port->cd_port_index, port->cd_line, &cur_high).code == OS_OK)
        {
          bool cur_present = port->cd_active_low ? !cur_high : cur_high;

          flags = spin_lock_irqsave(&port->lock);
          if (port->in_use && port->cd_irq_attached && port->cd_irq_ready &&
              cur_present != port->last_cd_present)
            {
              (void)work_queue(LPWORK,
                               &port->cd_debounce_work,
                               stm32h7_sdmmc_cd_debounce_worker,
                               port,
                               (clock_t)MSEC2TICK(STM32H7_SDMMC_CD_DEBOUNCE_MS));
            }
          spin_unlock_irqrestore(&port->lock, flags);
        }
    }
#endif /* CONFIG_SCHED_LPWORK */

  port->next = g_sdmmc_port_head;
  g_sdmmc_port_head = port;
  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_sdmmc_driver,
                    struct stm32h7_sdmmc_driver_config,
                    stm32h7_sdmmc_priv_storage,
                    stm32h7_sdmmc_probe);
