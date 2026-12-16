/* STM32H7 QUADSPI Quad-SPI NOR Flash (Single-Bank & Dual-Flash) HAL Backend
 *
 * Thin concrete hardware backend for stm32h7_xspi_nor_common:
 *  - Init.ClockPrescaler = cfg->clock_divider - 1u (HAL writes CR.PRESCALER verbatim).
 *  - ES0392 FSIZE = log2(total_bytes) in [20..27] (total_bytes <= 128 MiB).
 *  - Dual-Flash (CR.DFM=1): 2-byte SR1/SR2, AutoPolling_IT Mask=0x0101, Size=2.
 *  - All QSPI_CommandTypeDef builders are __attribute__((noinline)) (-Og <= 256 B).
 *  - ISR exit __DSB() runs centrally in stm32h7_irq_trampoline() (ARM AN321).
 */
#include <nuttx/config.h>
#include <nuttx/typed/driver.h>
#include <arch/chip/stm32h7_mpu.h>
#include <arch/chip/stm32h7_qspi_flash.h>

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <syslog.h>
#include <stm32h7_cmsis.h>

#include "stm32h7_res_helpers.h"
#include "stm32h7_xspi_nor_common.h"

#define STM32H7_QSPI_MAX_BYTES (UINT32_C(128) << 20) /* ES0392: FSIZE+1 <= 256 MB */

#define QSPI_ALL_IT_MASK \
  (QSPI_IT_TO | QSPI_IT_SM | QSPI_IT_FT | QSPI_IT_TC | QSPI_IT_TE)
#define QSPI_ALL_FLAG_MASK \
  (QSPI_FLAG_TC | QSPI_FLAG_TE | QSPI_FLAG_SM | QSPI_FLAG_TO)

typedef struct stm32h7_qspi_flash_state
{
  stm32h7_xspi_nor   nor;
  QSPI_HandleTypeDef hqspi;
} stm32h7_qspi_flash_state;

_Static_assert(sizeof(stm32h7_qspi_flash_state) <=
               sizeof(stm32h7_qspi_flash_priv_storage),
               "stm32h7_qspi_flash_priv_storage too small");
_Static_assert(_Alignof(stm32h7_qspi_flash_state) <=
               _Alignof(stm32h7_qspi_flash_priv_storage),
               "stm32h7_qspi_flash_priv_storage alignment insufficient");

static inline stm32h7_qspi_flash_state *qspi_from_nor(stm32h7_xspi_nor *nor)
{
  return OS_CONTAINER_OF(nor, stm32h7_qspi_flash_state, nor);
}

static uint32_t qspi_map_cs_high_time(uint8_t cycles)
{
  static const uint32_t k_map[8] =
  {
    QSPI_CS_HIGH_TIME_1_CYCLE, QSPI_CS_HIGH_TIME_2_CYCLE,
    QSPI_CS_HIGH_TIME_3_CYCLE, QSPI_CS_HIGH_TIME_4_CYCLE,
    QSPI_CS_HIGH_TIME_5_CYCLE, QSPI_CS_HIGH_TIME_6_CYCLE,
    QSPI_CS_HIGH_TIME_7_CYCLE, QSPI_CS_HIGH_TIME_8_CYCLE
  };
  return (cycles >= 1u && cycles <= 8u) ? k_map[cycles - 1u] : k_map[7];
}

static uint32_t qspi_address_size(const stm32h7_xspi_nor_cfg *cfg)
{
  return (cfg->address_size_bits == 24u) ?
         QSPI_ADDRESS_24_BITS : QSPI_ADDRESS_32_BITS;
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

static void qspi_build_quad_read_cmd(const stm32h7_xspi_nor_cfg *cfg,
                                     QSPI_CommandTypeDef *cmd,
                                     uint32_t address,
                                     uint32_t nb_data)
{
  qspi_init_base_cmd(cmd, cfg->quad_read_cmd);
  cmd->Address     = address;
  cmd->AddressSize = qspi_address_size(cfg);
  cmd->DataMode    = QSPI_DATA_4_LINES;
  cmd->NbData      = nb_data;

  if (cfg->quad_read_cmd == STM32H7_XSPI_CMD_QUAD_IO_READ_4B ||
      cfg->quad_read_cmd == STM32H7_XSPI_CMD_QUAD_IO_READ_3B)
    {
      /* 0xEC / 0xEB (1-4-4): 4-line address + 1-byte Mode 0x00 (2 cycles) */
      cmd->AddressMode        = QSPI_ADDRESS_4_LINES;
      cmd->AlternateByteMode  = QSPI_ALTERNATE_BYTES_4_LINES;
      cmd->AlternateBytesSize = QSPI_ALTERNATE_BYTES_8_BITS;
      cmd->AlternateBytes     = 0x00u;
      cmd->DummyCycles        = (uint32_t)(cfg->quad_read_dummy - 2u);
    }
  else
    {
      /* 0x6C / 0x6B (1-1-4): 1-line address + dummy cycles */
      cmd->AddressMode       = QSPI_ADDRESS_1_LINE;
      cmd->AlternateByteMode = QSPI_ALTERNATE_BYTES_NONE;
      cmd->DummyCycles       = cfg->quad_read_dummy;
    }
}

static void qspi_hw_on_irq(stm32h7_xspi_nor *nor)
{
  stm32h7_qspi_flash_state *st = qspi_from_nor(nor);

  if (st->hqspi.Instance != NULL)
    {
      HAL_QSPI_IRQHandler(&st->hqspi);
    }
}

STM32H7_XSPI_DEFINE_HAL_CALLBACKS(HAL_QSPI, QSPI_HandleTypeDef,
                                  stm32h7_qspi_flash_state, hqspi)

static __attribute__((noinline)) os_result qspi_hw_reinit_reset(
    stm32h7_xspi_nor *nor)
{
  stm32h7_qspi_flash_state *st = qspi_from_nor(nor);

  nor->hw_dirty = true;
  (void)HAL_QSPI_DeInit(&st->hqspi);
  if (!stm32h7_ll_bus_clock_control(nor->rcc_bus_group, nor->rcc_bus_periph,
                                    true, true))
    {
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_RCC_RESET);
    }
  __DSB();

  if (HAL_QSPI_Init(&st->hqspi) != HAL_OK)
    {
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_REINIT_RESET);
    }

  __HAL_QSPI_DISABLE_IT(&st->hqspi, QSPI_ALL_IT_MASK);
  __HAL_QSPI_CLEAR_FLAG(&st->hqspi, QSPI_ALL_FLAG_MASK);
  nor->hw_dirty = false;
  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result qspi_hw_abort(stm32h7_xspi_nor *nor)
{
  stm32h7_qspi_flash_state *st = qspi_from_nor(nor);
  HAL_StatusTypeDef abort_rc = HAL_OK;
  irqstate_t flags;
  bool need_reset;

  flags = spin_lock_irqsave(&nor->lock);
  __HAL_QSPI_DISABLE_IT(&st->hqspi, QSPI_ALL_IT_MASK);
  __DSB();
  spin_unlock_irqrestore(&nor->lock, flags);

  HAL_QSPI_SetTimeout(&st->hqspi, HAL_QSPI_TIMEOUT_DEFAULT_VALUE);
  if (((uint32_t)HAL_QSPI_GetState(&st->hqspi) &
       (uint32_t)HAL_QSPI_STATE_BUSY) != 0u)
    {
      abort_rc = HAL_QSPI_Abort(&st->hqspi);
    }

  need_reset = (abort_rc != HAL_OK) ||
               (HAL_QSPI_GetState(&st->hqspi) != HAL_QSPI_STATE_READY) ||
               (__HAL_QSPI_GET_FLAG(&st->hqspi, QSPI_FLAG_BUSY) != RESET);
  if (need_reset)
    {
      return qspi_hw_reinit_reset(nor);
    }

  __HAL_QSPI_CLEAR_FLAG(&st->hqspi, QSPI_ALL_FLAG_MASK);
  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result qspi_hw_cmd_simple(
    stm32h7_xspi_nor *nor, uint8_t opcode, uint32_t timeout_ms)
{
  stm32h7_qspi_flash_state *st = qspi_from_nor(nor);
  QSPI_CommandTypeDef cmd;

  qspi_init_base_cmd(&cmd, opcode);
  if (HAL_QSPI_Command(&st->hqspi, &cmd, timeout_ms) != HAL_OK)
    {
      (void)qspi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR,
                              (uint32_t)XSPI_ERR_OPCODE_BASE | (uint32_t)opcode);
    }

  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result qspi_hw_cmd_read_reg(
    stm32h7_xspi_nor *nor, uint8_t opcode,
    uint8_t *buf, uint32_t len, uint32_t timeout_ms)
{
  stm32h7_qspi_flash_state *st = qspi_from_nor(nor);
  QSPI_CommandTypeDef cmd;

  qspi_init_base_cmd(&cmd, opcode);
  cmd.DataMode = QSPI_DATA_1_LINE;
  cmd.NbData   = len;

  if (HAL_QSPI_Command(&st->hqspi, &cmd, timeout_ms) != HAL_OK ||
      HAL_QSPI_Receive(&st->hqspi, buf, timeout_ms) != HAL_OK)
    {
      (void)qspi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR,
                              (uint32_t)XSPI_ERR_OPCODE_BASE | (uint32_t)opcode);
    }

  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result qspi_hw_cmd_write_reg(
    stm32h7_xspi_nor *nor, uint8_t opcode,
    const uint8_t *buf, uint32_t len, uint32_t timeout_ms)
{
  stm32h7_qspi_flash_state *st = qspi_from_nor(nor);
  QSPI_CommandTypeDef cmd;
  uint8_t tmp[4];

  if (len > sizeof(tmp))
    {
      return STM32H7_XSPI_RES(OS_INVALID_ARGUMENT);
    }
  memcpy(tmp, buf, len);

  qspi_init_base_cmd(&cmd, opcode);
  cmd.DataMode = QSPI_DATA_1_LINE;
  cmd.NbData   = len;

  if (HAL_QSPI_Command(&st->hqspi, &cmd, timeout_ms) != HAL_OK ||
      HAL_QSPI_Transmit(&st->hqspi, tmp, timeout_ms) != HAL_OK)
    {
      (void)qspi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR,
                              (uint32_t)XSPI_ERR_OPCODE_BASE | (uint32_t)opcode);
    }

  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result qspi_hw_cmd_erase(
    stm32h7_xspi_nor *nor, uint8_t opcode, uint32_t addr, uint32_t timeout_ms)
{
  stm32h7_qspi_flash_state *st = qspi_from_nor(nor);
  QSPI_CommandTypeDef cmd;

  qspi_init_base_cmd(&cmd, opcode);
  cmd.AddressMode = QSPI_ADDRESS_1_LINE;
  cmd.AddressSize = qspi_address_size(&nor->cfg);
  cmd.Address     = addr;

  if (HAL_QSPI_Command(&st->hqspi, &cmd, timeout_ms) != HAL_OK)
    {
      (void)qspi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_ERASE_CMD);
    }

  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result qspi_hw_read_chunk(
    stm32h7_xspi_nor *nor, uint32_t addr, uint8_t *buf, uint32_t len,
    bool use_irq, uint32_t timeout_ms)
{
  stm32h7_qspi_flash_state *st = qspi_from_nor(nor);
  QSPI_CommandTypeDef cmd;

  qspi_build_quad_read_cmd(&nor->cfg, &cmd, addr, len);
  if (HAL_QSPI_Command(&st->hqspi, &cmd, timeout_ms) != HAL_OK)
    {
      (void)qspi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_READ_CMD);
    }

  if (use_irq)
    {
      stm32h7_xspi_prepare_irq_xfer(nor);
      if (HAL_QSPI_Receive_IT(&st->hqspi, buf) != HAL_OK)
        {
          (void)qspi_hw_abort(nor);
          return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_READ_IT);
        }
      return OS_RESULT_OK;
    }

  if (HAL_QSPI_Receive(&st->hqspi, buf, timeout_ms) != HAL_OK)
    {
      uint32_t err = st->hqspi.ErrorCode;
      (void)qspi_hw_abort(nor);
      return (err & HAL_QSPI_ERROR_TIMEOUT) != 0u ?
             STM32H7_XSPI_RES(OS_TIMEOUT) :
             STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_READ_POLL);
    }

  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result qspi_hw_write_page(
    stm32h7_xspi_nor *nor, uint32_t addr, const uint8_t *buf, uint32_t len,
    bool use_irq, uint32_t timeout_ms)
{
  stm32h7_qspi_flash_state *st = qspi_from_nor(nor);
  QSPI_CommandTypeDef cmd;

  if (len > sizeof(nor->tx_page_buf))
    {
      return STM32H7_XSPI_RES(OS_INVALID_ARGUMENT);
    }
  if (buf != nor->tx_page_buf)
    {
      memcpy(nor->tx_page_buf, buf, len);
    }

  qspi_init_base_cmd(&cmd, nor->cfg.quad_prog_cmd);
  cmd.AddressMode = QSPI_ADDRESS_1_LINE;
  cmd.AddressSize = qspi_address_size(&nor->cfg);
  cmd.Address     = addr;
  cmd.DataMode    = QSPI_DATA_4_LINES;
  cmd.NbData      = len;

  if (HAL_QSPI_Command(&st->hqspi, &cmd, timeout_ms) != HAL_OK)
    {
      (void)qspi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_PROG_CMD);
    }

  if (use_irq)
    {
      stm32h7_xspi_prepare_irq_xfer(nor);
      if (HAL_QSPI_Transmit_IT(&st->hqspi, nor->tx_page_buf) != HAL_OK)
        {
          (void)qspi_hw_abort(nor);
          return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_PROG_IT);
        }
      return OS_RESULT_OK;
    }

  if (HAL_QSPI_Transmit(&st->hqspi, nor->tx_page_buf, timeout_ms) != HAL_OK)
    {
      uint32_t err = st->hqspi.ErrorCode;
      (void)qspi_hw_abort(nor);
      return (err & HAL_QSPI_ERROR_TIMEOUT) != 0u ?
             STM32H7_XSPI_RES(OS_TIMEOUT) :
             STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_PROG_POLL);
    }

  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result qspi_hw_autopolling_wip_it(
    stm32h7_xspi_nor *nor, uint32_t timeout_ms)
{
  stm32h7_qspi_flash_state *st = qspi_from_nor(nor);
  QSPI_CommandTypeDef cmd;
  QSPI_AutoPollingTypeDef ap;
  bool is_dual = nor->cfg.is_dual_flash;

  HAL_QSPI_SetTimeout(&st->hqspi, timeout_ms);
  qspi_init_base_cmd(&cmd, STM32H7_XSPI_CMD_READ_SR1);
  cmd.DataMode = QSPI_DATA_1_LINE;

  memset(&ap, 0, sizeof(ap));
  ap.Match           = 0x0000u;
  ap.Mask            = is_dual ? 0x0101u : 0x0001u;
  ap.Interval        = STM32H7_XSPI_AUTOPOLL_INTERVAL;
  ap.StatusBytesSize = is_dual ? 2u : 1u;
  ap.MatchMode       = QSPI_MATCH_MODE_AND;
  ap.AutomaticStop   = QSPI_AUTOMATIC_STOP_ENABLE;

  stm32h7_xspi_prepare_irq_xfer(nor);
  if (HAL_QSPI_AutoPolling_IT(&st->hqspi, &cmd, &ap) != HAL_OK)
    {
      (void)qspi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_AUTOPOLL_IT);
    }

  (void)HAL_QSPI_SetTimeout(&st->hqspi, HAL_QSPI_TIMEOUT_DEFAULT_VALUE);
  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result qspi_hw_enter_mem_mapped(
    stm32h7_xspi_nor *nor)
{
  stm32h7_qspi_flash_state *st = qspi_from_nor(nor);
  QSPI_CommandTypeDef cmd;
  QSPI_MemoryMappedTypeDef mm_cfg;

  HAL_QSPI_SetTimeout(&st->hqspi, STM32H7_XSPI_PROBE_TIMEOUT_MS);
  qspi_build_quad_read_cmd(&nor->cfg, &cmd, 0u, 0u);

  memset(&mm_cfg, 0, sizeof(mm_cfg));
  mm_cfg.TimeOutActivation = QSPI_TIMEOUT_COUNTER_DISABLE;
  mm_cfg.TimeOutPeriod     = 0u;

  if (HAL_QSPI_MemoryMapped(&st->hqspi, &cmd, &mm_cfg) != HAL_OK)
    {
      (void)qspi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_MM_ENTER);
    }

  HAL_QSPI_SetTimeout(&st->hqspi, HAL_QSPI_TIMEOUT_DEFAULT_VALUE);
  return OS_RESULT_OK;
}

static const stm32h7_xspi_hw_ops g_qspi_hw_ops =
{
  .hw_reinit_reset    = qspi_hw_reinit_reset,
  .cmd_simple         = qspi_hw_cmd_simple,
  .cmd_read_reg       = qspi_hw_cmd_read_reg,
  .cmd_write_reg      = qspi_hw_cmd_write_reg,
  .cmd_erase          = qspi_hw_cmd_erase,
  .read_chunk         = qspi_hw_read_chunk,
  .write_page         = qspi_hw_write_page,
  .autopolling_wip_it = qspi_hw_autopolling_wip_it,
  .enter_mem_mapped   = qspi_hw_enter_mem_mapped,
  .abort_hw           = qspi_hw_abort,
  .on_irq             = qspi_hw_on_irq
};

static bool validate_qspi_instance_binding(
    const struct stm32h7_qspi_flash_driver_config *cfg)
{
#if defined(QUADSPI)
  if ((const QUADSPI_TypeDef *)cfg->reg_base == QUADSPI)
    {
      return cfg->mpu_region == MPU_REGION_NUMBER12 &&
             (IRQn_Type)cfg->irqn == QUADSPI_IRQn;
    }
#else
  (void)cfg;
#endif
  return false;
}

static os_result stm32h7_qspi_flash_probe(
    const os_device_desc *dev,
    const struct stm32h7_qspi_flash_driver_config *cfg)
{
  stm32h7_qspi_flash_state *st;
  stm32h7_xspi_nor_cfg nor_cfg;
  uint64_t ker_hz = 0u;
  uint32_t jedec_b1 = 0u;
  os_result res;

  if (dev == NULL || cfg == NULL)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_DEV_NULL);
    }

  if (dev->drv_priv == 0u)
    {
      return STM32H7_XSPI_RES(OS_UNAVAILABLE);
    }

  if (!validate_qspi_instance_binding(cfg) || cfg->xip_base == 0u)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_INSTANCE);
    }

  if (cfg->flash_mode > STM32H7_QSPI_MODE_DUAL_FLASH)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_MODE_OR_PORT);
    }

  if (cfg->clock_divider < 1u || cfg->clock_divider > 256u)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_CLOCK_DIV);
    }

  STM32H7_XSPI_UNPACK_COMMON_CFG(
      cfg, &nor_cfg, cfg->address_size_bits,
      cfg->flash_mode == STM32H7_QSPI_MODE_DUAL_FLASH);
  OS_TRY(stm32h7_xspi_validate_common_config(dev, &nor_cfg,
                                             STM32H7_QSPI_MAX_BYTES));

  if ((uint32_t)cfg->fsize_reg != stm32h7_log2_pow2_u32(cfg->total_bytes) ||
      cfg->fsize_reg < 20u || cfg->fsize_reg > 27u)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_SIZE_REG);
    }

  st = (stm32h7_qspi_flash_state *)dev->drv_priv;
  memset(st, 0, sizeof(*st));

  res = stm32h7_xspi_nor_init_base(&st->nor, dev, &g_qspi_hw_ops,
                                   &nor_cfg, &ker_hz);
  if (res.code != OS_OK)
    {
      goto err_clear;
    }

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
  st->hqspi.Init.DualFlash          = nor_cfg.is_dual_flash ?
      QSPI_DUALFLASH_ENABLE : QSPI_DUALFLASH_DISABLE;

  if (HAL_QSPI_Init(&st->hqspi) != HAL_OK)
    {
      syslog(LOG_ERR, "stm32h7_qspi_flash: HAL_QSPI_Init failed\n");
      res = STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_HAL_INIT);
      goto err_base;
    }

  __HAL_QSPI_DISABLE_IT(&st->hqspi, QSPI_ALL_IT_MASK);
  __HAL_QSPI_CLEAR_FLAG(&st->hqspi, QSPI_ALL_FLAG_MASK);

  res = stm32h7_xspi_nor_probe_finish(&st->nor, &jedec_b1);
  if (res.code != OS_OK)
    {
      goto err_deinit;
    }

  __HAL_QSPI_DISABLE_IT(&st->hqspi, QSPI_ALL_IT_MASK);
  __HAL_QSPI_CLEAR_FLAG(&st->hqspi, QSPI_ALL_FLAG_MASK);

  {
    uint64_t bus_hz = ker_hz / (uint64_t)cfg->clock_divider;
    const char *mode_str = nor_cfg.is_dual_flash ? "dual" :
        ((cfg->flash_mode == STM32H7_QSPI_MODE_BANK2) ? "bank2" : "bank1");
    syslog(LOG_INFO,
           "stm32h7_qspi_flash: ready wiring=%s mpu=%u jedec=0x%06lx size=%luMB "
           "erase=%luB page=%luB xip=0x%08lx clk=%lu.%luMHz io=%s\n",
           mode_str, (unsigned int)cfg->mpu_region, (unsigned long)jedec_b1,
           (unsigned long)(cfg->total_bytes >> 20),
           (unsigned long)cfg->erase_size, (unsigned long)cfg->page_size,
           (unsigned long)cfg->xip_base,
           (unsigned long)(bus_hz / UINT64_C(1000000)),
           (unsigned long)((bus_hz % UINT64_C(1000000)) / UINT64_C(100000)),
           cfg->transport_mode == OS_TRANSPORT_IRQ ? "irq" : "poll");
  }

  return OS_RESULT_OK;

err_deinit:
  (void)HAL_QSPI_DeInit(&st->hqspi);
err_base:
  stm32h7_xspi_nor_deinit_base(&st->nor);
err_clear:
  memset(st, 0, sizeof(*st));
  return res;
}

static uintptr_t stm32h7_qspi_flash_exclusive_mmio(
    const struct stm32h7_qspi_flash_driver_config *cfg)
{
  return cfg->reg_base;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_qspi_flash_driver,
                       struct stm32h7_qspi_flash_driver_config,
                       stm32h7_qspi_flash_priv_storage,
                       stm32h7_qspi_flash_probe,
                       OS_DRIVER_FLAG_NO_OVERLAY,
                       1u,
                       stm32h7_qspi_flash_exclusive_mmio);
