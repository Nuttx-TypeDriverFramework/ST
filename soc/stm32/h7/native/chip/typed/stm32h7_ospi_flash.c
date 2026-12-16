/* STM32H7 OCTOSPI1/2 Quad-SPI NOR Flash HAL Backend
 *
 * Thin concrete hardware backend for stm32h7_xspi_nor_common:
 *  - Explicit HAL_OSPI_DELAY_BLOCK_BYPASSED for 100 MHz SDR stability.
 *  - Native 4-Byte command set (address_size_bits pinned to 32u: 0x6C / 0xEC).
 *  - ChipSelectHighTime driven from cfg->cs_high_time_cycles (1..8, >= 50 ns).
 *  - Warm-boot & abort recovery pulse-reset via cached RCC resource (no hardcoded
 *    bus group / peripheral mask).
 *  - Hardware HAL_OSPI_AutoPolling_IT() in OS_TRANSPORT_IRQ mode.
 *  - All OSPI_RegularCmdTypeDef builders are __attribute__((noinline)) (-Og <= 256 B).
 *  - ISR exit __DSB() runs centrally in stm32h7_irq_trampoline() (ARM AN321).
 */
#include <nuttx/config.h>
#include <nuttx/typed/driver.h>
#include <arch/chip/stm32h7_mpu.h>
#include <arch/chip/stm32h7_ospi_flash.h>

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <syslog.h>
#include <stm32h7_cmsis.h>

#include "stm32h7_res_helpers.h"
#include "stm32h7_xspi_nor_common.h"

#define STM32H7_OSPI_MAX_BYTES (UINT32_C(256) << 20) /* 256 MB */

#define OSPI_ALL_IT_MASK \
  (HAL_OSPI_IT_TO | HAL_OSPI_IT_SM | HAL_OSPI_IT_FT | \
   HAL_OSPI_IT_TC | HAL_OSPI_IT_TE)
#define OSPI_ALL_FLAG_MASK \
  (HAL_OSPI_FLAG_TC | HAL_OSPI_FLAG_TE | HAL_OSPI_FLAG_SM | HAL_OSPI_FLAG_TO)

typedef struct stm32h7_ospi_flash_state
{
  stm32h7_xspi_nor   nor;
  OSPI_HandleTypeDef hospi;
} stm32h7_ospi_flash_state;

_Static_assert(sizeof(stm32h7_ospi_flash_state) <=
               sizeof(stm32h7_ospi_flash_priv_storage),
               "stm32h7_ospi_flash_priv_storage too small");
_Static_assert(_Alignof(stm32h7_ospi_flash_state) <=
               _Alignof(stm32h7_ospi_flash_priv_storage),
               "stm32h7_ospi_flash_priv_storage alignment insufficient");

static inline stm32h7_ospi_flash_state *ospi_from_nor(stm32h7_xspi_nor *nor)
{
  return OS_CONTAINER_OF(nor, stm32h7_ospi_flash_state, nor);
}

static void ospi_init_base_cmd(OSPI_RegularCmdTypeDef *cmd, uint8_t opcode)
{
  memset(cmd, 0, sizeof(*cmd));
  cmd->OperationType         = HAL_OSPI_OPTYPE_COMMON_CFG;
  cmd->FlashId               = HAL_OSPI_FLASH_ID_1;
  cmd->Instruction           = opcode;
  cmd->InstructionMode       = HAL_OSPI_INSTRUCTION_1_LINE;
  cmd->InstructionSize       = HAL_OSPI_INSTRUCTION_8_BITS;
  cmd->InstructionDtrMode    = HAL_OSPI_INSTRUCTION_DTR_DISABLE;
  cmd->AddressMode           = HAL_OSPI_ADDRESS_NONE;
  cmd->AddressSize           = HAL_OSPI_ADDRESS_32_BITS;
  cmd->AddressDtrMode        = HAL_OSPI_ADDRESS_DTR_DISABLE;
  cmd->AlternateBytesMode    = HAL_OSPI_ALTERNATE_BYTES_NONE;
  cmd->AlternateBytesSize    = HAL_OSPI_ALTERNATE_BYTES_8_BITS;
  cmd->AlternateBytesDtrMode = HAL_OSPI_ALTERNATE_BYTES_DTR_DISABLE;
  cmd->DataMode              = HAL_OSPI_DATA_NONE;
  cmd->DataDtrMode           = HAL_OSPI_DATA_DTR_DISABLE;
  cmd->DummyCycles           = 0u;
  cmd->DQSMode               = HAL_OSPI_DQS_DISABLE;
  cmd->SIOOMode              = HAL_OSPI_SIOO_INST_EVERY_CMD;
}

static void ospi_build_quad_read_cmd(const stm32h7_xspi_nor_cfg *cfg,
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

  if (cfg->quad_read_cmd == STM32H7_XSPI_CMD_QUAD_IO_READ_4B)
    {
      /* 0xEC (1-4-4 4B): 4-line address + 1-byte Mode 0x00 (2 cycles) */
      cmd->AddressMode        = HAL_OSPI_ADDRESS_4_LINES;
      cmd->AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_4_LINES;
      cmd->AlternateBytesSize = HAL_OSPI_ALTERNATE_BYTES_8_BITS;
      cmd->AlternateBytes     = 0x00u;
      cmd->DummyCycles        = (uint32_t)(cfg->quad_read_dummy - 2u);
    }
  else
    {
      /* 0x6C (1-1-4 4B): 1-line address + dummy cycles */
      cmd->AddressMode        = HAL_OSPI_ADDRESS_1_LINE;
      cmd->AlternateBytesMode = HAL_OSPI_ALTERNATE_BYTES_NONE;
      cmd->DummyCycles        = cfg->quad_read_dummy;
    }
}

static void ospi_hw_on_irq(stm32h7_xspi_nor *nor)
{
  stm32h7_ospi_flash_state *st = ospi_from_nor(nor);

  if (st->hospi.Instance != NULL)
    {
      HAL_OSPI_IRQHandler(&st->hospi);
    }
}

STM32H7_XSPI_DEFINE_HAL_CALLBACKS(HAL_OSPI, OSPI_HandleTypeDef,
                                  stm32h7_ospi_flash_state, hospi)

static __attribute__((noinline)) os_result ospi_hw_reinit_reset(
    stm32h7_xspi_nor *nor)
{
  stm32h7_ospi_flash_state *st = ospi_from_nor(nor);

  nor->hw_dirty = true;
  (void)HAL_OSPI_DeInit(&st->hospi);
  if (!stm32h7_ll_bus_clock_control(nor->rcc_bus_group, nor->rcc_bus_periph,
                                    true, true))
    {
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_RCC_RESET);
    }
  __DSB();

  if (HAL_OSPI_Init(&st->hospi) != HAL_OK)
    {
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_REINIT_RESET);
    }

  __HAL_OSPI_DISABLE_IT(&st->hospi, OSPI_ALL_IT_MASK);
  __HAL_OSPI_CLEAR_FLAG(&st->hospi, OSPI_ALL_FLAG_MASK);
  nor->hw_dirty = false;
  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result ospi_hw_abort(stm32h7_xspi_nor *nor)
{
  stm32h7_ospi_flash_state *st = ospi_from_nor(nor);
  HAL_StatusTypeDef abort_rc = HAL_OK;
  irqstate_t flags;
  bool need_abort;
  bool need_reset;

  flags = spin_lock_irqsave(&nor->lock);
  __HAL_OSPI_DISABLE_IT(&st->hospi, OSPI_ALL_IT_MASK);
  __DSB();
  need_abort = (HAL_OSPI_GetState(&st->hospi) != HAL_OSPI_STATE_READY) ||
               (__HAL_OSPI_GET_FLAG(&st->hospi, HAL_OSPI_FLAG_BUSY) != RESET);
  spin_unlock_irqrestore(&nor->lock, flags);

  (void)HAL_OSPI_SetTimeout(&st->hospi, HAL_OSPI_TIMEOUT_DEFAULT_VALUE);
  if (need_abort)
    {
      abort_rc = HAL_OSPI_Abort(&st->hospi);
    }

  need_reset = (abort_rc != HAL_OK) ||
               (HAL_OSPI_GetState(&st->hospi) != HAL_OSPI_STATE_READY) ||
               (__HAL_OSPI_GET_FLAG(&st->hospi, HAL_OSPI_FLAG_BUSY) != RESET);
  if (need_reset)
    {
      return ospi_hw_reinit_reset(nor);
    }

  __HAL_OSPI_CLEAR_FLAG(&st->hospi, OSPI_ALL_FLAG_MASK);
  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result ospi_hw_cmd_simple(
    stm32h7_xspi_nor *nor, uint8_t opcode, uint32_t timeout_ms)
{
  stm32h7_ospi_flash_state *st = ospi_from_nor(nor);
  OSPI_RegularCmdTypeDef cmd;

  ospi_init_base_cmd(&cmd, opcode);
  if (HAL_OSPI_Command(&st->hospi, &cmd, timeout_ms) != HAL_OK)
    {
      (void)ospi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR,
                              (uint32_t)XSPI_ERR_OPCODE_BASE | (uint32_t)opcode);
    }

  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result ospi_hw_cmd_read_reg(
    stm32h7_xspi_nor *nor, uint8_t opcode,
    uint8_t *buf, uint32_t len, uint32_t timeout_ms)
{
  stm32h7_ospi_flash_state *st = ospi_from_nor(nor);
  OSPI_RegularCmdTypeDef cmd;

  ospi_init_base_cmd(&cmd, opcode);
  cmd.DataMode = HAL_OSPI_DATA_1_LINE;
  cmd.NbData   = len;

  if (HAL_OSPI_Command(&st->hospi, &cmd, timeout_ms) != HAL_OK ||
      HAL_OSPI_Receive(&st->hospi, buf, timeout_ms) != HAL_OK)
    {
      (void)ospi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR,
                              (uint32_t)XSPI_ERR_OPCODE_BASE | (uint32_t)opcode);
    }

  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result ospi_hw_cmd_write_reg(
    stm32h7_xspi_nor *nor, uint8_t opcode,
    const uint8_t *buf, uint32_t len, uint32_t timeout_ms)
{
  stm32h7_ospi_flash_state *st = ospi_from_nor(nor);
  OSPI_RegularCmdTypeDef cmd;
  uint8_t tmp[4];

  if (len > sizeof(tmp))
    {
      return STM32H7_XSPI_RES(OS_INVALID_ARGUMENT);
    }
  memcpy(tmp, buf, len);

  ospi_init_base_cmd(&cmd, opcode);
  cmd.DataMode = HAL_OSPI_DATA_1_LINE;
  cmd.NbData   = len;

  if (HAL_OSPI_Command(&st->hospi, &cmd, timeout_ms) != HAL_OK ||
      HAL_OSPI_Transmit(&st->hospi, tmp, timeout_ms) != HAL_OK)
    {
      (void)ospi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR,
                              (uint32_t)XSPI_ERR_OPCODE_BASE | (uint32_t)opcode);
    }

  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result ospi_hw_cmd_erase(
    stm32h7_xspi_nor *nor, uint8_t opcode, uint32_t addr, uint32_t timeout_ms)
{
  stm32h7_ospi_flash_state *st = ospi_from_nor(nor);
  OSPI_RegularCmdTypeDef cmd;

  ospi_init_base_cmd(&cmd, opcode);
  cmd.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
  cmd.AddressSize = HAL_OSPI_ADDRESS_32_BITS;
  cmd.Address     = addr;

  if (HAL_OSPI_Command(&st->hospi, &cmd, timeout_ms) != HAL_OK)
    {
      (void)ospi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_ERASE_CMD);
    }

  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result ospi_hw_read_chunk(
    stm32h7_xspi_nor *nor, uint32_t addr, uint8_t *buf, uint32_t len,
    bool use_irq, uint32_t timeout_ms)
{
  stm32h7_ospi_flash_state *st = ospi_from_nor(nor);
  OSPI_RegularCmdTypeDef cmd;

  ospi_build_quad_read_cmd(&nor->cfg, &cmd, HAL_OSPI_OPTYPE_COMMON_CFG,
                           addr, len);
  if (HAL_OSPI_Command(&st->hospi, &cmd, timeout_ms) != HAL_OK)
    {
      (void)ospi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_READ_CMD);
    }

  if (use_irq)
    {
      stm32h7_xspi_prepare_irq_xfer(nor);
      if (HAL_OSPI_Receive_IT(&st->hospi, buf) != HAL_OK)
        {
          (void)ospi_hw_abort(nor);
          return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_READ_IT);
        }
      return OS_RESULT_OK;
    }

  if (HAL_OSPI_Receive(&st->hospi, buf, timeout_ms) != HAL_OK)
    {
      uint32_t err = st->hospi.ErrorCode;
      (void)ospi_hw_abort(nor);
      return (err & HAL_OSPI_ERROR_TIMEOUT) != 0u ?
             STM32H7_XSPI_RES(OS_TIMEOUT) :
             STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_READ_POLL);
    }

  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result ospi_hw_write_page(
    stm32h7_xspi_nor *nor, uint32_t addr, const uint8_t *buf, uint32_t len,
    bool use_irq, uint32_t timeout_ms)
{
  stm32h7_ospi_flash_state *st = ospi_from_nor(nor);
  OSPI_RegularCmdTypeDef cmd;

  if (len > sizeof(nor->tx_page_buf))
    {
      return STM32H7_XSPI_RES(OS_INVALID_ARGUMENT);
    }
  if (buf != nor->tx_page_buf)
    {
      memcpy(nor->tx_page_buf, buf, len);
    }

  ospi_init_base_cmd(&cmd, nor->cfg.quad_prog_cmd);
  cmd.AddressMode = HAL_OSPI_ADDRESS_1_LINE;
  cmd.AddressSize = HAL_OSPI_ADDRESS_32_BITS;
  cmd.Address     = addr;
  cmd.DataMode    = HAL_OSPI_DATA_4_LINES;
  cmd.NbData      = len;

  if (HAL_OSPI_Command(&st->hospi, &cmd, timeout_ms) != HAL_OK)
    {
      (void)ospi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_PROG_CMD);
    }

  if (use_irq)
    {
      stm32h7_xspi_prepare_irq_xfer(nor);
      if (HAL_OSPI_Transmit_IT(&st->hospi, nor->tx_page_buf) != HAL_OK)
        {
          (void)ospi_hw_abort(nor);
          return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_PROG_IT);
        }
      return OS_RESULT_OK;
    }

  if (HAL_OSPI_Transmit(&st->hospi, nor->tx_page_buf, timeout_ms) != HAL_OK)
    {
      uint32_t err = st->hospi.ErrorCode;
      (void)ospi_hw_abort(nor);
      return (err & HAL_OSPI_ERROR_TIMEOUT) != 0u ?
             STM32H7_XSPI_RES(OS_TIMEOUT) :
             STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_PROG_POLL);
    }

  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result ospi_hw_autopolling_wip_it(
    stm32h7_xspi_nor *nor, uint32_t timeout_ms)
{
  stm32h7_ospi_flash_state *st = ospi_from_nor(nor);
  OSPI_RegularCmdTypeDef cmd;
  OSPI_AutoPollingTypeDef ap;

  (void)HAL_OSPI_SetTimeout(&st->hospi, timeout_ms);
  ospi_init_base_cmd(&cmd, STM32H7_XSPI_CMD_READ_SR1);
  cmd.DataMode = HAL_OSPI_DATA_1_LINE;
  cmd.NbData   = 1u;

  if (HAL_OSPI_Command(&st->hospi, &cmd, timeout_ms) != HAL_OK)
    {
      (void)ospi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_AUTOPOLL_IT);
    }

  memset(&ap, 0, sizeof(ap));
  ap.Match         = 0x00u;
  ap.Mask          = STM32H7_XSPI_SR1_WIP;
  ap.MatchMode     = HAL_OSPI_MATCH_MODE_AND;
  ap.AutomaticStop = HAL_OSPI_AUTOMATIC_STOP_ENABLE;
  ap.Interval      = STM32H7_XSPI_AUTOPOLL_INTERVAL;

  stm32h7_xspi_prepare_irq_xfer(nor);
  if (HAL_OSPI_AutoPolling_IT(&st->hospi, &ap) != HAL_OK)
    {
      (void)ospi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_AUTOPOLL_IT);
    }

  (void)HAL_OSPI_SetTimeout(&st->hospi, HAL_OSPI_TIMEOUT_DEFAULT_VALUE);
  return OS_RESULT_OK;
}

static __attribute__((noinline)) os_result ospi_hw_enter_mem_mapped(
    stm32h7_xspi_nor *nor)
{
  stm32h7_ospi_flash_state *st = ospi_from_nor(nor);
  OSPI_RegularCmdTypeDef cmd;
  OSPI_MemoryMappedTypeDef mm_cfg;

  /* ST HAL requires both READ_CFG and WRITE_CFG prior to HAL_OSPI_MemoryMapped.
   * The XIP MPU region is strictly RO so CPU writes fault before OCTOSPI.
   */
  ospi_build_quad_read_cmd(&nor->cfg, &cmd, HAL_OSPI_OPTYPE_READ_CFG, 0u, 1u);
  if (HAL_OSPI_Command(&st->hospi, &cmd, STM32H7_XSPI_PROBE_TIMEOUT_MS) != HAL_OK)
    {
      (void)ospi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_MM_READ_CFG);
    }

  ospi_init_base_cmd(&cmd, nor->cfg.quad_prog_cmd);
  cmd.OperationType = HAL_OSPI_OPTYPE_WRITE_CFG;
  cmd.AddressMode   = HAL_OSPI_ADDRESS_1_LINE;
  cmd.AddressSize   = HAL_OSPI_ADDRESS_32_BITS;
  cmd.DataMode      = HAL_OSPI_DATA_4_LINES;
  cmd.NbData        = 1u;
  if (HAL_OSPI_Command(&st->hospi, &cmd, STM32H7_XSPI_PROBE_TIMEOUT_MS) != HAL_OK)
    {
      (void)ospi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_MM_WRITE_CFG);
    }

  memset(&mm_cfg, 0, sizeof(mm_cfg));
  mm_cfg.TimeOutActivation = HAL_OSPI_TIMEOUT_COUNTER_DISABLE;
  mm_cfg.TimeOutPeriod     = 0u;
  (void)HAL_OSPI_SetTimeout(&st->hospi, STM32H7_XSPI_PROBE_TIMEOUT_MS);
  if (HAL_OSPI_MemoryMapped(&st->hospi, &mm_cfg) != HAL_OK)
    {
      (void)ospi_hw_abort(nor);
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_MM_ENTER);
    }

  (void)HAL_OSPI_SetTimeout(&st->hospi, HAL_OSPI_TIMEOUT_DEFAULT_VALUE);
  return OS_RESULT_OK;
}

static const stm32h7_xspi_hw_ops g_ospi_hw_ops =
{
  .hw_reinit_reset    = ospi_hw_reinit_reset,
  .cmd_simple         = ospi_hw_cmd_simple,
  .cmd_read_reg       = ospi_hw_cmd_read_reg,
  .cmd_write_reg      = ospi_hw_cmd_write_reg,
  .cmd_erase          = ospi_hw_cmd_erase,
  .read_chunk         = ospi_hw_read_chunk,
  .write_page         = ospi_hw_write_page,
  .autopolling_wip_it = ospi_hw_autopolling_wip_it,
  .enter_mem_mapped   = ospi_hw_enter_mem_mapped,
  .abort_hw           = ospi_hw_abort,
  .on_irq             = ospi_hw_on_irq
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

static __attribute__((noinline)) os_result ospi_config_iomgr_and_hal(
    stm32h7_ospi_flash_state *st,
    const struct stm32h7_ospi_flash_driver_config *cfg)
{
  OSPIM_CfgTypeDef ospim_cfg;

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
                       STM32H7_XSPI_PROBE_TIMEOUT_MS) != HAL_OK)
    {
      syslog(LOG_ERR, "stm32h7_ospi_flash: HAL_OSPIM_Config failed (port=%u)\n",
             (unsigned int)cfg->io_port);
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_IOMGR_INIT);
    }

  st->hospi.Init.FifoThreshold         = 4u;
  st->hospi.Init.DualQuad              = HAL_OSPI_DUALQUAD_DISABLE;
  st->hospi.Init.MemoryType            = HAL_OSPI_MEMTYPE_MICRON;
  st->hospi.Init.DeviceSize            = cfg->device_size_pow2;
  st->hospi.Init.ChipSelectHighTime    = cfg->cs_high_time_cycles;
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
      return STM32H7_XSPI_ERR(OS_IO_ERROR, XSPI_ERR_HAL_INIT);
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_ospi_flash_probe(
    const os_device_desc *dev,
    const struct stm32h7_ospi_flash_driver_config *cfg)
{
  stm32h7_ospi_flash_state *st;
  stm32h7_xspi_nor_cfg nor_cfg;
  uint64_t ker_hz = 0u;
  uint32_t jedec_id = 0u;
  os_result res;

  if (dev == NULL || cfg == NULL)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_DEV_NULL);
    }

  if (dev->drv_priv == 0u)
    {
      return STM32H7_XSPI_RES(OS_UNAVAILABLE);
    }

  if (!validate_ospi_instance_binding(cfg) || cfg->xip_base == 0u)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_INSTANCE);
    }

  if (cfg->io_port != 1u && cfg->io_port != 2u)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_MODE_OR_PORT);
    }

  if (cfg->clock_prescaler < 1u || cfg->clock_prescaler > 256u)
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_CLOCK_DIV);
    }

  /* Pin OSPI to 32-bit addressing matching OspiFlash.cs (0x6C / 0xEC only) */
  STM32H7_XSPI_UNPACK_COMMON_CFG(cfg, &nor_cfg, 32u, false);
  OS_TRY(stm32h7_xspi_validate_common_config(dev, &nor_cfg,
                                             STM32H7_OSPI_MAX_BYTES));

  if ((uint32_t)cfg->device_size_pow2 != stm32h7_log2_pow2_u32(cfg->total_bytes))
    {
      return STM32H7_XSPI_ERR(OS_INVALID_ARGUMENT, XSPI_ERR_SIZE_REG);
    }

  st = (stm32h7_ospi_flash_state *)dev->drv_priv;
  memset(st, 0, sizeof(*st));

  res = stm32h7_xspi_nor_init_base(&st->nor, dev, &g_ospi_hw_ops,
                                   &nor_cfg, &ker_hz);
  if (res.code != OS_OK)
    {
      goto err_clear;
    }

  res = ospi_config_iomgr_and_hal(st, cfg);
  if (res.code != OS_OK)
    {
      goto err_base;
    }

  __HAL_OSPI_DISABLE_IT(&st->hospi, OSPI_ALL_IT_MASK);
  __HAL_OSPI_CLEAR_FLAG(&st->hospi, OSPI_ALL_FLAG_MASK);

  res = stm32h7_xspi_nor_probe_finish(&st->nor, &jedec_id);
  if (res.code != OS_OK)
    {
      goto err_deinit;
    }

  __HAL_OSPI_DISABLE_IT(&st->hospi, OSPI_ALL_IT_MASK);
  __HAL_OSPI_CLEAR_FLAG(&st->hospi, OSPI_ALL_FLAG_MASK);

  {
    uint64_t bus_hz = ker_hz / (uint64_t)cfg->clock_prescaler;
    syslog(LOG_INFO,
           "stm32h7_ospi_flash: ready port=%u mpu=%u jedec=0x%06lx size=%luMB "
           "xip=0x%08lx clk=%lu.%luMHz csht=%u mode=%s\n",
           (unsigned int)cfg->io_port, (unsigned int)cfg->mpu_region,
           (unsigned long)jedec_id, (unsigned long)(cfg->total_bytes >> 20),
           (unsigned long)cfg->xip_base,
           (unsigned long)(bus_hz / UINT64_C(1000000)),
           (unsigned long)((bus_hz % UINT64_C(1000000)) / UINT64_C(100000)),
           (unsigned int)cfg->cs_high_time_cycles,
           cfg->transport_mode == OS_TRANSPORT_IRQ ? "irq" : "poll");
  }

  return OS_RESULT_OK;

err_deinit:
  (void)HAL_OSPI_DeInit(&st->hospi);
err_base:
  stm32h7_xspi_nor_deinit_base(&st->nor);
err_clear:
  memset(st, 0, sizeof(*st));
  return res;
}

static uintptr_t stm32h7_ospi_flash_exclusive_mmio(
    const struct stm32h7_ospi_flash_driver_config *cfg)
{
  return cfg->reg_base;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_ospi_flash_driver,
                       struct stm32h7_ospi_flash_driver_config,
                       stm32h7_ospi_flash_priv_storage,
                       stm32h7_ospi_flash_probe,
                       OS_DRIVER_FLAG_NO_OVERLAY,
                       1u,
                       stm32h7_ospi_flash_exclusive_mmio);
