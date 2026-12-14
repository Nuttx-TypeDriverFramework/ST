/* Shared STM32H7 QUADSPI + OCTOSPI Quad-SPI NOR MTD Core (Zero bare void *) */
#ifndef __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_XSPI_NOR_COMMON_H
#define __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_XSPI_NOR_COMMON_H

#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/mtd.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define STM32H7_XSPI_MAX_PAGE_BYTES       512u
#define STM32H7_XSPI_MIN_BYTES            (UINT32_C(1) << 20)  /* 1 MB */
#define STM32H7_XSPI_MAX_24BIT_CHIP_BYTES (UINT32_C(16) << 20) /* 16 MB per die */
#define STM32H7_XSPI_PROBE_TIMEOUT_MS     UINT32_C(200)
#define STM32H7_XSPI_AUTOPOLL_INTERVAL    UINT32_C(0x0100)

/* Standard JEDEC Quad-SPI NOR opcodes (Winbond / GigaDevice SR2 QE = bit 1) */
#define STM32H7_XSPI_CMD_ENABLE_RESET     0x66u
#define STM32H7_XSPI_CMD_RESET_DEVICE     0x99u
#define STM32H7_XSPI_CMD_READ_JEDEC_ID    0x9Fu
#define STM32H7_XSPI_CMD_WRITE_ENABLE     0x06u
#define STM32H7_XSPI_CMD_WRITE_ENABLE_VSR 0x50u
#define STM32H7_XSPI_CMD_READ_SR1         0x05u
#define STM32H7_XSPI_CMD_READ_SR2         0x35u
#define STM32H7_XSPI_CMD_WRITE_SR2        0x31u
#define STM32H7_XSPI_CMD_QUAD_OUT_READ_3B 0x6Bu
#define STM32H7_XSPI_CMD_QUAD_IO_READ_3B  0xEBu
#define STM32H7_XSPI_CMD_QUAD_OUT_READ_4B 0x6Cu
#define STM32H7_XSPI_CMD_QUAD_IO_READ_4B  0xECu

#define STM32H7_XSPI_SR1_WIP              0x01u
#define STM32H7_XSPI_SR2_QE               0x02u

#define STM32H7_XSPI_RES(c)    ((os_result){ (c), OS_DOMAIN_STORAGE, 0u, 0u })
#define STM32H7_XSPI_ERR(c, d) ((os_result){ (c), OS_DOMAIN_STORAGE, 0u, (uint32_t)(d) })

typedef enum stm32h7_xspi_err_detail
{
  XSPI_ERR_DEV_NULL       = 0u,
  XSPI_ERR_CFG_NULL       = 1u,
  XSPI_ERR_INSTANCE       = 2u,
  XSPI_ERR_TOTAL_BYTES    = 3u,
  XSPI_ERR_SIZE_REG       = 4u,
  XSPI_ERR_ERASE_SIZE     = 5u,
  XSPI_ERR_PAGE_SIZE      = 6u,
  XSPI_ERR_BLOCK_ERASE    = 7u,
  XSPI_ERR_CLOCK_DIV      = 8u,
  XSPI_ERR_READ_OPCODE    = 9u,
  XSPI_ERR_CMD_PARAMS     = 10u,
  XSPI_ERR_TRANSPORT      = 11u,
  XSPI_ERR_JEDEC_CFG      = 12u,
  XSPI_ERR_CLOCK_QUERY    = 13u,
  XSPI_ERR_SEM_INIT       = 14u,
  XSPI_ERR_IOMGR_INIT     = 15u,
  XSPI_ERR_HAL_INIT       = 16u,
  XSPI_ERR_REGISTER       = 17u,
  XSPI_ERR_MODE_OR_PORT   = 18u,
  XSPI_ERR_MPU_VALIDATE   = 19u,
  XSPI_ERR_IRQ_RESOURCE   = 21u,
  XSPI_ERR_CS_HIGH_TIME   = 22u,
  XSPI_ERR_RCC_RESOURCE   = 23u,
  XSPI_ERR_RCC_RESET      = 24u,
  XSPI_ERR_IO_COMP        = 25u,
  XSPI_ERR_OUT_OF_RANGE   = 26u,
  XSPI_ERR_READ_CMD       = 30u,
  XSPI_ERR_READ_IT        = 31u,
  XSPI_ERR_READ_POLL      = 32u,
  XSPI_ERR_PROG_CMD       = 33u,
  XSPI_ERR_PROG_IT        = 34u,
  XSPI_ERR_PROG_POLL      = 35u,
  XSPI_ERR_ERASE_CMD      = 36u,
  XSPI_ERR_AUTOPOLL_IT    = 37u,
  XSPI_ERR_MM_READ_CFG    = 40u,
  XSPI_ERR_MM_WRITE_CFG   = 41u,
  XSPI_ERR_MM_ENTER       = 42u,
  XSPI_ERR_MM_EXIT        = 45u,
  XSPI_ERR_REINIT_RESET   = 46u,
  XSPI_ERR_QE_VERIFY      = 53u,
  XSPI_ERR_OPCODE_BASE    = 0x100u
} stm32h7_xspi_err_detail;

typedef enum stm32h7_xspi_xfer_state
{
  XSPI_XFER_IDLE  = 0u,
  XSPI_XFER_BUSY  = 1u,
  XSPI_XFER_DONE  = 2u,
  XSPI_XFER_ERROR = 3u
} stm32h7_xspi_xfer_state;

typedef struct stm32h7_xspi_nor stm32h7_xspi_nor;

typedef struct stm32h7_xspi_nor_cfg
{
  uintptr_t xip_base;
  uint32_t  total_bytes;
  uint32_t  erase_size;
  uint32_t  block_erase_size;
  uint32_t  page_size;           /* Must satisfy <= sizeof(tx_page_buf) (512) */
  uint32_t  expected_jedec_id;
  IRQn_Type irqn;                /* Ordered before u8s for tight ARM32 packing */
  uint8_t   mpu_region;
  uint8_t   cs_high_time_cycles; /* 1..8 (both QSPI and OSPI) */
  uint8_t   address_size_bits;   /* 24 or 32 (OSPI pinned to 32u) */
  uint8_t   quad_read_cmd;       /* 32b: 0x6C/0xEC; 24b: 0x6B/0xEB */
  uint8_t   quad_read_dummy;
  uint8_t   quad_prog_cmd;
  uint8_t   sector_erase_cmd;
  uint8_t   block_erase_cmd;
  uint8_t   transport_mode;      /* OS_TRANSPORT_POLL / OS_TRANSPORT_IRQ */
  bool      is_dual_flash;       /* QSPI Dual-Flash only; false for OSPI */
  bool      allow_xip_execute;
  bool      volatile_qe_write;
} stm32h7_xspi_nor_cfg;

typedef struct stm32h7_xspi_hw_ops /* 11 typed ops (zero void *) */
{
  /* All command builders in concrete drivers MUST be __attribute__((noinline)) */
  os_result (*hw_reinit_reset)(stm32h7_xspi_nor *nor);
  os_result (*cmd_simple)(stm32h7_xspi_nor *nor, uint8_t opcode, uint32_t timeout_ms);
  os_result (*cmd_read_reg)(stm32h7_xspi_nor *nor, uint8_t opcode,
                            uint8_t *buf, uint32_t len, uint32_t timeout_ms);
  os_result (*cmd_write_reg)(stm32h7_xspi_nor *nor, uint8_t opcode,
                             const uint8_t *buf, uint32_t len, uint32_t timeout_ms);
  os_result (*cmd_erase)(stm32h7_xspi_nor *nor, uint8_t opcode,
                         uint32_t addr, uint32_t timeout_ms);
  os_result (*read_chunk)(stm32h7_xspi_nor *nor, uint32_t addr,
                          uint8_t *buf, uint32_t len,
                          bool use_irq, uint32_t timeout_ms);
  os_result (*write_page)(stm32h7_xspi_nor *nor, uint32_t addr,
                          const uint8_t *buf, uint32_t len,
                          bool use_irq, uint32_t timeout_ms);
  os_result (*autopolling_wip_it)(stm32h7_xspi_nor *nor, uint32_t timeout_ms);
  os_result (*enter_mem_mapped)(stm32h7_xspi_nor *nor);
  os_result (*abort_hw)(stm32h7_xspi_nor *nor);
  void      (*on_irq)(stm32h7_xspi_nor *nor);
} stm32h7_xspi_hw_ops;

struct stm32h7_xspi_nor
{
  os_mtd_backend                   backend;
  os_irq_listener                  irq_listener;
  const stm32h7_xspi_hw_ops       *hw_ops;
  const os_device_desc            *dev;
  stm32h7_xspi_nor_cfg             cfg;
  os_mtd_info                      info;
  spinlock_t                       lock;
  sem_t                            xfer_sem;
  uint8_t                          tx_page_buf[STM32H7_XSPI_MAX_PAGE_BYTES];
  uint8_t                          rcc_bus_group;
  uint32_t                         rcc_bus_periph;
  volatile stm32h7_xspi_xfer_state xfer_state;
  volatile bool                    abort_requested;
  bool                             xip_active;
  bool                             session_open;    /* Guards IRQ attach + close() */
  bool                             hw_dirty;        /* Latched if reset/unmap failed */
};

/* Unpacks common fields shared by QSPI & OSPI driver configs into nor_cfg. */
#define STM32H7_XSPI_UNPACK_COMMON_CFG(cfg_ptr, out_ptr, addr_bits, dual_flag) \
  do \
    { \
      memset((out_ptr), 0, sizeof(*(out_ptr))); \
      (out_ptr)->xip_base            = (cfg_ptr)->xip_base; \
      (out_ptr)->total_bytes         = (cfg_ptr)->total_bytes; \
      (out_ptr)->erase_size          = (cfg_ptr)->erase_size; \
      (out_ptr)->block_erase_size    = (cfg_ptr)->block_erase_size; \
      (out_ptr)->page_size           = (cfg_ptr)->page_size; \
      (out_ptr)->expected_jedec_id   = (cfg_ptr)->expected_jedec_id; \
      (out_ptr)->irqn                = (cfg_ptr)->irqn; \
      (out_ptr)->mpu_region          = (cfg_ptr)->mpu_region; \
      (out_ptr)->cs_high_time_cycles = (cfg_ptr)->cs_high_time_cycles; \
      (out_ptr)->address_size_bits   = (addr_bits); \
      (out_ptr)->quad_read_cmd       = (cfg_ptr)->quad_read_cmd; \
      (out_ptr)->quad_read_dummy     = (cfg_ptr)->quad_read_dummy; \
      (out_ptr)->quad_prog_cmd       = (cfg_ptr)->quad_prog_cmd; \
      (out_ptr)->sector_erase_cmd    = (cfg_ptr)->sector_erase_cmd; \
      (out_ptr)->block_erase_cmd     = (cfg_ptr)->block_erase_cmd; \
      (out_ptr)->transport_mode      = (cfg_ptr)->transport_mode; \
      (out_ptr)->is_dual_flash       = (dual_flag); \
      (out_ptr)->allow_xip_execute   = (cfg_ptr)->allow_xip_execute; \
      (out_ptr)->volatile_qe_write   = (cfg_ptr)->volatile_qe_write; \
    } \
  while (0)

/* Generates the 7 ST HAL QSPI/OSPI completion & error callbacks for a state. */
#define STM32H7_XSPI_DEFINE_HAL_CALLBACKS(hal_prefix, handle_type, \
                                          state_type, handle_member) \
  void hal_prefix##_RxCpltCallback(handle_type *h) \
  { \
    stm32h7_xspi_signal_complete( \
        &OS_CONTAINER_OF(h, state_type, handle_member)->nor, false); \
  } \
  void hal_prefix##_TxCpltCallback(handle_type *h) \
  { \
    stm32h7_xspi_signal_complete( \
        &OS_CONTAINER_OF(h, state_type, handle_member)->nor, false); \
  } \
  void hal_prefix##_CmdCpltCallback(handle_type *h) \
  { \
    stm32h7_xspi_signal_complete( \
        &OS_CONTAINER_OF(h, state_type, handle_member)->nor, false); \
  } \
  void hal_prefix##_StatusMatchCallback(handle_type *h) \
  { \
    stm32h7_xspi_signal_complete( \
        &OS_CONTAINER_OF(h, state_type, handle_member)->nor, false); \
  } \
  void hal_prefix##_TimeOutCallback(handle_type *h) \
  { \
    stm32h7_xspi_signal_complete( \
        &OS_CONTAINER_OF(h, state_type, handle_member)->nor, true); \
  } \
  void hal_prefix##_ErrorCallback(handle_type *h) \
  { \
    stm32h7_xspi_signal_complete( \
        &OS_CONTAINER_OF(h, state_type, handle_member)->nor, true); \
  } \
  void hal_prefix##_AbortCpltCallback(handle_type *h) \
  { \
    stm32h7_xspi_signal_complete( \
        &OS_CONTAINER_OF(h, state_type, handle_member)->nor, true); \
  }

/* Helpers exported to concrete QSPI/OSPI HAL backends */
void stm32h7_xspi_prepare_irq_xfer(stm32h7_xspi_nor *nor);
void stm32h7_xspi_signal_complete(stm32h7_xspi_nor *nor, bool is_error);

os_result stm32h7_xspi_validate_common_config(const os_device_desc *dev,
                                              const stm32h7_xspi_nor_cfg *cfg,
                                              uint32_t max_bytes);

/* Initializes common fields (backend ops, irq listener, cached RCC config)
 * and probe-lifetime xfer_sem (SEM_PRIO_NONE). Does NOT attach NVIC IRQ
 * (session-scoped in open()/close()).
 */
os_result stm32h7_xspi_nor_init_base(stm32h7_xspi_nor *nor,
                                     const os_device_desc *dev,
                                     const stm32h7_xspi_hw_ops *hw_ops,
                                     const stm32h7_xspi_nor_cfg *cfg,
                                     uint64_t *out_ker_hz);

/* Destroys probe-lifetime xfer_sem on concrete driver probe rollback. */
void stm32h7_xspi_nor_deinit_base(stm32h7_xspi_nor *nor);

/* Executes soft reset (0x66->0x99->50 us), bounded post-reset WIP==0 poll
 * (allow_irq=false), JEDEC RDID verification, Quad Enable (volatile 0x50+0x31
 * with separate verify_sr2 buffer and NV 0x06+0x31 fallback), and registers
 * the backend into OS_FAMILY_MTD.
 */
os_result stm32h7_xspi_nor_probe_finish(stm32h7_xspi_nor *nor,
                                        uint32_t *out_jedec_b1);

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_XSPI_NOR_COMMON_H */
