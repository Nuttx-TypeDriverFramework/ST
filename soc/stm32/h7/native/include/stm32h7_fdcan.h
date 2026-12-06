#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_FDCAN_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_FDCAN_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/can.h>
#include <nuttx/typed/driver.h>
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifdef USE_HAL_DRIVER

struct stm32h7_fdcan_driver_config
{
  FDCAN_GlobalTypeDef *instance;
  os_can_frame        *rx_ring_buf;
  uint32_t            *std_filter_shadow;   /* DTB storage: std_filters * 4 B (NULL if 0) */
  uint32_t            *ext_filter_shadow;   /* DTB storage: ext_filters * 8 B (NULL if 0) */
  uint32_t             instance_number;     /* 1..3 */
  uint32_t             rx_ring_frames;      /* SW RX ring capacity in frames */
  uint32_t             frame_format;        /* FDCAN_FRAME_CLASSIC / FD_NO_BRS / FD_BRS */
  uint32_t             tx_fifo_queue_mode;  /* FDCAN_TX_FIFO_OPERATION / TX_QUEUE_OPERATION */
  uint32_t             elmt_size_code;      /* FDCAN_DATA_BYTES_8 .. FDCAN_DATA_BYTES_64 */
  uint16_t             msg_ram_offset;      /* Shared Message RAM offset (words, 0..2558) */
  uint16_t             msg_ram_words;       /* Shared Message RAM length (words, <= 2559) */
  uint16_t             nominal_prescaler;   /* 1..512 */
  uint16_t             nominal_tseg1;       /* 2..256 */
  uint16_t             nominal_tseg2;       /* 2..128 */
  uint16_t             nominal_sjw;         /* 1..128 */
  uint8_t              data_prescaler;      /* 1..32 (<= 2 for >= 2 Mbps) */
  uint8_t              data_tseg1;          /* 1..32 */
  uint8_t              data_tseg2;          /* 1..16 */
  uint8_t              data_sjw;            /* 1..16 */
  uint8_t              tdc_offset;          /* 0..127 */
  uint8_t              tdc_filter;          /* 0..127 */
  uint8_t              std_filters;         /* 0..128 */
  uint8_t              ext_filters;         /* 0..64 */
  uint8_t              hw_rx_fifo0_depth;   /* 1..64 */
  uint8_t              hw_tx_fifo_depth;    /* 1..32 */
  uint8_t              max_payload_bytes;   /* 8/12/16/20/24/32/48/64 */
  uint8_t              transport_mode;      /* OS_TRANSPORT_POLL / OS_TRANSPORT_IRQ */
  bool                 tdc_enable;
  bool                 iso_mode;
  bool                 auto_retransmit;
};

typedef struct stm32h7_fdcan_priv_storage
{
  _Alignas(8) uint8_t opaque[392];
} stm32h7_fdcan_priv_storage;

OS_DRIVER_DECLARE(stm32h7_fdcan_driver, struct stm32h7_fdcan_driver_config);

#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_FDCAN_H */
