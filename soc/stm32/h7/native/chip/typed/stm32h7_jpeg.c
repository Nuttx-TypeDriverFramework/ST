/* STM32H7 Hardware JPEG Codec (JPGDEC + MDMA) Typed Driver
 * (OS_FAMILY_JPEG = 19u, OS_DOMAIN_JPEG = 21u, OS_JPEG_BACKEND_MCU_YCBCR)
 *
 * Silicon & Architecture Contract (designs/jpeg.md §5):
 *  - 100% ST official HAL_JPEG_* / __HAL_JPEG_* / HAL_MDMA_* / __HAL_MDMA_*
 *    APIs with USE_HAL_JPEG_REGISTER_CALLBACKS == 1U (zero raw register writes,
 *    multi-instance safe).
 *  - Shares chip-wide MDMA_IRQn (122) via stm32h7_mdma with strict equal-priority
 *    enforcement against JPEG_IRQn (121) so the two ISRs never preempt each other.
 *  - All cacheable AXI SRAM (zero Non-Cacheable MPU carve-outs):
 *      * Pre-submit D-Cache maintenance (CLEAN_INVALIDATE / INVALIDATE) on
 *        returned ping-pong output slots executes in thread context before
 *        returning slot k to the free pool (zero 12 KB D-Cache work in MDMA_IRQn).
 *      * Per-slot skip_post_inv[2] + cpu_dirty[2] + out.active_slot state
 *        machine plus jpeg_pre_inv_idle_out_slot() closes all 4
 *        JPEG_DMA_PollResidualData WBWA paths (incl. mid-ISR HPDF -> EOCF and
 *        encode EOCF) and paused JPEG_DMA_EndProcess double-delivery.
 *  - Atomic EOF publication (JPEG-P0-1): in_stream_eof is published ONLY under
 *    up_irq_save() after os_dma_sync_range(CLEAN) succeeds, so on_get_data()
 *    can never observe EOF before the final non-empty chunk enters READY/HW.
 *  - 9-step idempotent abort_hw() masks JPEG_IRQn + JPEG/MDMA ITs + __DSB()
 *    before HAL_JPEG_Abort() to prevent level-triggered IRQ storm livelock,
 *    clears stale ErrorCode, and re-inits any non-READY MDMA channel.
 *  - Zero-copy decode reuses bs_buf0 for 1..31 B tail (zero separate tail_buf).
 *  - Cross-chunk 3-byte pad_overflow[] window trims exact 0xFF 0xD9 EOI padding.
 *  - Re-registers all 6 HAL callbacks after every HAL_JPEG_Init().
 */
#include <nuttx/config.h>
#include <stm32h7_cmsis.h>

#if !defined(JPEG)
#  error "stm32h7_jpeg.c requires hardware JPEG peripheral (e.g. STM32H743)"
#endif

#include <nuttx/irq.h>
#include <nuttx/semaphore.h>
#include <nuttx/typed/backend/jpeg.h>
#include <nuttx/typed/backend/sync.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/jpeg.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/surface.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_jpeg.h>
#include <arch/chip/stm32h7_mdma.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "stm32h7_res_helpers.h"

#if !defined(USE_HAL_JPEG_REGISTER_CALLBACKS) || \
    (USE_HAL_JPEG_REGISTER_CALLBACKS != 1U)
#  error "stm32h7_jpeg.c requires USE_HAL_JPEG_REGISTER_CALLBACKS == 1U"
#endif

#define STM32H7_JPEG_MAX_WIDTH        UINT16_C(65535)
#define STM32H7_JPEG_MAX_HEIGHT       UINT16_C(65535)
#define STM32H7_JPEG_FIFO_TLEN        UINT32_C(32)
#define STM32H7_JPEG_MDMA_MAX_XFER    UINT32_C(65504) /* 2047 * 32 B <= 65536 */
#define STM32H7_JPEG_EOF_WATCHDOG_NS  UINT64_C(50000000) /* 50 ms */

#define STM32H7_JPEG_ALL_ITS \
  (JPEG_IT_IFT | JPEG_IT_IFNF | JPEG_IT_OFT | JPEG_IT_OFNE | \
   JPEG_IT_EOC | JPEG_IT_HPD)

#define STM32H7_MDMA_ALL_ITS \
  (MDMA_IT_TE | MDMA_IT_CTC | MDMA_IT_BT | MDMA_IT_BRT | MDMA_IT_BFTC)

#define STM32H7_MDMA_ALL_FLAGS \
  (MDMA_FLAG_TE | MDMA_FLAG_CTC | MDMA_FLAG_BT | MDMA_FLAG_BRT | MDMA_FLAG_BFTC)

#define STM32H7_JPEG_COLOR_FORMATS \
  (OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_RGB565) | \
   OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_RGB888) | \
   OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_XRGB8888) | \
   OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_ARGB8888) | \
   OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_ARGB1555) | \
   OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_ARGB4444) | \
   OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_BGR888) | \
   OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_XBGR8888) | \
   OS_PIXEL_FMT_BIT(OS_PIXEL_FMT_ABGR8888))

#define STM32H7_JPEG_CAPS \
  ((uint32_t)OS_JPEG_CAP_DECODE | \
   (uint32_t)OS_JPEG_CAP_ENCODE | \
   (uint32_t)OS_JPEG_CAP_CHROMA_420 | \
   (uint32_t)OS_JPEG_CAP_CHROMA_422 | \
   (uint32_t)OS_JPEG_CAP_CHROMA_444 | \
   (uint32_t)OS_JPEG_CAP_CHROMA_GRAY | \
   (uint32_t)OS_JPEG_CAP_MJPEG_AUTO_DHT | \
   (uint32_t)OS_JPEG_CAP_RESTART_MARKERS | \
   (uint32_t)OS_JPEG_CAP_SUBRECT_CLIP)

/* Ping-pong slot ownership states */
typedef enum jpeg_slot_state
{
  JPEG_SLOT_FREE  = 0u,
  JPEG_SLOT_HW    = 1u,
  JPEG_SLOT_READY = 2u
} jpeg_slot_state;

/* Virtual staged decode stream segments (with optional Annex K DHT) */
typedef enum jpeg_dec_seg
{
  JPEG_DEC_SEG_PRE_SOS  = 0u,
  JPEG_DEC_SEG_DHT      = 1u,
  JPEG_DEC_SEG_POST_SOS = 2u,
  JPEG_DEC_SEG_EOF      = 3u
} jpeg_dec_seg;

typedef struct jpeg_slot_ring
{
  uint8_t         *buf[2];
  uint32_t         slot_cap;
  uint32_t         ready_len[2];
  jpeg_slot_state  state[2];
  int8_t           active_slot;
  bool             paused;
} jpeg_slot_ring;

typedef struct jpeg_out_queue
{
  uint8_t fifo[2];
  uint8_t head;
  uint8_t count;
  bool    skip_post_inv[2];
  bool    cpu_dirty[2];
} jpeg_out_queue;

typedef struct jpeg_dec_cursor
{
  const uint8_t *src;
  size_t         src_len;
  size_t         sos_offset;
  uintptr_t      src_bus_addr;
  size_t         pos;
  jpeg_dec_seg   seg;
  bool           zero_copy;
  bool           inject_dht;
} jpeg_dec_cursor;

/* Standard ISO/IEC 10918-1 Annex K.3.3 DHT segment (420 bytes) for MJPEG */
static const uint8_t k_annex_k_dht[420] =
{
  /* Marker 0xFFC4, Length 0x01A2 (418 bytes) */
  0xFFu, 0xC4u, 0x01u, 0xA2u,

  /* Table 0: DC Luminance (Tc=0, Th=0) */
  0x00u,
  0x00u, 0x01u, 0x05u, 0x01u, 0x01u, 0x01u, 0x01u, 0x01u,
  0x01u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u,
  0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u,
  0x08u, 0x09u, 0x0Au, 0x0Bu,

  /* Table 1: AC Luminance (Tc=1, Th=0) */
  0x10u,
  0x00u, 0x02u, 0x01u, 0x03u, 0x03u, 0x02u, 0x04u, 0x03u,
  0x05u, 0x05u, 0x04u, 0x04u, 0x00u, 0x00u, 0x01u, 0x7Du,
  0x01u, 0x02u, 0x03u, 0x00u, 0x04u, 0x11u, 0x05u, 0x12u,
  0x21u, 0x31u, 0x41u, 0x06u, 0x13u, 0x51u, 0x61u, 0x07u,
  0x22u, 0x71u, 0x14u, 0x32u, 0x81u, 0x91u, 0xA1u, 0x08u,
  0x23u, 0x42u, 0xB1u, 0xC1u, 0x15u, 0x52u, 0xD1u, 0xF0u,
  0x24u, 0x33u, 0x62u, 0x72u, 0x82u, 0x09u, 0x0Au, 0x16u,
  0x17u, 0x18u, 0x19u, 0x1Au, 0x25u, 0x26u, 0x27u, 0x28u,
  0x29u, 0x2Au, 0x34u, 0x35u, 0x36u, 0x37u, 0x38u, 0x39u,
  0x3Au, 0x43u, 0x44u, 0x45u, 0x46u, 0x47u, 0x48u, 0x49u,
  0x4Au, 0x53u, 0x54u, 0x55u, 0x56u, 0x57u, 0x58u, 0x59u,
  0x5Au, 0x63u, 0x64u, 0x65u, 0x66u, 0x67u, 0x68u, 0x69u,
  0x6Au, 0x73u, 0x74u, 0x75u, 0x76u, 0x77u, 0x78u, 0x79u,
  0x7Au, 0x83u, 0x84u, 0x85u, 0x86u, 0x87u, 0x88u, 0x89u,
  0x8Au, 0x92u, 0x93u, 0x94u, 0x95u, 0x96u, 0x97u, 0x98u,
  0x99u, 0x9Au, 0xA2u, 0xA3u, 0xA4u, 0xA5u, 0xA6u, 0xA7u,
  0xA8u, 0xA9u, 0xAAu, 0xB2u, 0xB3u, 0xB4u, 0xB5u, 0xB6u,
  0xB7u, 0xB8u, 0xB9u, 0xBAu, 0xC2u, 0xC3u, 0xC4u, 0xC5u,
  0xC6u, 0xC7u, 0xC8u, 0xC9u, 0xCAu, 0xD2u, 0xD3u, 0xD4u,
  0xD5u, 0xD6u, 0xD7u, 0xD8u, 0xD9u, 0xDAu, 0xE1u, 0xE2u,
  0xE3u, 0xE4u, 0xE5u, 0xE6u, 0xE7u, 0xE8u, 0xE9u, 0xEAu,
  0xF1u, 0xF2u, 0xF3u, 0xF4u, 0xF5u, 0xF6u, 0xF7u, 0xF8u,
  0xF9u, 0xFAu,

  /* Table 2: DC Chrominance (Tc=0, Th=1) */
  0x01u,
  0x00u, 0x03u, 0x01u, 0x01u, 0x01u, 0x01u, 0x01u, 0x01u,
  0x01u, 0x01u, 0x01u, 0x00u, 0x00u, 0x00u, 0x00u, 0x00u,
  0x00u, 0x01u, 0x02u, 0x03u, 0x04u, 0x05u, 0x06u, 0x07u,
  0x08u, 0x09u, 0x0Au, 0x0Bu,

  /* Table 3: AC Chrominance (Tc=1, Th=1) */
  0x11u,
  0x00u, 0x02u, 0x01u, 0x02u, 0x04u, 0x04u, 0x03u, 0x04u,
  0x07u, 0x05u, 0x04u, 0x04u, 0x00u, 0x01u, 0x02u, 0x77u,
  0x00u, 0x01u, 0x02u, 0x03u, 0x11u, 0x04u, 0x05u, 0x21u,
  0x31u, 0x06u, 0x12u, 0x41u, 0x51u, 0x07u, 0x61u, 0x71u,
  0x13u, 0x22u, 0x32u, 0x81u, 0x08u, 0x14u, 0x42u, 0x91u,
  0xA1u, 0xB1u, 0xC1u, 0x09u, 0x23u, 0x33u, 0x52u, 0xF0u,
  0x15u, 0x62u, 0x72u, 0xD1u, 0x0Au, 0x16u, 0x24u, 0x34u,
  0xE1u, 0x25u, 0xF1u, 0x17u, 0x18u, 0x19u, 0x1Au, 0x26u,
  0x27u, 0x28u, 0x29u, 0x2Au, 0x35u, 0x36u, 0x37u, 0x38u,
  0x39u, 0x3Au, 0x43u, 0x44u, 0x45u, 0x46u, 0x47u, 0x48u,
  0x49u, 0x4Au, 0x53u, 0x54u, 0x55u, 0x56u, 0x57u, 0x58u,
  0x59u, 0x5Au, 0x63u, 0x64u, 0x65u, 0x66u, 0x67u, 0x68u,
  0x69u, 0x6Au, 0x73u, 0x74u, 0x75u, 0x76u, 0x77u, 0x78u,
  0x79u, 0x7Au, 0x82u, 0x83u, 0x84u, 0x85u, 0x86u, 0x87u,
  0x88u, 0x89u, 0x8Au, 0x92u, 0x93u, 0x94u, 0x95u, 0x96u,
  0x97u, 0x98u, 0x99u, 0x9Au, 0xA2u, 0xA3u, 0xA4u, 0xA5u,
  0xA6u, 0xA7u, 0xA8u, 0xA9u, 0xAAu, 0xB2u, 0xB3u, 0xB4u,
  0xB5u, 0xB6u, 0xB7u, 0xB8u, 0xB9u, 0xBAu, 0xC2u, 0xC3u,
  0xC4u, 0xC5u, 0xC6u, 0xC7u, 0xC8u, 0xC9u, 0xCAu, 0xD2u,
  0xD3u, 0xD4u, 0xD5u, 0xD6u, 0xD7u, 0xD8u, 0xD9u, 0xDAu,
  0xE2u, 0xE3u, 0xE4u, 0xE5u, 0xE6u, 0xE7u, 0xE8u, 0xE9u,
  0xEAu, 0xF2u, 0xF3u, 0xF4u, 0xF5u, 0xF6u, 0xF7u, 0xF8u,
  0xF9u, 0xFAu
};

_Static_assert(sizeof(k_annex_k_dht) == 420u,
               "ISO Annex K DHT segment must be 420 bytes");

typedef struct stm32h7_jpeg_state
{
  os_jpeg_backend                          backend;
  os_irq_listener                          irq_listener;
  const os_device_desc                    *dev;
  const struct stm32h7_jpeg_driver_config *cfg;
  JPEG_HandleTypeDef                       hjpeg;
  MDMA_HandleTypeDef                       hmdma_in;
  MDMA_HandleTypeDef                       hmdma_out;
  sem_t                                    event_sem;

  jpeg_slot_ring                           in;
  jpeg_slot_ring                           out;
  jpeg_out_queue                           outq;
  jpeg_dec_cursor                          dec;

  /* Expected header geometry for InfoReadyCallback verification */
  os_result                                hw_err;
  uint32_t                                 exp_color_space;
  uint32_t                                 exp_chroma;
  uint16_t                                 exp_width;
  uint16_t                                 exp_height;

  /* Job & session lifecycle flags */
  bool                                     in_stream_eof;
  bool                                     in_eof_fed;
  bool                                     in_jpeg_isr;
  bool                                     in_resume_out;
  bool                                     ending_dma;
  bool                                     hw_done;
  bool                                     clock_enabled;
  bool                                     mdma_in_claimed;
  bool                                     mdma_out_claimed;
  bool                                     faulted;
} stm32h7_jpeg_state;

_Static_assert(sizeof(stm32h7_jpeg_state) <= sizeof(stm32h7_jpeg_priv_storage),
               "stm32h7_jpeg_priv_storage too small for stm32h7_jpeg_state");
_Static_assert(_Alignof(stm32h7_jpeg_state) <= _Alignof(stm32h7_jpeg_priv_storage),
               "stm32h7_jpeg_priv_storage alignment insufficient");

typedef struct jpeg_job_ctx jpeg_job_ctx;

typedef struct jpeg_job_ops
{
  os_result (*consume_out)(jpeg_job_ctx *ctx, const uint8_t *buf, uint32_t len);
  bool      (*has_more_in)(const jpeg_job_ctx *ctx);
  os_result (*fill_in)(jpeg_job_ctx *ctx, uint8_t slot,
                       uint32_t *out_len, bool *out_eof);
} jpeg_job_ops;

struct jpeg_job_ctx
{
  const jpeg_job_ops *ops;
};

typedef struct jpeg_dec_job_ctx
{
  jpeg_job_ctx          base;
  stm32h7_jpeg_state   *st;
  os_jpeg_mcu_consumer *consumer;
} jpeg_dec_job_ctx;

typedef struct jpeg_enc_job_ctx
{
  jpeg_job_ctx                  base;
  stm32h7_jpeg_state           *st;
  const os_jpeg_encode_mcu_req *req;
  os_jpeg_mcu_producer         *producer;
  size_t                        total_written;
  uint8_t                       pad_overflow[3];
  uint8_t                       pad_overflow_len;
  bool                          eof;
} jpeg_enc_job_ctx;

static inline os_result jpeg_drv_res(uint16_t code)
{
  return (os_result){ code, OS_DOMAIN_JPEG, 0u, 0u };
}

static inline os_result jpeg_drv_err(uint16_t code, os_jpeg_error_detail detail)
{
  return (os_result){ code, OS_DOMAIN_JPEG, 0u, (uint32_t)detail };
}

static bool jpeg_map_chroma(os_jpeg_chroma chroma,
                            uint32_t *out_color_space,
                            uint32_t *out_subsampling)
{
  switch (chroma)
    {
      case OS_JPEG_CHROMA_420:
        *out_color_space = JPEG_YCBCR_COLORSPACE;
        *out_subsampling = JPEG_420_SUBSAMPLING;
        return true;

      case OS_JPEG_CHROMA_422:
        *out_color_space = JPEG_YCBCR_COLORSPACE;
        *out_subsampling = JPEG_422_SUBSAMPLING;
        return true;

      case OS_JPEG_CHROMA_444:
        *out_color_space = JPEG_YCBCR_COLORSPACE;
        *out_subsampling = JPEG_444_SUBSAMPLING;
        return true;

      case OS_JPEG_CHROMA_GRAY:
        *out_color_space = JPEG_GRAYSCALE_COLORSPACE;
        *out_subsampling = JPEG_444_SUBSAMPLING;
        return true;

      default:
        return false;
    }
}

static void jpeg_init_mdma_handle(MDMA_HandleTypeDef *hmdma,
                                  uint8_t channel,
                                  bool is_input)
{
  memset(hmdma, 0, sizeof(*hmdma));
  hmdma->Instance                      = stm32h7_mdma_channel_instance(channel);
  hmdma->Init.TransferTriggerMode      = MDMA_BUFFER_TRANSFER;
  hmdma->Init.Endianness               = MDMA_LITTLE_ENDIANNESS_PRESERVE;
  hmdma->Init.DataAlignment            = MDMA_DATAALIGN_PACKENABLE;
  hmdma->Init.BufferTransferLength     = STM32H7_JPEG_FIFO_TLEN;
  hmdma->Init.SourceBlockAddressOffset = 0;
  hmdma->Init.DestBlockAddressOffset   = 0;

  if (is_input)
    {
      hmdma->Init.Request        = MDMA_REQUEST_JPEG_INFIFO_TH;
      hmdma->Init.Priority       = MDMA_PRIORITY_HIGH;
      hmdma->Init.SourceInc      = MDMA_SRC_INC_BYTE;
      hmdma->Init.DestinationInc = MDMA_DEST_INC_DISABLE;
      hmdma->Init.SourceDataSize = MDMA_SRC_DATASIZE_BYTE;
      hmdma->Init.DestDataSize   = MDMA_DEST_DATASIZE_WORD;
      hmdma->Init.SourceBurst    = MDMA_SOURCE_BURST_16BEATS;
      hmdma->Init.DestBurst      = MDMA_DEST_BURST_8BEATS;
    }
  else
    {
      hmdma->Init.Request        = MDMA_REQUEST_JPEG_OUTFIFO_TH;
      hmdma->Init.Priority       = MDMA_PRIORITY_VERY_HIGH;
      hmdma->Init.SourceInc      = MDMA_SRC_INC_DISABLE;
      hmdma->Init.DestinationInc = MDMA_DEST_INC_BYTE;
      hmdma->Init.SourceDataSize = MDMA_SRC_DATASIZE_WORD;
      hmdma->Init.DestDataSize   = MDMA_DEST_DATASIZE_BYTE;
      hmdma->Init.SourceBurst    = MDMA_SOURCE_BURST_8BEATS;
      hmdma->Init.DestBurst      = MDMA_DEST_BURST_16BEATS;
    }
}

static HAL_StatusTypeDef jpeg_reset_mdma_if_not_ready(MDMA_HandleTypeDef *hmdma,
                                                      bool disable_it)
{
  HAL_StatusTypeDef rc = HAL_OK;

  if (HAL_MDMA_GetState(hmdma) != HAL_MDMA_STATE_READY)
    {
      if (disable_it)
        {
          __HAL_MDMA_DISABLE_IT(hmdma, STM32H7_MDMA_ALL_ITS);
          __DSB();
        }
      rc = HAL_MDMA_Init(hmdma);
      if (rc == HAL_OK)
        {
          __HAL_MDMA_CLEAR_FLAG(hmdma, STM32H7_MDMA_ALL_FLAGS);
        }
    }

  return rc;
}

static void jpeg_clear_slot_tracking(stm32h7_jpeg_state *st)
{
  st->in.ready_len[0]  = 0u;
  st->in.ready_len[1]  = 0u;
  st->in.state[0]      = JPEG_SLOT_FREE;
  st->in.state[1]      = JPEG_SLOT_FREE;
  st->in.active_slot   = -1;
  st->in.paused        = false;

  st->out.ready_len[0] = 0u;
  st->out.ready_len[1] = 0u;
  st->out.state[0]     = JPEG_SLOT_FREE;
  st->out.state[1]     = JPEG_SLOT_FREE;
  st->out.active_slot  = -1;
  st->out.paused       = false;

  st->outq.head        = 0u;
  st->outq.count       = 0u;

  st->in_stream_eof    = false;
  st->in_eof_fed       = false;
  st->in_jpeg_isr      = false;
  st->in_resume_out    = false;
  st->ending_dma       = false;
  st->hw_done          = false;
  st->hw_err           = OS_RESULT_OK;
}

static void jpeg_release_session_resources(stm32h7_jpeg_state *st,
                                           bool was_faulted)
{
  (void)HAL_JPEG_DeInit(&st->hjpeg);

  if (st->mdma_out_claimed)
    {
      (void)HAL_MDMA_DeInit(&st->hmdma_out);
      stm32h7_mdma_release(st->cfg->out_mdma_channel, was_faulted);
      st->mdma_out_claimed = false;
    }

  if (st->mdma_in_claimed)
    {
      (void)HAL_MDMA_DeInit(&st->hmdma_in);
      stm32h7_mdma_release(st->cfg->in_mdma_channel, was_faulted);
      st->mdma_in_claimed = false;
    }

  st->clock_enabled = false;
  os_device_clock_disable(st->dev);
}

static inline void jpeg_record_hw_err(stm32h7_jpeg_state *st, os_result err)
{
  if (st->hw_err.code == OS_OK)
    {
      st->hw_err = err;
    }
}

static inline void jpeg_wake(stm32h7_jpeg_state *st)
{
  (void)nxsem_post(&st->event_sem);
}

static inline os_result jpeg_check_session_ready(const stm32h7_jpeg_state *st)
{
  if (!st->clock_enabled)
    {
      return jpeg_drv_res(OS_UNAVAILABLE);
    }

  if (st->faulted)
    {
      return jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_ABORT_TIMEOUT);
    }

  return OS_RESULT_OK;
}

/* =========================================================================
 * Pre-IRQ Mixed-Slot Handoff & ST HAL_JPEG Registered Callbacks
 *
 * Serialization invariant:
 *   JPEG_IRQn (121) and MDMA_IRQn (122) share the exact same NVIC priority
 *   (enforced by probe + stm32h7_mdma_claim), and thread-context HAL_JPEG_Resume
 *   calls execute under up_irq_save(). Therefore all callbacks below are
 *   strictly mutually exclusive without holding any spinlock.
 * =========================================================================
 */

/* Evict speculative clean cache lines for an active output slot whose MDMA
 * channel is no longer BUSY, before HAL_JPEG_IRQHandler can synchronously run
 * JPEG_DMA_EndProcess -> JPEG_DMA_PollResidualData CPU writes. Guarded by
 * !outq.skip_post_inv[k] so double-invalidation is impossible across ISR entry
 * and mid-ISR HPDF -> EOCF callback transitions (G1-P2-5).
 */
static void jpeg_pre_inv_idle_out_slot(stm32h7_jpeg_state *st)
{
  int8_t k;

  if (st->hmdma_out.State == HAL_MDMA_STATE_BUSY ||
      st->out.active_slot < 0)
    {
      return;
    }
  k = st->out.active_slot;
  if (!st->outq.skip_post_inv[k])
    {
      (void)os_dma_sync_range((uintptr_t)st->out.buf[k], st->out.slot_cap,
                              OS_DMA_SYNC_INVALIDATE);
      st->outq.skip_post_inv[k] = true;
    }
}

static void jpeg_latch_eoc_and_pre_inv(stm32h7_jpeg_state *st)
{
  if (__HAL_JPEG_GET_FLAG(&st->hjpeg, JPEG_FLAG_EOCF) != 0UL)
    {
      st->ending_dma = true;
    }
  jpeg_pre_inv_idle_out_slot(st);
}

static void stm32h7_jpeg_mdma_out_pre_irq(MDMA_HandleTypeDef *hmdma)
{
  stm32h7_jpeg_state *st =
      OS_CONTAINER_OF(hmdma, stm32h7_jpeg_state, hmdma_out);

  if (hmdma->State == HAL_MDMA_STATE_ABORT &&
      __HAL_MDMA_GET_FLAG(hmdma, MDMA_FLAG_CTC) != 0u &&
      st->out.active_slot >= 0)
    {
      st->ending_dma = true;
      jpeg_pre_inv_idle_out_slot(st);
    }
}

static void stm32h7_jpeg_isr(os_irq_listener *listener)
{
  stm32h7_jpeg_state *st =
      OS_CONTAINER_OF(listener, stm32h7_jpeg_state, irq_listener);

  if (!st->clock_enabled)
    {
      return;
    }

  jpeg_latch_eoc_and_pre_inv(st);
  st->in_jpeg_isr = true;
  HAL_JPEG_IRQHandler(&st->hjpeg);
  st->in_jpeg_isr = false;
  /* Trailing AN321 __DSB() is centralized in stm32h7_irq_trampoline(). */
}

static void stm32h7_jpeg_on_info_ready(JPEG_HandleTypeDef *hjpeg,
                                       JPEG_ConfTypeDef *pinfo)
{
  stm32h7_jpeg_state *st =
      OS_CONTAINER_OF(hjpeg, stm32h7_jpeg_state, hjpeg);

  if (pinfo == NULL ||
      pinfo->ImageWidth != (uint32_t)st->exp_width ||
      pinfo->ImageHeight != (uint32_t)st->exp_height ||
      pinfo->ColorSpace != st->exp_color_space ||
      pinfo->ChromaSubsampling != st->exp_chroma)
    {
      jpeg_record_hw_err(st, jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_HW_ERROR));
      jpeg_wake(st);
    }

  jpeg_latch_eoc_and_pre_inv(st);
}

static void stm32h7_jpeg_on_get_data(JPEG_HandleTypeDef *hjpeg,
                                     uint32_t nb_consumed)
{
  stm32h7_jpeg_state *st =
      OS_CONTAINER_OF(hjpeg, stm32h7_jpeg_state, hjpeg);

  (void)nb_consumed;

  if (st->dec.zero_copy)
    {
      size_t rem = st->dec.src_len - st->dec.pos;

      if (rem >= STM32H7_JPEG_FIFO_TLEN)
        {
          uint32_t chunk = (rem > STM32H7_JPEG_MDMA_MAX_XFER)
                             ? STM32H7_JPEG_MDMA_MAX_XFER
                             : (uint32_t)(rem & ~((size_t)31u));
          HAL_JPEG_ConfigInputBuffer(
              hjpeg,
              (uint8_t *)(uintptr_t)(st->dec.src_bus_addr + st->dec.pos),
              chunk);
          st->dec.pos += chunk;
        }
      else if (rem > 0u)
        {
          /* Tail (< 32 B) was pre-copied, zero-padded to 32 B, and D-Cache
           * cleaned into idle bs_buf0 in thread context before Decode_DMA.
           */
          HAL_JPEG_ConfigInputBuffer(hjpeg, st->cfg->bs_buf0,
                                     STM32H7_JPEG_FIFO_TLEN);
          st->dec.pos = st->dec.src_len;
        }
      else
        {
          HAL_JPEG_ConfigInputBuffer(hjpeg, NULL, 0u);
          st->in_eof_fed = true;
          jpeg_wake(st);
        }
      return;
    }

  /* Staged decode or encode ping-pong input */
  if (st->in.active_slot >= 0)
    {
      int8_t finished = st->in.active_slot;
      int8_t next = (int8_t)(1 - finished);

      st->in.state[finished] = JPEG_SLOT_FREE;
      st->in.active_slot     = -1;

      if (st->in.state[next] == JPEG_SLOT_READY)
        {
          st->in.state[next] = JPEG_SLOT_HW;
          st->in.active_slot = next;
          HAL_JPEG_ConfigInputBuffer(hjpeg, st->in.buf[next],
                                     st->in.ready_len[next]);
          jpeg_wake(st);
          return;
        }
    }

  if (st->in_stream_eof)
    {
      HAL_JPEG_ConfigInputBuffer(hjpeg, NULL, 0u);
      st->in_eof_fed = true;
      jpeg_wake(st);
      return;
    }

  st->in.paused = true;
  HAL_JPEG_ConfigInputBuffer(hjpeg, NULL, 0u);
  (void)HAL_JPEG_Pause(hjpeg, JPEG_PAUSE_RESUME_INPUT);
  jpeg_wake(st);
}

static void stm32h7_jpeg_on_data_ready(JPEG_HandleTypeDef *hjpeg,
                                       uint8_t *p_data_out,
                                       uint32_t out_len)
{
  stm32h7_jpeg_state *st =
      OS_CONTAINER_OF(hjpeg, stm32h7_jpeg_state, hjpeg);
  int8_t k;
  int8_t next;
  uint8_t tail_idx;

  /* Guard paused JPEG_DMA_EndProcess zero-length callback (A2-P0-1):
   * return immediately without disturbing PAUSE_OUTPUT so residual FIFO
   * data waits safely for the thread's ConfigOutputBuffer + Resume(OUTPUT).
   */
  if (out_len == 0u || p_data_out == NULL)
    {
      return;
    }

  if (p_data_out == st->out.buf[0])
    {
      k = 0;
    }
  else if (p_data_out == st->out.buf[1])
    {
      k = 1;
    }
  else
    {
      jpeg_record_hw_err(st, jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_DMA_ERROR));
      jpeg_wake(st);
      return;
    }

  if (st->in_jpeg_isr || st->in_resume_out ||
      __HAL_JPEG_GET_FLAG(&st->hjpeg, JPEG_FLAG_EOCF) != 0UL)
    {
      st->ending_dma = true;
    }

  if (st->ending_dma)
    {
      /* Covers all 4 JPEG_DMA_PollResidualData CPU-write paths (A2-P0-2). */
      st->outq.skip_post_inv[k] = true;
      st->outq.cpu_dirty[k]     = true;
    }

  if (st->outq.count >= 2u)
    {
      jpeg_record_hw_err(st, jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_DMA_ERROR));
      jpeg_wake(st);
      return;
    }

  tail_idx = (uint8_t)((st->outq.head + st->outq.count) & 1u);
  st->outq.fifo[tail_idx] = (uint8_t)k;
  st->outq.count++;
  st->out.ready_len[k] = out_len;
  st->out.state[k]     = JPEG_SLOT_READY;

  next = (int8_t)(1 - k);
  if (st->out.state[next] == JPEG_SLOT_FREE)
    {
      /* Slot `next` was already pre-cleaned/invalidated in thread context
       * before being returned to JPEG_SLOT_FREE: zero D-Cache work in ISR!
       */
      st->out.state[next] = JPEG_SLOT_HW;
      st->out.active_slot = next;
      HAL_JPEG_ConfigOutputBuffer(hjpeg, st->out.buf[next], st->out.slot_cap);
    }
  else
    {
      /* Pause-and-clear invariant (A2-P0-1) */
      st->out.active_slot = -1;
      st->out.paused      = true;
      HAL_JPEG_ConfigOutputBuffer(hjpeg, NULL, 0u);
      (void)HAL_JPEG_Pause(hjpeg, JPEG_PAUSE_RESUME_OUTPUT);
    }

  jpeg_wake(st);
}

static void stm32h7_jpeg_on_cplt(JPEG_HandleTypeDef *hjpeg)
{
  stm32h7_jpeg_state *st =
      OS_CONTAINER_OF(hjpeg, stm32h7_jpeg_state, hjpeg);

  st->ending_dma      = true;
  st->hw_done         = true;
  st->out.active_slot = -1;
  st->in.active_slot  = -1;
  jpeg_wake(st);
}

static void stm32h7_jpeg_on_error(JPEG_HandleTypeDef *hjpeg)
{
  stm32h7_jpeg_state *st =
      OS_CONTAINER_OF(hjpeg, stm32h7_jpeg_state, hjpeg);
  uint32_t hal_err = HAL_JPEG_GetError(hjpeg);
  os_jpeg_error_detail detail =
      ((hal_err & HAL_JPEG_ERROR_DMA) != 0UL)
        ? OS_JPEG_ERR_DMA_ERROR
        : OS_JPEG_ERR_HW_ERROR;

  jpeg_record_hw_err(st, jpeg_drv_err(OS_IO_ERROR, detail));
  st->out.active_slot = -1;
  st->in.active_slot  = -1;
  jpeg_wake(st);
}

static bool jpeg_register_all_callbacks(JPEG_HandleTypeDef *hjpeg)
{
  return HAL_JPEG_RegisterInfoReadyCallback(hjpeg,
                                            stm32h7_jpeg_on_info_ready) == HAL_OK &&
         HAL_JPEG_RegisterGetDataCallback(hjpeg,
                                          stm32h7_jpeg_on_get_data) == HAL_OK &&
         HAL_JPEG_RegisterDataReadyCallback(hjpeg,
                                            stm32h7_jpeg_on_data_ready) == HAL_OK &&
         HAL_JPEG_RegisterCallback(hjpeg, HAL_JPEG_DECODE_CPLT_CB_ID,
                                   stm32h7_jpeg_on_cplt) == HAL_OK &&
         HAL_JPEG_RegisterCallback(hjpeg, HAL_JPEG_ENCODE_CPLT_CB_ID,
                                   stm32h7_jpeg_on_cplt) == HAL_OK &&
         HAL_JPEG_RegisterCallback(hjpeg, HAL_JPEG_ERROR_CB_ID,
                                   stm32h7_jpeg_on_error) == HAL_OK;
}

/* =========================================================================
 * Thread-Context D-Cache Slot Preparation, Staged Input & EOI Trimming
 * =========================================================================
 */

static void jpeg_prepare_out_slot_thread(stm32h7_jpeg_state *st, uint8_t k)
{
  if (st->out.buf[k] == NULL || st->out.slot_cap == 0u)
    {
      return;
    }

  if (st->outq.cpu_dirty[k])
    {
      (void)os_dma_sync_range((uintptr_t)st->out.buf[k],
                              st->out.slot_cap,
                              OS_DMA_SYNC_CLEAN_INVALIDATE);
      st->outq.cpu_dirty[k] = false;
    }
  else
    {
      (void)os_dma_sync_range((uintptr_t)st->out.buf[k],
                              st->out.slot_cap,
                              OS_DMA_SYNC_INVALIDATE);
    }

  st->outq.skip_post_inv[k] = false;
}

static void jpeg_clean_dirty_out_slots(stm32h7_jpeg_state *st)
{
  uint8_t k;

  for (k = 0u; k < 2u; k++)
    {
      if (st->outq.cpu_dirty[k] && st->out.buf[k] != NULL &&
          st->out.slot_cap > 0u)
        {
          (void)os_dma_sync_range((uintptr_t)st->out.buf[k],
                                  st->out.slot_cap,
                                  OS_DMA_SYNC_CLEAN_INVALIDATE);
          st->outq.cpu_dirty[k] = false;
        }
      st->outq.skip_post_inv[k] = false;
    }
}

/* Return consumed output slot k to free pool in thread context, performing
 * pre-submit D-Cache maintenance before re-exposing the slot to MDMA_IRQn.
 */
static void jpeg_release_out_slot_thread(stm32h7_jpeg_state *st, uint8_t k)
{
  irqstate_t flags;

  jpeg_prepare_out_slot_thread(st, k);

  flags = up_irq_save();
  st->out.state[k] = JPEG_SLOT_FREE;
  if (st->out.paused && !st->hw_done && st->hw_err.code == OS_OK &&
      !os_jpeg_backend_is_cancelled(&st->backend))
    {
      HAL_StatusTypeDef hal_rc;

      st->out.paused      = false;
      st->out.state[k]    = JPEG_SLOT_HW;
      st->out.active_slot = (int8_t)k;
      HAL_JPEG_ConfigOutputBuffer(&st->hjpeg, st->out.buf[k], st->out.slot_cap);
      st->in_resume_out = true;
      hal_rc = HAL_JPEG_Resume(&st->hjpeg, JPEG_PAUSE_RESUME_OUTPUT);
      st->in_resume_out = false;
      if (hal_rc != HAL_OK)
        {
          jpeg_record_hw_err(st, jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_DMA_ERROR));
          st->out.active_slot = -1;
        }
    }
  up_irq_restore(flags);
}

static void jpeg_dec_current_seg(const jpeg_dec_cursor *dec,
                                 const uint8_t **out_ptr,
                                 size_t *out_len)
{
  if (dec->seg == JPEG_DEC_SEG_PRE_SOS)
    {
      *out_ptr = dec->src;
      *out_len = dec->inject_dht ? dec->sos_offset : dec->src_len;
    }
  else if (dec->seg == JPEG_DEC_SEG_DHT)
    {
      *out_ptr = k_annex_k_dht;
      *out_len = sizeof(k_annex_k_dht);
    }
  else
    {
      *out_ptr = dec->src + dec->sos_offset;
      *out_len = dec->src_len - dec->sos_offset;
    }
}

static void jpeg_dec_advance_empty_segs(jpeg_dec_cursor *dec)
{
  while (dec->seg != JPEG_DEC_SEG_EOF)
    {
      const uint8_t *seg_ptr = NULL;
      size_t seg_len = 0u;

      jpeg_dec_current_seg(dec, &seg_ptr, &seg_len);
      if (dec->pos < seg_len)
        {
          break;
        }

      dec->pos = 0u;
      if (dec->seg == JPEG_DEC_SEG_PRE_SOS)
        {
          dec->seg = dec->inject_dht ? JPEG_DEC_SEG_DHT : JPEG_DEC_SEG_EOF;
        }
      else if (dec->seg == JPEG_DEC_SEG_DHT)
        {
          dec->seg = JPEG_DEC_SEG_POST_SOS;
        }
      else
        {
          dec->seg = JPEG_DEC_SEG_EOF;
        }
    }
}

/* Fill staged decode input slot k from virtual stream (src[0..sos_offset) ||
 * optional 420 B Annex K DHT || src[sos_offset..src_len)), zero-padding the
 * final chunk to a multiple of 32 B so MDMA In never truncates < 32 B.
 * NEVER mutates st->in_stream_eof unlocked (JPEG-P0-1); returns EOF via out_eof.
 */
static uint32_t jpeg_fill_staged_decode_input(stm32h7_jpeg_state *st,
                                              uint8_t k,
                                              bool *out_eof)
{
  uint8_t *dst = st->in.buf[k];
  uint32_t cap = st->in.slot_cap;
  uint32_t written = 0u;

  while (written < cap)
    {
      const uint8_t *seg_ptr = NULL;
      size_t seg_len = 0u;
      size_t avail;
      uint32_t take;

      jpeg_dec_advance_empty_segs(&st->dec);
      if (st->dec.seg == JPEG_DEC_SEG_EOF)
        {
          break;
        }

      jpeg_dec_current_seg(&st->dec, &seg_ptr, &seg_len);
      avail = seg_len - st->dec.pos;
      take  = (avail < (size_t)(cap - written))
                ? (uint32_t)avail
                : (cap - written);
      memcpy(dst + written, seg_ptr + st->dec.pos, take);
      st->dec.pos += take;
      written     += take;
    }

  jpeg_dec_advance_empty_segs(&st->dec);
  *out_eof = (st->dec.seg == JPEG_DEC_SEG_EOF);

  if (written > 0u && (written & 31u) != 0u)
    {
      uint32_t padded = (written + 31u) & ~UINT32_C(31);
      memset(dst + written, 0, padded - written);
      written = padded;
    }

  return written;
}

/* Clean slot k with IRQs enabled, then atomically publish slot state and
 * optional in_stream_eof inside up_irq_save() (JPEG-P0-1 / G1-P1-7 / R2-P2-4).
 * Never transitions len == 0u into JPEG_SLOT_READY.
 */
static os_result jpeg_submit_in_slot_thread(stm32h7_jpeg_state *st,
                                            uint8_t k,
                                            uint32_t len,
                                            bool reached_eof)
{
  irqstate_t flags;

  if (len > 0u)
    {
      os_result sres = os_dma_sync_range((uintptr_t)st->in.buf[k],
                                         len, OS_DMA_SYNC_CLEAN);
      if (sres.code != OS_OK)
        {
          return sres;
        }
    }

  flags = up_irq_save();
  if (reached_eof)
    {
      st->in_stream_eof = true;
    }

  if (st->in.paused && len > 0u && !st->hw_done &&
      st->hw_err.code == OS_OK &&
      !os_jpeg_backend_is_cancelled(&st->backend))
    {
      st->in.paused      = false;
      st->in.state[k]    = JPEG_SLOT_HW;
      st->in.active_slot = (int8_t)k;
      HAL_JPEG_ConfigInputBuffer(&st->hjpeg, st->in.buf[k], len);
      if (HAL_JPEG_Resume(&st->hjpeg, JPEG_PAUSE_RESUME_INPUT) != HAL_OK)
        {
          jpeg_record_hw_err(st, jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_DMA_ERROR));
          st->in.active_slot = -1;
        }
    }
  else if (len > 0u)
    {
      st->in.ready_len[k] = len;
      st->in.state[k]     = JPEG_SLOT_READY;
    }
  else if (reached_eof && st->in.paused && !st->hw_done &&
           st->hw_err.code == OS_OK)
    {
      st->in.paused  = false;
      st->in_eof_fed = true;
    }

  up_irq_restore(flags);
  return OS_RESULT_OK;
}

static bool jpeg_pop_ready_out_slot(stm32h7_jpeg_state *st,
                                    uint8_t *out_slot,
                                    uint32_t *out_len,
                                    bool *out_skip_inv)
{
  irqstate_t flags;
  uint8_t k;

  flags = up_irq_save();
  if (st->outq.count == 0u)
    {
      up_irq_restore(flags);
      return false;
    }

  k = st->outq.fifo[st->outq.head];
  st->outq.head = (uint8_t)((st->outq.head + 1u) & 1u);
  st->outq.count--;
  *out_slot     = k;
  *out_len      = st->out.ready_len[k];
  *out_skip_inv = st->outq.skip_post_inv[k];
  up_irq_restore(flags);
  return true;
}

static os_result jpeg_quiesce_mdma_post_cplt(stm32h7_jpeg_state *st)
{
  if (jpeg_reset_mdma_if_not_ready(&st->hmdma_in, true) != HAL_OK ||
      jpeg_reset_mdma_if_not_ready(&st->hmdma_out, true) != HAL_OK)
    {
      return jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_DMA_ERROR);
    }

  return OS_RESULT_OK;
}

static inline uint8_t enc_logical_byte(const uint8_t *dst,
                                       size_t total_written,
                                       const uint8_t pad_overflow[3],
                                       size_t idx)
{
  return (idx < total_written) ? dst[idx] : pad_overflow[idx - total_written];
}

static os_result jpeg_encode_append_chunk(uint8_t *dst,
                                          size_t dst_cap,
                                          size_t *total_written,
                                          uint8_t pad_overflow[3],
                                          uint8_t *pad_overflow_len,
                                          const uint8_t *chunk,
                                          uint32_t chunk_len)
{
  size_t max_allowed = (dst_cap <= SIZE_MAX - 3u) ? (dst_cap + 3u) : SIZE_MAX;
  size_t cur_total   = *total_written + (size_t)(*pad_overflow_len);

  if ((size_t)chunk_len > max_allowed - cur_total)
    {
      return jpeg_drv_err(OS_NO_MEMORY, OS_JPEG_ERR_OUTPUT_TOO_SMALL);
    }

  if (*total_written < dst_cap)
    {
      size_t room   = dst_cap - *total_written;
      size_t to_dst = ((size_t)chunk_len < room) ? (size_t)chunk_len : room;
      memcpy(dst + *total_written, chunk, to_dst);
      *total_written += to_dst;
      chunk          += to_dst;
      chunk_len      -= (uint32_t)to_dst;
    }

  if (chunk_len > 0u)
    {
      memcpy(&pad_overflow[*pad_overflow_len], chunk, chunk_len);
      *pad_overflow_len = (uint8_t)(*pad_overflow_len + chunk_len);
    }

  return OS_RESULT_OK;
}

static os_result jpeg_encode_trim_eoi(const uint8_t *dst,
                                      size_t dst_cap,
                                      size_t total_written,
                                      const uint8_t pad_overflow[3],
                                      uint8_t pad_overflow_len,
                                      size_t *out_len)
{
  size_t logical_len = total_written + (size_t)pad_overflow_len;
  size_t trim = 0u;
  bool found_eoi = false;

  if (logical_len >= 2u)
    {
      size_t max_zeros = (logical_len - 2u < 3u) ? (logical_len - 2u) : 3u;
      size_t z;

      for (z = 0u; z <= max_zeros; z++)
        {
          size_t eoi_pos = logical_len - z - 2u;
          if (enc_logical_byte(dst, total_written, pad_overflow, eoi_pos) == 0xFFu &&
              enc_logical_byte(dst, total_written, pad_overflow, eoi_pos + 1u) == 0xD9u)
            {
              bool all_zero = true;
              size_t j;

              for (j = 0u; j < z; j++)
                {
                  if (enc_logical_byte(dst, total_written, pad_overflow,
                                       logical_len - 1u - j) != 0x00u)
                    {
                      all_zero = false;
                      break;
                    }
                }

              if (all_zero)
                {
                  trim      = z;
                  found_eoi = true;
                  break;
                }
            }
        }
    }

  if (!found_eoi)
    {
      return jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_HW_ERROR);
    }

  logical_len -= trim;
  if (logical_len > dst_cap)
    {
      return jpeg_drv_err(OS_NO_MEMORY, OS_JPEG_ERR_OUTPUT_TOO_SMALL);
    }

  *out_len = logical_len;
  return OS_RESULT_OK;
}

static os_result jpeg_wait_event(stm32h7_jpeg_state *st,
                                 os_deadline user_deadline,
                                 bool *eof_timer_armed,
                                 uint64_t *eof_dl_ns,
                                 os_jpeg_error_detail eof_err_detail)
{
  os_deadline wait_dl = user_deadline;
  os_result wres;
  bool eof_fed;
  irqstate_t flags;

  flags   = up_irq_save();
  eof_fed = st->in_eof_fed;
  up_irq_restore(flags);

  if (eof_fed)
    {
      if (!(*eof_timer_armed))
        {
          *eof_timer_armed = true;
          *eof_dl_ns       = os_typed_now_ns() + STM32H7_JPEG_EOF_WATCHDOG_NS;
        }
      if (wait_dl.monotonic_ns == UINT64_MAX || *eof_dl_ns < wait_dl.monotonic_ns)
        {
          wait_dl.monotonic_ns = *eof_dl_ns;
        }
    }

  wres = os_typed_sem_wait_deadline(&st->event_sem, wait_dl, OS_DOMAIN_JPEG);
  if (wres.code == OS_OK)
    {
      return OS_RESULT_OK;
    }

  if (os_jpeg_backend_is_cancelled(&st->backend))
    {
      return jpeg_drv_res(OS_CANCELLED);
    }

  if (wres.code == OS_TIMEOUT)
    {
      bool has_work;
      flags    = up_irq_save();
      has_work = (st->outq.count > 0u || st->hw_done ||
                  st->hw_err.code != OS_OK);
      up_irq_restore(flags);
      if (has_work)
        {
          return OS_RESULT_OK;
        }

      if (user_deadline.monotonic_ns != UINT64_MAX &&
          os_typed_now_ns() >= user_deadline.monotonic_ns)
        {
          return jpeg_drv_res(OS_TIMEOUT);
        }

      if (*eof_timer_armed)
        {
          return jpeg_drv_err(OS_IO_ERROR, eof_err_detail);
        }
    }

  return wres;
}

static void jpeg_reset_job_state(stm32h7_jpeg_state *st, bool is_decode)
{
  st->in.buf[0]    = is_decode ? st->cfg->bs_buf0 : st->cfg->mcu_buf0;
  st->in.buf[1]    = is_decode ? st->cfg->bs_buf1 : st->cfg->mcu_buf1;
  st->out.buf[0]   = is_decode ? st->cfg->mcu_buf0 : st->cfg->bs_buf0;
  st->out.buf[1]   = is_decode ? st->cfg->mcu_buf1 : st->cfg->bs_buf1;
  st->in.slot_cap  = is_decode ? st->cfg->bs_buf_bytes : st->cfg->mcu_buf_bytes;
  st->out.slot_cap = is_decode ? st->cfg->mcu_buf_bytes : st->cfg->bs_buf_bytes;

  memset(&st->dec, 0, sizeof(st->dec));
  st->dec.seg = JPEG_DEC_SEG_PRE_SOS;

  jpeg_clear_slot_tracking(st);

  /* Pre-clean/invalidate both output slots in thread context before MDMA! */
  jpeg_prepare_out_slot_thread(st, 0u);
  jpeg_prepare_out_slot_thread(st, 1u);

  os_typed_sem_drain(&st->event_sem);
}

static os_result jpeg_run_job_loop(stm32h7_jpeg_state *st,
                                   jpeg_job_ctx *ctx,
                                   os_deadline deadline,
                                   os_jpeg_error_detail eof_err_detail)
{
  bool eof_timer_armed = false;
  uint64_t eof_dl_ns = 0u;

  for (;;)
    {
      bool did_work = false;
      uint8_t out_slot = 0u;
      uint32_t out_len = 0u;
      bool skip_inv = false;
      os_result hw_err;
      bool done;
      bool out_empty;
      irqstate_t flags;

      /* 1. Drain any ready output slots */
      while (jpeg_pop_ready_out_slot(st, &out_slot, &out_len, &skip_inv))
        {
          os_result cres;

          did_work = true;
          if (!skip_inv)
            {
              cres = os_dma_sync_range((uintptr_t)st->out.buf[out_slot],
                                       st->out.slot_cap,
                                       OS_DMA_SYNC_INVALIDATE);
              if (cres.code != OS_OK)
                {
                  jpeg_release_out_slot_thread(st, out_slot);
                  return cres;
                }
            }

          cres = ctx->ops->consume_out(ctx, st->out.buf[out_slot], out_len);
          jpeg_release_out_slot_thread(st, out_slot);
          if (cres.code != OS_OK)
            {
              return cres;
            }
        }

      /* 2. Check cancellation and asynchronous HW/DMA errors */
      if (os_jpeg_backend_is_cancelled(&st->backend))
        {
          return jpeg_drv_res(OS_CANCELLED);
        }

      flags     = up_irq_save();
      hw_err    = st->hw_err;
      done      = st->hw_done;
      out_empty = (st->outq.count == 0u);
      up_irq_restore(flags);

      if (hw_err.code != OS_OK)
        {
          return hw_err;
        }
      if (done && out_empty)
        {
          break;
        }

      /* 3. Refill any free ping-pong input slot in thread context */
      if (ctx->ops->has_more_in(ctx))
        {
          uint8_t k;
          for (k = 0u; k < 2u && ctx->ops->has_more_in(ctx); k++)
            {
              bool is_free;

              flags   = up_irq_save();
              is_free = (st->in.state[k] == JPEG_SLOT_FREE);
              up_irq_restore(flags);

              if (is_free)
                {
                  uint32_t filled = 0u;
                  bool reached_eof = false;

                  OS_TRY(ctx->ops->fill_in(ctx, k, &filled, &reached_eof));
                  OS_TRY(jpeg_submit_in_slot_thread(st, k, filled, reached_eof));
                  did_work = true;
                }
            }
        }

      if (did_work)
        {
          continue;
        }

      /* 4. Sleep until ISR posts event_sem, cancellation, or deadline/watchdog */
      OS_TRY(jpeg_wait_event(st, deadline, &eof_timer_armed, &eof_dl_ns,
                             eof_err_detail));
    }

  jpeg_clean_dirty_out_slots(st);
  return jpeg_quiesce_mdma_post_cplt(st);
}

/* =========================================================================
 * Decode / Encode Job Adapters
 * =========================================================================
 */

static os_result jpeg_dec_consume_out(jpeg_job_ctx *base,
                                      const uint8_t *buf,
                                      uint32_t len)
{
  jpeg_dec_job_ctx *ctx = OS_CONTAINER_OF(base, jpeg_dec_job_ctx, base);
  return ctx->consumer->on_mcu_chunk(ctx->consumer, buf, len);
}

static bool jpeg_dec_has_more_in(const jpeg_job_ctx *base)
{
  const jpeg_dec_job_ctx *ctx = OS_CONTAINER_OF(base, jpeg_dec_job_ctx, base);
  return !ctx->st->dec.zero_copy && ctx->st->dec.seg != JPEG_DEC_SEG_EOF;
}

static os_result jpeg_dec_fill_in(jpeg_job_ctx *base,
                                  uint8_t slot,
                                  uint32_t *out_len,
                                  bool *out_eof)
{
  jpeg_dec_job_ctx *ctx = OS_CONTAINER_OF(base, jpeg_dec_job_ctx, base);
  *out_len = jpeg_fill_staged_decode_input(ctx->st, slot, out_eof);
  return OS_RESULT_OK;
}

static const jpeg_job_ops g_jpeg_dec_job_ops =
{
  .consume_out = jpeg_dec_consume_out,
  .has_more_in = jpeg_dec_has_more_in,
  .fill_in     = jpeg_dec_fill_in
};

static os_result jpeg_enc_consume_out(jpeg_job_ctx *base,
                                      const uint8_t *buf,
                                      uint32_t len)
{
  jpeg_enc_job_ctx *ctx = OS_CONTAINER_OF(base, jpeg_enc_job_ctx, base);
  return jpeg_encode_append_chunk(ctx->req->dst, ctx->req->dst_cap,
                                  &ctx->total_written,
                                  ctx->pad_overflow, &ctx->pad_overflow_len,
                                  buf, len);
}

static bool jpeg_enc_has_more_in(const jpeg_job_ctx *base)
{
  const jpeg_enc_job_ctx *ctx = OS_CONTAINER_OF(base, jpeg_enc_job_ctx, base);
  return !ctx->eof;
}

static os_result jpeg_enc_fill_in(jpeg_job_ctx *base,
                                  uint8_t slot,
                                  uint32_t *out_len,
                                  bool *out_eof)
{
  jpeg_enc_job_ctx *ctx = OS_CONTAINER_OF(base, jpeg_enc_job_ctx, base);
  uint32_t filled = 0u;
  os_result rc;

  rc = ctx->producer->fill_mcu_chunk(ctx->producer, ctx->st->in.buf[slot],
                                     ctx->st->in.slot_cap, &filled);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  if (filled > 0u && ((filled & 31u) != 0u || filled > ctx->st->in.slot_cap))
    {
      return jpeg_drv_err(OS_INVALID_ARGUMENT, OS_JPEG_ERR_HW_ERROR);
    }

  ctx->eof = (filled == 0u);
  *out_len = filled;
  *out_eof = ctx->eof;
  return OS_RESULT_OK;
}

static const jpeg_job_ops g_jpeg_enc_job_ops =
{
  .consume_out = jpeg_enc_consume_out,
  .has_more_in = jpeg_enc_has_more_in,
  .fill_in     = jpeg_enc_fill_in
};

/* =========================================================================
 * Backend Operations (session_open / close / decode_mcu / encode_mcu / abort)
 * =========================================================================
 */

static os_result stm32h7_jpeg_session_open(os_jpeg_backend *backend)
{
  stm32h7_jpeg_state *st =
      OS_CONTAINER_OF(backend, stm32h7_jpeg_state, backend);
  os_result rc;

  if (st->clock_enabled)
    {
      return OS_RESULT_OK;
    }

  OS_TRY(os_device_clock_enable(st->dev));
  st->clock_enabled = true;
  st->faulted       = false;

  jpeg_init_mdma_handle(&st->hmdma_in, st->cfg->in_mdma_channel, true);
  jpeg_init_mdma_handle(&st->hmdma_out, st->cfg->out_mdma_channel, false);

  rc = stm32h7_mdma_claim(st->cfg->in_mdma_channel, &st->hmdma_in,
                          NULL, st->cfg->nvic_priority);
  if (rc.code != OS_OK)
    {
      goto err_rollback;
    }
  st->mdma_in_claimed = true;

  rc = stm32h7_mdma_claim(st->cfg->out_mdma_channel, &st->hmdma_out,
                          stm32h7_jpeg_mdma_out_pre_irq,
                          st->cfg->nvic_priority);
  if (rc.code != OS_OK)
    {
      goto err_rollback;
    }
  st->mdma_out_claimed = true;

  if (HAL_MDMA_Init(&st->hmdma_in) != HAL_OK ||
      HAL_MDMA_Init(&st->hmdma_out) != HAL_OK)
    {
      rc = jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_DMA_ERROR);
      goto err_rollback;
    }

  __HAL_LINKDMA(&st->hjpeg, hdmain, st->hmdma_in);
  __HAL_LINKDMA(&st->hjpeg, hdmaout, st->hmdma_out);

  __HAL_JPEG_RESET_HANDLE_STATE(&st->hjpeg);
  st->hjpeg.Instance = st->cfg->instance;
  if (HAL_JPEG_Init(&st->hjpeg) != HAL_OK ||
      !jpeg_register_all_callbacks(&st->hjpeg))
    {
      rc = jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_HW_ERROR);
      goto err_rollback;
    }

  rc = os_device_irq_enable(st->dev);
  if (rc.code != OS_OK)
    {
      goto err_rollback;
    }

  return OS_RESULT_OK;

err_rollback:
  (void)os_device_irq_disable(st->dev);
  jpeg_release_session_resources(st, false);
  return rc;
}

static void jpeg_mask_all_irqs(stm32h7_jpeg_state *st)
{
  (void)os_device_irq_disable(st->dev);
  __HAL_JPEG_DISABLE_IT(&st->hjpeg, STM32H7_JPEG_ALL_ITS);
  __HAL_MDMA_DISABLE_IT(&st->hmdma_in, STM32H7_MDMA_ALL_ITS);
  __HAL_MDMA_DISABLE_IT(&st->hmdma_out, STM32H7_MDMA_ALL_ITS);
  __DSB();
}

static void stm32h7_jpeg_session_close(os_jpeg_backend *backend)
{
  stm32h7_jpeg_state *st =
      OS_CONTAINER_OF(backend, stm32h7_jpeg_state, backend);
  bool was_faulted;

  if (!st->clock_enabled)
    {
      return;
    }

  jpeg_mask_all_irqs(st);

  was_faulted         = st->faulted;
  st->faulted         = false;
  st->out.active_slot = -1;
  st->in.active_slot  = -1;

  jpeg_clean_dirty_out_slots(st);

  if (was_faulted)
    {
      /* Pulse-reset JPGDEC via locked RCC helper before DeInit to clear any
       * wedged hardware state without triggering another timeout stall.
       */
      (void)stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_AHB3_GRP1,
                                         LL_AHB3_GRP1_PERIPH_JPGDEC,
                                         true, true);
      __DSB();
    }

  jpeg_release_session_resources(st, was_faulted);
}

static void stm32h7_jpeg_signal_abort(os_jpeg_backend *backend)
{
  stm32h7_jpeg_state *st =
      OS_CONTAINER_OF(backend, stm32h7_jpeg_state, backend);

  /* Zero sticky cancel state: strictly ISR-safe wakeup only. */
  jpeg_wake(st);
}

static os_result stm32h7_jpeg_abort_hw(os_jpeg_backend *backend)
{
  stm32h7_jpeg_state *st =
      OS_CONTAINER_OF(backend, stm32h7_jpeg_state, backend);
  HAL_StatusTypeDef jrc;
  HAL_StatusTypeDef in_rc;
  HAL_StatusTypeDef out_rc;

  if (!st->clock_enabled)
    {
      return OS_RESULT_OK;
    }

  /* 9-step quiesce & recovery sequence (designs/jpeg.md §5.3 Trap 2):
   * Steps 1-4: mask JPEG_IRQn, JPEG ITs, and both JPEG MDMA channel ITs
   * (NEVER disable shared MDMA_IRQn!) + __DSB() before HAL_JPEG_Abort().
   */
  jpeg_mask_all_irqs(st);
  HAL_NVIC_ClearPendingIRQ(JPEG_IRQn);

  /* Step 5-6: clear stale ErrorCode and abort JPEG core & both MDMA channels */
  st->hjpeg.ErrorCode = HAL_JPEG_ERROR_NONE;
  jrc = HAL_JPEG_Abort(&st->hjpeg);

  /* Step 7: restore any non-READY MDMA channel (e.g. HAL_MDMA_STATE_ABORT) */
  in_rc  = jpeg_reset_mdma_if_not_ready(&st->hmdma_in, false);
  out_rc = jpeg_reset_mdma_if_not_ready(&st->hmdma_out, false);
  __HAL_MDMA_CLEAR_FLAG(&st->hmdma_in, STM32H7_MDMA_ALL_FLAGS);
  __HAL_MDMA_CLEAR_FLAG(&st->hmdma_out, STM32H7_MDMA_ALL_FLAGS);

  /* Step 8: clean dirty output slots & reset software slot state */
  jpeg_clean_dirty_out_slots(st);
  jpeg_clear_slot_tracking(st);
  os_typed_sem_drain(&st->event_sem);

  if (jrc != HAL_OK || in_rc != HAL_OK || out_rc != HAL_OK)
    {
      st->faulted = true;
      return jpeg_drv_err(OS_TIMEOUT, OS_JPEG_ERR_ABORT_TIMEOUT);
    }

  /* Step 9: re-enable JPEG_IRQn only when recovery succeeded cleanly */
  (void)os_device_irq_enable(st->dev);
  return OS_RESULT_OK;
}

static os_result jpeg_prime_staged_inputs(stm32h7_jpeg_state *st,
                                          jpeg_job_ctx *job,
                                          os_jpeg_error_detail empty_detail,
                                          uint32_t *out_len0)
{
  uint32_t len0 = 0u;
  bool eof0 = false;
  bool eof1 = false;

  OS_TRY(job->ops->fill_in(job, 0u, &len0, &eof0));
  if (len0 == 0u)
    {
      return jpeg_drv_err(OS_INVALID_ARGUMENT, empty_detail);
    }
  OS_TRY(os_dma_sync_range((uintptr_t)st->in.buf[0], len0, OS_DMA_SYNC_CLEAN));
  st->in.state[0]    = JPEG_SLOT_HW;
  st->in.active_slot = 0;

  if (!eof0)
    {
      uint32_t len1 = 0u;
      OS_TRY(job->ops->fill_in(job, 1u, &len1, &eof1));
      if (len1 > 0u)
        {
          OS_TRY(os_dma_sync_range((uintptr_t)st->in.buf[1], len1,
                                   OS_DMA_SYNC_CLEAN));
          st->in.ready_len[1] = len1;
          st->in.state[1]     = JPEG_SLOT_READY;
        }
    }
  st->in_stream_eof = eof0 || eof1;
  *out_len0         = len0;
  return OS_RESULT_OK;
}

static os_result jpeg_prime_decode_input(stm32h7_jpeg_state *st,
                                         const os_jpeg_decode_mcu_req *req,
                                         uint8_t **out_ptr,
                                         uint32_t *out_len)
{
  uintptr_t src_bus_addr = 0u;
  jpeg_dec_job_ctx job;
  uint32_t len0 = 0u;

  if (!req->inject_dht &&
      req->src_len >= STM32H7_JPEG_FIFO_TLEN &&
      os_dma_resolve_range(st->backend.dma_master_id,
                           (uintptr_t)req->src,
                           req->src_len,
                           OS_MEMORY_ACCESS_READ,
                           &src_bus_addr).code == OS_OK &&
      (src_bus_addr & 3u) == 0u &&
      stm32h7_addr_fits_u32(src_bus_addr, req->src_len))
    {
      size_t tail = req->src_len & 31u;

      /* dma_map.c auto no-ops CLEAN on Flash / Write-Through / RO windows */
      OS_TRY(os_dma_sync_range((uintptr_t)req->src, req->src_len,
                               OS_DMA_SYNC_CLEAN));

      if (tail > 0u)
        {
          memcpy(st->cfg->bs_buf0, req->src + (req->src_len - tail), tail);
          memset(st->cfg->bs_buf0 + tail, 0, STM32H7_JPEG_FIFO_TLEN - tail);
          OS_TRY(os_dma_sync_range((uintptr_t)st->cfg->bs_buf0,
                                   STM32H7_JPEG_FIFO_TLEN,
                                   OS_DMA_SYNC_CLEAN));
        }

      st->dec.zero_copy    = true;
      st->dec.src_bus_addr = src_bus_addr;
      len0 = (req->src_len > STM32H7_JPEG_MDMA_MAX_XFER)
               ? STM32H7_JPEG_MDMA_MAX_XFER
               : (uint32_t)(req->src_len & ~((size_t)31u));
      st->dec.pos = len0;
      *out_ptr    = (uint8_t *)(uintptr_t)src_bus_addr;
      *out_len    = len0;
      return OS_RESULT_OK;
    }

  /* Staged ping-pong bounce path: propagate eof0 || eof1 after CLEAN OK! */
  job.base.ops = &g_jpeg_dec_job_ops;
  job.st       = st;
  job.consumer = NULL;
  OS_TRY(jpeg_prime_staged_inputs(st, &job.base, OS_JPEG_ERR_BAD_HEADER, &len0));
  *out_ptr = st->in.buf[0];
  *out_len = len0;
  return OS_RESULT_OK;
}

static os_result stm32h7_jpeg_decode_mcu(os_jpeg_backend *backend,
                                         const os_jpeg_decode_mcu_req *req,
                                         os_jpeg_mcu_consumer *consumer,
                                         os_deadline deadline)
{
  stm32h7_jpeg_state *st =
      OS_CONTAINER_OF(backend, stm32h7_jpeg_state, backend);
  jpeg_dec_job_ctx job;
  uint8_t *first_in_ptr = NULL;
  uint32_t first_in_len = 0u;

  if (req == NULL || req->src == NULL || req->src_len < 4u ||
      (req->inject_dht && req->sos_offset > req->src_len) ||
      consumer == NULL || consumer->on_mcu_chunk == NULL)
    {
      return jpeg_drv_res(OS_INVALID_ARGUMENT);
    }

  OS_TRY(jpeg_check_session_ready(st));

  if (!jpeg_map_chroma(req->chroma, &st->exp_color_space, &st->exp_chroma))
    {
      return jpeg_drv_err(OS_UNSUPPORTED, OS_JPEG_ERR_UNSUPPORTED_SOF);
    }

  if (os_jpeg_backend_is_cancelled(&st->backend))
    {
      return jpeg_drv_res(OS_CANCELLED);
    }

  jpeg_reset_job_state(st, true);
  st->exp_width      = req->width;
  st->exp_height     = req->height;
  st->dec.src        = req->src;
  st->dec.src_len    = req->src_len;
  st->dec.sos_offset = req->sos_offset;
  st->dec.inject_dht = req->inject_dht;

  OS_TRY(jpeg_prime_decode_input(st, req, &first_in_ptr, &first_in_len));

  {
    irqstate_t flags = up_irq_save();
    HAL_StatusTypeDef hal_rc;

    st->out.state[0]    = JPEG_SLOT_HW;
    st->out.active_slot = 0;
    hal_rc = HAL_JPEG_Decode_DMA(&st->hjpeg,
                                 first_in_ptr, first_in_len,
                                 st->out.buf[0], st->out.slot_cap);
    up_irq_restore(flags);
    if (hal_rc != HAL_OK)
      {
        /* jpeg.c unconditionally invokes abort_hw() on non-OS_OK exit */
        return jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_DMA_ERROR);
      }
  }

  job.base.ops = &g_jpeg_dec_job_ops;
  job.st       = st;
  job.consumer = consumer;
  return jpeg_run_job_loop(st, &job.base, deadline, OS_JPEG_ERR_TRUNCATED);
}

static os_result stm32h7_jpeg_encode_mcu(os_jpeg_backend *backend,
                                         const os_jpeg_encode_mcu_req *req,
                                         os_jpeg_mcu_producer *producer,
                                         size_t *out_len,
                                         os_deadline deadline)
{
  stm32h7_jpeg_state *st =
      OS_CONTAINER_OF(backend, stm32h7_jpeg_state, backend);
  JPEG_ConfTypeDef conf;
  jpeg_enc_job_ctx job;
  uint32_t len0 = 0u;

  if (req == NULL || req->dst == NULL || req->dst_cap == 0u ||
      producer == NULL || producer->fill_mcu_chunk == NULL || out_len == NULL)
    {
      return jpeg_drv_res(OS_INVALID_ARGUMENT);
    }

  *out_len = 0u;
  OS_TRY(jpeg_check_session_ready(st));

  if (!jpeg_map_chroma(req->chroma, &conf.ColorSpace, &conf.ChromaSubsampling))
    {
      return jpeg_drv_err(OS_UNSUPPORTED, OS_JPEG_ERR_UNSUPPORTED_SOF);
    }

  if (os_jpeg_backend_is_cancelled(&st->backend))
    {
      return jpeg_drv_res(OS_CANCELLED);
    }

  conf.ImageWidth   = req->width;
  conf.ImageHeight  = req->height;
  conf.ImageQuality = req->quality;
  if (HAL_JPEG_ConfigEncoding(&st->hjpeg, &conf) != HAL_OK)
    {
      return jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_HW_ERROR);
    }

  jpeg_reset_job_state(st, false);
  memset(&job, 0, sizeof(job));
  job.base.ops = &g_jpeg_enc_job_ops;
  job.st       = st;
  job.req      = req;
  job.producer = producer;

  /* Pre-fill initial MCU ping-pong input slots before HAL_JPEG_Encode_DMA */
  OS_TRY(jpeg_prime_staged_inputs(st, &job.base, OS_JPEG_ERR_HW_ERROR, &len0));

  {
    irqstate_t flags = up_irq_save();
    HAL_StatusTypeDef hal_rc;

    st->out.state[0]    = JPEG_SLOT_HW;
    st->out.active_slot = 0;
    hal_rc = HAL_JPEG_Encode_DMA(&st->hjpeg,
                                 st->in.buf[0], len0,
                                 st->out.buf[0], st->out.slot_cap);
    up_irq_restore(flags);
    if (hal_rc != HAL_OK)
      {
        return jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_DMA_ERROR);
      }
  }

  OS_TRY(jpeg_run_job_loop(st, &job.base, deadline, OS_JPEG_ERR_HW_ERROR));

  return jpeg_encode_trim_eoi(req->dst, req->dst_cap,
                              job.total_written, job.pad_overflow,
                              job.pad_overflow_len, out_len);
}

static const os_jpeg_backend_ops g_stm32h7_jpeg_ops =
{
  .session_open  = stm32h7_jpeg_session_open,
  .session_close = stm32h7_jpeg_session_close,
  .decode_mcu    = stm32h7_jpeg_decode_mcu,
  .encode_mcu    = stm32h7_jpeg_encode_mcu,
  .decode_rgb    = NULL,
  .encode_rgb    = NULL,
  .signal_abort  = stm32h7_jpeg_signal_abort,
  .abort_hw      = stm32h7_jpeg_abort_hw
};

/* =========================================================================
 * Device Probe & Untrusted DTB Validation
 * =========================================================================
 */

static bool jpeg_validate_staging_buf(const uint8_t *buf,
                                      uint32_t bytes,
                                      uint32_t req_align)
{
  uintptr_t cpu_addr = (uintptr_t)buf;
  uintptr_t bus_addr = 0u;

  if (buf == NULL || bytes == 0u ||
      (cpu_addr % (uintptr_t)req_align) != 0u ||
      (bytes % req_align) != 0u ||
      !stm32h7_addr_fits_u32(cpu_addr, (size_t)bytes))
    {
      return false;
    }

  /* HAL_JPEG passes output pointers to MDMA AND writes residual DOR bytes
   * via CPU, so AXI staging buffers must be MDMA-RW reachable with 1:1 addr.
   */
  if (os_dma_resolve_range(STM32H7_MDMA_MASTER_ID, cpu_addr, (size_t)bytes,
                           OS_MEMORY_ACCESS_RW, &bus_addr).code != OS_OK)
    {
      return false;
    }

  return bus_addr == cpu_addr;
}

static bool jpeg_staging_bufs_disjoint(
    const struct stm32h7_jpeg_driver_config *cfg)
{
  const uintptr_t starts[4] =
  {
    (uintptr_t)cfg->mcu_buf0,
    (uintptr_t)cfg->mcu_buf1,
    (uintptr_t)cfg->bs_buf0,
    (uintptr_t)cfg->bs_buf1
  };
  const uint32_t lens[4] =
  {
    cfg->mcu_buf_bytes,
    cfg->mcu_buf_bytes,
    cfg->bs_buf_bytes,
    cfg->bs_buf_bytes
  };
  size_t i;
  size_t j;

  for (i = 0u; i < 4u; i++)
    {
      uint64_t a0 = (uint64_t)starts[i];
      uint64_t a1 = a0 + (uint64_t)lens[i];

      for (j = i + 1u; j < 4u; j++)
        {
          uint64_t b0 = (uint64_t)starts[j];
          uint64_t b1 = b0 + (uint64_t)lens[j];

          if (a0 < b1 && b0 < a1)
            {
              return false;
            }
        }
    }

  return true;
}

static os_result jpeg_validate_probe_cfg(
    const os_device_desc *dev,
    const struct stm32h7_jpeg_driver_config *cfg)
{
  const struct stm32h7_irq_config *irq_cfg;
  uint32_t cl_bytes;
  uint32_t req_align;

  if (cfg->instance != JPEG ||
      cfg->dma_master_id != STM32H7_MDMA_MASTER_ID ||
      cfg->in_mdma_channel >= STM32H7_MDMA_CHANNELS ||
      cfg->out_mdma_channel >= STM32H7_MDMA_CHANNELS ||
      cfg->in_mdma_channel == cfg->out_mdma_channel ||
      cfg->nvic_priority < STM32H7_IRQ_MIN_PRIORITY ||
      cfg->nvic_priority > STM32H7_IRQ_MAX_PRIORITY)
    {
      return jpeg_drv_res(OS_CONFIG_CONFLICT);
    }

  /* Verify DTB IRQ resource matches JPEG_IRQn and equal NVIC priority */
  if (stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 1u ||
      !stm32h7_probe_check_irq(dev, 0u, JPEG_IRQn))
    {
      return jpeg_drv_res(OS_CONFIG_CONFLICT);
    }
  irq_cfg = stm32h7_find_irq_config(dev, 0u);
  if (irq_cfg == NULL || irq_cfg->priority != cfg->nvic_priority)
    {
      return jpeg_drv_res(OS_CONFIG_CONFLICT);
    }

  if (cfg->mcu_buf_bytes < 768u ||
      (cfg->mcu_buf_bytes % 768u) != 0u ||
      cfg->mcu_buf_bytes > UINT32_C(64512) ||
      cfg->bs_buf_bytes < 1024u ||
      (cfg->bs_buf_bytes % STM32H7_JPEG_FIFO_TLEN) != 0u ||
      cfg->bs_buf_bytes > STM32H7_JPEG_MDMA_MAX_XFER)
    {
      return jpeg_drv_res(OS_CONFIG_CONFLICT);
    }

  cl_bytes  = os_dma_cache_line_bytes();
  req_align = (cl_bytes > STM32H7_JPEG_FIFO_TLEN)
                ? cl_bytes
                : STM32H7_JPEG_FIFO_TLEN;

  if (!jpeg_validate_staging_buf(cfg->mcu_buf0, cfg->mcu_buf_bytes, req_align) ||
      !jpeg_validate_staging_buf(cfg->mcu_buf1, cfg->mcu_buf_bytes, req_align) ||
      !jpeg_validate_staging_buf(cfg->bs_buf0,  cfg->bs_buf_bytes,  req_align) ||
      !jpeg_validate_staging_buf(cfg->bs_buf1,  cfg->bs_buf_bytes,  req_align) ||
      !jpeg_staging_bufs_disjoint(cfg))
    {
      return jpeg_drv_res(OS_CONFIG_CONFLICT);
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_jpeg_probe(
    const os_device_desc *dev,
    const struct stm32h7_jpeg_driver_config *cfg)
{
  stm32h7_jpeg_state *st;
  os_result rc;

  if (dev == NULL || cfg == NULL || dev->family != OS_FAMILY_JPEG ||
      dev->family_config == NULL)
    {
      return jpeg_drv_res(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return jpeg_drv_res(OS_UNAVAILABLE);
    }

  OS_TRY(jpeg_validate_probe_cfg(dev, cfg));

  st = (stm32h7_jpeg_state *)(uintptr_t)dev->drv_priv;
  memset(st, 0, sizeof(*st));
  st->dev                 = dev;
  st->cfg                 = cfg;
  st->hjpeg.Instance      = cfg->instance;
  st->irq_listener.on_irq = stm32h7_jpeg_isr;
  st->in.active_slot      = -1;
  st->out.active_slot     = -1;

  if (nxsem_init(&st->event_sem, 0, 0) != 0)
    {
      memset(st, 0, sizeof(*st));
      return jpeg_drv_res(OS_NO_MEMORY);
    }
  (void)nxsem_set_protocol(&st->event_sem, SEM_PRIO_NONE);

  rc = os_device_irq_attach(dev, 0u, &st->irq_listener);
  if (rc.code != OS_OK)
    {
      (void)nxsem_destroy(&st->event_sem);
      memset(st, 0, sizeof(*st));
      return rc;
    }

  st->backend.ops                          = &g_stm32h7_jpeg_ops;
  st->backend.mode                         = OS_JPEG_BACKEND_MCU_YCBCR;
  st->backend.dma_master_id                = (uint8_t)cfg->dma_master_id;
  st->backend.info.caps                    = STM32H7_JPEG_CAPS;
  st->backend.info.supported_pixel_formats = STM32H7_JPEG_COLOR_FORMATS;
  st->backend.info.clock_hz                = stm32h7_clock_rate_or_hclk_u32(dev);
  st->backend.info.mcu_buf_bytes           = cfg->mcu_buf_bytes;
  st->backend.info.max_width               = STM32H7_JPEG_MAX_WIDTH;
  st->backend.info.max_height              = STM32H7_JPEG_MAX_HEIGHT;
  st->backend.info.surface_align_bytes     = 1u;
  st->backend.info.src_align_bytes         = 1u;

  rc = os_jpeg_register_device(dev, &st->backend);
  if (rc.code != OS_OK)
    {
      (void)os_device_irq_detach(dev, 0u);
      (void)nxsem_destroy(&st->event_sem);
      memset(st, 0, sizeof(*st));
      return rc;
    }

  return OS_RESULT_OK;
}

static uintptr_t stm32h7_jpeg_exclusive_mmio(
    const struct stm32h7_jpeg_driver_config *cfg)
{
  return (uintptr_t)cfg->instance;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_jpeg_driver,
                       struct stm32h7_jpeg_driver_config,
                       stm32h7_jpeg_priv_storage,
                       stm32h7_jpeg_probe,
                       0u,
                       1u,
                       stm32h7_jpeg_exclusive_mmio);
