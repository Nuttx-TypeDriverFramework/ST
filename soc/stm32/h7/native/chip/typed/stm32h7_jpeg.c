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
 *      * Per-slot slot_skip_post_inv[2] + slot_cpu_dirty[2] + active_out_slot
 *        state machine closes all 4 JPEG_DMA_PollResidualData WBWA paths and
 *        paused JPEG_DMA_EndProcess double-delivery.
 *  - 9-step idempotent abort_hw() masks JPEG_IRQn + JPEG/MDMA ITs + __DSB()
 *    before HAL_JPEG_Abort() to prevent level-triggered IRQ storm livelock,
 *    clears stale ErrorCode, and re-inits any non-READY MDMA channel.
 *  - Zero-copy decode reuses bs_buf0 for 1..31 B tail (zero separate tail_buf).
 *  - Cross-chunk 3-byte pad_overflow[] window trims exact 0xFF 0xD9 EOI padding.
 *  - Re-registers all 6 HAL callbacks after every HAL_JPEG_Init().
 */
#include <nuttx/config.h>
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
#include <stm32h7_cmsis.h>

#if !defined(USE_HAL_JPEG_REGISTER_CALLBACKS) || \
    (USE_HAL_JPEG_REGISTER_CALLBACKS != 1U)
#  error "stm32h7_jpeg.c requires USE_HAL_JPEG_REGISTER_CALLBACKS == 1U"
#endif

#define STM32H7_JPEG_MAX_WIDTH        UINT16_C(65535)
#define STM32H7_JPEG_MAX_HEIGHT       UINT16_C(65535)
#define STM32H7_JPEG_FIFO_TLEN        UINT32_C(32)
#define STM32H7_JPEG_MDMA_MAX_XFER    UINT32_C(65504) /* 2047 * 32 B <= 65536 */
#define STM32H7_JPEG_EOF_WATCHDOG_NS  UINT64_C(50000000) /* 50 ms */

/* Matches private JPEG_CONTEXT_ENDING_DMA in stm32h7xx_hal_jpeg.c:266. */
#define STM32H7_HAL_JPEG_CTX_ENDING_DMA UINT32_C(0x00008000)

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
#define JPEG_SLOT_FREE  UINT8_C(0)
#define JPEG_SLOT_HW    UINT8_C(1)
#define JPEG_SLOT_READY UINT8_C(2)

/* Virtual staged decode stream segments (with optional Annex K DHT) */
#define JPEG_DEC_SEG_PRE_SOS  UINT8_C(0)
#define JPEG_DEC_SEG_DHT      UINT8_C(1)
#define JPEG_DEC_SEG_POST_SOS UINT8_C(2)
#define JPEG_DEC_SEG_EOF      UINT8_C(3)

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

  /* Active job ping-pong slot bindings */
  uint8_t                                 *in_buf[2];
  uint8_t                                 *out_buf[2];
  uint32_t                                 in_slot_cap;
  uint32_t                                 out_slot_cap;
  uint32_t                                 in_ready_len[2];
  uint32_t                                 out_ready_len[2];

  /* Decode input stream cursor */
  const uint8_t                           *dec_src;
  size_t                                   dec_src_len;
  size_t                                   dec_sos_offset;
  uintptr_t                                dec_src_bus_addr;
  size_t                                   in_pos;

  /* Expected header geometry for InfoReadyCallback verification */
  os_result                                hw_err;
  uint32_t                                 exp_color_space;
  uint32_t                                 exp_chroma;
  uint16_t                                 exp_width;
  uint16_t                                 exp_height;

  /* Slot state machine & WBWA D-Cache coherency flags */
  int8_t                                   active_in_slot;
  int8_t                                   active_out_slot;
  uint8_t                                  in_slot_state[2];
  uint8_t                                  out_slot_state[2];
  uint8_t                                  out_fifo[2];
  uint8_t                                  out_fifo_head;
  uint8_t                                  out_fifo_count;
  uint8_t                                  dec_seg;
  bool                                     slot_skip_post_inv[2];
  bool                                     slot_cpu_dirty[2];
  bool                                     dec_zero_copy;
  bool                                     dec_inject_dht;
  bool                                     in_stream_eof;
  bool                                     in_eof_fed;
  bool                                     in_paused;
  bool                                     out_paused;
  bool                                     ending_dma;
  bool                                     hw_done;
  bool                                     is_decode;
  bool                                     clock_enabled;
  bool                                     mdma_in_claimed;
  bool                                     mdma_out_claimed;
  bool                                     sem_init;
  bool                                     faulted;
} stm32h7_jpeg_state;

_Static_assert(sizeof(stm32h7_jpeg_state) <= sizeof(stm32h7_jpeg_priv_storage),
               "stm32h7_jpeg_priv_storage too small for stm32h7_jpeg_state");
_Static_assert(_Alignof(stm32h7_jpeg_state) <= _Alignof(stm32h7_jpeg_priv_storage),
               "stm32h7_jpeg_priv_storage alignment insufficient");

static inline os_result jpeg_drv_res(uint16_t code)
{
  return (os_result){ code, OS_DOMAIN_JPEG, 0u, 0u };
}

static inline os_result jpeg_drv_err(uint16_t code, os_jpeg_error_detail detail)
{
  return (os_result){ code, OS_DOMAIN_JPEG, 0u, (uint32_t)detail };
}

static inline bool jpeg_addr_fits_u32(uintptr_t addr)
{
#if UINTPTR_MAX > UINT32_MAX
  return addr <= (uintptr_t)UINT32_MAX;
#else
  (void)addr;
  return true;
#endif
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

static void jpeg_config_mdma_handles(stm32h7_jpeg_state *st)
{
  MDMA_HandleTypeDef *in  = &st->hmdma_in;
  MDMA_HandleTypeDef *out = &st->hmdma_out;

  memset(in, 0, sizeof(*in));
  in->Instance                      = stm32h7_mdma_channel_instance(st->cfg->in_mdma_channel);
  in->Init.Request                  = MDMA_REQUEST_JPEG_INFIFO_TH;
  in->Init.TransferTriggerMode      = MDMA_BUFFER_TRANSFER;
  in->Init.Priority                 = MDMA_PRIORITY_HIGH;
  in->Init.Endianness               = MDMA_LITTLE_ENDIANNESS_PRESERVE;
  in->Init.SourceInc                = MDMA_SRC_INC_BYTE;
  in->Init.DestinationInc           = MDMA_DEST_INC_DISABLE;
  in->Init.SourceDataSize           = MDMA_SRC_DATASIZE_BYTE;
  in->Init.DestDataSize             = MDMA_DEST_DATASIZE_WORD;
  in->Init.DataAlignment            = MDMA_DATAALIGN_PACKENABLE;
  in->Init.BufferTransferLength     = STM32H7_JPEG_FIFO_TLEN;
  in->Init.SourceBurst              = MDMA_SOURCE_BURST_16BEATS;
  in->Init.DestBurst                = MDMA_DEST_BURST_8BEATS;
  in->Init.SourceBlockAddressOffset = 0;
  in->Init.DestBlockAddressOffset   = 0;

  memset(out, 0, sizeof(*out));
  out->Instance                      = stm32h7_mdma_channel_instance(st->cfg->out_mdma_channel);
  out->Init.Request                  = MDMA_REQUEST_JPEG_OUTFIFO_TH;
  out->Init.TransferTriggerMode      = MDMA_BUFFER_TRANSFER;
  out->Init.Priority                 = MDMA_PRIORITY_VERY_HIGH;
  out->Init.Endianness               = MDMA_LITTLE_ENDIANNESS_PRESERVE;
  out->Init.SourceInc                = MDMA_SRC_INC_DISABLE;
  out->Init.DestinationInc           = MDMA_DEST_INC_BYTE;
  out->Init.SourceDataSize           = MDMA_SRC_DATASIZE_WORD;
  out->Init.DestDataSize             = MDMA_DEST_DATASIZE_BYTE;
  out->Init.DataAlignment            = MDMA_DATAALIGN_PACKENABLE;
  out->Init.BufferTransferLength     = STM32H7_JPEG_FIFO_TLEN;
  out->Init.SourceBurst              = MDMA_SOURCE_BURST_8BEATS;
  out->Init.DestBurst                = MDMA_DEST_BURST_16BEATS;
  out->Init.SourceBlockAddressOffset = 0;
  out->Init.DestBlockAddressOffset   = 0;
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
  if (st->sem_init)
    {
      (void)nxsem_post(&st->event_sem);
    }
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

static void stm32h7_jpeg_mdma_out_pre_irq(MDMA_HandleTypeDef *hmdma)
{
  stm32h7_jpeg_state *st =
      OS_CONTAINER_OF(hmdma, stm32h7_jpeg_state, hmdma_out);

  if (hmdma->State == HAL_MDMA_STATE_ABORT &&
      __HAL_MDMA_GET_FLAG(hmdma, MDMA_FLAG_CTC) != 0u &&
      st->active_out_slot >= 0)
    {
      int8_t k = st->active_out_slot;
      st->ending_dma = true;
      /* Evict any speculatively prefetched clean lines before HAL
       * JPEG_MDMAOutAbortCallback -> JPEG_DMA_PollResidualData performs CPU
       * writes into out_buf[k].
       */
      (void)os_dma_sync_range((uintptr_t)st->out_buf[k],
                              st->out_slot_cap,
                              OS_DMA_SYNC_INVALIDATE);
      st->slot_skip_post_inv[k] = true;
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

  if (__HAL_JPEG_GET_FLAG(&st->hjpeg, JPEG_FLAG_EOCF) != 0UL)
    {
      st->ending_dma = true;
      if (st->hmdma_out.State != HAL_MDMA_STATE_BUSY &&
          st->active_out_slot >= 0)
        {
          int8_t k = st->active_out_slot;
          /* MDMA Out already stopped before EOCF: HAL_JPEG_IRQHandler will
           * enter JPEG_DMA_EndProcess -> JPEG_DMA_PollResidualData synchronously.
           */
          (void)os_dma_sync_range((uintptr_t)st->out_buf[k],
                                  st->out_slot_cap,
                                  OS_DMA_SYNC_INVALIDATE);
          st->slot_skip_post_inv[k] = true;
        }
    }

  HAL_JPEG_IRQHandler(&st->hjpeg);
  /* ARM AN321 §4.2: ensure posted CFR/CR writes complete before IRQ exit. */
  __DSB();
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
}

static void stm32h7_jpeg_on_get_data(JPEG_HandleTypeDef *hjpeg,
                                     uint32_t nb_consumed)
{
  stm32h7_jpeg_state *st =
      OS_CONTAINER_OF(hjpeg, stm32h7_jpeg_state, hjpeg);

  (void)nb_consumed;

  if (st->is_decode && st->dec_zero_copy)
    {
      size_t rem = st->dec_src_len - st->in_pos;

      if (rem >= STM32H7_JPEG_FIFO_TLEN)
        {
          uint32_t chunk = (rem > STM32H7_JPEG_MDMA_MAX_XFER)
                             ? STM32H7_JPEG_MDMA_MAX_XFER
                             : (uint32_t)(rem & ~((size_t)31u));
          HAL_JPEG_ConfigInputBuffer(
              hjpeg,
              (uint8_t *)(uintptr_t)(st->dec_src_bus_addr + st->in_pos),
              chunk);
          st->in_pos += chunk;
        }
      else if (rem > 0u)
        {
          /* Tail (< 32 B) was pre-copied, zero-padded to 32 B, and D-Cache
           * cleaned into idle bs_buf0 in thread context before Decode_DMA.
           */
          HAL_JPEG_ConfigInputBuffer(hjpeg, st->cfg->bs_buf0,
                                     STM32H7_JPEG_FIFO_TLEN);
          st->in_pos = st->dec_src_len;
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
  if (st->active_in_slot >= 0)
    {
      int8_t finished = st->active_in_slot;
      int8_t next = (int8_t)(1 - finished);

      st->in_slot_state[finished] = JPEG_SLOT_FREE;
      st->active_in_slot = -1;

      if (st->in_slot_state[next] == JPEG_SLOT_READY)
        {
          st->in_slot_state[next] = JPEG_SLOT_HW;
          st->active_in_slot = next;
          HAL_JPEG_ConfigInputBuffer(hjpeg, st->in_buf[next],
                                     st->in_ready_len[next]);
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

  st->in_paused = true;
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
  bool ending;

  /* Guard paused JPEG_DMA_EndProcess zero-length callback (A2-P0-1):
   * return immediately without disturbing PAUSE_OUTPUT so residual FIFO
   * data waits safely for the thread's ConfigOutputBuffer + Resume(OUTPUT).
   */
  if (out_len == 0u || p_data_out == NULL)
    {
      return;
    }

  if (p_data_out == st->out_buf[0])
    {
      k = 0;
    }
  else if (p_data_out == st->out_buf[1])
    {
      k = 1;
    }
  else
    {
      jpeg_record_hw_err(st, jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_DMA_ERROR));
      jpeg_wake(st);
      return;
    }

  ending = st->ending_dma ||
           ((hjpeg->Context & STM32H7_HAL_JPEG_CTX_ENDING_DMA) != 0UL);
  if (ending)
    {
      /* Covers all 4 JPEG_DMA_PollResidualData CPU-write paths (A2-P0-2). */
      st->slot_skip_post_inv[k] = true;
      st->slot_cpu_dirty[k]     = true;
    }

  if (st->out_fifo_count >= 2u)
    {
      jpeg_record_hw_err(st, jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_DMA_ERROR));
      jpeg_wake(st);
      return;
    }

  tail_idx = (uint8_t)((st->out_fifo_head + st->out_fifo_count) & 1u);
  st->out_fifo[tail_idx] = (uint8_t)k;
  st->out_fifo_count++;
  st->out_ready_len[k]   = out_len;
  st->out_slot_state[k]  = JPEG_SLOT_READY;

  next = (int8_t)(1 - k);
  if (st->out_slot_state[next] == JPEG_SLOT_FREE)
    {
      /* Slot `next` was already pre-cleaned/invalidated in thread context
       * before being returned to JPEG_SLOT_FREE: zero D-Cache work in ISR!
       */
      st->out_slot_state[next] = JPEG_SLOT_HW;
      st->active_out_slot      = next;
      HAL_JPEG_ConfigOutputBuffer(hjpeg, st->out_buf[next], st->out_slot_cap);
    }
  else
    {
      /* Pause-and-clear invariant (A2-P0-1) */
      st->active_out_slot = -1;
      st->out_paused      = true;
      HAL_JPEG_ConfigOutputBuffer(hjpeg, NULL, 0u);
      (void)HAL_JPEG_Pause(hjpeg, JPEG_PAUSE_RESUME_OUTPUT);
    }

  jpeg_wake(st);
}

static void stm32h7_jpeg_on_cplt(JPEG_HandleTypeDef *hjpeg)
{
  stm32h7_jpeg_state *st =
      OS_CONTAINER_OF(hjpeg, stm32h7_jpeg_state, hjpeg);

  st->hw_done         = true;
  st->active_out_slot = -1;
  st->active_in_slot  = -1;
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
  st->active_out_slot = -1;
  st->active_in_slot  = -1;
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
  if (st->out_buf[k] == NULL || st->out_slot_cap == 0u)
    {
      return;
    }

  if (st->slot_cpu_dirty[k])
    {
      (void)os_dma_sync_range((uintptr_t)st->out_buf[k],
                              st->out_slot_cap,
                              OS_DMA_SYNC_CLEAN_INVALIDATE);
      st->slot_cpu_dirty[k] = false;
    }
  else
    {
      (void)os_dma_sync_range((uintptr_t)st->out_buf[k],
                              st->out_slot_cap,
                              OS_DMA_SYNC_INVALIDATE);
    }

  st->slot_skip_post_inv[k] = false;
}

static void jpeg_clean_dirty_out_slots(stm32h7_jpeg_state *st)
{
  uint8_t k;

  for (k = 0u; k < 2u; k++)
    {
      if (st->slot_cpu_dirty[k] && st->out_buf[k] != NULL &&
          st->out_slot_cap > 0u)
        {
          (void)os_dma_sync_range((uintptr_t)st->out_buf[k],
                                  st->out_slot_cap,
                                  OS_DMA_SYNC_CLEAN_INVALIDATE);
          st->slot_cpu_dirty[k] = false;
        }
      st->slot_skip_post_inv[k] = false;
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
  st->out_slot_state[k] = JPEG_SLOT_FREE;
  if (st->out_paused && !st->hw_done && st->hw_err.code == OS_OK &&
      !os_jpeg_backend_is_cancelled(&st->backend))
    {
      st->out_paused        = false;
      st->out_slot_state[k] = JPEG_SLOT_HW;
      st->active_out_slot   = (int8_t)k;
      HAL_JPEG_ConfigOutputBuffer(&st->hjpeg, st->out_buf[k], st->out_slot_cap);
      if (HAL_JPEG_Resume(&st->hjpeg, JPEG_PAUSE_RESUME_OUTPUT) != HAL_OK)
        {
          jpeg_record_hw_err(st, jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_DMA_ERROR));
          st->active_out_slot = -1;
        }
    }
  up_irq_restore(flags);
}

/* Fill staged decode input buffer from virtual stream (src[0..sos_offset) ||
 * optional 420 B Annex K DHT || src[sos_offset..src_len)), zero-padding the
 * final chunk to a multiple of 32 B so MDMA In never truncates < 32 B.
 */
static uint32_t jpeg_fill_staged_decode_input(stm32h7_jpeg_state *st,
                                              uint8_t *dst,
                                              uint32_t cap)
{
  uint32_t written = 0u;

  while (written < cap && st->dec_seg != JPEG_DEC_SEG_EOF)
    {
      const uint8_t *seg_ptr = NULL;
      size_t seg_len = 0u;
      size_t avail;
      uint32_t take;

      if (st->dec_seg == JPEG_DEC_SEG_PRE_SOS)
        {
          seg_ptr = st->dec_src;
          seg_len = st->dec_inject_dht ? st->dec_sos_offset : st->dec_src_len;
        }
      else if (st->dec_seg == JPEG_DEC_SEG_DHT)
        {
          seg_ptr = k_annex_k_dht;
          seg_len = sizeof(k_annex_k_dht);
        }
      else /* JPEG_DEC_SEG_POST_SOS */
        {
          seg_ptr = st->dec_src + st->dec_sos_offset;
          seg_len = st->dec_src_len - st->dec_sos_offset;
        }

      if (st->in_pos >= seg_len)
        {
          st->in_pos = 0u;
          if (st->dec_seg == JPEG_DEC_SEG_PRE_SOS)
            {
              st->dec_seg = st->dec_inject_dht ? JPEG_DEC_SEG_DHT
                                               : JPEG_DEC_SEG_EOF;
            }
          else if (st->dec_seg == JPEG_DEC_SEG_DHT)
            {
              st->dec_seg = JPEG_DEC_SEG_POST_SOS;
            }
          else
            {
              st->dec_seg = JPEG_DEC_SEG_EOF;
            }
          continue;
        }

      avail = seg_len - st->in_pos;
      take  = (avail < (size_t)(cap - written))
                ? (uint32_t)avail
                : (cap - written);
      memcpy(dst + written, seg_ptr + st->in_pos, take);
      st->in_pos += take;
      written    += take;
    }

  if (st->dec_seg == JPEG_DEC_SEG_EOF)
    {
      st->in_stream_eof = true;
    }

  if (written > 0u && (written & 31u) != 0u)
    {
      uint32_t padded = (written + 31u) & ~UINT32_C(31);
      memset(dst + written, 0, padded - written);
      written = padded;
    }

  return written;
}

static void jpeg_submit_in_slot_thread(stm32h7_jpeg_state *st,
                                       uint8_t k,
                                       uint32_t len)
{
  irqstate_t flags;

  if (len > 0u)
    {
      (void)os_dma_sync_range((uintptr_t)st->in_buf[k], len, OS_DMA_SYNC_CLEAN);
    }

  flags = up_irq_save();
  if (len == 0u)
    {
      if (st->in_paused && !st->hw_done && st->hw_err.code == OS_OK)
        {
          st->in_paused  = false;
          st->in_eof_fed = true;
        }
      up_irq_restore(flags);
      return;
    }

  if (st->in_paused && !st->hw_done && st->hw_err.code == OS_OK &&
      !os_jpeg_backend_is_cancelled(&st->backend))
    {
      st->in_paused        = false;
      st->in_slot_state[k] = JPEG_SLOT_HW;
      st->active_in_slot   = (int8_t)k;
      HAL_JPEG_ConfigInputBuffer(&st->hjpeg, st->in_buf[k], len);
      if (HAL_JPEG_Resume(&st->hjpeg, JPEG_PAUSE_RESUME_INPUT) != HAL_OK)
        {
          jpeg_record_hw_err(st, jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_DMA_ERROR));
          st->active_in_slot = -1;
        }
    }
  else
    {
      st->in_ready_len[k]  = len;
      st->in_slot_state[k] = JPEG_SLOT_READY;
    }
  up_irq_restore(flags);
}

static bool jpeg_pop_ready_out_slot(stm32h7_jpeg_state *st,
                                    uint8_t *out_slot,
                                    uint32_t *out_len,
                                    bool *out_skip_inv)
{
  irqstate_t flags;
  uint8_t k;

  flags = up_irq_save();
  if (st->out_fifo_count == 0u)
    {
      up_irq_restore(flags);
      return false;
    }

  k = st->out_fifo[st->out_fifo_head];
  st->out_fifo_head = (uint8_t)((st->out_fifo_head + 1u) & 1u);
  st->out_fifo_count--;
  *out_slot     = k;
  *out_len      = st->out_ready_len[k];
  *out_skip_inv = st->slot_skip_post_inv[k];
  up_irq_restore(flags);
  return true;
}

static os_result jpeg_quiesce_mdma_post_cplt(stm32h7_jpeg_state *st)
{
  if (HAL_MDMA_GetState(&st->hmdma_in) != HAL_MDMA_STATE_READY)
    {
      __HAL_MDMA_DISABLE_IT(&st->hmdma_in, STM32H7_MDMA_ALL_ITS);
      __DSB();
      if (HAL_MDMA_Init(&st->hmdma_in) != HAL_OK)
        {
          return jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_DMA_ERROR);
        }
      __HAL_MDMA_CLEAR_FLAG(&st->hmdma_in, STM32H7_MDMA_ALL_FLAGS);
    }

  if (HAL_MDMA_GetState(&st->hmdma_out) != HAL_MDMA_STATE_READY)
    {
      __HAL_MDMA_DISABLE_IT(&st->hmdma_out, STM32H7_MDMA_ALL_ITS);
      __DSB();
      if (HAL_MDMA_Init(&st->hmdma_out) != HAL_OK)
        {
          return jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_DMA_ERROR);
        }
      __HAL_MDMA_CLEAR_FLAG(&st->hmdma_out, STM32H7_MDMA_ALL_FLAGS);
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
      /* Re-check if ISR completed or queued data right at timeout edge. */
      bool has_work;
      flags    = up_irq_save();
      has_work = (st->out_fifo_count > 0u || st->hw_done ||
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
  st->in_buf[0]       = is_decode ? st->cfg->bs_buf0 : st->cfg->mcu_buf0;
  st->in_buf[1]       = is_decode ? st->cfg->bs_buf1 : st->cfg->mcu_buf1;
  st->out_buf[0]      = is_decode ? st->cfg->mcu_buf0 : st->cfg->bs_buf0;
  st->out_buf[1]      = is_decode ? st->cfg->mcu_buf1 : st->cfg->bs_buf1;
  st->in_slot_cap     = is_decode ? st->cfg->bs_buf_bytes : st->cfg->mcu_buf_bytes;
  st->out_slot_cap    = is_decode ? st->cfg->mcu_buf_bytes : st->cfg->bs_buf_bytes;
  st->in_ready_len[0] = 0u;
  st->in_ready_len[1] = 0u;
  st->out_ready_len[0] = 0u;
  st->out_ready_len[1] = 0u;

  st->dec_src          = NULL;
  st->dec_src_len      = 0u;
  st->dec_sos_offset   = 0u;
  st->dec_src_bus_addr = 0u;
  st->in_pos           = 0u;

  st->hw_err           = OS_RESULT_OK;
  st->active_in_slot   = -1;
  st->active_out_slot  = -1;
  st->in_slot_state[0] = JPEG_SLOT_FREE;
  st->in_slot_state[1] = JPEG_SLOT_FREE;
  st->out_slot_state[0] = JPEG_SLOT_FREE;
  st->out_slot_state[1] = JPEG_SLOT_FREE;
  st->out_fifo_head    = 0u;
  st->out_fifo_count   = 0u;
  st->dec_seg          = JPEG_DEC_SEG_PRE_SOS;
  st->dec_zero_copy    = false;
  st->dec_inject_dht   = false;
  st->in_stream_eof    = false;
  st->in_eof_fed       = false;
  st->in_paused        = false;
  st->out_paused       = false;
  st->ending_dma       = false;
  st->hw_done          = false;
  st->is_decode        = is_decode;

  /* Pre-clean/invalidate both output slots in thread context before MDMA! */
  jpeg_prepare_out_slot_thread(st, 0u);
  jpeg_prepare_out_slot_thread(st, 1u);

  os_typed_sem_drain(&st->event_sem);
}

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

  jpeg_config_mdma_handles(st);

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
  if (HAL_JPEG_Init(&st->hjpeg) != HAL_OK)
    {
      rc = jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_HW_ERROR);
      goto err_rollback;
    }

  /* Re-register all 6 HAL callbacks after every HAL_JPEG_Init() (A2-P1-3). */
  if (!jpeg_register_all_callbacks(&st->hjpeg))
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
  (void)HAL_JPEG_DeInit(&st->hjpeg);
  if (st->mdma_out_claimed)
    {
      (void)HAL_MDMA_DeInit(&st->hmdma_out);
      stm32h7_mdma_release(st->cfg->out_mdma_channel, false);
      st->mdma_out_claimed = false;
    }
  if (st->mdma_in_claimed)
    {
      (void)HAL_MDMA_DeInit(&st->hmdma_in);
      stm32h7_mdma_release(st->cfg->in_mdma_channel, false);
      st->mdma_in_claimed = false;
    }
  st->clock_enabled = false;
  os_device_clock_disable(st->dev);
  return rc;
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

  (void)os_device_irq_disable(st->dev);
  __HAL_JPEG_DISABLE_IT(&st->hjpeg, STM32H7_JPEG_ALL_ITS);
  __HAL_MDMA_DISABLE_IT(&st->hmdma_in, STM32H7_MDMA_ALL_ITS);
  __HAL_MDMA_DISABLE_IT(&st->hmdma_out, STM32H7_MDMA_ALL_ITS);
  __DSB();

  was_faulted         = st->faulted;
  st->faulted         = false;
  st->active_out_slot = -1;
  st->active_in_slot  = -1;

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
  HAL_StatusTypeDef in_rc = HAL_OK;
  HAL_StatusTypeDef out_rc = HAL_OK;

  if (!st->clock_enabled)
    {
      return OS_RESULT_OK;
    }

  /* 9-step quiesce & recovery sequence (designs/jpeg.md §5.3 Trap 2):
   * Steps 1-4: mask JPEG_IRQn, JPEG ITs, and both JPEG MDMA channel ITs
   * (NEVER disable shared MDMA_IRQn!) + __DSB() before HAL_JPEG_Abort().
   */
  (void)os_device_irq_disable(st->dev);
  __HAL_JPEG_DISABLE_IT(&st->hjpeg, STM32H7_JPEG_ALL_ITS);
  __HAL_MDMA_DISABLE_IT(&st->hmdma_in, STM32H7_MDMA_ALL_ITS);
  __HAL_MDMA_DISABLE_IT(&st->hmdma_out, STM32H7_MDMA_ALL_ITS);
  __DSB();

  /* Step 5: clear stale ErrorCode so HAL_JPEG_Abort does not misreport error */
  st->hjpeg.ErrorCode = HAL_JPEG_ERROR_NONE;

  /* Step 6: abort JPEG core & both MDMA channels */
  jrc = HAL_JPEG_Abort(&st->hjpeg);

  /* Step 7: restore any non-READY MDMA channel (e.g. HAL_MDMA_STATE_ABORT) */
  if (HAL_MDMA_GetState(&st->hmdma_in) != HAL_MDMA_STATE_READY)
    {
      in_rc = HAL_MDMA_Init(&st->hmdma_in);
    }
  if (HAL_MDMA_GetState(&st->hmdma_out) != HAL_MDMA_STATE_READY)
    {
      out_rc = HAL_MDMA_Init(&st->hmdma_out);
    }
  __HAL_MDMA_CLEAR_FLAG(&st->hmdma_in, STM32H7_MDMA_ALL_FLAGS);
  __HAL_MDMA_CLEAR_FLAG(&st->hmdma_out, STM32H7_MDMA_ALL_FLAGS);

  /* Step 8: clean dirty output slots & reset software slot state */
  jpeg_clean_dirty_out_slots(st);
  st->active_in_slot    = -1;
  st->active_out_slot   = -1;
  st->in_slot_state[0]  = JPEG_SLOT_FREE;
  st->in_slot_state[1]  = JPEG_SLOT_FREE;
  st->out_slot_state[0] = JPEG_SLOT_FREE;
  st->out_slot_state[1] = JPEG_SLOT_FREE;
  st->out_fifo_head     = 0u;
  st->out_fifo_count    = 0u;
  st->in_paused         = false;
  st->out_paused        = false;
  st->ending_dma        = false;
  st->hw_done           = false;
  st->hw_err            = OS_RESULT_OK;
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

static os_result stm32h7_jpeg_decode_mcu(os_jpeg_backend *backend,
                                         const os_jpeg_decode_mcu_req *req,
                                         os_jpeg_mcu_consumer *consumer,
                                         os_deadline deadline)
{
  stm32h7_jpeg_state *st =
      OS_CONTAINER_OF(backend, stm32h7_jpeg_state, backend);
  uintptr_t src_bus_addr = 0u;
  uint8_t *first_in_ptr = NULL;
  uint32_t first_in_len = 0u;
  bool eof_timer_armed = false;
  uint64_t eof_dl_ns = 0u;
  HAL_StatusTypeDef hal_rc;

  if (req == NULL || req->src == NULL || req->src_len < 4u ||
      consumer == NULL || consumer->on_mcu_chunk == NULL)
    {
      return jpeg_drv_res(OS_INVALID_ARGUMENT);
    }

  if (!st->clock_enabled || st->faulted)
    {
      return jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_ABORT_TIMEOUT);
    }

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
  st->dec_src        = req->src;
  st->dec_src_len    = req->src_len;
  st->dec_sos_offset = req->sos_offset;
  st->dec_inject_dht = req->inject_dht;

  /* Choose zero-copy MDMA fast path vs. staged ping-pong bounce path */
  if (!req->inject_dht &&
      req->src_len >= STM32H7_JPEG_FIFO_TLEN &&
      os_dma_resolve_range(st->backend.dma_master_id,
                           (uintptr_t)req->src,
                           req->src_len,
                           OS_MEMORY_ACCESS_READ,
                           &src_bus_addr).code == OS_OK &&
      (src_bus_addr & 3u) == 0u &&
      jpeg_addr_fits_u32(src_bus_addr))
    {
      size_t tail = req->src_len & 31u;

      /* dma_map.c auto no-ops CLEAN on Flash / Write-Through / RO windows */
      (void)os_dma_sync_range((uintptr_t)req->src, req->src_len,
                              OS_DMA_SYNC_CLEAN);

      /* Pre-stage 1..31 B tail into idle 32 B aligned bs_buf0 in thread
       * context so GetDataCallback performs zero memcpy/cache ops in ISR.
       */
      if (tail > 0u)
        {
          memcpy(st->cfg->bs_buf0, req->src + (req->src_len - tail), tail);
          memset(st->cfg->bs_buf0 + tail, 0, STM32H7_JPEG_FIFO_TLEN - tail);
          (void)os_dma_sync_range((uintptr_t)st->cfg->bs_buf0,
                                  STM32H7_JPEG_FIFO_TLEN,
                                  OS_DMA_SYNC_CLEAN);
        }

      st->dec_zero_copy    = true;
      st->dec_src_bus_addr = src_bus_addr;
      first_in_len = (req->src_len > STM32H7_JPEG_MDMA_MAX_XFER)
                       ? STM32H7_JPEG_MDMA_MAX_XFER
                       : (uint32_t)(req->src_len & ~((size_t)31u));
      first_in_ptr = (uint8_t *)(uintptr_t)src_bus_addr;
      st->in_pos   = first_in_len;
    }
  else
    {
      uint32_t len1;

      first_in_len = jpeg_fill_staged_decode_input(st, st->in_buf[0],
                                                   st->in_slot_cap);
      if (first_in_len == 0u)
        {
          return jpeg_drv_err(OS_INVALID_ARGUMENT, OS_JPEG_ERR_BAD_HEADER);
        }

      (void)os_dma_sync_range((uintptr_t)st->in_buf[0], first_in_len,
                              OS_DMA_SYNC_CLEAN);
      first_in_ptr         = st->in_buf[0];
      st->in_slot_state[0] = JPEG_SLOT_HW;
      st->active_in_slot   = 0;

      if (!st->in_stream_eof)
        {
          len1 = jpeg_fill_staged_decode_input(st, st->in_buf[1],
                                               st->in_slot_cap);
          if (len1 > 0u)
            {
              (void)os_dma_sync_range((uintptr_t)st->in_buf[1], len1,
                                      OS_DMA_SYNC_CLEAN);
              st->in_ready_len[1]  = len1;
              st->in_slot_state[1] = JPEG_SLOT_READY;
            }
        }
    }

  st->out_slot_state[0] = JPEG_SLOT_HW;
  st->active_out_slot   = 0;

  hal_rc = HAL_JPEG_Decode_DMA(&st->hjpeg,
                               first_in_ptr, first_in_len,
                               st->out_buf[0], st->out_slot_cap);
  if (hal_rc != HAL_OK)
    {
      /* jpeg.c unconditionally invokes abort_hw() on non-OS_OK exit */
      return jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_DMA_ERROR);
    }

  for (;;)
    {
      bool did_work = false;
      uint8_t out_slot = 0u;
      uint32_t out_len = 0u;
      bool skip_inv = false;

      /* 1. Drain any ready decoded MCU output slots */
      while (jpeg_pop_ready_out_slot(st, &out_slot, &out_len, &skip_inv))
        {
          os_result cres;

          did_work = true;
          if (!skip_inv)
            {
              (void)os_dma_sync_range((uintptr_t)st->out_buf[out_slot],
                                      st->out_slot_cap,
                                      OS_DMA_SYNC_INVALIDATE);
            }

          cres = consumer->on_mcu_chunk(consumer, st->out_buf[out_slot],
                                        out_len);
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

      {
        os_result hw_err;
        bool done;
        bool out_empty;
        irqstate_t flags = up_irq_save();

        hw_err    = st->hw_err;
        done      = st->hw_done;
        out_empty = (st->out_fifo_count == 0u);
        up_irq_restore(flags);

        if (hw_err.code != OS_OK)
          {
            return hw_err;
          }

        if (done && out_empty)
          {
            break;
          }
      }

      /* 3. Refill any free staged decode input slot in thread context */
      if (!st->dec_zero_copy && !st->in_stream_eof)
        {
          uint8_t k;
          for (k = 0u; k < 2u; k++)
            {
              bool is_free;
              irqstate_t flags = up_irq_save();

              is_free = (st->in_slot_state[k] == JPEG_SLOT_FREE);
              up_irq_restore(flags);

              if (is_free && !st->in_stream_eof)
                {
                  uint32_t filled = jpeg_fill_staged_decode_input(
                      st, st->in_buf[k], st->in_slot_cap);
                  jpeg_submit_in_slot_thread(st, k, filled);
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
                             OS_JPEG_ERR_TRUNCATED));
    }

  jpeg_clean_dirty_out_slots(st);
  return jpeg_quiesce_mdma_post_cplt(st);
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
  uint32_t len0 = 0u;
  uint32_t len1 = 0u;
  size_t total_written = 0u;
  uint8_t pad_overflow[3];
  uint8_t pad_overflow_len = 0u;
  bool eof_timer_armed = false;
  uint64_t eof_dl_ns = 0u;
  HAL_StatusTypeDef hal_rc;
  os_result rc;

  if (req == NULL || req->dst == NULL || req->dst_cap == 0u ||
      producer == NULL || producer->fill_mcu_chunk == NULL || out_len == NULL)
    {
      return jpeg_drv_res(OS_INVALID_ARGUMENT);
    }

  *out_len = 0u;

  if (!st->clock_enabled || st->faulted)
    {
      return jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_ABORT_TIMEOUT);
    }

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
  memset(pad_overflow, 0, sizeof(pad_overflow));

  /* Pre-fill initial MCU ping-pong input slots in thread context */
  rc = producer->fill_mcu_chunk(producer, st->in_buf[0], st->in_slot_cap, &len0);
  if (rc.code != OS_OK)
    {
      return rc;
    }
  if (len0 == 0u || (len0 & 31u) != 0u || len0 > st->in_slot_cap)
    {
      return jpeg_drv_err(OS_INVALID_ARGUMENT, OS_JPEG_ERR_HW_ERROR);
    }
  (void)os_dma_sync_range((uintptr_t)st->in_buf[0], len0, OS_DMA_SYNC_CLEAN);
  st->in_slot_state[0] = JPEG_SLOT_HW;
  st->active_in_slot   = 0;

  rc = producer->fill_mcu_chunk(producer, st->in_buf[1], st->in_slot_cap, &len1);
  if (rc.code != OS_OK)
    {
      return rc;
    }
  if (len1 == 0u)
    {
      st->in_stream_eof = true;
    }
  else
    {
      if ((len1 & 31u) != 0u || len1 > st->in_slot_cap)
        {
          return jpeg_drv_err(OS_INVALID_ARGUMENT, OS_JPEG_ERR_HW_ERROR);
        }
      (void)os_dma_sync_range((uintptr_t)st->in_buf[1], len1, OS_DMA_SYNC_CLEAN);
      st->in_ready_len[1]  = len1;
      st->in_slot_state[1] = JPEG_SLOT_READY;
    }

  st->out_slot_state[0] = JPEG_SLOT_HW;
  st->active_out_slot   = 0;

  hal_rc = HAL_JPEG_Encode_DMA(&st->hjpeg,
                               st->in_buf[0], len0,
                               st->out_buf[0], st->out_slot_cap);
  if (hal_rc != HAL_OK)
    {
      return jpeg_drv_err(OS_IO_ERROR, OS_JPEG_ERR_DMA_ERROR);
    }

  for (;;)
    {
      bool did_work = false;
      uint8_t out_slot = 0u;
      uint32_t out_bytes = 0u;
      bool skip_inv = false;

      /* 1. Drain any ready encoded bitstream output slots */
      while (jpeg_pop_ready_out_slot(st, &out_slot, &out_bytes, &skip_inv))
        {
          did_work = true;
          if (!skip_inv)
            {
              (void)os_dma_sync_range((uintptr_t)st->out_buf[out_slot],
                                      st->out_slot_cap,
                                      OS_DMA_SYNC_INVALIDATE);
            }

          rc = jpeg_encode_append_chunk(req->dst, req->dst_cap,
                                        &total_written,
                                        pad_overflow, &pad_overflow_len,
                                        st->out_buf[out_slot], out_bytes);
          jpeg_release_out_slot_thread(st, out_slot);

          if (rc.code != OS_OK)
            {
              return rc;
            }
        }

      /* 2. Check cancellation and asynchronous HW/DMA errors */
      if (os_jpeg_backend_is_cancelled(&st->backend))
        {
          return jpeg_drv_res(OS_CANCELLED);
        }

      {
        os_result hw_err;
        bool done;
        bool out_empty;
        irqstate_t flags = up_irq_save();

        hw_err    = st->hw_err;
        done      = st->hw_done;
        out_empty = (st->out_fifo_count == 0u);
        up_irq_restore(flags);

        if (hw_err.code != OS_OK)
          {
            return hw_err;
          }

        if (done && out_empty)
          {
            break;
          }
      }

      /* 3. Refill any free MCU input slot in thread context */
      if (!st->in_stream_eof)
        {
          uint8_t k;
          for (k = 0u; k < 2u; k++)
            {
              bool is_free;
              irqstate_t flags = up_irq_save();

              is_free = (st->in_slot_state[k] == JPEG_SLOT_FREE);
              up_irq_restore(flags);

              if (is_free && !st->in_stream_eof)
                {
                  uint32_t filled = 0u;
                  rc = producer->fill_mcu_chunk(producer, st->in_buf[k],
                                                st->in_slot_cap, &filled);
                  if (rc.code != OS_OK)
                    {
                      return rc;
                    }
                  if (filled == 0u)
                    {
                      st->in_stream_eof = true;
                    }
                  else if ((filled & 31u) != 0u || filled > st->in_slot_cap)
                    {
                      return jpeg_drv_err(OS_INVALID_ARGUMENT,
                                          OS_JPEG_ERR_HW_ERROR);
                    }
                  jpeg_submit_in_slot_thread(st, k, filled);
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
                             OS_JPEG_ERR_HW_ERROR));
    }

  jpeg_clean_dirty_out_slots(st);
  OS_TRY(jpeg_quiesce_mdma_post_cplt(st));

  return jpeg_encode_trim_eoi(req->dst, req->dst_cap,
                              total_written, pad_overflow, pad_overflow_len,
                              out_len);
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
      !jpeg_addr_fits_u32(cpu_addr))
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

static os_result stm32h7_jpeg_probe(
    const os_device_desc *dev,
    const struct stm32h7_jpeg_driver_config *cfg)
{
  stm32h7_jpeg_state *st;
  const struct stm32h7_irq_config *irq_cfg;
  uint32_t cl_bytes;
  uint32_t req_align;
  uint64_t hz = 0u;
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

  if (cfg->instance != JPEG ||
      cfg->dma_master_id != STM32H7_MDMA_MASTER_ID ||
      cfg->in_mdma_channel >= STM32H7_MDMA_CHANNELS ||
      cfg->out_mdma_channel >= STM32H7_MDMA_CHANNELS ||
      cfg->in_mdma_channel == cfg->out_mdma_channel ||
      cfg->nvic_priority < 8u ||
      cfg->nvic_priority >= (1u << __NVIC_PRIO_BITS))
    {
      return jpeg_drv_res(OS_CONFIG_CONFLICT);
    }

  /* Verify DTB IRQ resource matches JPEG_IRQn and equal NVIC priority */
  irq_cfg = stm32h7_find_irq_config(dev, 0u);
  if (irq_cfg == NULL || irq_cfg->irqn != JPEG_IRQn ||
      irq_cfg->priority != cfg->nvic_priority)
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
      !jpeg_validate_staging_buf(cfg->bs_buf1,  cfg->bs_buf_bytes,  req_align))
    {
      return jpeg_drv_res(OS_CONFIG_CONFLICT);
    }

  st = (stm32h7_jpeg_state *)(uintptr_t)dev->drv_priv;
  memset(st, 0, sizeof(*st));
  st->dev                 = dev;
  st->cfg                 = cfg;
  st->hjpeg.Instance      = cfg->instance;
  st->irq_listener.on_irq = stm32h7_jpeg_isr;
  st->active_in_slot      = -1;
  st->active_out_slot     = -1;

  if (nxsem_init(&st->event_sem, 0, 0) != 0)
    {
      memset(st, 0, sizeof(*st));
      return jpeg_drv_res(OS_NO_MEMORY);
    }
  (void)nxsem_set_protocol(&st->event_sem, SEM_PRIO_NONE);
  st->sem_init = true;

  if (os_device_clock_rate_hz(dev, 0u, &hz).code != OS_OK || hz == 0u)
    {
      hz = (uint64_t)HAL_RCC_GetHCLKFreq();
    }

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
  st->backend.info.clock_hz                = (hz > (uint64_t)UINT32_MAX)
                                               ? UINT32_MAX
                                               : (uint32_t)hz;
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

OS_DRIVER_WITH_PRIV(stm32h7_jpeg_driver,
                    struct stm32h7_jpeg_driver_config,
                    stm32h7_jpeg_priv_storage,
                    stm32h7_jpeg_probe);
