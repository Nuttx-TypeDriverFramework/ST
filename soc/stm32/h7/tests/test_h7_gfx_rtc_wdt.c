/* STM32H7 Native v2 Wave 5 Host Regression Suite
 * Covers: JPEG (P0-1, P1-1, P2-1..3, P3-1, G1-P1-7, G1-P2-5, R2-P2-4),
 *         DMA2D (P2-1..2, P3-1), CRC (P3-1), IWDG (P2-1..2, P3-1),
 *         WWDG (P2-1..2, P3-1), plus delegates LTDC/RNG/RTC entry points.
 *
 * Self-contained with static/prefixed mock stubs so it compiles and links
 * cleanly alongside all existing test_h7_*.c TUs with zero symbol collisions.
 */
#define H7_MOCK_CUSTOM_LL_DMA2D 1
#define H7_MOCK_CUSTOM_LL_WWDG 1

#include "h7_test_common.h"

#include <nuttx/typed/backend/crc.h>
#include <nuttx/typed/backend/gfx2d.h>
#include <nuttx/typed/backend/jpeg.h>
#include <nuttx/typed/backend/wdt.h>
#include <nuttx/typed/crc.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/gfx2d.h>
#include <nuttx/typed/jpeg.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/surface.h>
#include <nuttx/typed/wdt.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_mdma.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Pre-include res helpers before host64 addr_fits override */
#include "stm32h7_res_helpers.h"

#define W5_ASSERT(cond) \
  do \
    { \
      if (!(cond)) \
        { \
          fprintf(stderr, "W5 FAIL: %s (%s:%d)\n", #cond, __FILE__, __LINE__); \
          exit(1); \
        } \
    } \
  while (0)

/* Host64 pointer helper: allow testing static buffers above 4 GB while still
 * checking non-zero len and no uintptr_t overflow.
 */
static bool w5_allow_host64_ptrs;

static bool w5_addr_fits_u32(uintptr_t addr, size_t len)
{
  if (w5_allow_host64_ptrs)
    {
      return len > 0u && addr <= UINTPTR_MAX - len;
    }

  return stm32h7_addr_fits_u32(addr, len);
}

/* =========================================================================
 * Part 1: JPEG Mock HAL + Real stm32h7_jpeg.c UUT
 * =========================================================================
 */

#define USE_HAL_JPEG_REGISTER_CALLBACKS 1U
#define JPEG_IRQn      ((IRQn_Type)121)
#define DMA2D_IRQn     ((IRQn_Type)90)
#define WWDG_IRQn      ((IRQn_Type)0)

#ifndef LL_AHB3_GRP1_PERIPH_JPGDEC
#  define LL_AHB3_GRP1_PERIPH_JPGDEC UINT32_C(0x00000020)
#endif
#ifndef LL_AHB3_GRP1_PERIPH_DMA2D
#  define LL_AHB3_GRP1_PERIPH_DMA2D  UINT32_C(0x00000010)
#endif

typedef struct
{
  volatile uint32_t SR;
  volatile uint32_t CR;
} JPEG_TypeDef;

static JPEG_TypeDef g_w5_jpeg_regs;
#define JPEG (&g_w5_jpeg_regs)

#define HAL_MDMA_STATE_RESET  0u
#define HAL_MDMA_STATE_READY  1u
#define HAL_MDMA_STATE_BUSY   2u
#define HAL_MDMA_STATE_ABORT  4u

#define MDMA_REQUEST_JPEG_INFIFO_TH     1u
#define MDMA_REQUEST_JPEG_OUTFIFO_TH    2u
#define MDMA_BUFFER_TRANSFER            0u
#define MDMA_PRIORITY_HIGH              1u
#define MDMA_PRIORITY_VERY_HIGH         2u
#define MDMA_LITTLE_ENDIANNESS_PRESERVE 0u
#define MDMA_SRC_INC_BYTE               1u
#define MDMA_DEST_INC_DISABLE           0u
#define MDMA_SRC_INC_DISABLE            0u
#define MDMA_DEST_INC_BYTE              1u
#define MDMA_SRC_DATASIZE_BYTE          0u
#define MDMA_DEST_DATASIZE_WORD         2u
#define MDMA_SRC_DATASIZE_WORD          2u
#define MDMA_DEST_DATASIZE_BYTE         0u
#define MDMA_DATAALIGN_PACKENABLE       1u
#define MDMA_SOURCE_BURST_16BEATS       16u
#define MDMA_DEST_BURST_8BEATS          8u
#define MDMA_SOURCE_BURST_8BEATS        8u
#define MDMA_DEST_BURST_16BEATS         16u

typedef struct w5_mdma_init
{
  uint32_t Request;
  uint32_t TransferTriggerMode;
  uint32_t Priority;
  uint32_t Endianness;
  uint32_t SourceInc;
  uint32_t DestinationInc;
  uint32_t SourceDataSize;
  uint32_t DestDataSize;
  uint32_t DataAlignment;
  uint32_t BufferTransferLength;
  uint32_t SourceBurst;
  uint32_t DestBurst;
  int32_t  SourceBlockAddressOffset;
  int32_t  DestBlockAddressOffset;
} w5_mdma_init_t;

typedef struct w5_mdma_handle
{
  MDMA_Channel_TypeDef *Instance;
  w5_mdma_init_t        Init;
  uint32_t              State;
  uint32_t              mock_flags;
  void                 *Parent;
} w5_mdma_handle;

#define JPEG_IT_IFT   UINT32_C(0x01)
#define JPEG_IT_IFNF  UINT32_C(0x02)
#define JPEG_IT_OFT   UINT32_C(0x04)
#define JPEG_IT_OFNE  UINT32_C(0x08)
#define JPEG_IT_EOC   UINT32_C(0x10)
#define JPEG_IT_HPD   UINT32_C(0x20)
#define JPEG_FLAG_EOCF UINT32_C(0x10)

#define JPEG_YCBCR_COLORSPACE     1u
#define JPEG_GRAYSCALE_COLORSPACE 0u
#define JPEG_420_SUBSAMPLING      1u
#define JPEG_422_SUBSAMPLING      2u
#define JPEG_444_SUBSAMPLING      0u
#define JPEG_PAUSE_RESUME_INPUT   1u
#define JPEG_PAUSE_RESUME_OUTPUT  2u
#define HAL_JPEG_ERROR_NONE       UINT32_C(0)
#define HAL_JPEG_ERROR_DMA        UINT32_C(0x10)
#define HAL_JPEG_DECODE_CPLT_CB_ID 0u
#define HAL_JPEG_ENCODE_CPLT_CB_ID 1u
#define HAL_JPEG_ERROR_CB_ID       2u

typedef struct
{
  uint32_t ColorSpace;
  uint32_t ChromaSubsampling;
  uint32_t ImageHeight;
  uint32_t ImageWidth;
  uint32_t ImageQuality;
} JPEG_ConfTypeDef;

typedef struct w5_jpeg_handle
{
  JPEG_TypeDef   *Instance;
  w5_mdma_handle *hdmain;
  w5_mdma_handle *hdmaout;
  uint32_t        Context;
  uint32_t        ErrorCode;
  uint32_t        State;
  void (*InfoReadyCallback)(struct w5_jpeg_handle *, JPEG_ConfTypeDef *);
  void (*GetDataCallback)(struct w5_jpeg_handle *, uint32_t);
  void (*DataReadyCallback)(struct w5_jpeg_handle *, uint8_t *, uint32_t);
  void (*DecodeCpltCallback)(struct w5_jpeg_handle *);
  void (*EncodeCpltCallback)(struct w5_jpeg_handle *);
  void (*ErrorCallback)(struct w5_jpeg_handle *);
} w5_jpeg_handle;

typedef void (*w5_mdma_pre_irq_cb)(w5_mdma_handle *h);

static struct
{
  uint32_t   cfg_in_calls;
  uint8_t   *last_in_ptr;
  uint32_t   last_in_len;
  uint32_t   cfg_in_null_calls;
  uint32_t   pause_in_calls;
  uint32_t   resume_in_calls;
  uint32_t   sync_clean_calls;
  uint32_t   sync_inv_calls;
  os_result  next_clean_rc;
  void     (*on_sync_clean)(uintptr_t addr, size_t len);
  void     (*on_irq_handler)(w5_jpeg_handle *h);
  os_result (*on_decode_dma)(w5_jpeg_handle *h, uint8_t *in, uint32_t in_len,
                             uint8_t *out, uint32_t out_len);
  os_result (*on_encode_dma)(w5_jpeg_handle *h, uint8_t *in, uint32_t in_len,
                             uint8_t *out, uint32_t out_len);
  uint8_t    captured_in[8192];
  size_t     captured_len;
  bool       cancelled;
} g_w5_jpeg;

static void w5_jpeg_mock_reset(void)
{
  memset(&g_w5_jpeg_regs, 0, sizeof(g_w5_jpeg_regs));
  memset(&g_w5_jpeg, 0, sizeof(g_w5_jpeg));
  g_w5_jpeg.next_clean_rc = OS_RESULT_OK;
}

static os_result w5_jpeg_dma_sync(uintptr_t addr, size_t len, os_dma_sync_op op)
{
  if (op == OS_DMA_SYNC_CLEAN)
    {
      g_w5_jpeg.sync_clean_calls++;
      if (g_w5_jpeg.next_clean_rc.code != OS_OK)
        {
          os_result rc = g_w5_jpeg.next_clean_rc;
          g_w5_jpeg.next_clean_rc = OS_RESULT_OK;
          return rc;
        }
      if (g_w5_jpeg.on_sync_clean != NULL)
        {
          g_w5_jpeg.on_sync_clean(addr, len);
        }
    }
  else
    {
      g_w5_jpeg.sync_inv_calls++;
    }
  return OS_RESULT_OK;
}

static os_result w5_jpeg_dma_resolve(uint8_t master_id, uintptr_t cpu_addr,
                                     size_t len, os_memory_access access,
                                     uintptr_t *out_bus)
{
  (void)master_id; (void)len; (void)access;
  *out_bus = cpu_addr;
  return OS_RESULT_OK;
}

static uint32_t w5_jpeg_cache_line_bytes(void) { return 32u; }
static bool w5_jpeg_is_cancelled(const os_jpeg_backend *b)
{
  (void)b;
  return g_w5_jpeg.cancelled;
}
static os_result w5_jpeg_register(const os_device_desc *d, os_jpeg_backend *b)
{
  (void)d; (void)b;
  return OS_RESULT_OK;
}

static os_result w5_mdma_claim(uint8_t ch, w5_mdma_handle *h,
                               w5_mdma_pre_irq_cb cb, uint8_t prio)
{
  (void)ch; (void)h; (void)cb; (void)prio;
  return OS_RESULT_OK;
}
static void w5_mdma_release(uint8_t ch, bool faulted)
{
  (void)ch; (void)faulted;
}
static MDMA_Channel_TypeDef *w5_mdma_ch_inst(uint8_t ch)
{
  return &g_mock_mdma_ch[ch & 15u];
}
static HAL_StatusTypeDef w5_mdma_init(w5_mdma_handle *h)
{
  h->State = HAL_MDMA_STATE_READY;
  return HAL_OK;
}
static HAL_StatusTypeDef w5_mdma_deinit(w5_mdma_handle *h)
{
  h->State = HAL_MDMA_STATE_RESET;
  return HAL_OK;
}
static uint32_t w5_mdma_get_state(const w5_mdma_handle *h) { return h->State; }

static HAL_StatusTypeDef w5_jpeg_init(w5_jpeg_handle *h) { h->State = 1u; return HAL_OK; }
static HAL_StatusTypeDef w5_jpeg_deinit(w5_jpeg_handle *h) { h->State = 0u; return HAL_OK; }
static HAL_StatusTypeDef w5_jpeg_abort(w5_jpeg_handle *h) { (void)h; return HAL_OK; }
static HAL_StatusTypeDef w5_jpeg_cfg_enc(w5_jpeg_handle *h, JPEG_ConfTypeDef *c)
{
  (void)h; (void)c; return HAL_OK;
}
static uint32_t w5_jpeg_get_err(const w5_jpeg_handle *h) { return h->ErrorCode; }
static void w5_jpeg_irq_handler(w5_jpeg_handle *h)
{
  if (g_w5_jpeg.on_irq_handler != NULL)
    {
      g_w5_jpeg.on_irq_handler(h);
    }
}
static void w5_jpeg_cfg_in_buf(w5_jpeg_handle *h, uint8_t *p, uint32_t len)
{
  (void)h;
  g_w5_jpeg.cfg_in_calls++;
  g_w5_jpeg.last_in_ptr = p;
  g_w5_jpeg.last_in_len = len;
  if (p == NULL || len == 0u)
    {
      g_w5_jpeg.cfg_in_null_calls++;
    }
  else if (g_w5_jpeg.captured_len + len <= sizeof(g_w5_jpeg.captured_in))
    {
      memcpy(g_w5_jpeg.captured_in + g_w5_jpeg.captured_len, p, len);
      g_w5_jpeg.captured_len += len;
    }
}
static void w5_jpeg_cfg_out_buf(w5_jpeg_handle *h, uint8_t *p, uint32_t len)
{
  (void)h; (void)p; (void)len;
}
static HAL_StatusTypeDef w5_jpeg_pause(w5_jpeg_handle *h, uint32_t dir)
{
  (void)h;
  if (dir == JPEG_PAUSE_RESUME_INPUT) { g_w5_jpeg.pause_in_calls++; }
  return HAL_OK;
}
static HAL_StatusTypeDef w5_jpeg_resume(w5_jpeg_handle *h, uint32_t dir)
{
  (void)h;
  if (dir == JPEG_PAUSE_RESUME_INPUT) { g_w5_jpeg.resume_in_calls++; }
  return HAL_OK;
}
static HAL_StatusTypeDef w5_jpeg_decode_dma(w5_jpeg_handle *h, uint8_t *in,
                                            uint32_t in_len, uint8_t *out,
                                            uint32_t out_len)
{
  if (g_w5_jpeg.on_decode_dma != NULL)
    {
      return g_w5_jpeg.on_decode_dma(h, in, in_len, out, out_len).code == OS_OK
               ? HAL_OK : HAL_ERROR;
    }
  return HAL_OK;
}
static HAL_StatusTypeDef w5_jpeg_encode_dma(w5_jpeg_handle *h, uint8_t *in,
                                            uint32_t in_len, uint8_t *out,
                                            uint32_t out_len)
{
  if (g_w5_jpeg.on_encode_dma != NULL)
    {
      return g_w5_jpeg.on_encode_dma(h, in, in_len, out, out_len).code == OS_OK
               ? HAL_OK : HAL_ERROR;
    }
  return HAL_OK;
}
static HAL_StatusTypeDef w5_jpeg_reg_info(w5_jpeg_handle *h,
    void (*cb)(w5_jpeg_handle *, JPEG_ConfTypeDef *))
{
  h->InfoReadyCallback = cb; return HAL_OK;
}
static HAL_StatusTypeDef w5_jpeg_reg_get(w5_jpeg_handle *h,
    void (*cb)(w5_jpeg_handle *, uint32_t))
{
  h->GetDataCallback = cb; return HAL_OK;
}
static HAL_StatusTypeDef w5_jpeg_reg_ready(w5_jpeg_handle *h,
    void (*cb)(w5_jpeg_handle *, uint8_t *, uint32_t))
{
  h->DataReadyCallback = cb; return HAL_OK;
}
static HAL_StatusTypeDef w5_jpeg_reg_cb(w5_jpeg_handle *h, uint32_t id,
    void (*cb)(w5_jpeg_handle *))
{
  if (id == HAL_JPEG_DECODE_CPLT_CB_ID) { h->DecodeCpltCallback = cb; }
  else if (id == HAL_JPEG_ENCODE_CPLT_CB_ID) { h->EncodeCpltCallback = cb; }
  else { h->ErrorCallback = cb; }
  return HAL_OK;
}

#define MDMA_HandleTypeDef                  w5_mdma_handle
#define JPEG_HandleTypeDef                  w5_jpeg_handle
#define __HAL_LINKDMA(h, f, d)              do { (h)->f = &(d); (d).Parent = (h); } while (0)
#define __HAL_MDMA_GET_FLAG(h, fl)          (((h)->mock_flags) & (fl))
#define __HAL_MDMA_CLEAR_FLAG(h, fl)        do { (h)->mock_flags &= ~(fl); } while (0)
#define __HAL_MDMA_DISABLE_IT(h, it)        ((void)(h), (void)(it))
#define __HAL_JPEG_GET_FLAG(h, fl)          (((h)->Instance->SR) & (fl))
#define __HAL_JPEG_DISABLE_IT(h, it)        ((void)(h), (void)(it))
#define __HAL_JPEG_RESET_HANDLE_STATE(h)    do { (h)->State = 0u; } while (0)
#define HAL_MDMA_Init                       w5_mdma_init
#define HAL_MDMA_DeInit                     w5_mdma_deinit
#define HAL_MDMA_GetState                   w5_mdma_get_state
#define HAL_NVIC_ClearPendingIRQ(irqn)      ((void)(irqn))
#define HAL_JPEG_Init                       w5_jpeg_init
#define HAL_JPEG_DeInit                     w5_jpeg_deinit
#define HAL_JPEG_Abort                      w5_jpeg_abort
#define HAL_JPEG_ConfigEncoding             w5_jpeg_cfg_enc
#define HAL_JPEG_GetError                   w5_jpeg_get_err
#define HAL_JPEG_IRQHandler                 w5_jpeg_irq_handler
#define HAL_JPEG_ConfigInputBuffer          w5_jpeg_cfg_in_buf
#define HAL_JPEG_ConfigOutputBuffer         w5_jpeg_cfg_out_buf
#define HAL_JPEG_Pause                      w5_jpeg_pause
#define HAL_JPEG_Resume                     w5_jpeg_resume
#define HAL_JPEG_Decode_DMA                 w5_jpeg_decode_dma
#define HAL_JPEG_Encode_DMA                 w5_jpeg_encode_dma
#define HAL_JPEG_RegisterInfoReadyCallback  w5_jpeg_reg_info
#define HAL_JPEG_RegisterGetDataCallback    w5_jpeg_reg_get
#define HAL_JPEG_RegisterDataReadyCallback  w5_jpeg_reg_ready
#define HAL_JPEG_RegisterCallback           w5_jpeg_reg_cb
#define stm32h7_mdma_claim                  w5_mdma_claim
#define stm32h7_mdma_release                w5_mdma_release
#define stm32h7_mdma_channel_instance       w5_mdma_ch_inst
#define os_dma_sync_range                   w5_jpeg_dma_sync
#define os_dma_resolve_range                w5_jpeg_dma_resolve
#define os_dma_cache_line_bytes             w5_jpeg_cache_line_bytes
#define os_jpeg_backend_is_cancelled        w5_jpeg_is_cancelled
#define os_jpeg_register_device             w5_jpeg_register
#define stm32h7_addr_fits_u32               w5_addr_fits_u32
#define stm32h7_jpeg_driver                 w5_stm32h7_jpeg_driver
#define nxsem_set_protocol(s, p)            h7_test_record_sem_protocol((s), (p))

#include <stm32h7_jpeg.c>

#undef nxsem_set_protocol
#undef stm32h7_jpeg_driver
#undef stm32h7_addr_fits_u32
#undef os_jpeg_register_device
#undef os_jpeg_backend_is_cancelled
#undef os_dma_cache_line_bytes
#undef os_dma_resolve_range
#undef os_dma_sync_range
#undef stm32h7_mdma_channel_instance
#undef stm32h7_mdma_release
#undef stm32h7_mdma_claim
#undef HAL_JPEG_RegisterCallback
#undef HAL_JPEG_RegisterDataReadyCallback
#undef HAL_JPEG_RegisterGetDataCallback
#undef HAL_JPEG_RegisterInfoReadyCallback
#undef HAL_JPEG_Encode_DMA
#undef HAL_JPEG_Decode_DMA
#undef HAL_JPEG_Resume
#undef HAL_JPEG_Pause
#undef HAL_JPEG_ConfigOutputBuffer
#undef HAL_JPEG_ConfigInputBuffer
#undef HAL_JPEG_IRQHandler
#undef HAL_JPEG_GetError
#undef HAL_JPEG_ConfigEncoding
#undef HAL_JPEG_Abort
#undef HAL_JPEG_DeInit
#undef HAL_JPEG_Init
#undef HAL_NVIC_ClearPendingIRQ
#undef HAL_MDMA_GetState
#undef HAL_MDMA_DeInit
#undef HAL_MDMA_Init
#undef __HAL_JPEG_RESET_HANDLE_STATE
#undef __HAL_JPEG_DISABLE_IT
#undef __HAL_JPEG_GET_FLAG
#undef __HAL_MDMA_DISABLE_IT
#undef __HAL_MDMA_CLEAR_FLAG
#undef __HAL_MDMA_GET_FLAG
#undef __HAL_LINKDMA
#undef JPEG_HandleTypeDef
#undef MDMA_HandleTypeDef

static stm32h7_jpeg_state *g_w5_race_st;
static bool                g_w5_race_fired;

static void w5_fire_get_data_mid_clean(uintptr_t addr, size_t len)
{
  (void)addr;
  (void)len;
  if (!g_w5_race_fired && g_w5_race_st != NULL)
    {
      g_w5_race_fired = true;
      /* Slot 0 just finished in HW while thread is cleaning final EOI in slot 1!
       * BEFORE JPEG-P0-1 fix: in_stream_eof was already true -> ISR called
       * ConfigInputBuffer(NULL, 0) + in_eof_fed = true, DROPPING final EOI!
       * AFTER JPEG-P0-1 fix: in_stream_eof is still false -> ISR pauses HW!
       */
      W5_ASSERT(!g_w5_race_st->in_stream_eof);
      stm32h7_jpeg_on_get_data(&g_w5_race_st->hjpeg, 1024u);
      W5_ASSERT(g_w5_race_st->in.paused);
      W5_ASSERT(!g_w5_race_st->in_eof_fed);
    }
}

static void w5_isr_hpdf_then_eocf(w5_jpeg_handle *h)
{
  JPEG_ConfTypeDef info;
  info.ImageWidth        = 16u;
  info.ImageHeight       = 16u;
  info.ColorSpace        = JPEG_YCBCR_COLORSPACE;
  info.ChromaSubsampling = JPEG_420_SUBSAMPLING;
  info.ImageQuality      = 0u;
  /* Simulate EOCF asserting mid-ISR during HPDF before InfoReady returns */
  h->Instance->SR |= JPEG_FLAG_EOCF;
  h->hdmaout->State = HAL_MDMA_STATE_READY;
  h->InfoReadyCallback(h, &info);
}

typedef struct w5_enc_prod
{
  os_jpeg_mcu_producer base;
  uint32_t             call_idx;
  uint32_t             unaligned_call;
  uint32_t             unaligned_len;
} w5_enc_prod;

static os_result w5_enc_fill_mcu(os_jpeg_mcu_producer *base, uint8_t *dst,
                                 uint32_t cap, uint32_t *out_len)
{
  w5_enc_prod *p = OS_CONTAINER_OF(base, w5_enc_prod, base);
  uint32_t target = (p->unaligned_call != 0u) ? p->unaligned_call : 2u;
  (void)cap;
  p->call_idx++;
  if (p->call_idx == target && p->unaligned_len != 0u)
    {
      *out_len = p->unaligned_len; /* Intentional non-multiple of 32 */
      return OS_RESULT_OK;
    }
  if (p->call_idx == 1u)
    {
      memset(dst, 0x11, 64u);
      *out_len = 64u;
      return OS_RESULT_OK;
    }
  *out_len = 0u;
  return OS_RESULT_OK;
}

static os_result w5_dec_consume_dummy(os_jpeg_mcu_consumer *c,
                                      const uint8_t *buf, uint32_t len)
{
  (void)c; (void)buf; (void)len;
  return OS_RESULT_OK;
}

static void w5_isr_data_ready_eocf0(w5_jpeg_handle *h)
{
  /* Simulate JPEG_DMA_EndProcess firing DataReadyCallback inside JPEG_IRQn
   * even when EOCF is cleared before callback runs (v3 in_jpeg_isr latch).
   */
  h->DataReadyCallback(h, h->hdmaout != NULL ? (uint8_t *)(uintptr_t)g_w5_race_st->out.buf[0] : NULL, 64u);
}

static void test_w5_jpeg_regressions(void)
{
  static _Alignas(32) uint8_t mcu0[1536];
  static _Alignas(32) uint8_t mcu1[1536];
  static _Alignas(32) uint8_t bs0[1024];
  static _Alignas(32) uint8_t bs1[1024];
  static _Alignas(32) uint8_t big_pool[8192];
  static stm32h7_jpeg_priv_storage priv_buf;
  static os_jpeg_family_config_t fam_cfg;
  static struct stm32h7_jpeg_driver_config hw_cfg;
  static struct stm32h7_irq_config irq_cfg;
  static os_resource res_list[1];
  static os_device_desc dev;
  static uint8_t src_buf[2500];
  static uint8_t enc_dst[256];
  stm32h7_jpeg_state *st;
  os_jpeg_decode_mcu_req dreq;
  os_jpeg_mcu_consumer dcons;
  os_jpeg_encode_mcu_req ereq;
  w5_enc_prod prod;
  size_t enc_out = 0u;
  uint8_t *first_ptr = NULL;
  uint32_t first_len = 0u;
  bool eof = false;
  uint32_t filled;
  os_result rc;
  size_t i;

  w5_allow_host64_ptrs = true;
  h7_mock_env_reset();
  w5_jpeg_mock_reset();
  memset(&priv_buf, 0, sizeof(priv_buf));
  memset(&fam_cfg, 0, sizeof(fam_cfg));
  memset(&hw_cfg, 0, sizeof(hw_cfg));
  memset(&irq_cfg, 0, sizeof(irq_cfg));
  memset(&dev, 0, sizeof(dev));

  irq_cfg.irqn     = JPEG_IRQn;
  irq_cfg.priority = 11u;
  res_list[0].kind        = OS_RESOURCE_IRQ;
  res_list[0].config      = (const uint8_t *)&irq_cfg;
  res_list[0].config_size = (uint32_t)sizeof(irq_cfg);

  hw_cfg.instance         = JPEG;
  hw_cfg.mcu_buf0         = mcu0;
  hw_cfg.mcu_buf1         = mcu1;
  hw_cfg.bs_buf0          = bs0;
  hw_cfg.bs_buf1          = bs1;
  hw_cfg.dma_master_id    = STM32H7_MDMA_MASTER_ID;
  hw_cfg.mcu_buf_bytes    = 1536u;
  hw_cfg.bs_buf_bytes     = 1024u;
  hw_cfg.in_mdma_channel  = 0u;
  hw_cfg.out_mdma_channel = 1u;
  hw_cfg.nvic_priority    = 11u;

  dev.name           = "jpeg0";
  dev.family         = OS_FAMILY_JPEG;
  dev.family_config  = (uint8_t *)&fam_cfg;
  dev.hw_config      = (uint8_t *)&hw_cfg;
  dev.drv_priv       = (uintptr_t)&priv_buf;
  dev.resources      = res_list;
  dev.resource_count = 1u;

  /* JPEG-P1-1: test ALL 6 pairwise overlaps rejected with OS_CONFIG_CONFLICT */
  for (i = 0u; i < 6u; i++)
    {
      struct stm32h7_jpeg_driver_config bad = hw_cfg;
      bad.mcu_buf0 = &big_pool[0];
      bad.mcu_buf1 = &big_pool[1536];
      bad.bs_buf0  = &big_pool[3072];
      bad.bs_buf1  = &big_pool[4096];
      if (i == 0u)      { bad.mcu_buf1 = &big_pool[1504]; } /* mcu0 x mcu1 */
      else if (i == 1u) { bad.bs_buf0  = &big_pool[1504]; } /* mcu0 x bs0 */
      else if (i == 2u) { bad.bs_buf1  = &big_pool[1504]; } /* mcu0 x bs1 */
      else if (i == 3u) { bad.bs_buf0  = &big_pool[3040]; } /* mcu1 x bs0 */
      else if (i == 4u) { bad.bs_buf1  = &big_pool[3040]; } /* mcu1 x bs1 */
      else              { bad.bs_buf1  = &big_pool[4064]; } /* bs0  x bs1 */
      rc = stm32h7_jpeg_probe(&dev, &bad);
      W5_ASSERT(rc.code == OS_CONFIG_CONFLICT);
    }

  /* Adjacent non-overlapping 4 buffers MUST pass probe */
  hw_cfg.mcu_buf0 = &big_pool[0];
  hw_cfg.mcu_buf1 = &big_pool[1536];
  hw_cfg.bs_buf0  = &big_pool[3072];
  hw_cfg.bs_buf1  = &big_pool[4096];
  rc = stm32h7_jpeg_probe(&dev, &hw_cfg);
  W5_ASSERT(rc.code == OS_OK);
  st = (stm32h7_jpeg_state *)(uintptr_t)dev.drv_priv;

  /* JPEG-P3-1: !clock_enabled returns OS_UNAVAILABLE (not OS_IO_ERROR) */
  memset(&dreq, 0, sizeof(dreq));
  dreq.src     = src_buf;
  dreq.src_len = 64u;
  dreq.width   = 16u;
  dreq.height  = 16u;
  dreq.chroma  = OS_JPEG_CHROMA_420;
  dcons.on_mcu_chunk = w5_dec_consume_dummy;
  rc = stm32h7_jpeg_decode_mcu(&st->backend, &dreq, &dcons, OS_DEADLINE_INFINITE);
  W5_ASSERT(rc.code == OS_UNAVAILABLE);

  W5_ASSERT(stm32h7_jpeg_session_open(&st->backend).code == OS_OK);

  /* JPEG-P2-1: inject_dht && sos_offset > src_len rejected */
  dreq.inject_dht = true;
  dreq.sos_offset = 65u;
  rc = stm32h7_jpeg_decode_mcu(&st->backend, &dreq, &dcons, OS_DEADLINE_INFINITE);
  W5_ASSERT(rc.code == OS_INVALID_ARGUMENT);

  /* JPEG-P2-1: zero-copy req->src os_dma_sync_range error propagated */
  w5_jpeg_mock_reset();
  dreq.inject_dht         = false;
  dreq.sos_offset         = 0u;
  dreq.src_len            = 128u;
  g_w5_jpeg.next_clean_rc = (os_result){ OS_IO_ERROR, OS_DOMAIN_PLATFORM, 0u, 0u };
  jpeg_reset_job_state(st, true);
  st->dec.src     = src_buf;
  st->dec.src_len = dreq.src_len;
  rc = jpeg_prime_decode_input(st, &dreq, &first_ptr, &first_len);
  W5_ASSERT(rc.code == OS_IO_ERROR);

  /* JPEG-P0-1 + G1-P1-7: small staged JPEG (<= 1024 B and <= 2048 B) priming
   * propagates eof0 || eof1 AFTER CLEAN OK!
   */
  w5_jpeg_mock_reset();
  memset(src_buf, 0xAB, sizeof(src_buf));
  src_buf[198] = 0xFFu;
  src_buf[199] = 0xD9u;
  dreq.inject_dht = true;
  dreq.sos_offset = 100u;
  dreq.src_len    = 200u; /* 200 + 420 DHT = 620 B <= 1024 B (fits slot 0) */
  jpeg_reset_job_state(st, true);
  st->dec.src        = src_buf;
  st->dec.src_len    = dreq.src_len;
  st->dec.sos_offset = dreq.sos_offset;
  st->dec.inject_dht = true;
  rc = jpeg_prime_decode_input(st, &dreq, &first_ptr, &first_len);
  W5_ASSERT(rc.code == OS_OK);
  W5_ASSERT(first_len == 640u); /* 620 padded to 32 B */
  W5_ASSERT(st->in_stream_eof); /* eof0 propagated! */

  /* Fits across slot 0 + slot 1 (1200 + 420 = 1620 B <= 2048 B) */
  dreq.src_len = 1200u;
  jpeg_reset_job_state(st, true);
  st->dec.src        = src_buf;
  st->dec.src_len    = dreq.src_len;
  st->dec.sos_offset = dreq.sos_offset;
  st->dec.inject_dht = true;
  rc = jpeg_prime_decode_input(st, &dreq, &first_ptr, &first_len);
  W5_ASSERT(rc.code == OS_OK);
  W5_ASSERT(first_len == 1024u);
  W5_ASSERT(st->in.state[1] == JPEG_SLOT_READY);
  W5_ASSERT(st->in_stream_eof); /* eof1 propagated! */

  /* JPEG-P0-1: mid-CLEAN ISR race MUST pause instead of feeding premature EOF,
   * and final EOI chunk is delivered atomically upon resume!
   */
  w5_jpeg_mock_reset();
  memset(src_buf, 0x55, sizeof(src_buf));
  src_buf[2098] = 0xFFu;
  src_buf[2099] = 0xD9u;
  dreq.inject_dht = true;
  dreq.sos_offset = 100u;
  dreq.src_len    = 2100u; /* 2100 + 420 = 2520 B -> slot0(1024), slot1(1024), tail(472->480) */
  jpeg_reset_job_state(st, true);
  st->dec.src        = src_buf;
  st->dec.src_len    = dreq.src_len;
  st->dec.sos_offset = dreq.sos_offset;
  st->dec.inject_dht = true;
  W5_ASSERT(jpeg_prime_decode_input(st, &dreq, &first_ptr, &first_len).code == OS_OK);
  W5_ASSERT(!st->in_stream_eof);

  /* HW consumes slot 0 -> transitions slot 1 into HW, slot 0 becomes FREE */
  stm32h7_jpeg_on_get_data(&st->hjpeg, 1024u);
  W5_ASSERT(st->in.state[0] == JPEG_SLOT_FREE);
  W5_ASSERT(st->in.active_slot == 1);

  /* Thread fills final EOI chunk into slot 0: must NOT mutate in_stream_eof yet */
  filled = jpeg_fill_staged_decode_input(st, 0u, &eof);
  W5_ASSERT(filled == 480u); /* 472 padded to 32 B */
  W5_ASSERT(eof);
  W5_ASSERT(!st->in_stream_eof);
  W5_ASSERT(st->in.buf[0][470] == 0xFFu && st->in.buf[0][471] == 0xD9u);

  /* Inject on_get_data ISR right inside os_dma_sync_range(CLEAN)! */
  g_w5_race_st            = st;
  g_w5_race_fired         = false;
  g_w5_jpeg.on_sync_clean = w5_fire_get_data_mid_clean;
  rc = jpeg_submit_in_slot_thread(st, 0u, filled, eof);
  W5_ASSERT(rc.code == OS_OK);
  W5_ASSERT(g_w5_race_fired);
  W5_ASSERT(st->in_stream_eof);
  W5_ASSERT(!st->in.paused);
  W5_ASSERT(st->in.active_slot == 0);
  W5_ASSERT(g_w5_jpeg.resume_in_calls == 1u);
  W5_ASSERT(g_w5_jpeg.last_in_ptr == st->in.buf[0]);
  W5_ASSERT(g_w5_jpeg.last_in_len == 480u);

  /* Next on_get_data after final slot 0 finishes now feeds EOF cleanly */
  stm32h7_jpeg_on_get_data(&st->hjpeg, 480u);
  W5_ASSERT(st->in_eof_fed);

  /* R2-P2-4: len == 0u with reached_eof == true NEVER enters JPEG_SLOT_READY */
  w5_jpeg_mock_reset();
  jpeg_reset_job_state(st, false);
  st->in.paused = false;
  rc = jpeg_submit_in_slot_thread(st, 1u, 0u, true);
  W5_ASSERT(rc.code == OS_OK);
  W5_ASSERT(st->in.state[1] == JPEG_SLOT_FREE);
  W5_ASSERT(st->in_stream_eof);
  W5_ASSERT(!st->in_eof_fed);

  /* When paused + len == 0u + reached_eof == true -> clears paused & sets eof_fed */
  st->in.paused  = true;
  st->in_eof_fed = false;
  rc = jpeg_submit_in_slot_thread(st, 1u, 0u, true);
  W5_ASSERT(rc.code == OS_OK);
  W5_ASSERT(st->in.state[1] == JPEG_SLOT_FREE);
  W5_ASSERT(!st->in.paused);
  W5_ASSERT(st->in_eof_fed);

  /* sync_range CLEAN failure MUST NOT publish in_stream_eof */
  w5_jpeg_mock_reset();
  jpeg_reset_job_state(st, true);
  g_w5_jpeg.next_clean_rc = (os_result){ OS_IO_ERROR, OS_DOMAIN_PLATFORM, 0u, 0u };
  rc = jpeg_submit_in_slot_thread(st, 0u, 64u, true);
  W5_ASSERT(rc.code == OS_IO_ERROR);
  W5_ASSERT(!st->in_stream_eof);
  W5_ASSERT(st->in.state[0] == JPEG_SLOT_FREE);

  /* G1-P1-7 encode_mcu parity: rejects (filled & 31u) != 0u with OS_INVALID_ARGUMENT */
  memset(&ereq, 0, sizeof(ereq));
  ereq.dst     = enc_dst;
  ereq.dst_cap = sizeof(enc_dst);
  ereq.width   = 16u;
  ereq.height  = 16u;
  ereq.quality = 80u;
  ereq.chroma  = OS_JPEG_CHROMA_420;
  memset(&prod, 0, sizeof(prod));
  prod.base.fill_mcu_chunk = w5_enc_fill_mcu;
  prod.unaligned_len       = 45u;
  rc = stm32h7_jpeg_encode_mcu(&st->backend, &ereq, &prod.base,
                               &enc_out, OS_DEADLINE_MS(200u));
  W5_ASSERT(rc.code == OS_INVALID_ARGUMENT);

  /* R1-JPEG-P3-2: unaligned slot 0 encode chunk (len0 = 45u) also rejected */
  memset(&prod, 0, sizeof(prod));
  prod.base.fill_mcu_chunk = w5_enc_fill_mcu;
  prod.unaligned_call      = 1u;
  prod.unaligned_len       = 45u;
  rc = stm32h7_jpeg_encode_mcu(&st->backend, &ereq, &prod.base,
                               &enc_out, OS_DEADLINE_MS(200u));
  W5_ASSERT(rc.code == OS_INVALID_ARGUMENT);

  /* v3 JPEG WBWA: idle output-slot (HAL_MDMA_STATE_READY, active_slot=0, EOCF=0)
   * pre-invalidates slot 0 ungated by ending_dma, while HAL_MDMA_STATE_BUSY skips.
   */
  w5_jpeg_mock_reset();
  jpeg_reset_job_state(st, true);
  g_w5_jpeg.sync_inv_calls = 0u;
  st->out.active_slot      = 0;
  st->hmdma_out.State      = HAL_MDMA_STATE_READY;
  stm32h7_jpeg_isr(&st->irq_listener);
  W5_ASSERT(!st->ending_dma);
  W5_ASSERT(st->outq.skip_post_inv[0]);
  W5_ASSERT(g_w5_jpeg.sync_inv_calls == 1u);

  /* Busy output MDMA channel (HAL_MDMA_STATE_BUSY, EOCF=0) must NOT pre-invalidate */
  w5_jpeg_mock_reset();
  jpeg_reset_job_state(st, true);
  g_w5_jpeg.sync_inv_calls = 0u;
  st->out.active_slot      = 0;
  st->hmdma_out.State      = HAL_MDMA_STATE_BUSY;
  stm32h7_jpeg_isr(&st->irq_listener);
  W5_ASSERT(!st->ending_dma);
  W5_ASSERT(!st->outq.skip_post_inv[0]);
  W5_ASSERT(g_w5_jpeg.sync_inv_calls == 0u);

  /* v3 in_jpeg_isr latch: DataReady inside HAL_JPEG_IRQHandler with EOCF=0
   * latches ending_dma and marks slot cpu_dirty + skip_post_inv.
   */
  w5_jpeg_mock_reset();
  jpeg_reset_job_state(st, true);
  g_w5_race_st             = st;
  st->out.active_slot      = 0;
  st->out.state[0]         = JPEG_SLOT_HW;
  st->hmdma_out.State      = HAL_MDMA_STATE_BUSY;
  g_w5_jpeg.on_irq_handler = w5_isr_data_ready_eocf0;
  stm32h7_jpeg_isr(&st->irq_listener);
  W5_ASSERT(!st->in_jpeg_isr);
  W5_ASSERT(st->ending_dma);
  W5_ASSERT(st->outq.skip_post_inv[0]);
  W5_ASSERT(st->outq.cpu_dirty[0]);

  /* v3 in_resume_out latch: DataReady while in_resume_out==true latches ending_dma */
  w5_jpeg_mock_reset();
  jpeg_reset_job_state(st, true);
  st->out.state[0]  = JPEG_SLOT_HW;
  st->in_resume_out = true;
  stm32h7_jpeg_on_data_ready(&st->hjpeg, st->out.buf[0], 64u);
  st->in_resume_out = false;
  W5_ASSERT(st->ending_dma);
  W5_ASSERT(st->outq.skip_post_inv[0]);
  W5_ASSERT(st->outq.cpu_dirty[0]);

  /* JPEG-P2-1 / G1-P2-5: mid-ISR HPDF -> EOCF invalidates idle output slot ONCE */
  w5_jpeg_mock_reset();
  jpeg_reset_job_state(st, true);
  g_w5_jpeg.sync_inv_calls = 0u;
  st->exp_width            = 16u;
  st->exp_height           = 16u;
  st->exp_color_space      = JPEG_YCBCR_COLORSPACE;
  st->exp_chroma           = JPEG_420_SUBSAMPLING;
  st->out.active_slot      = 0;
  st->hmdma_out.State      = HAL_MDMA_STATE_BUSY; /* Busy at ISR entry */
  g_w5_jpeg.on_irq_handler = w5_isr_hpdf_then_eocf;
  stm32h7_jpeg_isr(&st->irq_listener);
  W5_ASSERT(st->ending_dma);
  W5_ASSERT(st->outq.skip_post_inv[0]);
  W5_ASSERT(g_w5_jpeg.sync_inv_calls == 1u);
  /* Second ISR entry must NOT double-invalidate */
  stm32h7_jpeg_isr(&st->irq_listener);
  W5_ASSERT(g_w5_jpeg.sync_inv_calls == 1u);

  stm32h7_jpeg_session_close(&st->backend);
  nxsem_destroy(&st->event_sem);
  w5_allow_host64_ptrs = false;
}

/* =========================================================================
 * Part 2: DMA2D Mock HAL + Real stm32h7_dma2d.c UUT
 * =========================================================================
 */

typedef struct
{
  volatile uint32_t LOM;
  volatile uint32_t MODE;
  volatile uint32_t OOR;
} DMA2D_TypeDef;

static DMA2D_TypeDef g_w5_dma2d_regs;
#define DMA2D (&g_w5_dma2d_regs)

#define LL_DMA2D_LINE_OFFSET_BYTES             UINT32_C(1)
#define LL_DMA2D_MODE_M2M_BLEND_FIXED_COLOR_FG UINT32_C(5)
#define LL_DMA2D_GetLineOffsetMode(i)          ((i)->LOM)
#define LL_DMA2D_GetMode(i)                    ((i)->MODE)
#define LL_DMA2D_GetLineOffset(i)              ((i)->OOR)

#define DMA2D_FLAG_TC   UINT32_C(0x02)
#define DMA2D_FLAG_TE   UINT32_C(0x01)
#define DMA2D_FLAG_CE   UINT32_C(0x20)
#define DMA2D_FLAG_CTC  UINT32_C(0x10)
#define DMA2D_FLAG_CAE  UINT32_C(0x08)
#define DMA2D_FLAG_TW   UINT32_C(0x04)
#define DMA2D_IT_TC     DMA2D_FLAG_TC
#define DMA2D_IT_TE     DMA2D_FLAG_TE
#define DMA2D_IT_CE     DMA2D_FLAG_CE

#define DMA2D_OUTPUT_ARGB8888  0u
#define DMA2D_OUTPUT_RGB888    1u
#define DMA2D_OUTPUT_RGB565    2u
#define DMA2D_OUTPUT_ARGB1555  3u
#define DMA2D_OUTPUT_ARGB4444  4u
#define DMA2D_INPUT_ARGB8888   0u
#define DMA2D_INPUT_RGB888     1u
#define DMA2D_INPUT_RGB565     2u
#define DMA2D_INPUT_ARGB1555   3u
#define DMA2D_INPUT_ARGB4444   4u
#define DMA2D_INPUT_A8         9u

#define DMA2D_M2M              0u
#define DMA2D_M2M_PFC          1u
#define DMA2D_M2M_BLEND        2u
#define DMA2D_R2M              3u
#define DMA2D_M2M_BLEND_FG     4u
#define DMA2D_M2M_BLEND_BG     5u
#define DMA2D_RB_REGULAR       0u
#define DMA2D_RB_SWAP          1u
#define DMA2D_REGULAR_ALPHA    0u
#define DMA2D_BYTES_REGULAR    0u
#define DMA2D_LOM_BYTES        1u
#define DMA2D_NO_MODIF_ALPHA   0u
#define DMA2D_REPLACE_ALPHA    1u
#define DMA2D_COMBINE_ALPHA    2u
#define DMA2D_NO_CSS           0u
#define DMA2D_BACKGROUND_LAYER 0u
#define DMA2D_FOREGROUND_LAYER 1u
#define HAL_DMA2D_ERROR_TE     UINT32_C(0x01)
#define HAL_DMA2D_ERROR_CE     UINT32_C(0x02)

typedef struct
{
  uint32_t Mode;
  uint32_t ColorMode;
  uint32_t OutputOffset;
  uint32_t AlphaInverted;
  uint32_t RedBlueSwap;
  uint32_t BytesSwap;
  uint32_t LineOffsetMode;
} DMA2D_InitTypeDef;

typedef struct
{
  uint32_t InputOffset;
  uint32_t InputColorMode;
  uint32_t AlphaMode;
  uint32_t InputAlpha;
  uint32_t AlphaInverted;
  uint32_t RedBlueSwap;
  uint32_t ChromaSubSampling;
} DMA2D_LayerCfgTypeDef;

typedef struct w5_dma2d_handle
{
  DMA2D_TypeDef         *Instance;
  DMA2D_InitTypeDef      Init;
  DMA2D_LayerCfgTypeDef  LayerCfg[2];
  void                 (*XferCpltCallback)(struct w5_dma2d_handle *);
  void                 (*XferErrorCallback)(struct w5_dma2d_handle *);
  uint32_t               ErrorCode;
  uint32_t               State;
} DMA2D_HandleTypeDef;

static HAL_StatusTypeDef g_w5_dma2d_init_rc = HAL_OK;

static HAL_StatusTypeDef w5_dma2d_init(DMA2D_HandleTypeDef *h)
{
  if (g_w5_dma2d_init_rc != HAL_OK)
    {
      return g_w5_dma2d_init_rc;
    }
  h->Instance->LOM  = LL_DMA2D_LINE_OFFSET_BYTES;
  h->Instance->MODE = LL_DMA2D_MODE_M2M_BLEND_FIXED_COLOR_FG;
  h->Instance->OOR  = h->Init.OutputOffset;
  return HAL_OK;
}
static HAL_StatusTypeDef w5_dma2d_deinit(DMA2D_HandleTypeDef *h) { (void)h; return HAL_OK; }
static HAL_StatusTypeDef w5_dma2d_cfg_layer(DMA2D_HandleTypeDef *h, uint32_t l) { (void)h; (void)l; return HAL_OK; }
static HAL_StatusTypeDef w5_dma2d_cfg_dt(DMA2D_HandleTypeDef *h, uint32_t d) { (void)h; (void)d; return HAL_OK; }
static HAL_StatusTypeDef w5_dma2d_en_dt(DMA2D_HandleTypeDef *h) { (void)h; return HAL_OK; }
static HAL_StatusTypeDef w5_dma2d_dis_dt(DMA2D_HandleTypeDef *h) { (void)h; return HAL_OK; }
static HAL_StatusTypeDef w5_dma2d_start_it(DMA2D_HandleTypeDef *h, uint32_t s, uint32_t d, uint32_t w, uint32_t ht)
{
  (void)h; (void)s; (void)d; (void)w; (void)ht; return HAL_OK;
}
static HAL_StatusTypeDef w5_dma2d_blend_it(DMA2D_HandleTypeDef *h, uint32_t s1, uint32_t s2, uint32_t d, uint32_t w, uint32_t ht)
{
  (void)h; (void)s1; (void)s2; (void)d; (void)w; (void)ht; return HAL_OK;
}
static HAL_StatusTypeDef w5_dma2d_abort(DMA2D_HandleTypeDef *h) { (void)h; return HAL_OK; }
static void w5_dma2d_irq_handler(DMA2D_HandleTypeDef *h) { (void)h; }
static uint32_t w5_dma2d_get_err(const DMA2D_HandleTypeDef *h) { return h->ErrorCode; }
static os_result w5_gfx2d_register(const os_device_desc *d, os_gfx2d_backend *b) { (void)d; (void)b; return OS_RESULT_OK; }
static void w5_gfx2d_on_done(os_gfx2d_backend *b, os_result s) { (void)b; (void)s; }

#define __HAL_DMA2D_RESET_HANDLE_STATE(h) do { (h)->State = 0u; } while (0)
#define __HAL_DMA2D_CLEAR_FLAG(h, fl)     ((void)(h), (void)(fl))
#define __HAL_DMA2D_DISABLE_IT(h, it)     ((void)(h), (void)(it))
#define HAL_DMA2D_Init                    w5_dma2d_init
#define HAL_DMA2D_DeInit                  w5_dma2d_deinit
#define HAL_DMA2D_ConfigLayer             w5_dma2d_cfg_layer
#define HAL_DMA2D_ConfigDeadTime          w5_dma2d_cfg_dt
#define HAL_DMA2D_EnableDeadTime          w5_dma2d_en_dt
#define HAL_DMA2D_DisableDeadTime         w5_dma2d_dis_dt
#define HAL_DMA2D_Start_IT                w5_dma2d_start_it
#define HAL_DMA2D_BlendingStart_IT        w5_dma2d_blend_it
#define HAL_DMA2D_Abort                   w5_dma2d_abort
#define HAL_DMA2D_IRQHandler              w5_dma2d_irq_handler
#define HAL_DMA2D_GetError                w5_dma2d_get_err
#define os_gfx2d_register_device          w5_gfx2d_register
#define os_gfx2d_backend_on_done          w5_gfx2d_on_done
#define stm32h7_dma2d_driver              w5_stm32h7_dma2d_driver

#include <stm32h7_dma2d.c>

#undef stm32h7_dma2d_driver
#undef os_gfx2d_backend_on_done
#undef os_gfx2d_register_device
#undef HAL_DMA2D_GetError
#undef HAL_DMA2D_IRQHandler
#undef HAL_DMA2D_Abort
#undef HAL_DMA2D_BlendingStart_IT
#undef HAL_DMA2D_Start_IT
#undef HAL_DMA2D_DisableDeadTime
#undef HAL_DMA2D_EnableDeadTime
#undef HAL_DMA2D_ConfigDeadTime
#undef HAL_DMA2D_ConfigLayer
#undef HAL_DMA2D_DeInit
#undef HAL_DMA2D_Init
#undef __HAL_DMA2D_DISABLE_IT
#undef __HAL_DMA2D_CLEAR_FLAG
#undef __HAL_DMA2D_RESET_HANDLE_STATE

static stm32h7_dma2d_state *g_w5_dma2d_cb_st;
static bool                 g_w5_dma2d_clk_cleared_before_off;

static void w5_dma2d_check_clk_off(const void *dev)
{
  (void)dev;
  if (g_w5_dma2d_cb_st != NULL)
    {
      g_w5_dma2d_clk_cleared_before_off = !g_w5_dma2d_cb_st->clock_enabled;
    }
}

static void test_w5_dma2d_regressions(void)
{
  static stm32h7_dma2d_priv_storage priv_buf;
  static os_gfx2d_family_config_t fam_cfg;
  static struct stm32h7_dma2d_driver_config hw_cfg;
  static struct stm32h7_irq_config irq_cfg;
  static os_resource res_list[1];
  static os_device_desc dev;
  stm32h7_dma2d_state *st;
  os_gfx2d_hw_op op;
  dma2d_op_plan plan;
  os_result rc;

  h7_mock_env_reset();
  g_w5_dma2d_init_rc = HAL_OK;
  memset(&priv_buf, 0, sizeof(priv_buf));
  memset(&fam_cfg, 0, sizeof(fam_cfg));
  memset(&hw_cfg, 0, sizeof(hw_cfg));
  memset(&irq_cfg, 0, sizeof(irq_cfg));
  memset(&dev, 0, sizeof(dev));

  hw_cfg.instance      = DMA2D;
  hw_cfg.dma_master_id = STM32H7_DMA2D_MASTER_ID;
  irq_cfg.irqn         = LTDC_IRQn; /* Wrong IRQn */
  irq_cfg.priority     = 10u;
  res_list[0].kind        = OS_RESOURCE_IRQ;
  res_list[0].config      = (const uint8_t *)&irq_cfg;
  res_list[0].config_size = (uint32_t)sizeof(irq_cfg);

  dev.name           = "dma2d0";
  dev.family         = OS_FAMILY_GFX2D;
  dev.family_config  = (uint8_t *)&fam_cfg;
  dev.hw_config      = (uint8_t *)&hw_cfg;
  dev.drv_priv       = (uintptr_t)&priv_buf;
  dev.resources      = res_list;
  dev.resource_count = 1u;

  /* DMA2D-P2-1: wrong IRQn fails closed BEFORE probe_silicon enables clock */
  rc = stm32h7_dma2d_probe(&dev, &hw_cfg);
  W5_ASSERT(rc.code == OS_CONFIG_CONFLICT);
  W5_ASSERT(g_h7_mock.clk_enable_calls == 0u);

  /* Valid IRQn succeeds; callbacks not assigned during probe (DMA2D-P3-1) */
  irq_cfg.irqn = DMA2D_IRQn;
  rc = stm32h7_dma2d_probe(&dev, &hw_cfg);
  W5_ASSERT(rc.code == OS_OK);
  st = (stm32h7_dma2d_state *)(uintptr_t)dev.drv_priv;
  W5_ASSERT(st->hdma2d.XferCpltCallback == NULL);

  /* DMA2D-P2-2: unlocked dma2d_plan_op + 10-entry format table */
  memset(&op, 0, sizeof(op));
  op.op               = (uint8_t)OS_GFX2D_OP_MASK_BLEND;
  op.width            = 16u;
  op.height           = 8u;
  op.dst_addr         = UINT32_C(0x24000000);
  op.dst_stride_bytes = 64u;
  op.dst_format       = (uint8_t)OS_PIXEL_FMT_ARGB8888;
  op.fg_addr          = UINT32_C(0x24001000);
  op.fg_stride_bytes  = 16u;
  op.fg_format        = (uint8_t)OS_PIXEL_FMT_A8;
  op.bg_addr          = UINT32_C(0x24002000);
  op.bg_stride_bytes  = 64u;
  op.bg_format        = (uint8_t)OS_PIXEL_FMT_RGB565;
  W5_ASSERT(dma2d_plan_op(&op, &plan).code == OS_OK);
  W5_ASSERT(plan.fg_cm == DMA2D_INPUT_A8 && plan.dst_cm == DMA2D_OUTPUT_ARGB8888);

  /* A8 rejected as output format */
  op.dst_format = (uint8_t)OS_PIXEL_FMT_A8;
  W5_ASSERT(dma2d_plan_op(&op, &plan).code == OS_UNSUPPORTED);

  /* DMA2D-P3-1: err_rollback clears clock_enabled BEFORE os_device_clock_disable */
  g_w5_dma2d_cb_st                  = st;
  g_w5_dma2d_clk_cleared_before_off = false;
  g_h7_mock.on_clk_disable          = w5_dma2d_check_clk_off;
  g_w5_dma2d_init_rc                = HAL_ERROR;
  rc = stm32h7_dma2d_session_open(&st->backend);
  W5_ASSERT(rc.code == OS_IO_ERROR);
  W5_ASSERT(g_w5_dma2d_clk_cleared_before_off);
  g_h7_mock.on_clk_disable = NULL;
  g_w5_dma2d_init_rc       = HAL_OK;
}

/* =========================================================================
 * Part 3: CRC Mock HAL + Real stm32h7_crc.c UUT
 * =========================================================================
 */

typedef struct { volatile uint32_t DR; } CRC_TypeDef;
static CRC_TypeDef g_w5_crc_regs;
#define CRC (&g_w5_crc_regs)

#define DEFAULT_CRC32_POLY              UINT32_C(0x04C11DB7)
#define DEFAULT_CRC_INITVALUE           UINT32_C(0xFFFFFFFF)
#define DEFAULT_POLYNOMIAL_DISABLE      1u
#define DEFAULT_INIT_VALUE_DISABLE      1u
#define CRC_POLYLENGTH_32B              0u
#define CRC_POLYLENGTH_16B              1u
#define CRC_POLYLENGTH_8B               2u
#define CRC_POLYLENGTH_7B               3u
#define CRC_INPUTDATA_INVERSION_NONE    0u
#define CRC_INPUTDATA_INVERSION_BYTE    1u
#define CRC_OUTPUTDATA_INVERSION_DISABLE 0u
#define CRC_INPUTDATA_FORMAT_BYTES      1u

typedef struct
{
  uint32_t DefaultPolynomialUse;
  uint32_t DefaultInitValueUse;
  uint32_t GeneratingPolynomial;
  uint32_t CRCLength;
  uint32_t InitValue;
  uint32_t InputDataInversionMode;
  uint32_t OutputDataInversionMode;
} CRC_InitTypeDef;

typedef struct
{
  CRC_TypeDef    *Instance;
  CRC_InitTypeDef Init;
  uint32_t        InputDataFormat;
  uint32_t        State;
} CRC_HandleTypeDef;

static HAL_StatusTypeDef w5_crc_init(CRC_HandleTypeDef *h) { h->State = 1u; return HAL_OK; }
static HAL_StatusTypeDef w5_crc_deinit(CRC_HandleTypeDef *h) { h->State = 0u; return HAL_OK; }
static uint32_t w5_crc_calc(CRC_HandleTypeDef *h, uint32_t *buf, uint32_t len)
{
  (void)h; (void)buf; (void)len;
  /* Unreflected/uninverted raw DR for IEEE CRC-32("123456789") == 0xCBF43926:
   * ~0xCBF43926 = 0x340BC6D9 -> bitrev32 = 0x9B63D02C
   */
  return UINT32_C(0x9B63D02C);
}
static uint32_t w5_crc_acc(CRC_HandleTypeDef *h, uint32_t *buf, uint32_t len)
{
  return w5_crc_calc(h, buf, len);
}
static os_result w5_crc_register(const os_device_desc *d, os_crc_backend *b)
{
  (void)d; (void)b; return OS_RESULT_OK;
}

#define __HAL_CRC_RESET_HANDLE_STATE(h)       do { (h)->State = 0u; } while (0)
#define __HAL_CRC_INITIALCRCVALUE_CONFIG(h,v) ((void)(h), (void)(v))
#define HAL_CRC_Init                          w5_crc_init
#define HAL_CRC_DeInit                        w5_crc_deinit
#define HAL_CRC_Calculate                     w5_crc_calc
#define HAL_CRC_Accumulate                    w5_crc_acc
#define os_crc_register_device                w5_crc_register
#define stm32h7_crc_driver                    w5_stm32h7_crc_driver

#include <stm32h7_crc.c>

#undef stm32h7_crc_driver
#undef os_crc_register_device
#undef HAL_CRC_Accumulate
#undef HAL_CRC_Calculate
#undef HAL_CRC_DeInit
#undef HAL_CRC_Init
#undef __HAL_CRC_INITIALCRCVALUE_CONFIG
#undef __HAL_CRC_RESET_HANDLE_STATE

static void test_w5_crc_regressions(void)
{
  static stm32h7_crc_priv_storage priv_buf;
  static os_crc_family_config_t fam_cfg;
  static struct stm32h7_crc_driver_config hw_cfg;
  static os_device_desc dev;

  W5_ASSERT(stm32h7_crc_bitrev32(UINT32_C(0x12345678)) == UINT32_C(0x1E6A2C48));
  W5_ASSERT((stm32h7_crc_bitrev32(UINT32_C(0x9B63D02C)) ^ UINT32_C(0xFFFFFFFF)) ==
            UINT32_C(0xCBF43926));

  h7_mock_env_reset();
  memset(&priv_buf, 0, sizeof(priv_buf));
  memset(&fam_cfg, 0, sizeof(fam_cfg));
  hw_cfg.instance   = CRC;
  memset(&dev, 0, sizeof(dev));
  dev.name          = "crc0";
  dev.family        = OS_FAMILY_CRC;
  dev.family_config = (uint8_t *)&fam_cfg;
  dev.hw_config     = (uint8_t *)&hw_cfg;
  dev.drv_priv      = (uintptr_t)&priv_buf;
  g_h7_mock.clk_rate_hz = 240000000u;

  W5_ASSERT(stm32h7_crc_probe(&dev, &hw_cfg).code == OS_OK);
}

/* =========================================================================
 * Part 4: IWDG + WWDG Mock HAL + Real stm32h7_{i,w}wdg.c UUTs
 * =========================================================================
 */

typedef struct { volatile uint32_t KR; } IWDG_TypeDef;
typedef struct { volatile uint32_t SR; } WWDG_TypeDef;

static IWDG_TypeDef g_w5_iwdg_regs;
static WWDG_TypeDef g_w5_wwdg_regs;
#define IWDG1 (&g_w5_iwdg_regs)
#define WWDG1 (&g_w5_wwdg_regs)

#define IWDG_PRESCALER_4    0u
#define IWDG_PRESCALER_8    1u
#define IWDG_PRESCALER_16   2u
#define IWDG_PRESCALER_32   3u
#define IWDG_PRESCALER_64   4u
#define IWDG_PRESCALER_128  5u
#define IWDG_PRESCALER_256  6u
#define IWDG_WINDOW_DISABLE UINT32_C(0x0FFF)

#define WWDG_PRESCALER_1    0u
#define WWDG_PRESCALER_2    1u
#define WWDG_PRESCALER_4    2u
#define WWDG_PRESCALER_8    3u
#define WWDG_PRESCALER_16   4u
#define WWDG_PRESCALER_32   5u
#define WWDG_PRESCALER_64   6u
#define WWDG_PRESCALER_128  7u
#define WWDG_EWI_DISABLE    0u
#define WWDG_EWI_ENABLE     1u
#define WWDG_FLAG_EWIF      UINT32_C(1)

typedef struct { uint32_t Prescaler; uint32_t Reload; uint32_t Window; } IWDG_InitTypeDef;
typedef struct { IWDG_TypeDef *Instance; IWDG_InitTypeDef Init; } IWDG_HandleTypeDef;

typedef struct { uint32_t Prescaler; uint32_t Window; uint32_t Counter; uint32_t EWIMode; } WWDG_InitTypeDef;
typedef struct { WWDG_TypeDef *Instance; WWDG_InitTypeDef Init; } WWDG_HandleTypeDef;

static uint32_t  g_w5_dbgmcu_iwdg_calls;
static uint32_t  g_w5_dbgmcu_wwdg_calls;
static uint32_t  g_w5_wwdg_ewkup_reads;
static os_result g_w5_wdt_reg_rc;

static uint32_t w5_boot_reset_flags(void) { return STM32H7_RESET_FLAG_IWDG1; }
static os_result w5_wdt_register(const os_device_desc *d, os_wdt_backend *b)
{
  (void)d; (void)b;
  return g_w5_wdt_reg_rc;
}
static void w5_wdt_on_pretimeout(os_wdt_backend *b) { (void)b; }
static HAL_StatusTypeDef w5_iwdg_init(IWDG_HandleTypeDef *h) { (void)h; return HAL_OK; }
static HAL_StatusTypeDef w5_iwdg_refresh(IWDG_HandleTypeDef *h) { (void)h; return HAL_OK; }
static HAL_StatusTypeDef w5_wwdg_init(WWDG_HandleTypeDef *h) { (void)h; return HAL_OK; }
static HAL_StatusTypeDef w5_wwdg_refresh(WWDG_HandleTypeDef *h) { (void)h; return HAL_OK; }
static void w5_wwdg_irq_handler(WWDG_HandleTypeDef *h) { (void)h; }
static uint32_t w5_ll_wwdg_ewkup(const WWDG_TypeDef *inst)
{
  (void)inst;
  g_w5_wwdg_ewkup_reads++;
  return 0u;
}

#define __HAL_DBGMCU_FREEZE_IWDG1()   do { g_w5_dbgmcu_iwdg_calls++; } while (0)
#define __HAL_DBGMCU_UnFreeze_IWDG1() do { g_w5_dbgmcu_iwdg_calls++; } while (0)
#define __HAL_DBGMCU_FREEZE_WWDG1()   do { g_w5_dbgmcu_wwdg_calls++; } while (0)
#define __HAL_DBGMCU_UnFreeze_WWDG1() do { g_w5_dbgmcu_wwdg_calls++; } while (0)
#define __HAL_WWDG_CLEAR_FLAG(h, fl)  ((void)(h), (void)(fl))
#define LL_WWDG_IsActiveFlag_EWKUP    w5_ll_wwdg_ewkup
#define HAL_IWDG_Init                 w5_iwdg_init
#define HAL_IWDG_Refresh              w5_iwdg_refresh
#define HAL_WWDG_Init                 w5_wwdg_init
#define HAL_WWDG_Refresh              w5_wwdg_refresh
#define HAL_WWDG_IRQHandler           w5_wwdg_irq_handler
#define HAL_WWDG_EarlyWakeupCallback  w5_HAL_WWDG_EarlyWakeupCallback
#define os_wdt_register_device        w5_wdt_register
#define os_wdt_backend_on_pretimeout  w5_wdt_on_pretimeout
#define stm32h7_boot_reset_flags      w5_boot_reset_flags
#define stm32h7_iwdg_driver           w5_stm32h7_iwdg_driver
#define stm32h7_wwdg_driver           w5_stm32h7_wwdg_driver

#include <stm32h7_iwdg.c>
#include <stm32h7_wwdg.c>

#undef stm32h7_wwdg_driver
#undef stm32h7_iwdg_driver
#undef stm32h7_boot_reset_flags
#undef os_wdt_backend_on_pretimeout
#undef os_wdt_register_device
#undef HAL_WWDG_EarlyWakeupCallback
#undef HAL_WWDG_IRQHandler
#undef HAL_WWDG_Refresh
#undef HAL_WWDG_Init
#undef HAL_IWDG_Refresh
#undef HAL_IWDG_Init
#undef LL_WWDG_IsActiveFlag_EWKUP

static void test_w5_wdt_regressions(void)
{
  static stm32h7_iwdg_priv_storage ipriv;
  static stm32h7_wwdg_priv_storage wpriv;
  static os_wdt_family_config_t fam_cfg;
  static struct stm32h7_iwdg_driver_config icfg;
  static struct stm32h7_wwdg_driver_config wcfg;
  static struct stm32h7_irq_config irq_cfg;
  static os_resource res_list[1];
  static os_device_desc dev;
  static IWDG_TypeDef bogus_iwdg;
  os_wdt_config tcfg;
  stm32h7_iwdg_reg_plan iplan;
  os_wdt_hw_timing timing;
  uint32_t min_us = 0u;
  uint32_t max_us = 0u;
  stm32h7_wwdg_state *wst;
  os_result rc;

  /* IWDG-P3-1: saturated low-clock casts (no uint32_t truncation wrap!) */
  memset(&tcfg, 0, sizeof(tcfg));
  tcfg.timeout_us = UINT32_MAX;
  W5_ASSERT(stm32h7_iwdg_solve_timing(1u, &tcfg, &iplan, &timing).code == OS_OK);
  W5_ASSERT(timing.actual_timeout_us == UINT32_MAX);

  /* WWDG-P3-1: synthetic low clock whose 2-tick min > UINT32_MAX fails cleanly */
  W5_ASSERT(!stm32h7_wwdg_calc_bounds(1u, &min_us, &max_us));

  /* IWDG-P2-1: bad family/family_config & bogus instance rejected BEFORE DBGMCU */
  h7_mock_env_reset();
  g_w5_dbgmcu_iwdg_calls = 0u;
  g_w5_wdt_reg_rc        = OS_RESULT_OK;
  memset(&ipriv, 0xCC, sizeof(ipriv));
  memset(&dev, 0, sizeof(dev));
  icfg.instance        = IWDG1;
  icfg.freeze_on_debug = true;
  dev.name             = "iwdg1";
  dev.family           = OS_FAMILY_WDT;
  dev.family_config    = NULL;
  dev.drv_priv         = (uintptr_t)&ipriv;

  W5_ASSERT(stm32h7_iwdg_probe(&dev, &icfg).code == OS_INVALID_ARGUMENT);
  W5_ASSERT(g_w5_dbgmcu_iwdg_calls == 0u);

  dev.family_config = (uint8_t *)&fam_cfg;
  icfg.instance     = &bogus_iwdg;
  W5_ASSERT(stm32h7_iwdg_probe(&dev, &icfg).code == OS_CONFIG_CONFLICT);
  W5_ASSERT(g_w5_dbgmcu_iwdg_calls == 0u);

  /* Register failure clears priv storage via memset(st, 0) */
  icfg.instance   = IWDG1;
  g_w5_wdt_reg_rc = (os_result){ OS_NO_MEMORY, OS_DOMAIN_WDT, 0u, 0u };
  W5_ASSERT(stm32h7_iwdg_probe(&dev, &icfg).code == OS_NO_MEMORY);
  W5_ASSERT(((stm32h7_iwdg_state *)(uintptr_t)&ipriv)->hiwdg.Instance == NULL);

  /* WWDG-P2-1: family / IRQn checked BEFORE DBGMCU & irq_attach */
  h7_mock_env_reset();
  g_w5_dbgmcu_wwdg_calls = 0u;
  g_w5_wwdg_ewkup_reads  = 0u;
  g_w5_wdt_reg_rc        = OS_RESULT_OK;
  g_h7_mock.clk_rate_hz  = 120000000u;
  memset(&wpriv, 0, sizeof(wpriv));
  memset(&dev, 0, sizeof(dev));
  wcfg.instance           = WWDG1;
  wcfg.freeze_on_debug    = true;
  irq_cfg.irqn            = LTDC_IRQn; /* Wrong IRQn */
  irq_cfg.priority        = 9u;
  res_list[0].kind        = OS_RESOURCE_IRQ;
  res_list[0].config      = (const uint8_t *)&irq_cfg;
  res_list[0].config_size = (uint32_t)sizeof(irq_cfg);

  dev.name           = "wwdg1";
  dev.family         = OS_FAMILY_WDT;
  dev.family_config  = (uint8_t *)&fam_cfg;
  dev.drv_priv       = (uintptr_t)&wpriv;
  dev.resources      = res_list;
  dev.resource_count = 1u;

  rc = stm32h7_wwdg_probe(&dev, &wcfg);
  W5_ASSERT(rc.code == OS_CONFIG_CONFLICT);
  W5_ASSERT(g_w5_dbgmcu_wwdg_calls == 0u);
  W5_ASSERT(g_h7_mock.irq_attach_calls == 0u);

  /* WWDG-P3-1: valid probe reads PCLK3 via os_device_clock_rate_hz() */
  irq_cfg.irqn = WWDG_IRQn;
  g_h7_mock.clk_rate_hz = 137500000u;
  W5_ASSERT(stm32h7_wwdg_probe(&dev, &wcfg).code == OS_OK);
  wst = (stm32h7_wwdg_state *)(uintptr_t)dev.drv_priv;
  W5_ASSERT(wst->pclk3_hz == 137500000u);
  W5_ASSERT(wst->backend.info.clock_hz == 137500000u);

  /* ISR retains mandatory APB3 read-back LL_WWDG_IsActiveFlag_EWKUP() */
  stm32h7_wwdg_isr(&wst->irq_listener);
  W5_ASSERT(g_w5_wwdg_ewkup_reads == 1u);
}

void run_h7_gfx_rtc_wdt_tests(void)
{
  test_w5_jpeg_regressions();
  test_w5_dma2d_regressions();
  test_w5_crc_regressions();
  test_w5_wdt_regressions();
  W5_ASSERT(test_s4_bug2_ltdc_stop_scanout_ecanceled_no_spin() == 0);
  W5_ASSERT(test_s4_bug1_rng_seis_drdy_immediate() == 0);
  W5_ASSERT(test_s4_bug7_rtc_probe_balanced_clock_gating() == 0);
}
