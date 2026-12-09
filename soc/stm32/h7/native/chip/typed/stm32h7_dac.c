/* STM32H7 HAL/LL-First Typed 12-bit DAC1 Driver
 * (OS_FAMILY_DAC = 25u, OS_DOMAIN_DAC = 10u, Stage 30)
 *
 * Shared identically by STM32H743 (RM0433) and STM32H723 (RM0468):
 *  - 100% ST official HAL_DAC_* / HAL_DACEx_* + LL_DAC_* + shared stm32h7_dma
 *    and Stm32H7Providers.Irq (TIM6_DAC_IRQn = 54), zero raw register writes.
 *  - Full mitigation of ST HAL DAC pitfalls H1..H7 (designs/dac.md §4.2):
 *      H1: LSI clock enable under IRQ lock with bounded deadline + unlock on
 *          HAL_DAC_ConfigChannel timeout.
 *      H2: Zero HAL_DAC_Start_DMA / HAL_DACEx_DualStart_DMA usage; data path
 *          uses shared stm32h7_dma Provider + LL_DAC_EnableDMAReq.
 *      H3: Defense-in-depth BUFFERED check in calibrate_channel, persistent
 *          user trimming across trigger reconfigs, and post-calibration start.
 *      H4: Full channel/DMA/IRQ teardown before HAL_DAC_DeInit and clock park.
 *      H5: Intrusive os_irq_listener + ARM AN321 __DSB() barrier + immediate
 *          DMAEN/DMAUDRIE disarm on DMA error (zero cascading underrun).
 *      H6: One-Shot TC records monotonic timestamp under spinlock; stream_stop
 *          waits 1-TRGO pipeline guard window so samples[N-1] latches into DOR.
 *      H7: Deterministic tWAKEUP (15 us) settling delay after channel enable.
 */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/dac.h>
#include <nuttx/typed/dac.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_dac.h>
#include <arch/chip/stm32h7_dma.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_tim.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_hal_dac.h>
#include <stm32h7xx_ll_dac.h>

#include "stm32h7_res_helpers.h"

#define STM32H7_DAC_TWAKEUP_US      15u
#define STM32H7_DAC_LSI_TIMEOUT_MS  50u

typedef struct stm32h7_dac_hw
{
  os_dac_backend                          backend;
  const os_device_desc                   *dev;
  const struct stm32h7_dac_driver_config *cfg;
  const os_dac_family_config_t           *fam_cfg;
  os_dac_dev                             *family_dev;
  stm32h7_tim_host                       *tim;
  DAC_HandleTypeDef                       hdac;
  os_dma_token                            dma_tok;
  stm32h7_dma_listener                    dma_listener;
  os_irq_listener                         irq_listener;
  spinlock_t                              lock;
  uint64_t                                oneshot_tc_ns;
  uint32_t                                active_count;
  uint32_t                                trim_value[2];
  uint8_t                                 stream_ch_idx;
  bool                                    trim_valid[2];
  bool                                    opened;
  bool                                    dma_reserved;
  bool                                    irq_attached;
  bool                                    streaming;
  bool                                    stream_circular;
  bool                                    stream_dual;
  bool                                    oneshot_tc_seen;
} stm32h7_dac_hw;

_Static_assert(sizeof(stm32h7_dac_hw) <= sizeof(stm32h7_dac_priv_storage),
               "stm32h7_dac_priv_storage too small for stm32h7_dac_hw");
_Static_assert(_Alignof(stm32h7_dac_hw) <= _Alignof(stm32h7_dac_priv_storage),
               "stm32h7_dac_priv_storage alignment insufficient");

static inline os_result dac_res(uint16_t code)
{
  return (os_result){ code, OS_DOMAIN_DAC, 0u, 0u };
}

static inline os_result dac_err(uint16_t code, os_dac_error_detail detail)
{
  return (os_result){ code, OS_DOMAIN_DAC, 0u, (uint32_t)detail };
}

static inline uint32_t hal_ch_to_ll_ch(uint32_t hal_ch)
{
  return (hal_ch == DAC_CHANNEL_2) ? LL_DAC_CHANNEL_2 : LL_DAC_CHANNEL_1;
}

static inline uint32_t hal_ch_to_it_udr(uint32_t hal_ch)
{
  return (hal_ch == DAC_CHANNEL_2) ? DAC_IT_DMAUDR2 : DAC_IT_DMAUDR1;
}

static inline uint32_t hal_ch_to_flag_udr(uint32_t hal_ch)
{
  return (hal_ch == DAC_CHANNEL_2) ? DAC_FLAG_DMAUDR2 : DAC_FLAG_DMAUDR1;
}

static uint32_t expected_tim_trigger_for_instance(uint32_t tim_num)
{
  switch (tim_num)
    {
      case 1u:  return DAC_TRIGGER_T1_TRGO;
      case 2u:  return DAC_TRIGGER_T2_TRGO;
      case 4u:  return DAC_TRIGGER_T4_TRGO;
      case 5u:  return DAC_TRIGGER_T5_TRGO;
      case 6u:  return DAC_TRIGGER_T6_TRGO;
      case 7u:  return DAC_TRIGGER_T7_TRGO;
      case 8u:  return DAC_TRIGGER_T8_TRGO;
      case 15u: return DAC_TRIGGER_T15_TRGO;
#ifdef DAC_TRIGGER_T23_TRGO
      case 23u: return DAC_TRIGGER_T23_TRGO;
#endif
#ifdef DAC_TRIGGER_T24_TRGO
      case 24u: return DAC_TRIGGER_T24_TRGO;
#endif
      default:  return 0u;
    }
}

/* H1: Enable LSI safely under IRQ lock when Sample-and-Hold mode is used */
static os_result dac_ensure_lsi_ready(void)
{
  os_deadline dl;

  if (__HAL_RCC_GET_FLAG(RCC_FLAG_LSIRDY))
    {
      return OS_RESULT_OK;
    }

  {
    irqstate_t flags = up_irq_save();
    __HAL_RCC_LSI_ENABLE();
    up_irq_restore(flags);
  }

  dl = OS_DEADLINE_MS(STM32H7_DAC_LSI_TIMEOUT_MS);
  while (!__HAL_RCC_GET_FLAG(RCC_FLAG_LSIRDY))
    {
      if (os_typed_deadline_expired(dl))
        {
          return dac_err(OS_UNAVAILABLE, OS_DAC_ERR_SH_CLOCK_FAULT);
        }

      os_typed_sleep_us(200u);
    }

  return OS_RESULT_OK;
}

static void dac_fill_channel_conf(const stm32h7_dac_hw *st,
                                  uint8_t ch_idx,
                                  uint32_t trigger,
                                  DAC_ChannelConfTypeDef *out_conf)
{
  const stm32h7_dac_hw_channel *ch = &st->cfg->channels[ch_idx];

  memset(out_conf, 0, sizeof(*out_conf));
  out_conf->DAC_Trigger = trigger;

  switch ((os_dac_output_mode)ch->output_mode)
    {
      case OS_DAC_OUTPUT_BUFFERED:
        out_conf->DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
        out_conf->DAC_OutputBuffer = DAC_OUTPUTBUFFER_ENABLE;
        out_conf->DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL;
        break;

      case OS_DAC_OUTPUT_UNBUFFERED:
        out_conf->DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
        out_conf->DAC_OutputBuffer = DAC_OUTPUTBUFFER_DISABLE;
        out_conf->DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_EXTERNAL;
        break;

      case OS_DAC_OUTPUT_INTERNAL_ONLY:
        out_conf->DAC_SampleAndHold = DAC_SAMPLEANDHOLD_DISABLE;
        out_conf->DAC_OutputBuffer = DAC_OUTPUTBUFFER_DISABLE;
        out_conf->DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_INTERNAL;
        break;

      case OS_DAC_OUTPUT_INTERNAL_SAMPLE_HOLD:
        out_conf->DAC_SampleAndHold = DAC_SAMPLEANDHOLD_ENABLE;
        out_conf->DAC_OutputBuffer = DAC_OUTPUTBUFFER_DISABLE;
        out_conf->DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_INTERNAL;
        out_conf->DAC_SampleAndHoldConfig.DAC_SampleTime = ch->sh_sample_time;
        out_conf->DAC_SampleAndHoldConfig.DAC_HoldTime = ch->sh_hold_time;
        out_conf->DAC_SampleAndHoldConfig.DAC_RefreshTime = ch->sh_refresh_time;
        break;
    }

  /* H3: Always re-apply persisted user trimming when available */
  if (st->trim_valid[ch_idx])
    {
      out_conf->DAC_UserTrimming = DAC_TRIMMING_USER;
      out_conf->DAC_TrimmingValue = st->trim_value[ch_idx];
    }
  else
    {
      out_conf->DAC_UserTrimming = DAC_TRIMMING_FACTORY;
      out_conf->DAC_TrimmingValue = 0u;
    }
}

static os_result dac_config_channel_hal(stm32h7_dac_hw *st,
                                        uint8_t ch_idx,
                                        uint32_t trigger)
{
  const stm32h7_dac_hw_channel *ch = &st->cfg->channels[ch_idx];
  DAC_ChannelConfTypeDef sConfig;
  HAL_StatusTypeDef hal_rc;

  if (ch->output_mode == (uint8_t)OS_DAC_OUTPUT_INTERNAL_SAMPLE_HOLD)
    {
      OS_TRY(dac_ensure_lsi_ready());
    }

  dac_fill_channel_conf(st, ch_idx, trigger, &sConfig);
  hal_rc = HAL_DAC_ConfigChannel(&st->hdac, &sConfig, ch->hal_channel);
  if (hal_rc == HAL_TIMEOUT)
    {
      /* H1: HAL_DAC_ConfigChannel leaks __HAL_LOCK(hdac) on BWST timeout */
      __HAL_UNLOCK(&st->hdac);
      st->hdac.State = HAL_DAC_STATE_READY;
      return dac_err(OS_TIMEOUT,
                     (ch->output_mode == (uint8_t)OS_DAC_OUTPUT_INTERNAL_SAMPLE_HOLD)
                       ? OS_DAC_ERR_SH_CLOCK_FAULT
                       : OS_DAC_ERR_HW_FAULT);
    }

  if (hal_rc != HAL_OK)
    {
      return dac_err(OS_IO_ERROR, OS_DAC_ERR_HW_FAULT);
    }

  return OS_RESULT_OK;
}

static void dac_disable_all_dma_and_udr_it(stm32h7_dac_hw *st)
{
  DAC_TypeDef *inst = st->cfg->instance;
  irqstate_t flags;

  flags = spin_lock_irqsave(&st->lock);
  __HAL_DAC_DISABLE_IT(&st->hdac, DAC_IT_DMAUDR1 | DAC_IT_DMAUDR2);
  LL_DAC_DisableDMAReq(inst, LL_DAC_CHANNEL_1);
  LL_DAC_DisableDMAReq(inst, LL_DAC_CHANNEL_2);
  __HAL_DAC_CLEAR_FLAG(&st->hdac, DAC_FLAG_DMAUDR1 | DAC_FLAG_DMAUDR2);
  spin_unlock_irqrestore(&st->lock, flags);
}

static os_result dac_start_configured_channels(stm32h7_dac_hw *st)
{
  HAL_StatusTypeDef hal_rc;

  if (st->cfg->channel_count == 2u)
    {
      hal_rc = HAL_DACEx_DualStart(&st->hdac);
    }
  else
    {
      hal_rc = HAL_DAC_Start(&st->hdac, st->cfg->channels[0].hal_channel);
    }

  return (hal_rc == HAL_OK) ? OS_RESULT_OK
                            : dac_err(OS_IO_ERROR, OS_DAC_ERR_HW_FAULT);
}

static void dac_stop_configured_channels(stm32h7_dac_hw *st)
{
  if (st->cfg->channel_count == 2u)
    {
      (void)HAL_DACEx_DualStop(&st->hdac);
    }
  else
    {
      (void)HAL_DAC_Stop(&st->hdac, st->cfg->channels[0].hal_channel);
    }
}

/* =========================================================================
 * ISR Handlers (TIM6_DAC_IRQn Underrun & Shared stm32h7_dma TX Events)
 * =========================================================================
 */

static void on_dac_underrun_irq(os_irq_listener *self)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(self, stm32h7_dac_hw, irq_listener);
  DAC_TypeDef *inst = st->cfg->instance;
  irqstate_t flags;
  bool hit = false;

  flags = spin_lock_irqsave(&st->lock);
  if (__HAL_DAC_GET_IT_SOURCE(&st->hdac, DAC_IT_DMAUDR1) &&
      __HAL_DAC_GET_FLAG(&st->hdac, DAC_FLAG_DMAUDR1))
    {
      __HAL_DAC_CLEAR_FLAG(&st->hdac, DAC_FLAG_DMAUDR1);
      __HAL_DAC_DISABLE_IT(&st->hdac, DAC_IT_DMAUDR1);
      LL_DAC_DisableDMAReq(inst, LL_DAC_CHANNEL_1);
      hit = true;
    }

  if (__HAL_DAC_GET_IT_SOURCE(&st->hdac, DAC_IT_DMAUDR2) &&
      __HAL_DAC_GET_FLAG(&st->hdac, DAC_FLAG_DMAUDR2))
    {
      __HAL_DAC_CLEAR_FLAG(&st->hdac, DAC_FLAG_DMAUDR2);
      __HAL_DAC_DISABLE_IT(&st->hdac, DAC_IT_DMAUDR2);
      LL_DAC_DisableDMAReq(inst, LL_DAC_CHANNEL_2);
      hit = true;
    }

  if (hit)
    {
      /* H5 / ARM AN321: ensure APB1 flag clear reaches peripheral before ISR exit */
      __DSB();
    }
  spin_unlock_irqrestore(&st->lock, flags);

  if (hit && st->family_dev != NULL)
    {
      os_dac_backend_notify_stream_event(st->family_dev,
                                         OS_DAC_EV_UNDERRUN);
    }
}

static void on_dac_dma_event(stm32h7_dma_listener *self, uint32_t events)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(self, stm32h7_dac_hw, dma_listener);
  DAC_TypeDef *inst = st->cfg->instance;
  uint32_t out_ev = 0u;

  if ((events & STM32H7_DMA_EV_HT) != 0u)
    {
      out_ev |= OS_DAC_EV_HALF_COMPLETE;
    }

  if ((events & (STM32H7_DMA_EV_TC | STM32H7_DMA_EV_ERROR)) != 0u)
    {
      irqstate_t flags = spin_lock_irqsave(&st->lock);
      uint32_t active_hal_ch = st->stream_dual
                                 ? DAC_CHANNEL_1
                                 : st->cfg->channels[st->stream_ch_idx].hal_channel;

      if ((events & STM32H7_DMA_EV_TC) != 0u)
        {
          if (!st->stream_circular)
            {
              /* H6: Disarm DMA request + underrun IRQ immediately while keeping TIM
               * running so the next TRGO latches samples[N-1] from DHR into DOR.
               */
              LL_DAC_DisableDMAReq(inst, hal_ch_to_ll_ch(active_hal_ch));
              __HAL_DAC_DISABLE_IT(&st->hdac, hal_ch_to_it_udr(active_hal_ch));
              __HAL_DAC_CLEAR_FLAG(&st->hdac, hal_ch_to_flag_udr(active_hal_ch));
              __DSB();

              st->oneshot_tc_ns = os_typed_now_ns();
              st->oneshot_tc_seen = true;
            }

          out_ev |= OS_DAC_EV_COMPLETE;
        }

      if ((events & STM32H7_DMA_EV_ERROR) != 0u)
        {
          /* H5: Immediately cut DMAEN/DMAUDRIE to prevent cascading spurious underrun */
          LL_DAC_DisableDMAReq(inst, hal_ch_to_ll_ch(active_hal_ch));
          __HAL_DAC_DISABLE_IT(&st->hdac, hal_ch_to_it_udr(active_hal_ch));
          __HAL_DAC_CLEAR_FLAG(&st->hdac, hal_ch_to_flag_udr(active_hal_ch));
          __DSB();
          out_ev |= OS_DAC_EV_DMA_ERROR;
        }

      spin_unlock_irqrestore(&st->lock, flags);
    }

  if (out_ev != 0u && st->family_dev != NULL)
    {
      os_dac_backend_notify_stream_event(st->family_dev, out_ev);
    }
}

/* =========================================================================
 * Backend Operations
 * =========================================================================
 */

static os_result dac_open(os_dac_backend *hw, uint8_t *out_calibrated_mask)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(hw, stm32h7_dac_hw, backend);
  const struct stm32h7_dac_driver_config *cfg = st->cfg;
  os_result rc;
  uint8_t i;
  uint8_t cal_mask = 0u;

  if (st->opened)
    {
      return dac_res(OS_BUSY);
    }

  OS_TRY(os_device_clock_enable(st->dev));

  if (cfg->has_dma)
    {
      rc = os_device_dma_reserve(st->dev);
      if (rc.code != OS_OK)
        {
          os_device_clock_disable(st->dev);
          return rc;
        }

      rc = os_device_dma_token(st->dev, 0u, &st->dma_tok);
      if (rc.code != OS_OK)
        {
          os_device_dma_release(st->dev);
          os_device_clock_disable(st->dev);
          return rc;
        }
      st->dma_reserved = true;
    }

  memset(&st->hdac, 0, sizeof(st->hdac));
  st->hdac.Instance = cfg->instance;

  if (HAL_DAC_Init(&st->hdac) != HAL_OK)
    {
      rc = dac_err(OS_IO_ERROR, OS_DAC_ERR_HW_FAULT);
      goto err_deinit_dma_clk;
    }

  dac_disable_all_dma_and_udr_it(st);

  for (i = 0u; i < (uint8_t)cfg->channel_count; i++)
    {
      rc = dac_config_channel_hal(st, i, DAC_TRIGGER_NONE);
      if (rc.code != OS_OK)
        {
          goto err_hal_deinit;
        }
    }

  if (cfg->channel_count == 2u)
    {
      if (HAL_DACEx_DualSetValue(&st->hdac, DAC_ALIGN_12B_R, 0u, 0u) != HAL_OK)
        {
          rc = dac_err(OS_IO_ERROR, OS_DAC_ERR_HW_FAULT);
          goto err_hal_deinit;
        }
    }
  else
    {
      if (HAL_DAC_SetValue(&st->hdac, cfg->channels[0].hal_channel,
                           DAC_ALIGN_12B_R, 0u) != HAL_OK)
        {
          rc = dac_err(OS_IO_ERROR, OS_DAC_ERR_HW_FAULT);
          goto err_hal_deinit;
        }
    }

  rc = dac_start_configured_channels(st);
  if (rc.code != OS_OK)
    {
      goto err_hal_deinit;
    }

  /* H7: Wait worst-case tWAKEUP after enabling channels */
  up_udelay(STM32H7_DAC_TWAKEUP_US);

  for (i = 0u; i < (uint8_t)cfg->channel_count; i++)
    {
      if (st->trim_valid[i])
        {
          cal_mask |= (uint8_t)(1u << i);
        }
    }

  if (out_calibrated_mask != NULL)
    {
      *out_calibrated_mask = cal_mask;
    }

  st->opened = true;
  st->streaming = false;
  return OS_RESULT_OK;

err_hal_deinit:
  dac_stop_configured_channels(st);
  dac_disable_all_dma_and_udr_it(st);
  (void)HAL_DAC_DeInit(&st->hdac);
err_deinit_dma_clk:
  if (st->dma_reserved)
    {
      os_device_dma_release(st->dev);
      memset(&st->dma_tok, 0, sizeof(st->dma_tok));
      st->dma_reserved = false;
    }
  os_device_clock_disable(st->dev);
  return rc;
}

static os_result dac_write_raw(os_dac_backend *hw,
                               uint8_t channel,
                               uint32_t raw_code)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(hw, stm32h7_dac_hw, backend);

  if (!st->opened || channel >= st->cfg->channel_count)
    {
      return dac_res(OS_INVALID_ARGUMENT);
    }

  if (HAL_DAC_SetValue(&st->hdac, st->cfg->channels[channel].hal_channel,
                       DAC_ALIGN_12B_R, raw_code) != HAL_OK)
    {
      return dac_err(OS_IO_ERROR, OS_DAC_ERR_HW_FAULT);
    }

  return OS_RESULT_OK;
}

static os_result dac_write_dual_raw(os_dac_backend *hw,
                                    uint32_t raw0,
                                    uint32_t raw1)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(hw, stm32h7_dac_hw, backend);

  if (!st->opened || st->cfg->channel_count < 2u)
    {
      return dac_res(OS_UNSUPPORTED);
    }

  if (HAL_DACEx_DualSetValue(&st->hdac, DAC_ALIGN_12B_R,
                             raw0, raw1) != HAL_OK)
    {
      return dac_err(OS_IO_ERROR, OS_DAC_ERR_HW_FAULT);
    }

  return OS_RESULT_OK;
}

static os_result dac_read_output_raw(os_dac_backend *hw,
                                     uint8_t channel,
                                     uint32_t *out_raw)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(hw, stm32h7_dac_hw, backend);

  if (!st->opened || channel >= st->cfg->channel_count || out_raw == NULL)
    {
      return dac_res(OS_INVALID_ARGUMENT);
    }

  *out_raw = HAL_DAC_GetValue(&st->hdac, st->cfg->channels[channel].hal_channel);
  return OS_RESULT_OK;
}

static os_result dac_calibrate_channel(os_dac_backend *hw,
                                       uint8_t channel,
                                       os_deadline deadline)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(hw, stm32h7_dac_hw, backend);
  DAC_ChannelConfTypeDef sConfig;
  uint32_t hal_ch;
  HAL_StatusTypeDef hal_rc;

  if (!st->opened || channel >= st->cfg->channel_count)
    {
      return dac_res(OS_INVALID_ARGUMENT);
    }

  /* H3 defense-in-depth: NEVER calibrate non-BUFFERED channels (protects H723
   * PA4/PA5 SDRAM pins because HAL_DACEx_SelfCalibrate temporarily sets MCR=000).
   */
  if (st->cfg->channels[channel].output_mode != (uint8_t)OS_DAC_OUTPUT_BUFFERED)
    {
      return dac_res(OS_UNSUPPORTED);
    }

  if (os_typed_deadline_expired(deadline))
    {
      return dac_err(OS_TIMEOUT, OS_DAC_ERR_CALIBRATE_FAIL);
    }

  hal_ch = st->cfg->channels[channel].hal_channel;
  dac_fill_channel_conf(st, channel, DAC_TRIGGER_NONE, &sConfig);

  hal_rc = HAL_DACEx_SelfCalibrate(&st->hdac, &sConfig, hal_ch);
  if (hal_rc != HAL_OK)
    {
      /* Best-effort re-enable channel so output is not left disabled */
      (void)HAL_DAC_Start(&st->hdac, hal_ch);
      up_udelay(STM32H7_DAC_TWAKEUP_US);
      return dac_err(OS_IO_ERROR, OS_DAC_ERR_CALIBRATE_FAIL);
    }

  /* H3: Persist user trimming and immediately re-enable channel + wait tWAKEUP */
  st->trim_value[channel] = sConfig.DAC_TrimmingValue;
  st->trim_valid[channel] = true;

  if (HAL_DAC_Start(&st->hdac, hal_ch) != HAL_OK)
    {
      return dac_err(OS_IO_ERROR, OS_DAC_ERR_CALIBRATE_FAIL);
    }

  up_udelay(STM32H7_DAC_TWAKEUP_US);
  return OS_RESULT_OK;
}

static os_result dac_stream_start(os_dac_backend *hw,
                                  uint8_t channel,
                                  bool dual,
                                  uintptr_t bus_addr,
                                  uint32_t count,
                                  os_dac_stream_mode mode)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(hw, stm32h7_dac_hw, backend);
  const struct stm32h7_dac_driver_config *cfg = st->cfg;
  DAC_TypeDef *inst = cfg->instance;
  uint32_t dma_hal_ch;
  uintptr_t periph_addr;
  irqstate_t flags;
  os_result rc;

  if (!st->opened || !cfg->has_dma || st->tim == NULL || !st->dma_reserved)
    {
      return dac_res(OS_UNSUPPORTED);
    }

  if (st->streaming)
    {
      return dac_res(OS_BUSY);
    }

  if (dual)
    {
      if (cfg->channel_count != 2u)
        {
          return dac_res(OS_UNSUPPORTED);
        }
      dma_hal_ch = DAC_CHANNEL_1;
      /* Official CMSIS DHR12RD address (matching stm32h7xx_hal_dac_ex.c:268;
       * stm32h7xx_ll_dac.h has no dual-channel LL_DAC_DMA_REG_DATA12R_DUAL enum).
       */
      periph_addr = (uintptr_t)&inst->DHR12RD;
    }
  else
    {
      if (channel != 0u || cfg->channel_count < 1u)
        {
          return dac_res(OS_UNSUPPORTED);
        }
      dma_hal_ch = cfg->channels[0].hal_channel;
      periph_addr = (uintptr_t)LL_DAC_DMA_GetRegAddr(
                      inst,
                      hal_ch_to_ll_ch(dma_hal_ch),
                      LL_DAC_DMA_REG_DATA_12BITS_RIGHT_ALIGNED);
    }

  /* Stop only target channel(s) and reconfigure with TIMx_TRGO trigger.
   * On dual-channel boards, single-channel streaming NEVER disturbs CH2.
   */
  if (dual)
    {
      (void)HAL_DACEx_DualStop(&st->hdac);
      rc = dac_config_channel_hal(st, 0u, cfg->tim_trigger);
      if (rc.code != OS_OK)
        {
          goto err_restore_none;
        }
      rc = dac_config_channel_hal(st, 1u, cfg->tim_trigger);
      if (rc.code != OS_OK)
        {
          goto err_restore_none;
        }
    }
  else
    {
      (void)HAL_DAC_Stop(&st->hdac, dma_hal_ch);
      rc = dac_config_channel_hal(st, 0u, cfg->tim_trigger);
      if (rc.code != OS_OK)
        {
          goto err_restore_none;
        }
    }

  /* Clear stale underrun flags and reset One-Shot TC timestamp */
  __HAL_DAC_CLEAR_FLAG(&st->hdac, DAC_FLAG_DMAUDR1 | DAC_FLAG_DMAUDR2);
  flags = spin_lock_irqsave(&st->lock);
  st->oneshot_tc_ns = 0u;
  st->oneshot_tc_seen = false;
  st->stream_ch_idx = 0u;
  st->stream_circular = (mode == OS_DAC_STREAM_CIRCULAR);
  st->stream_dual = dual;
  st->active_count = count;
  spin_unlock_irqrestore(&st->lock, flags);

  /* Attach and enable TIM6_DAC_IRQn via Stm32H7Providers.Irq */
  rc = os_device_irq_attach(st->dev, 0u, &st->irq_listener);
  if (rc.code != OS_OK)
    {
      goto err_restore_none;
    }
  st->irq_attached = true;

  rc = os_device_irq_enable(st->dev);
  if (rc.code != OS_OK)
    {
      goto err_detach_irq;
    }

  /* Enable ONLY target DMA channel request & underrun IRQ.
   * For dual-channel DHR12RD streaming, DMAEN2 and DMAUDRIE2 MUST remain 0!
   */
  flags = spin_lock_irqsave(&st->lock);
  if (dual)
    {
      LL_DAC_DisableDMAReq(inst, LL_DAC_CHANNEL_2);
      __HAL_DAC_DISABLE_IT(&st->hdac, DAC_IT_DMAUDR2);
    }
  __HAL_DAC_ENABLE_IT(&st->hdac, hal_ch_to_it_udr(dma_hal_ch));
  LL_DAC_EnableDMAReq(inst, hal_ch_to_ll_ch(dma_hal_ch));
  spin_unlock_irqrestore(&st->lock, flags);

  /* Start shared stm32h7_dma TX stream (H2: zero HAL_DAC_Start_DMA usage) */
  if (mode == OS_DAC_STREAM_CIRCULAR)
    {
      rc = dual
             ? stm32h7_dma_start_circular_tx_u32(&st->dma_tok, periph_addr,
                                                 bus_addr, count,
                                                 &st->dma_listener)
             : stm32h7_dma_start_circular_tx_u16(&st->dma_tok, periph_addr,
                                                 bus_addr, count,
                                                 &st->dma_listener);
    }
  else
    {
      rc = dual
             ? stm32h7_dma_start_oneshot_u32(&st->dma_tok, true, true,
                                             periph_addr, bus_addr, count,
                                             &st->dma_listener)
             : stm32h7_dma_start_oneshot_u16(&st->dma_tok, true, true,
                                             periph_addr, bus_addr, count,
                                             &st->dma_listener);
    }

  if (rc.code != OS_OK)
    {
      goto err_disable_dma_it;
    }

  /* Enable target DAC channel(s) atomically w.r.t. DAC->CR RMW ISRs */
  {
    HAL_StatusTypeDef hal_rc;

    flags = spin_lock_irqsave(&st->lock);
    hal_rc = dual ? HAL_DACEx_DualStart(&st->hdac)
                  : HAL_DAC_Start(&st->hdac, dma_hal_ch);
    spin_unlock_irqrestore(&st->lock, flags);

    if (hal_rc != HAL_OK)
      {
        rc = dac_err(OS_IO_ERROR, OS_DAC_ERR_HW_FAULT);
        goto err_stop_dma;
      }
  }

  /* H7: Wait worst-case tWAKEUP after re-enabling DAC channel(s) before TRGO */
  up_udelay(STM32H7_DAC_TWAKEUP_US);

  /* LAST step: start TIMx_TRGO so zero spurious triggers occur */
  rc = stm32h7_tim_trgo_start(st->tim);
  if (rc.code != OS_OK)
    {
      rc = dac_err(rc.code, OS_DAC_ERR_TRIGGER_FAULT);
      goto err_stop_dac_ch;
    }

  st->streaming = true;
  return OS_RESULT_OK;

err_stop_dac_ch:
  flags = spin_lock_irqsave(&st->lock);
  if (dual)
    {
      (void)HAL_DACEx_DualStop(&st->hdac);
    }
  else
    {
      (void)HAL_DAC_Stop(&st->hdac, dma_hal_ch);
    }
  spin_unlock_irqrestore(&st->lock, flags);
err_stop_dma:
  (void)stm32h7_dma_stop_sync(&st->dma_tok, count);
err_disable_dma_it:
  flags = spin_lock_irqsave(&st->lock);
  LL_DAC_DisableDMAReq(inst, hal_ch_to_ll_ch(dma_hal_ch));
  __HAL_DAC_DISABLE_IT(&st->hdac, hal_ch_to_it_udr(dma_hal_ch));
  __HAL_DAC_CLEAR_FLAG(&st->hdac, DAC_FLAG_DMAUDR1 | DAC_FLAG_DMAUDR2);
  spin_unlock_irqrestore(&st->lock, flags);
  os_device_irq_disable(st->dev);
  __DSB();
  __ISB();
err_detach_irq:
  if (st->irq_attached)
    {
      (void)os_device_irq_detach(st->dev, 0u);
      st->irq_attached = false;
    }
err_restore_none:
  if (dual)
    {
      (void)dac_config_channel_hal(st, 0u, DAC_TRIGGER_NONE);
      (void)dac_config_channel_hal(st, 1u, DAC_TRIGGER_NONE);
      (void)HAL_DACEx_DualStart(&st->hdac);
    }
  else
    {
      (void)dac_config_channel_hal(st, 0u, DAC_TRIGGER_NONE);
      (void)HAL_DAC_Start(&st->hdac, dma_hal_ch);
    }
  st->active_count = 0u;
  return rc;
}

static void dac_wait_oneshot_latch_window(stm32h7_dac_hw *st,
                                          os_deadline deadline)
{
  bool tc_seen;
  uint64_t tc_ns;
  uint32_t hz;
  uint32_t guard_us;
  uint64_t guard_ns;
  uint64_t now_ns;
  uint64_t elapsed_ns;
  irqstate_t flags;

  /* Snapshot 64-bit timestamp + flag atomically under spinlock (no torn read on M7) */
  flags = spin_lock_irqsave(&st->lock);
  tc_seen = st->oneshot_tc_seen;
  tc_ns = st->oneshot_tc_ns;
  spin_unlock_irqrestore(&st->lock, flags);

  hz = st->fam_cfg->stream_sample_hz;
  if (st->stream_circular || !tc_seen || hz == 0u)
    {
      return;
    }

  /* H6: 1-TRGO pipeline guard window so samples[N-1] latches from DHR to DOR */
  guard_us = (1000000u + hz - 1u) / hz + 2u;
  guard_ns = (uint64_t)guard_us * UINT64_C(1000);
  now_ns = os_typed_now_ns();
  elapsed_ns = (now_ns >= tc_ns) ? (now_ns - tc_ns) : 0u;

  if (elapsed_ns >= guard_ns)
    {
      return;
    }

  if (guard_us <= 1000u)
    {
      if (!os_typed_deadline_expired(deadline))
        {
          uint64_t rem_ns = guard_ns - elapsed_ns;
          if (deadline.monotonic_ns != 0u &&
              deadline.monotonic_ns != UINT64_MAX)
            {
              uint64_t dl_rem_ns = (deadline.monotonic_ns > now_ns)
                                     ? (deadline.monotonic_ns - now_ns)
                                     : 0u;
              if (rem_ns > dl_rem_ns)
                {
                  rem_ns = dl_rem_ns;
                }
            }

          if (rem_ns > 0u)
            {
              uint32_t rem_us = (uint32_t)((rem_ns + 999u) / 1000u);
              up_udelay(rem_us);
            }
        }
    }
  else
    {
      while (elapsed_ns < guard_ns && !os_typed_deadline_expired(deadline))
        {
          uint64_t left_us = (guard_ns - elapsed_ns + 999u) / 1000u;
          uint32_t slice_us = (left_us > 1000u) ? 1000u : (uint32_t)left_us;
          os_typed_sleep_us(slice_us);
          now_ns = os_typed_now_ns();
          elapsed_ns = (now_ns >= tc_ns) ? (now_ns - tc_ns) : 0u;
        }
    }
}

static os_result dac_stream_stop(os_dac_backend *hw, os_deadline deadline)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(hw, stm32h7_dac_hw, backend);
  const struct stm32h7_dac_driver_config *cfg = st->cfg;
  os_result first_err = OS_RESULT_OK;
  os_result rc;
  bool was_dual;
  uint32_t prev_count;

  if (!st->streaming)
    {
      return OS_RESULT_OK;
    }

  was_dual = st->stream_dual;
  prev_count = st->active_count;

  /* 1. H6 One-Shot final-sample TRGO latch guard window */
  dac_wait_oneshot_latch_window(st, deadline);

  /* 2. Stop TIMx_TRGO trigger source first */
  if (st->tim != NULL)
    {
      rc = stm32h7_tim_trgo_stop(st->tim);
      if (rc.code != OS_OK)
        {
          first_err = dac_err(rc.code, OS_DAC_ERR_TRIGGER_FAULT);
        }
    }

  /* 3. Disable/detach DAC underrun IRQ + Cortex-M7 ARM AN321 barrier */
  {
    irqstate_t flags = spin_lock_irqsave(&st->lock);
    __HAL_DAC_DISABLE_IT(&st->hdac, DAC_IT_DMAUDR1 | DAC_IT_DMAUDR2);
    spin_unlock_irqrestore(&st->lock, flags);
  }
  os_device_irq_disable(st->dev);
  if (st->irq_attached)
    {
      (void)os_device_irq_detach(st->dev, 0u);
      st->irq_attached = false;
    }
  __DSB();
  __ISB();

  /* 4. Disable DAC DMA requests on both channels (covers 1-ch CH2 & 2-ch) */
  {
    irqstate_t flags = spin_lock_irqsave(&st->lock);
    LL_DAC_DisableDMAReq(cfg->instance, LL_DAC_CHANNEL_1);
    LL_DAC_DisableDMAReq(cfg->instance, LL_DAC_CHANNEL_2);
    spin_unlock_irqrestore(&st->lock, flags);
  }

  /* 5. Synchronously stop shared DMA stream */
  if (st->dma_reserved)
    {
      (void)stm32h7_dma_stop_sync(&st->dma_tok, prev_count);
    }

  /* 6. Clear any latched underrun flags */
  {
    irqstate_t flags = spin_lock_irqsave(&st->lock);
    __HAL_DAC_CLEAR_FLAG(&st->hdac, DAC_FLAG_DMAUDR1 | DAC_FLAG_DMAUDR2);
    spin_unlock_irqrestore(&st->lock, flags);
  }

  /* 7. Restore target channel(s) to DAC_TRIGGER_NONE without disturbing CH2
   * when stopping a single-channel stream on a dual-channel board.
   */
  if (was_dual)
    {
      (void)HAL_DACEx_DualStop(&st->hdac);
      rc = dac_config_channel_hal(st, 0u, DAC_TRIGGER_NONE);
      if (first_err.code == OS_OK && rc.code != OS_OK)
        {
          first_err = rc;
        }
      rc = dac_config_channel_hal(st, 1u, DAC_TRIGGER_NONE);
      if (first_err.code == OS_OK && rc.code != OS_OK)
        {
          first_err = rc;
        }
      if (HAL_DACEx_DualStart(&st->hdac) != HAL_OK && first_err.code == OS_OK)
        {
          first_err = dac_err(OS_IO_ERROR, OS_DAC_ERR_HW_FAULT);
        }
    }
  else
    {
      uint32_t ch0_hal = cfg->channels[0].hal_channel;
      (void)HAL_DAC_Stop(&st->hdac, ch0_hal);
      rc = dac_config_channel_hal(st, 0u, DAC_TRIGGER_NONE);
      if (first_err.code == OS_OK && rc.code != OS_OK)
        {
          first_err = rc;
        }
      if (HAL_DAC_Start(&st->hdac, ch0_hal) != HAL_OK && first_err.code == OS_OK)
        {
          first_err = dac_err(OS_IO_ERROR, OS_DAC_ERR_HW_FAULT);
        }
    }

  st->streaming = false;
  st->stream_circular = false;
  st->stream_dual = false;
  st->active_count = 0u;
  st->oneshot_tc_seen = false;
  st->oneshot_tc_ns = 0u;
  return first_err;
}

static os_result dac_close(os_dac_backend *hw, os_deadline deadline)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(hw, stm32h7_dac_hw, backend);
  os_result first_err = OS_RESULT_OK;

  if (!st->opened)
    {
      return OS_RESULT_OK;
    }

  if (st->streaming)
    {
      first_err = dac_stream_stop(hw, deadline);
    }

  /* H4: Stop all channels & disarm DMAEN/DMAUDRIE before HAL_DAC_DeInit */
  dac_stop_configured_channels(st);
  dac_disable_all_dma_and_udr_it(st);
  (void)HAL_DAC_DeInit(&st->hdac);

  if (st->dma_reserved)
    {
      os_device_dma_release(st->dev);
      memset(&st->dma_tok, 0, sizeof(st->dma_tok));
      st->dma_reserved = false;
    }

  os_device_clock_disable(st->dev);
  st->opened = false;
  return first_err;
}

static os_result dac_shutdown(os_dac_backend *hw)
{
  return dac_close(hw, OS_DEADLINE_MS(20u));
}

static const os_dac_backend_ops g_stm32h7_dac_ops =
{
  .open              = dac_open,
  .close             = dac_close,
  .write_raw         = dac_write_raw,
  .write_dual_raw    = dac_write_dual_raw,
  .read_output_raw   = dac_read_output_raw,
  .calibrate_channel = dac_calibrate_channel,
  .stream_start      = dac_stream_start,
  .stream_stop       = dac_stream_stop,
  .shutdown          = dac_shutdown
};

/* =========================================================================
 * Gate 6 Probe (Full Hardware & DTB Fact Verification)
 * =========================================================================
 */

static os_result stm32h7_dac_probe(
    const os_device_desc *dev,
    const struct stm32h7_dac_driver_config *cfg)
{
  const os_dac_family_config_t *fam_cfg;
  stm32h7_dac_hw *st;
  stm32h7_tim_host *tim = NULL;
  bool has_buffered = false;
  uint32_t expected_caps;
  uint8_t i;

  if (dev == NULL || cfg == NULL || dev->family != OS_FAMILY_DAC ||
      dev->family_config == NULL || dev->drv_priv == 0u)
    {
      return dac_res(OS_INVALID_ARGUMENT);
    }

  if (cfg->instance != DAC1 || cfg->channels == NULL ||
      (cfg->channel_count != 1u && cfg->channel_count != 2u))
    {
      return dac_res(OS_CONFIG_CONFLICT);
    }

  fam_cfg = (const os_dac_family_config_t *)(uintptr_t)dev->family_config;
  if (fam_cfg->channel_count != cfg->channel_count ||
      fam_cfg->resolution_bits != 12u ||
      fam_cfg->full_scale_code != 4095u)
    {
      return dac_res(OS_CONFIG_CONFLICT);
    }

  for (i = 0u; i < (uint8_t)cfg->channel_count; i++)
    {
      const stm32h7_dac_hw_channel *ch = &cfg->channels[i];
      if ((ch->hal_channel != DAC_CHANNEL_1 && ch->hal_channel != DAC_CHANNEL_2) ||
          ch->output_mode > (uint8_t)OS_DAC_OUTPUT_INTERNAL_SAMPLE_HOLD ||
          ch->sh_sample_time > 1023u ||
          ch->sh_hold_time > 1023u)
        {
          return dac_res(OS_CONFIG_CONFLICT);
        }

      if (os_dac_unpack_output_mode(fam_cfg->output_modes_packed, i) !=
          ch->output_mode)
        {
          return dac_res(OS_CONFIG_CONFLICT);
        }

      if (ch->output_mode == (uint8_t)OS_DAC_OUTPUT_BUFFERED)
        {
          has_buffered = true;
        }
    }

  for (i = (uint8_t)cfg->channel_count; i < OS_DAC_MAX_CHANNELS; i++)
    {
      if (os_dac_unpack_output_mode(fam_cfg->output_modes_packed, i) != 0u)
        {
          return dac_res(OS_CONFIG_CONFLICT);
        }
    }

  if (cfg->channel_count == 2u &&
      (cfg->channels[0].hal_channel != DAC_CHANNEL_1 ||
       cfg->channels[1].hal_channel != DAC_CHANNEL_2))
    {
      return dac_res(OS_CONFIG_CONFLICT);
    }

  expected_caps = OS_DAC_CAP_READBACK;
  if (cfg->channel_count == 2u)
    {
      expected_caps |= OS_DAC_CAP_DUAL_SYNC;
    }
  if (has_buffered)
    {
      expected_caps |= OS_DAC_CAP_SELF_CALIBRATE;
    }
  if (cfg->has_dma)
    {
      expected_caps |= OS_DAC_CAP_DMA_STREAM | OS_DAC_CAP_UNDERRUN_DETECT;
      if (cfg->channel_count == 2u)
        {
          expected_caps |= OS_DAC_CAP_DUAL_STREAM;
        }
    }

  if (fam_cfg->caps != expected_caps ||
      fam_cfg->stream_channel_mask != (cfg->has_dma ? 0x01u : 0x00u))
    {
      return dac_res(OS_CONFIG_CONFLICT);
    }

  if (cfg->has_dma)
    {
      const struct stm32h7_irq_config *irq_cfg;
      const stm32h7_dma_route_hw_config *dma_cfg;
      os_dma_token tmp_tok;
      uint32_t expected_trig;
      uint32_t expected_req;

      if (cfg->trigger_tim == NULL ||
          fam_cfg->max_stream_samples == 0u ||
          fam_cfg->max_stream_samples > UINT16_MAX ||
          fam_cfg->stream_sample_hz == 0u)
        {
          return dac_res(OS_CONFIG_CONFLICT);
        }

      tim = stm32h7_tim_find_by_device(cfg->trigger_tim);
      if (tim == NULL || !stm32h7_tim_is_trgo_update(tim))
        {
          return dac_res(OS_DEPENDENCY_FAILED);
        }

      expected_trig = expected_tim_trigger_for_instance(
                        stm32h7_tim_get_instance_number(tim));
      if (expected_trig == 0u || cfg->tim_trigger != expected_trig)
        {
          return dac_res(OS_CONFIG_CONFLICT);
        }

      irq_cfg = stm32h7_find_irq_config(dev, 0u);
      if (irq_cfg == NULL ||
          irq_cfg->irqn != TIM6_DAC_IRQn ||
          irq_cfg->priority < 8u ||
          irq_cfg->priority > 15u)
        {
          return dac_res(OS_CONFIG_CONFLICT);
        }

      dma_cfg = stm32h7_find_dma_config(dev, 0u);
      expected_req = (cfg->channels[0].hal_channel == DAC_CHANNEL_1)
                       ? DMA_REQUEST_DAC1_CH1
                       : DMA_REQUEST_DAC1_CH2;
      if (dma_cfg == NULL ||
          dma_cfg->is_bdma ||
          dma_cfg->request != expected_req ||
          fam_cfg->dma_master_id != (uint8_t)dma_cfg->master_id)
        {
          return dac_res(OS_CONFIG_CONFLICT);
        }

      /* Verify boot-time DMA reservation is valid (boot.c parks it after probe) */
      memset(&tmp_tok, 0, sizeof(tmp_tok));
      OS_TRY(os_device_dma_token(dev, 0u, &tmp_tok));
    }
  else
    {
      if (cfg->trigger_tim != NULL || cfg->tim_trigger != 0u ||
          fam_cfg->dma_master_id != 0u ||
          fam_cfg->max_stream_samples != 0u ||
          fam_cfg->stream_sample_hz != 0u)
        {
          return dac_res(OS_CONFIG_CONFLICT);
        }
    }

  st = (stm32h7_dac_hw *)(uintptr_t)dev->drv_priv;
  memset(st, 0, sizeof(*st));
  spin_lock_init(&st->lock);
  st->backend.ops = &g_stm32h7_dac_ops;
  st->dev = dev;
  st->cfg = cfg;
  st->fam_cfg = fam_cfg;
  st->tim = tim;
  st->dma_listener.on_dma_event = on_dac_dma_event;
  st->irq_listener.on_irq = on_dac_underrun_irq;

  /* Silence peripheral cleanly before boot.c parks APB1 DAC12EN clock */
  st->hdac.Instance = cfg->instance;
  if (HAL_DAC_Init(&st->hdac) == HAL_OK)
    {
      dac_stop_configured_channels(st);
      dac_disable_all_dma_and_udr_it(st);
      (void)HAL_DAC_DeInit(&st->hdac);
    }

  st->family_dev = os_dac_backend_register(dev, &st->backend);
  if (st->family_dev == NULL)
    {
      return dac_res(OS_CONFIG_CONFLICT);
    }

  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_dac_driver,
                    struct stm32h7_dac_driver_config,
                    stm32h7_dac_priv_storage,
                    stm32h7_dac_probe);
