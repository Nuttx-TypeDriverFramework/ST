/* STM32H7 HAL/LL-First Typed 12-bit DAC1 Driver
 * (OS_FAMILY_DAC = 25u, OS_DOMAIN_DAC = 10u, Stage 30, IsSessionParked = true)
 *
 * Shared identically by STM32H743 (RM0433) and STM32H723 (RM0468):
 *  - 100% ST official HAL_DAC_* / HAL_DACEx_* + LL_DAC_* + shared stm32h7_dma
 *    and Stm32H7Providers.Irq (TIM6_DAC_IRQn = 54), zero raw register writes.
 *  - Mitigates ST HAL DAC pitfalls H1..H7 (LSI enable + timeout unlock, shared
 *    DMA provider, BUFFERED-only self-cal + persistent trim, full teardown
 *    before DeInit, AN321 barriers + immediate DMAEN/DMAUDRIE disarm on error,
 *    One-Shot 1-TRGO latch guard window, deterministic 15 us tWAKEUP).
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

#include "stm32h7_lsi_common.h"
#include "stm32h7_res_helpers.h"

#define STM32H7_DAC_TWAKEUP_US      15u
#define STM32H7_DAC_LSI_TIMEOUT_MS  50u
#define STM32H7_DAC_MIN_VREF_MV     UINT32_C(1600)
#define STM32H7_DAC_MAX_VREF_MV     UINT32_C(3600)
#define STM32H7_DAC_MAX_SAMPLE_HZ   UINT32_C(2000000)

typedef enum stm32h7_dac_state
{
  DAC_STATE_CLOSED    = 0u,
  DAC_STATE_IDLE      = 1u,
  DAC_STATE_STREAMING = 2u
} stm32h7_dac_state;

typedef struct stm32h7_dac_hw
{
  os_dac_backend                          backend;
  const os_device_desc                   *dev;
  const struct stm32h7_dac_driver_config *cfg;
  const os_dac_family_config_t           *fam_cfg;
  stm32h7_tim_host                       *tim;
  DAC_HandleTypeDef                       hdac;
  os_dma_token                            dma_tok;
  stm32h7_dma_listener                    dma_listener;
  os_irq_listener                         irq_listener;
  spinlock_t                              lock;
  uint64_t                                oneshot_tc_ns;
  uint32_t                                active_count;
  uint32_t                                trim_value[2];
  stm32h7_dac_state                       state;
  bool                                    trim_valid[2];
  bool                                    dma_reserved;
  bool                                    dma_active;
  bool                                    hw_faulted;
  bool                                    irq_attached;
  bool                                    stream_circular;
  bool                                    stream_dual;
  bool                                    oneshot_tc_seen;
  bool                                    trigger_dirty;
  bool                                    trigger_dirty_dual;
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

#ifdef CONFIG_STM32H7_TIM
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
#endif

/* H1: Enable LSI safely under IRQ lock when Sample-and-Hold mode is used */
static os_result dac_ensure_lsi_ready(void)
{
  os_result rc = stm32h7_lsi_enable_wait(STM32H7_DAC_LSI_TIMEOUT_MS);

  if (rc.code != OS_OK)
    {
      return dac_err(OS_UNAVAILABLE, OS_DAC_ERR_SH_CLOCK_FAULT);
    }

  return OS_RESULT_OK;
}

static os_result dac_reconfig_trigger(stm32h7_dac_hw *st,
                                      bool dual,
                                      uint32_t trigger,
                                      bool stop_first,
                                      bool restart_and_settle);

static os_result dac_require_idle(stm32h7_dac_hw *st)
{
  if (st->state == DAC_STATE_CLOSED)
    {
      return dac_res(OS_INVALID_CONTEXT);
    }

  if (st->hw_faulted)
    {
      return dac_res(OS_IO_ERROR);
    }

  if (st->state == DAC_STATE_STREAMING)
    {
      return dac_res(OS_BUSY);
    }

  if (st->trigger_dirty)
    {
      OS_TRY(dac_reconfig_trigger(st, st->trigger_dirty_dual,
                                  DAC_TRIGGER_NONE, true, true));
      st->trigger_dirty = false;
      st->trigger_dirty_dual = false;
    }

  return OS_RESULT_OK;
}

static os_result dac_check_dma_quiesced(stm32h7_dac_hw *st)
{
  os_status_code code = stm32h7_dma_pair_status(&st->dma_tok, NULL);

  if (code != OS_OK)
    {
      if (code == OS_IO_ERROR)
        {
          st->hw_faulted = true;
        }
      return dac_res(code);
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
  DAC_ChannelConfTypeDef s_cfg;
  HAL_StatusTypeDef hal_rc;

  if (ch->output_mode == (uint8_t)OS_DAC_OUTPUT_INTERNAL_SAMPLE_HOLD)
    {
      OS_TRY(dac_ensure_lsi_ready());
    }

  dac_fill_channel_conf(st, ch_idx, trigger, &s_cfg);
  hal_rc = HAL_DAC_ConfigChannel(&st->hdac, &s_cfg, ch->hal_channel);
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

static void dac_disarm_channel_dma_locked(stm32h7_dac_hw *st, uint32_t hal_ch)
{
  __atomic_store_n(&st->dma_active, false, __ATOMIC_RELEASE);
  LL_DAC_DisableDMAReq(st->cfg->instance, hal_ch_to_ll_ch(hal_ch));
  __HAL_DAC_DISABLE_IT(&st->hdac, hal_ch_to_it_udr(hal_ch));
  __HAL_DAC_CLEAR_FLAG(&st->hdac, hal_ch_to_flag_udr(hal_ch));
}

static void dac_disarm_and_clear_udr(stm32h7_dac_hw *st, uint32_t hal_ch)
{
  irqstate_t flags = spin_lock_irqsave(&st->lock);

  dac_disarm_channel_dma_locked(st, hal_ch);
  __HAL_DAC_CLEAR_FLAG(&st->hdac, DAC_FLAG_DMAUDR1 | DAC_FLAG_DMAUDR2);
  spin_unlock_irqrestore(&st->lock, flags);
}

static void dac_disable_all_dma_and_udr_it(stm32h7_dac_hw *st)
{
  irqstate_t flags = spin_lock_irqsave(&st->lock);

  dac_disarm_channel_dma_locked(st, DAC_CHANNEL_1);
  dac_disarm_channel_dma_locked(st, DAC_CHANNEL_2);
  spin_unlock_irqrestore(&st->lock, flags);
}

static void dac_detach_udr_irq(stm32h7_dac_hw *st)
{
  os_device_irq_disable(st->dev);
  if (st->irq_attached)
    {
      (void)os_device_irq_detach(st->dev, 0u);
      st->irq_attached = false;
    }
  __DSB();
  __ISB();
}

static os_result dac_start_configured_channels(stm32h7_dac_hw *st)
{
  HAL_StatusTypeDef hal_rc = (st->cfg->channel_count == 2u)
                               ? HAL_DACEx_DualStart(&st->hdac)
                               : HAL_DAC_Start(&st->hdac,
                                               st->cfg->channels[0].hal_channel);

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

/* Stop only target channel(s) and reconfigure trigger without disturbing CH2
 * during single-channel streaming on a dual-channel board. When
 * restart_and_settle is true, re-enables channel(s) and waits tWAKEUP (15 us).
 */
static os_result dac_reconfig_trigger(stm32h7_dac_hw *st,
                                      bool dual,
                                      uint32_t trigger,
                                      bool stop_first,
                                      bool restart_and_settle)
{
  uint32_t ch0_hal = st->cfg->channels[0].hal_channel;
  os_result first_err = OS_RESULT_OK;
  os_result rc;

  if (stop_first)
    {
      if (dual)
        {
          (void)HAL_DACEx_DualStop(&st->hdac);
        }
      else
        {
          (void)HAL_DAC_Stop(&st->hdac, ch0_hal);
        }
    }

  rc = dac_config_channel_hal(st, 0u, trigger);
  if (rc.code != OS_OK)
    {
      first_err = rc;
    }

  if (dual && (restart_and_settle || first_err.code == OS_OK))
    {
      rc = dac_config_channel_hal(st, 1u, trigger);
      if (first_err.code == OS_OK && rc.code != OS_OK)
        {
          first_err = rc;
        }
    }

  if (restart_and_settle && first_err.code == OS_OK)
    {
      HAL_StatusTypeDef hal_rc = dual ? HAL_DACEx_DualStart(&st->hdac)
                                      : HAL_DAC_Start(&st->hdac, ch0_hal);
      if (hal_rc != HAL_OK)
        {
          first_err = dac_err(OS_IO_ERROR, OS_DAC_ERR_HW_FAULT);
        }
      else
        {
          up_udelay(STM32H7_DAC_TWAKEUP_US);
        }
    }

  return first_err;
}

static os_result dac_teardown_hw(stm32h7_dac_hw *st, bool deinit_hal)
{
  if (deinit_hal)
    {
      dac_stop_configured_channels(st);
      dac_disable_all_dma_and_udr_it(st);
    }

  if (st->dma_reserved)
    {
      (void)stm32h7_dma_stop_sync(&st->dma_tok, 0u);
      OS_TRY(dac_check_dma_quiesced(st));
    }

  if (deinit_hal)
    {
      (void)HAL_DAC_DeInit(&st->hdac);
    }

  if (st->dma_reserved)
    {
      os_device_dma_release(st->dev);
      memset(&st->dma_tok, 0, sizeof(st->dma_tok));
      st->dma_reserved = false;
    }

  os_device_clock_disable(st->dev);
  return OS_RESULT_OK;
}

/* =========================================================================
 * ISR Handlers (TIM6_DAC_IRQn Underrun & Shared stm32h7_dma TX Events)
 * ========================================================================= */

static void on_dac_underrun_irq(os_irq_listener *self)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(self, stm32h7_dac_hw, irq_listener);
  irqstate_t flags;
  bool hit = false;

  flags = spin_lock_irqsave(&st->lock);
  if (__HAL_DAC_GET_IT_SOURCE(&st->hdac, DAC_IT_DMAUDR1) &&
      __HAL_DAC_GET_FLAG(&st->hdac, DAC_FLAG_DMAUDR1))
    {
      dac_disarm_channel_dma_locked(st, DAC_CHANNEL_1);
      hit = true;
    }

  if (__HAL_DAC_GET_IT_SOURCE(&st->hdac, DAC_IT_DMAUDR2) &&
      __HAL_DAC_GET_FLAG(&st->hdac, DAC_FLAG_DMAUDR2))
    {
      dac_disarm_channel_dma_locked(st, DAC_CHANNEL_2);
      hit = true;
    }
  spin_unlock_irqrestore(&st->lock, flags);

  if (hit)
    {
      os_dac_dev *owner =
          __atomic_load_n(&st->backend.owner, __ATOMIC_ACQUIRE);
      if (owner != NULL)
        {
          os_dac_backend_notify_stream_event(owner, OS_DAC_EV_UNDERRUN);
        }
    }
}

static void on_dac_dma_event(stm32h7_dma_listener *self, uint32_t events)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(self, stm32h7_dac_hw, dma_listener);
  uint32_t out_ev = 0u;

  if (stm32h7_dma_is_event_stale(&st->dma_tok) ||
      !__atomic_load_n(&st->dma_active, __ATOMIC_ACQUIRE))
    {
      return;
    }

  if ((events & STM32H7_DMA_EV_HT) != 0u)
    {
      out_ev |= OS_DAC_EV_HALF_COMPLETE;
    }

  if ((events & (STM32H7_DMA_EV_TC | STM32H7_DMA_EV_ERROR)) != 0u)
    {
      irqstate_t flags = spin_lock_irqsave(&st->lock);
      uint32_t active_hal_ch;
      bool disarm = false;

      if (stm32h7_dma_is_event_stale(&st->dma_tok) || !st->dma_active)
        {
          spin_unlock_irqrestore(&st->lock, flags);
          return;
        }

      active_hal_ch = st->stream_dual
                        ? DAC_CHANNEL_1
                        : st->cfg->channels[0].hal_channel;

      if ((events & STM32H7_DMA_EV_TC) != 0u)
        {
          if (!st->stream_circular)
            {
              /* H6: Disarm DMA/UDR while TIM stays running to latch final word */
              disarm = true;
              st->oneshot_tc_ns = os_typed_now_ns();
              st->oneshot_tc_seen = true;
            }
          out_ev |= OS_DAC_EV_COMPLETE;
        }

      if ((events & STM32H7_DMA_EV_ERROR) != 0u)
        {
          /* H5: Cut DMAEN/DMAUDRIE immediately to block spurious underrun */
          disarm = true;
          out_ev |= OS_DAC_EV_DMA_ERROR;
        }

      if (disarm)
        {
          dac_disarm_channel_dma_locked(st, active_hal_ch);
          __DSB();
        }

      spin_unlock_irqrestore(&st->lock, flags);
    }

  if (out_ev != 0u)
    {
      os_dac_dev *owner =
          __atomic_load_n(&st->backend.owner, __ATOMIC_ACQUIRE);
      if (owner != NULL)
        {
          os_dac_backend_notify_stream_event(owner, out_ev);
        }
    }
}

/* =========================================================================
 * Backend Operations
 * ========================================================================= */

static os_result dac_open(os_dac_backend *hw, uint8_t *out_calibrated_mask)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(hw, stm32h7_dac_hw, backend);
  const struct stm32h7_dac_driver_config *cfg = st->cfg;
  HAL_StatusTypeDef hal_rc;
  os_result rc;
  uint8_t i;
  uint8_t cal_mask = 0u;

  if (st->hw_faulted)
    {
      return dac_res(OS_IO_ERROR);
    }

  if (st->state != DAC_STATE_CLOSED)
    {
      return dac_res(OS_BUSY);
    }

  OS_TRY(os_device_clock_enable(st->dev));

  if (cfg->has_dma)
    {
      rc = os_device_dma_reserve(st->dev);
      if (rc.code != OS_OK)
        {
          (void)dac_teardown_hw(st, false);
          return rc;
        }

      rc = os_device_dma_token(st->dev, 0u, &st->dma_tok);
      if (rc.code != OS_OK)
        {
          os_device_dma_release(st->dev);
          (void)dac_teardown_hw(st, false);
          return rc;
        }
      st->dma_reserved = true;
    }

  memset(&st->hdac, 0, sizeof(st->hdac));
  st->hdac.Instance = cfg->instance;

  if (HAL_DAC_Init(&st->hdac) != HAL_OK)
    {
      rc = dac_err(OS_IO_ERROR, OS_DAC_ERR_HW_FAULT);
      (void)dac_teardown_hw(st, false);
      return rc;
    }

  dac_disable_all_dma_and_udr_it(st);

  for (i = 0u; i < (uint8_t)cfg->channel_count; i++)
    {
      rc = dac_config_channel_hal(st, i, DAC_TRIGGER_NONE);
      if (rc.code != OS_OK)
        {
          (void)dac_teardown_hw(st, true);
          return rc;
        }
    }

  hal_rc = (cfg->channel_count == 2u)
             ? HAL_DACEx_DualSetValue(&st->hdac, DAC_ALIGN_12B_R, 0u, 0u)
             : HAL_DAC_SetValue(&st->hdac, cfg->channels[0].hal_channel,
                                DAC_ALIGN_12B_R, 0u);
  if (hal_rc != HAL_OK)
    {
      (void)dac_teardown_hw(st, true);
      return dac_err(OS_IO_ERROR, OS_DAC_ERR_HW_FAULT);
    }

  rc = dac_start_configured_channels(st);
  if (rc.code != OS_OK)
    {
      (void)dac_teardown_hw(st, true);
      return rc;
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

  st->trigger_dirty = false;
  st->trigger_dirty_dual = false;
  st->state = DAC_STATE_IDLE;
  return OS_RESULT_OK;
}

static os_result dac_write_raw(os_dac_backend *hw,
                               uint8_t channel,
                               uint32_t raw_code)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(hw, stm32h7_dac_hw, backend);

  OS_TRY(dac_require_idle(st));
  if (channel >= st->cfg->channel_count)
    {
      return dac_res(OS_INVALID_ARGUMENT);
    }

  return (HAL_DAC_SetValue(&st->hdac, st->cfg->channels[channel].hal_channel,
                           DAC_ALIGN_12B_R, raw_code) == HAL_OK)
           ? OS_RESULT_OK
           : dac_err(OS_IO_ERROR, OS_DAC_ERR_HW_FAULT);
}

static os_result dac_write_dual_raw(os_dac_backend *hw,
                                    uint32_t raw0,
                                    uint32_t raw1)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(hw, stm32h7_dac_hw, backend);

  OS_TRY(dac_require_idle(st));
  if (st->cfg->channel_count < 2u)
    {
      return dac_res(OS_UNSUPPORTED);
    }

  return (HAL_DACEx_DualSetValue(&st->hdac, DAC_ALIGN_12B_R,
                                 raw0, raw1) == HAL_OK)
           ? OS_RESULT_OK
           : dac_err(OS_IO_ERROR, OS_DAC_ERR_HW_FAULT);
}

static os_result dac_read_output_raw(os_dac_backend *hw,
                                     uint8_t channel,
                                     uint32_t *out_raw)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(hw, stm32h7_dac_hw, backend);

  if (st->state == DAC_STATE_CLOSED || channel >= st->cfg->channel_count ||
      out_raw == NULL)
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
  DAC_ChannelConfTypeDef s_cfg;
  uint32_t hal_ch;

  OS_TRY(dac_require_idle(st));
  if (channel >= st->cfg->channel_count)
    {
      return dac_res(OS_INVALID_ARGUMENT);
    }

  /* H3 defense-in-depth: NEVER calibrate non-BUFFERED channels (protects pins
   * because HAL_DACEx_SelfCalibrate temporarily sets MCR=000).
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
  dac_fill_channel_conf(st, channel, DAC_TRIGGER_NONE, &s_cfg);

  if (HAL_DACEx_SelfCalibrate(&st->hdac, &s_cfg, hal_ch) != HAL_OK)
    {
      (void)HAL_DAC_Start(&st->hdac, hal_ch);
      up_udelay(STM32H7_DAC_TWAKEUP_US);
      return dac_err(OS_IO_ERROR, OS_DAC_ERR_CALIBRATE_FAIL);
    }

  st->trim_value[channel] = s_cfg.DAC_TrimmingValue;
  st->trim_valid[channel] = true;

  if (HAL_DAC_Start(&st->hdac, hal_ch) != HAL_OK)
    {
      return dac_err(OS_IO_ERROR, OS_DAC_ERR_CALIBRATE_FAIL);
    }

  up_udelay(STM32H7_DAC_TWAKEUP_US);
  return OS_RESULT_OK;
}

static os_result dac_start_dma_tx(stm32h7_dac_hw *st,
                                  bool dual,
                                  os_dac_stream_mode mode,
                                  uintptr_t periph_addr,
                                  uintptr_t bus_addr,
                                  uint32_t count)
{
  if (mode == OS_DAC_STREAM_CIRCULAR)
    {
      return dual
               ? stm32h7_dma_start_circular_tx_u32(&st->dma_tok, periph_addr,
                                                   bus_addr, count,
                                                   &st->dma_listener)
               : stm32h7_dma_start_circular_tx_u16(&st->dma_tok, periph_addr,
                                                   bus_addr, count,
                                                   &st->dma_listener);
    }

  return dual
           ? stm32h7_dma_start_oneshot_u32(&st->dma_tok, true, true,
                                           periph_addr, bus_addr, count,
                                           &st->dma_listener)
           : stm32h7_dma_start_oneshot_u16(&st->dma_tok, true, true,
                                           periph_addr, bus_addr, count,
                                           &st->dma_listener);
}

static os_result dac_stream_resolve_target(stm32h7_dac_hw *st,
                                           uint8_t channel,
                                           bool dual,
                                           uint32_t *out_dma_hal_ch,
                                           uintptr_t *out_periph_addr)
{
  const struct stm32h7_dac_driver_config *cfg = st->cfg;
  DAC_TypeDef *inst = cfg->instance;

  if (st->state == DAC_STATE_CLOSED || !cfg->has_dma ||
      st->tim == NULL || !st->dma_reserved)
    {
      return dac_res(OS_UNSUPPORTED);
    }

  if (st->hw_faulted)
    {
      return dac_res(OS_IO_ERROR);
    }

  if (st->state == DAC_STATE_STREAMING)
    {
      return dac_res(OS_BUSY);
    }

  if (dual)
    {
      if (cfg->channel_count != 2u)
        {
          return dac_res(OS_UNSUPPORTED);
        }
      *out_dma_hal_ch = DAC_CHANNEL_1;
      /* Official CMSIS DHR12RD address (LL has no dual-channel reg enum) */
      *out_periph_addr = (uintptr_t)&inst->DHR12RD;
      return OS_RESULT_OK;
    }

  if (channel != 0u || cfg->channel_count < 1u)
    {
      return dac_res(OS_UNSUPPORTED);
    }

  *out_dma_hal_ch = cfg->channels[0].hal_channel;
  *out_periph_addr = (uintptr_t)LL_DAC_DMA_GetRegAddr(
      inst, hal_ch_to_ll_ch(*out_dma_hal_ch),
      LL_DAC_DMA_REG_DATA_12BITS_RIGHT_ALIGNED);
  return OS_RESULT_OK;
}

static os_result dac_stream_arm_irq_and_dma(stm32h7_dac_hw *st,
                                            bool dual,
                                            uint32_t dma_hal_ch,
                                            uint32_t count,
                                            os_dac_stream_mode mode)
{
  DAC_TypeDef *inst = st->cfg->instance;
  irqstate_t flags;
  os_result rc;

  __HAL_DAC_CLEAR_FLAG(&st->hdac, DAC_FLAG_DMAUDR1 | DAC_FLAG_DMAUDR2);
  flags = spin_lock_irqsave(&st->lock);
  st->oneshot_tc_ns = 0u;
  st->oneshot_tc_seen = false;
  st->stream_circular = (mode == OS_DAC_STREAM_CIRCULAR);
  st->stream_dual = dual;
  st->active_count = count;
  spin_unlock_irqrestore(&st->lock, flags);

  OS_TRY(os_device_irq_attach(st->dev, 0u, &st->irq_listener));
  st->irq_attached = true;

  rc = os_device_irq_enable(st->dev);
  if (rc.code != OS_OK)
    {
      dac_detach_udr_irq(st);
      return rc;
    }

  /* For dual-channel DHR12RD streaming, DMAEN2 and DMAUDRIE2 MUST remain 0 */
  flags = spin_lock_irqsave(&st->lock);
  if (dual)
    {
      LL_DAC_DisableDMAReq(inst, LL_DAC_CHANNEL_2);
      __HAL_DAC_DISABLE_IT(&st->hdac, DAC_IT_DMAUDR2);
    }
  __HAL_DAC_ENABLE_IT(&st->hdac, hal_ch_to_it_udr(dma_hal_ch));
  LL_DAC_EnableDMAReq(inst, hal_ch_to_ll_ch(dma_hal_ch));
  __atomic_store_n(&st->dma_active, true, __ATOMIC_RELEASE);
  spin_unlock_irqrestore(&st->lock, flags);
  return OS_RESULT_OK;
}

static void dac_stop_stream_channel(stm32h7_dac_hw *st,
                                    bool dual,
                                    uint32_t dma_hal_ch)
{
  irqstate_t flags = spin_lock_irqsave(&st->lock);

  if (dual)
    {
      (void)HAL_DACEx_DualStop(&st->hdac);
    }
  else
    {
      (void)HAL_DAC_Stop(&st->hdac, dma_hal_ch);
    }
  spin_unlock_irqrestore(&st->lock, flags);
}

static os_result dac_stream_launch_output(stm32h7_dac_hw *st,
                                          bool dual,
                                          uint32_t dma_hal_ch)
{
  irqstate_t flags;
  HAL_StatusTypeDef hal_rc;
  os_result rc;

  flags = spin_lock_irqsave(&st->lock);
  hal_rc = dual ? HAL_DACEx_DualStart(&st->hdac)
                : HAL_DAC_Start(&st->hdac, dma_hal_ch);
  spin_unlock_irqrestore(&st->lock, flags);
  if (hal_rc != HAL_OK)
    {
      return dac_err(OS_IO_ERROR, OS_DAC_ERR_HW_FAULT);
    }

  /* H7: Wait worst-case tWAKEUP before releasing TIMx_TRGO */
  up_udelay(STM32H7_DAC_TWAKEUP_US);
#ifdef CONFIG_STM32H7_TIM
  rc = stm32h7_tim_trgo_start(st->tim);
#else
  rc = dac_res(OS_CONFIG_CONFLICT);
#endif
  if (rc.code != OS_OK)
    {
      dac_stop_stream_channel(st, dual, dma_hal_ch);
      return dac_err(rc.code, OS_DAC_ERR_TRIGGER_FAULT);
    }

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
  uint32_t dma_hal_ch = 0u;
  uintptr_t periph_addr = 0u;
  os_result dma_rc = OS_RESULT_OK;
  os_result rc;

  OS_TRY(dac_stream_resolve_target(st, channel, dual,
                                   &dma_hal_ch, &periph_addr));
  if (st->trigger_dirty)
    {
      OS_TRY(dac_require_idle(st));
    }
  rc = dac_reconfig_trigger(st, dual, st->cfg->tim_trigger, true, false);
  if (rc.code != OS_OK)
    {
      goto err_restore_none;
    }

  rc = dac_stream_arm_irq_and_dma(st, dual, dma_hal_ch, count, mode);
  if (rc.code != OS_OK)
    {
      goto err_restore_none;
    }

  rc = dac_start_dma_tx(st, dual, mode, periph_addr, bus_addr, count);
  if (rc.code != OS_OK)
    {
      goto err_disable_dma_it;
    }

  rc = dac_stream_launch_output(st, dual, dma_hal_ch);
  if (rc.code != OS_OK)
    {
      goto err_stop_dma;
    }

  st->state = DAC_STATE_STREAMING;
  return OS_RESULT_OK;

err_stop_dma:
  dac_disarm_and_clear_udr(st, dma_hal_ch);
  (void)stm32h7_dma_stop_sync(&st->dma_tok, count);
  dma_rc = dac_check_dma_quiesced(st);
  if (dma_rc.code == OS_BUSY)
    {
      os_deadline drain_dl = OS_DEADLINE_MS(50u);

      while (dma_rc.code == OS_BUSY && !os_typed_deadline_expired(drain_dl))
        {
          os_typed_sleep_us(1000u);
          (void)stm32h7_dma_stop_sync(&st->dma_tok, count);
          dma_rc = dac_check_dma_quiesced(st);
        }
    }
  if (dma_rc.code != OS_OK)
    {
      st->hw_faulted = true;
      rc = dac_res(OS_IO_ERROR);
    }
  goto err_detach_irq;
err_disable_dma_it:
  dac_disarm_and_clear_udr(st, dma_hal_ch);
err_detach_irq:
  dac_detach_udr_irq(st);
err_restore_none:
  if (dma_rc.code == OS_OK && !st->hw_faulted)
    {
      os_result rest_rc = dac_reconfig_trigger(st, dual, DAC_TRIGGER_NONE,
                                               false, true);
      if (rest_rc.code != OS_OK)
        {
          st->trigger_dirty = true;
          st->trigger_dirty_dual = dual;
        }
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
  uint64_t guard_us;
  uint64_t guard_ns;
  uint64_t now_ns;
  uint64_t elapsed_ns;
  irqstate_t flags;

  flags = spin_lock_irqsave(&st->lock);
  tc_seen = st->oneshot_tc_seen;
  tc_ns = st->oneshot_tc_ns;
  spin_unlock_irqrestore(&st->lock, flags);

  hz = st->fam_cfg->stream_sample_hz;
  if (st->stream_circular || !tc_seen || hz == 0u)
    {
      return;
    }

  /* H6: 1-TRGO pipeline guard window so samples[N-1] latches DHR -> DOR */
  guard_us = (UINT64_C(1000000) + (uint64_t)hz - UINT64_C(1)) /
             (uint64_t)hz + UINT64_C(2);
  guard_ns = guard_us * UINT64_C(1000);
  now_ns = os_typed_now_ns();
  elapsed_ns = (now_ns >= tc_ns) ? (now_ns - tc_ns) : 0u;
  if (elapsed_ns >= guard_ns)
    {
      return;
    }

  if (guard_us <= UINT64_C(1000))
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
              up_udelay((uint32_t)((rem_ns + UINT64_C(999)) / UINT64_C(1000)));
            }
        }
      return;
    }

  while (elapsed_ns < guard_ns && !os_typed_deadline_expired(deadline))
    {
      uint64_t left_us = (guard_ns - elapsed_ns + UINT64_C(999)) /
                         UINT64_C(1000);
      uint32_t slice_us = (left_us > UINT64_C(1000)) ? 1000u : (uint32_t)left_us;
      os_typed_sleep_us(slice_us);
      now_ns = os_typed_now_ns();
      elapsed_ns = (now_ns >= tc_ns) ? (now_ns - tc_ns) : 0u;
    }
}

static os_result dac_stream_stop_internal(stm32h7_dac_hw *st,
                                          os_deadline deadline,
                                          bool restore_immediate)
{
  os_result first_err = OS_RESULT_OK;
  os_result rc;
  bool was_dual;
  uint32_t prev_count;

  if (st->state != DAC_STATE_STREAMING)
    {
      return OS_RESULT_OK;
    }

  was_dual = st->stream_dual;
  prev_count = st->active_count;

  /* 1. H6 One-Shot final-sample TRGO latch guard window */
  dac_wait_oneshot_latch_window(st, deadline);
  {
    irqstate_t flags = spin_lock_irqsave(&st->lock);
    st->oneshot_tc_seen = false;
    st->oneshot_tc_ns = 0u;
    spin_unlock_irqrestore(&st->lock, flags);
  }

  /* 2. Stop TIMx_TRGO trigger source first */
#ifdef CONFIG_STM32H7_TIM
  if (st->tim != NULL)
    {
      rc = stm32h7_tim_trgo_stop(st->tim);
      if (rc.code != OS_OK)
        {
          first_err = dac_err(rc.code, OS_DAC_ERR_TRIGGER_FAULT);
        }
    }
#endif

  /* 3. Mask UDR IT, disable/detach NVIC IRQ, and disarm DMA requests */
  dac_disable_all_dma_and_udr_it(st);
  dac_detach_udr_irq(st);

  /* 4. Synchronously stop shared DMA stream and clear any latched UDR flag */
  if (st->dma_reserved)
    {
      (void)stm32h7_dma_stop_sync(&st->dma_tok, prev_count);
    }

  {
    irqstate_t flags = spin_lock_irqsave(&st->lock);
    __HAL_DAC_CLEAR_FLAG(&st->hdac, DAC_FLAG_DMAUDR1 | DAC_FLAG_DMAUDR2);
    spin_unlock_irqrestore(&st->lock, flags);
  }

  if (st->dma_reserved)
    {
      os_result dma_rc = dac_check_dma_quiesced(st);
      if (dma_rc.code != OS_OK)
        {
          return dma_rc;
        }
    }

  /* 5. Restore DAC_TRIGGER_NONE + tWAKEUP only when staying open (skip on
   * close() so channels do not briefly re-enable before HAL_DAC_DeInit).
   */
  if (restore_immediate)
    {
      rc = dac_reconfig_trigger(st, was_dual, DAC_TRIGGER_NONE, true, true);
      if (first_err.code == OS_OK && rc.code != OS_OK)
        {
          first_err = rc;
        }
    }

  if (first_err.code == OS_OK)
    {
      st->state = DAC_STATE_IDLE;
      st->stream_circular = false;
      st->stream_dual = false;
      st->active_count = 0u;
      st->oneshot_tc_seen = false;
      st->oneshot_tc_ns = 0u;
      st->trigger_dirty = false;
      st->trigger_dirty_dual = false;
    }
  return first_err;
}

static os_result dac_stream_stop(os_dac_backend *hw, os_deadline deadline)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(hw, stm32h7_dac_hw, backend);

  return dac_stream_stop_internal(st, deadline, true);
}

static os_result dac_close(os_dac_backend *hw, os_deadline deadline)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(hw, stm32h7_dac_hw, backend);
  os_result first_err = OS_RESULT_OK;
  os_result td_rc;

  if (st->state == DAC_STATE_CLOSED)
    {
      return OS_RESULT_OK;
    }

  if (st->state == DAC_STATE_STREAMING)
    {
      first_err = dac_stream_stop_internal(st, deadline, false);
      if (st->state == DAC_STATE_STREAMING)
        {
          return first_err;
        }
    }

  td_rc = dac_teardown_hw(st, true);
  if (td_rc.code != OS_OK)
    {
      return td_rc;
    }

  st->trigger_dirty = false;
  st->trigger_dirty_dual = false;
  st->state = DAC_STATE_CLOSED;
  return first_err;
}

static os_result dac_shutdown(os_dac_backend *hw)
{
  stm32h7_dac_hw *st = OS_CONTAINER_OF(hw, stm32h7_dac_hw, backend);
  os_result rc = dac_close(hw, OS_DEADLINE_MS(20u));

#ifdef CONFIG_STM32H7_TIM
  if (rc.code == OS_OK && st->tim != NULL)
    {
      stm32h7_tim_release_trgo(st->tim);
      st->tim = NULL;
    }
#else
  (void)st;
#endif

  return rc;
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
 * ========================================================================= */

static os_result dac_validate_channels(
    const struct stm32h7_dac_driver_config *cfg,
    const os_dac_family_config_t *fam_cfg,
    bool *out_has_buffered)
{
  bool has_buffered = false;
  uint8_t i;

  if (cfg->instance != DAC1 || cfg->channels == NULL ||
      (cfg->channel_count != 1u && cfg->channel_count != 2u) ||
      fam_cfg->channel_count != cfg->channel_count ||
      fam_cfg->resolution_bits != 12u ||
      fam_cfg->full_scale_code != 4095u ||
      fam_cfg->vref_mv < STM32H7_DAC_MIN_VREF_MV ||
      fam_cfg->vref_mv > STM32H7_DAC_MAX_VREF_MV)
    {
      return dac_res(OS_CONFIG_CONFLICT);
    }

  for (i = 0u; i < (uint8_t)cfg->channel_count; i++)
    {
      const stm32h7_dac_hw_channel *ch = &cfg->channels[i];
      if ((ch->hal_channel != DAC_CHANNEL_1 && ch->hal_channel != DAC_CHANNEL_2) ||
          ch->output_mode > (uint8_t)OS_DAC_OUTPUT_INTERNAL_SAMPLE_HOLD ||
          ch->sh_sample_time > 1023u ||
          ch->sh_hold_time > 1023u ||
          os_dac_unpack_output_mode(fam_cfg->output_modes_packed, i) !=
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

  *out_has_buffered = has_buffered;
  return OS_RESULT_OK;
}

static os_result dac_validate_dma_config(
    const os_device_desc *dev,
    const struct stm32h7_dac_driver_config *cfg,
    const os_dac_family_config_t *fam_cfg,
    stm32h7_tim_host **out_tim)
{
  if (!cfg->has_dma)
    {
      if (cfg->trigger_tim != NULL || cfg->tim_trigger != 0u ||
          fam_cfg->dma_master_id != 0u ||
          fam_cfg->max_stream_samples != 0u ||
          fam_cfg->stream_sample_hz != 0u ||
          stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 0u)
        {
          return dac_res(OS_CONFIG_CONFLICT);
        }
      *out_tim = NULL;
      return OS_RESULT_OK;
    }

#ifndef CONFIG_STM32H7_TIM
  (void)dev;
  *out_tim = NULL;
  return dac_res(OS_CONFIG_CONFLICT);
#else
  {
    const stm32h7_dma_route_hw_config *dma_cfg = NULL;
    const uint64_t dma12_mask = (UINT64_C(1) << STM32H7_DMA1_MASTER_ID) |
                                (UINT64_C(1) << STM32H7_DMA2_MASTER_ID);
    stm32h7_tim_host *tim;
    os_dma_token tmp_tok;
    uint32_t expected_trig;
    uint32_t expected_req;

    if (cfg->trigger_tim == NULL ||
        fam_cfg->max_stream_samples == 0u ||
        fam_cfg->max_stream_samples > UINT16_MAX ||
        fam_cfg->stream_sample_hz == 0u ||
        fam_cfg->stream_sample_hz > STM32H7_DAC_MAX_SAMPLE_HZ)
      {
        return dac_res(OS_CONFIG_CONFLICT);
      }

    tim = stm32h7_tim_find_by_device(cfg->trigger_tim);
    if (tim == NULL || !stm32h7_tim_is_trgo_update(tim))
      {
        return dac_res(OS_DEPENDENCY_FAILED);
      }

    expected_trig =
        expected_tim_trigger_for_instance(stm32h7_tim_get_instance_number(tim));
    if (expected_trig == 0u || cfg->tim_trigger != expected_trig ||
        stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 1u ||
        !stm32h7_probe_check_irq(dev, 0u, TIM6_DAC_IRQn))
      {
        return dac_res(OS_CONFIG_CONFLICT);
      }

    expected_req = (cfg->channels[0].hal_channel == DAC_CHANNEL_1)
                     ? DMA_REQUEST_DAC1_CH1
                     : DMA_REQUEST_DAC1_CH2;
    if (!stm32h7_validate_dma_route(dev, 0u, dma12_mask, &dma_cfg) ||
        dma_cfg->is_bdma ||
        dma_cfg->request != expected_req ||
        fam_cfg->dma_master_id != (uint8_t)dma_cfg->master_id)
      {
        return dac_res(OS_CONFIG_CONFLICT);
      }

    memset(&tmp_tok, 0, sizeof(tmp_tok));
    OS_TRY(os_device_dma_token(dev, 0u, &tmp_tok));
    *out_tim = tim;
    return OS_RESULT_OK;
  }
#endif
}

static os_result stm32h7_dac_probe(
    const os_device_desc *dev,
    const struct stm32h7_dac_driver_config *cfg)
{
  const os_dac_family_config_t *fam_cfg;
  stm32h7_dac_hw *st;
  stm32h7_tim_host *tim = NULL;
  bool has_buffered = false;
  uint32_t expected_caps;

  if (dev == NULL || cfg == NULL || dev->family != OS_FAMILY_DAC ||
      dev->family_config == NULL || dev->drv_priv == 0u)
    {
      return dac_res(OS_INVALID_ARGUMENT);
    }

  fam_cfg = (const os_dac_family_config_t *)(uintptr_t)dev->family_config;
  OS_TRY(dac_validate_channels(cfg, fam_cfg, &has_buffered));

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

  OS_TRY(dac_validate_dma_config(dev, cfg, fam_cfg, &tim));

#ifdef CONFIG_STM32H7_TIM
  if (tim != NULL)
    {
      OS_TRY(stm32h7_tim_claim_trgo(tim));
    }
#endif

  st = (stm32h7_dac_hw *)(uintptr_t)dev->drv_priv;
  memset(st, 0, sizeof(*st));
  spin_lock_init(&st->lock);
  st->backend.ops = &g_stm32h7_dac_ops;
  st->dev = dev;
  st->cfg = cfg;
  st->fam_cfg = fam_cfg;
  st->tim = tim;
  st->state = DAC_STATE_CLOSED;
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

  if (os_dac_register_device(dev, &st->backend).code != OS_OK)
    {
      memset(st, 0, sizeof(*st));
#ifdef CONFIG_STM32H7_TIM
      if (tim != NULL)
        {
          stm32h7_tim_release_trgo(tim);
        }
#endif
      return dac_res(OS_CONFIG_CONFLICT);
    }

  return OS_RESULT_OK;
}

static uintptr_t stm32h7_dac_exclusive_mmio(
    const struct stm32h7_dac_driver_config *cfg)
{
  return (uintptr_t)cfg->instance;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_dac_driver,
                       struct stm32h7_dac_driver_config,
                       stm32h7_dac_priv_storage,
                       stm32h7_dac_probe,
                       0u,
                       1u,
                       stm32h7_dac_exclusive_mmio);
