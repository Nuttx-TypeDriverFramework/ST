/* STM32H7 HAL/LL-First Continuous Waveform ADC Stream Driver
 *
 * Implements stm32h7_adc_stream_driver (OS_FAMILY_ADC_STREAM, Stage 30,
 * IsSessionParked = true): TIMx_TRGO + ADC1/2/3 scan + 16-bit Circular
 * DMA/BDMA continuous capture. V5 vs V5_V90 differences and shared core
 * helpers live in stm32h7_adc_ip.h / stm32h7_adc.c.
 */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/typed/adc_stream.h>
#include <nuttx/typed/backend/adc_stream.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_adc.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_dma.h>
#include <arch/chip/stm32h7_tim.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_adc.h>

#include "stm32h7_adc_ip.h"
#include "stm32h7_res_helpers.h"

#if defined(CONFIG_STM32H7_ADC_STREAM) && defined(CONFIG_OS_DMA)

typedef enum stm32h7_adc_stream_state
{
  ADC_STREAM_CLOSED  = 0u,
  ADC_STREAM_OPENED  = 1u,
  ADC_STREAM_RUNNING = 2u
} stm32h7_adc_stream_state;

typedef struct stm32h7_adc_stream_hw
{
  os_adc_stream_backend                          backend;
  const os_device_desc                          *dev;
  const struct stm32h7_adc_stream_driver_config *cfg;
  stm32h7_tim_host                              *tim;
  ADC_HandleTypeDef                              hadc;
  os_dma_token                                   dma_tok;
  stm32h7_dma_listener                           dma_listener;
  stm32h7_adc_irq_target                         irq_target;
  uint16_t                                      *active_ring_buf;
  uintptr_t                                      active_ring_dma_addr;
  uint32_t                                       ring_samples;
  uint8_t                                        dma_master_id;
  stm32h7_adc_stream_state                       state;
  bool                                           ring_heap_owned;
  bool                                           calibrated;
  bool                                           dma_active;
  bool                                           hw_faulted;
} stm32h7_adc_stream_hw;

_Static_assert(sizeof(stm32h7_adc_stream_hw) <=
               sizeof(stm32h7_adc_stream_priv_storage),
               "stm32h7_adc_stream_priv_storage too small");
_Static_assert(_Alignof(stm32h7_adc_stream_hw) <=
               _Alignof(stm32h7_adc_stream_priv_storage),
               "stm32h7_adc_stream_priv_storage alignment insufficient");

static void adc_stream_release_ring(stm32h7_adc_stream_hw *stream)
{
  if (stream->ring_heap_owned && stream->active_ring_buf != NULL)
    {
      (void)os_dma_free((uint8_t *)stream->active_ring_buf);
    }

  stream->active_ring_buf = NULL;
  stream->active_ring_dma_addr = 0u;
  stream->ring_heap_owned = false;
}

static os_result adc_stream_acquire_ring(stm32h7_adc_stream_hw *stream)
{
  const struct stm32h7_adc_stream_driver_config *cfg = stream->cfg;
  os_result rc;

  if (cfg->ring_buf != NULL)
    {
      uintptr_t bus_addr = 0u;

      rc = os_dma_resolve_range(stream->dma_master_id,
                                (uintptr_t)cfg->ring_buf,
                                (size_t)cfg->ring_bytes,
                                OS_MEMORY_ACCESS_WRITE,
                                &bus_addr);
      if (rc.code != OS_OK)
        {
          return rc;
        }

      stream->active_ring_buf = cfg->ring_buf;
      stream->active_ring_dma_addr = bus_addr;
      stream->ring_heap_owned = false;
      return OS_RESULT_OK;
    }

  {
    uint8_t *alloc_cpu = NULL;
    uintptr_t alloc_dma = 0u;

    rc = os_dma_alloc(stream->dma_master_id,
                      OS_DMA_ALLOC_FAST,
                      (size_t)cfg->ring_bytes,
                      stm32h7_adc_cache_line_bytes(),
                      &alloc_cpu,
                      &alloc_dma);
    if (rc.code != OS_OK)
      {
        return rc;
      }

    stream->active_ring_buf = (uint16_t *)(uintptr_t)alloc_cpu;
    stream->active_ring_dma_addr = alloc_dma;
    stream->ring_heap_owned = true;
    return OS_RESULT_OK;
  }
}

static void on_stream_dma_event(stm32h7_dma_listener *self, uint32_t events)
{
  stm32h7_adc_stream_hw *stream =
      OS_CONTAINER_OF(self, stm32h7_adc_stream_hw, dma_listener);
  os_adc_stream_dev *owner;

  if (stm32h7_dma_is_event_stale(&stream->dma_tok) ||
      !__atomic_load_n(&stream->dma_active, __ATOMIC_ACQUIRE))
    {
      return;
    }

  if ((events & STM32H7_DMA_EV_ERROR) != 0u &&
      stream->cfg != NULL && stream->cfg->instance != NULL)
    {
      ADC_TypeDef *inst = stream->cfg->instance;

      /* Mask & clear OVR immediately so a stopped DMA stream never triggers
       * a continuous single-channel OVR IRQ storm before close() stops TIM.
       */
      LL_ADC_DisableIT_OVR(inst);
      LL_ADC_ClearFlag_OVR(inst);
      __DSB();
    }

  owner = __atomic_load_n(&stream->backend.owner, __ATOMIC_ACQUIRE);
  if (owner == NULL)
    {
      return;
    }

  if ((events & (STM32H7_DMA_EV_HT | STM32H7_DMA_EV_TC)) ==
      (STM32H7_DMA_EV_HT | STM32H7_DMA_EV_TC))
    {
      uint32_t ndtr = stm32h7_dma_get_ndtr(&stream->dma_tok);
      bool tc_first = (ndtr > 0u && ndtr <= (stream->ring_samples / 2u));

      os_adc_stream_backend_notify_half(owner, tc_first);
      os_adc_stream_backend_notify_half(owner, !tc_first);
    }
  else if ((events & STM32H7_DMA_EV_HT) != 0u)
    {
      os_adc_stream_backend_notify_half(owner, false);
    }
  else if ((events & STM32H7_DMA_EV_TC) != 0u)
    {
      os_adc_stream_backend_notify_half(owner, true);
    }

  if ((events & STM32H7_DMA_EV_ERROR) != 0u)
    {
      os_adc_stream_backend_notify_error(owner, OS_ADC_STREAM_HW_ERROR);
    }
}

static void on_stream_adc_irq(stm32h7_adc_irq_target *self)
{
  stm32h7_adc_stream_hw *stream =
      OS_CONTAINER_OF(self, stm32h7_adc_stream_hw, irq_target);
  ADC_TypeDef *inst = stream->cfg->instance;

  if (LL_ADC_IsActiveFlag_OVR(inst) != 0u &&
      LL_ADC_IsEnabledIT_OVR(inst) != 0u)
    {
      os_adc_stream_dev *owner =
          __atomic_load_n(&stream->backend.owner, __ATOMIC_ACQUIRE);

      LL_ADC_ClearFlag_OVR(inst);
      if (stream->cfg->channel_count > 1u)
        {
          /* Multi-channel scan OVR permanently skews channel-to-DMA phase.
           * Mask OVR to prevent an IRQ storm and report unrecoverable error.
           */
          LL_ADC_DisableIT_OVR(inst);
          if (owner != NULL)
            {
              os_adc_stream_backend_notify_error(owner,
                                                 OS_ADC_STREAM_HW_ERROR);
            }
        }
      else if (owner != NULL)
        {
          os_adc_stream_backend_notify_error(owner,
                                             OS_ADC_STREAM_OVERRUN);
        }
    }
}

static os_result adc_stream_close(os_adc_stream_backend *hw,
                                  os_deadline deadline);

static os_result adc_stream_open(os_adc_stream_backend *hw,
                                 uint16_t **out_ring_buf,
                                 uint32_t *out_ring_samples)
{
  stm32h7_adc_stream_hw *stream =
      OS_CONTAINER_OF(hw, stm32h7_adc_stream_hw, backend);
  const struct stm32h7_adc_stream_driver_config *cfg = stream->cfg;
  stm32h7_adc_hal_init_params params;
  uint32_t single_diff;
  os_result rc;

  if (out_ring_buf == NULL || out_ring_samples == NULL)
    {
      return STM32H7_ADC_RES(OS_INVALID_ARGUMENT);
    }

  if (stream->hw_faulted)
    {
      return STM32H7_ADC_RES(OS_IO_ERROR);
    }

  if (stream->state != ADC_STREAM_CLOSED)
    {
      OS_TRY(adc_stream_close(hw, OS_DEADLINE_IMMEDIATE));
    }

  rc = adc_stream_acquire_ring(stream);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  rc = os_device_clock_enable(stream->dev);
  if (rc.code != OS_OK)
    {
      goto err_ring;
    }

  rc = os_device_dma_reserve(stream->dev);
  if (rc.code != OS_OK)
    {
      goto err_clk;
    }

  rc = os_device_dma_token(stream->dev, 0u, &stream->dma_tok);
  if (rc.code != OS_OK)
    {
      goto err_dma;
    }

  params.instance            = cfg->instance;
  params.channel_count       = cfg->channel_count;
  params.ext_trig_conv       = cfg->extsel;
  params.ext_trig_edge       = ADC_EXTERNALTRIGCONVEDGE_RISING;
  params.overrun             = ADC_OVR_DATA_PRESERVED;
  params.dma_mode            = STM32H7_ADC_IP_DMA_CIRCULAR;
  params.resolution_bits     = cfg->resolution_bits;
  params.is_adc3_v90         = cfg->is_adc3_v90;
  params.low_power_auto_wait = false;

  rc = stm32h7_adc_init_hal(&stream->hadc, &params);
  if (rc.code != OS_OK)
    {
      goto err_dma;
    }

  single_diff = cfg->channels[0].differential ? ADC_DIFFERENTIAL_ENDED
                                              : ADC_SINGLE_ENDED;
  rc = stm32h7_adc_calibrate_hw(&stream->hadc,
                                cfg->is_adc3_v90,
                                false,
                                single_diff,
                                OS_DEADLINE_MS(20),
                                &stream->calibrated);
  if (rc.code != OS_OK)
    {
      goto err_deinit;
    }

  rc = stm32h7_adc_config_channels_hw(&stream->hadc,
                                      cfg->is_adc3_v90,
                                      cfg->instance_number == 3u,
                                      cfg->channels,
                                      cfg->channel_count);
  if (rc.code != OS_OK)
    {
      goto err_deinit;
    }

  rc = stm32h7_adc_enable_hw(cfg->instance, OS_DEADLINE_MS(20));
  if (rc.code != OS_OK)
    {
      goto err_deinit;
    }

  /* Initial ring DCache invalidation is owned by core adc_stream.c via
   * os_dma_rearm_circular_rx() right after open() returns.
   */
  stream->state = ADC_STREAM_OPENED;
  *out_ring_buf = stream->active_ring_buf;
  *out_ring_samples = stream->ring_samples;
  return OS_RESULT_OK;

err_deinit:
  (void)stm32h7_adc_disable_hw(cfg->instance, OS_DEADLINE_MS(10));
  (void)HAL_ADC_DeInit(&stream->hadc);
  stream->calibrated = false;
err_dma:
  os_device_dma_release(stream->dev);
  memset(&stream->dma_tok, 0, sizeof(stream->dma_tok));
err_clk:
  os_device_clock_disable(stream->dev);
err_ring:
  adc_stream_release_ring(stream);
  return rc;
}

static os_result adc_stream_start(os_adc_stream_backend *hw)
{
  stm32h7_adc_stream_hw *stream =
      OS_CONTAINER_OF(hw, stm32h7_adc_stream_hw, backend);
  const struct stm32h7_adc_stream_driver_config *cfg = stream->cfg;
  ADC_TypeDef *inst = cfg->instance;
  uintptr_t dr_addr;
  os_result rc;

  if (stream->state == ADC_STREAM_CLOSED)
    {
      return STM32H7_ADC_RES(OS_INVALID_CONTEXT);
    }

  if (stream->hw_faulted)
    {
      return STM32H7_ADC_RES(OS_IO_ERROR);
    }

  if (stream->state == ADC_STREAM_RUNNING)
    {
      return STM32H7_ADC_RES(OS_BUSY);
    }

  rc = stm32h7_adc_irq_register(cfg->instance_number,
                                cfg->irqn,
                                cfg->irq_priority,
                                &stream->irq_target);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  dr_addr = LL_ADC_DMA_GetRegAddr(inst, LL_ADC_DMA_REG_REGULAR_DATA);
  __atomic_store_n(&stream->dma_active, true, __ATOMIC_RELEASE);
  rc = stm32h7_dma_start_circular_rx_u16(&stream->dma_tok,
                                         dr_addr,
                                         stream->active_ring_dma_addr,
                                         stream->ring_samples,
                                         &stream->dma_listener);
  if (rc.code != OS_OK)
    {
      goto err_irq;
    }

  stm32h7_adc_ip_v90_dma_arm(inst, cfg->is_adc3_v90, true);
  LL_ADC_ClearFlag_EOC(inst);
  LL_ADC_ClearFlag_EOS(inst);
  LL_ADC_ClearFlag_OVR(inst);
  LL_ADC_EnableIT_OVR(inst);
  LL_ADC_REG_StartConversion(inst);

  /* LAST step: release TIMx_TRGO so zero spurious triggers occur */
  rc = stm32h7_tim_trgo_start(stream->tim);
  if (rc.code != OS_OK)
    {
      LL_ADC_DisableIT_OVR(inst);
      (void)stm32h7_adc_stop_conversion_hw(inst, OS_DEADLINE_MS(10));
      stm32h7_adc_ip_v90_dma_disarm(inst, cfg->is_adc3_v90);
      __atomic_store_n(&stream->dma_active, false, __ATOMIC_RELEASE);
      (void)stm32h7_dma_stop_sync(&stream->dma_tok, stream->ring_samples);
      if (stm32h7_dma_pair_status(&stream->dma_tok, NULL) == OS_IO_ERROR)
        {
          stream->hw_faulted = true;
        }
      goto err_irq;
    }

  stream->state = ADC_STREAM_RUNNING;
  return OS_RESULT_OK;

err_irq:
  __atomic_store_n(&stream->dma_active, false, __ATOMIC_RELEASE);
  stm32h7_adc_irq_unregister(cfg->instance_number, &stream->irq_target);
  return rc;
}

static os_result adc_stream_close(os_adc_stream_backend *hw,
                                  os_deadline deadline)
{
  stm32h7_adc_stream_hw *stream =
      OS_CONTAINER_OF(hw, stm32h7_adc_stream_hw, backend);
  const struct stm32h7_adc_stream_driver_config *cfg = stream->cfg;
  ADC_TypeDef *inst;
  bool dma_stopped = false;

  if (stream->state == ADC_STREAM_CLOSED || cfg == NULL)
    {
      return OS_RESULT_OK;
    }

  inst = cfg->instance;

  if (stream->state == ADC_STREAM_RUNNING)
    {
      /* Exact reverse shutdown order: TIM stop -> IRQ off -> ADSTP -> DMA stop */
      (void)stm32h7_tim_trgo_stop(stream->tim);
      LL_ADC_DisableIT_OVR(inst);
      stm32h7_adc_irq_unregister(cfg->instance_number, &stream->irq_target);
      (void)stm32h7_adc_stop_conversion_hw(inst, deadline);
      stm32h7_adc_ip_v90_dma_disarm(inst, cfg->is_adc3_v90);
      __atomic_store_n(&stream->dma_active, false, __ATOMIC_RELEASE);
      (void)stm32h7_dma_stop_sync(&stream->dma_tok, stream->ring_samples);
      dma_stopped = true;
      stream->state = ADC_STREAM_OPENED;
    }

  (void)stm32h7_adc_disable_hw(inst, deadline);
  LL_ADC_ClearFlag_EOC(inst);
  LL_ADC_ClearFlag_EOS(inst);
  LL_ADC_ClearFlag_OVR(inst);

  if (stream->dma_tok.provider != NULL)
    {
      os_status_code code;

      __atomic_store_n(&stream->dma_active, false, __ATOMIC_RELEASE);
      if (!dma_stopped)
        {
          (void)stm32h7_dma_stop_sync(&stream->dma_tok, stream->ring_samples);
        }

      code = stm32h7_dma_pair_status(&stream->dma_tok, NULL);
      if (code != OS_OK)
        {
          if (code == OS_IO_ERROR)
            {
              stream->hw_faulted = true;
            }
          return STM32H7_ADC_RES(code);
        }
    }

  (void)HAL_ADC_DeInit(&stream->hadc);
  stream->calibrated = false;

  os_device_dma_release(stream->dev);
  memset(&stream->dma_tok, 0, sizeof(stream->dma_tok));

  os_device_clock_disable(stream->dev);
  adc_stream_release_ring(stream);
  stream->state = ADC_STREAM_CLOSED;
  return OS_RESULT_OK;
}

static os_result adc_stream_get_calibrated(os_adc_stream_backend *hw,
                                           bool *out_calibrated)
{
  stm32h7_adc_stream_hw *stream =
      OS_CONTAINER_OF(hw, stm32h7_adc_stream_hw, backend);

  if (out_calibrated == NULL)
    {
      return STM32H7_ADC_RES(OS_INVALID_ARGUMENT);
    }

  *out_calibrated = stream->calibrated;
  return OS_RESULT_OK;
}

static os_result adc_stream_shutdown(os_adc_stream_backend *hw)
{
  stm32h7_adc_stream_hw *stream =
      OS_CONTAINER_OF(hw, stm32h7_adc_stream_hw, backend);
  os_result rc = adc_stream_close(hw, OS_DEADLINE_MS(20));

  if (rc.code == OS_OK && stream->tim != NULL)
    {
      stm32h7_tim_release_trgo(stream->tim);
      stream->tim = NULL;
    }

  return rc;
}

static const os_adc_stream_backend_ops g_stm32h7_adc_stream_ops =
{
  .open           = adc_stream_open,
  .start          = adc_stream_start,
  .close          = adc_stream_close,
  .get_calibrated = adc_stream_get_calibrated,
  .shutdown       = adc_stream_shutdown
};

static os_result adc_stream_validate_cfg(
    const os_device_desc *dev,
    const struct stm32h7_adc_stream_driver_config *cfg,
    const os_adc_stream_family_config_t *fam_cfg,
    uint8_t *out_dma_master_id,
    uint32_t *out_samples,
    stm32h7_tim_host **out_tim)
{
  stm32h7_adc_base_cfg base_cfg;
  os_adc_input_mode exp_mode;
  uint32_t exp_full_scale;
  uint32_t expected_extsel;
  uint64_t expected_samples;
  uint32_t expected_bytes;
  size_t line_bytes = stm32h7_adc_cache_line_bytes();
  stm32h7_tim_host *tim;
  os_result rc;

  base_cfg.instance        = cfg->instance;
  base_cfg.instance_number = cfg->instance_number;
  base_cfg.irqn            = cfg->irqn;
  base_cfg.irq_priority    = cfg->irq_priority;
  base_cfg.resolution_bits = cfg->resolution_bits;
  base_cfg.is_adc3_v90     = cfg->is_adc3_v90;
  base_cfg.require_dma     = true;

  rc = stm32h7_adc_validate_base_cfg(dev, &base_cfg, out_dma_master_id);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  if (!stm32h7_adc_hw_channels_valid(cfg->instance_number == 3u,
                                     cfg->channels,
                                     cfg->channel_count,
                                     false))
    {
      return STM32H7_ADC_RES(OS_INVALID_ARGUMENT);
    }

  exp_mode = cfg->channels[0].differential ? OS_ADC_INPUT_DIFFERENTIAL
                                           : OS_ADC_INPUT_SINGLE_ENDED;
  exp_full_scale = (UINT32_C(1) << cfg->resolution_bits) - 1u;
  if (fam_cfg->resolution_bits != cfg->resolution_bits ||
      fam_cfg->channel_count != cfg->channel_count ||
      fam_cfg->input_mode != exp_mode ||
      fam_cfg->full_scale_code != exp_full_scale ||
      fam_cfg->vref_uv < STM32H7_ADC_MIN_VREF_UV ||
      fam_cfg->vref_uv > STM32H7_ADC_MAX_VREF_UV ||
      fam_cfg->actual_sample_hz == 0u ||
      fam_cfg->ring_frames < 2u || (fam_cfg->ring_frames & 1u) != 0u)
    {
      return STM32H7_ADC_RES(OS_CONFIG_CONFLICT);
    }

  expected_samples = (uint64_t)fam_cfg->ring_frames * (uint64_t)cfg->channel_count;
  if (expected_samples == 0u || expected_samples > UINT16_MAX)
    {
      return STM32H7_ADC_RES(OS_INVALID_ARGUMENT);
    }

  expected_bytes = (uint32_t)expected_samples * (uint32_t)sizeof(uint16_t);
  if (cfg->ring_bytes != expected_bytes ||
      (cfg->ring_buf != NULL &&
       (((uintptr_t)cfg->ring_buf) % line_bytes) != 0u) ||
      (((size_t)(expected_bytes / 2u)) % line_bytes) != 0u)
    {
      return STM32H7_ADC_RES(OS_ALIGNMENT_ERROR);
    }

  if (cfg->ring_buf != NULL)
    {
      uintptr_t bus_addr = 0u;

      rc = os_dma_resolve_range(*out_dma_master_id,
                                (uintptr_t)cfg->ring_buf,
                                (size_t)cfg->ring_bytes,
                                OS_MEMORY_ACCESS_WRITE,
                                &bus_addr);
      if (rc.code != OS_OK)
        {
          return rc;
        }
    }

  tim = stm32h7_tim_find_by_device(cfg->trigger_tim);
  if (tim == NULL || !stm32h7_tim_is_trgo_update(tim))
    {
      return STM32H7_ADC_RES(OS_DEPENDENCY_FAILED);
    }

  expected_extsel =
      stm32h7_adc_expected_extsel_for_tim(stm32h7_tim_get_instance_number(tim));
  if (expected_extsel == 0u || cfg->extsel != expected_extsel)
    {
      return STM32H7_ADC_RES(OS_CONFIG_CONFLICT);
    }

  *out_samples = (uint32_t)expected_samples;
  *out_tim = tim;
  return OS_RESULT_OK;
}

static os_result stm32h7_adc_stream_driver_probe(
    const os_device_desc *dev,
    const struct stm32h7_adc_stream_driver_config *cfg)
{
  const os_adc_stream_family_config_t *fam_cfg;
  stm32h7_tim_host *tim = NULL;
  stm32h7_adc_stream_hw *slot;
  os_dma_token tmp_tok;
  uint32_t expected_samples = 0u;
  uint8_t dma_master_id = 0u;
  os_result rc;

  if (dev == NULL || cfg == NULL || cfg->instance == NULL ||
      cfg->trigger_tim == NULL || dev->family != OS_FAMILY_ADC_STREAM)
    {
      return STM32H7_ADC_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return STM32H7_ADC_RES(OS_UNAVAILABLE);
    }

  fam_cfg = (const os_adc_stream_family_config_t *)(uintptr_t)dev->family_config;
  if (fam_cfg == NULL)
    {
      return STM32H7_ADC_RES(OS_CONFIG_CONFLICT);
    }

  rc = adc_stream_validate_cfg(dev, cfg, fam_cfg,
                               &dma_master_id, &expected_samples, &tim);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  rc = stm32h7_tim_claim_trgo(tim);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  /* Verify boot-time DMA reservation (boot.c parks clock & DMA after Stage 60
   * because AdcStreamFamily.IsSessionParked == true).
   */
  memset(&tmp_tok, 0, sizeof(tmp_tok));
  rc = os_device_dma_token(dev, 0u, &tmp_tok);
  if (rc.code != OS_OK)
    {
      stm32h7_tim_release_trgo(tim);
      return rc;
    }

  slot = (stm32h7_adc_stream_hw *)(uintptr_t)dev->drv_priv;
  memset(slot, 0, sizeof(*slot));
  slot->backend.ops               = &g_stm32h7_adc_stream_ops;
  slot->dev                       = dev;
  slot->cfg                       = cfg;
  slot->tim                       = tim;
  slot->hadc.Instance             = cfg->instance;
  slot->dma_master_id             = dma_master_id;
  slot->dma_listener.on_dma_event = on_stream_dma_event;
  slot->irq_target.on_adc_irq     = on_stream_adc_irq;
  slot->ring_samples              = expected_samples;
  slot->state                     = ADC_STREAM_CLOSED;

  rc = os_adc_stream_register_device(dev, &slot->backend);
  if (rc.code != OS_OK)
    {
      memset(slot, 0, sizeof(*slot));
      stm32h7_tim_release_trgo(tim);
      return STM32H7_ADC_RES(OS_CONFIG_CONFLICT);
    }

  (void)stm32h7_adc_disable_hw(cfg->instance, OS_DEADLINE_MS(10));
  return OS_RESULT_OK;
}

static uintptr_t stm32h7_adc_stream_exclusive_mmio(
    const struct stm32h7_adc_stream_driver_config *cfg)
{
  return (uintptr_t)cfg->instance;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_adc_stream_driver,
                       struct stm32h7_adc_stream_driver_config,
                       stm32h7_adc_stream_priv_storage,
                       stm32h7_adc_stream_driver_probe,
                       0u,
                       0u,
                       stm32h7_adc_stream_exclusive_mmio);

#endif /* CONFIG_STM32H7_ADC_STREAM && CONFIG_OS_DMA */
