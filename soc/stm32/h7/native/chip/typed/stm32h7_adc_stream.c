/* STM32H7 HAL/LL-First Continuous Waveform ADC Stream Driver
 *
 * Implements stm32h7_adc_stream_driver (OS_FAMILY_ADC_STREAM, Stage 30):
 * TIMx_TRGO + ADC1/2/3 scan + 16-bit Circular DMA/BDMA continuous capture.
 * IP-version differences (V5 16-bit vs V5_V90 12-bit ADC3) are isolated in
 * stm32h7_adc_ip.h.
 */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/adc_stream.h>
#include <nuttx/typed/backend/adc_stream.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_adc.h>
#include <arch/chip/stm32h7_cache.h>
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

typedef struct stm32h7_adc_stream_hw
{
  os_adc_stream_backend                          backend;
  const os_device_desc                          *dev;
  const struct stm32h7_adc_stream_driver_config *cfg;
  const os_adc_stream_family_config_t           *fam_cfg;
  os_adc_stream_dev                             *family_dev;
  stm32h7_tim_host                              *tim;
  ADC_HandleTypeDef                              hadc;
  os_dma_token                                   dma_tok;
  stm32h7_dma_listener                           dma_listener;
  stm32h7_adc_irq_target                         irq_target;
  spinlock_t                                     lock;
  uint16_t                                      *active_ring_buf;
  uintptr_t                                      active_ring_dma_addr;
  uint32_t                                       ring_samples;
  uint8_t                                        dma_master_id;
  bool                                           ring_heap_owned;
  bool                                           calibrated;
  bool                                           irq_registered;
  bool                                           opened;
  bool                                           running;
  bool                                           in_use;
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

static void on_stream_dma_event(stm32h7_dma_listener *self, uint32_t events)
{
  stm32h7_adc_stream_hw *stream =
      OS_CONTAINER_OF(self, stm32h7_adc_stream_hw, dma_listener);

  if (stream->family_dev == NULL)
    {
      return;
    }

  if ((events & STM32H7_DMA_EV_HT) != 0u)
    {
      os_adc_stream_backend_notify_half(stream->family_dev, false);
    }

  if ((events & STM32H7_DMA_EV_TC) != 0u)
    {
      os_adc_stream_backend_notify_half(stream->family_dev, true);
    }

  if ((events & STM32H7_DMA_EV_ERROR) != 0u)
    {
      os_adc_stream_backend_notify_error(stream->family_dev,
                                         OS_ADC_STREAM_HW_ERROR);
    }
}

static void on_stream_adc_irq(stm32h7_adc_irq_target *self)
{
  stm32h7_adc_stream_hw *stream =
      OS_CONTAINER_OF(self, stm32h7_adc_stream_hw, irq_target);
  ADC_TypeDef *inst = stream->cfg->instance;

  if (((inst->ISR & inst->IER) & ADC_ISR_OVR) != 0u)
    {
      LL_ADC_ClearFlag_OVR(inst);
      if (stream->cfg->channel_count > 1u)
        {
          /* Multi-channel scan OVR permanently skews channel-to-DMA phase.
           * Mask OVR to prevent an IRQ storm and report unrecoverable
           * OS_ADC_STREAM_HW_ERROR so the caller closes and restarts cleanly.
           */
          LL_ADC_DisableIT_OVR(inst);
          if (stream->family_dev != NULL)
            {
              os_adc_stream_backend_notify_error(stream->family_dev,
                                                 OS_ADC_STREAM_HW_ERROR);
            }
        }
      else if (stream->family_dev != NULL)
        {
          os_adc_stream_backend_notify_error(stream->family_dev,
                                             OS_ADC_STREAM_OVERRUN);
        }
    }
}

static os_result adc_stream_open(os_adc_stream_backend *hw,
                                 uint16_t **out_ring_buf,
                                 uint32_t *out_ring_samples)
{
  stm32h7_adc_stream_hw *stream =
      OS_CONTAINER_OF(hw, stm32h7_adc_stream_hw, backend);
  const struct stm32h7_adc_stream_driver_config *cfg = stream->cfg;
  ADC_TypeDef *inst;
  uint32_t single_diff;
  os_result rc;

  if (cfg == NULL || stream->tim == NULL ||
      out_ring_buf == NULL || out_ring_samples == NULL)
    {
      return STM32H7_ADC_RES(OS_INVALID_ARGUMENT);
    }

  if (stream->opened || stream->running)
    {
      return STM32H7_ADC_RES(OS_BUSY);
    }

  inst = cfg->instance;
  single_diff = cfg->channels[0].differential ? ADC_DIFFERENTIAL_ENDED
                                              : ADC_SINGLE_ENDED;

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
    }
  else
    {
      uint8_t *alloc_cpu = NULL;
      uintptr_t alloc_dma = 0u;

      rc = os_dma_alloc(stream->dma_master_id,
                        OS_DMA_ALLOC_FAST,
                        (size_t)cfg->ring_bytes,
                        STM32H7_DCACHE_LINE_BYTES,
                        &alloc_cpu,
                        &alloc_dma);
      if (rc.code != OS_OK)
        {
          return rc;
        }

      stream->active_ring_buf = (uint16_t *)(uintptr_t)alloc_cpu;
      stream->active_ring_dma_addr = alloc_dma;
      stream->ring_heap_owned = true;
    }

  rc = os_device_clock_enable(stream->dev);
  if (rc.code != OS_OK)
    {
      adc_stream_release_ring(stream);
      return rc;
    }

  /* Zero entire handle so stale State / ErrorCode / Lock never stick */
  memset(&stream->hadc, 0, sizeof(stream->hadc));
  stream->hadc.Instance                   = inst;
  stream->hadc.Init.ClockPrescaler        = ADC_CLOCK_ASYNC_DIV2;
  stream->hadc.Init.Resolution            = stm32h7_adc_ip_hal_resolution(cfg->resolution_bits);
  stream->hadc.Init.ScanConvMode          = (cfg->channel_count > 1u)
                                              ? ADC_SCAN_ENABLE
                                              : ADC_SCAN_DISABLE;
  stream->hadc.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
  stream->hadc.Init.LowPowerAutoWait      = DISABLE;
  stream->hadc.Init.ContinuousConvMode    = DISABLE;
  stream->hadc.Init.NbrOfConversion       = cfg->channel_count;
  stream->hadc.Init.DiscontinuousConvMode = DISABLE;
  stream->hadc.Init.NbrOfDiscConversion   = 1u;
  stream->hadc.Init.ExternalTrigConv      = cfg->extsel;
  stream->hadc.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_RISING;
  stream->hadc.Init.Overrun               = ADC_OVR_DATA_PRESERVED;
  stream->hadc.Init.LeftBitShift          = ADC_LEFTBITSHIFT_NONE;
  stream->hadc.Init.OversamplingMode      = DISABLE;
  stm32h7_adc_ip_init_data_mgmt(&stream->hadc.Init,
                                cfg->is_adc3_v90,
                                STM32H7_ADC_IP_DMA_CIRCULAR);

  if (HAL_ADC_Init(&stream->hadc) != HAL_OK)
    {
      os_device_clock_disable(stream->dev);
      adc_stream_release_ring(stream);
      return STM32H7_ADC_RES(OS_IO_ERROR);
    }

  rc = stm32h7_adc_disable_hw(inst, OS_DEADLINE_MS(20));
  if (rc.code != OS_OK)
    {
      os_device_clock_disable(stream->dev);
      adc_stream_release_ring(stream);
      return rc;
    }

  if (HAL_ADCEx_Calibration_Start(&stream->hadc,
                                  stm32h7_adc_ip_calib_mode(cfg->is_adc3_v90),
                                  single_diff) != HAL_OK)
    {
      os_device_clock_disable(stream->dev);
      adc_stream_release_ring(stream);
      return STM32H7_ADC_RES(OS_IO_ERROR);
    }

  /* RM0433 / RM0468 / LL_ADC_DELAY_CALIB_ENABLE_ADC_CYCLES: wait >= 4 ADC
   * clock cycles after ADCAL clears before setting ADEN=1.
   */
  up_udelay(1u);
  stream->calibrated = true;

  rc = stm32h7_adc_config_channels_hw(&stream->hadc,
                                      cfg->is_adc3_v90,
                                      cfg->instance_number == 3u,
                                      cfg->channels,
                                      cfg->channel_count);
  if (rc.code != OS_OK)
    {
      os_device_clock_disable(stream->dev);
      adc_stream_release_ring(stream);
      return rc;
    }

  rc = stm32h7_adc_enable_hw(inst, OS_DEADLINE_MS(20));
  if (rc.code != OS_OK)
    {
      os_device_clock_disable(stream->dev);
      adc_stream_release_ring(stream);
      return rc;
    }

  /* Invalidate ring buffer cache lines before DMA owns writes.
   * DMA, ADSTART, and TIM TRGO remain stopped until adc_stream_start().
   */
  g_stm32h7_cache_ops.invalidate((uintptr_t)stream->active_ring_buf,
                                 cfg->ring_bytes);

  stream->opened = true;
  stream->running = false;
  *out_ring_buf = stream->active_ring_buf;
  *out_ring_samples = stream->ring_samples;
  return OS_RESULT_OK;
}

static os_result adc_stream_start(os_adc_stream_backend *hw)
{
  stm32h7_adc_stream_hw *stream =
      OS_CONTAINER_OF(hw, stm32h7_adc_stream_hw, backend);
  const struct stm32h7_adc_stream_driver_config *cfg = stream->cfg;
  ADC_TypeDef *inst;
  uintptr_t dr_addr;
  os_result rc;

  if (cfg == NULL || stream->tim == NULL)
    {
      return STM32H7_ADC_RES(OS_INVALID_ARGUMENT);
    }

  if (!stream->opened)
    {
      return STM32H7_ADC_RES(OS_INVALID_CONTEXT);
    }

  if (stream->running)
    {
      return STM32H7_ADC_RES(OS_BUSY);
    }

  inst = cfg->instance;

  /* Register OVR IRQ before arming conversion */
  rc = stm32h7_adc_irq_register(cfg->instance_number,
                                cfg->irqn,
                                cfg->irq_priority,
                                &stream->irq_target);
  if (rc.code != OS_OK)
    {
      return rc;
    }
  stream->irq_registered = true;

  /* Start 16-bit Circular DMA/BDMA before arming ADC ADSTART */
  dr_addr = LL_ADC_DMA_GetRegAddr(inst, LL_ADC_DMA_REG_REGULAR_DATA);
  rc = stm32h7_dma_start_circular_rx_u16(&stream->dma_tok,
                                         dr_addr,
                                         stream->active_ring_dma_addr,
                                         stream->ring_samples,
                                         &stream->dma_listener);
  if (rc.code != OS_OK)
    {
      stm32h7_adc_irq_unregister(cfg->instance_number, &stream->irq_target);
      stream->irq_registered = false;
      return rc;
    }

  stm32h7_adc_ip_v90_dma_arm(inst, cfg->is_adc3_v90, true);
  LL_ADC_ClearFlag_EOC(inst);
  LL_ADC_ClearFlag_EOS(inst);
  LL_ADC_ClearFlag_OVR(inst);
  LL_ADC_EnableIT_OVR(inst);

  /* Arm ADC regular sequence; awaits first TIMx_TRGO rising edge */
  LL_ADC_REG_StartConversion(inst);

  /* LAST step: release TIMx_TRGO so zero spurious triggers occur */
  rc = stm32h7_tim_trgo_start(stream->tim);
  if (rc.code != OS_OK)
    {
      LL_ADC_DisableIT_OVR(inst);
      (void)stm32h7_adc_stop_conversion_hw(inst, OS_DEADLINE_MS(10));
      stm32h7_adc_ip_v90_dma_disarm(inst, cfg->is_adc3_v90);
      (void)stm32h7_dma_stop_sync(&stream->dma_tok, stream->ring_samples);
      stm32h7_adc_irq_unregister(cfg->instance_number, &stream->irq_target);
      stream->irq_registered = false;
      return rc;
    }

  stream->running = true;
  return OS_RESULT_OK;
}

static os_result adc_stream_close(os_adc_stream_backend *hw,
                                  os_deadline deadline)
{
  stm32h7_adc_stream_hw *stream =
      OS_CONTAINER_OF(hw, stm32h7_adc_stream_hw, backend);
  const struct stm32h7_adc_stream_driver_config *cfg = stream->cfg;
  ADC_TypeDef *inst;

  if ((!stream->opened && !stream->running) || cfg == NULL)
    {
      return OS_RESULT_OK;
    }

  inst = cfg->instance;

  if (stream->running)
    {
      /* Exact reverse shutdown order: TIM stop -> IRQ off -> ADSTP -> DMA stop */
      (void)stm32h7_tim_trgo_stop(stream->tim);
      LL_ADC_DisableIT_OVR(inst);
      if (stream->irq_registered)
        {
          stm32h7_adc_irq_unregister(cfg->instance_number, &stream->irq_target);
          stream->irq_registered = false;
        }

      (void)stm32h7_adc_stop_conversion_hw(inst, deadline);
      stm32h7_adc_ip_v90_dma_disarm(inst, cfg->is_adc3_v90);
      (void)stm32h7_dma_stop_sync(&stream->dma_tok, stream->ring_samples);
      stream->running = false;
    }
  else if (stream->irq_registered)
    {
      LL_ADC_DisableIT_OVR(inst);
      stm32h7_adc_irq_unregister(cfg->instance_number, &stream->irq_target);
      stream->irq_registered = false;
    }

  if (stream->opened)
    {
      (void)stm32h7_adc_disable_hw(inst, OS_DEADLINE_MS(10));
      LL_ADC_ClearFlag_EOC(inst);
      LL_ADC_ClearFlag_EOS(inst);
      LL_ADC_ClearFlag_OVR(inst);
      os_device_clock_disable(stream->dev);
      adc_stream_release_ring(stream);
      stream->opened = false;
    }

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
  return adc_stream_close(hw, OS_DEADLINE_MS(20));
}

static const os_adc_stream_backend_ops g_stm32h7_adc_stream_ops =
{
  .open           = adc_stream_open,
  .start          = adc_stream_start,
  .close          = adc_stream_close,
  .get_calibrated = adc_stream_get_calibrated,
  .shutdown       = adc_stream_shutdown
};

static os_result stm32h7_adc_stream_driver_probe(
    const os_device_desc *dev,
    const struct stm32h7_adc_stream_driver_config *cfg)
{
  const os_adc_stream_family_config_t *fam_cfg;
  const stm32h7_dma_route_hw_config *dma_cfg;
  ADC_TypeDef *expected_inst;
  stm32h7_tim_host *tim;
  stm32h7_adc_stream_hw *slot;
  os_adc_stream_dev *fdev;
  uint32_t ker_hz;
  uint32_t expected_samples;
  uint32_t expected_bytes;
  uint32_t half_bytes;
  uint8_t dma_master_id;
  os_dma_token dma_tok;
  os_result rc;

  if (dev == NULL || cfg == NULL || cfg->instance == NULL ||
      cfg->trigger_tim == NULL)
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

  if (cfg->is_adc3_v90 != stm32h7_adc_ip_expect_v90(cfg->instance_number))
    {
      return STM32H7_ADC_RES(OS_INVALID_ARGUMENT);
    }

  expected_inst = stm32h7_adc_instance_for_number(cfg->instance_number);
  if (expected_inst == NULL || cfg->instance != expected_inst)
    {
      return STM32H7_ADC_RES(OS_INVALID_ARGUMENT);
    }

  if (!stm32h7_adc_ip_resolution_valid(cfg->is_adc3_v90, cfg->resolution_bits) ||
      cfg->irq_priority < 8u || cfg->irq_priority > 15u ||
      !stm32h7_adc_hw_channels_valid(cfg->instance_number == 3u,
                                     cfg->channels,
                                     cfg->channel_count,
                                     false))
    {
      return STM32H7_ADC_RES(OS_INVALID_ARGUMENT);
    }

  if (fam_cfg->resolution_bits != cfg->resolution_bits ||
      fam_cfg->channel_count != cfg->channel_count ||
      fam_cfg->ring_frames < 2u || (fam_cfg->ring_frames & 1u) != 0u)
    {
      return STM32H7_ADC_RES(OS_CONFIG_CONFLICT);
    }

  expected_samples = fam_cfg->ring_frames * cfg->channel_count;
  if (expected_samples == 0u || expected_samples > UINT16_MAX)
    {
      return STM32H7_ADC_RES(OS_INVALID_ARGUMENT);
    }

  expected_bytes = expected_samples * (uint32_t)sizeof(uint16_t);
  half_bytes = expected_bytes / 2u;
  if (cfg->ring_bytes != expected_bytes ||
      (cfg->ring_buf != NULL &&
       ((uintptr_t)cfg->ring_buf & (STM32H7_DCACHE_LINE_BYTES - 1u)) != 0u) ||
      (half_bytes & (STM32H7_DCACHE_LINE_BYTES - 1u)) != 0u)
    {
      return STM32H7_ADC_RES(OS_ALIGNMENT_ERROR);
    }

  dma_cfg = stm32h7_find_dma_config(dev, 0u);
  if (dma_cfg == NULL ||
      !stm32h7_adc_ip_dma_master_valid(cfg->instance_number,
                                       (uint8_t)dma_cfg->master_id))
    {
      return STM32H7_ADC_RES(OS_CONFIG_CONFLICT);
    }
  dma_master_id = (uint8_t)dma_cfg->master_id;

  if (cfg->ring_buf != NULL)
    {
      uintptr_t bus_addr = 0u;

      rc = os_dma_resolve_range(dma_master_id,
                                (uintptr_t)cfg->ring_buf,
                                (size_t)cfg->ring_bytes,
                                OS_MEMORY_ACCESS_WRITE,
                                &bus_addr);
      if (rc.code != OS_OK)
        {
          return rc;
        }
    }

  ker_hz = stm32h7_adc_clock_hz();
  if (ker_hz == 0u || ker_hz > STM32H7_ADC_MAX_KER_HZ)
    {
      return STM32H7_ADC_RES(OS_UNAVAILABLE);
    }

  tim = stm32h7_tim_find_by_device(cfg->trigger_tim);
  if (tim == NULL || !stm32h7_tim_is_trgo_update(tim))
    {
      return STM32H7_ADC_RES(OS_DEPENDENCY_FAILED);
    }

  rc = os_device_dma_token(dev, 0u, &dma_tok);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  slot = (stm32h7_adc_stream_hw *)dev->drv_priv;
  memset(slot, 0, sizeof(*slot));
  slot->in_use                    = true;
  slot->lock                      = SP_UNLOCKED;
  slot->backend.ops               = &g_stm32h7_adc_stream_ops;
  slot->dev                       = dev;
  slot->cfg                       = cfg;
  slot->fam_cfg                   = fam_cfg;
  slot->tim                       = tim;
  slot->hadc.Instance             = cfg->instance;
  slot->dma_tok                   = dma_tok;
  slot->dma_master_id             = dma_master_id;
  slot->dma_listener.on_dma_event = on_stream_dma_event;
  slot->irq_target.on_adc_irq     = on_stream_adc_irq;
  slot->ring_samples              = expected_samples;

  fdev = os_adc_stream_backend_register(dev, &slot->backend);
  if (fdev == NULL)
    {
      slot->in_use = false;
      return STM32H7_ADC_RES(OS_CONFIG_CONFLICT);
    }

  slot->family_dev = fdev;

  /* Park ADC and RCC clock until open() starts capture */
  (void)stm32h7_adc_disable_hw(cfg->instance, OS_DEADLINE_MS(10));
  os_device_clock_disable(dev);
  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_adc_stream_driver,
                    struct stm32h7_adc_stream_driver_config,
                    stm32h7_adc_stream_priv_storage,
                    stm32h7_adc_stream_driver_probe);

#endif /* CONFIG_STM32H7_ADC_STREAM && CONFIG_OS_DMA */
