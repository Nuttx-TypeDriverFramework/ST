/* STM32H7 HAL/LL-First On-Demand ADC & Shared ADC Core Native Drivers
 *
 * Implements the shared ADC hardware/IRQ core and two strongly-typed drivers:
 *  - stm32h7_adc_driver    (OS_FAMILY_NONE, Stage 30): on-demand ADC1/2/3 host
 *  - stm32h7_adc_ch_driver (OS_FAMILY_ADC, Stage 40): on-demand channel/group
 * Continuous TIMx_TRGO + Circular DMA capture (stm32h7_adc_stream_driver) lives
 * in stm32h7_adc_stream.c; V5 vs V5_V90 IP register differences are isolated in
 * stm32h7_adc_ip.h.
 *
 * Silicon invariants (STM32H7 / RM0433 & RM0468):
 *  - VREFBUF is NEVER enabled (external VREF+ assumed; VREFBUF remains High-Z).
 *  - Asynchronous ADC clock mode with uniform effective f_ADC = kernel_hz / 2
 *    (DIV1 on V5 Rev V / H723 ADC1/2 fixed /2; DIV2 on H743 Rev Y / V90 ADC3;
 *    0.12 MHz / 0.14 MHz <= f_ADC <= 50 MHz; H743 Rev Y kernel_hz <= 72 MHz).
 *  - Zero floating-point arithmetic, zero bare void*, zero hot-path heap alloc.
 */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/mutex.h>
#include <nuttx/semaphore.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/adc.h>
#include <nuttx/typed/backend/adc.h>
#include <nuttx/typed/backend/sync.h>
#include <nuttx/typed/dma.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_adc.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_dma.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_variant.h>

#include <errno.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_adc.h>

#include "stm32h7_adc_ip.h"
#include "stm32h7_res_helpers.h"

#if defined(CONFIG_STM32H7_ADC) || defined(CONFIG_STM32H7_ADC_CH) || \
    defined(CONFIG_STM32H7_ADC_STREAM)

#define ADC_RES(c) STM32H7_ADC_RES(c)

#if defined(CONFIG_STM32H7_ADC_CH) || \
    (defined(CONFIG_STM32H7_ADC_STREAM) && defined(CONFIG_OS_DMA))

static int adc_lock_mutex(mutex_t *mtx)
{
  int lret;

  do
    {
      lret = nxmutex_lock(mtx);
    }
  while (lret == -EINTR);

  return lret;
}

/* Unconditional teardown lock: acquires mtx even if the calling thread has a
 * pending cancellation (-ECANCELED) or signal (-EINTR), using bounded 1 ms
 * scheduler sleeps so a lower-priority holder can release safely.
 */
static void adc_lock_mutex_teardown(mutex_t *mtx)
{
  for (;;)
    {
      int lret = nxmutex_lock(mtx);
      if (lret == 0)
        {
          return;
        }

      if (lret == -EINTR)
        {
          continue;
        }

      while (nxmutex_trylock(mtx) != 0)
        {
          os_typed_sleep_us(1000u);
        }
      return;
    }
}

#endif /* CONFIG_STM32H7_ADC_CH || (CONFIG_STM32H7_ADC_STREAM && CONFIG_OS_DMA) */

/* -------------------------------------------------------------------------
 * Shared STM32H7 ADC register, validation, and HAL/LL core helpers
 * ------------------------------------------------------------------------- */

ADC_TypeDef *stm32h7_adc_instance_for_number(uint32_t instance_number)
{
  switch (instance_number)
    {
#ifdef ADC1
      case 1u: return ADC1;
#endif
#ifdef ADC2
      case 2u: return ADC2;
#endif
#ifdef ADC3
      case 3u: return ADC3;
#endif
      default: return NULL;
    }
}

os_result stm32h7_adc_validate_base_cfg(const os_device_desc *dev,
                                        const stm32h7_adc_base_cfg *cfg,
                                        uint8_t *out_dma_master_id)
{
  ADC_TypeDef *expected_inst;
  IRQn_Type expected_irqn;
  uint32_t ker_hz;

  if (dev == NULL || cfg == NULL || cfg->instance == NULL)
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  expected_inst = stm32h7_adc_instance_for_number(cfg->instance_number);
  if (expected_inst == NULL || cfg->instance != expected_inst)
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  if (cfg->is_adc3_v90 != stm32h7_adc_ip_expect_v90(cfg->instance_number))
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  if (!stm32h7_adc_ip_resolution_valid(cfg->is_adc3_v90, cfg->resolution_bits) ||
      !stm32h7_adc_expected_irqn(cfg->instance_number, &expected_irqn) ||
      cfg->irqn != expected_irqn ||
      cfg->irq_priority < STM32H7_IRQ_MIN_PRIORITY ||
      cfg->irq_priority > STM32H7_IRQ_MAX_PRIORITY)
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  if (cfg->require_dma)
    {
#ifdef CONFIG_OS_DMA
      const stm32h7_dma_route_hw_config *dma_cfg = NULL;
      uint32_t expected_req = 0u;
      bool expect_bdma = (cfg->instance_number == 3u);

      if (!stm32h7_validate_dma_route(
              dev,
              0u,
              stm32h7_adc_ip_dma_master_mask(cfg->instance_number),
              &dma_cfg) ||
          !stm32h7_adc_expected_dma_request(cfg->instance_number, &expected_req) ||
          dma_cfg->is_bdma != expect_bdma ||
          dma_cfg->request != expected_req)
        {
          return ADC_RES(OS_CONFIG_CONFLICT);
        }

      if (out_dma_master_id != NULL)
        {
          *out_dma_master_id = (uint8_t)dma_cfg->master_id;
        }
#else
      (void)out_dma_master_id;
      return ADC_RES(OS_UNSUPPORTED);
#endif
    }

  ker_hz = stm32h7_adc_clock_hz();
  if (ker_hz == 0u ||
      ker_hz > stm32h7_adc_max_ker_hz(cfg->is_adc3_v90) ||
      stm32h7_adc_ip_effective_clk_hz(ker_hz) <
          stm32h7_adc_ip_min_f_adc_hz(cfg->is_adc3_v90))
    {
      return ADC_RES(OS_UNAVAILABLE);
    }

  return OS_RESULT_OK;
}

static uint32_t adc_pred_stop_ongoing(const ADC_TypeDef *inst)
{
  return LL_ADC_REG_IsStopConversionOngoing(inst);
}

static uint32_t adc_pred_disable_ongoing(const ADC_TypeDef *inst)
{
  return LL_ADC_IsDisableOngoing(inst);
}

/* Bounded register-flag poller.
 * When teardown_floor is true and the caller's deadline is already expired
 * (including OS_DEADLINE_IMMEDIATE where monotonic_ns == 0), promote to
 * STM32H7_ADC_HW_POLL_US (10 ms) so family_reset() / rollback never gates
 * RCC while ADSTP or ADDIS is active.
 */
static os_result adc_wait_hw_flag(const ADC_TypeDef *inst,
                                  uint32_t (*pred)(const ADC_TypeDef *),
                                  bool want_nonzero,
                                  os_deadline deadline,
                                  bool teardown_floor)
{
  uint64_t floor_ns = (uint64_t)STM32H7_ADC_HW_POLL_US * UINT64_C(1000);
  uint64_t now_ns = os_typed_now_ns();
  uint64_t fallback_end = (now_ns <= UINT64_MAX - floor_ns)
                            ? (now_ns + floor_ns)
                            : UINT64_MAX;
  os_deadline eff_deadline = deadline;

  if (teardown_floor &&
      (os_typed_deadline_expired(eff_deadline) ||
       (eff_deadline.monotonic_ns != UINT64_MAX &&
        eff_deadline.monotonic_ns < fallback_end)))
    {
      eff_deadline.monotonic_ns = fallback_end;
    }

  while ((pred(inst) != 0u) != want_nonzero)
    {
      if (os_typed_deadline_expired(eff_deadline) ||
          os_typed_now_ns() >= fallback_end)
        {
          return ADC_RES(OS_TIMEOUT);
        }
    }

  return OS_RESULT_OK;
}

os_result stm32h7_adc_stop_conversion_hw(ADC_TypeDef *inst,
                                         os_deadline deadline)
{
  if (!LL_ADC_REG_IsConversionOngoing(inst))
    {
      return OS_RESULT_OK;
    }

  LL_ADC_REG_StopConversion(inst);
  return adc_wait_hw_flag(inst, adc_pred_stop_ongoing, false, deadline, true);
}

os_result stm32h7_adc_disable_hw(ADC_TypeDef *inst, os_deadline deadline)
{
  os_result rc = stm32h7_adc_stop_conversion_hw(inst, deadline);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  if (!LL_ADC_IsEnabled(inst))
    {
      return OS_RESULT_OK;
    }

  LL_ADC_Disable(inst);
  return adc_wait_hw_flag(inst, adc_pred_disable_ongoing, false, deadline, true);
}

#if defined(CONFIG_STM32H7_ADC_CH) || \
    (defined(CONFIG_STM32H7_ADC_STREAM) && defined(CONFIG_OS_DMA))

static uint32_t adc_pred_adrdy(const ADC_TypeDef *inst)
{
  return LL_ADC_IsActiveFlag_ADRDY(inst);
}

os_result stm32h7_adc_enable_hw(ADC_TypeDef *inst, os_deadline deadline)
{
  os_result rc;

  if (LL_ADC_IsEnabled(inst))
    {
      return OS_RESULT_OK;
    }

  LL_ADC_ClearFlag_ADRDY(inst);
  LL_ADC_Enable(inst);
  rc = adc_wait_hw_flag(inst, adc_pred_adrdy, true, deadline, false);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  LL_ADC_ClearFlag_ADRDY(inst);
  return OS_RESULT_OK;
}

os_result stm32h7_adc_init_hal(ADC_HandleTypeDef *hadc,
                               const stm32h7_adc_hal_init_params *params)
{
  /* Zero entire handle so stale State / ErrorCode / Lock never stick */
  memset(hadc, 0, sizeof(*hadc));
  hadc->Instance                   = params->instance;
  hadc->Init.ClockPrescaler        = stm32h7_adc_ip_clock_prescaler(
                                       params->is_adc3_v90);
  hadc->Init.Resolution            = stm32h7_adc_ip_hal_resolution(
                                       params->resolution_bits);
  hadc->Init.ScanConvMode          = (params->channel_count > 1u)
                                       ? ADC_SCAN_ENABLE
                                       : ADC_SCAN_DISABLE;
  hadc->Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
  hadc->Init.LowPowerAutoWait      = params->low_power_auto_wait
                                       ? ENABLE
                                       : DISABLE;
  hadc->Init.ContinuousConvMode    = DISABLE;
  hadc->Init.NbrOfConversion       = params->channel_count;
  hadc->Init.DiscontinuousConvMode = DISABLE;
  hadc->Init.NbrOfDiscConversion   = 1u;
  hadc->Init.ExternalTrigConv      = params->ext_trig_conv;
  hadc->Init.ExternalTrigConvEdge  = params->ext_trig_edge;
  hadc->Init.Overrun               = params->overrun;
  hadc->Init.LeftBitShift          = ADC_LEFTBITSHIFT_NONE;
  hadc->Init.OversamplingMode      = DISABLE;
  stm32h7_adc_ip_init_data_mgmt(&hadc->Init,
                                params->is_adc3_v90,
                                params->dma_mode);

  return (HAL_ADC_Init(hadc) == HAL_OK) ? OS_RESULT_OK
                                        : ADC_RES(OS_IO_ERROR);
}

os_result stm32h7_adc_calibrate_hw(ADC_HandleTypeDef *hadc,
                                   bool is_adc3_v90,
                                   bool both_modes,
                                   uint32_t single_diff,
                                   os_deadline deadline,
                                   bool *calibrated_flag)
{
  uint32_t cal_mode = stm32h7_adc_ip_calib_mode(is_adc3_v90);
  os_result rc;

  if (calibrated_flag != NULL)
    {
      *calibrated_flag = false;
    }

  rc = stm32h7_adc_disable_hw(hadc->Instance, deadline);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  if (both_modes)
    {
      if (HAL_ADCEx_Calibration_Start(hadc, cal_mode,
                                      ADC_SINGLE_ENDED) != HAL_OK ||
          HAL_ADCEx_Calibration_Start(hadc, cal_mode,
                                      ADC_DIFFERENTIAL_ENDED) != HAL_OK)
        {
          return ADC_RES(OS_IO_ERROR);
        }
    }
  else if (HAL_ADCEx_Calibration_Start(hadc, cal_mode,
                                       single_diff) != HAL_OK)
    {
      return ADC_RES(OS_IO_ERROR);
    }

  /* RM0433 / RM0468 LL_ADC_DELAY_CALIB_ENABLE_ADC_CYCLES: wait >= 4 ADC
   * clock cycles after ADCAL clears before setting ADEN=1:
   * delay_us = max(1u, ceil(4_000_000 / f_adc_hz)).
   */
  {
    uint32_t f_adc_hz =
        stm32h7_adc_ip_effective_clk_hz(stm32h7_adc_clock_hz());
    uint32_t delay_us = 1u;

    if (f_adc_hz > 0u)
      {
        uint64_t calc = (UINT64_C(4000000) + (uint64_t)f_adc_hz - UINT64_C(1)) /
                        (uint64_t)f_adc_hz;
        delay_us = (calc > UINT32_MAX) ? UINT32_MAX : (uint32_t)calc;
        if (delay_us < 1u)
          {
            delay_us = 1u;
          }
      }

    up_udelay(delay_us);
  }

  if (calibrated_flag != NULL)
    {
      *calibrated_flag = true;
    }

  return OS_RESULT_OK;
}

static uint32_t adc_hal_rank(uint32_t index)
{
  static const uint32_t k_ranks[STM32H7_ADC_MAX_GROUP] =
  {
    ADC_REGULAR_RANK_1,  ADC_REGULAR_RANK_2,
    ADC_REGULAR_RANK_3,  ADC_REGULAR_RANK_4,
    ADC_REGULAR_RANK_5,  ADC_REGULAR_RANK_6,
    ADC_REGULAR_RANK_7,  ADC_REGULAR_RANK_8,
    ADC_REGULAR_RANK_9,  ADC_REGULAR_RANK_10,
    ADC_REGULAR_RANK_11, ADC_REGULAR_RANK_12,
    ADC_REGULAR_RANK_13, ADC_REGULAR_RANK_14,
    ADC_REGULAR_RANK_15, ADC_REGULAR_RANK_16
  };

  return index < STM32H7_ADC_MAX_GROUP ? k_ranks[index] : ADC_REGULAR_RANK_1;
}

static uint32_t adc_hal_channel(const stm32h7_adc_hw_channel *ch)
{
  static const uint32_t k_ext_channels[20] =
  {
    ADC_CHANNEL_0,  ADC_CHANNEL_1,  ADC_CHANNEL_2,  ADC_CHANNEL_3,
    ADC_CHANNEL_4,  ADC_CHANNEL_5,  ADC_CHANNEL_6,  ADC_CHANNEL_7,
    ADC_CHANNEL_8,  ADC_CHANNEL_9,  ADC_CHANNEL_10, ADC_CHANNEL_11,
    ADC_CHANNEL_12, ADC_CHANNEL_13, ADC_CHANNEL_14, ADC_CHANNEL_15,
    ADC_CHANNEL_16, ADC_CHANNEL_17, ADC_CHANNEL_18, ADC_CHANNEL_19
  };

  switch (ch->internal_kind)
    {
      case OS_ADC_INTERNAL_VREFINT:
        return ADC_CHANNEL_VREFINT;
      case OS_ADC_INTERNAL_TEMP_SENSOR:
        return ADC_CHANNEL_TEMPSENSOR;
      case OS_ADC_INTERNAL_VBAT_DIV4:
        return ADC_CHANNEL_VBAT;
      default:
        break;
    }

  return ch->channel_number < 20u ? k_ext_channels[ch->channel_number]
                                  : ADC_CHANNEL_0;
}

bool stm32h7_adc_hw_channels_valid(bool supports_internal,
                                   const stm32h7_adc_hw_channel *channels,
                                   uint32_t count,
                                   bool allow_internal)
{
  uint32_t i;
  bool first_diff;

  if (channels == NULL || count == 0u || count > STM32H7_ADC_MAX_GROUP)
    {
      return false;
    }

  first_diff = channels[0].differential;
  for (i = 0u; i < count; i++)
    {
      if (channels[i].sample_time_idx >= 8u ||
          channels[i].channel_number > 19u ||
          channels[i].differential != first_diff)
        {
          return false;
        }

      if (channels[i].internal_kind != OS_ADC_INTERNAL_NONE)
        {
          if (!allow_internal || !supports_internal || count != 1u ||
              channels[i].differential)
            {
              return false;
            }
          if (channels[i].internal_kind != OS_ADC_INTERNAL_VREFINT &&
              channels[i].internal_kind != OS_ADC_INTERNAL_TEMP_SENSOR &&
              channels[i].internal_kind != OS_ADC_INTERNAL_VBAT_DIV4)
            {
              return false;
            }
        }
    }

  return true;
}

os_result stm32h7_adc_config_channels_hw(ADC_HandleTypeDef *hadc,
                                         bool is_adc3_v90,
                                         bool supports_internal,
                                         const stm32h7_adc_hw_channel *channels,
                                         uint32_t count)
{
  ADC_ChannelConfTypeDef s_cfg;
  uint32_t prev_internal = 0u;
  uint32_t stab_us = 0u;
  uint32_t i;

  if (supports_internal)
    {
      prev_internal =
          LL_ADC_GetCommonPathInternalCh(__LL_ADC_COMMON_INSTANCE(hadc->Instance));
    }

  stm32h7_adc_ip_clear_pcsel(hadc->Instance, is_adc3_v90);

  for (i = 0u; i < count; i++)
    {
      memset(&s_cfg, 0, sizeof(s_cfg));
      s_cfg.Channel      = adc_hal_channel(&channels[i]);
      s_cfg.Rank         = adc_hal_rank(i);
      s_cfg.SamplingTime = stm32h7_adc_ip_sample_time(is_adc3_v90,
                                                      channels[i].sample_time_idx);
      s_cfg.SingleDiff   = channels[i].differential ? ADC_DIFFERENTIAL_ENDED
                                                    : ADC_SINGLE_ENDED;
      stm32h7_adc_ip_init_channel_offset(&s_cfg);

      if (HAL_ADC_ConfigChannel(hadc, &s_cfg) != HAL_OK)
        {
          return ADC_RES(OS_IO_ERROR);
        }

      if (channels[i].internal_kind == OS_ADC_INTERNAL_TEMP_SENSOR)
        {
          stab_us = (uint32_t)LL_ADC_DELAY_TEMPSENSOR_STAB_US;
        }
      else if (channels[i].internal_kind != OS_ADC_INTERNAL_NONE &&
               stab_us < (uint32_t)LL_ADC_DELAY_VREFINT_STAB_US)
        {
          stab_us = (uint32_t)LL_ADC_DELAY_VREFINT_STAB_US;
        }
    }

  if (supports_internal && stab_us > 0u)
    {
      uint32_t new_internal =
          LL_ADC_GetCommonPathInternalCh(__LL_ADC_COMMON_INSTANCE(hadc->Instance));
      if (new_internal != prev_internal)
        {
          up_udelay(stab_us);
        }
    }

  return OS_RESULT_OK;
}

/* -------------------------------------------------------------------------
 * Shared ADC_IRQn (ADC1 + ADC2) and ADC3_IRQn dispatcher via stm32h7_irq
 * ------------------------------------------------------------------------- */

typedef struct stm32h7_adc_irq_bus
{
  mutex_t                 reg_lock;
  spinlock_t              lock;
  os_irq_listener         listener;
  stm32h7_adc_irq_target *targets[2]; /* [0]=ADC1, [1]=ADC2 (or [0]=ADC3) */
  uint8_t                 refcount;
  IRQn_Type               irqn;
  uint8_t                 priority;
  bool                    attached;
} stm32h7_adc_irq_bus;

static void on_adc12_shared_irq(os_irq_listener *listener);
static void on_adc3_irq(os_irq_listener *listener);

static stm32h7_adc_irq_bus g_adc12_irq_bus =
{
  .reg_lock = NXMUTEX_INITIALIZER,
  .lock     = SP_UNLOCKED,
  .listener = { .on_irq = on_adc12_shared_irq },
  .irqn     = ADC_IRQn
};

static stm32h7_adc_irq_bus g_adc3_irq_bus =
{
  .reg_lock = NXMUTEX_INITIALIZER,
  .lock     = SP_UNLOCKED,
  .listener = { .on_irq = on_adc3_irq },
  .irqn     = ADC3_IRQn
};

static bool adc_irq_bus_for_instance(uint32_t instance_number,
                                     stm32h7_adc_irq_bus **out_bus,
                                     uint32_t *out_slot)
{
  if (instance_number == 1u)
    {
      *out_bus = &g_adc12_irq_bus;
      *out_slot = 0u;
      return true;
    }

  if (instance_number == 2u)
    {
      *out_bus = &g_adc12_irq_bus;
      *out_slot = 1u;
      return true;
    }

  if (instance_number == 3u)
    {
      *out_bus = &g_adc3_irq_bus;
      *out_slot = 0u;
      return true;
    }

  return false;
}

static void dispatch_irq_bus(stm32h7_adc_irq_bus *bus)
{
  stm32h7_adc_irq_target *t0;
  stm32h7_adc_irq_target *t1;
  irqstate_t flags;

  flags = spin_lock_irqsave(&bus->lock);
  t0 = bus->targets[0];
  t1 = bus->targets[1];
  spin_unlock_irqrestore(&bus->lock, flags);

  if (t0 != NULL && t0->on_adc_irq != NULL)
    {
      t0->on_adc_irq(t0);
    }

  if (t1 != NULL && t1->on_adc_irq != NULL)
    {
      t1->on_adc_irq(t1);
    }
}

static void on_adc12_shared_irq(os_irq_listener *listener)
{
  (void)listener;
  dispatch_irq_bus(&g_adc12_irq_bus);
}

static void on_adc3_irq(os_irq_listener *listener)
{
  (void)listener;
  dispatch_irq_bus(&g_adc3_irq_bus);
}

os_result stm32h7_adc_irq_register(uint32_t instance_number,
                                   IRQn_Type irqn,
                                   uint8_t priority,
                                   stm32h7_adc_irq_target *target)
{
  stm32h7_adc_irq_bus *bus = NULL;
  uint32_t slot_idx = 0u;
  IRQn_Type expected_irqn;
  struct stm32h7_irq_config irq_cfg;
  irqstate_t flags;
  os_result rc;

  if (target == NULL ||
      !adc_irq_bus_for_instance(instance_number, &bus, &slot_idx) ||
      !stm32h7_adc_expected_irqn(instance_number, &expected_irqn) ||
      irqn != expected_irqn ||
      priority < STM32H7_IRQ_MIN_PRIORITY ||
      priority > STM32H7_IRQ_MAX_PRIORITY)
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  if (adc_lock_mutex(&bus->reg_lock) < 0)
    {
      return ADC_RES(OS_CANCELLED);
    }

  if (bus->attached && (bus->irqn != irqn || bus->priority != priority))
    {
      nxmutex_unlock(&bus->reg_lock);
      return ADC_RES(OS_CONFIG_CONFLICT);
    }

  flags = spin_lock_irqsave(&bus->lock);
  if (bus->targets[slot_idx] == target)
    {
      spin_unlock_irqrestore(&bus->lock, flags);
      nxmutex_unlock(&bus->reg_lock);
      return OS_RESULT_OK;
    }
  if (bus->targets[slot_idx] != NULL)
    {
      spin_unlock_irqrestore(&bus->lock, flags);
      nxmutex_unlock(&bus->reg_lock);
      return ADC_RES(OS_BUSY);
    }
  bus->targets[slot_idx] = target;
  spin_unlock_irqrestore(&bus->lock, flags);

  if (!bus->attached)
    {
      irq_cfg.irqn = irqn;
      irq_cfg.priority = priority;
      rc = stm32h7_irq_attach_internal(&irq_cfg, &bus->listener);
      if (rc.code != OS_OK)
        {
          goto err_clear_slot;
        }

      rc = stm32h7_irq_enable_internal(&irq_cfg);
      if (rc.code != OS_OK)
        {
          stm32h7_irq_detach(irqn);
          goto err_clear_slot;
        }

      bus->irqn = irqn;
      bus->priority = priority;
      bus->attached = true;
    }

  bus->refcount++;
  nxmutex_unlock(&bus->reg_lock);
  return OS_RESULT_OK;

err_clear_slot:
  flags = spin_lock_irqsave(&bus->lock);
  bus->targets[slot_idx] = NULL;
  spin_unlock_irqrestore(&bus->lock, flags);
  nxmutex_unlock(&bus->reg_lock);
  return rc;
}

void stm32h7_adc_irq_unregister(uint32_t instance_number,
                                stm32h7_adc_irq_target *target)
{
  stm32h7_adc_irq_bus *bus = NULL;
  uint32_t slot_idx = 0u;
  irqstate_t flags;
  bool removed = false;

  if (target == NULL ||
      !adc_irq_bus_for_instance(instance_number, &bus, &slot_idx))
    {
      return;
    }

  adc_lock_mutex_teardown(&bus->reg_lock);

  flags = spin_lock_irqsave(&bus->lock);
  if (bus->targets[slot_idx] == target)
    {
      bus->targets[slot_idx] = NULL;
      removed = true;
    }
  spin_unlock_irqrestore(&bus->lock, flags);

  if (removed && bus->refcount > 0u)
    {
      bus->refcount--;
      if (bus->refcount == 0u && bus->attached)
        {
          stm32h7_irq_detach(bus->irqn);
          bus->attached = false;
        }
    }

  nxmutex_unlock(&bus->reg_lock);
}

#endif /* CONFIG_STM32H7_ADC_CH || (CONFIG_STM32H7_ADC_STREAM && CONFIG_OS_DMA) */

/* =========================================================================
 * Part 1: On-Demand ADC Controller (stm32h7_adc_driver) &
 *         Channel / Group Backend (stm32h7_adc_ch_driver)
 * ========================================================================= */

#if defined(CONFIG_STM32H7_ADC) || defined(CONFIG_STM32H7_ADC_CH)

typedef struct stm32h7_adc_ch_hw stm32h7_adc_ch_hw;

typedef struct stm32h7_adc_ctrl
{
  const os_device_desc                   *dev;
  const struct stm32h7_adc_driver_config *cfg;
  ADC_HandleTypeDef                       hadc;
  mutex_t                                 bus_lock;
  spinlock_t                              isr_lock;
  sem_t                                   done_sem;
  stm32h7_adc_irq_target                  irq_target;
#ifdef CONFIG_OS_DMA
  os_dma_token                            dma_tok;
  stm32h7_dma_listener                    dma_listener;
  uint16_t                               *dma_scratch_cpu;
  uintptr_t                               dma_scratch_dma;
  uint8_t                                 dma_master_id;
  bool                                    dma_scratch_heap;
  bool                                    dma_active;
  OS_CACHE_ALIGNED(STM32H7_DCACHE_LINE_BYTES)
  uint16_t                                dma_scratch[STM32H7_ADC_MAX_GROUP];
#endif
  uint16_t                                irq_buf[STM32H7_ADC_MAX_GROUP];
  stm32h7_adc_ch_hw                      *active_ch;
  const stm32h7_adc_ch_hw                *last_configured_ch;
  uint32_t                                configured_count;
  uint32_t                                irq_rx_idx;
  uint32_t                                irq_rx_count;
  uint16_t                                open_refcount;
  bool                                    calibrated;
  bool                                    irq_registered;
  bool                                    dma_valid;
  bool                                    xfer_done;
  bool                                    xfer_error;
  bool                                    hw_faulted;
  bool                                    in_use;
} stm32h7_adc_ctrl;

struct stm32h7_adc_ch_hw
{
  os_adc_backend                             backend;
  const struct stm32h7_adc_ch_driver_config *cfg;
  const os_adc_family_config_t              *fam_cfg;
  stm32h7_adc_ctrl                          *ctrl;
  bool                                       is_open;
};

#ifdef CONFIG_OS_DMA
_Static_assert(sizeof(((stm32h7_adc_ctrl *)0)->dma_scratch) ==
               STM32H7_DCACHE_LINE_BYTES,
               "ADC DMA scratch must equal one DCache line");
#endif
_Static_assert(sizeof(stm32h7_adc_ctrl) <= sizeof(stm32h7_adc_priv_storage),
               "stm32h7_adc_priv_storage too small");
_Static_assert(_Alignof(stm32h7_adc_ctrl) <= _Alignof(stm32h7_adc_priv_storage),
               "stm32h7_adc_priv_storage alignment insufficient");
_Static_assert(sizeof(stm32h7_adc_ch_hw) <= sizeof(stm32h7_adc_ch_priv_storage),
               "stm32h7_adc_ch_priv_storage too small");
_Static_assert(_Alignof(stm32h7_adc_ch_hw) <= _Alignof(stm32h7_adc_ch_priv_storage),
               "stm32h7_adc_ch_priv_storage alignment insufficient");

#ifdef CONFIG_STM32H7_ADC_CH
static stm32h7_adc_ctrl *adc_ctrl_find_by_device(const os_device_desc *dev)
{
#ifdef CONFIG_STM32H7_ADC
  stm32h7_adc_ctrl *ctrl;

  if (dev == NULL ||
      dev->driver != &stm32h7_adc_driver ||
      os_device_state_load_acq(dev) != OS_DEVICE_STATE_READY ||
      dev->drv_priv == 0u)
    {
      return NULL;
    }

  ctrl = (stm32h7_adc_ctrl *)(uintptr_t)dev->drv_priv;
  if (!ctrl->in_use || ctrl->dev != dev)
    {
      return NULL;
    }

  return ctrl;
#else
  (void)dev;
  return NULL;
#endif
}
#endif

#ifdef CONFIG_STM32H7_ADC
static void on_ctrl_adc_irq(stm32h7_adc_irq_target *self)
{
  stm32h7_adc_ctrl *ctrl =
      OS_CONTAINER_OF(self, stm32h7_adc_ctrl, irq_target);
  ADC_TypeDef *inst = ctrl->cfg->instance;
  bool ovr_active = (LL_ADC_IsActiveFlag_OVR(inst) != 0u) &&
                    (LL_ADC_IsEnabledIT_OVR(inst) != 0u);
  bool eoc_active = (LL_ADC_IsActiveFlag_EOC(inst) != 0u) &&
                    (LL_ADC_IsEnabledIT_EOC(inst) != 0u);
  bool wake = false;
  irqstate_t flags;

  if (!ovr_active && !eoc_active)
    {
      return;
    }

  flags = spin_lock_irqsave(&ctrl->isr_lock);
  if (ovr_active)
    {
      LL_ADC_ClearFlag_OVR(inst);
      LL_ADC_DisableIT_EOC(inst);
      LL_ADC_DisableIT_OVR(inst);
      ctrl->xfer_error = true;
      ctrl->xfer_done = true;
      wake = true;
    }
  else
    {
      uint16_t sample = (uint16_t)LL_ADC_REG_ReadConversionData32(inst);
      if (ctrl->irq_rx_idx < ctrl->irq_rx_count &&
          ctrl->irq_rx_idx < STM32H7_ADC_MAX_GROUP)
        {
          ctrl->irq_buf[ctrl->irq_rx_idx] = sample;
          ctrl->irq_rx_idx++;
        }

      if (ctrl->irq_rx_idx >= ctrl->irq_rx_count)
        {
          if (LL_ADC_IsActiveFlag_OVR(inst) != 0u)
            {
              LL_ADC_ClearFlag_OVR(inst);
              ctrl->xfer_error = true;
            }
          LL_ADC_ClearFlag_EOS(inst);
          LL_ADC_DisableIT_EOC(inst);
          LL_ADC_DisableIT_OVR(inst);
          ctrl->xfer_done = true;
          wake = true;
        }
    }
  spin_unlock_irqrestore(&ctrl->isr_lock, flags);

  if (wake)
    {
      nxsem_post(&ctrl->done_sem);
    }
}

#ifdef CONFIG_OS_DMA
static void on_ctrl_dma_event(stm32h7_dma_listener *self, uint32_t events)
{
  stm32h7_adc_ctrl *ctrl =
      OS_CONTAINER_OF(self, stm32h7_adc_ctrl, dma_listener);
  irqstate_t flags;
  bool wake = false;

  flags = spin_lock_irqsave(&ctrl->isr_lock);
  if (stm32h7_dma_is_event_stale(&ctrl->dma_tok) || !ctrl->dma_active)
    {
      spin_unlock_irqrestore(&ctrl->isr_lock, flags);
      return;
    }
  if ((events & STM32H7_DMA_EV_ERROR) != 0u)
    {
      ctrl->dma_active = false;
      ctrl->xfer_error = true;
      ctrl->xfer_done = true;
      wake = true;
    }
  else if ((events & STM32H7_DMA_EV_TC) != 0u)
    {
      ctrl->dma_active = false;
      ctrl->xfer_done = true;
      wake = true;
    }
  spin_unlock_irqrestore(&ctrl->isr_lock, flags);

  if (wake)
    {
      nxsem_post(&ctrl->done_sem);
    }
}
#endif
#endif /* CONFIG_STM32H7_ADC */

#ifdef CONFIG_STM32H7_ADC_CH

#ifdef CONFIG_OS_DMA
static void adc_ctrl_free_dma_scratch_locked(stm32h7_adc_ctrl *ctrl)
{
  if (ctrl->dma_scratch_heap && ctrl->dma_scratch_cpu != NULL)
    {
      (void)os_dma_free((uint8_t *)ctrl->dma_scratch_cpu);
    }

  ctrl->dma_scratch_cpu = NULL;
  ctrl->dma_scratch_dma = 0u;
  ctrl->dma_scratch_heap = false;
}

/* Resolve persistent cache-line-aligned DMA scratch once per 0->1 open.
 * Unreachable domains (e.g. ADC3 BDMA on AXI/DTCM priv) allocate one persistent
 * 32 B scratch block in D3_SRAM4 here and release it on 1->0 close (zero
 * per-sample heap allocation on the I/O hot path).
 */
static os_result adc_ctrl_alloc_dma_scratch_locked(stm32h7_adc_ctrl *ctrl)
{
  size_t line_bytes = stm32h7_adc_cache_line_bytes();
  uintptr_t dma_addr = 0u;
  os_result rc;

  if (line_bytes == sizeof(ctrl->dma_scratch) &&
      (((uintptr_t)ctrl->dma_scratch) % line_bytes) == 0u &&
      os_dma_resolve_range(ctrl->dma_master_id,
                           (uintptr_t)ctrl->dma_scratch,
                           line_bytes,
                           OS_MEMORY_ACCESS_WRITE,
                           &dma_addr).code == OS_OK)
    {
      ctrl->dma_scratch_cpu = ctrl->dma_scratch;
      ctrl->dma_scratch_dma = dma_addr;
      ctrl->dma_scratch_heap = false;
    }
  else
    {
      uint8_t *alloc_cpu = NULL;

      rc = os_dma_alloc(ctrl->dma_master_id,
                        OS_DMA_ALLOC_FAST,
                        line_bytes,
                        line_bytes,
                        &alloc_cpu,
                        &dma_addr);
      if (rc.code != OS_OK)
        {
          return rc;
        }

      ctrl->dma_scratch_cpu = (uint16_t *)(uintptr_t)alloc_cpu;
      ctrl->dma_scratch_dma = dma_addr;
      ctrl->dma_scratch_heap = true;
    }

  rc = os_dma_sync_range((uintptr_t)ctrl->dma_scratch_cpu,
                         line_bytes,
                         OS_DMA_SYNC_CLEAN_INVALIDATE);
  if (rc.code != OS_OK)
    {
      adc_ctrl_free_dma_scratch_locked(ctrl);
      return rc;
    }

  return OS_RESULT_OK;
}
#endif

static os_result adc_ctrl_init_hal_locked(stm32h7_adc_ctrl *ctrl,
                                          uint32_t channel_count)
{
  const struct stm32h7_adc_driver_config *cfg = ctrl->cfg;
  stm32h7_adc_hal_init_params params;
  os_result rc;

  params.instance            = cfg->instance;
  params.channel_count       = channel_count;
  params.ext_trig_conv       = ADC_SOFTWARE_START;
  params.ext_trig_edge       = ADC_EXTERNALTRIGCONVEDGE_NONE;
  params.overrun             = ADC_OVR_DATA_OVERWRITTEN;
  params.dma_mode            = (cfg->transport_mode == OS_TRANSPORT_DMA)
                                 ? STM32H7_ADC_IP_DMA_ONESHOT
                                 : STM32H7_ADC_IP_DMA_NONE;
  params.resolution_bits     = cfg->resolution_bits;
  params.is_adc3_v90         = cfg->is_adc3_v90;
  params.low_power_auto_wait = (cfg->transport_mode == OS_TRANSPORT_POLL);

  rc = stm32h7_adc_init_hal(&ctrl->hadc, &params);
  if (rc.code == OS_OK)
    {
      ctrl->configured_count = channel_count;
    }

  return rc;
}

static os_result adc_ctrl_calibrate_locked(stm32h7_adc_ctrl *ctrl,
                                           os_deadline deadline)
{
  os_result rc = stm32h7_adc_calibrate_hw(&ctrl->hadc,
                                          ctrl->cfg->is_adc3_v90,
                                          true,
                                          ADC_SINGLE_ENDED,
                                          deadline,
                                          &ctrl->calibrated);
  if (rc.code == OS_OK)
    {
      ctrl->last_configured_ch = NULL;
    }

  return rc;
}

static os_result adc_ctrl_open_ref_locked(stm32h7_adc_ctrl *ctrl)
{
  os_result rc;

  if (ctrl->open_refcount == UINT16_MAX)
    {
      return ADC_RES(OS_BUSY);
    }

  if (ctrl->open_refcount == 0u)
    {
      rc = os_device_clock_enable(ctrl->dev);
      if (rc.code != OS_OK)
        {
          return rc;
        }

      rc = adc_ctrl_init_hal_locked(ctrl, 1u);
      if (rc.code != OS_OK)
        {
          goto err_clk;
        }

      rc = adc_ctrl_calibrate_locked(ctrl, OS_DEADLINE_MS(50));
      if (rc.code != OS_OK)
        {
          goto err_deinit;
        }

#ifdef CONFIG_OS_DMA
      if (ctrl->cfg->transport_mode == OS_TRANSPORT_DMA && ctrl->dma_valid)
        {
          rc = adc_ctrl_alloc_dma_scratch_locked(ctrl);
          if (rc.code != OS_OK)
            {
              goto err_deinit;
            }
        }
#endif

      if (ctrl->cfg->transport_mode == OS_TRANSPORT_IRQ)
        {
          rc = stm32h7_adc_irq_register(ctrl->cfg->instance_number,
                                        ctrl->cfg->irqn,
                                        ctrl->cfg->irq_priority,
                                        &ctrl->irq_target);
          if (rc.code != OS_OK)
            {
              goto err_scratch;
            }
          ctrl->irq_registered = true;
        }
    }

  ctrl->open_refcount++;
  return OS_RESULT_OK;

err_scratch:
#ifdef CONFIG_OS_DMA
  adc_ctrl_free_dma_scratch_locked(ctrl);
#endif
err_deinit:
  (void)HAL_ADC_DeInit(&ctrl->hadc);
  ctrl->calibrated = false;
err_clk:
  os_device_clock_disable(ctrl->dev);
  return rc;
}

#ifdef CONFIG_OS_DMA
static os_result adc_ctrl_check_dma_quiesced(stm32h7_adc_ctrl *ctrl)
{
  os_status_code dma_code = stm32h7_dma_pair_status(&ctrl->dma_tok, NULL);

  if (dma_code != OS_OK)
    {
      if (dma_code == OS_IO_ERROR)
        {
          ctrl->hw_faulted = true;
        }
      return ADC_RES(dma_code);
    }

  return OS_RESULT_OK;
}
#endif

static os_result adc_ctrl_close_ref_locked(stm32h7_adc_ctrl *ctrl,
                                           os_deadline deadline)
{
  ADC_TypeDef *inst;

  if (ctrl->open_refcount == 0u)
    {
      return OS_RESULT_OK;
    }

  if (ctrl->open_refcount > 1u)
    {
      ctrl->open_refcount--;
      return OS_RESULT_OK;
    }

  inst = ctrl->cfg->instance;
  LL_ADC_DisableIT_EOC(inst);
  LL_ADC_DisableIT_EOS(inst);
  LL_ADC_DisableIT_OVR(inst);
  (void)stm32h7_adc_disable_hw(inst, deadline);

  if (ctrl->cfg->instance_number == 3u)
    {
      LL_ADC_SetCommonPathInternalCh(__LL_ADC_COMMON_INSTANCE(inst),
                                     LL_ADC_PATH_INTERNAL_NONE);
    }

  if (ctrl->irq_registered)
    {
      stm32h7_adc_irq_unregister(ctrl->cfg->instance_number, &ctrl->irq_target);
      ctrl->irq_registered = false;
    }

#ifdef CONFIG_OS_DMA
  if (ctrl->dma_valid)
    {
      os_result dma_rc;

      (void)stm32h7_dma_stop_sync(&ctrl->dma_tok, 0u);
      dma_rc = adc_ctrl_check_dma_quiesced(ctrl);
      if (dma_rc.code != OS_OK)
        {
          return dma_rc;
        }
    }
#endif

  (void)HAL_ADC_DeInit(&ctrl->hadc);
  ctrl->calibrated = false;
  ctrl->last_configured_ch = NULL;
#ifdef CONFIG_OS_DMA
  adc_ctrl_free_dma_scratch_locked(ctrl);
#endif
  os_device_clock_disable(ctrl->dev);
  ctrl->open_refcount = 0u;
  return OS_RESULT_OK;
}

#endif /* CONFIG_STM32H7_ADC_CH */

#ifdef CONFIG_STM32H7_ADC

static os_result stm32h7_adc_driver_probe(
    const os_device_desc *dev,
    const struct stm32h7_adc_driver_config *cfg)
{
  stm32h7_adc_base_cfg base_cfg;
  stm32h7_adc_ctrl *slot;
  uint8_t dma_master_id = 0u;
  os_result rc;

  if (dev == NULL || cfg == NULL || cfg->instance == NULL)
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->family != OS_FAMILY_NONE || dev->family_config != NULL)
    {
      return ADC_RES(OS_TYPE_MISMATCH);
    }

  if (dev->drv_priv == 0u)
    {
      return ADC_RES(OS_UNAVAILABLE);
    }

  if (cfg->vref_uv < STM32H7_ADC_MIN_VREF_UV ||
      cfg->vref_uv > STM32H7_ADC_MAX_VREF_UV ||
      (cfg->transport_mode != OS_TRANSPORT_POLL &&
       cfg->transport_mode != OS_TRANSPORT_IRQ &&
       cfg->transport_mode != OS_TRANSPORT_DMA))
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  base_cfg.instance        = cfg->instance;
  base_cfg.instance_number = cfg->instance_number;
  base_cfg.irqn            = cfg->irqn;
  base_cfg.irq_priority    = cfg->irq_priority;
  base_cfg.resolution_bits = cfg->resolution_bits;
  base_cfg.is_adc3_v90     = cfg->is_adc3_v90;
  base_cfg.require_dma     = (cfg->transport_mode == OS_TRANSPORT_DMA);

  rc = stm32h7_adc_validate_base_cfg(dev, &base_cfg, &dma_master_id);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  slot = (stm32h7_adc_ctrl *)(uintptr_t)dev->drv_priv;
  memset(slot, 0, sizeof(*slot));

#ifdef CONFIG_OS_DMA
  if (cfg->transport_mode == OS_TRANSPORT_DMA)
    {
      /* Retain boot.c Stage 10..60 DMA reservation (released at boot.c:1174
       * on os_platform_reset) so untrusted DTB stream collisions fail probe.
       */
      rc = os_device_dma_token(dev, 0u, &slot->dma_tok);
      if (rc.code != OS_OK)
        {
          return rc;
        }
      slot->dma_master_id = dma_master_id;
      slot->dma_listener.on_dma_event = on_ctrl_dma_event;
      slot->dma_valid = true;
    }
#else
  (void)dma_master_id;
#endif

  slot->in_use                = true;
  slot->dev                   = dev;
  slot->cfg                   = cfg;
  slot->hadc.Instance         = cfg->instance;
  spin_lock_init(&slot->isr_lock);
  slot->irq_target.on_adc_irq = on_ctrl_adc_irq;
  nxmutex_init(&slot->bus_lock);
  nxsem_init(&slot->done_sem, 0, 0);
  (void)nxsem_set_protocol(&slot->done_sem, SEM_PRIO_NONE);

  /* Silence ADC while boot.c holds the parent OS_FAMILY_NONE RCC clock ref
   * (balanced 1:1 by boot.c:1177 on os_platform_reset; analog ADVREGEN stays
   * powered down via HAL_ADC_DeInit on 1->0 close).
   */
  (void)stm32h7_adc_disable_hw(cfg->instance, OS_DEADLINE_MS(10));
  return OS_RESULT_OK;
}

static uintptr_t stm32h7_adc_exclusive_mmio(
    const struct stm32h7_adc_driver_config *cfg)
{
  return (uintptr_t)cfg->instance;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_adc_driver,
                       struct stm32h7_adc_driver_config,
                       stm32h7_adc_priv_storage,
                       stm32h7_adc_driver_probe,
                       0u,
                       0u,
                       stm32h7_adc_exclusive_mmio);

#endif /* CONFIG_STM32H7_ADC */

#ifdef CONFIG_STM32H7_ADC_CH

static int32_t adc_convert_signed_raw(uint32_t hw_code,
                                      uint8_t resolution_bits,
                                      bool differential)
{
  int32_t mid;

  if (!differential)
    {
      return (int32_t)hw_code;
    }

  mid = (int32_t)(UINT32_C(1) << (resolution_bits - 1u));
  return (int32_t)hw_code - mid;
}

static bool adc_ch_is_cancelled(const stm32h7_adc_ch_hw *ch)
{
  return os_adc_backend_is_cancelled(&ch->backend);
}

/* Loop until transfer completes, caller aborts, or wait expires/fails so a
 * delayed nxsem_post() from a prior adc_ch_signal_abort() never terminates a
 * new I/O.
 */
static os_result adc_wait_xfer_done(stm32h7_adc_ctrl *ctrl,
                                    stm32h7_adc_ch_hw *ch,
                                    os_deadline deadline,
                                    bool disable_adc_it,
                                    bool *out_aborted,
                                    bool *out_done,
                                    bool *out_err)
{
  ADC_TypeDef *inst = ctrl->cfg->instance;
  os_result rc;
  bool aborted;
  bool done;
  bool err;

  for (;;)
    {
      irqstate_t flags;

      rc = os_typed_sem_wait_deadline(&ctrl->done_sem, deadline, OS_DOMAIN_ADC);

      flags = spin_lock_irqsave(&ctrl->isr_lock);
      aborted = os_adc_backend_is_cancelled(&ch->backend);
      done = ctrl->xfer_done;
      err = ctrl->xfer_error;
      if (done || aborted || rc.code != OS_OK)
        {
          if (disable_adc_it)
            {
              LL_ADC_DisableIT_EOC(inst);
              LL_ADC_DisableIT_OVR(inst);
            }
#ifdef CONFIG_OS_DMA
          ctrl->dma_active = false;
#endif
          __atomic_store_n(&ctrl->active_ch, NULL, __ATOMIC_RELEASE);
          spin_unlock_irqrestore(&ctrl->isr_lock, flags);
          break;
        }
      spin_unlock_irqrestore(&ctrl->isr_lock, flags);
    }

  *out_aborted = aborted;
  *out_done = done;
  *out_err = err;
  return rc;
}

static os_result adc_ch_select_hw_locked(stm32h7_adc_ctrl *ctrl,
                                         const stm32h7_adc_ch_hw *ch,
                                         uint32_t count,
                                         os_deadline deadline)
{
  ADC_TypeDef *inst = ctrl->cfg->instance;
  os_result rc;

  if (ctrl->last_configured_ch == ch && LL_ADC_IsEnabled(inst))
    {
      return OS_RESULT_OK;
    }

  rc = stm32h7_adc_disable_hw(inst, deadline);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  if (ctrl->configured_count != count)
    {
      LL_ADC_REG_SetSequencerLength(inst, stm32h7_adc_ip_seq_length(count));
      ctrl->hadc.Init.NbrOfConversion = count;
      ctrl->hadc.Init.ScanConvMode = (count > 1u) ? ADC_SCAN_ENABLE
                                                  : ADC_SCAN_DISABLE;
      ctrl->configured_count = count;
    }

  rc = stm32h7_adc_config_channels_hw(&ctrl->hadc,
                                      ctrl->cfg->is_adc3_v90,
                                      ctrl->cfg->instance_number == 3u,
                                      ch->cfg->channels,
                                      count);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  rc = stm32h7_adc_enable_hw(inst, deadline);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  ctrl->last_configured_ch = ch;
  return OS_RESULT_OK;
}

static os_result adc_ch_sample_poll_locked(stm32h7_adc_ctrl *ctrl,
                                           stm32h7_adc_ch_hw *ch,
                                           int32_t *out_raw,
                                           uint32_t count,
                                           os_deadline deadline)
{
  ADC_TypeDef *inst = ctrl->cfg->instance;
  bool is_diff = ch->cfg->channels[0].differential;
  uint8_t res_bits = ctrl->cfg->resolution_bits;
  uint32_t i;

  LL_ADC_ClearFlag_EOC(inst);
  LL_ADC_ClearFlag_EOS(inst);
  LL_ADC_ClearFlag_OVR(inst);
  LL_ADC_REG_StartConversion(inst);

  for (i = 0u; i < count; i++)
    {
      while (!LL_ADC_IsActiveFlag_EOC(inst))
        {
          if (LL_ADC_IsActiveFlag_OVR(inst))
            {
              LL_ADC_ClearFlag_OVR(inst);
              (void)stm32h7_adc_stop_conversion_hw(inst, OS_DEADLINE_MS(5));
              return ADC_RES(OS_IO_ERROR);
            }

          if (adc_ch_is_cancelled(ch))
            {
              (void)stm32h7_adc_stop_conversion_hw(inst, OS_DEADLINE_MS(5));
              return ADC_RES(OS_CANCELLED);
            }

          if (os_typed_deadline_expired(deadline))
            {
              (void)stm32h7_adc_stop_conversion_hw(inst, OS_DEADLINE_MS(5));
              return ADC_RES(OS_TIMEOUT);
            }
        }

      if (LL_ADC_IsActiveFlag_OVR(inst))
        {
          LL_ADC_ClearFlag_OVR(inst);
          (void)stm32h7_adc_stop_conversion_hw(inst, OS_DEADLINE_MS(5));
          return ADC_RES(OS_IO_ERROR);
        }

      out_raw[i] = adc_convert_signed_raw(
          LL_ADC_REG_ReadConversionData32(inst), res_bits, is_diff);
    }

  LL_ADC_ClearFlag_EOS(inst);
  return OS_RESULT_OK;
}

static bool adc_try_claim_ch_locked(stm32h7_adc_ctrl *ctrl,
                                    stm32h7_adc_ch_hw *ch)
{
  if (os_adc_backend_is_cancelled(&ch->backend))
    {
      __atomic_store_n(&ctrl->active_ch, NULL, __ATOMIC_RELEASE);
      return false;
    }
  __atomic_store_n(&ctrl->active_ch, ch, __ATOMIC_SEQ_CST);
  if (os_adc_backend_is_cancelled(&ch->backend))
    {
      __atomic_store_n(&ctrl->active_ch, NULL, __ATOMIC_RELEASE);
      return false;
    }
  ctrl->xfer_done  = false;
  ctrl->xfer_error = false;
  return true;
}

static os_result adc_map_xfer_error(os_result rc, bool aborted, bool err)
{
  if (aborted)
    {
      return ADC_RES(OS_CANCELLED);
    }
  if (err)
    {
      return ADC_RES(OS_IO_ERROR);
    }
  return (rc.code != OS_OK) ? rc : ADC_RES(OS_TIMEOUT);
}

static os_result adc_ch_sample_irq_locked(stm32h7_adc_ctrl *ctrl,
                                          stm32h7_adc_ch_hw *ch,
                                          int32_t *out_raw,
                                          uint32_t count,
                                          os_deadline deadline)
{
  ADC_TypeDef *inst = ctrl->cfg->instance;
  bool is_diff = ch->cfg->channels[0].differential;
  uint8_t res_bits = ctrl->cfg->resolution_bits;
  irqstate_t flags;
  bool aborted = false;
  bool done = false;
  bool err = false;
  os_result rc;
  uint32_t i;

  os_typed_sem_drain(&ctrl->done_sem);

  flags = spin_lock_irqsave(&ctrl->isr_lock);
  if (!adc_try_claim_ch_locked(ctrl, ch))
    {
      spin_unlock_irqrestore(&ctrl->isr_lock, flags);
      return ADC_RES(OS_CANCELLED);
    }
  ctrl->irq_rx_idx   = 0u;
  ctrl->irq_rx_count = count;
  LL_ADC_ClearFlag_EOC(inst);
  LL_ADC_ClearFlag_EOS(inst);
  LL_ADC_ClearFlag_OVR(inst);
  LL_ADC_EnableIT_EOC(inst);
  LL_ADC_EnableIT_OVR(inst);
  LL_ADC_REG_StartConversion(inst);
  spin_unlock_irqrestore(&ctrl->isr_lock, flags);

  rc = adc_wait_xfer_done(ctrl, ch, deadline, true, &aborted, &done, &err);
  if (aborted || rc.code != OS_OK || !done || err)
    {
      (void)stm32h7_adc_stop_conversion_hw(inst, OS_DEADLINE_MS(5));
      return adc_map_xfer_error(rc, aborted, err);
    }

  for (i = 0u; i < count; i++)
    {
      out_raw[i] = adc_convert_signed_raw(ctrl->irq_buf[i], res_bits, is_diff);
    }

  return OS_RESULT_OK;
}

#ifdef CONFIG_OS_DMA
static os_result adc_ch_sample_dma_locked(stm32h7_adc_ctrl *ctrl,
                                          stm32h7_adc_ch_hw *ch,
                                          int32_t *out_raw,
                                          uint32_t count,
                                          os_deadline deadline)
{
  ADC_TypeDef *inst = ctrl->cfg->instance;
  size_t line_bytes = stm32h7_adc_cache_line_bytes();
  uintptr_t dr_addr = LL_ADC_DMA_GetRegAddr(inst, LL_ADC_DMA_REG_REGULAR_DATA);
  bool is_diff = ch->cfg->channels[0].differential;
  uint8_t res_bits = ctrl->cfg->resolution_bits;
  irqstate_t flags;
  bool aborted = false;
  bool done = false;
  bool err = false;
  os_result rc;
  uint32_t i;

  if (ctrl->dma_scratch_cpu == NULL)
    {
      return ADC_RES(OS_UNAVAILABLE);
    }

  os_typed_sem_drain(&ctrl->done_sem);

  /* Mandatory pre-DMA DCache invalidate (Cortex-M7 WBWA SRAM discipline) */
  rc = os_dma_sync_range((uintptr_t)ctrl->dma_scratch_cpu, line_bytes,
                         OS_DMA_SYNC_INVALIDATE);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  flags = spin_lock_irqsave(&ctrl->isr_lock);
  if (!adc_try_claim_ch_locked(ctrl, ch))
    {
      spin_unlock_irqrestore(&ctrl->isr_lock, flags);
      return ADC_RES(OS_CANCELLED);
    }
  ctrl->dma_active = true;
  spin_unlock_irqrestore(&ctrl->isr_lock, flags);

  rc = stm32h7_dma_start_oneshot_u16(&ctrl->dma_tok, false, true, dr_addr,
                                     ctrl->dma_scratch_dma, count,
                                     &ctrl->dma_listener);
  if (rc.code != OS_OK)
    {
      flags = spin_lock_irqsave(&ctrl->isr_lock);
      ctrl->dma_active = false;
      __atomic_store_n(&ctrl->active_ch, NULL, __ATOMIC_RELEASE);
      spin_unlock_irqrestore(&ctrl->isr_lock, flags);
      return rc;
    }

  stm32h7_adc_ip_v90_dma_arm(inst, ctrl->cfg->is_adc3_v90, false);
  LL_ADC_ClearFlag_EOC(inst);
  LL_ADC_ClearFlag_EOS(inst);
  LL_ADC_ClearFlag_OVR(inst);
  LL_ADC_REG_StartConversion(inst);

  rc = adc_wait_xfer_done(ctrl, ch, deadline, false, &aborted, &done, &err);
  if (!done || aborted || rc.code != OS_OK || err)
    {
      os_result dma_rc;

      (void)stm32h7_adc_stop_conversion_hw(inst, OS_DEADLINE_MS(5));
      stm32h7_adc_ip_v90_dma_disarm(inst, ctrl->cfg->is_adc3_v90);
      (void)stm32h7_dma_stop_sync(&ctrl->dma_tok, count);
      dma_rc = adc_ctrl_check_dma_quiesced(ctrl);
      if (dma_rc.code != OS_OK)
        {
          return dma_rc;
        }
      return adc_map_xfer_error(rc, aborted, err);
    }

  if (stm32h7_dma_is_drain_pending(&ctrl->dma_tok))
    {
      (void)stm32h7_dma_stop_sync(&ctrl->dma_tok, count);
    }

  rc = adc_ctrl_check_dma_quiesced(ctrl);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  if (ctrl->cfg->is_adc3_v90)
    {
      (void)stm32h7_adc_stop_conversion_hw(inst, OS_DEADLINE_MS(2));
      stm32h7_adc_ip_v90_dma_disarm(inst, true);
    }

  if (LL_ADC_IsActiveFlag_OVR(inst))
    {
      LL_ADC_ClearFlag_OVR(inst);
      return ADC_RES(OS_IO_ERROR);
    }

  /* Mandatory post-DMA DCache invalidate before reading dma_scratch_cpu[] */
  rc = os_dma_sync_range((uintptr_t)ctrl->dma_scratch_cpu, line_bytes,
                         OS_DMA_SYNC_INVALIDATE);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  for (i = 0u; i < count; i++)
    {
      out_raw[i] = adc_convert_signed_raw(ctrl->dma_scratch_cpu[i], res_bits, is_diff);
    }

  return OS_RESULT_OK;
}
#endif

static os_result adc_ch_open(os_adc_backend *hw)
{
  stm32h7_adc_ch_hw *ch = OS_CONTAINER_OF(hw, stm32h7_adc_ch_hw, backend);
  stm32h7_adc_ctrl *ctrl = ch->ctrl;
  os_result rc;

  if (adc_lock_mutex(&ctrl->bus_lock) < 0)
    {
      return ADC_RES(OS_CANCELLED);
    }
  if (ctrl->hw_faulted)
    {
      nxmutex_unlock(&ctrl->bus_lock);
      return ADC_RES(OS_IO_ERROR);
    }
  if (ch->is_open)
    {
      nxmutex_unlock(&ctrl->bus_lock);
      return ADC_RES(OS_BUSY);
    }

  rc = adc_ctrl_open_ref_locked(ctrl);
  if (rc.code == OS_OK)
    {
      ch->is_open = true;
    }
  nxmutex_unlock(&ctrl->bus_lock);
  return rc;
}

static os_result adc_ch_close(os_adc_backend *hw, os_deadline deadline)
{
  stm32h7_adc_ch_hw *ch = OS_CONTAINER_OF(hw, stm32h7_adc_ch_hw, backend);
  stm32h7_adc_ctrl *ctrl = ch->ctrl;
  os_result rc = OS_RESULT_OK;

  adc_lock_mutex_teardown(&ctrl->bus_lock);
  if (ch->is_open)
    {
      rc = adc_ctrl_close_ref_locked(ctrl, deadline);
      if (rc.code == OS_OK)
        {
          ch->is_open = false;
          if (ctrl->last_configured_ch == ch)
            {
              ctrl->last_configured_ch = NULL;
            }
        }
    }
  nxmutex_unlock(&ctrl->bus_lock);
  return rc;
}

static os_result adc_ch_sample(os_adc_backend *hw,
                               int32_t *out_raw,
                               uint32_t count,
                               os_deadline deadline)
{
  stm32h7_adc_ch_hw *ch = OS_CONTAINER_OF(hw, stm32h7_adc_ch_hw, backend);
  stm32h7_adc_ctrl *ctrl = ch->ctrl;
  os_result rc;

  if (out_raw == NULL || count != ch->cfg->channel_count)
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  if (adc_lock_mutex(&ctrl->bus_lock) < 0)
    {
      return ADC_RES(OS_CANCELLED);
    }

  if (!ch->is_open)
    {
      rc = ADC_RES(OS_INVALID_CONTEXT);
    }
  else if (ctrl->hw_faulted)
    {
      rc = ADC_RES(OS_IO_ERROR);
    }
  else if (adc_ch_is_cancelled(ch))
    {
      rc = ADC_RES(OS_CANCELLED);
    }
  else if (os_typed_deadline_expired(deadline))
    {
      rc = ADC_RES(OS_TIMEOUT);
    }
  else
    {
      rc = adc_ch_select_hw_locked(ctrl, ch, count, deadline);
      if (rc.code == OS_OK)
        {
          if (ctrl->cfg->transport_mode == OS_TRANSPORT_POLL)
            {
              rc = adc_ch_sample_poll_locked(ctrl, ch, out_raw, count, deadline);
            }
          else if (ctrl->cfg->transport_mode == OS_TRANSPORT_IRQ)
            {
              rc = adc_ch_sample_irq_locked(ctrl, ch, out_raw, count, deadline);
            }
#ifdef CONFIG_OS_DMA
          else if (ctrl->cfg->transport_mode == OS_TRANSPORT_DMA &&
                   ctrl->dma_valid)
            {
              rc = adc_ch_sample_dma_locked(ctrl, ch, out_raw, count, deadline);
            }
#endif
          else
            {
              rc = ADC_RES(OS_UNSUPPORTED);
            }
        }
    }

  nxmutex_unlock(&ctrl->bus_lock);
  return rc;
}

static void adc_ch_signal_abort(os_adc_backend *hw)
{
  stm32h7_adc_ch_hw *ch = OS_CONTAINER_OF(hw, stm32h7_adc_ch_hw, backend);
  stm32h7_adc_ctrl *ctrl = ch->ctrl;
  irqstate_t flags;
  bool wake = false;

  flags = spin_lock_irqsave(&ctrl->isr_lock);
  if (__atomic_load_n(&ctrl->active_ch, __ATOMIC_SEQ_CST) == ch)
    {
      wake = true;
    }
  spin_unlock_irqrestore(&ctrl->isr_lock, flags);

  if (wake)
    {
      nxsem_post(&ctrl->done_sem);
    }
}

/* Factory calibration words (VREFINT_CAL, TS_CAL1, TS_CAL2) scale according to
 * stm32h7_adc_ip_cal_bits(): 12-bit on V90 ADC3, 16-bit on V5 ADC3.
 */
static uint32_t adc_scale_to_cal_bits(const stm32h7_adc_ch_hw *ch,
                                      uint32_t raw_code)
{
  uint8_t cal_bits = stm32h7_adc_ip_cal_bits(ch->ctrl->cfg->is_adc3_v90);
  uint8_t res_bits = ch->fam_cfg->resolution_bits;

  if (res_bits <= cal_bits)
    {
      return raw_code << (cal_bits - res_bits);
    }

  return raw_code >> (res_bits - cal_bits);
}

static os_result adc_ch_calc_vref_uv(os_adc_backend *hw,
                                     int32_t raw_code,
                                     uint32_t *out_vref_uv)
{
  stm32h7_adc_ch_hw *ch = OS_CONTAINER_OF(hw, stm32h7_adc_ch_hw, backend);
  uint32_t max_code;
  uint32_t cal_all_ones;
  uint32_t cal_val;
  uint32_t raw_scaled;
  uint64_t num;
  uint64_t q;

  if (out_vref_uv == NULL ||
      ch->fam_cfg->internal_kind != OS_ADC_INTERNAL_VREFINT ||
      ch->fam_cfg->resolution_bits == 0u ||
      ch->fam_cfg->resolution_bits > 16u)
    {
      return ADC_RES(OS_UNSUPPORTED);
    }

  max_code = (UINT32_C(1) << ch->fam_cfg->resolution_bits) - 1u;
  if (raw_code <= 0 || (uint32_t)raw_code > max_code)
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  cal_all_ones =
      (UINT32_C(1) << stm32h7_adc_ip_cal_bits(ch->ctrl->cfg->is_adc3_v90)) - 1u;
  cal_val = (uint32_t)(*VREFINT_CAL_ADDR);
  if (cal_val == 0u || cal_val >= cal_all_ones)
    {
      return ADC_RES(OS_IO_ERROR);
    }

  raw_scaled = adc_scale_to_cal_bits(ch, (uint32_t)raw_code);
  if (raw_scaled == 0u)
    {
      return ADC_RES(OS_IO_ERROR);
    }

  num = (uint64_t)cal_val * (uint64_t)VREFINT_CAL_VREF * UINT64_C(1000);
  q = (num + ((uint64_t)raw_scaled / 2u)) / (uint64_t)raw_scaled;
  if (q > UINT32_MAX)
    {
      return ADC_RES(OS_IO_ERROR);
    }

  *out_vref_uv = (uint32_t)q;
  return OS_RESULT_OK;
}

static os_result adc_ch_calc_temp_mc(os_adc_backend *hw,
                                     int32_t raw_code,
                                     uint32_t vref_uv,
                                     int32_t *out_mc)
{
  stm32h7_adc_ch_hw *ch = OS_CONTAINER_OF(hw, stm32h7_adc_ch_hw, backend);
  uint32_t max_code;
  uint32_t cal_all_ones;
  uint32_t cal1_u;
  uint32_t cal2_u;
  int64_t cal1;
  int64_t cal2;
  int64_t cal_vref_uv;
  int64_t raw_scaled;
  int64_t num;
  int64_t den;
  int64_t delta_mc;
  int64_t total_mc;

  if (out_mc == NULL ||
      ch->fam_cfg->internal_kind != OS_ADC_INTERNAL_TEMP_SENSOR ||
      ch->fam_cfg->resolution_bits == 0u ||
      ch->fam_cfg->resolution_bits > 16u)
    {
      return ADC_RES(OS_UNSUPPORTED);
    }

  max_code = (UINT32_C(1) << ch->fam_cfg->resolution_bits) - 1u;
  if (raw_code <= 0 || (uint32_t)raw_code > max_code ||
      vref_uv < STM32H7_ADC_MIN_VREF_UV ||
      vref_uv > STM32H7_ADC_MAX_VREF_UV)
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  cal_all_ones =
      (UINT32_C(1) << stm32h7_adc_ip_cal_bits(ch->ctrl->cfg->is_adc3_v90)) - 1u;
  cal1_u = (uint32_t)(*TEMPSENSOR_CAL1_ADDR);
  cal2_u = (uint32_t)(*TEMPSENSOR_CAL2_ADDR);
  if (cal1_u == 0u || cal1_u >= cal_all_ones ||
      cal2_u == 0u || cal2_u >= cal_all_ones ||
      cal2_u <= cal1_u)
    {
      return ADC_RES(OS_IO_ERROR);
    }

  cal1 = (int64_t)cal1_u;
  cal2 = (int64_t)cal2_u;

  /* With raw_scaled <= 65535 and vref_uv <= 3.6e6, |num| < 2.4e16 << INT64_MAX */
  cal_vref_uv = (int64_t)TEMPSENSOR_CAL_VREFANALOG * INT64_C(1000);
  raw_scaled = (int64_t)adc_scale_to_cal_bits(ch, (uint32_t)raw_code);
  num = (raw_scaled * (int64_t)vref_uv - cal1 * cal_vref_uv) *
        (int64_t)(TEMPSENSOR_CAL2_TEMP - TEMPSENSOR_CAL1_TEMP) * INT64_C(1000);
  den = (cal2 - cal1) * cal_vref_uv;

  delta_mc = (num >= 0) ? ((num + (den / 2)) / den)
                        : ((num - (den / 2)) / den);
  total_mc = delta_mc + (int64_t)TEMPSENSOR_CAL1_TEMP * INT64_C(1000);
  if (total_mc < (int64_t)INT32_MIN || total_mc > (int64_t)INT32_MAX)
    {
      return ADC_RES(OS_IO_ERROR);
    }

  *out_mc = (int32_t)total_mc;
  return OS_RESULT_OK;
}

static os_result adc_ch_calibrate(os_adc_backend *hw, os_deadline deadline)
{
  stm32h7_adc_ch_hw *ch = OS_CONTAINER_OF(hw, stm32h7_adc_ch_hw, backend);
  stm32h7_adc_ctrl *ctrl = ch->ctrl;
  os_result rc;

  if (adc_lock_mutex(&ctrl->bus_lock) < 0)
    {
      return ADC_RES(OS_CANCELLED);
    }
  if (!ch->is_open)
    {
      nxmutex_unlock(&ctrl->bus_lock);
      return ADC_RES(OS_INVALID_CONTEXT);
    }
  if (ctrl->hw_faulted)
    {
      nxmutex_unlock(&ctrl->bus_lock);
      return ADC_RES(OS_IO_ERROR);
    }

  rc = adc_ctrl_calibrate_locked(ctrl, deadline);
  nxmutex_unlock(&ctrl->bus_lock);
  return rc;
}

static os_result adc_ch_get_calibrated(os_adc_backend *hw, bool *out_calibrated)
{
  stm32h7_adc_ch_hw *ch = OS_CONTAINER_OF(hw, stm32h7_adc_ch_hw, backend);

  if (out_calibrated == NULL)
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  *out_calibrated = ch->ctrl->calibrated;
  return OS_RESULT_OK;
}

static os_result adc_ch_shutdown(os_adc_backend *hw)
{
  return adc_ch_close(hw, OS_DEADLINE_MS(20));
}

static const os_adc_backend_ops g_stm32h7_adc_ch_ops =
{
  .open           = adc_ch_open,
  .close          = adc_ch_close,
  .sample         = adc_ch_sample,
  .signal_abort   = adc_ch_signal_abort,
  .calc_vref_uv   = adc_ch_calc_vref_uv,
  .calc_temp_mc   = adc_ch_calc_temp_mc,
  .calibrate      = adc_ch_calibrate,
  .get_calibrated = adc_ch_get_calibrated,
  .shutdown       = adc_ch_shutdown
};

static os_result stm32h7_adc_ch_driver_probe(
    const os_device_desc *dev,
    const struct stm32h7_adc_ch_driver_config *cfg)
{
  const os_adc_family_config_t *fam_cfg;
  stm32h7_adc_ctrl *ctrl;
  stm32h7_adc_ch_hw *slot;
  os_adc_input_mode exp_mode;
  os_adc_internal_kind exp_internal;
  uint32_t exp_full_scale;

  if (dev == NULL || cfg == NULL || cfg->parent_adc == NULL ||
      dev->family != OS_FAMILY_ADC)
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return ADC_RES(OS_UNAVAILABLE);
    }

  fam_cfg = (const os_adc_family_config_t *)(uintptr_t)dev->family_config;
  if (fam_cfg == NULL)
    {
      return ADC_RES(OS_CONFIG_CONFLICT);
    }

  ctrl = adc_ctrl_find_by_device(cfg->parent_adc);
  if (ctrl == NULL || ctrl->cfg == NULL)
    {
      return ADC_RES(OS_DEPENDENCY_FAILED);
    }

  if (!stm32h7_adc_hw_channels_valid(ctrl->cfg->instance_number == 3u,
                                     cfg->channels,
                                     cfg->channel_count,
                                     true))
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  exp_mode = cfg->channels[0].differential ? OS_ADC_INPUT_DIFFERENTIAL
                                           : OS_ADC_INPUT_SINGLE_ENDED;
  exp_internal = (cfg->channel_count == 1u)
                   ? (os_adc_internal_kind)cfg->channels[0].internal_kind
                   : OS_ADC_INTERNAL_NONE;
  exp_full_scale = (UINT32_C(1) << ctrl->cfg->resolution_bits) - 1u;

  if (fam_cfg->resolution_bits != ctrl->cfg->resolution_bits ||
      fam_cfg->group_channel_count != cfg->channel_count ||
      fam_cfg->input_mode != exp_mode ||
      fam_cfg->internal_kind != exp_internal ||
      fam_cfg->full_scale_code != exp_full_scale ||
      fam_cfg->vref_uv != ctrl->cfg->vref_uv)
    {
      return ADC_RES(OS_CONFIG_CONFLICT);
    }

  slot = (stm32h7_adc_ch_hw *)(uintptr_t)dev->drv_priv;
  memset(slot, 0, sizeof(*slot));
  slot->backend.ops = &g_stm32h7_adc_ch_ops;
  slot->cfg         = cfg;
  slot->fam_cfg     = fam_cfg;
  slot->ctrl        = ctrl;

  if (os_adc_register_device(dev, &slot->backend).code != OS_OK)
    {
      memset(slot, 0, sizeof(*slot));
      return ADC_RES(OS_CONFIG_CONFLICT);
    }

  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_adc_ch_driver,
                    struct stm32h7_adc_ch_driver_config,
                    stm32h7_adc_ch_priv_storage,
                    stm32h7_adc_ch_driver_probe);

#endif /* CONFIG_STM32H7_ADC_CH */
#endif /* CONFIG_STM32H7_ADC || CONFIG_STM32H7_ADC_CH */

#endif /* CONFIG_STM32H7_ADC || CONFIG_STM32H7_ADC_CH || CONFIG_STM32H7_ADC_STREAM */
