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
 *  - Asynchronous ADC clock mode with /2 prescaler (ADC_CLOCK_ASYNC_DIV2,
 *    f_ADC = kernel_hz / 2 <= 50 MHz).
 *  - ADC1/ADC2 (16-bit D2 domain): PCSEL + BOOST (via HAL) + offset+linearity
 *    calibration + DMNGT DMA_ONESHOT/DMA_CIRCULAR + shared ADC_IRQn (18).
 *  - ADC3 (D3 domain, 16-bit V5 on H743/H750 or 12-bit V5_V90 on H723/H735):
 *    internal VREFINT/TempSensor/VBAT + ADC3_IRQn (127).
 *  - Zero floating-point arithmetic, zero bare void*, zero large stack temporaries.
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
#include <arch/chip/stm32h7_cache.h>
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

#if defined(CONFIG_STM32H7_ADC_CH) || \
    (defined(CONFIG_STM32H7_ADC_STREAM) && defined(CONFIG_OS_DMA))
/* Unconditional teardown lock: acquires mtx even if the calling thread has a
 * pending cancellation (-ECANCELED) or signal (-EINTR). Falls back to
 * non-blocking nxmutex_trylock() + uninterruptible 1 ms scheduler sleep so
 * teardown never runs unlocked, never leaks resources, and never livelocks a
 * lower-priority holder.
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
#endif

/* -------------------------------------------------------------------------
 * Shared STM32H7 ADC register & lookup helpers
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

#if defined(CONFIG_STM32H7_ADC_CH) || \
    (defined(CONFIG_STM32H7_ADC_STREAM) && defined(CONFIG_OS_DMA))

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

#endif /* CONFIG_STM32H7_ADC_CH || (CONFIG_STM32H7_ADC_STREAM && CONFIG_OS_DMA) */

os_result stm32h7_adc_stop_conversion_hw(ADC_TypeDef *inst,
                                         os_deadline deadline)
{
  uint64_t fallback_end = os_typed_now_ns() +
                          (uint64_t)STM32H7_ADC_HW_POLL_US * UINT64_C(1000);

  if (!LL_ADC_REG_IsConversionOngoing(inst))
    {
      return OS_RESULT_OK;
    }

  LL_ADC_REG_StopConversion(inst);
  while (LL_ADC_REG_IsStopConversionOngoing(inst))
    {
      if (os_typed_deadline_expired(deadline) ||
          os_typed_now_ns() >= fallback_end)
        {
          return ADC_RES(OS_TIMEOUT);
        }
    }

  return OS_RESULT_OK;
}

os_result stm32h7_adc_disable_hw(ADC_TypeDef *inst, os_deadline deadline)
{
  uint64_t fallback_end = os_typed_now_ns() +
                          (uint64_t)STM32H7_ADC_HW_POLL_US * UINT64_C(1000);
  os_result rc;

  rc = stm32h7_adc_stop_conversion_hw(inst, deadline);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  if (!LL_ADC_IsEnabled(inst))
    {
      return OS_RESULT_OK;
    }

  LL_ADC_Disable(inst);
  while (LL_ADC_IsDisableOngoing(inst))
    {
      if (os_typed_deadline_expired(deadline) ||
          os_typed_now_ns() >= fallback_end)
        {
          return ADC_RES(OS_TIMEOUT);
        }
    }

  return OS_RESULT_OK;
}

#if defined(CONFIG_STM32H7_ADC_CH) || \
    (defined(CONFIG_STM32H7_ADC_STREAM) && defined(CONFIG_OS_DMA))

os_result stm32h7_adc_enable_hw(ADC_TypeDef *inst, os_deadline deadline)
{
  uint64_t fallback_end = os_typed_now_ns() +
                          (uint64_t)STM32H7_ADC_HW_POLL_US * UINT64_C(1000);

  if (LL_ADC_IsEnabled(inst))
    {
      return OS_RESULT_OK;
    }

  LL_ADC_ClearFlag_ADRDY(inst);
  LL_ADC_Enable(inst);
  while (!LL_ADC_IsActiveFlag_ADRDY(inst))
    {
      if (os_typed_deadline_expired(deadline) ||
          os_typed_now_ns() >= fallback_end)
        {
          return ADC_RES(OS_TIMEOUT);
        }
    }

  LL_ADC_ClearFlag_ADRDY(inst);
  return OS_RESULT_OK;
}

os_result stm32h7_adc_config_channels_hw(ADC_HandleTypeDef *hadc,
                                         bool is_adc3_v90,
                                         bool supports_internal,
                                         const stm32h7_adc_hw_channel *channels,
                                         uint32_t count)
{
  ADC_ChannelConfTypeDef s_cfg;
  uint32_t prev_internal = 0u;
  uint32_t i;
  bool any_internal = false;

  if (supports_internal)
    {
      prev_internal =
          LL_ADC_GetCommonPathInternalCh(__LL_ADC_COMMON_INSTANCE(hadc->Instance));
    }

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

      if (channels[i].internal_kind != OS_ADC_INTERNAL_NONE)
        {
          any_internal = true;
        }
    }

  if (supports_internal && any_internal)
    {
      uint32_t new_internal =
          LL_ADC_GetCommonPathInternalCh(__LL_ADC_COMMON_INSTANCE(hadc->Instance));
      if (new_internal != prev_internal)
        {
          /* Wait t_START for newly enabled VREFINT / TempSensor / VBAT bridge */
          up_udelay(15u);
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

  /* ARM AN321 §4.2: drain posted ADC ISR flag clears before IRQ exit. */
  __DSB();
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
  stm32h7_adc_irq_bus *bus;
  uint32_t slot_idx;
  struct stm32h7_irq_config irq_cfg;
  irqstate_t flags;
  os_result rc;

  if (target == NULL)
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  if (instance_number == 1u)
    {
      bus = &g_adc12_irq_bus;
      slot_idx = 0u;
    }
  else if (instance_number == 2u)
    {
      bus = &g_adc12_irq_bus;
      slot_idx = 1u;
    }
  else if (instance_number == 3u)
    {
      bus = &g_adc3_irq_bus;
      slot_idx = 0u;
    }
  else
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  if (adc_lock_mutex(&bus->reg_lock) < 0)
    {
      return ADC_RES(OS_CANCELLED);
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
      rc = stm32h7_irq.attach(&stm32h7_irq,
                              (const uint8_t *)&irq_cfg,
                              &bus->listener);
      if (rc.code != OS_OK)
        {
          flags = spin_lock_irqsave(&bus->lock);
          bus->targets[slot_idx] = NULL;
          spin_unlock_irqrestore(&bus->lock, flags);
          nxmutex_unlock(&bus->reg_lock);
          return rc;
        }

      rc = stm32h7_irq.enable(&stm32h7_irq, (const uint8_t *)&irq_cfg);
      if (rc.code != OS_OK)
        {
          stm32h7_irq_detach(irqn);
          flags = spin_lock_irqsave(&bus->lock);
          bus->targets[slot_idx] = NULL;
          spin_unlock_irqrestore(&bus->lock, flags);
          nxmutex_unlock(&bus->reg_lock);
          return rc;
        }

      bus->irqn = irqn;
      bus->priority = priority;
      bus->attached = true;
    }

  bus->refcount++;
  nxmutex_unlock(&bus->reg_lock);
  return OS_RESULT_OK;
}

void stm32h7_adc_irq_unregister(uint32_t instance_number,
                                stm32h7_adc_irq_target *target)
{
  stm32h7_adc_irq_bus *bus;
  uint32_t slot_idx;
  irqstate_t flags;
  bool removed = false;

  if (target == NULL)
    {
      return;
    }

  if (instance_number == 1u)
    {
      bus = &g_adc12_irq_bus;
      slot_idx = 0u;
    }
  else if (instance_number == 2u)
    {
      bus = &g_adc12_irq_bus;
      slot_idx = 1u;
    }
  else if (instance_number == 3u)
    {
      bus = &g_adc3_irq_bus;
      slot_idx = 0u;
    }
  else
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
  uint8_t                                 dma_master_id;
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
  bool                                    in_use;
} stm32h7_adc_ctrl;

struct stm32h7_adc_ch_hw
{
  os_adc_backend                             backend;
  const os_device_desc                      *dev;
  const struct stm32h7_adc_ch_driver_config *cfg;
  const os_adc_family_config_t              *fam_cfg;
  stm32h7_adc_ctrl                          *ctrl;
  os_adc_dev                                *family_dev;
  volatile bool                              abort_requested;
  bool                                       is_open;
  bool                                       in_use;
};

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
      dev->drv_priv == 0u)
    {
      return NULL;
    }

  ctrl = (stm32h7_adc_ctrl *)dev->drv_priv;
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
  uint32_t isr = inst->ISR;
  uint32_t ier = inst->IER;
  uint32_t active = isr & ier;
  bool wake = false;
  irqstate_t flags;

  if (active == 0u)
    {
      return;
    }

  flags = spin_lock_irqsave(&ctrl->isr_lock);
  if ((active & ADC_ISR_OVR) != 0u)
    {
      LL_ADC_ClearFlag_OVR(inst);
      LL_ADC_DisableIT_EOC(inst);
      LL_ADC_DisableIT_OVR(inst);
      ctrl->xfer_error = true;
      ctrl->xfer_done = true;
      wake = true;
    }
  else if ((active & ADC_ISR_EOC) != 0u)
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
  if ((events & STM32H7_DMA_EV_ERROR) != 0u)
    {
      ctrl->xfer_error = true;
      ctrl->xfer_done = true;
      wake = true;
    }
  else if ((events & STM32H7_DMA_EV_TC) != 0u)
    {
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

static os_result adc_ctrl_init_hal_locked(stm32h7_adc_ctrl *ctrl,
                                          uint32_t channel_count)
{
  const struct stm32h7_adc_driver_config *cfg = ctrl->cfg;
  bool use_dma = (cfg->transport_mode == OS_TRANSPORT_DMA);

  /* Zero entire handle so stale State / ErrorCode / Lock never stick */
  memset(&ctrl->hadc, 0, sizeof(ctrl->hadc));
  ctrl->hadc.Instance                   = cfg->instance;
  ctrl->hadc.Init.ClockPrescaler        = ADC_CLOCK_ASYNC_DIV2;
  ctrl->hadc.Init.Resolution            = stm32h7_adc_ip_hal_resolution(cfg->resolution_bits);
  ctrl->hadc.Init.ScanConvMode          = (channel_count > 1u)
                                            ? ADC_SCAN_ENABLE
                                            : ADC_SCAN_DISABLE;
  ctrl->hadc.Init.EOCSelection          = ADC_EOC_SINGLE_CONV;
  ctrl->hadc.Init.LowPowerAutoWait      = DISABLE;
  ctrl->hadc.Init.ContinuousConvMode    = DISABLE;
  ctrl->hadc.Init.NbrOfConversion       = channel_count;
  ctrl->hadc.Init.DiscontinuousConvMode = DISABLE;
  ctrl->hadc.Init.NbrOfDiscConversion   = 1u;
  ctrl->hadc.Init.ExternalTrigConv      = ADC_SOFTWARE_START;
  ctrl->hadc.Init.ExternalTrigConvEdge  = ADC_EXTERNALTRIGCONVEDGE_NONE;
  ctrl->hadc.Init.Overrun               = ADC_OVR_DATA_OVERWRITTEN;
  ctrl->hadc.Init.LeftBitShift          = ADC_LEFTBITSHIFT_NONE;
  ctrl->hadc.Init.OversamplingMode      = DISABLE;
  stm32h7_adc_ip_init_data_mgmt(&ctrl->hadc.Init,
                                cfg->is_adc3_v90,
                                use_dma ? STM32H7_ADC_IP_DMA_ONESHOT
                                        : STM32H7_ADC_IP_DMA_NONE);

  if (HAL_ADC_Init(&ctrl->hadc) != HAL_OK)
    {
      return ADC_RES(OS_IO_ERROR);
    }

  ctrl->configured_count = channel_count;
  return OS_RESULT_OK;
}

static os_result adc_ctrl_calibrate_locked(stm32h7_adc_ctrl *ctrl,
                                           os_deadline deadline)
{
  uint32_t cal_mode = stm32h7_adc_ip_calib_mode(ctrl->cfg->is_adc3_v90);
  os_result rc;

  rc = stm32h7_adc_disable_hw(ctrl->cfg->instance, deadline);
  if (rc.code != OS_OK)
    {
      return rc;
    }

  if (HAL_ADCEx_Calibration_Start(&ctrl->hadc,
                                  cal_mode,
                                  ADC_SINGLE_ENDED) != HAL_OK)
    {
      return ADC_RES(OS_IO_ERROR);
    }

  if (HAL_ADCEx_Calibration_Start(&ctrl->hadc,
                                  cal_mode,
                                  ADC_DIFFERENTIAL_ENDED) != HAL_OK)
    {
      return ADC_RES(OS_IO_ERROR);
    }

  /* RM0468 §26.4.8 / LL_ADC_DELAY_CALIB_ENABLE_ADC_CYCLES: wait >= 4 ADC
   * clock cycles after ADCAL clears before setting ADEN=1 (1 us satisfies
   * f_ADC down to 4 MHz; at 25 MHz 4 cycles is 160 ns).
   */
  up_udelay(1u);

  ctrl->calibrated = true;
  ctrl->last_configured_ch = NULL;
  return OS_RESULT_OK;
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
          os_device_clock_disable(ctrl->dev);
          return rc;
        }

      rc = adc_ctrl_calibrate_locked(ctrl, OS_DEADLINE_MS(50));
      if (rc.code != OS_OK)
        {
          os_device_clock_disable(ctrl->dev);
          return rc;
        }

      if (ctrl->cfg->transport_mode == OS_TRANSPORT_IRQ)
        {
          rc = stm32h7_adc_irq_register(ctrl->cfg->instance_number,
                                        ctrl->cfg->irqn,
                                        ctrl->cfg->irq_priority,
                                        &ctrl->irq_target);
          if (rc.code != OS_OK)
            {
              os_device_clock_disable(ctrl->dev);
              return rc;
            }
          ctrl->irq_registered = true;
        }
    }

  ctrl->open_refcount++;
  return OS_RESULT_OK;
}

static void adc_ctrl_close_ref_locked(stm32h7_adc_ctrl *ctrl,
                                      os_deadline deadline)
{
  if (ctrl->open_refcount == 0u)
    {
      return;
    }

  ctrl->open_refcount--;
  if (ctrl->open_refcount == 0u)
    {
      ADC_TypeDef *inst = ctrl->cfg->instance;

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
          stm32h7_adc_irq_unregister(ctrl->cfg->instance_number,
                                     &ctrl->irq_target);
          ctrl->irq_registered = false;
        }

      ctrl->last_configured_ch = NULL;
      os_device_clock_disable(ctrl->dev);
    }
}

#endif /* CONFIG_STM32H7_ADC_CH */

#ifdef CONFIG_STM32H7_ADC

static os_result stm32h7_adc_driver_probe(
    const os_device_desc *dev,
    const struct stm32h7_adc_driver_config *cfg)
{
  ADC_TypeDef *expected_inst;
  stm32h7_adc_ctrl *slot;
  uint32_t ker_hz;

  if (dev == NULL || cfg == NULL || cfg->instance == NULL)
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return ADC_RES(OS_UNAVAILABLE);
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
      cfg->vref_uv < STM32H7_ADC_MIN_VREF_UV ||
      cfg->vref_uv > STM32H7_ADC_MAX_VREF_UV ||
      cfg->irq_priority < 8u || cfg->irq_priority > 15u)
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  if (cfg->transport_mode != OS_TRANSPORT_POLL &&
      cfg->transport_mode != OS_TRANSPORT_IRQ &&
      cfg->transport_mode != OS_TRANSPORT_DMA)
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  if (cfg->transport_mode == OS_TRANSPORT_DMA)
    {
#ifndef CONFIG_OS_DMA
      return ADC_RES(OS_UNSUPPORTED);
#endif
    }

  ker_hz = stm32h7_adc_clock_hz();
  if (ker_hz == 0u || ker_hz > STM32H7_ADC_MAX_KER_HZ)
    {
      return ADC_RES(OS_UNAVAILABLE);
    }

  slot = (stm32h7_adc_ctrl *)dev->drv_priv;
  memset(slot, 0, sizeof(*slot));
  slot->in_use                = true;
  slot->dev                   = dev;
  slot->cfg                   = cfg;
  slot->hadc.Instance         = cfg->instance;
  slot->isr_lock              = SP_UNLOCKED;
  slot->irq_target.on_adc_irq = on_ctrl_adc_irq;
  nxmutex_init(&slot->bus_lock);
  nxsem_init(&slot->done_sem, 0, 0);
  (void)nxsem_set_protocol(&slot->done_sem, SEM_PRIO_NONE);

#ifdef CONFIG_OS_DMA
  if (cfg->transport_mode == OS_TRANSPORT_DMA)
    {
      const stm32h7_dma_route_hw_config *dma_cfg =
          stm32h7_find_dma_config(dev, 0u);
      os_result rc;

      if (dma_cfg == NULL ||
          !stm32h7_adc_ip_dma_master_valid(cfg->instance_number,
                                           (uint8_t)dma_cfg->master_id))
        {
          nxmutex_destroy(&slot->bus_lock);
          nxsem_destroy(&slot->done_sem);
          slot->in_use = false;
          return ADC_RES(OS_CONFIG_CONFLICT);
        }

      rc = os_device_dma_token(dev, 0u, &slot->dma_tok);
      if (rc.code != OS_OK)
        {
          nxmutex_destroy(&slot->bus_lock);
          nxsem_destroy(&slot->done_sem);
          slot->in_use = false;
          return rc;
        }
      slot->dma_master_id = (uint8_t)dma_cfg->master_id;
      slot->dma_listener.on_dma_event = on_ctrl_dma_event;
      slot->dma_valid = true;
    }
#endif

  /* boot.c enabled RCC clock before probe; ensure ADC is disabled and park
   * clock until open_refcount transitions 0 -> 1.
   */
  (void)stm32h7_adc_disable_hw(cfg->instance, OS_DEADLINE_MS(10));
  os_device_clock_disable(dev);
  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_adc_driver,
                    struct stm32h7_adc_driver_config,
                    stm32h7_adc_priv_storage,
                    stm32h7_adc_driver_probe);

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

static os_result adc_ch_open(os_adc_backend *hw)
{
  stm32h7_adc_ch_hw *ch = OS_CONTAINER_OF(hw, stm32h7_adc_ch_hw, backend);
  stm32h7_adc_ctrl *ctrl = ch->ctrl;
  os_result rc;

  if (ctrl == NULL)
    {
      return ADC_RES(OS_INVALID_CONTEXT);
    }

  if (adc_lock_mutex(&ctrl->bus_lock) < 0)
    {
      return ADC_RES(OS_CANCELLED);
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
      ch->abort_requested = false;
    }
  nxmutex_unlock(&ctrl->bus_lock);
  return rc;
}

static os_result adc_ch_close(os_adc_backend *hw, os_deadline deadline)
{
  stm32h7_adc_ch_hw *ch = OS_CONTAINER_OF(hw, stm32h7_adc_ch_hw, backend);
  stm32h7_adc_ctrl *ctrl = ch->ctrl;

  if (ctrl == NULL)
    {
      return OS_RESULT_OK;
    }

  adc_lock_mutex_teardown(&ctrl->bus_lock);
  if (ch->is_open)
    {
      ch->is_open = false;
      ch->abort_requested = false;
      if (ctrl->last_configured_ch == ch)
        {
          ctrl->last_configured_ch = NULL;
        }
      adc_ctrl_close_ref_locked(ctrl, deadline);
    }
  nxmutex_unlock(&ctrl->bus_lock);
  return OS_RESULT_OK;
}

static os_result adc_ch_sample(os_adc_backend *hw,
                               int32_t *out_raw,
                               uint32_t count,
                               os_deadline deadline)
{
  stm32h7_adc_ch_hw *ch = OS_CONTAINER_OF(hw, stm32h7_adc_ch_hw, backend);
  stm32h7_adc_ctrl *ctrl = ch->ctrl;
  const struct stm32h7_adc_ch_driver_config *ch_cfg = ch->cfg;
  ADC_TypeDef *inst;
  bool is_diff;
  uint8_t res_bits;
  uint32_t i;
  os_result rc = OS_RESULT_OK;

  if (ctrl == NULL || ch_cfg == NULL || out_raw == NULL ||
      count != ch_cfg->channel_count)
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  inst = ctrl->cfg->instance;
  is_diff = ch_cfg->channels[0].differential;
  res_bits = ctrl->cfg->resolution_bits;

  if (adc_lock_mutex(&ctrl->bus_lock) < 0)
    {
      return ADC_RES(OS_CANCELLED);
    }
  if (!ch->is_open)
    {
      nxmutex_unlock(&ctrl->bus_lock);
      return ADC_RES(OS_INVALID_CONTEXT);
    }

  {
    irqstate_t flags = spin_lock_irqsave(&ctrl->isr_lock);
    bool aborted = ch->abort_requested;
    if (aborted)
      {
        ch->abort_requested = false;
      }
    spin_unlock_irqrestore(&ctrl->isr_lock, flags);
    if (aborted)
      {
        nxmutex_unlock(&ctrl->bus_lock);
        return ADC_RES(OS_CANCELLED);
      }
  }

  if (os_typed_deadline_expired(deadline))
    {
      nxmutex_unlock(&ctrl->bus_lock);
      return ADC_RES(OS_TIMEOUT);
    }

  /* Reconfigure regular sequencer if switching between logical channel nodes */
  if (ctrl->last_configured_ch != ch || !LL_ADC_IsEnabled(inst))
    {
      rc = stm32h7_adc_disable_hw(inst, deadline);
      if (rc.code != OS_OK)
        {
          nxmutex_unlock(&ctrl->bus_lock);
          return rc;
        }

      if (ctrl->configured_count != count)
        {
          rc = adc_ctrl_init_hal_locked(ctrl, count);
          if (rc.code != OS_OK)
            {
              nxmutex_unlock(&ctrl->bus_lock);
              return rc;
            }
        }

      rc = stm32h7_adc_config_channels_hw(&ctrl->hadc,
                                          ctrl->cfg->is_adc3_v90,
                                          ctrl->cfg->instance_number == 3u,
                                          ch_cfg->channels,
                                          count);
      if (rc.code != OS_OK)
        {
          nxmutex_unlock(&ctrl->bus_lock);
          return rc;
        }

      rc = stm32h7_adc_enable_hw(inst, deadline);
      if (rc.code != OS_OK)
        {
          nxmutex_unlock(&ctrl->bus_lock);
          return rc;
        }

      ctrl->last_configured_ch = ch;
    }

  if (ctrl->cfg->transport_mode == OS_TRANSPORT_POLL)
    {
      LL_ADC_ClearFlag_EOC(inst);
      LL_ADC_ClearFlag_EOS(inst);
      LL_ADC_ClearFlag_OVR(inst);
      LL_ADC_REG_StartConversion(inst);

      for (i = 0u; i < count; i++)
        {
          while (!LL_ADC_IsActiveFlag_EOC(inst))
            {
              irqstate_t flags = spin_lock_irqsave(&ctrl->isr_lock);
              bool aborted = ch->abort_requested;
              if (aborted)
                {
                  ch->abort_requested = false;
                }
              spin_unlock_irqrestore(&ctrl->isr_lock, flags);

              if (aborted)
                {
                  (void)stm32h7_adc_stop_conversion_hw(inst, OS_DEADLINE_MS(5));
                  nxmutex_unlock(&ctrl->bus_lock);
                  return ADC_RES(OS_CANCELLED);
                }

              if (os_typed_deadline_expired(deadline))
                {
                  (void)stm32h7_adc_stop_conversion_hw(inst, OS_DEADLINE_MS(5));
                  nxmutex_unlock(&ctrl->bus_lock);
                  return ADC_RES(OS_TIMEOUT);
                }
            }

          out_raw[i] = adc_convert_signed_raw(
              LL_ADC_REG_ReadConversionData32(inst), res_bits, is_diff);
        }

      LL_ADC_ClearFlag_EOS(inst);
      nxmutex_unlock(&ctrl->bus_lock);
      return OS_RESULT_OK;
    }
  else if (ctrl->cfg->transport_mode == OS_TRANSPORT_IRQ)
    {
      irqstate_t flags;
      bool aborted;
      bool done;
      bool err;

      os_typed_sem_drain(&ctrl->done_sem);

      /* Atomically publish active_ch and re-check abort_requested under
       * isr_lock so a concurrent adc_ch_abort() can never lose its wakeup.
       */
      flags = spin_lock_irqsave(&ctrl->isr_lock);
      if (ch->abort_requested)
        {
          ch->abort_requested = false;
          ctrl->active_ch = NULL;
          spin_unlock_irqrestore(&ctrl->isr_lock, flags);
          nxmutex_unlock(&ctrl->bus_lock);
          return ADC_RES(OS_CANCELLED);
        }
      ctrl->active_ch    = ch;
      ctrl->irq_rx_idx   = 0u;
      ctrl->irq_rx_count = count;
      ctrl->xfer_done    = false;
      ctrl->xfer_error   = false;
      LL_ADC_ClearFlag_EOC(inst);
      LL_ADC_ClearFlag_EOS(inst);
      LL_ADC_ClearFlag_OVR(inst);
      LL_ADC_EnableIT_EOC(inst);
      LL_ADC_EnableIT_OVR(inst);
      LL_ADC_REG_StartConversion(inst);
      spin_unlock_irqrestore(&ctrl->isr_lock, flags);

      rc = os_typed_sem_wait_deadline(&ctrl->done_sem, deadline, OS_DOMAIN_ADC);

      flags = spin_lock_irqsave(&ctrl->isr_lock);
      LL_ADC_DisableIT_EOC(inst);
      LL_ADC_DisableIT_OVR(inst);
      ctrl->active_ch = NULL;
      aborted = ch->abort_requested;
      if (aborted)
        {
          ch->abort_requested = false;
        }
      done = ctrl->xfer_done;
      err  = ctrl->xfer_error;
      spin_unlock_irqrestore(&ctrl->isr_lock, flags);

      if (aborted)
        {
          (void)stm32h7_adc_stop_conversion_hw(inst, OS_DEADLINE_MS(5));
          nxmutex_unlock(&ctrl->bus_lock);
          return ADC_RES(OS_CANCELLED);
        }

      if (rc.code != OS_OK || !done)
        {
          (void)stm32h7_adc_stop_conversion_hw(inst, OS_DEADLINE_MS(5));
          nxmutex_unlock(&ctrl->bus_lock);
          return rc.code != OS_OK ? rc : ADC_RES(OS_TIMEOUT);
        }

      if (err)
        {
          (void)stm32h7_adc_stop_conversion_hw(inst, OS_DEADLINE_MS(5));
          nxmutex_unlock(&ctrl->bus_lock);
          return ADC_RES(OS_IO_ERROR);
        }

      for (i = 0u; i < count; i++)
        {
          out_raw[i] = adc_convert_signed_raw(ctrl->irq_buf[i],
                                              res_bits,
                                              is_diff);
        }

      nxmutex_unlock(&ctrl->bus_lock);
      return OS_RESULT_OK;
    }
#ifdef CONFIG_OS_DMA
  else if (ctrl->cfg->transport_mode == OS_TRANSPORT_DMA && ctrl->dma_valid)
    {
      os_dma_mapping dma_map = OS_DMA_MAPPING_NONE;
      os_dma_mapping_info dma_info;
      uint32_t xfer_bytes = count * (uint32_t)sizeof(uint16_t);
      irqstate_t flags;
      bool aborted;
      bool done;
      bool err;
      uintptr_t dr_addr =
          LL_ADC_DMA_GetRegAddr(inst, LL_ADC_DMA_REG_REGULAR_DATA);

      os_typed_sem_drain(&ctrl->done_sem);

      /* Unified framework-managed DMA RX mapping:
       *  - ADC1/2 (DMA1/2): zero-copy or KRN_HEAP bounce + D-Cache invalidate
       *  - ADC3 (BDMA): automatically bounces via D3_SRAM4 independent heap
       */
      rc = os_dma_prepare_rx(ctrl->dma_master_id,
                             (uint8_t *)ctrl->dma_scratch,
                             xfer_bytes,
                             (uint16_t)sizeof(uint16_t),
                             true,
                             &dma_map);
      if (rc.code != OS_OK)
        {
          nxmutex_unlock(&ctrl->bus_lock);
          return rc;
        }

      rc = os_dma_mapping_get_info(&dma_map, &dma_info);
      if (rc.code != OS_OK)
        {
          (void)os_dma_mapping_release(&dma_map);
          nxmutex_unlock(&ctrl->bus_lock);
          return rc;
        }

      /* Atomically publish active_ch and check abort_requested before arming DMA */
      flags = spin_lock_irqsave(&ctrl->isr_lock);
      if (ch->abort_requested)
        {
          ch->abort_requested = false;
          ctrl->active_ch = NULL;
          spin_unlock_irqrestore(&ctrl->isr_lock, flags);
          (void)os_dma_mapping_release(&dma_map);
          nxmutex_unlock(&ctrl->bus_lock);
          return ADC_RES(OS_CANCELLED);
        }
      ctrl->active_ch  = ch;
      ctrl->xfer_done  = false;
      ctrl->xfer_error = false;
      spin_unlock_irqrestore(&ctrl->isr_lock, flags);

      rc = stm32h7_dma_start_oneshot_u16(&ctrl->dma_tok,
                                         false,
                                         true,
                                         dr_addr,
                                         dma_info.bus_addr,
                                         count,
                                         &ctrl->dma_listener);
      if (rc.code != OS_OK)
        {
          flags = spin_lock_irqsave(&ctrl->isr_lock);
          ctrl->active_ch = NULL;
          spin_unlock_irqrestore(&ctrl->isr_lock, flags);
          (void)os_dma_mapping_release(&dma_map);
          nxmutex_unlock(&ctrl->bus_lock);
          return rc;
        }

      stm32h7_adc_ip_v90_dma_arm(inst, ctrl->cfg->is_adc3_v90, false);
      LL_ADC_ClearFlag_EOC(inst);
      LL_ADC_ClearFlag_EOS(inst);
      LL_ADC_ClearFlag_OVR(inst);
      LL_ADC_REG_StartConversion(inst);

      rc = os_typed_sem_wait_deadline(&ctrl->done_sem, deadline, OS_DOMAIN_ADC);

      flags = spin_lock_irqsave(&ctrl->isr_lock);
      ctrl->active_ch = NULL;
      aborted = ch->abort_requested;
      if (aborted)
        {
          ch->abort_requested = false;
        }
      done = ctrl->xfer_done;
      err  = ctrl->xfer_error;
      spin_unlock_irqrestore(&ctrl->isr_lock, flags);

      if (!done || aborted || rc.code != OS_OK || err)
        {
          os_result fail_rc = aborted ? ADC_RES(OS_CANCELLED)
                                      : (err ? ADC_RES(OS_IO_ERROR)
                                             : (rc.code != OS_OK ? rc : ADC_RES(OS_TIMEOUT)));

          (void)stm32h7_adc_stop_conversion_hw(inst, OS_DEADLINE_MS(5));
          stm32h7_adc_ip_v90_dma_disarm(inst, ctrl->cfg->is_adc3_v90);
          (void)stm32h7_dma_stop_sync(&ctrl->dma_tok, count);
          (void)os_dma_mapping_complete(&dma_map, 0u, true);
          (void)os_dma_mapping_release(&dma_map);
          nxmutex_unlock(&ctrl->bus_lock);
          return fail_rc;
        }

      if (ctrl->cfg->is_adc3_v90)
        {
          (void)stm32h7_adc_stop_conversion_hw(inst, OS_DEADLINE_MS(2));
          stm32h7_adc_ip_v90_dma_disarm(inst, true);
        }

      /* P2-2: Verify ADC hardware did not suffer overrun during oneshot DMA */
      if (LL_ADC_IsActiveFlag_OVR(inst))
        {
          LL_ADC_ClearFlag_OVR(inst);
          (void)os_dma_mapping_complete(&dma_map, 0u, true);
          (void)os_dma_mapping_release(&dma_map);
          nxmutex_unlock(&ctrl->bus_lock);
          return ADC_RES(OS_IO_ERROR);
        }

      rc = os_dma_mapping_complete(&dma_map, xfer_bytes, true);
      (void)os_dma_mapping_release(&dma_map);
      if (rc.code != OS_OK)
        {
          nxmutex_unlock(&ctrl->bus_lock);
          return rc;
        }

      for (i = 0u; i < count; i++)
        {
          out_raw[i] = adc_convert_signed_raw(ctrl->dma_scratch[i],
                                              res_bits,
                                              is_diff);
        }

      nxmutex_unlock(&ctrl->bus_lock);
      return OS_RESULT_OK;
    }
#endif

  nxmutex_unlock(&ctrl->bus_lock);
  return ADC_RES(OS_UNSUPPORTED);
}

static os_result adc_ch_abort(os_adc_backend *hw)
{
  stm32h7_adc_ch_hw *ch = OS_CONTAINER_OF(hw, stm32h7_adc_ch_hw, backend);
  stm32h7_adc_ctrl *ctrl = ch->ctrl;
  irqstate_t flags;
  bool wake = false;

  if (ctrl == NULL)
    {
      return OS_RESULT_OK;
    }

  flags = spin_lock_irqsave(&ctrl->isr_lock);
  ch->abort_requested = true;
  if (ctrl->active_ch == ch)
    {
      wake = true;
    }
  spin_unlock_irqrestore(&ctrl->isr_lock, flags);

  if (wake)
    {
      nxsem_post(&ctrl->done_sem);
    }

  return OS_RESULT_OK;
}

/* Factory calibration words (VREFINT_CAL, TS_CAL1, TS_CAL2) scale according to
 * stm32h7_adc_ip_cal_bits(): 12-bit on V90 ADC3, 16-bit on V5 ADC3.
 */
static uint32_t adc_scale_to_cal_bits(const stm32h7_adc_ch_hw *ch,
                                      uint32_t raw_code)
{
  bool is_v90 = (ch->ctrl != NULL && ch->ctrl->cfg != NULL &&
                 ch->ctrl->cfg->is_adc3_v90);
  uint8_t cal_bits = stm32h7_adc_ip_cal_bits(is_v90);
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
  uint32_t cal_val;
  uint32_t raw_scaled;
  uint64_t num;

  if (ch->fam_cfg == NULL || out_vref_uv == NULL ||
      ch->fam_cfg->internal_kind != OS_ADC_INTERNAL_VREFINT ||
      ch->fam_cfg->resolution_bits > 16u)
    {
      return ADC_RES(OS_UNSUPPORTED);
    }

  if (raw_code <= 0)
    {
      return ADC_RES(OS_IO_ERROR);
    }

  cal_val = (uint32_t)(*VREFINT_CAL_ADDR);
  if (cal_val == 0u || cal_val == 0xFFFFu)
    {
      return ADC_RES(OS_IO_ERROR);
    }

  raw_scaled = adc_scale_to_cal_bits(ch, (uint32_t)raw_code);
  if (raw_scaled == 0u)
    {
      return ADC_RES(OS_IO_ERROR);
    }

  /* VREFINT_CAL_VREF is in mV (3300); multiply by 1000 for uV in uint64_t */
  num = (uint64_t)cal_val * (uint64_t)VREFINT_CAL_VREF * UINT64_C(1000);
  *out_vref_uv = (uint32_t)((num + ((uint64_t)raw_scaled / 2u)) /
                            (uint64_t)raw_scaled);
  return OS_RESULT_OK;
}

static os_result adc_ch_calc_temp_mc(os_adc_backend *hw,
                                     int32_t raw_code,
                                     uint32_t vref_uv,
                                     int32_t *out_mc)
{
  stm32h7_adc_ch_hw *ch = OS_CONTAINER_OF(hw, stm32h7_adc_ch_hw, backend);
  int64_t cal1;
  int64_t cal2;
  int64_t cal_vref_uv;
  int64_t raw_scaled;
  int64_t num;
  int64_t den;
  int64_t delta_mc;

  if (ch->fam_cfg == NULL || out_mc == NULL ||
      ch->fam_cfg->internal_kind != OS_ADC_INTERNAL_TEMP_SENSOR ||
      ch->fam_cfg->resolution_bits > 16u)
    {
      return ADC_RES(OS_UNSUPPORTED);
    }

  if (raw_code <= 0 || vref_uv == 0u)
    {
      return ADC_RES(OS_INVALID_ARGUMENT);
    }

  cal1 = (int64_t)(*TEMPSENSOR_CAL1_ADDR);
  cal2 = (int64_t)(*TEMPSENSOR_CAL2_ADDR);
  if (cal2 <= cal1)
    {
      return ADC_RES(OS_IO_ERROR);
    }

  /* Factory TS_CAL1 (30 C) & TS_CAL2 (130 C) match cal_bits at 3300 mV.
   * Keep cal_vref_uv in denominator to retain full sub-LSB precision down to 1 mC.
   */
  cal_vref_uv = (int64_t)TEMPSENSOR_CAL_VREFANALOG * INT64_C(1000);
  raw_scaled = (int64_t)adc_scale_to_cal_bits(ch, (uint32_t)raw_code);

  num = (raw_scaled * (int64_t)vref_uv - cal1 * cal_vref_uv) *
        (int64_t)(TEMPSENSOR_CAL2_TEMP - TEMPSENSOR_CAL1_TEMP) * INT64_C(1000);
  den = (cal2 - cal1) * cal_vref_uv;

  delta_mc = (num >= 0) ? ((num + (den / 2)) / den)
                        : ((num - (den / 2)) / den);
  *out_mc = (int32_t)(delta_mc + (int64_t)TEMPSENSOR_CAL1_TEMP * INT64_C(1000));
  return OS_RESULT_OK;
}

static os_result adc_ch_calibrate(os_adc_backend *hw, os_deadline deadline)
{
  stm32h7_adc_ch_hw *ch = OS_CONTAINER_OF(hw, stm32h7_adc_ch_hw, backend);
  stm32h7_adc_ctrl *ctrl = ch->ctrl;
  os_result rc;

  if (ctrl == NULL)
    {
      return ADC_RES(OS_INVALID_CONTEXT);
    }

  if (adc_lock_mutex(&ctrl->bus_lock) < 0)
    {
      return ADC_RES(OS_CANCELLED);
    }
  if (!ch->is_open)
    {
      nxmutex_unlock(&ctrl->bus_lock);
      return ADC_RES(OS_INVALID_CONTEXT);
    }

  rc = adc_ctrl_calibrate_locked(ctrl, deadline);
  nxmutex_unlock(&ctrl->bus_lock);
  return rc;
}

static os_result adc_ch_get_calibrated(os_adc_backend *hw, bool *out_calibrated)
{
  stm32h7_adc_ch_hw *ch = OS_CONTAINER_OF(hw, stm32h7_adc_ch_hw, backend);

  if (ch->ctrl == NULL || out_calibrated == NULL)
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
  .abort          = adc_ch_abort,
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
  os_adc_dev *fdev;

  if (dev == NULL || cfg == NULL || cfg->parent_adc == NULL)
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

  if (fam_cfg->resolution_bits != ctrl->cfg->resolution_bits ||
      fam_cfg->group_channel_count != cfg->channel_count)
    {
      return ADC_RES(OS_CONFIG_CONFLICT);
    }

  slot = (stm32h7_adc_ch_hw *)dev->drv_priv;
  memset(slot, 0, sizeof(*slot));
  slot->in_use      = true;
  slot->backend.ops = &g_stm32h7_adc_ch_ops;
  slot->dev         = dev;
  slot->cfg         = cfg;
  slot->fam_cfg     = fam_cfg;
  slot->ctrl        = ctrl;

  fdev = os_adc_backend_register(dev, &slot->backend);
  if (fdev == NULL)
    {
      slot->in_use = false;
      return ADC_RES(OS_CONFIG_CONFLICT);
    }

  slot->family_dev = fdev;
  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_adc_ch_driver,
                    struct stm32h7_adc_ch_driver_config,
                    stm32h7_adc_ch_priv_storage,
                    stm32h7_adc_ch_driver_probe);

#endif /* CONFIG_STM32H7_ADC_CH */
#endif /* CONFIG_STM32H7_ADC || CONFIG_STM32H7_ADC_CH */

#endif /* CONFIG_STM32H7_ADC || CONFIG_STM32H7_ADC_CH || CONFIG_STM32H7_ADC_STREAM */
