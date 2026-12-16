/* STM32H7 Typed Window Watchdog (WWDG1) Driver
 * (OS_FAMILY_WDT = 22u, OS_DOMAIN_WDT = 15u)
 *
 * Silicon & Architecture Contract (designs/wdt.md §4):
 *  - Shared identically by STM32H743 (RM0433) and STM32H723 (RM0468) with
 *    zero sub-series #ifdefs.
 *  - 100% ST official HAL_WWDG_* APIs, __HAL_WWDG_* / __HAL_DBGMCU_* macros,
 *    and inline LL_WWDG_IsActiveFlag_EWKUP() APB3 posted-write read-back.
 *  - Queries PCLK3 rate through os_device_clock_rate_hz(dev, 0u, &hz)
 *    (RCC provider APB3_GRP1 -> stm32h7_pclk3_hz()).
 *  - Gate 6: validates dev->family, dev->family_config, instance == WWDG1,
 *    and WWDG_IRQn BEFORE touching DBGMCU freeze bit or attaching IRQ.
 *  - Power/running lifecycle owned by certified core wdt.c (zero shadow flags;
 *    driver tracks only irq_enabled).
 *  - ISR retains APB3 read-back LL_WWDG_IsActiveFlag_EWKUP(); trailing AN321
 *    __DSB() is centralized in stm32h7_irq_trampoline().
 */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/typed/backend/wdt.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <nuttx/typed/types.h>
#include <nuttx/typed/wdt.h>
#include <arch/chip/stm32h7_variant.h>
#include <arch/chip/stm32h7_wwdg.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "stm32h7_res_helpers.h"
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_rcc.h>
#include <stm32h7xx_ll_wwdg.h>

#if defined(USE_HAL_WWDG_REGISTER_CALLBACKS) && \
    (USE_HAL_WWDG_REGISTER_CALLBACKS != 0U)
#  error "stm32h7_wwdg.c requires USE_HAL_WWDG_REGISTER_CALLBACKS == 0U"
#endif

#define STM32H7_WWDG_CAPS \
  (OS_WDT_CAP_WINDOW | OS_WDT_CAP_PRETIMEOUT_IRQ | \
   OS_WDT_CAP_DEBUG_FREEZE | OS_WDT_CAP_RESET_CAUSE)

typedef struct stm32h7_wwdg_state
{
  os_wdt_backend        backend;
  os_irq_listener       irq_listener;
  const os_device_desc *dev;
  WWDG_HandleTypeDef    hwwdg;
  uint32_t              pclk3_hz;
  bool                  irq_enabled;
} stm32h7_wwdg_state;

_Static_assert(sizeof(stm32h7_wwdg_state) <= sizeof(stm32h7_wwdg_priv_storage),
               "stm32h7_wwdg_priv_storage too small for stm32h7_wwdg_state");
_Static_assert(_Alignof(stm32h7_wwdg_state) <=
               _Alignof(stm32h7_wwdg_priv_storage),
               "stm32h7_wwdg_priv_storage alignment insufficient");

static const uint32_t g_wwdg_prescaler_hal[STM32H7_WWDG_PRESCALER_COUNT] =
{
  WWDG_PRESCALER_1,
  WWDG_PRESCALER_2,
  WWDG_PRESCALER_4,
  WWDG_PRESCALER_8,
  WWDG_PRESCALER_16,
  WWDG_PRESCALER_32,
  WWDG_PRESCALER_64,
  WWDG_PRESCALER_128
};

static inline os_result wwdg_res(uint16_t code)
{
  return (os_result){ code, OS_DOMAIN_WDT, 0u, 0u };
}

void HAL_WWDG_EarlyWakeupCallback(WWDG_HandleTypeDef *hwwdg)
{
  stm32h7_wwdg_state *st;

  if (hwwdg == NULL)
    {
      return;
    }

  st = OS_CONTAINER_OF(hwwdg, stm32h7_wwdg_state, hwwdg);
  os_wdt_backend_on_pretimeout(&st->backend);
}

static void stm32h7_wwdg_isr(os_irq_listener *self)
{
  stm32h7_wwdg_state *st =
      OS_CONTAINER_OF(self, stm32h7_wwdg_state, irq_listener);

  HAL_WWDG_IRQHandler(&st->hwwdg);
  /* Mandatory APB3 posted-write read-back before exiting ISR; trailing AN321
   * __DSB() is centralized in stm32h7_irq_trampoline().
   */
  (void)LL_WWDG_IsActiveFlag_EWKUP(st->hwwdg.Instance);
}

/* Certified wdt.c invokes session_open() only on !hw_powered transitions and
 * session_close() only when !running && hw_powered.
 */
static os_result stm32h7_wwdg_session_open(os_wdt_backend *backend)
{
  stm32h7_wwdg_state *st = OS_CONTAINER_OF(backend, stm32h7_wwdg_state, backend);

  return os_device_clock_enable(st->dev);
}

static void stm32h7_wwdg_session_close(os_wdt_backend *backend)
{
  stm32h7_wwdg_state *st = OS_CONTAINER_OF(backend, stm32h7_wwdg_state, backend);

  if (st->irq_enabled)
    {
      os_device_irq_disable(st->dev);
      st->irq_enabled = false;
    }

  os_device_clock_disable(st->dev);
}

static os_result stm32h7_wwdg_start(os_wdt_backend *backend,
                                    const os_wdt_config *cfg,
                                    os_wdt_hw_timing *out_timing)
{
  stm32h7_wwdg_state *st = OS_CONTAINER_OF(backend, stm32h7_wwdg_state, backend);
  stm32h7_wwdg_reg_plan plan;
  bool enabled_irq = false;

  /* Step 1: Pure integer solve before touching hardware */
  OS_TRY(stm32h7_wwdg_solve_timing(st->pclk3_hz, cfg, &plan, out_timing));

  /* Step 2: Populate HAL init fields in-place */
  st->hwwdg.Init.Prescaler = g_wwdg_prescaler_hal[plan.prescaler_idx];
  st->hwwdg.Init.Window    = plan.window;
  st->hwwdg.Init.Counter   = plan.counter;
  st->hwwdg.Init.EWIMode   = plan.ewi_enable ? WWDG_EWI_ENABLE : WWDG_EWI_DISABLE;

  /* Step 3: Clear stale early wakeup flag before enabling NVIC */
  __HAL_WWDG_CLEAR_FLAG(&st->hwwdg, WWDG_FLAG_EWIF);

  /* Step 4: Enable NVIC vector before arming hardware if EWI requested */
  if (plan.ewi_enable)
    {
      os_result ires = os_device_irq_enable(st->dev);
      if (ires.code != OS_OK)
        {
          return ires;
        }
      st->irq_enabled = true;
      enabled_irq     = true;
    }

  /* Step 4.5: RM0433 §8.7.36 / RM0468 §8.7.36: promote WWDG1 expiry from
   * D1-only reset to full system reset (D1+D2+D3, VBAT/RTC preserved).
   */
#if defined(RCC_GCR_WW1RSC)
  {
    irqstate_t rcc_flags = up_irq_save();
    LL_RCC_WWDG1_EnableSystemReset();
    up_irq_restore(rcc_flags);
  }
#endif

  /* Step 5: Arm hardware via HAL_WWDG_Init(); roll back IRQ on failure */
  if (HAL_WWDG_Init(&st->hwwdg) != HAL_OK)
    {
      if (enabled_irq)
        {
          os_device_irq_disable(st->dev);
          st->irq_enabled = false;
        }
      return wwdg_res(OS_IO_ERROR);
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_wwdg_feed(os_wdt_backend *backend)
{
  stm32h7_wwdg_state *st = OS_CONTAINER_OF(backend, stm32h7_wwdg_state, backend);

  return (HAL_WWDG_Refresh(&st->hwwdg) == HAL_OK)
           ? OS_RESULT_OK
           : wwdg_res(OS_IO_ERROR);
}

static const os_wdt_backend_ops g_stm32h7_wwdg_ops =
{
  .session_open  = stm32h7_wwdg_session_open,
  .session_close = stm32h7_wwdg_session_close,
  .start         = stm32h7_wwdg_start,
  .feed          = stm32h7_wwdg_feed,
  .stop          = NULL
};

static os_result stm32h7_wwdg_probe(const os_device_desc *dev,
                                    const struct stm32h7_wwdg_driver_config *cfg)
{
  stm32h7_wwdg_state *st;
  uint64_t hz = 0u;
  uint32_t pclk3_hz;
  uint32_t min_us = 0u;
  uint32_t max_us = 0u;
  uint32_t reset_flags;
  irqstate_t flags;
  os_result res;

  /* Gate 6: validate ALL DTB inputs & IRQ BEFORE DBGMCU or irq_attach */
  if (dev == NULL || cfg == NULL || dev->family != OS_FAMILY_WDT ||
      dev->family_config == NULL)
    {
      return wwdg_res(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return wwdg_res(OS_UNAVAILABLE);
    }

  if (cfg->instance != WWDG1 ||
      stm32h7_count_resources(dev, OS_RESOURCE_IRQ) != 1u ||
      !stm32h7_probe_check_irq(dev, 0u, WWDG_IRQn))
    {
      return wwdg_res(OS_CONFIG_CONFLICT);
    }

  if (os_device_clock_rate_hz(dev, 0u, &hz).code != OS_OK ||
      hz == 0u || hz > (uint64_t)UINT32_MAX)
    {
      return wwdg_res(OS_UNAVAILABLE);
    }
  pclk3_hz = (uint32_t)hz;

  if (!stm32h7_wwdg_calc_bounds(pclk3_hz, &min_us, &max_us))
    {
      return wwdg_res(OS_UNAVAILABLE);
    }

  st = (stm32h7_wwdg_state *)(uintptr_t)dev->drv_priv;
  memset(st, 0, sizeof(*st));
  st->dev                 = dev;
  st->hwwdg.Instance      = cfg->instance;
  st->pclk3_hz            = pclk3_hz;
  st->irq_listener.on_irq = stm32h7_wwdg_isr;

  /* Symmetrically configure debug-halt freeze */
  flags = up_irq_save();
  if (cfg->freeze_on_debug)
    {
      __HAL_DBGMCU_FREEZE_WWDG1();
    }
  else
    {
      __HAL_DBGMCU_UnFreeze_WWDG1();
    }
  up_irq_restore(flags);

  /* Attach WWDG_IRQn once in probe() while keeping NVIC masked */
  res = os_device_irq_attach(dev, 0u, &st->irq_listener);
  if (res.code != OS_OK)
    {
      memset(st, 0, sizeof(*st));
      return res;
    }

  reset_flags = stm32h7_boot_reset_flags();

  st->backend.ops                       = &g_stm32h7_wwdg_ops;
  st->backend.info.min_timeout_us       = min_us;
  st->backend.info.max_timeout_us       = max_us;
  st->backend.info.clock_hz             = pclk3_hz;
  st->backend.info.caps                 = STM32H7_WWDG_CAPS;
  st->backend.info.clock_tolerance_ppm  = 0u;
  st->backend.info.caused_last_reset    =
      (reset_flags & STM32H7_RESET_FLAG_WWDG1) != 0u;
  st->backend.info.debug_freeze_enabled = cfg->freeze_on_debug;

  res = os_wdt_register_device(dev, &st->backend);
  if (res.code != OS_OK)
    {
      (void)os_device_irq_detach(dev, 0u);
      memset(st, 0, sizeof(*st));
      return res;
    }

  return OS_RESULT_OK;
}

static uintptr_t stm32h7_wwdg_exclusive_mmio(
    const struct stm32h7_wwdg_driver_config *cfg)
{
  return (uintptr_t)cfg->instance;
}

OS_DRIVER_WITH_PRIV_EX(stm32h7_wwdg_driver,
                       struct stm32h7_wwdg_driver_config,
                       stm32h7_wwdg_priv_storage,
                       stm32h7_wwdg_probe,
                       0u,
                       1u,
                       stm32h7_wwdg_exclusive_mmio);
