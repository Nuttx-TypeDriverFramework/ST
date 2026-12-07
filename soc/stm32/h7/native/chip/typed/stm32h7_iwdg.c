/* STM32H7 Typed Independent Watchdog (IWDG1) Driver
 * (OS_FAMILY_WDT = 22u, OS_DOMAIN_WDT = 15u)
 *
 * Silicon & Architecture Contract (designs/wdt.md §4):
 *  - Shared identically by STM32H743 (RM0433) and STM32H723 (RM0468) with
 *    zero sub-series #ifdefs.
 *  - 100% ST official HAL_IWDG_Init(), HAL_IWDG_Refresh(), and
 *    __HAL_DBGMCU_FREEZE_IWDG1() / __HAL_DBGMCU_UnFreeze_IWDG1() (zero raw
 *    register writes).
 *  - probe() NEVER arms the hardware watchdog; arming happens strictly in
 *    os_wdt_start().
 *  - Reset-cause attribution reads Stage-0 latched stm32h7_boot_reset_flags()
 *    so IWDG1 and WWDG1 never clobber each other's RCC->RSR flags.
 *  - Zero static g_*[MAX_N] pools (OS_DRIVER_WITH_PRIV); zero large stack
 *    temporaries.
 */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/typed/backend/wdt.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <nuttx/typed/wdt.h>
#include <arch/chip/stm32h7_iwdg.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define STM32H7_IWDG_CAPS \
  (OS_WDT_CAP_WINDOW | OS_WDT_CAP_DEBUG_FREEZE | OS_WDT_CAP_RESET_CAUSE)

typedef struct stm32h7_iwdg_state
{
  os_wdt_backend                           backend;
  const os_device_desc                    *dev;
  const struct stm32h7_iwdg_driver_config *cfg;
  IWDG_HandleTypeDef                       hiwdg;
  bool                                     running;
} stm32h7_iwdg_state;

_Static_assert(sizeof(stm32h7_iwdg_state) <= sizeof(stm32h7_iwdg_priv_storage),
               "stm32h7_iwdg_priv_storage too small for stm32h7_iwdg_state");
_Static_assert(_Alignof(stm32h7_iwdg_state) <=
               _Alignof(stm32h7_iwdg_priv_storage),
               "stm32h7_iwdg_priv_storage alignment insufficient");

static const uint32_t g_iwdg_prescaler_hal[STM32H7_IWDG_PRESCALER_COUNT] =
{
  IWDG_PRESCALER_4,
  IWDG_PRESCALER_8,
  IWDG_PRESCALER_16,
  IWDG_PRESCALER_32,
  IWDG_PRESCALER_64,
  IWDG_PRESCALER_128,
  IWDG_PRESCALER_256
};

static inline os_result iwdg_res(uint16_t code)
{
  return (os_result){ code, OS_DOMAIN_WDT, 0u, 0u };
}

static inline os_result iwdg_err(uint16_t code, os_wdt_error_detail detail)
{
  return (os_result){ code, OS_DOMAIN_WDT, 0u, (uint32_t)detail };
}

static os_result stm32h7_iwdg_start(os_wdt_backend *backend,
                                    const os_wdt_config *cfg,
                                    os_wdt_hw_timing *out_timing)
{
  stm32h7_iwdg_state *st = OS_CONTAINER_OF(backend, stm32h7_iwdg_state, backend);
  stm32h7_iwdg_reg_plan plan;
  HAL_StatusTypeDef hal_rc;

  OS_TRY(stm32h7_iwdg_solve_timing((uint32_t)LSI_VALUE, cfg, &plan, out_timing));

  /* HAL_IWDG_Init() starts LSI immediately via __HAL_IWDG_START() and polls
   * IWDG_SR using HAL_GetTick() (typical sync <= 40 ms; HAL_IWDG_DEFAULT_TIMEOUT
   * ~6145 ms is an exception backstop mapped to OS_WDT_ERR_HW_SYNC_TIMEOUT).
   */

  st->hiwdg.Init.Prescaler = g_iwdg_prescaler_hal[plan.prescaler_idx];
  st->hiwdg.Init.Reload = plan.reload;
  st->hiwdg.Init.Window =
    (cfg->window_min_us > 0u) ? plan.window : IWDG_WINDOW_DISABLE;

  hal_rc = HAL_IWDG_Init(&st->hiwdg);
  if (hal_rc == HAL_TIMEOUT)
    {
      return iwdg_err(OS_TIMEOUT, OS_WDT_ERR_HW_SYNC_TIMEOUT);
    }

  if (hal_rc != HAL_OK)
    {
      return iwdg_res(OS_IO_ERROR);
    }

  st->running = true;
  return OS_RESULT_OK;
}

static os_result stm32h7_iwdg_feed(os_wdt_backend *backend)
{
  stm32h7_iwdg_state *st = OS_CONTAINER_OF(backend, stm32h7_iwdg_state, backend);

  if (HAL_IWDG_Refresh(&st->hiwdg) != HAL_OK)
    {
      return iwdg_res(OS_IO_ERROR);
    }

  return OS_RESULT_OK;
}

static const os_wdt_backend_ops g_stm32h7_iwdg_ops =
{
  .session_open  = NULL,
  .session_close = NULL,
  .start         = stm32h7_iwdg_start,
  .feed          = stm32h7_iwdg_feed,
  .stop          = NULL
};

static os_result stm32h7_iwdg_probe(const os_device_desc *dev,
                                    const struct stm32h7_iwdg_driver_config *cfg)
{
  stm32h7_iwdg_state *st;
  uint32_t min_us = 0u;
  uint32_t max_us = 0u;
  uint32_t reset_flags;
  irqstate_t flags;

  if (dev == NULL || cfg == NULL || dev->drv_priv == 0u ||
      cfg->instance != IWDG1)
    {
      return iwdg_res(OS_INVALID_ARGUMENT);
    }

  if (!stm32h7_iwdg_calc_bounds((uint32_t)LSI_VALUE, &min_us, &max_us))
    {
      return iwdg_res(OS_UNAVAILABLE);
    }

  st = (stm32h7_iwdg_state *)(uintptr_t)dev->drv_priv;
  memset(st, 0, sizeof(*st));
  st->dev = dev;
  st->cfg = cfg;
  st->hiwdg.Instance = cfg->instance;
  st->running = false;

  /* Symmetrically configure debug-halt freeze so warm resets never retain a
   * stale DBGMCU freeze bit when FreezeOnDebug == false.
   */

  flags = up_irq_save();
  if (cfg->freeze_on_debug)
    {
      __HAL_DBGMCU_FREEZE_IWDG1();
    }
  else
    {
      __HAL_DBGMCU_UnFreeze_IWDG1();
    }
  up_irq_restore(flags);

  reset_flags = stm32h7_boot_reset_flags();

  st->backend.ops = &g_stm32h7_iwdg_ops;
  st->backend.info.min_timeout_us = min_us;
  st->backend.info.max_timeout_us = max_us;
  st->backend.info.clock_hz = (uint32_t)LSI_VALUE;
  st->backend.info.caps = STM32H7_IWDG_CAPS;
  st->backend.info.clock_tolerance_ppm = STM32H7_IWDG_LSI_TOLERANCE_PPM;
  st->backend.info.caused_last_reset =
    (reset_flags & STM32H7_RESET_FLAG_IWDG1) != 0u;
  st->backend.info.debug_freeze_enabled = cfg->freeze_on_debug;
  st->backend.info.reserved[0] = 0u;
  st->backend.info.reserved[1] = 0u;

  return os_wdt_register_device(dev, &st->backend);
}

OS_DRIVER_WITH_PRIV(stm32h7_iwdg_driver,
                    struct stm32h7_iwdg_driver_config,
                    stm32h7_iwdg_priv_storage,
                    stm32h7_iwdg_probe);
