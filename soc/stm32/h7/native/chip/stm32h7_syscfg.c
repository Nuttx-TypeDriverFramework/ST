/* STM32H7 SYSCFG I/O compensation cell & serialized PMCR control */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <arch/chip/stm32h7_syscfg.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_bus.h>
#include <stm32h7xx_ll_system.h>

#include "stm32h7_boot_internal.h"

#define SYSCFG_RES(c)               ((os_result){ (c), OS_DOMAIN_PLATFORM, 0u, 0u })
#define SYSCFG_IOCOMP_TIMEOUT_MS    20u
#define SYSCFG_IOCOMP_SLEEP_US      200u

static spinlock_t g_syscfg_lock = SP_UNLOCKED;

static irqstate_t syscfg_pmcr_lock(void)
{
  (void)stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_APB4_GRP1,
                                     LL_APB4_GRP1_PERIPH_SYSCFG,
                                     true, false);
  return spin_lock_irqsave(&g_syscfg_lock);
}

static void syscfg_pmcr_unlock(irqstate_t flags)
{
  /* Read back APB4 posted write before releasing lock */
  (void)READ_REG(SYSCFG->PMCR);
  spin_unlock_irqrestore(&g_syscfg_lock, flags);
}

void stm32h7_syscfg_config_analog_switch(uint32_t switch_id, uint32_t state)
{
  irqstate_t flags = syscfg_pmcr_lock();

  HAL_SYSCFG_AnalogSwitchConfig(switch_id, state);
  syscfg_pmcr_unlock(flags);
}

void stm32h7_syscfg_eth_interface_select(uint32_t eth_interface)
{
#if defined(SYSCFG_PMCR_EPIS_SEL)
  irqstate_t flags = syscfg_pmcr_lock();

  HAL_SYSCFG_ETHInterfaceSelect(eth_interface);
  syscfg_pmcr_unlock(flags);
#else
  (void)eth_interface;
#endif
}

void stm32h7_syscfg_i2c_fast_mode_plus(uint32_t fmp_mask, bool enable)
{
  irqstate_t flags;

  if (fmp_mask == 0u)
    {
      return;
    }

  flags = syscfg_pmcr_lock();
  if (enable)
    {
      LL_SYSCFG_EnableFastModePlus(fmp_mask);
    }
  else
    {
      LL_SYSCFG_DisableFastModePlus(fmp_mask);
    }

  syscfg_pmcr_unlock(flags);
}

os_result stm32h7_enable_io_compensation(void)
{
  os_result res;
  irqstate_t flags;
  os_deadline deadline;

  /* RM0468 §12.3.7: enable SYSCFG clock first via synchronized APB4 helper */
  if (!stm32h7_ll_bus_clock_control(STM32H7_LL_BUS_APB4_GRP1,
                                    LL_APB4_GRP1_PERIPH_SYSCFG,
                                    true, false))
    {
      return SYSCFG_RES(OS_UNAVAILABLE);
    }

  __DSB();
  if (LL_SYSCFG_IsActiveFlag_CMPCR() != 0u)
    {
      return OS_RESULT_OK;
    }

  /* CSI clock is required by the STM32H7 I/O compensation cell */
  res = stm32h7_rcc_enable_csi(SYSCFG_IOCOMP_TIMEOUT_MS);
  if (res.code != OS_OK)
    {
      return res;
    }

  /* Enable standard I/O compensation cell only (NEVER set HSLV at 3.3V) */
  flags = spin_lock_irqsave(&g_syscfg_lock);
  HAL_EnableCompensationCell();
  spin_unlock_irqrestore(&g_syscfg_lock, flags);

  deadline = OS_DEADLINE_MS(SYSCFG_IOCOMP_TIMEOUT_MS);
  for (;;)
    {
      if (LL_SYSCFG_IsActiveFlag_CMPCR() != 0u)
        {
          return OS_RESULT_OK;
        }

      if (os_typed_deadline_expired(deadline))
        {
          break;
        }

      os_typed_sleep_us(SYSCFG_IOCOMP_SLEEP_US);
    }

  return LL_SYSCFG_IsActiveFlag_CMPCR() != 0u ?
         OS_RESULT_OK : SYSCFG_RES(OS_TIMEOUT);
}
