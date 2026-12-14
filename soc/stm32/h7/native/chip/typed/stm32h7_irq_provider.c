/* Chip-wide shared STM32H7 HAL-First Cortex-M7 NVIC interrupt provider */
#include <nuttx/config.h>
#include <nuttx/arch.h>
#include <nuttx/irq.h>
#include <nuttx/typed/provider.h>
#include <arch/chip/irq.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>

#define IRQ_RESULT(c) ((os_result){ (c), OS_DOMAIN_PLATFORM, 0u, 0u })

_Static_assert(STM32H7_IRQ_MAX_PRIORITY < (1u << __NVIC_PRIO_BITS),
               "STM32H7_IRQ_MAX_PRIORITY exceeds __NVIC_PRIO_BITS");

static bool irq_number_valid(IRQn_Type irqn)
{
  return (int32_t)irqn >= 0 &&
         (uint32_t)irqn < (uint32_t)STM32H7_EXT_IRQ_COUNT;
}

static bool irq_cfg_valid(const struct stm32h7_irq_config *hw)
{
  return hw != NULL &&
         irq_number_valid(hw->irqn) &&
         hw->priority >= STM32H7_IRQ_MIN_PRIORITY &&
         hw->priority <= STM32H7_IRQ_MAX_PRIORITY;
}

static int stm32h7_irq_trampoline(int nuttx_irq, void *context, void *arg)
{
  os_irq_listener *listener = (os_irq_listener *)arg;

  (void)nuttx_irq;
  (void)context;
  if (listener != NULL && listener->on_irq != NULL)
    {
      listener->on_irq(listener);
      /* ARM AN321 §4.2: drain posted peripheral IRQ clears before exception return. */
      __DSB();
    }

  return 0;
}

void stm32h7_irq_detach(IRQn_Type irqn)
{
  if (!irq_number_valid(irqn))
    {
      return;
    }

  HAL_NVIC_DisableIRQ(irqn);
  /* ARM AN321 §4.6: ensure NVIC ICER write completes before ClearPending / detach. */
  __DSB();
  __ISB();
  HAL_NVIC_ClearPendingIRQ(irqn);
  (void)irq_detach(ARMV7M_IRQ_NUMBER((uint32_t)irqn));
}

static void nvic_set_priority_locked(IRQn_Type irqn, uint32_t priority)
{
  const bool was_enabled = (NVIC_GetEnableIRQ(irqn) != 0u);

  /* ARMv7-M §B3.4.9: disable enabled IRQ with barriers before altering IPR. */
  if (was_enabled)
    {
      HAL_NVIC_DisableIRQ(irqn);
      __DSB();
      __ISB();
    }

  HAL_NVIC_SetPriority(irqn, priority, 0u);
  if (was_enabled)
    {
      HAL_NVIC_EnableIRQ(irqn);
    }
}

static os_result nvic_attach(const struct stm32h7_irq_config *hw,
                             os_irq_listener *listener)
{
  irqstate_t flags;
  bool was_enabled;
  int ret;

  if (!irq_cfg_valid(hw))
    {
      return IRQ_RESULT(OS_INVALID_ARGUMENT);
    }

  if (listener == NULL)
    {
      stm32h7_irq_detach(hw->irqn);
      return OS_RESULT_OK;
    }

  if (listener->on_irq == NULL)
    {
      return IRQ_RESULT(OS_INVALID_ARGUMENT);
    }

  /* Keep IRQ disabled across irq_attach() + handler publish; set priority and
   * re-enable only after the new handler is installed (ARMv7-M §B3.4.9).
   */
  flags = up_irq_save();
  was_enabled = (NVIC_GetEnableIRQ(hw->irqn) != 0u);
  if (was_enabled)
    {
      HAL_NVIC_DisableIRQ(hw->irqn);
      __DSB();
      __ISB();
    }

  ret = irq_attach(ARMV7M_IRQ_NUMBER((uint32_t)hw->irqn),
                   stm32h7_irq_trampoline, listener);
  if (ret >= 0)
    {
      HAL_NVIC_SetPriority(hw->irqn, hw->priority, 0u);
    }

  if (was_enabled)
    {
      HAL_NVIC_EnableIRQ(hw->irqn);
    }

  up_irq_restore(flags);
  return (ret < 0) ? IRQ_RESULT(OS_IO_ERROR) : OS_RESULT_OK;
}

static os_result nvic_enable(const struct stm32h7_irq_config *hw)
{
  irqstate_t flags;

  if (!irq_cfg_valid(hw))
    {
      return IRQ_RESULT(OS_INVALID_ARGUMENT);
    }

  flags = up_irq_save();
  nvic_set_priority_locked(hw->irqn, hw->priority);
  HAL_NVIC_EnableIRQ(hw->irqn);
  up_irq_restore(flags);
  return OS_RESULT_OK;
}

static os_result nvic_disable(const struct stm32h7_irq_config *hw)
{
  if (!irq_cfg_valid(hw))
    {
      return IRQ_RESULT(OS_INVALID_ARGUMENT);
    }

  HAL_NVIC_DisableIRQ(hw->irqn);
  /* ARM AN321 §4.6: synchronize NVIC disable before returning to caller. */
  __DSB();
  __ISB();
  return OS_RESULT_OK;
}

OS_IRQ_PROVIDER(stm32h7_irq, struct stm32h7_irq_config,
                nvic_enable, nvic_disable, nvic_attach);
