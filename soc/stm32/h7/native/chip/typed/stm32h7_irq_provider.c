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

static os_irq_listener *g_irq_owners[STM32H7_EXT_IRQ_COUNT];

static bool irq_number_valid(IRQn_Type irqn)
{
  return (int32_t)irqn >= 0 &&
         (uint32_t)irqn < (uint32_t)STM32H7_EXT_IRQ_COUNT;
}

static bool irq_is_chip_dispatcher(IRQn_Type irqn)
{
  switch (irqn)
    {
      case EXTI0_IRQn:
      case EXTI1_IRQn:
      case EXTI2_IRQn:
      case EXTI3_IRQn:
      case EXTI4_IRQn:
      case EXTI9_5_IRQn:
      case EXTI15_10_IRQn:
      case DMA1_Stream0_IRQn:
      case DMA1_Stream1_IRQn:
      case DMA1_Stream2_IRQn:
      case DMA1_Stream3_IRQn:
      case DMA1_Stream4_IRQn:
      case DMA1_Stream5_IRQn:
      case DMA1_Stream6_IRQn:
      case DMA1_Stream7_IRQn:
      case DMA2_Stream0_IRQn:
      case DMA2_Stream1_IRQn:
      case DMA2_Stream2_IRQn:
      case DMA2_Stream3_IRQn:
      case DMA2_Stream4_IRQn:
      case DMA2_Stream5_IRQn:
      case DMA2_Stream6_IRQn:
      case DMA2_Stream7_IRQn:
      case BDMA_Channel0_IRQn:
      case BDMA_Channel1_IRQn:
      case BDMA_Channel2_IRQn:
      case BDMA_Channel3_IRQn:
      case BDMA_Channel4_IRQn:
      case BDMA_Channel5_IRQn:
      case BDMA_Channel6_IRQn:
      case BDMA_Channel7_IRQn:
      case MDMA_IRQn:
      case ADC_IRQn:
      case ADC3_IRQn:
        return true;

      default:
        return false;
    }
}

static bool irq_cfg_valid(const struct stm32h7_irq_config *hw)
{
  return hw != NULL &&
         irq_number_valid(hw->irqn) &&
         hw->priority >= STM32H7_IRQ_MIN_PRIORITY &&
         hw->priority <= STM32H7_IRQ_MAX_PRIORITY;
}

static bool irq_validate_config(const struct stm32h7_irq_config *hw)
{
  return irq_cfg_valid(hw) && !irq_is_chip_dispatcher(hw->irqn);
}

static bool irq_conflicts(const struct stm32h7_irq_config *a,
                          const struct stm32h7_irq_config *b)
{
  return a != NULL && b != NULL && a->irqn == b->irqn;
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
  irqstate_t flags;

  if (!irq_number_valid(irqn))
    {
      return;
    }

  flags = up_irq_save();
  HAL_NVIC_DisableIRQ(irqn);
  /* ARM AN321 §4.6: ensure NVIC ICER write completes before ClearPending / detach. */
  __DSB();
  __ISB();
  HAL_NVIC_ClearPendingIRQ(irqn);
  (void)irq_detach(ARMV7M_IRQ_NUMBER((uint32_t)irqn));
  g_irq_owners[(uint32_t)irqn] = NULL;
  up_irq_restore(flags);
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

static os_result nvic_attach_core(const struct stm32h7_irq_config *hw,
                                  os_irq_listener *listener,
                                  bool allow_dispatcher)
{
  irqstate_t flags;
  os_irq_listener *existing;
  bool was_enabled;
  int ret;

  if (!irq_cfg_valid(hw))
    {
      return IRQ_RESULT(OS_INVALID_ARGUMENT);
    }

  if (!allow_dispatcher && irq_is_chip_dispatcher(hw->irqn))
    {
      return IRQ_RESULT(OS_CONFIG_CONFLICT);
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
  existing = g_irq_owners[(uint32_t)hw->irqn];
  if (existing != NULL && existing != listener)
    {
      up_irq_restore(flags);
      return IRQ_RESULT(OS_BUSY);
    }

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
      g_irq_owners[(uint32_t)hw->irqn] = listener;
      HAL_NVIC_SetPriority(hw->irqn, hw->priority, 0u);
    }

  if (was_enabled)
    {
      HAL_NVIC_EnableIRQ(hw->irqn);
    }

  up_irq_restore(flags);
  return (ret < 0) ? IRQ_RESULT(OS_IO_ERROR) : OS_RESULT_OK;
}

static os_result nvic_enable_core(const struct stm32h7_irq_config *hw,
                                  bool allow_dispatcher)
{
  irqstate_t flags;

  if (!irq_cfg_valid(hw))
    {
      return IRQ_RESULT(OS_INVALID_ARGUMENT);
    }

  if (!allow_dispatcher && irq_is_chip_dispatcher(hw->irqn))
    {
      return IRQ_RESULT(OS_CONFIG_CONFLICT);
    }

  flags = up_irq_save();
  if (g_irq_owners[(uint32_t)hw->irqn] == NULL)
    {
      up_irq_restore(flags);
      return IRQ_RESULT(OS_INVALID_CONTEXT);
    }

  nvic_set_priority_locked(hw->irqn, hw->priority);
  HAL_NVIC_EnableIRQ(hw->irqn);
  up_irq_restore(flags);
  return OS_RESULT_OK;
}

static os_result nvic_disable_core(const struct stm32h7_irq_config *hw,
                                   bool allow_dispatcher)
{
  if (!irq_cfg_valid(hw))
    {
      return IRQ_RESULT(OS_INVALID_ARGUMENT);
    }

  if (!allow_dispatcher && irq_is_chip_dispatcher(hw->irqn))
    {
      return IRQ_RESULT(OS_CONFIG_CONFLICT);
    }

  HAL_NVIC_DisableIRQ(hw->irqn);
  /* ARM AN321 §4.6: synchronize NVIC disable before returning to caller. */
  __DSB();
  __ISB();
  return OS_RESULT_OK;
}

os_result stm32h7_irq_attach_internal(const struct stm32h7_irq_config *hw,
                                      os_irq_listener *listener)
{
  return nvic_attach_core(hw, listener, true);
}

os_result stm32h7_irq_enable_internal(const struct stm32h7_irq_config *hw)
{
  return nvic_enable_core(hw, true);
}

os_result stm32h7_irq_disable_internal(const struct stm32h7_irq_config *hw)
{
  return nvic_disable_core(hw, true);
}

static os_result nvic_attach(const struct stm32h7_irq_config *hw,
                             os_irq_listener *listener)
{
  return nvic_attach_core(hw, listener, false);
}

static os_result nvic_enable(const struct stm32h7_irq_config *hw)
{
  return nvic_enable_core(hw, false);
}

static os_result nvic_disable(const struct stm32h7_irq_config *hw)
{
  return nvic_disable_core(hw, false);
}

OS_IRQ_PROVIDER_EX(stm32h7_irq, struct stm32h7_irq_config,
                   nvic_enable, nvic_disable, nvic_attach,
                   irq_validate_config, irq_conflicts);
