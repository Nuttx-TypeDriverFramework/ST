/* STM32H7 thin typed GPIO line driver (delegates all hardware I/O & EXTI to stm32h7_gpio provider) */
#include <nuttx/config.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/gpio.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_gpio_driver.h>
#include <arch/chip/stm32h7_irq.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "stm32h7_res_helpers.h"

#define GPIO_DRV_RES(c) ((os_result){ (c), OS_DOMAIN_GPIO, 0u, 0u })

_Static_assert((uint32_t)OS_GPIO_PHYS_EDGE_RISING == (uint32_t)STM32H7_EXTI_RISING,
               "EXTI rising edge enum mismatch");
_Static_assert((uint32_t)OS_GPIO_PHYS_EDGE_FALLING == (uint32_t)STM32H7_EXTI_FALLING,
               "EXTI falling edge enum mismatch");
_Static_assert((uint32_t)OS_GPIO_PHYS_EDGE_BOTH == (uint32_t)STM32H7_EXTI_BOTH,
               "EXTI both edge enum mismatch");

typedef struct stm32h7_gpio_hw
{
  os_gpio_backend       base;
  stm32h7_exti_listener exti_listener;
  spinlock_t            lock;
  uint8_t               port_index;
  uint8_t               pin_line;
  uint8_t               irq_priority;
  uint8_t               irq_edge_mask;
  bool                  irq_enabled;
  bool                  exti_attached;
} stm32h7_gpio_hw;

_Static_assert(sizeof(stm32h7_gpio_hw) <= sizeof(stm32h7_gpio_priv_storage),
               "stm32h7_gpio_priv_storage too small");
_Static_assert(_Alignof(stm32h7_gpio_hw) <= _Alignof(stm32h7_gpio_priv_storage),
               "stm32h7_gpio_priv_storage alignment insufficient");

static void gpio_hw_detach_exti(stm32h7_gpio_hw *hw)
{
  irqstate_t flags;
  bool was_attached;

  flags = spin_lock_irqsave(&hw->lock);
  was_attached      = hw->exti_attached;
  hw->exti_attached = false;
  hw->irq_edge_mask = (uint8_t)OS_GPIO_PHYS_EDGE_NONE;
  if (was_attached)
    {
      stm32h7_gpio_exti_detach(hw->port_index, hw->pin_line);
    }
  spin_unlock_irqrestore(&hw->lock, flags);
}

static void stm32h7_gpio_on_exti(stm32h7_exti_listener *self, uint32_t exti_line)
{
  stm32h7_gpio_hw *hw;
  os_gpio_dev *line;
  uint8_t port_index;
  uint8_t pin_line;
  uint8_t edge_mask;
  os_gpio_phys_edge latched_edge;
  irqstate_t flags;
  bool high = false;

  (void)exti_line;

  if (self == NULL)
    {
      return;
    }

  hw = OS_CONTAINER_OF(self, stm32h7_gpio_hw, exti_listener);

  flags = spin_lock_irqsave(&hw->lock);
  line = __atomic_load_n(&hw->base.owner, __ATOMIC_ACQUIRE);
  if (!hw->exti_attached || line == NULL)
    {
      spin_unlock_irqrestore(&hw->lock, flags);
      return;
    }

  port_index = hw->port_index;
  pin_line   = hw->pin_line;
  edge_mask  = hw->irq_edge_mask;
  spin_unlock_irqrestore(&hw->lock, flags);

  latched_edge = (edge_mask == (uint8_t)OS_GPIO_PHYS_EDGE_RISING)
                   ? OS_GPIO_PHYS_EDGE_RISING
                   : (edge_mask == (uint8_t)OS_GPIO_PHYS_EDGE_FALLING)
                       ? OS_GPIO_PHYS_EDGE_FALLING
                       : OS_GPIO_PHYS_EDGE_NONE;

  if (stm32h7_gpio_read_claimed_pin(port_index, pin_line, &high).code == OS_OK)
    {
      os_gpio_backend_irq_event(line, latched_edge, high);
    }
}

static os_result stm32h7_gpio_read_phys(os_gpio_backend *base, bool *out_high)
{
  stm32h7_gpio_hw *hw;

  if (base == NULL || out_high == NULL)
    {
      return GPIO_DRV_RES(OS_INVALID_ARGUMENT);
    }

  hw = OS_CONTAINER_OF(base, stm32h7_gpio_hw, base);
  return stm32h7_gpio_read_claimed_pin(hw->port_index, hw->pin_line, out_high);
}

static os_result stm32h7_gpio_write_phys(os_gpio_backend *base, bool high)
{
  stm32h7_gpio_hw *hw;

  if (base == NULL)
    {
      return GPIO_DRV_RES(OS_INVALID_ARGUMENT);
    }

  hw = OS_CONTAINER_OF(base, stm32h7_gpio_hw, base);
  return stm32h7_gpio_write_claimed_pin(hw->port_index, hw->pin_line, high);
}

static os_result stm32h7_gpio_toggle_phys(os_gpio_backend *base)
{
  stm32h7_gpio_hw *hw;

  if (base == NULL)
    {
      return GPIO_DRV_RES(OS_INVALID_ARGUMENT);
    }

  hw = OS_CONTAINER_OF(base, stm32h7_gpio_hw, base);
  return stm32h7_gpio_toggle_claimed_pin(hw->port_index, hw->pin_line);
}

static os_result stm32h7_gpio_set_irq_edge(os_gpio_backend *base,
                                           uint32_t phys_edge_mask)
{
  stm32h7_gpio_hw *hw;
  irqstate_t flags;
  os_result res;

  if (base == NULL ||
      (phys_edge_mask & ~(uint32_t)OS_GPIO_PHYS_EDGE_BOTH) != 0u)
    {
      return GPIO_DRV_RES(OS_INVALID_ARGUMENT);
    }

  hw = OS_CONTAINER_OF(base, stm32h7_gpio_hw, base);
  if (phys_edge_mask == (uint32_t)OS_GPIO_PHYS_EDGE_NONE)
    {
      gpio_hw_detach_exti(hw);
      return OS_RESULT_OK;
    }

  if (!hw->irq_enabled)
    {
      return GPIO_DRV_RES(OS_UNSUPPORTED);
    }

  /* Hold hw->lock across stm32h7_gpio_exti_attach() so hardware edge updates
   * and software metadata commit atomically (strict acyclic lock order:
   * hw->lock -> g_gpio_state.lock -> g_bus_clk_lock [leaf]; independently,
   * syscfg_pmcr_lock() acquires/releases g_bus_clk_lock as a leaf before
   * acquiring g_syscfg_lock).
   */
  flags = spin_lock_irqsave(&hw->lock);
  res = stm32h7_gpio_exti_attach(hw->port_index,
                                 hw->pin_line,
                                 (stm32h7_exti_edge)phys_edge_mask,
                                 hw->irq_priority,
                                 &hw->exti_listener);
  if (res.code == OS_OK)
    {
      hw->exti_attached = true;
      hw->irq_edge_mask = (uint8_t)phys_edge_mask;
    }
  spin_unlock_irqrestore(&hw->lock, flags);
  return res;
}

static os_result stm32h7_gpio_shutdown(os_gpio_backend *base)
{
  if (base == NULL)
    {
      return GPIO_DRV_RES(OS_INVALID_ARGUMENT);
    }

  /* Session-level close: detach EXTI only; keep probed instance & base.owner
   * intact so subsequent os_gpio_open() calls succeed without re-probing.
   */
  gpio_hw_detach_exti(OS_CONTAINER_OF(base, stm32h7_gpio_hw, base));
  return OS_RESULT_OK;
}

static const os_gpio_backend_ops k_stm32h7_gpio_ops =
{
  .read_phys    = stm32h7_gpio_read_phys,
  .write_phys   = stm32h7_gpio_write_phys,
  .toggle_phys  = stm32h7_gpio_toggle_phys,
  .set_irq_edge = stm32h7_gpio_set_irq_edge,
  .shutdown     = stm32h7_gpio_shutdown
};

static os_result stm32h7_gpio_driver_probe(
    const os_device_desc *dev,
    const struct stm32h7_gpio_driver_config *cfg)
{
  const struct stm32h7_gpio_config *pin_res;
  stm32h7_pin_spec pin_spec;
  uint8_t port_index;
  uint8_t pin_line;
  stm32h7_gpio_hw *hw;
  irqstate_t flags;
  bool dummy_high = false;
  os_result res;

  if (dev == NULL || cfg == NULL)
    {
      return GPIO_DRV_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->family != OS_FAMILY_GPIO)
    {
      return GPIO_DRV_RES(OS_TYPE_MISMATCH);
    }

  pin_res = stm32h7_find_gpio_config(dev);
  if (pin_res == NULL || pin_res->pins == NULL || pin_res->pin_count != 1u ||
      !stm32h7_pin_spec_valid(pin_res->pins[0]))
    {
      return GPIO_DRV_RES(OS_CONFIG_CONFLICT);
    }

  if (dev->drv_priv == 0u)
    {
      return GPIO_DRV_RES(OS_UNAVAILABLE);
    }

  if (!cfg->irq_enabled && dev->family_config != NULL)
    {
      const os_gpio_family_config_t *fam =
          (const os_gpio_family_config_t *)(uintptr_t)dev->family_config;
      if ((fam->caps & (uint32_t)OS_GPIO_CAP_IRQ) != 0u)
        {
          return GPIO_DRV_RES(OS_CONFIG_CONFLICT);
        }
    }

  if (cfg->irq_enabled &&
      (cfg->irq_priority < STM32H7_IRQ_MIN_PRIORITY ||
       cfg->irq_priority > STM32H7_IRQ_MAX_PRIORITY))
    {
      return GPIO_DRV_RES(OS_INVALID_ARGUMENT);
    }

  pin_spec = pin_res->pins[0];
  if (cfg->irq_enabled != stm32h7_pin_exti(pin_spec))
    {
      return GPIO_DRV_RES(OS_CONFIG_CONFLICT);
    }

  port_index = stm32h7_pin_port(pin_spec);
  pin_line   = stm32h7_pin_line(pin_spec);
  res = stm32h7_gpio_read_claimed_pin(port_index, pin_line, &dummy_high);
  if (res.code != OS_OK)
    {
      return res;
    }

  hw = (stm32h7_gpio_hw *)dev->drv_priv;
  spin_lock_init(&hw->lock);
  hw->base.ops              = &k_stm32h7_gpio_ops;
  hw->base.owner            = NULL;
  hw->exti_listener.on_exti = stm32h7_gpio_on_exti;
  hw->port_index            = port_index;
  hw->pin_line              = pin_line;
  hw->irq_priority          = cfg->irq_priority;
  hw->irq_edge_mask         = (uint8_t)OS_GPIO_PHYS_EDGE_NONE;
  hw->irq_enabled           = cfg->irq_enabled;
  hw->exti_attached         = false;

  res = os_gpio_register_device(dev, &hw->base);
  if (res.code != OS_OK)
    {
      flags = spin_lock_irqsave(&hw->lock);
      hw->base.ops = NULL;
      __atomic_store_n(&hw->base.owner, NULL, __ATOMIC_RELEASE);
      spin_unlock_irqrestore(&hw->lock, flags);
      return res;
    }

  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_gpio_driver,
                    struct stm32h7_gpio_driver_config,
                    stm32h7_gpio_priv_storage,
                    stm32h7_gpio_driver_probe);
