/* STM32H7 thin typed GPIO line driver (delegates all hardware I/O & EXTI to stm32h7_gpio provider) */
#include <nuttx/config.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/backend/gpio.h>
#include <nuttx/typed/driver.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_gpio_driver.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "stm32h7_res_helpers.h"

#define STM32H7_MAX_GPIO_PORTS 11u
#define STM32H7_MAX_GPIO_LINE  16u

#define GPIO_DRV_RES(c) ((os_result){ (c), OS_DOMAIN_GPIO, 0u, 0u })

typedef struct stm32h7_gpio_hw
{
  os_gpio_backend       base;
  stm32h7_exti_listener exti_listener;
  os_gpio_dev          *line;
  spinlock_t            lock;
  uint8_t               port_index;
  uint8_t               pin_line;
  uint8_t               irq_priority;
  bool                  irq_enabled;
  bool                  exti_attached;
  bool                  in_use;
} stm32h7_gpio_hw;

_Static_assert(sizeof(stm32h7_gpio_hw) <= sizeof(stm32h7_gpio_priv_storage),
               "stm32h7_gpio_priv_storage too small");
_Static_assert(_Alignof(stm32h7_gpio_hw) <= _Alignof(stm32h7_gpio_priv_storage),
               "stm32h7_gpio_priv_storage alignment insufficient");

static void stm32h7_gpio_on_exti(stm32h7_exti_listener *self, uint32_t exti_line)
{
  stm32h7_gpio_hw *hw;
  os_gpio_dev *line;
  uint8_t port_index;
  uint8_t pin_line;
  irqstate_t flags;
  bool high = false;

  (void)exti_line;

  if (self == NULL)
    {
      return;
    }

  hw = OS_CONTAINER_OF(self, stm32h7_gpio_hw, exti_listener);

  flags = spin_lock_irqsave(&hw->lock);
  if (!hw->in_use || !hw->exti_attached || hw->line == NULL)
    {
      spin_unlock_irqrestore(&hw->lock, flags);
      return;
    }

  line = hw->line;
  port_index = hw->port_index;
  pin_line = hw->pin_line;
  spin_unlock_irqrestore(&hw->lock, flags);

  if (stm32h7_gpio_read_claimed_pin(port_index, pin_line, &high).code == OS_OK)
    {
      os_gpio_backend_irq_event(line, high);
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
  stm32h7_exti_edge edge;
  irqstate_t flags;
  bool was_attached;
  os_result res;

  if (base == NULL ||
      (phys_edge_mask & ~(uint32_t)OS_GPIO_PHYS_EDGE_BOTH) != 0u)
    {
      return GPIO_DRV_RES(OS_INVALID_ARGUMENT);
    }

  hw = OS_CONTAINER_OF(base, stm32h7_gpio_hw, base);

  if (phys_edge_mask == (uint32_t)OS_GPIO_PHYS_EDGE_NONE)
    {
      flags = spin_lock_irqsave(&hw->lock);
      was_attached = hw->exti_attached;
      hw->exti_attached = false;
      spin_unlock_irqrestore(&hw->lock, flags);

      if (was_attached)
        {
          stm32h7_gpio_exti_detach(hw->port_index, hw->pin_line);
        }

      return OS_RESULT_OK;
    }

  if (!hw->irq_enabled)
    {
      return GPIO_DRV_RES(OS_UNSUPPORTED);
    }

  if (phys_edge_mask == (uint32_t)OS_GPIO_PHYS_EDGE_RISING)
    {
      edge = STM32H7_EXTI_RISING;
    }
  else if (phys_edge_mask == (uint32_t)OS_GPIO_PHYS_EDGE_FALLING)
    {
      edge = STM32H7_EXTI_FALLING;
    }
  else
    {
      edge = STM32H7_EXTI_BOTH;
    }

  flags = spin_lock_irqsave(&hw->lock);
  was_attached = hw->exti_attached;
  hw->exti_attached = false;
  spin_unlock_irqrestore(&hw->lock, flags);

  if (was_attached)
    {
      stm32h7_gpio_exti_detach(hw->port_index, hw->pin_line);
    }

  hw->exti_listener.on_exti = stm32h7_gpio_on_exti;

  flags = spin_lock_irqsave(&hw->lock);
  hw->exti_attached = true;
  spin_unlock_irqrestore(&hw->lock, flags);

  res = stm32h7_gpio_exti_attach(hw->port_index,
                                 hw->pin_line,
                                 edge,
                                 hw->irq_priority,
                                 &hw->exti_listener);
  if (res.code != OS_OK)
    {
      flags = spin_lock_irqsave(&hw->lock);
      hw->exti_attached = false;
      spin_unlock_irqrestore(&hw->lock, flags);
      return res;
    }

  return OS_RESULT_OK;
}

static os_result stm32h7_gpio_shutdown(os_gpio_backend *base)
{
  stm32h7_gpio_hw *hw;
  irqstate_t flags;
  bool was_attached;
  uint8_t port_index;
  uint8_t pin_line;

  if (base == NULL)
    {
      return GPIO_DRV_RES(OS_INVALID_ARGUMENT);
    }

  hw = OS_CONTAINER_OF(base, stm32h7_gpio_hw, base);

  /* Session-level close: detach EXTI only, keep probed instance & hw->line
   * intact so subsequent os_gpio_open() calls succeed without re-probing.
   */
  flags = spin_lock_irqsave(&hw->lock);
  was_attached = hw->exti_attached;
  hw->exti_attached = false;
  port_index = hw->port_index;
  pin_line = hw->pin_line;
  spin_unlock_irqrestore(&hw->lock, flags);

  if (was_attached)
    {
      stm32h7_gpio_exti_detach(port_index, pin_line);
    }

  flags = spin_lock_irqsave(&hw->lock);
  hw->exti_listener.on_exti = NULL;
  spin_unlock_irqrestore(&hw->lock, flags);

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
  os_gpio_dev *line;
  irqstate_t flags;
  bool dummy_high = false;
  os_result res;

  if (dev == NULL || cfg == NULL)
    {
      return GPIO_DRV_RES(OS_INVALID_ARGUMENT);
    }

  pin_res = stm32h7_find_gpio_config(dev);
  if (pin_res == NULL || pin_res->pins == NULL || pin_res->pin_count != 1u ||
      !stm32h7_pin_spec_valid(pin_res->pins[0]))
    {
      return GPIO_DRV_RES(OS_CONFIG_CONFLICT);
    }

  pin_spec   = pin_res->pins[0];
  port_index = stm32h7_pin_port(pin_spec);
  pin_line   = stm32h7_pin_line(pin_spec);
  if (port_index >= STM32H7_MAX_GPIO_PORTS ||
      pin_line >= STM32H7_MAX_GPIO_LINE ||
      stm32h7_gpio_port_by_index(port_index) == NULL)
    {
      return GPIO_DRV_RES(OS_INVALID_ARGUMENT);
    }

  if (dev->drv_priv == 0u)
    {
      return GPIO_DRV_RES(OS_UNAVAILABLE);
    }

  if (cfg->irq_enabled && (cfg->irq_priority < 8u || cfg->irq_priority > 15u))
    {
      return GPIO_DRV_RES(OS_INVALID_ARGUMENT);
    }

  res = stm32h7_gpio_read_claimed_pin(port_index, pin_line, &dummy_high);
  if (res.code != OS_OK)
    {
      return res;
    }

  hw = (stm32h7_gpio_hw *)dev->drv_priv;
  hw->lock                  = SP_UNLOCKED;
  hw->base.ops              = &k_stm32h7_gpio_ops;
  hw->exti_listener.on_exti = NULL;
  hw->line                  = NULL;
  hw->port_index            = port_index;
  hw->pin_line              = pin_line;
  hw->irq_priority          = cfg->irq_priority;
  hw->irq_enabled           = cfg->irq_enabled;
  hw->exti_attached         = false;
  hw->in_use                = true;

  line = os_gpio_backend_register(dev, &hw->base);
  if (line == NULL)
    {
      flags = spin_lock_irqsave(&hw->lock);
      hw->base.ops = NULL;
      hw->line = NULL;
      hw->in_use = false;
      spin_unlock_irqrestore(&hw->lock, flags);
      return GPIO_DRV_RES(OS_IO_ERROR);
    }

  flags = spin_lock_irqsave(&hw->lock);
  hw->line = line;
  spin_unlock_irqrestore(&hw->lock, flags);

  return OS_RESULT_OK;
}

OS_DRIVER_WITH_PRIV(stm32h7_gpio_driver,
                    struct stm32h7_gpio_driver_config,
                    stm32h7_gpio_priv_storage,
                    stm32h7_gpio_driver_probe);
