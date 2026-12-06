/* Shared STM32H7 typed-driver device-resource lookup helpers (internal) */
#ifndef __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_RES_HELPERS_H
#define __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_RES_HELPERS_H

#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <arch/chip/stm32h7_dma.h>
#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_rcc.h>

#include <stddef.h>
#include <stdint.h>

static inline const uint8_t *stm32h7_find_resource_bytes(
    const os_device_desc *dev,
    os_resource_kind kind,
    size_t min_size,
    uint32_t index)
{
  uint32_t seen = 0u;
  uint32_t i;

  if (dev == NULL || dev->resources == NULL)
    {
      return NULL;
    }

  for (i = 0u; i < dev->resource_count; i++)
    {
      const os_resource *r = &dev->resources[i];
      if (r->kind == kind && r->config != NULL && r->config_size >= min_size)
        {
          if (seen == index)
            {
              return r->config;
            }
          seen++;
        }
    }

  return NULL;
}

static inline uint32_t stm32h7_count_resources(const os_device_desc *dev,
                                               os_resource_kind kind)
{
  uint32_t count = 0u;
  uint32_t i;

  if (dev == NULL || dev->resources == NULL)
    {
      return 0u;
    }

  for (i = 0u; i < dev->resource_count; i++)
    {
      if (dev->resources[i].kind == kind && dev->resources[i].config != NULL)
        {
          count++;
        }
    }

  return count;
}

static inline const struct stm32h7_irq_config *stm32h7_find_irq_config(
    const os_device_desc *dev,
    uint32_t irq_index)
{
  return (const struct stm32h7_irq_config *)(uintptr_t)
      stm32h7_find_resource_bytes(dev,
                                  OS_RESOURCE_IRQ,
                                  sizeof(struct stm32h7_irq_config),
                                  irq_index);
}

static inline const struct stm32h7_gpio_config *stm32h7_find_gpio_config(
    const os_device_desc *dev)
{
  return (const struct stm32h7_gpio_config *)(uintptr_t)
      stm32h7_find_resource_bytes(dev,
                                  OS_RESOURCE_PIN,
                                  sizeof(struct stm32h7_gpio_config),
                                  0u);
}

static inline const struct stm32h7_rcc_config *stm32h7_find_rcc_config(
    const os_device_desc *dev)
{
  return (const struct stm32h7_rcc_config *)(uintptr_t)
      stm32h7_find_resource_bytes(dev,
                                  OS_RESOURCE_CLOCK,
                                  sizeof(struct stm32h7_rcc_config),
                                  0u);
}

static inline const stm32h7_dma_route_hw_config *stm32h7_find_dma_config(
    const os_device_desc *dev,
    uint32_t dma_index)
{
  return (const stm32h7_dma_route_hw_config *)(uintptr_t)
      stm32h7_find_resource_bytes(dev,
                                  OS_RESOURCE_DMA,
                                  sizeof(stm32h7_dma_route_hw_config),
                                  dma_index);
}

#endif /* __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_RES_HELPERS_H */
