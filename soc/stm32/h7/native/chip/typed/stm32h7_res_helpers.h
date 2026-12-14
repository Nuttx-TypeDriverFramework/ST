/* Shared STM32H7 typed-driver device-resource & probe validation helpers */
#ifndef __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_RES_HELPERS_H
#define __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_RES_HELPERS_H

#include <nuttx/typed/platform.h>
#include <nuttx/typed/provider.h>
#include <arch/chip/stm32h7_dma.h>
#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_irq.h>
#include <arch/chip/stm32h7_rcc.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

static inline bool stm32h7_is_pow2_u32(uint32_t v)
{
  return v != 0u && (v & (v - 1u)) == 0u;
}

static inline uint32_t stm32h7_log2_pow2_u32(uint32_t v)
{
  return v != 0u ? (uint32_t)__builtin_ctz(v) : 0u;
}

static inline bool stm32h7_addr_fits_u32(uintptr_t addr, size_t len)
{
  if (len == 0u || addr > UINTPTR_MAX - len)
    {
      return false;
    }

  return ((uint64_t)addr + (uint64_t)len) <= ((uint64_t)UINT32_MAX + 1u);
}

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

/* Call ONLY when needs_irq == true (Poll mode omits OS_RESOURCE_IRQ;
 * ADC/ADC_STREAM carry irqn/priority in HwConfig for shared adc_irq_bus).
 */
static inline bool stm32h7_probe_check_irq(const os_device_desc *dev,
                                           uint32_t irq_index,
                                           IRQn_Type expected_irqn)
{
  const struct stm32h7_irq_config *irq_cfg =
      stm32h7_find_irq_config(dev, irq_index);

  if (irq_cfg == NULL || irq_cfg->irqn != expected_irqn)
    {
      return false;
    }

  return irq_cfg->priority >= STM32H7_IRQ_MIN_PRIORITY &&
         irq_cfg->priority <= STM32H7_IRQ_MAX_PRIORITY;
}

static inline uint32_t stm32h7_clock_rate_or_hclk_u32(
    const os_device_desc *dev)
{
  uint64_t hz = 0u;

  if (os_device_clock_rate_hz(dev, 0u, &hz).code == OS_OK &&
      hz > 0u && hz <= UINT32_MAX)
    {
      return (uint32_t)hz;
    }

  return HAL_RCC_GetHCLKFreq();
}

static inline bool stm32h7_validate_dma_route(
    const os_device_desc *dev,
    uint32_t dma_index,
    uint64_t expected_master_mask,
    const stm32h7_dma_route_hw_config **out_cfg)
{
  const stm32h7_dma_route_hw_config *cfg =
      stm32h7_find_dma_config(dev, dma_index);

  if (cfg == NULL || cfg->master_id >= 64u)
    {
      return false;
    }

  if (((UINT64_C(1) << cfg->master_id) & expected_master_mask) == 0u)
    {
      return false;
    }

  if (cfg->irq_priority < STM32H7_IRQ_MIN_PRIORITY ||
      cfg->irq_priority > STM32H7_IRQ_MAX_PRIORITY)
    {
      return false;
    }

  if (out_cfg != NULL)
    {
      *out_cfg = cfg;
    }

  return true;
}

static inline bool stm32h7_validate_duplex_dma(
    const os_device_desc *dev,
    uint64_t expected_rx_master_mask,
    uint64_t expected_tx_master_mask,
    const stm32h7_dma_route_hw_config **out_rx,
    const stm32h7_dma_route_hw_config **out_tx)
{
  const stm32h7_dma_route_hw_config *rx_cfg = NULL;
  const stm32h7_dma_route_hw_config *tx_cfg = NULL;

  if (!stm32h7_validate_dma_route(dev, 0u, expected_rx_master_mask, &rx_cfg) ||
      !stm32h7_validate_dma_route(dev, 1u, expected_tx_master_mask, &tx_cfg))
    {
      return false;
    }

  if (rx_cfg->controller_base == tx_cfg->controller_base &&
      rx_cfg->stream_number == tx_cfg->stream_number)
    {
      return false;
    }

  if (out_rx != NULL)
    {
      *out_rx = rx_cfg;
    }

  if (out_tx != NULL)
    {
      *out_tx = tx_cfg;
    }

  return true;
}

static inline os_result stm32h7_acquire_duplex_dma(const os_device_desc *dev,
                                                   os_dma_token *out_rx,
                                                   os_dma_token *out_tx)
{
  os_dma_token rx;
  os_dma_token tx;
  os_result res;

  if (dev == NULL || out_rx == NULL || out_tx == NULL)
    {
      return (os_result){ OS_INVALID_ARGUMENT, OS_DOMAIN_PLATFORM, 0u, 0u };
    }

  rx.provider = NULL;
  rx.slot = 0u;
  tx.provider = NULL;
  tx.slot = 0u;

  res = os_device_dma_token(dev, 0u, &rx);
  if (res.code != OS_OK)
    {
      out_rx->provider = NULL;
      out_rx->slot = 0u;
      out_tx->provider = NULL;
      out_tx->slot = 0u;
      return res;
    }

  res = os_device_dma_token(dev, 1u, &tx);
  if (res.code != OS_OK)
    {
      out_rx->provider = NULL;
      out_rx->slot = 0u;
      out_tx->provider = NULL;
      out_tx->slot = 0u;
      return res;
    }

  *out_rx = rx;
  *out_tx = tx;
  return OS_RESULT_OK;
}

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_CHIP_TYPED_STM32H7_RES_HELPERS_H */
