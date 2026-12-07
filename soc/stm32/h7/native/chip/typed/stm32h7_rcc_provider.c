/* Chip-wide shared STM32H7 HAL-First RCC peripheral & core clock provider */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/provider.h>
#include <arch/chip/stm32h7_rcc.h>
#ifdef CONFIG_OS_UART
#  include <arch/chip/stm32h7_gpio.h>
#  include <arch/chip/stm32h7_uart_early.h>
#endif
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stdint.h>

#define RCC_RESULT(c)          ((os_result){ (c), OS_DOMAIN_PLATFORM, 0u, 0u })
#define STM32H7_MAX_BUS_GROUPS 10u

static spinlock_t g_rcc_lock = SP_UNLOCKED;
static uint8_t g_rcc_refcount[STM32H7_MAX_BUS_GROUPS][32u];
static uint32_t g_rcc_early_mask[STM32H7_MAX_BUS_GROUPS];

static os_result rcc_enable(const struct stm32h7_rcc_config *hw)
{
  uint32_t enable_mask = 0u;
  irqstate_t flags;
  uint32_t bit;

  if (hw == NULL ||
      hw->bus_group < STM32H7_LL_BUS_AHB1_GRP1 ||
      hw->bus_group >= STM32H7_MAX_BUS_GROUPS ||
      hw->ll_bus_periph == 0u)
    {
      return RCC_RESULT(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&g_rcc_lock);
  for (bit = 0u; bit < 32u; bit++)
    {
      if ((hw->ll_bus_periph & (UINT32_C(1) << bit)) == 0u)
        {
          continue;
        }

      if (g_rcc_refcount[hw->bus_group][bit] == UINT8_MAX)
        {
          spin_unlock_irqrestore(&g_rcc_lock, flags);
          return RCC_RESULT(OS_BUSY);
        }
    }

  for (bit = 0u; bit < 32u; bit++)
    {
      uint32_t mask = UINT32_C(1) << bit;
      if ((hw->ll_bus_periph & mask) == 0u)
        {
          continue;
        }

      if (g_rcc_refcount[hw->bus_group][bit] == 0u)
        {
          enable_mask |= mask;
        }

      g_rcc_refcount[hw->bus_group][bit]++;
    }

  if (enable_mask != 0u &&
      !stm32h7_ll_bus_clock_control((uint8_t)hw->bus_group, enable_mask,
                                    true, false))
    {
      for (bit = 0u; bit < 32u; bit++)
        {
          if ((hw->ll_bus_periph & (UINT32_C(1) << bit)) != 0u)
            {
              g_rcc_refcount[hw->bus_group][bit]--;
            }
        }
      spin_unlock_irqrestore(&g_rcc_lock, flags);
      return RCC_RESULT(OS_INVALID_ARGUMENT);
    }

  spin_unlock_irqrestore(&g_rcc_lock, flags);
  return OS_RESULT_OK;
}

static os_result rcc_disable(const struct stm32h7_rcc_config *hw)
{
  uint32_t pending_zero_mask = 0u;
  uint32_t disable_mask = 0u;
#ifdef CONFIG_OS_UART
  uint32_t held_mask = 0u;
  uint32_t early_tx_port = 0u;
  uint32_t early_tx_pin_mask = 0u;
  bool release_early_pin = false;
#endif
  irqstate_t flags;
  uint32_t bit;

  if (hw == NULL ||
      hw->bus_group < STM32H7_LL_BUS_AHB1_GRP1 ||
      hw->bus_group >= STM32H7_MAX_BUS_GROUPS ||
      hw->ll_bus_periph == 0u)
    {
      return RCC_RESULT(OS_INVALID_ARGUMENT);
    }

  flags = spin_lock_irqsave(&g_rcc_lock);

#ifdef CONFIG_OS_UART
  for (bit = 0u; bit < 32u; bit++)
    {
      uint32_t mask = UINT32_C(1) << bit;
      if ((hw->ll_bus_periph & mask) != 0u &&
          g_rcc_refcount[hw->bus_group][bit] == 1u)
        {
          pending_zero_mask |= mask;
        }
    }

  if (pending_zero_mask != 0u &&
      stm32h7_early_uart_uses_bus_clock((uint8_t)hw->bus_group,
                                        pending_zero_mask))
    {
      /* Pin pending_zero_mask with a temporary +1 refcount across the
       * unlocked Stage-0 TC drain so no concurrent thread can gate off
       * the APB clock while LL_USART_IsActiveFlag_TC() polls.
       */
      for (bit = 0u; bit < 32u; bit++)
        {
          uint32_t mask = UINT32_C(1) << bit;
          if ((pending_zero_mask & mask) != 0u)
            {
              g_rcc_refcount[hw->bus_group][bit]++;
              held_mask |= mask;
            }
        }

      spin_unlock_irqrestore(&g_rcc_lock, flags);
      stm32h7_early_uart_release_bus_clock((uint8_t)hw->bus_group,
                                           pending_zero_mask);
      flags = spin_lock_irqsave(&g_rcc_lock);

      for (bit = 0u; bit < 32u; bit++)
        {
          uint32_t mask = UINT32_C(1) << bit;
          if ((held_mask & mask) != 0u &&
              g_rcc_refcount[hw->bus_group][bit] > 0u)
            {
              g_rcc_refcount[hw->bus_group][bit]--;
              if (g_rcc_refcount[hw->bus_group][bit] == 0u)
                {
                  g_rcc_early_mask[hw->bus_group] &= ~mask;
                  disable_mask |= mask;
                }
            }
        }
    }
#else
  (void)pending_zero_mask;
#endif

  for (bit = 0u; bit < 32u; bit++)
    {
      uint32_t mask = UINT32_C(1) << bit;
      if ((hw->ll_bus_periph & mask) == 0u)
        {
          continue;
        }

      if (g_rcc_refcount[hw->bus_group][bit] > 0u)
        {
          g_rcc_refcount[hw->bus_group][bit]--;
          if (g_rcc_refcount[hw->bus_group][bit] == 0u)
            {
              g_rcc_early_mask[hw->bus_group] &= ~mask;
              disable_mask |= mask;
            }
        }
    }

  if (disable_mask == 0u)
    {
      spin_unlock_irqrestore(&g_rcc_lock, flags);
      return OS_RESULT_OK;
    }

#ifdef CONFIG_OS_UART
  /* Fast non-blocking detach guard strictly inside g_rcc_lock before gating
   * off the APB bus clock (covers both EARLY_UART_HANDED_OFF and any late
   * Stage-0 hold).
   */
  release_early_pin = stm32h7_early_uart_detach_bus_clock_locked(
      (uint8_t)hw->bus_group,
      disable_mask,
      &early_tx_port,
      &early_tx_pin_mask);
#endif

  if (!stm32h7_ll_bus_clock_control((uint8_t)hw->bus_group, disable_mask,
                                    false, false))
    {
      spin_unlock_irqrestore(&g_rcc_lock, flags);
#ifdef CONFIG_OS_UART
      if (release_early_pin)
        {
          stm32h7_gpio_release_early_pin(early_tx_port, early_tx_pin_mask);
        }
#endif
      return RCC_RESULT(OS_INVALID_ARGUMENT);
    }

  spin_unlock_irqrestore(&g_rcc_lock, flags);
#ifdef CONFIG_OS_UART
  if (release_early_pin)
    {
      stm32h7_gpio_release_early_pin(early_tx_port, early_tx_pin_mask);
    }
#endif
  return OS_RESULT_OK;
}

bool stm32h7_rcc_claim_early_clock(uint8_t bus_group,
                                   uint32_t ll_bus_periph)
{
  uint32_t claimed_mask = 0u;
  irqstate_t flags;
  uint32_t bit;

  if (bus_group < STM32H7_LL_BUS_AHB1_GRP1 ||
      bus_group >= STM32H7_MAX_BUS_GROUPS ||
      ll_bus_periph == 0u)
    {
      return false;
    }

  flags = spin_lock_irqsave(&g_rcc_lock);
  for (bit = 0u; bit < 32u; bit++)
    {
      uint32_t mask = UINT32_C(1) << bit;
      if ((ll_bus_periph & mask) == 0u ||
          (g_rcc_early_mask[bus_group] & mask) != 0u)
        {
          continue;
        }

      if (g_rcc_refcount[bus_group][bit] == UINT8_MAX)
        {
          spin_unlock_irqrestore(&g_rcc_lock, flags);
          return false;
        }
    }

  for (bit = 0u; bit < 32u; bit++)
    {
      uint32_t mask = UINT32_C(1) << bit;
      if ((ll_bus_periph & mask) != 0u &&
          (g_rcc_early_mask[bus_group] & mask) == 0u)
        {
          g_rcc_early_mask[bus_group] |= mask;
          g_rcc_refcount[bus_group][bit]++;
          claimed_mask |= mask;
        }
    }

  if (!stm32h7_ll_bus_clock_control(bus_group, ll_bus_periph, true, true))
    {
      for (bit = 0u; bit < 32u; bit++)
        {
          uint32_t mask = UINT32_C(1) << bit;
          if ((claimed_mask & mask) != 0u)
            {
              g_rcc_early_mask[bus_group] &= ~mask;
              g_rcc_refcount[bus_group][bit]--;
            }
        }
      spin_unlock_irqrestore(&g_rcc_lock, flags);
      return false;
    }

  spin_unlock_irqrestore(&g_rcc_lock, flags);
  return true;
}

void stm32h7_rcc_release_early_clock(uint8_t bus_group,
                                     uint32_t ll_bus_periph)
{
  uint32_t gate_off_mask = 0u;
  irqstate_t flags;
  uint32_t bit;

  if (bus_group < STM32H7_LL_BUS_AHB1_GRP1 ||
      bus_group >= STM32H7_MAX_BUS_GROUPS ||
      ll_bus_periph == 0u)
    {
      return;
    }

  flags = spin_lock_irqsave(&g_rcc_lock);
  for (bit = 0u; bit < 32u; bit++)
    {
      uint32_t mask = UINT32_C(1) << bit;
      if ((ll_bus_periph & mask) == 0u)
        {
          continue;
        }

      if ((g_rcc_early_mask[bus_group] & mask) != 0u)
        {
          g_rcc_early_mask[bus_group] &= ~mask;
          if (g_rcc_refcount[bus_group][bit] > 0u)
            {
              g_rcc_refcount[bus_group][bit]--;
              if (g_rcc_refcount[bus_group][bit] == 0u)
                {
                  gate_off_mask |= mask;
                }
            }
        }
      else if (g_rcc_refcount[bus_group][bit] == 0u)
        {
          gate_off_mask |= mask;
        }
    }

  if (gate_off_mask != 0u)
    {
      (void)stm32h7_ll_bus_clock_control(bus_group, gate_off_mask,
                                         false, false);
    }

  spin_unlock_irqrestore(&g_rcc_lock, flags);
}

static os_result rcc_get_rate_hz(const struct stm32h7_rcc_config *hw,
                                 uint64_t *out_hz)
{
  uint32_t hz;

  if (out_hz == NULL)
    {
      return RCC_RESULT(OS_INVALID_ARGUMENT);
    }

  if (hw == NULL)
    {
      hz = stm32h7_variant_core_clock_hz();
    }
  else if (hw->hal_periph_clk != 0u)
    {
      hz = stm32h7_periph_clock_hz(hw->hal_periph_clk);
    }
  else
    {
      hz = HAL_RCC_GetHCLKFreq();
    }

  if (hz == 0u)
    {
      return RCC_RESULT(OS_UNAVAILABLE);
    }

  *out_hz = (uint64_t)hz;
  return OS_RESULT_OK;
}

OS_CLOCK_PROVIDER(stm32h7_rcc, struct stm32h7_rcc_config,
                  rcc_enable, rcc_disable, rcc_get_rate_hz);
