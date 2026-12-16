/* Chip-wide shared STM32H7 HAL-First RCC peripheral & core clock provider */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <nuttx/spinlock.h>
#include <nuttx/typed/provider.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_gpio.h>
#include <arch/chip/stm32h7_rcc.h>
#include <arch/chip/stm32h7_uart_early.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stdint.h>
#include <stm32h7xx_ll_bus.h>

#define RCC_RESULT(c) ((os_result){ (c), OS_DOMAIN_PLATFORM, 0u, 0u })

static spinlock_t g_rcc_lock = SP_UNLOCKED;
static uint8_t g_rcc_refcount[STM32H7_LL_BUS_GROUP_COUNT][32u];
static uint32_t g_rcc_early_mask[STM32H7_LL_BUS_GROUP_COUNT];

/* Strict allowlist of device-owned peripheral clock gates per STM32H7 bus group.
 * Explicitly excludes all chip-wide infrastructure clocks (DMA1/2, D2SRAM1/2/3,
 * MDMA, GPIOA..GPIOK, BDMA, BKPRAM, SRDSRAM/SRAM4, SYSCFG, CRS, HSEM, VREF)
 * and all reserved/undefined register bits.
 */
static uint32_t rcc_allowed_periph_mask(uint32_t bus_group)
{
  uint32_t mask = 0u;

  switch (bus_group)
    {
      case STM32H7_LL_BUS_AHB1_GRP1:
#ifdef LL_AHB1_GRP1_PERIPH_ADC12
        mask |= LL_AHB1_GRP1_PERIPH_ADC12;
#endif
#ifdef LL_AHB1_GRP1_PERIPH_ETH1MAC
        mask |= LL_AHB1_GRP1_PERIPH_ETH1MAC;
#endif
#ifdef LL_AHB1_GRP1_PERIPH_ETH1TX
        mask |= LL_AHB1_GRP1_PERIPH_ETH1TX;
#endif
#ifdef LL_AHB1_GRP1_PERIPH_ETH1RX
        mask |= LL_AHB1_GRP1_PERIPH_ETH1RX;
#endif
#ifdef LL_AHB1_GRP1_PERIPH_USB1OTGHS
        mask |= LL_AHB1_GRP1_PERIPH_USB1OTGHS;
#endif
#ifdef LL_AHB1_GRP1_PERIPH_USB1OTGHSULPI
        mask |= LL_AHB1_GRP1_PERIPH_USB1OTGHSULPI;
#endif
#ifdef LL_AHB1_GRP1_PERIPH_USB2OTGHS
        mask |= LL_AHB1_GRP1_PERIPH_USB2OTGHS;
#endif
#ifdef LL_AHB1_GRP1_PERIPH_USB2OTGHSULPI
        mask |= LL_AHB1_GRP1_PERIPH_USB2OTGHSULPI;
#endif
        return mask;

      case STM32H7_LL_BUS_AHB2_GRP1:
#ifdef LL_AHB2_GRP1_PERIPH_RNG
        mask |= LL_AHB2_GRP1_PERIPH_RNG;
#endif
#ifdef LL_AHB2_GRP1_PERIPH_SDMMC2
        mask |= LL_AHB2_GRP1_PERIPH_SDMMC2;
#endif
        return mask;

      case STM32H7_LL_BUS_AHB3_GRP1:
#ifdef LL_AHB3_GRP1_PERIPH_DMA2D
        mask |= LL_AHB3_GRP1_PERIPH_DMA2D;
#endif
#ifdef LL_AHB3_GRP1_PERIPH_JPGDEC
        mask |= LL_AHB3_GRP1_PERIPH_JPGDEC;
#endif
#ifdef LL_AHB3_GRP1_PERIPH_FMC
        mask |= LL_AHB3_GRP1_PERIPH_FMC;
#endif
#ifdef LL_AHB3_GRP1_PERIPH_QSPI
        mask |= LL_AHB3_GRP1_PERIPH_QSPI;
#endif
#ifdef LL_AHB3_GRP1_PERIPH_OSPI1
        mask |= LL_AHB3_GRP1_PERIPH_OSPI1;
#endif
#ifdef LL_AHB3_GRP1_PERIPH_OSPI2
        mask |= LL_AHB3_GRP1_PERIPH_OSPI2;
#endif
#ifdef LL_AHB3_GRP1_PERIPH_OCTOSPIM
        mask |= LL_AHB3_GRP1_PERIPH_OCTOSPIM;
#endif
#ifdef LL_AHB3_GRP1_PERIPH_SDMMC1
        mask |= LL_AHB3_GRP1_PERIPH_SDMMC1;
#endif
        return mask;

      case STM32H7_LL_BUS_AHB4_GRP1:
#ifdef LL_AHB4_GRP1_PERIPH_CRC
        mask |= LL_AHB4_GRP1_PERIPH_CRC;
#endif
#ifdef LL_AHB4_GRP1_PERIPH_ADC3
        mask |= LL_AHB4_GRP1_PERIPH_ADC3;
#endif
        return mask;

      case STM32H7_LL_BUS_APB1_GRP1:
#ifdef LL_APB1_GRP1_PERIPH_TIM2
        mask |= LL_APB1_GRP1_PERIPH_TIM2;
#endif
#ifdef LL_APB1_GRP1_PERIPH_TIM3
        mask |= LL_APB1_GRP1_PERIPH_TIM3;
#endif
#ifdef LL_APB1_GRP1_PERIPH_TIM4
        mask |= LL_APB1_GRP1_PERIPH_TIM4;
#endif
#ifdef LL_APB1_GRP1_PERIPH_TIM5
        mask |= LL_APB1_GRP1_PERIPH_TIM5;
#endif
#ifdef LL_APB1_GRP1_PERIPH_TIM6
        mask |= LL_APB1_GRP1_PERIPH_TIM6;
#endif
#ifdef LL_APB1_GRP1_PERIPH_TIM7
        mask |= LL_APB1_GRP1_PERIPH_TIM7;
#endif
#ifdef LL_APB1_GRP1_PERIPH_TIM12
        mask |= LL_APB1_GRP1_PERIPH_TIM12;
#endif
#ifdef LL_APB1_GRP1_PERIPH_TIM13
        mask |= LL_APB1_GRP1_PERIPH_TIM13;
#endif
#ifdef LL_APB1_GRP1_PERIPH_TIM14
        mask |= LL_APB1_GRP1_PERIPH_TIM14;
#endif
#ifdef LL_APB1_GRP1_PERIPH_SPI2
        mask |= LL_APB1_GRP1_PERIPH_SPI2;
#endif
#ifdef LL_APB1_GRP1_PERIPH_SPI3
        mask |= LL_APB1_GRP1_PERIPH_SPI3;
#endif
#ifdef LL_APB1_GRP1_PERIPH_USART2
        mask |= LL_APB1_GRP1_PERIPH_USART2;
#endif
#ifdef LL_APB1_GRP1_PERIPH_USART3
        mask |= LL_APB1_GRP1_PERIPH_USART3;
#endif
#ifdef LL_APB1_GRP1_PERIPH_UART4
        mask |= LL_APB1_GRP1_PERIPH_UART4;
#endif
#ifdef LL_APB1_GRP1_PERIPH_UART5
        mask |= LL_APB1_GRP1_PERIPH_UART5;
#endif
#ifdef LL_APB1_GRP1_PERIPH_I2C1
        mask |= LL_APB1_GRP1_PERIPH_I2C1;
#endif
#ifdef LL_APB1_GRP1_PERIPH_I2C2
        mask |= LL_APB1_GRP1_PERIPH_I2C2;
#endif
#ifdef LL_APB1_GRP1_PERIPH_I2C3
        mask |= LL_APB1_GRP1_PERIPH_I2C3;
#endif
#ifdef LL_APB1_GRP1_PERIPH_I2C5
        mask |= LL_APB1_GRP1_PERIPH_I2C5;
#endif
#ifdef LL_APB1_GRP1_PERIPH_DAC12
        mask |= LL_APB1_GRP1_PERIPH_DAC12;
#endif
#ifdef LL_APB1_GRP1_PERIPH_UART7
        mask |= LL_APB1_GRP1_PERIPH_UART7;
#endif
#ifdef LL_APB1_GRP1_PERIPH_UART8
        mask |= LL_APB1_GRP1_PERIPH_UART8;
#endif
        return mask;

      case STM32H7_LL_BUS_APB1_GRP2:
#ifdef LL_APB1_GRP2_PERIPH_FDCAN
        mask |= LL_APB1_GRP2_PERIPH_FDCAN;
#endif
#ifdef LL_APB1_GRP2_PERIPH_TIM23
        mask |= LL_APB1_GRP2_PERIPH_TIM23;
#endif
#ifdef LL_APB1_GRP2_PERIPH_TIM24
        mask |= LL_APB1_GRP2_PERIPH_TIM24;
#endif
        return mask;

      case STM32H7_LL_BUS_APB2_GRP1:
#ifdef LL_APB2_GRP1_PERIPH_TIM1
        mask |= LL_APB2_GRP1_PERIPH_TIM1;
#endif
#ifdef LL_APB2_GRP1_PERIPH_TIM8
        mask |= LL_APB2_GRP1_PERIPH_TIM8;
#endif
#ifdef LL_APB2_GRP1_PERIPH_USART1
        mask |= LL_APB2_GRP1_PERIPH_USART1;
#endif
#ifdef LL_APB2_GRP1_PERIPH_USART6
        mask |= LL_APB2_GRP1_PERIPH_USART6;
#endif
#ifdef LL_APB2_GRP1_PERIPH_UART9
        mask |= LL_APB2_GRP1_PERIPH_UART9;
#endif
#ifdef LL_APB2_GRP1_PERIPH_USART10
        mask |= LL_APB2_GRP1_PERIPH_USART10;
#endif
#ifdef LL_APB2_GRP1_PERIPH_SPI1
        mask |= LL_APB2_GRP1_PERIPH_SPI1;
#endif
#ifdef LL_APB2_GRP1_PERIPH_SPI4
        mask |= LL_APB2_GRP1_PERIPH_SPI4;
#endif
#ifdef LL_APB2_GRP1_PERIPH_TIM15
        mask |= LL_APB2_GRP1_PERIPH_TIM15;
#endif
#ifdef LL_APB2_GRP1_PERIPH_TIM16
        mask |= LL_APB2_GRP1_PERIPH_TIM16;
#endif
#ifdef LL_APB2_GRP1_PERIPH_TIM17
        mask |= LL_APB2_GRP1_PERIPH_TIM17;
#endif
#ifdef LL_APB2_GRP1_PERIPH_SPI5
        mask |= LL_APB2_GRP1_PERIPH_SPI5;
#endif
        return mask;

      case STM32H7_LL_BUS_APB3_GRP1:
#ifdef LL_APB3_GRP1_PERIPH_LTDC
        mask |= LL_APB3_GRP1_PERIPH_LTDC;
#endif
#ifdef LL_APB3_GRP1_PERIPH_WWDG1
        mask |= LL_APB3_GRP1_PERIPH_WWDG1;
#endif
        return mask;

      case STM32H7_LL_BUS_APB4_GRP1:
#ifdef LL_APB4_GRP1_PERIPH_LPUART1
        mask |= LL_APB4_GRP1_PERIPH_LPUART1;
#endif
#ifdef LL_APB4_GRP1_PERIPH_SPI6
        mask |= LL_APB4_GRP1_PERIPH_SPI6;
#endif
#ifdef LL_APB4_GRP1_PERIPH_I2C4
        mask |= LL_APB4_GRP1_PERIPH_I2C4;
#endif
#ifdef LL_APB4_GRP1_PERIPH_RTCAPB
        mask |= LL_APB4_GRP1_PERIPH_RTCAPB;
#endif
        return mask;

      default:
        return 0u;
    }
}

static bool rcc_bus_valid(uint32_t bus_group, uint32_t periph_mask)
{
  uint32_t allowed;

  if (bus_group < (uint32_t)STM32H7_LL_BUS_AHB1_GRP1 ||
      bus_group >= STM32H7_LL_BUS_GROUP_COUNT ||
      periph_mask == 0u)
    {
      return false;
    }

  allowed = rcc_allowed_periph_mask(bus_group);
  return allowed != 0u && (periph_mask & ~allowed) == 0u;
}

static bool rcc_validate_config(const struct stm32h7_rcc_config *hw)
{
  return hw != NULL && rcc_bus_valid((uint32_t)hw->bus_group, hw->ll_bus_periph);
}

static uint32_t rcc_dec_mask_locked(uint8_t bus_group, uint32_t mask)
{
  uint32_t zero_mask = 0u;
  uint32_t rem;

  for (rem = mask; rem != 0u; rem &= rem - 1u)
    {
      uint32_t bit = (uint32_t)__builtin_ctz(rem);
      uint32_t bit_mask = UINT32_C(1) << bit;

      if (g_rcc_refcount[bus_group][bit] > 0u)
        {
          g_rcc_refcount[bus_group][bit]--;
          if (g_rcc_refcount[bus_group][bit] == 0u)
            {
              g_rcc_early_mask[bus_group] &= ~bit_mask;
              zero_mask |= bit_mask;
            }
        }
    }

  return zero_mask;
}

static uint32_t rcc_drain_early_uart_locked(uint8_t bus_group,
                                            uint32_t periph_mask,
                                            irqstate_t *flags)
{
  uint32_t pending_zero = 0u;
  uint32_t rem;

  for (rem = periph_mask; rem != 0u; rem &= rem - 1u)
    {
      uint32_t bit = (uint32_t)__builtin_ctz(rem);

      if (g_rcc_refcount[bus_group][bit] == 1u)
        {
          pending_zero |= UINT32_C(1) << bit;
        }
    }

  if (pending_zero == 0u ||
      !stm32h7_early_uart_uses_bus_clock(bus_group, pending_zero))
    {
      return 0u;
    }

  /* Pin pending_zero with a temporary +1 refcount across the unlocked
   * Stage-0 TC drain so no concurrent caller gates the APB clock mid-poll.
   */
  for (rem = pending_zero; rem != 0u; rem &= rem - 1u)
    {
      g_rcc_refcount[bus_group][(uint32_t)__builtin_ctz(rem)]++;
    }

  spin_unlock_irqrestore(&g_rcc_lock, *flags);
  stm32h7_early_uart_release_bus_clock(bus_group, pending_zero);
  *flags = spin_lock_irqsave(&g_rcc_lock);

  return rcc_dec_mask_locked(bus_group, pending_zero);
}

static os_result rcc_enable(const struct stm32h7_rcc_config *hw)
{
  uint32_t enable_mask = 0u;
  irqstate_t flags;
  uint8_t bus;
  uint32_t rem;

  if (hw == NULL || !rcc_bus_valid((uint32_t)hw->bus_group, hw->ll_bus_periph))
    {
      return RCC_RESULT(OS_INVALID_ARGUMENT);
    }

  bus = (uint8_t)hw->bus_group;
  flags = spin_lock_irqsave(&g_rcc_lock);
  for (rem = hw->ll_bus_periph; rem != 0u; rem &= rem - 1u)
    {
      if (g_rcc_refcount[bus][(uint32_t)__builtin_ctz(rem)] == UINT8_MAX)
        {
          spin_unlock_irqrestore(&g_rcc_lock, flags);
          return RCC_RESULT(OS_BUSY);
        }
    }

  for (rem = hw->ll_bus_periph; rem != 0u; rem &= rem - 1u)
    {
      uint32_t bit = (uint32_t)__builtin_ctz(rem);

      if (g_rcc_refcount[bus][bit] == 0u)
        {
          enable_mask |= UINT32_C(1) << bit;
        }
      g_rcc_refcount[bus][bit]++;
    }

  if (enable_mask != 0u &&
      !stm32h7_ll_bus_clock_control(bus, enable_mask, true, false))
    {
      for (rem = hw->ll_bus_periph; rem != 0u; rem &= rem - 1u)
        {
          g_rcc_refcount[bus][(uint32_t)__builtin_ctz(rem)]--;
        }
      spin_unlock_irqrestore(&g_rcc_lock, flags);
      return RCC_RESULT(OS_INVALID_ARGUMENT);
    }

  spin_unlock_irqrestore(&g_rcc_lock, flags);
  return OS_RESULT_OK;
}

static os_result rcc_disable(const struct stm32h7_rcc_config *hw)
{
  uint32_t disable_mask;
  uint32_t early_tx_port = 0u;
  uint32_t early_tx_pin_mask = 0u;
  bool release_early_pin = false;
  os_result res = OS_RESULT_OK;
  irqstate_t flags;
  uint8_t bus;

  if (hw == NULL || !rcc_bus_valid((uint32_t)hw->bus_group, hw->ll_bus_periph))
    {
      return RCC_RESULT(OS_INVALID_ARGUMENT);
    }

  bus = (uint8_t)hw->bus_group;
  flags = spin_lock_irqsave(&g_rcc_lock);
  disable_mask  = rcc_drain_early_uart_locked(bus, hw->ll_bus_periph, &flags);
  disable_mask |= rcc_dec_mask_locked(bus, hw->ll_bus_periph);

  if (disable_mask != 0u)
    {
      release_early_pin = stm32h7_early_uart_detach_bus_clock_locked(
          bus, disable_mask, &early_tx_port, &early_tx_pin_mask);
      if (!stm32h7_ll_bus_clock_control(bus, disable_mask, false, false))
        {
          res = RCC_RESULT(OS_INVALID_ARGUMENT);
        }
    }

  spin_unlock_irqrestore(&g_rcc_lock, flags);
  if (release_early_pin)
    {
      stm32h7_gpio_release_early_pin(early_tx_port, early_tx_pin_mask);
    }
  return res;
}

bool stm32h7_rcc_claim_early_clock(uint8_t bus_group,
                                   uint32_t ll_bus_periph)
{
  uint32_t new_early_mask;
  uint32_t reset_mask = 0u;
  irqstate_t flags;
  uint32_t rem;

  if (!rcc_bus_valid(bus_group, ll_bus_periph))
    {
      return false;
    }

  flags = spin_lock_irqsave(&g_rcc_lock);
  new_early_mask = ll_bus_periph & ~g_rcc_early_mask[bus_group];
  for (rem = new_early_mask; rem != 0u; rem &= rem - 1u)
    {
      if (g_rcc_refcount[bus_group][(uint32_t)__builtin_ctz(rem)] == UINT8_MAX)
        {
          spin_unlock_irqrestore(&g_rcc_lock, flags);
          return false;
        }
    }

  for (rem = new_early_mask; rem != 0u; rem &= rem - 1u)
    {
      uint32_t bit = (uint32_t)__builtin_ctz(rem);
      uint32_t bit_mask = UINT32_C(1) << bit;

      if (g_rcc_refcount[bus_group][bit] == 0u)
        {
          reset_mask |= bit_mask;
        }
      g_rcc_early_mask[bus_group] |= bit_mask;
      g_rcc_refcount[bus_group][bit]++;
    }

  /* Pulse peripheral reset strictly on bits transitioning 0 -> 1 so an
   * already-active shared peripheral clock is never reset beneath its owner.
   */
  if (reset_mask != 0u &&
      !stm32h7_ll_bus_clock_control(bus_group, reset_mask, true, true))
    {
      for (rem = new_early_mask; rem != 0u; rem &= rem - 1u)
        {
          uint32_t bit = (uint32_t)__builtin_ctz(rem);

          g_rcc_early_mask[bus_group] &= ~(UINT32_C(1) << bit);
          g_rcc_refcount[bus_group][bit]--;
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
  uint32_t owned_mask;
  uint32_t gate_off_mask;
  irqstate_t flags;

  if (!rcc_bus_valid(bus_group, ll_bus_periph))
    {
      return;
    }

  flags = spin_lock_irqsave(&g_rcc_lock);
  owned_mask = ll_bus_periph & g_rcc_early_mask[bus_group];
  if (owned_mask != 0u)
    {
      g_rcc_early_mask[bus_group] &= ~owned_mask;
      gate_off_mask = rcc_dec_mask_locked(bus_group, owned_mask);
      if (gate_off_mask != 0u)
        {
          (void)stm32h7_ll_bus_clock_control(bus_group, gate_off_mask,
                                             false, false);
        }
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
      switch (hw->bus_group)
        {
          case STM32H7_LL_BUS_AHB1_GRP1:
          case STM32H7_LL_BUS_AHB2_GRP1:
          case STM32H7_LL_BUS_AHB3_GRP1:
          case STM32H7_LL_BUS_AHB4_GRP1:
            hz = HAL_RCC_GetHCLKFreq();
            break;
          case STM32H7_LL_BUS_APB1_GRP1:
          case STM32H7_LL_BUS_APB1_GRP2:
            hz = HAL_RCC_GetPCLK1Freq();
            break;
          case STM32H7_LL_BUS_APB2_GRP1:
            hz = HAL_RCC_GetPCLK2Freq();
            break;
          case STM32H7_LL_BUS_APB3_GRP1:
            hz = stm32h7_pclk3_hz();
            break;
          case STM32H7_LL_BUS_APB4_GRP1:
            hz = stm32h7_pclk4_hz();
            break;
          default:
            return RCC_RESULT(OS_INVALID_ARGUMENT);
        }
    }

  if (hz == 0u)
    {
      return RCC_RESULT(OS_UNAVAILABLE);
    }

  *out_hz = (uint64_t)hz;
  return OS_RESULT_OK;
}

OS_CLOCK_PROVIDER_VALIDATE(stm32h7_rcc, struct stm32h7_rcc_config,
                           rcc_enable, rcc_disable, rcc_get_rate_hz,
                           rcc_validate_config);
