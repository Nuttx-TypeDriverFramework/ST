/* STM32H743 silicon-specific power supply (LDO/Bypass), Flash latency & peripheral clock hooks */
#include <nuttx/config.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_pwr.h>

#ifndef STM32H743xx
#  error "stm32h743_clock.c requires STM32H743xx"
#endif

/* STM32H743 has NO internal SMPS; commit PWR_LDO_SUPPLY or
 * PWR_EXTERNAL_SOURCE_SUPPLY (from Flash .rodata g_stm32h7_clock_config)
 * before .bss/.data init because Run* mode forbids SRAM stack writes prior
 * to SCUEN lock.
 */
__attribute__((optimize("O2"), no_instrument_function))
void stm32h7_variant_supply_init(void)
{
  uint32_t timeout = 0x100000u;
  uint32_t supply = LL_PWR_LDO_SUPPLY;

#ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
  if (g_stm32h7_clock_config.supply_mode == STM32H7_SUPPLY_EXTERNAL_BYPASS)
    {
      supply = LL_PWR_EXTERNAL_SOURCE_SUPPLY;
    }
  else if (g_stm32h7_clock_config.supply_mode != STM32H7_SUPPLY_LDO)
    {
      for (;;)
        {
          __NOP();
        }
    }
#endif

  if (__HAL_PWR_GET_FLAG(PWR_FLAG_SCUEN) != 0u)
    {
      LL_PWR_ConfigSupply(supply);
    }
  else if (LL_PWR_GetSupply() != supply)
    {
      for (;;)
        {
          __NOP();
        }
    }

  while (LL_PWR_IsActiveFlag_ACTVOS() == 0u)
    {
      if (--timeout == 0u)
        {
          for (;;)
            {
              __NOP();
            }
        }
    }
}

/* RM0433 Table 17: STM32H743 Flash latency (WS) & WRHIGHFREQ vs AXI HCLK & VOS */
static void h743_compute_flash_timing(uint32_t vos_scale,
                                      uint32_t hclk_hz,
                                      uint32_t *out_latency,
                                      uint32_t *out_delay)
{
  if (vos_scale == PWR_REGULATOR_VOLTAGE_SCALE0 ||
      vos_scale == PWR_REGULATOR_VOLTAGE_SCALE1)
    {
      if (hclk_hz <= 70000000u)
        {
          *out_latency = FLASH_LATENCY_0;
          *out_delay   = FLASH_PROGRAMMING_DELAY_0;
        }
      else if (hclk_hz <= 140000000u)
        {
          *out_latency = FLASH_LATENCY_1;
          *out_delay   = FLASH_PROGRAMMING_DELAY_1;
        }
      else if (hclk_hz <= 185000000u)
        {
          *out_latency = FLASH_LATENCY_2;
          *out_delay   = FLASH_PROGRAMMING_DELAY_1;
        }
      else if (hclk_hz <= 210000000u)
        {
          *out_latency = FLASH_LATENCY_2;
          *out_delay   = FLASH_PROGRAMMING_DELAY_2;
        }
      else if (hclk_hz <= 225000000u)
        {
          *out_latency = FLASH_LATENCY_3;
          *out_delay   = FLASH_PROGRAMMING_DELAY_2;
        }
      else
        {
          *out_latency = FLASH_LATENCY_4;
          *out_delay   = FLASH_PROGRAMMING_DELAY_2;
        }
    }
  else if (vos_scale == PWR_REGULATOR_VOLTAGE_SCALE2)
    {
      if (hclk_hz <= 55000000u)
        {
          *out_latency = FLASH_LATENCY_0;
          *out_delay   = FLASH_PROGRAMMING_DELAY_0;
        }
      else if (hclk_hz <= 110000000u)
        {
          *out_latency = FLASH_LATENCY_1;
          *out_delay   = FLASH_PROGRAMMING_DELAY_1;
        }
      else if (hclk_hz <= 165000000u)
        {
          *out_latency = FLASH_LATENCY_2;
          *out_delay   = FLASH_PROGRAMMING_DELAY_1;
        }
      else
        {
          *out_latency = FLASH_LATENCY_3;
          *out_delay   = FLASH_PROGRAMMING_DELAY_2;
        }
    }
  else
    {
      if (hclk_hz <= 45000000u)
        {
          *out_latency = FLASH_LATENCY_0;
          *out_delay   = FLASH_PROGRAMMING_DELAY_0;
        }
      else if (hclk_hz <= 90000000u)
        {
          *out_latency = FLASH_LATENCY_1;
          *out_delay   = FLASH_PROGRAMMING_DELAY_1;
        }
      else if (hclk_hz <= 135000000u)
        {
          *out_latency = FLASH_LATENCY_2;
          *out_delay   = FLASH_PROGRAMMING_DELAY_1;
        }
      else if (hclk_hz <= 180000000u)
        {
          *out_latency = FLASH_LATENCY_3;
          *out_delay   = FLASH_PROGRAMMING_DELAY_2;
        }
      else
        {
          *out_latency = FLASH_LATENCY_4;
          *out_delay   = FLASH_PROGRAMMING_DELAY_2;
        }
    }
}

static bool h743_configure_periph_mux(const stm32h7_clock_config_t *cfg,
                                      bool use_pll1,
                                      RCC_PeriphCLKInitTypeDef *periph_init)
{
  periph_init->Usart16ClockSelection =
      (cfg->mux_flags & STM32H7_CLOCK_MUX_USART16910_HSI) != 0u ?
          RCC_USART16CLKSOURCE_HSI :
          RCC_USART16CLKSOURCE_D2PCLK2;

  periph_init->PeriphClockSelection |= RCC_PERIPHCLK_QSPI;
  switch (cfg->ospi_source)
    {
      case STM32H7_OSPI_CLK_D1HCLK:
        periph_init->QspiClockSelection = RCC_QSPICLKSOURCE_D1HCLK;
        break;
      case STM32H7_OSPI_CLK_PLL1Q:
        if (!use_pll1)
          {
            return false;
          }

        periph_init->QspiClockSelection = RCC_QSPICLKSOURCE_PLL;
        break;
      case STM32H7_OSPI_CLK_PLL2R:
        periph_init->QspiClockSelection = RCC_QSPICLKSOURCE_PLL2;
        break;
      case STM32H7_OSPI_CLK_CLKP:
        periph_init->PeriphClockSelection |= RCC_PERIPHCLK_CKPER;
        periph_init->CkperClockSelection = RCC_CLKPSOURCE_HSI;
        periph_init->QspiClockSelection = RCC_QSPICLKSOURCE_CLKP;
        break;
      default:
        return false;
    }

  periph_init->PeriphClockSelection |= RCC_PERIPHCLK_I2C123;
  switch (cfg->i2c1235_source)
    {
      case STM32H7_I2C1235_CLK_D2PCLK1:
        periph_init->I2c123ClockSelection = RCC_I2C123CLKSOURCE_D2PCLK1;
        break;
      case STM32H7_I2C1235_CLK_PLL3R:
        periph_init->I2c123ClockSelection = RCC_I2C123CLKSOURCE_PLL3;
        break;
      case STM32H7_I2C1235_CLK_HSI:
        periph_init->I2c123ClockSelection = RCC_I2C123CLKSOURCE_HSI;
        break;
      case STM32H7_I2C1235_CLK_CSI:
        periph_init->I2c123ClockSelection = RCC_I2C123CLKSOURCE_CSI;
        break;
      default:
        return false;
    }

  return true;
}

const stm32h7_clock_variant_ops_t g_stm32h7_clock_variant_ops =
{
  .spi456_max_hz        = 120000000u, /* DS12110: SPI4/5 & SPI6 <= 120 MHz */
  .crs_usb_sync_source  = RCC_CRS_SYNC_SOURCE_USB2,
  .compute_flash_timing = h743_compute_flash_timing,
  .configure_periph_mux = h743_configure_periph_mux,
};
