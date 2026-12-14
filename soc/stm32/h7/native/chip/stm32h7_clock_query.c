/* STM32H7 peripheral/bus clock query & shared PLL3R reconfiguration */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_variant.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>
#include <stm32h7_dwt_wait.h>
#include <stm32h7xx_ll_rcc.h>

#include "stm32h7_boot_internal.h"

#define CLKQ_RES(c)              ((os_result){ (c), OS_DOMAIN_PLATFORM, 0u, 0u })
#define STM32H7_PLL3_MAX_R       128u
#define STM32H7_PLL3_TIMEOUT_MS  100u

typedef enum stm32h7_pll_out
{
  PLL_OUT_P = 0u,
  PLL_OUT_Q = 1u,
  PLL_OUT_R = 2u
} stm32h7_pll_out;

static bool g_stm32h7_pll3_configured;
static volatile bool g_pll3r_busy;

void stm32h7_clock_mark_pll3_configured(bool configured)
{
  irqstate_t flags = up_irq_save();

  g_stm32h7_pll3_configured = configured;
  up_irq_restore(flags);
}

bool stm32h7_clock_is_pll3_configured(void)
{
  irqstate_t flags = up_irq_save();
  bool configured = g_stm32h7_pll3_configured;

  up_irq_restore(flags);
  return configured;
}

static uint32_t hal_osc_hz(uint32_t rdy_flag, uint32_t nominal_hz)
{
  return __HAL_RCC_GET_FLAG(rdy_flag) != 0u ? nominal_hz : 0u;
}

static uint32_t hal_hsi_ker_hz(void)
{
  stm32h7_dwt_wait_t wait;

  if (__HAL_RCC_GET_FLAG(RCC_FLAG_HSIRDY) == 0u)
    {
      return 0u;
    }

  if (__HAL_RCC_GET_FLAG(RCC_FLAG_HSIDIV) == 0u)
    {
      stm32h7_dwt_wait_begin(&wait, stm32h7_variant_core_clock_hz(),
                             UINT32_C(100), UINT32_C(1000));
      while (__HAL_RCC_GET_FLAG(RCC_FLAG_HSIRDY) != 0u &&
             __HAL_RCC_GET_FLAG(RCC_FLAG_HSIDIV) == 0u)
        {
          if (stm32h7_dwt_wait_expired(&wait))
            {
              break;
            }
        }

      if (__HAL_RCC_GET_FLAG(RCC_FLAG_HSIRDY) == 0u ||
          __HAL_RCC_GET_FLAG(RCC_FLAG_HSIDIV) == 0u)
        {
          return 0u;
        }
    }

  return (uint32_t)(HSI_VALUE >>
                    (__HAL_RCC_GET_HSI_DIVIDER() >> RCC_CR_HSIDIV_Pos));
}

static uint32_t hal_pll1q_hz(void)
{
  PLL1_ClocksTypeDef pll1;

  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PLLRDY) == 0u || !LL_RCC_PLL1Q_IsEnabled())
    {
      return 0u;
    }

  HAL_RCCEx_GetPLL1ClockFreq(&pll1);
  return pll1.PLL1_Q_Frequency;
}

static uint32_t hal_pll2_out_hz(stm32h7_pll_out out)
{
  PLL2_ClocksTypeDef pll2;
  bool enabled;

  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PLL2RDY) == 0u)
    {
      return 0u;
    }

  enabled = (out == PLL_OUT_P) ? (LL_RCC_PLL2P_IsEnabled() != 0u) :
            (out == PLL_OUT_Q) ? (LL_RCC_PLL2Q_IsEnabled() != 0u) :
                                 (LL_RCC_PLL2R_IsEnabled() != 0u);
  if (!enabled)
    {
      return 0u;
    }

  HAL_RCCEx_GetPLL2ClockFreq(&pll2);
  return (out == PLL_OUT_P) ? pll2.PLL2_P_Frequency :
         (out == PLL_OUT_Q) ? pll2.PLL2_Q_Frequency :
                              pll2.PLL2_R_Frequency;
}

static uint32_t hal_pll3_out_hz(stm32h7_pll_out out)
{
  PLL3_ClocksTypeDef pll3;
  bool enabled;

  if (__HAL_RCC_GET_FLAG(RCC_FLAG_PLL3RDY) == 0u)
    {
      return 0u;
    }

  enabled = (out == PLL_OUT_P) ? (LL_RCC_PLL3P_IsEnabled() != 0u) :
            (out == PLL_OUT_Q) ? (LL_RCC_PLL3Q_IsEnabled() != 0u) :
                                 (LL_RCC_PLL3R_IsEnabled() != 0u);
  if (!enabled)
    {
      return 0u;
    }

  HAL_RCCEx_GetPLL3ClockFreq(&pll3);
  return (out == PLL_OUT_P) ? pll3.PLL3_P_Frequency :
         (out == PLL_OUT_Q) ? pll3.PLL3_Q_Frequency :
                              pll3.PLL3_R_Frequency;
}

static uint32_t hal_clkp_hz(void)
{
  switch (__HAL_RCC_GET_CLKP_SOURCE())
    {
      case RCC_CLKPSOURCE_HSI: return hal_hsi_ker_hz();
      case RCC_CLKPSOURCE_CSI: return hal_osc_hz(RCC_FLAG_CSIRDY, (uint32_t)CSI_VALUE);
      case RCC_CLKPSOURCE_HSE: return hal_osc_hz(RCC_FLAG_HSERDY, (uint32_t)HSE_VALUE);
      default:                 return 0u;
    }
}

static uint32_t resolve_6src_mux(uint32_t sel, uint32_t pclk_hz,
                                 uint32_t pclk_src, uint32_t pll2_src,
                                 uint32_t pll3_src, uint32_t hsi_src,
                                 uint32_t csi_src, uint32_t alt_src,
                                 uint32_t alt_rdy_flag, uint32_t alt_hz)
{
  if (sel == pclk_src) { return pclk_hz; }
  if (sel == pll2_src) { return hal_pll2_out_hz(PLL_OUT_Q); }
  if (sel == pll3_src) { return hal_pll3_out_hz(PLL_OUT_Q); }
  if (sel == hsi_src)  { return hal_hsi_ker_hz(); }
  if (sel == csi_src)  { return hal_osc_hz(RCC_FLAG_CSIRDY, (uint32_t)CSI_VALUE); }
  if (sel == alt_src)  { return hal_osc_hz(alt_rdy_flag, alt_hz); }
  return 0u;
}

static uint32_t resolve_xspi_fmc_mux(uint32_t sel, uint32_t hclk_src,
                                     uint32_t pll1_src, uint32_t pll2_src,
                                     uint32_t clkp_src)
{
  if (sel == hclk_src) { return HAL_RCC_GetHCLKFreq(); }
  if (sel == pll1_src) { return hal_pll1q_hz(); }
  if (sel == pll2_src) { return hal_pll2_out_hz(PLL_OUT_R); }
  if (sel == clkp_src) { return hal_clkp_hz(); }
  return 0u;
}

static uint32_t resolve_i2c_mux(uint32_t sel, uint32_t pclk_hz,
                                uint32_t pclk_src, uint32_t pll3_src,
                                uint32_t hsi_src, uint32_t csi_src)
{
  if (sel == pclk_src) { return pclk_hz; }
  if (sel == pll3_src) { return hal_pll3_out_hz(PLL_OUT_R); }
  if (sel == hsi_src)  { return hal_hsi_ker_hz(); }
  if (sel == csi_src)  { return hal_osc_hz(RCC_FLAG_CSIRDY, (uint32_t)CSI_VALUE); }
  return 0u;
}

static uint32_t resolve_optional_periph_hz(uint64_t hal_periph_clk, bool *handled)
{
  *handled = true;

  if (hal_periph_clk == RCC_PERIPHCLK_SDMMC)
    {
#ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
      if (g_stm32h7_clock_config.sdmmc_source == STM32H7_SDMMC_CLK_NONE)
        {
          return 0u;
        }
#endif
      switch (__HAL_RCC_GET_SDMMC_SOURCE())
        {
          case RCC_SDMMCCLKSOURCE_PLL:  return hal_pll1q_hz();
          case RCC_SDMMCCLKSOURCE_PLL2: return hal_pll2_out_hz(PLL_OUT_R);
          default:                      return 0u;
        }
    }

  if (hal_periph_clk == RCC_PERIPHCLK_USB)
    {
#ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
      if (g_stm32h7_clock_config.usb_source == STM32H7_USB_CLK_NONE)
        {
          return 0u;
        }
#endif
      switch (__HAL_RCC_GET_USB_SOURCE())
        {
          case RCC_USBCLKSOURCE_HSI48:
            return hal_osc_hz(RCC_FLAG_HSI48RDY, (uint32_t)HSI48_VALUE);
          case RCC_USBCLKSOURCE_PLL3:
            return hal_pll3_out_hz(PLL_OUT_Q);
          case RCC_USBCLKSOURCE_PLL:
            return hal_pll1q_hz();
          default:
            return 0u;
        }
    }

  if (hal_periph_clk == RCC_PERIPHCLK_RNG)
    {
#ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
      if (g_stm32h7_clock_config.rng_source == STM32H7_RNG_CLK_NONE)
        {
          return 0u;
        }
#endif
      switch (__HAL_RCC_GET_RNG_SOURCE())
        {
          case RCC_RNGCLKSOURCE_HSI48:
            return hal_osc_hz(RCC_FLAG_HSI48RDY, (uint32_t)HSI48_VALUE);
          case RCC_RNGCLKSOURCE_PLL:
            return hal_pll1q_hz();
          case RCC_RNGCLKSOURCE_LSE:
            return hal_osc_hz(RCC_FLAG_LSERDY, (uint32_t)LSE_VALUE);
          case RCC_RNGCLKSOURCE_LSI:
            return hal_osc_hz(RCC_FLAG_LSIRDY, (uint32_t)LSI_VALUE);
          default:
            return 0u;
        }
    }

  if (hal_periph_clk == RCC_PERIPHCLK_ADC)
    {
#ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
      if (g_stm32h7_clock_config.adc_source == STM32H7_ADC_CLK_NONE)
        {
          return 0u;
        }
#endif
      switch (__HAL_RCC_GET_ADC_SOURCE())
        {
          case RCC_ADCCLKSOURCE_PLL2: return hal_pll2_out_hz(PLL_OUT_P);
          case RCC_ADCCLKSOURCE_PLL3: return hal_pll3_out_hz(PLL_OUT_R);
          case RCC_ADCCLKSOURCE_CLKP: return hal_clkp_hz();
          default:                    return 0u;
        }
    }

  if (hal_periph_clk == RCC_PERIPHCLK_FDCAN)
    {
#ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
      if (g_stm32h7_clock_config.fdcan_source == STM32H7_FDCAN_CLK_NONE)
        {
          return 0u;
        }
#endif
      switch (__HAL_RCC_GET_FDCAN_SOURCE())
        {
          case RCC_FDCANCLKSOURCE_HSE:
            return hal_osc_hz(RCC_FLAG_HSERDY, (uint32_t)HSE_VALUE);
          case RCC_FDCANCLKSOURCE_PLL:
            return hal_pll1q_hz();
          case RCC_FDCANCLKSOURCE_PLL2:
            return hal_pll2_out_hz(PLL_OUT_Q);
          default:
            return 0u;
        }
    }

  *handled = false;
  return 0u;
}

static uint32_t resolve_serial_periph_hz(uint64_t hal_periph_clk, bool *handled)
{
  *handled = true;

  if (hal_periph_clk == RCC_PERIPHCLK_USART16)
    {
      return resolve_6src_mux(__HAL_RCC_GET_USART1_SOURCE(),
                              HAL_RCC_GetPCLK2Freq(),
                              RCC_USART16CLKSOURCE_D2PCLK2,
                              RCC_USART16CLKSOURCE_PLL2,
                              RCC_USART16CLKSOURCE_PLL3,
                              RCC_USART16CLKSOURCE_HSI,
                              RCC_USART16CLKSOURCE_CSI,
                              RCC_USART16CLKSOURCE_LSE,
                              RCC_FLAG_LSERDY, (uint32_t)LSE_VALUE);
    }

  if (hal_periph_clk == RCC_PERIPHCLK_USART234578)
    {
      return resolve_6src_mux(__HAL_RCC_GET_USART2_SOURCE(),
                              HAL_RCC_GetPCLK1Freq(),
                              RCC_USART234578CLKSOURCE_D2PCLK1,
                              RCC_USART234578CLKSOURCE_PLL2,
                              RCC_USART234578CLKSOURCE_PLL3,
                              RCC_USART234578CLKSOURCE_HSI,
                              RCC_USART234578CLKSOURCE_CSI,
                              RCC_USART234578CLKSOURCE_LSE,
                              RCC_FLAG_LSERDY, (uint32_t)LSE_VALUE);
    }

  if (hal_periph_clk == RCC_PERIPHCLK_LPUART1)
    {
      return resolve_6src_mux(__HAL_RCC_GET_LPUART1_SOURCE(),
                              HAL_RCCEx_GetD3PCLK1Freq(),
                              RCC_LPUART1CLKSOURCE_D3PCLK1,
                              RCC_LPUART1CLKSOURCE_PLL2,
                              RCC_LPUART1CLKSOURCE_PLL3,
                              RCC_LPUART1CLKSOURCE_HSI,
                              RCC_LPUART1CLKSOURCE_CSI,
                              RCC_LPUART1CLKSOURCE_LSE,
                              RCC_FLAG_LSERDY, (uint32_t)LSE_VALUE);
    }

  if (hal_periph_clk == RCC_PERIPHCLK_SPI123)
    {
      switch (__HAL_RCC_GET_SPI123_SOURCE())
        {
          case RCC_SPI123CLKSOURCE_PLL:  return hal_pll1q_hz();
          case RCC_SPI123CLKSOURCE_PLL2: return hal_pll2_out_hz(PLL_OUT_P);
          case RCC_SPI123CLKSOURCE_PLL3: return hal_pll3_out_hz(PLL_OUT_P);
          case RCC_SPI123CLKSOURCE_CLKP: return hal_clkp_hz();
          default:                       return 0u;
        }
    }

  /* Bypass upstream ST HAL bug in HAL_RCCEx_GetPeriphCLKFreq where
   * RCC_SPI45CLKSOURCE_D2PCLK2 mistakenly queries HAL_RCC_GetPCLK1Freq().
   */
  if (hal_periph_clk == RCC_PERIPHCLK_SPI45)
    {
      return resolve_6src_mux(__HAL_RCC_GET_SPI45_SOURCE(),
                              HAL_RCC_GetPCLK2Freq(),
                              RCC_SPI45CLKSOURCE_D2PCLK2,
                              RCC_SPI45CLKSOURCE_PLL2,
                              RCC_SPI45CLKSOURCE_PLL3,
                              RCC_SPI45CLKSOURCE_HSI,
                              RCC_SPI45CLKSOURCE_CSI,
                              RCC_SPI45CLKSOURCE_HSE,
                              RCC_FLAG_HSERDY, (uint32_t)HSE_VALUE);
    }

  if (hal_periph_clk == RCC_PERIPHCLK_SPI6)
    {
      return resolve_6src_mux(__HAL_RCC_GET_SPI6_SOURCE(),
                              HAL_RCCEx_GetD3PCLK1Freq(),
                              RCC_SPI6CLKSOURCE_D3PCLK1,
                              RCC_SPI6CLKSOURCE_PLL2,
                              RCC_SPI6CLKSOURCE_PLL3,
                              RCC_SPI6CLKSOURCE_HSI,
                              RCC_SPI6CLKSOURCE_CSI,
                              RCC_SPI6CLKSOURCE_HSE,
                              RCC_FLAG_HSERDY, (uint32_t)HSE_VALUE);
    }

  *handled = false;
  return 0u;
}

uint32_t stm32h7_periph_clock_hz(uint64_t hal_periph_clk)
{
  bool handled = false;
  uint32_t hz = resolve_serial_periph_hz(hal_periph_clk, &handled);

  if (handled)
    {
      return hz;
    }

  if (hal_periph_clk == RCC_PERIPHCLK_FMC)
    {
      return resolve_xspi_fmc_mux(__HAL_RCC_GET_FMC_SOURCE(),
                                  RCC_FMCCLKSOURCE_D1HCLK,
                                  RCC_FMCCLKSOURCE_PLL,
                                  RCC_FMCCLKSOURCE_PLL2,
                                  RCC_FMCCLKSOURCE_CLKP);
    }

#ifdef RCC_PERIPHCLK_OSPI
  if (hal_periph_clk == RCC_PERIPHCLK_OSPI)
    {
      return resolve_xspi_fmc_mux(__HAL_RCC_GET_OSPI_SOURCE(),
                                  RCC_OSPICLKSOURCE_D1HCLK,
                                  RCC_OSPICLKSOURCE_PLL,
                                  RCC_OSPICLKSOURCE_PLL2,
                                  RCC_OSPICLKSOURCE_CLKP);
    }
#endif

#ifdef RCC_PERIPHCLK_QSPI
  if (hal_periph_clk == RCC_PERIPHCLK_QSPI)
    {
      return resolve_xspi_fmc_mux(__HAL_RCC_GET_QSPI_SOURCE(),
                                  RCC_QSPICLKSOURCE_D1HCLK,
                                  RCC_QSPICLKSOURCE_PLL,
                                  RCC_QSPICLKSOURCE_PLL2,
                                  RCC_QSPICLKSOURCE_CLKP);
    }
#endif

#ifdef RCC_PERIPHCLK_LTDC
  if (hal_periph_clk == RCC_PERIPHCLK_LTDC)
    {
      return hal_pll3_out_hz(PLL_OUT_R);
    }
#endif

  if (hal_periph_clk == RCC_PERIPHCLK_I2C123)
    {
      return resolve_i2c_mux(__HAL_RCC_GET_I2C1_SOURCE(),
                             HAL_RCC_GetPCLK1Freq(),
                             RCC_I2C123CLKSOURCE_D2PCLK1,
                             RCC_I2C123CLKSOURCE_PLL3,
                             RCC_I2C123CLKSOURCE_HSI,
                             RCC_I2C123CLKSOURCE_CSI);
    }

  if (hal_periph_clk == RCC_PERIPHCLK_I2C4)
    {
      return resolve_i2c_mux(__HAL_RCC_GET_I2C4_SOURCE(),
                             HAL_RCCEx_GetD3PCLK1Freq(),
                             RCC_I2C4CLKSOURCE_D3PCLK1,
                             RCC_I2C4CLKSOURCE_PLL3,
                             RCC_I2C4CLKSOURCE_HSI,
                             RCC_I2C4CLKSOURCE_CSI);
    }

  hz = resolve_optional_periph_hz(hal_periph_clk, &handled);
  if (handled)
    {
      return hz;
    }

  return HAL_RCCEx_GetPeriphCLKFreq(hal_periph_clk);
}

uint32_t stm32h7_pclk3_hz(void)
{
  return HAL_RCCEx_GetD1PCLK1Freq();
}

uint32_t stm32h7_pclk4_hz(void)
{
  return HAL_RCCEx_GetD3PCLK1Freq();
}

static uint32_t tim_clock_from_apb(uint32_t pclk, uint32_t ppre,
                                   uint32_t div1, uint32_t div2, uint32_t div4)
{
  if (LL_RCC_GetTIMPrescaler() == LL_RCC_TIM_PRESCALER_FOUR_TIMES)
    {
      if (ppre == div1 || ppre == div2 || ppre == div4)
        {
          return HAL_RCC_GetHCLKFreq();
        }

      return pclk * 4u;
    }

  return ppre == div1 ? pclk : (pclk * 2u);
}

uint32_t stm32h7_tim_clock_hz(uint8_t apb_bus)
{
  if (apb_bus == 1u)
    {
      return tim_clock_from_apb(HAL_RCC_GetPCLK1Freq(),
                                LL_RCC_GetAPB1Prescaler(),
                                LL_RCC_APB1_DIV_1,
                                LL_RCC_APB1_DIV_2,
                                LL_RCC_APB1_DIV_4);
    }

  if (apb_bus == 2u)
    {
      return tim_clock_from_apb(HAL_RCC_GetPCLK2Freq(),
                                LL_RCC_GetAPB2Prescaler(),
                                LL_RCC_APB2_DIV_1,
                                LL_RCC_APB2_DIV_2,
                                LL_RCC_APB2_DIV_4);
    }

  return 0u;
}

uint32_t stm32h7_adc_clock_hz(void)
{
  return stm32h7_periph_clock_hz(RCC_PERIPHCLK_ADC);
}

uint32_t stm32h7_fdcan_clock_hz(void)
{
  return stm32h7_periph_clock_hz(RCC_PERIPHCLK_FDCAN);
}

static bool pll3r_has_shared_consumer(void)
{
  if (LL_RCC_PLL3P_IsEnabled() != 0u || LL_RCC_PLL3Q_IsEnabled() != 0u)
    {
      return true;
    }

  if (__HAL_RCC_GET_I2C1_SOURCE() == RCC_I2C123CLKSOURCE_PLL3 ||
      __HAL_RCC_GET_I2C4_SOURCE() == RCC_I2C4CLKSOURCE_PLL3 ||
      __HAL_RCC_GET_ADC_SOURCE() == RCC_ADCCLKSOURCE_PLL3)
    {
      return true;
    }

#ifdef RCC_LPTIM1CLKSOURCE_PLL3
  if (__HAL_RCC_GET_LPTIM1_SOURCE() == RCC_LPTIM1CLKSOURCE_PLL3)
    {
      return true;
    }
#endif
#ifdef RCC_LPTIM2CLKSOURCE_PLL3
  if (__HAL_RCC_GET_LPTIM2_SOURCE() == RCC_LPTIM2CLKSOURCE_PLL3)
    {
      return true;
    }
#endif
#ifdef RCC_LPTIM345CLKSOURCE_PLL3
  if (__HAL_RCC_GET_LPTIM345_SOURCE() == RCC_LPTIM345CLKSOURCE_PLL3)
    {
      return true;
    }
#elif defined(RCC_LPTIM3CLKSOURCE_PLL3)
  if (__HAL_RCC_GET_LPTIM3_SOURCE() == RCC_LPTIM3CLKSOURCE_PLL3)
    {
      return true;
    }
#endif
#ifdef RCC_SPDIFRXCLKSOURCE_PLL3
  if (__HAL_RCC_GET_SPDIFRX_SOURCE() == RCC_SPDIFRXCLKSOURCE_PLL3)
    {
      return true;
    }
#endif

  return false;
}

static bool wait_pll3_ready_ms(bool expect_ready, uint32_t timeout_ms)
{
  uint32_t start_ms = HAL_GetTick();

  while ((LL_RCC_PLL3_IsReady() != 0u) != expect_ready)
    {
      if ((uint32_t)(HAL_GetTick() - start_ms) >= timeout_ms)
        {
          return (LL_RCC_PLL3_IsReady() != 0u) == expect_ready;
        }
    }

  return true;
}

os_result stm32h7_pll3r_reconfigure(uint8_t target_r)
{
  irqstate_t flags;
  os_result res = OS_RESULT_OK;
  uint32_t saved_r;
  bool saved_r_en;
  bool saved_pll3_on;

  if (target_r < 1u || target_r > STM32H7_PLL3_MAX_R)
    {
      return CLKQ_RES(OS_INVALID_ARGUMENT);
    }

  flags = up_irq_save();
  if (g_pll3r_busy)
    {
      up_irq_restore(flags);
      return CLKQ_RES(OS_BUSY);
    }

  g_pll3r_busy = true;
  up_irq_restore(flags);

  /* Reject reset-state unconfigured PLL3 (DIVM3 defaults to 32, not 0!) */
  if (!stm32h7_clock_is_pll3_configured() || LL_RCC_PLL3_GetM() == 0u)
    {
      res = CLKQ_RES(OS_CONFIG_CONFLICT);
      goto out_release;
    }

  if (LL_RCC_PLL3_IsReady() != 0u &&
      LL_RCC_PLL3R_IsEnabled() != 0u &&
      LL_RCC_PLL3_GetR() == (uint32_t)target_r)
    {
      goto out_release;
    }

  if (pll3r_has_shared_consumer())
    {
      res = CLKQ_RES(OS_CONFIG_CONFLICT);
      goto out_release;
    }

  saved_r       = LL_RCC_PLL3_GetR();
  saved_r_en    = (LL_RCC_PLL3R_IsEnabled() != 0u);
  saved_pll3_on = (LL_RCC_PLL3_IsReady() != 0u);

  /* RM0433/RM0468: PLL3DIVR & PLLCFGR.DIVR3EN require PLL3 disabled */
  flags = up_irq_save();
  LL_RCC_PLL3_Disable();
  up_irq_restore(flags);

  if (!wait_pll3_ready_ms(false, STM32H7_PLL3_TIMEOUT_MS))
    {
      stm32h7_clock_mark_pll3_configured(false);
      res = CLKQ_RES(OS_TIMEOUT);
      goto out_release;
    }

  flags = up_irq_save();
  LL_RCC_PLL3_SetR((uint32_t)target_r);
  LL_RCC_PLL3R_Enable();
  LL_RCC_PLL3_Enable();
  up_irq_restore(flags);

  if (!wait_pll3_ready_ms(true, STM32H7_PLL3_TIMEOUT_MS))
    {
      res = CLKQ_RES(OS_TIMEOUT);

      flags = up_irq_save();
      LL_RCC_PLL3_Disable();
      up_irq_restore(flags);

      if (!wait_pll3_ready_ms(false, STM32H7_PLL3_TIMEOUT_MS))
        {
          stm32h7_clock_mark_pll3_configured(false);
          goto out_release;
        }

      flags = up_irq_save();
      LL_RCC_PLL3_SetR(saved_r);
      if (saved_r_en)
        {
          LL_RCC_PLL3R_Enable();
        }
      else
        {
          LL_RCC_PLL3R_Disable();
        }

      if (saved_pll3_on)
        {
          LL_RCC_PLL3_Enable();
        }
      up_irq_restore(flags);

      if (saved_pll3_on &&
          !wait_pll3_ready_ms(true, STM32H7_PLL3_TIMEOUT_MS))
        {
          flags = up_irq_save();
          LL_RCC_PLL3_Disable();
          up_irq_restore(flags);
          stm32h7_clock_mark_pll3_configured(false);
        }
    }

out_release:
  flags = up_irq_save();
  g_pll3r_busy = false;
  up_irq_restore(flags);
  return res;
}
