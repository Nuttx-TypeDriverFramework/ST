/* STM32H7 shared HAL-First PLL1/2/3, Flash, Bus & Peripheral Clock Tree Engine */
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/platform.h>

#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_rcc.h>

enum stm32h7_clock_stage
{
  CLOCK_STAGE_SAFE_HSI = 1,
  CLOCK_STAGE_PLL_STOP,
  CLOCK_STAGE_VOS,
  CLOCK_STAGE_OSC_PLL,
  CLOCK_STAGE_BUS_FLASH,
  CLOCK_STAGE_PERIPH_MUX,
  CLOCK_STAGE_VERIFY
};

/* Board crystal frequency populated strictly from board clock config (zero SoC default) */
uint32_t g_stm32h7_hse_hz = 0u;

static volatile enum stm32h7_clock_stage g_clock_failure;
static RCC_OscInitTypeDef g_osc_init;
static RCC_ClkInitTypeDef g_clk_init;
static RCC_PeriphCLKInitTypeDef g_periph_init;

static __attribute__((noreturn)) void clock_failed(enum stm32h7_clock_stage stage)
{
  g_clock_failure = stage;
  for (;;)
    {
      __NOP();
    }
}

uint32_t stm32h7_variant_core_clock_hz(void)
{
  (void)HAL_RCC_GetHCLKFreq();
  return SystemCoreClock;
}

static uint32_t map_sysclk_div(uint32_t div)
{
  switch (div)
    {
      case 1u:   return RCC_SYSCLK_DIV1;
      case 2u:   return RCC_SYSCLK_DIV2;
      case 4u:   return RCC_SYSCLK_DIV4;
      case 8u:   return RCC_SYSCLK_DIV8;
      case 16u:  return RCC_SYSCLK_DIV16;
      case 64u:  return RCC_SYSCLK_DIV64;
      case 128u: return RCC_SYSCLK_DIV128;
      case 256u: return RCC_SYSCLK_DIV256;
      case 512u: return RCC_SYSCLK_DIV512;
      default:   return RCC_SYSCLK_DIV1;
    }
}

static uint32_t map_ahb_div(uint32_t div)
{
  switch (div)
    {
      case 1u:   return RCC_HCLK_DIV1;
      case 2u:   return RCC_HCLK_DIV2;
      case 4u:   return RCC_HCLK_DIV4;
      case 8u:   return RCC_HCLK_DIV8;
      case 16u:  return RCC_HCLK_DIV16;
      case 64u:  return RCC_HCLK_DIV64;
      case 128u: return RCC_HCLK_DIV128;
      case 256u: return RCC_HCLK_DIV256;
      case 512u: return RCC_HCLK_DIV512;
      default:   return RCC_HCLK_DIV2;
    }
}

static uint32_t map_apb1_div(uint32_t div)
{
  switch (div)
    {
      case 1u:  return RCC_APB1_DIV1;
      case 2u:  return RCC_APB1_DIV2;
      case 4u:  return RCC_APB1_DIV4;
      case 8u:  return RCC_APB1_DIV8;
      case 16u: return RCC_APB1_DIV16;
      default:  return RCC_APB1_DIV2;
    }
}

static uint32_t map_apb2_div(uint32_t div)
{
  switch (div)
    {
      case 1u:  return RCC_APB2_DIV1;
      case 2u:  return RCC_APB2_DIV2;
      case 4u:  return RCC_APB2_DIV4;
      case 8u:  return RCC_APB2_DIV8;
      case 16u: return RCC_APB2_DIV16;
      default:  return RCC_APB2_DIV2;
    }
}

static uint32_t map_apb3_div(uint32_t div)
{
  switch (div)
    {
      case 1u:  return RCC_APB3_DIV1;
      case 2u:  return RCC_APB3_DIV2;
      case 4u:  return RCC_APB3_DIV4;
      case 8u:  return RCC_APB3_DIV8;
      case 16u: return RCC_APB3_DIV16;
      default:  return RCC_APB3_DIV2;
    }
}

static uint32_t map_apb4_div(uint32_t div)
{
  switch (div)
    {
      case 1u:  return RCC_APB4_DIV1;
      case 2u:  return RCC_APB4_DIV2;
      case 4u:  return RCC_APB4_DIV4;
      case 8u:  return RCC_APB4_DIV8;
      case 16u: return RCC_APB4_DIV16;
      default:  return RCC_APB4_DIV2;
    }
}

static uint32_t pll_ref_hz(uint32_t pll_source, uint32_t div_m)
{
  return (pll_source == RCC_PLLSOURCE_HSE ? g_stm32h7_hse_hz : 64000000u) /
         (div_m > 0u ? div_m : 1u);
}

uint32_t stm32h7_variant_clock_init(const stm32h7_clock_config_t *cfg)
{
  const stm32h7_clock_variant_ops_t *ops = &g_stm32h7_clock_variant_ops;
  uint32_t timeout;
  uint32_t flash_latency = FLASH_LATENCY_DEFAULT;
  uint32_t flash_delay = FLASH_PROGRAMMING_DELAY_2;
  uint32_t hz;
  bool use_pll1;
  bool use_pll2;
  bool use_pll3;
  bool use_pll3r_direct;
  bool use_hse;
  bool use_hsi48;
  bool use_csi;

  /* Park SYSCLK on HSI before reconfiguring inherited PLLs */
  if (__HAL_RCC_GET_SYSCLK_SOURCE() != RCC_SYSCLKSOURCE_STATUS_HSI)
    {
      memset(&g_osc_init, 0, sizeof(g_osc_init));
      memset(&g_clk_init, 0, sizeof(g_clk_init));
      g_osc_init.OscillatorType = RCC_OSCILLATORTYPE_HSI;
      g_osc_init.HSIState = RCC_HSI_DIV1;
      g_osc_init.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
      g_osc_init.PLL.PLLState = RCC_PLL_NONE;
      if (HAL_RCC_OscConfig(&g_osc_init) != HAL_OK)
        {
          clock_failed(CLOCK_STAGE_SAFE_HSI);
        }

      g_clk_init.ClockType = RCC_CLOCKTYPE_SYSCLK;
      g_clk_init.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
      if (HAL_RCC_ClockConfig(&g_clk_init, FLASH_LATENCY_DEFAULT) != HAL_OK)
        {
          clock_failed(CLOCK_STAGE_SAFE_HSI);
        }
    }

  if (cfg == NULL)
    {
      return stm32h7_variant_core_clock_hz();
    }

  g_stm32h7_hse_hz = cfg->hse_hz;

  __HAL_RCC_PLL_DISABLE();
  __HAL_RCC_PLL2_DISABLE();
  __HAL_RCC_PLL3_DISABLE();
  timeout = 1000000u;
  while (__HAL_RCC_GET_FLAG(RCC_FLAG_PLLRDY) ||
         __HAL_RCC_GET_FLAG(RCC_FLAG_PLL2RDY) ||
         __HAL_RCC_GET_FLAG(RCC_FLAG_PLL3RDY))
    {
      if (--timeout == 0u)
        {
          clock_failed(CLOCK_STAGE_PLL_STOP);
        }
    }

  /* SYSCFG clock must be enabled prior to VOS0 scaling (Rev V ODEN / SYSCFG) */
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  if (HAL_PWREx_ControlVoltageScaling(cfg->vos_scale) != HAL_OK)
    {
      clock_failed(CLOCK_STAGE_VOS);
    }

  use_pll1 = (cfg->sysclk_source == RCC_SYSCLKSOURCE_PLLCLK);
  use_pll2 = (cfg->sdmmc_source == STM32H7_SDMMC_CLK_PLL2R) ||
             (cfg->fmc_source == STM32H7_FMC_CLK_PLL2R) ||
             (cfg->ospi_source == STM32H7_OSPI_CLK_PLL2R) ||
             (cfg->adc_source == STM32H7_ADC_CLK_PLL2P) ||
             (cfg->fdcan_source == STM32H7_FDCAN_CLK_PLL2Q) ||
             (cfg->pll2_p != 0u) || (cfg->pll2_q != 0u);
  use_pll3r_direct = (cfg->pll3_m != 0u && cfg->pll3_n != 0u && cfg->pll3_r != 0u);
  use_pll3 = (cfg->usb_source == STM32H7_USB_CLK_PLL3Q) ||
             (cfg->i2c1235_source == STM32H7_I2C1235_CLK_PLL3R) ||
             (cfg->i2c4_source == STM32H7_I2C4_CLK_PLL3R) ||
             (cfg->adc_source == STM32H7_ADC_CLK_PLL3R) ||
             use_pll3r_direct;
  use_hsi48 = (cfg->usb_source == STM32H7_USB_CLK_HSI48) ||
              (cfg->rng_source == STM32H7_RNG_CLK_HSI48);
  use_csi = (cfg->i2c1235_source == STM32H7_I2C1235_CLK_CSI) ||
            (cfg->i2c4_source == STM32H7_I2C4_CLK_CSI);

  use_hse = (((use_pll1 || use_pll2 || use_pll3) &&
              cfg->pll_source == RCC_PLLSOURCE_HSE) ||
             cfg->sysclk_source == RCC_SYSCLKSOURCE_HSE ||
             cfg->fdcan_source == STM32H7_FDCAN_CLK_HSE);
  if (use_hse && cfg->hse_hz == 0u)
    {
      clock_failed(CLOCK_STAGE_OSC_PLL);
    }

  memset(&g_osc_init, 0, sizeof(g_osc_init));
  g_osc_init.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  g_osc_init.HSIState = RCC_HSI_DIV1;
  g_osc_init.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  if (use_hse)
    {
      g_osc_init.OscillatorType |= RCC_OSCILLATORTYPE_HSE;
      g_osc_init.HSEState = RCC_HSE_ON;
    }

  if (use_hsi48)
    {
      g_osc_init.OscillatorType |= RCC_OSCILLATORTYPE_HSI48;
      g_osc_init.HSI48State = RCC_HSI48_ON;
    }

  if (use_csi)
    {
      g_osc_init.OscillatorType |= RCC_OSCILLATORTYPE_CSI;
      g_osc_init.CSIState = RCC_CSI_ON;
      g_osc_init.CSICalibrationValue = RCC_CSICALIBRATION_DEFAULT;
    }

  if (use_pll1)
    {
      uint32_t pll_in_hz = pll_ref_hz(cfg->pll_source, cfg->pll1_m);
      uint64_t vco_hz = (uint64_t)pll_in_hz * (uint64_t)cfg->pll1_n;
      uint32_t pll_q;

      if (cfg->pll1_q >= 1u && cfg->pll1_q <= 128u)
        {
          pll_q = cfg->pll1_q;
        }
      else
        {
          pll_q = (uint32_t)((vco_hz + 199999999ULL) / 200000000ULL);
          if (pll_q < 4u)
            {
              pll_q = 4u;
            }
          if (pll_q > 128u)
            {
              pll_q = 128u;
            }
        }

      g_osc_init.PLL.PLLState = RCC_PLL_ON;
      g_osc_init.PLL.PLLSource = cfg->pll_source;
      g_osc_init.PLL.PLLM = cfg->pll1_m;
      g_osc_init.PLL.PLLN = cfg->pll1_n;
      g_osc_init.PLL.PLLP = cfg->pll1_p;
      g_osc_init.PLL.PLLQ = pll_q;
      g_osc_init.PLL.PLLR = 2u;
      g_osc_init.PLL.PLLRGE = pll_in_hz >= 8000000u ? RCC_PLL1VCIRANGE_3 :
                              pll_in_hz >= 4000000u ? RCC_PLL1VCIRANGE_2 :
                              pll_in_hz >= 2000000u ? RCC_PLL1VCIRANGE_1 :
                                                      RCC_PLL1VCIRANGE_0;
      g_osc_init.PLL.PLLVCOSEL =
          (pll_in_hz < 2000000u && vco_hz <= 420000000ULL) ?
              RCC_PLL1VCOMEDIUM : RCC_PLL1VCOWIDE;
      g_osc_init.PLL.PLLFRACN = 0u;
    }
  else
    {
      g_osc_init.PLL.PLLState = RCC_PLL_NONE;
    }

  if (HAL_RCC_OscConfig(&g_osc_init) != HAL_OK)
    {
      clock_failed(CLOCK_STAGE_OSC_PLL);
    }

  ops->compute_flash_timing(cfg->vos_scale, cfg->hclk_hz,
                            &flash_latency, &flash_delay);

  memset(&g_clk_init, 0, sizeof(g_clk_init));
  g_clk_init.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 |
                         RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
  g_clk_init.SYSCLKSource   = cfg->sysclk_source;
  g_clk_init.SYSCLKDivider  = map_sysclk_div(cfg->cpu_divider);
  g_clk_init.AHBCLKDivider  = map_ahb_div(cfg->ahb_divider);
  g_clk_init.APB1CLKDivider = map_apb1_div(cfg->apb1_divider);
  g_clk_init.APB2CLKDivider = map_apb2_div(cfg->apb2_divider);
  g_clk_init.APB3CLKDivider = map_apb3_div(cfg->apb3_divider);
  g_clk_init.APB4CLKDivider = map_apb4_div(cfg->apb4_divider);

  if (HAL_RCC_ClockConfig(&g_clk_init, flash_latency) != HAL_OK)
    {
      clock_failed(CLOCK_STAGE_BUS_FLASH);
    }

  /* Lock RCC_CFGR.TIMPRE = 0 (2x APB rule) to match Stm32H7ClockPlan */
  LL_RCC_SetTIMPrescaler(LL_RCC_TIM_PRESCALER_TWICE);

  __HAL_FLASH_SET_PROGRAM_DELAY(flash_delay);

  memset(&g_periph_init, 0, sizeof(g_periph_init));
  g_periph_init.PeriphClockSelection = RCC_PERIPHCLK_USART16 |
                                       RCC_PERIPHCLK_USART234578 |
                                       RCC_PERIPHCLK_LPUART1 |
                                       RCC_PERIPHCLK_SPI123 |
                                       RCC_PERIPHCLK_SPI45 |
                                       RCC_PERIPHCLK_SPI6 |
                                       RCC_PERIPHCLK_FMC |
                                       RCC_PERIPHCLK_I2C4;

  g_periph_init.Usart234578ClockSelection =
      (cfg->mux_flags & STM32H7_CLOCK_MUX_USART234578_HSI) != 0u ?
          RCC_USART234578CLKSOURCE_HSI :
          RCC_USART234578CLKSOURCE_D2PCLK1;
  g_periph_init.Lpuart1ClockSelection =
      (cfg->mux_flags & STM32H7_CLOCK_MUX_LPUART1_HSI) != 0u ?
          RCC_LPUART1CLKSOURCE_HSI :
          RCC_LPUART1CLKSOURCE_D3PCLK1;

  g_periph_init.Spi45ClockSelection =
      HAL_RCC_GetPCLK2Freq() <= ops->spi456_max_hz ? RCC_SPI45CLKSOURCE_D2PCLK2 :
                                                     RCC_SPI45CLKSOURCE_HSI;
  g_periph_init.Spi6ClockSelection =
      HAL_RCCEx_GetD3PCLK1Freq() <= ops->spi456_max_hz ? RCC_SPI6CLKSOURCE_D3PCLK1 :
                                                         RCC_SPI6CLKSOURCE_HSI;

  if (use_pll1)
    {
      g_periph_init.Spi123ClockSelection = RCC_SPI123CLKSOURCE_PLL;
    }
  else
    {
      g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_CKPER;
      g_periph_init.CkperClockSelection = RCC_CLKPSOURCE_HSI;
      g_periph_init.Spi123ClockSelection = RCC_SPI123CLKSOURCE_CLKP;
    }

  if (cfg->sdmmc_source == STM32H7_SDMMC_CLK_PLL1Q)
    {
      if (!use_pll1)
        {
          clock_failed(CLOCK_STAGE_PERIPH_MUX);
        }

      g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_SDMMC;
      g_periph_init.SdmmcClockSelection = RCC_SDMMCCLKSOURCE_PLL;
    }
  else if (cfg->sdmmc_source == STM32H7_SDMMC_CLK_PLL2R)
    {
      g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_SDMMC;
      g_periph_init.SdmmcClockSelection = RCC_SDMMCCLKSOURCE_PLL2;
    }

  switch (cfg->fmc_source)
    {
      case STM32H7_FMC_CLK_D1HCLK:
        g_periph_init.FmcClockSelection = RCC_FMCCLKSOURCE_D1HCLK;
        break;
      case STM32H7_FMC_CLK_PLL1Q:
        if (!use_pll1)
          {
            clock_failed(CLOCK_STAGE_PERIPH_MUX);
          }

        g_periph_init.FmcClockSelection = RCC_FMCCLKSOURCE_PLL;
        break;
      case STM32H7_FMC_CLK_PLL2R:
        g_periph_init.FmcClockSelection = RCC_FMCCLKSOURCE_PLL2;
        break;
      case STM32H7_FMC_CLK_CLKP:
        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_CKPER;
        g_periph_init.CkperClockSelection = RCC_CLKPSOURCE_HSI;
        g_periph_init.FmcClockSelection = RCC_FMCCLKSOURCE_CLKP;
        break;
      default:
        clock_failed(CLOCK_STAGE_PERIPH_MUX);
    }

  if (!ops->configure_periph_mux(cfg, use_pll1, &g_periph_init))
    {
      clock_failed(CLOCK_STAGE_PERIPH_MUX);
    }

  if (use_pll2)
    {
      uint32_t pll2_in_hz = pll_ref_hz(cfg->pll_source, cfg->pll2_m);
      uint64_t pll2_vco_hz = (uint64_t)pll2_in_hz * (uint64_t)cfg->pll2_n;
      uint32_t pll2_p = cfg->pll2_p != 0u ? cfg->pll2_p : 2u;
      uint32_t pll2_q = cfg->pll2_q != 0u ? cfg->pll2_q : 2u;
      uint32_t pll2_r = cfg->pll2_r != 0u ? cfg->pll2_r : 2u;

      if (cfg->pll2_m == 0u || cfg->pll2_n < 4u ||
          pll2_p > 128u || pll2_q > 128u || pll2_r > 128u)
        {
          clock_failed(CLOCK_STAGE_PERIPH_MUX);
        }

      if (!use_pll1)
        {
          __HAL_RCC_PLL_PLLSOURCE_CONFIG(cfg->pll_source);
        }

      /* Propagate compiled PLL2P/PLL2Q/PLL2R dividers (default 2u so
       * __HAL_RCC_PLL2_CONFIG never underflows (0U - 1U) into RCC->PLL2DIVR).
       * Request DIVP/DIVQ via PeriphClockSelection so HAL_RCCEx_PeriphCLKConfig
       * configures DIVP2EN/DIVQ2EN while PLL2ON == 0.
       */
      if (cfg->pll2_p != 0u)
        {
          g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_PLL2_DIVP;
        }

      if (cfg->pll2_q != 0u)
        {
          g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_PLL2_DIVQ;
        }

      g_periph_init.PLL2.PLL2M = cfg->pll2_m;
      g_periph_init.PLL2.PLL2N = cfg->pll2_n;
      g_periph_init.PLL2.PLL2P = pll2_p;
      g_periph_init.PLL2.PLL2Q = pll2_q;
      g_periph_init.PLL2.PLL2R = pll2_r;
      g_periph_init.PLL2.PLL2RGE = pll2_in_hz >= 8000000u ? RCC_PLL2VCIRANGE_3 :
                                   pll2_in_hz >= 4000000u ? RCC_PLL2VCIRANGE_2 :
                                   pll2_in_hz >= 2000000u ? RCC_PLL2VCIRANGE_1 :
                                                            RCC_PLL2VCIRANGE_0;
      g_periph_init.PLL2.PLL2VCOSEL =
          (pll2_in_hz < 2000000u && pll2_vco_hz <= 420000000ULL) ?
              RCC_PLL2VCOMEDIUM : RCC_PLL2VCOWIDE;
      g_periph_init.PLL2.PLL2FRACN = 0u;
    }

  switch (cfg->i2c4_source)
    {
      case STM32H7_I2C4_CLK_D3PCLK1:
        g_periph_init.I2c4ClockSelection = RCC_I2C4CLKSOURCE_D3PCLK1;
        break;
      case STM32H7_I2C4_CLK_PLL3R:
        g_periph_init.I2c4ClockSelection = RCC_I2C4CLKSOURCE_PLL3;
        break;
      case STM32H7_I2C4_CLK_HSI:
        g_periph_init.I2c4ClockSelection = RCC_I2C4CLKSOURCE_HSI;
        break;
      case STM32H7_I2C4_CLK_CSI:
        g_periph_init.I2c4ClockSelection = RCC_I2C4CLKSOURCE_CSI;
        break;
      default:
        clock_failed(CLOCK_STAGE_PERIPH_MUX);
    }

  switch (cfg->adc_source)
    {
      case STM32H7_ADC_CLK_NONE:
        break;
      case STM32H7_ADC_CLK_PLL2P:
        if (cfg->pll2_p == 0u)
          {
            clock_failed(CLOCK_STAGE_PERIPH_MUX);
          }

        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_ADC;
        g_periph_init.AdcClockSelection = RCC_ADCCLKSOURCE_PLL2;
        break;
      case STM32H7_ADC_CLK_PLL3R:
        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_ADC;
        g_periph_init.AdcClockSelection = RCC_ADCCLKSOURCE_PLL3;
        break;
      case STM32H7_ADC_CLK_CLKP:
        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_ADC |
                                              RCC_PERIPHCLK_CKPER;
        g_periph_init.CkperClockSelection = RCC_CLKPSOURCE_HSI;
        g_periph_init.AdcClockSelection = RCC_ADCCLKSOURCE_CLKP;
        break;
      default:
        clock_failed(CLOCK_STAGE_PERIPH_MUX);
    }

  switch (cfg->fdcan_source)
    {
      case STM32H7_FDCAN_CLK_NONE:
        break;
      case STM32H7_FDCAN_CLK_HSE:
        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_FDCAN;
        g_periph_init.FdcanClockSelection = RCC_FDCANCLKSOURCE_HSE;
        break;
      case STM32H7_FDCAN_CLK_PLL1Q:
        if (!use_pll1)
          {
            clock_failed(CLOCK_STAGE_PERIPH_MUX);
          }

        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_FDCAN;
        g_periph_init.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL;
        break;
      case STM32H7_FDCAN_CLK_PLL2Q:
        if (cfg->pll2_q == 0u)
          {
            clock_failed(CLOCK_STAGE_PERIPH_MUX);
          }

        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_FDCAN;
        g_periph_init.FdcanClockSelection = RCC_FDCANCLKSOURCE_PLL2;
        break;
      default:
        clock_failed(CLOCK_STAGE_PERIPH_MUX);
    }

  switch (cfg->rng_source)
    {
      case STM32H7_RNG_CLK_NONE:
        break;
      case STM32H7_RNG_CLK_HSI48:
        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_RNG;
        g_periph_init.RngClockSelection = RCC_RNGCLKSOURCE_HSI48;
        break;
      case STM32H7_RNG_CLK_PLL1Q:
        if (!use_pll1)
          {
            clock_failed(CLOCK_STAGE_PERIPH_MUX);
          }

        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_RNG;
        g_periph_init.RngClockSelection = RCC_RNGCLKSOURCE_PLL;
        break;
      default:
        clock_failed(CLOCK_STAGE_PERIPH_MUX);
    }

  if (cfg->usb_source == STM32H7_USB_CLK_HSI48)
    {
      g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_USB;
      g_periph_init.UsbClockSelection = RCC_USBCLKSOURCE_HSI48;
    }
  else if (cfg->usb_source == STM32H7_USB_CLK_PLL1Q)
    {
      if (!use_pll1)
        {
          clock_failed(CLOCK_STAGE_PERIPH_MUX);
        }

      g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_USB;
      g_periph_init.UsbClockSelection = RCC_USBCLKSOURCE_PLL;
    }
  else if (cfg->usb_source == STM32H7_USB_CLK_PLL3Q)
    {
      g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_USB;
      g_periph_init.UsbClockSelection = RCC_USBCLKSOURCE_PLL3;
    }

  if (use_pll3)
    {
      uint32_t pll3_in_hz = pll_ref_hz(cfg->pll_source, cfg->pll3_m);
      uint64_t pll3_vco_hz = (uint64_t)pll3_in_hz * (uint64_t)cfg->pll3_n;
      uint32_t pll3_p = cfg->pll3_p != 0u ? cfg->pll3_p : 2u;
      uint32_t pll3_q = cfg->pll3_q != 0u ? cfg->pll3_q : 2u;
      uint32_t pll3_r = cfg->pll3_r != 0u ? cfg->pll3_r : 2u;

      if (cfg->pll3_m == 0u || cfg->pll3_n < 4u ||
          pll3_p > 128u || pll3_q > 128u || pll3_r > 128u)
        {
          clock_failed(CLOCK_STAGE_PERIPH_MUX);
        }

      if (!use_pll1 && !use_pll2)
        {
          __HAL_RCC_PLL_PLLSOURCE_CONFIG(cfg->pll_source);
        }

      /* Support PLL3R-only mode (LTDC pixel clock with Pll3P == 0 && Pll3Q == 0):
       * request RCC_PERIPHCLK_PLL3_DIVR so HAL enables DIVR3EN without enabling P/Q.
       */
      if (use_pll3r_direct)
        {
          g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_PLL3_DIVR;
        }

      g_periph_init.PLL3.PLL3M = cfg->pll3_m;
      g_periph_init.PLL3.PLL3N = cfg->pll3_n;
      g_periph_init.PLL3.PLL3P = pll3_p;
      g_periph_init.PLL3.PLL3Q = pll3_q;
      g_periph_init.PLL3.PLL3R = pll3_r;
      g_periph_init.PLL3.PLL3RGE = pll3_in_hz >= 8000000u ? RCC_PLL3VCIRANGE_3 :
                                   pll3_in_hz >= 4000000u ? RCC_PLL3VCIRANGE_2 :
                                   pll3_in_hz >= 2000000u ? RCC_PLL3VCIRANGE_1 :
                                                            RCC_PLL3VCIRANGE_0;
      g_periph_init.PLL3.PLL3VCOSEL =
          (pll3_in_hz < 2000000u && pll3_vco_hz <= 420000000ULL) ?
              RCC_PLL3VCOMEDIUM : RCC_PLL3VCOWIDE;
      g_periph_init.PLL3.PLL3FRACN = 0u;
    }

  if (HAL_RCCEx_PeriphCLKConfig(&g_periph_init) != HAL_OK)
    {
      clock_failed(CLOCK_STAGE_PERIPH_MUX);
    }

  if (cfg->usb_source == STM32H7_USB_CLK_HSI48 && cfg->usb_crs_sync)
    {
      RCC_CRSInitTypeDef crs;

      __HAL_RCC_CRS_CLK_ENABLE();
      memset(&crs, 0, sizeof(crs));
      crs.Prescaler = RCC_CRS_SYNC_DIV1;
      crs.Source = ops->crs_usb_sync_source;
      crs.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
      crs.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000u, 1000u);
      crs.ErrorLimitValue = RCC_CRS_ERRORLIMIT_DEFAULT;
      crs.HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT;
      HAL_RCCEx_CRSConfig(&crs);
    }

  hz = stm32h7_variant_core_clock_hz();
  if (cfg->cpu_hz != 0u && hz != cfg->cpu_hz)
    {
      clock_failed(CLOCK_STAGE_VERIFY);
    }

  return hz;
}
