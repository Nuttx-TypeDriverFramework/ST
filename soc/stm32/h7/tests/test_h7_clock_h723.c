#define H7_MOCK_CUSTOM_HAL_REVID 1
#include "h7_test_common.h"

#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_variant.h>
#include <setjmp.h>
#include <string.h>

#define STM32H723xx 1
#define CONFIG_TYPED_DRIVER_FRAMEWORK 1

/* Minimal HAL/LL stubs for white-box compiling real stm32h7_clock_common.c */
#define HSI_VALUE                  UINT32_C(64000000)
#define CSI_VALUE                  UINT32_C(4000000)
#define HSI48_VALUE                UINT32_C(48000000)
#define FLASH_LATENCY_DEFAULT      FLASH_LATENCY_2
#define REV_ID_V                   UINT32_C(0x2003)

#define RCC_SYSCLKSOURCE_HSI        0u
#define RCC_SYSCLKSOURCE_CSI        1u
#define RCC_SYSCLKSOURCE_HSE        2u
#define RCC_SYSCLKSOURCE_PLLCLK     3u
#define RCC_SYSCLKSOURCE_STATUS_HSI 0u

#define RCC_PLLSOURCE_HSI          0u
#define RCC_PLLSOURCE_CSI          1u
#define RCC_PLLSOURCE_HSE          2u

#define RCC_OSCILLATORTYPE_NONE    0u
#define RCC_OSCILLATORTYPE_HSE     (1u << 0)
#define RCC_OSCILLATORTYPE_HSI     (1u << 1)
#define RCC_OSCILLATORTYPE_CSI     (1u << 2)
#define RCC_OSCILLATORTYPE_HSI48   (1u << 3)
#define RCC_HSI_DIV1               1u
#define RCC_HSE_ON                 1u
#define RCC_CSI_ON                 1u
#define RCC_HSI48_ON               1u
#define RCC_HSICALIBRATION_DEFAULT 64u
#define RCC_CSICALIBRATION_DEFAULT 16u
#define RCC_PLL_NONE               0u
#define RCC_PLL_ON                 2u

#define RCC_PLL1VCIRANGE_0 0u
#define RCC_PLL1VCIRANGE_1 1u
#define RCC_PLL1VCIRANGE_2 2u
#define RCC_PLL1VCIRANGE_3 3u
#define RCC_PLL1VCOMEDIUM  1u
#define RCC_PLL1VCOWIDE    0u
#define RCC_PLL2VCIRANGE_0 0u
#define RCC_PLL2VCIRANGE_1 1u
#define RCC_PLL2VCIRANGE_2 2u
#define RCC_PLL2VCIRANGE_3 3u
#define RCC_PLL2VCOMEDIUM  1u
#define RCC_PLL2VCOWIDE    0u
#define RCC_PLL3VCIRANGE_0 0u
#define RCC_PLL3VCIRANGE_1 1u
#define RCC_PLL3VCIRANGE_2 2u
#define RCC_PLL3VCIRANGE_3 3u
#define RCC_PLL3VCOMEDIUM  1u
#define RCC_PLL3VCOWIDE    0u

#define RCC_CLOCKTYPE_SYSCLK       (1u << 0)
#define RCC_CLOCKTYPE_HCLK         (1u << 1)
#define RCC_CLOCKTYPE_D1PCLK1      (1u << 2)
#define RCC_CLOCKTYPE_PCLK1        (1u << 3)
#define RCC_CLOCKTYPE_PCLK2        (1u << 4)
#define RCC_CLOCKTYPE_D3PCLK1      (1u << 5)

#define RCC_SYSCLK_DIV1            1u
#define RCC_SYSCLK_DIV2            2u
#define RCC_SYSCLK_DIV4            4u
#define RCC_SYSCLK_DIV8            8u
#define RCC_SYSCLK_DIV16           16u
#define RCC_SYSCLK_DIV64           64u
#define RCC_SYSCLK_DIV128          128u
#define RCC_SYSCLK_DIV256          256u
#define RCC_SYSCLK_DIV512          512u
#define RCC_HCLK_DIV1              1u
#define RCC_HCLK_DIV2              2u
#define RCC_HCLK_DIV4              4u
#define RCC_HCLK_DIV8              8u
#define RCC_HCLK_DIV16             16u
#define RCC_HCLK_DIV64             64u
#define RCC_HCLK_DIV128            128u
#define RCC_HCLK_DIV256            256u
#define RCC_HCLK_DIV512            512u
#define RCC_APB1_DIV1              1u
#define RCC_APB1_DIV2              2u
#define RCC_APB1_DIV4              4u
#define RCC_APB1_DIV8              8u
#define RCC_APB1_DIV16             16u
#define RCC_APB2_DIV1              1u
#define RCC_APB2_DIV2              2u
#define RCC_APB2_DIV4              4u
#define RCC_APB2_DIV8              8u
#define RCC_APB2_DIV16             16u
#define RCC_APB3_DIV1              1u
#define RCC_APB3_DIV2              2u
#define RCC_APB3_DIV4              4u
#define RCC_APB3_DIV8              8u
#define RCC_APB3_DIV16             16u
#define RCC_APB4_DIV1              1u
#define RCC_APB4_DIV2              2u
#define RCC_APB4_DIV4              4u
#define RCC_APB4_DIV8              8u
#define RCC_APB4_DIV16             16u

#define RCC_FLAG_PLLRDY            UINT32_C(0x00000010)
#define RCC_FLAG_PLL2RDY           UINT32_C(0x00000020)
#define RCC_FLAG_PLL3RDY           UINT32_C(0x00000040)

#define RCC_PERIPHCLK_USART16      (UINT64_C(1) << 5)
#define RCC_PERIPHCLK_USART234578  (UINT64_C(1) << 6)
#define RCC_PERIPHCLK_LPUART1      (UINT64_C(1) << 7)
#define RCC_PERIPHCLK_SPI123       (UINT64_C(1) << 8)
#define RCC_PERIPHCLK_SPI45        (UINT64_C(1) << 9)
#define RCC_PERIPHCLK_SPI6         (UINT64_C(1) << 10)
#define RCC_PERIPHCLK_FMC          (UINT64_C(1) << 11)
#define RCC_PERIPHCLK_I2C4         (UINT64_C(1) << 12)
#define RCC_PERIPHCLK_SDMMC        (UINT64_C(1) << 13)
#define RCC_PERIPHCLK_ADC          (UINT64_C(1) << 14)
#define RCC_PERIPHCLK_FDCAN        (UINT64_C(1) << 15)
#define RCC_PERIPHCLK_RNG          (UINT64_C(1) << 16)
#define RCC_PERIPHCLK_USB          (UINT64_C(1) << 17)

#define RCC_USART234578CLKSOURCE_D2PCLK1 0u
#define RCC_USART234578CLKSOURCE_HSI     1u
#define RCC_LPUART1CLKSOURCE_D3PCLK1     0u
#define RCC_LPUART1CLKSOURCE_HSI         1u
#define RCC_SPI123CLKSOURCE_PLL          0u
#define RCC_SPI123CLKSOURCE_CLKP         1u
#define RCC_SPI45CLKSOURCE_D2PCLK2       0u
#define RCC_SPI45CLKSOURCE_HSI           1u
#define RCC_SPI6CLKSOURCE_D3PCLK1        0u
#define RCC_SPI6CLKSOURCE_HSI            1u
#define RCC_SDMMCCLKSOURCE_PLL           0u
#define RCC_SDMMCCLKSOURCE_PLL2          1u
#define RCC_FMCCLKSOURCE_D1HCLK          0u
#define RCC_FMCCLKSOURCE_PLL             1u
#define RCC_FMCCLKSOURCE_PLL2            2u
#define RCC_FMCCLKSOURCE_CLKP            3u
#define RCC_I2C4CLKSOURCE_D3PCLK1        0u
#define RCC_I2C4CLKSOURCE_PLL3           1u
#define RCC_I2C4CLKSOURCE_HSI            2u
#define RCC_I2C4CLKSOURCE_CSI            3u
#define RCC_ADCCLKSOURCE_PLL2            0u
#define RCC_ADCCLKSOURCE_PLL3            1u
#define RCC_ADCCLKSOURCE_CLKP            2u
#define RCC_FDCANCLKSOURCE_HSE           0u
#define RCC_FDCANCLKSOURCE_PLL           1u
#define RCC_FDCANCLKSOURCE_PLL2          2u
#define RCC_RNGCLKSOURCE_HSI48           0u
#define RCC_RNGCLKSOURCE_PLL             1u
#define RCC_USBCLKSOURCE_HSI48           0u
#define RCC_USBCLKSOURCE_PLL             1u
#define RCC_USBCLKSOURCE_PLL3            2u

#define RCC_CRS_SYNC_DIV1                  0u
#define RCC_CRS_SYNC_POLARITY_RISING       0u
#define RCC_CRS_ERRORLIMIT_DEFAULT         34u
#define RCC_CRS_HSI48CALIBRATION_DEFAULT   32u
#define __HAL_RCC_CRS_RELOADVALUE_CALCULATE(f, s) (((f) / (s)) - 1u)
#define LL_RCC_TIM_PRESCALER_TWICE         0u

typedef struct
{
  uint32_t PLLState;
  uint32_t PLLSource;
  uint32_t PLLM;
  uint32_t PLLN;
  uint32_t PLLP;
  uint32_t PLLQ;
  uint32_t PLLR;
  uint32_t PLLRGE;
  uint32_t PLLVCOSEL;
  uint32_t PLLFRACN;
} RCC_PLLInitTypeDef;

typedef struct
{
  uint32_t OscillatorType;
  uint32_t HSEState;
  uint32_t HSIState;
  uint32_t HSICalibrationValue;
  uint32_t CSIState;
  uint32_t CSICalibrationValue;
  uint32_t HSI48State;
  RCC_PLLInitTypeDef PLL;
} RCC_OscInitTypeDef;

typedef struct
{
  uint32_t ClockType;
  uint32_t SYSCLKSource;
  uint32_t SYSCLKDivider;
  uint32_t AHBCLKDivider;
  uint32_t APB1CLKDivider;
  uint32_t APB2CLKDivider;
  uint32_t APB3CLKDivider;
  uint32_t APB4CLKDivider;
} RCC_ClkInitTypeDef;

typedef struct
{
  uint32_t Prescaler;
  uint32_t Source;
  uint32_t Polarity;
  uint32_t ReloadValue;
  uint32_t ErrorLimitValue;
  uint32_t HSI48CalibrationValue;
} RCC_CRSInitTypeDef;

static uint32_t SystemCoreClock = UINT32_C(64000000);
static uint32_t g_clk_mock_latency;
static uint32_t g_clk_mock_latency_at_vos;
static uint32_t g_clk_mock_latency_at_clkcfg;
static uint32_t g_clk_mock_delay;
static uint32_t g_clk_mock_delay_at_vos;
static uint32_t g_clk_mock_delay_at_clkcfg;
static bool     g_clk_mock_acr_ro;
static uint32_t g_clk_mock_rev_id = REV_ID_V;
static uint32_t g_clk_mock_osc_types;
static uint32_t g_clk_mock_pllcfgr;
static uint32_t g_clk_mock_pllcfgr_before_periph;
static uint64_t g_clk_mock_periph_sel;
static bool     g_clk_mock_pll3_configured;
static uint32_t g_clk_mock_pll3_vco_calls;
static uint32_t g_clk_mock_pll3_vco_m;
static uint32_t g_clk_mock_pll3_vco_n;
static uint32_t g_clk_mock_pll3_vco_rge;
static uint32_t g_clk_mock_pll3_vco_sel;
static uint32_t g_clk_mock_pll3_vco_fracn;
static bool     g_clk_mock_pll3_vco_frac_disabled;
static uint32_t g_clk_mock_crs_config_calls;
static uint32_t g_clk_mock_crs_cfgr_writes;
static uint32_t g_clk_mock_crs_cr_at_cfgr_write;
static bool     g_clk_mock_trap_active;
static jmp_buf  g_clk_mock_trap_buf;

static void clk_mock_nop(void)
{
  if (g_clk_mock_trap_active)
    {
      longjmp(g_clk_mock_trap_buf, 1);
    }
}

#define __NOP() clk_mock_nop()

static uint32_t HAL_GetREVID(void) { return g_clk_mock_rev_id; }
static uint32_t HAL_RCC_GetPCLK2Freq(void) { return UINT32_C(64000000); }
static uint32_t HAL_RCCEx_GetD3PCLK1Freq(void) { return UINT32_C(64000000); }
static void LL_RCC_SetTIMPrescaler(uint32_t p) { (void)p; }
static void clk_mock_set_latency(uint32_t latency)
{
  if (!g_clk_mock_acr_ro)
    {
      g_clk_mock_latency = latency;
    }
}
static void clk_mock_set_delay(uint32_t delay)
{
  if (!g_clk_mock_acr_ro)
    {
      g_clk_mock_delay = delay;
    }
}
static HAL_StatusTypeDef HAL_PWREx_ControlVoltageScaling(uint32_t vos)
{
  (void)vos;
  g_clk_mock_latency_at_vos = g_clk_mock_latency;
  g_clk_mock_delay_at_vos = g_clk_mock_delay;
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_RCC_OscConfig(const RCC_OscInitTypeDef *init)
{
  g_clk_mock_osc_types = init->OscillatorType;
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_RCC_ClockConfig(const RCC_ClkInitTypeDef *init,
                                             uint32_t latency)
{
  (void)init;
  g_clk_mock_latency_at_clkcfg = g_clk_mock_latency;
  g_clk_mock_delay_at_clkcfg = g_clk_mock_delay;
  g_clk_mock_latency = latency;
  return HAL_OK;
}
static HAL_StatusTypeDef HAL_RCCEx_PeriphCLKConfig(
    const RCC_PeriphCLKInitTypeDef *init)
{
  g_clk_mock_pllcfgr_before_periph = g_clk_mock_pllcfgr;
  g_clk_mock_periph_sel            = init->PeriphClockSelection;
  if ((init->PeriphClockSelection & RCC_PERIPHCLK_PLL2_DIVP) != 0u)
    {
      g_clk_mock_pllcfgr |= RCC_PLL2_DIVP;
    }
  if ((init->PeriphClockSelection & RCC_PERIPHCLK_PLL2_DIVQ) != 0u)
    {
      g_clk_mock_pllcfgr |= RCC_PLL2_DIVQ;
    }
  if ((init->PeriphClockSelection & RCC_PERIPHCLK_PLL2_DIVR) != 0u)
    {
      g_clk_mock_pllcfgr |= RCC_PLL2_DIVR;
    }
  if ((init->PeriphClockSelection & RCC_PERIPHCLK_PLL3_DIVP) != 0u)
    {
      g_clk_mock_pllcfgr |= RCC_PLL3_DIVP;
    }
  if ((init->PeriphClockSelection & RCC_PERIPHCLK_PLL3_DIVQ) != 0u)
    {
      g_clk_mock_pllcfgr |= RCC_PLL3_DIVQ;
    }
  if ((init->PeriphClockSelection & RCC_PERIPHCLK_PLL3_DIVR) != 0u)
    {
      g_clk_mock_pllcfgr |= RCC_PLL3_DIVR;
    }
  return HAL_OK;
}
static void HAL_RCCEx_CRSConfig(const RCC_CRSInitTypeDef *crs)
{
  g_clk_mock_crs_config_calls++;
  CRS->CFGR = crs->Prescaler | crs->Source | crs->Polarity |
              crs->ReloadValue | (crs->ErrorLimitValue << 16u);
  CRS->CR   = CRS_CR_AUTOTRIMEN | CRS_CR_CEN;
}

static void clk_mock_modify_reg(volatile uint32_t *reg,
                                uint32_t clearmask,
                                uint32_t setmask)
{
  if (reg == &CRS->CFGR)
    {
      g_clk_mock_crs_cfgr_writes++;
      g_clk_mock_crs_cr_at_cfgr_write = CRS->CR;
    }
  *reg = ((*reg) & (~clearmask)) | setmask;
}

#define __HAL_RCC_GET_SYSCLK_SOURCE()     RCC_SYSCLKSOURCE_STATUS_HSI
#define __HAL_RCC_PLL_DISABLE()           ((void)0)
#define __HAL_RCC_PLL2_DISABLE()          ((void)0)
#define __HAL_RCC_PLL3_DISABLE()          ((void)0)
#define __HAL_RCC_PLL2CLKOUT_DISABLE(m)   (g_clk_mock_pllcfgr &= ~(uint32_t)(m))
#define __HAL_RCC_PLL3CLKOUT_DISABLE(m)   (g_clk_mock_pllcfgr &= ~(uint32_t)(m))
#define __HAL_RCC_SYSCFG_CLK_ENABLE()     ((void)0)
#define __HAL_RCC_CRS_CLK_ENABLE()        ((void)0)
#define __HAL_RCC_PLL_PLLSOURCE_CONFIG(s) ((void)(s))
#define __HAL_RCC_PLL3_CONFIG(m, n, p, q, r) \
  do { \
    g_clk_mock_pll3_vco_calls++; \
    g_clk_mock_pll3_vco_m = (uint32_t)(m); \
    g_clk_mock_pll3_vco_n = (uint32_t)(n); \
    (void)(p); (void)(q); (void)(r); \
  } while (0)
#define __HAL_RCC_PLL3_VCIRANGE(rge)    (g_clk_mock_pll3_vco_rge = (uint32_t)(rge))
#define __HAL_RCC_PLL3_VCORANGE(sel)    (g_clk_mock_pll3_vco_sel = (uint32_t)(sel))
#define __HAL_RCC_PLL3FRACN_DISABLE()   (g_clk_mock_pll3_vco_frac_disabled = true)
#define __HAL_RCC_PLL3FRACN_CONFIG(f)   (g_clk_mock_pll3_vco_fracn = (uint32_t)(f))
#define __HAL_FLASH_SET_LATENCY(l)        clk_mock_set_latency(l)
#define __HAL_FLASH_GET_LATENCY()         (g_clk_mock_latency)
#define __HAL_FLASH_SET_PROGRAM_DELAY(d)  clk_mock_set_delay(d)
#define __HAL_FLASH_GET_PROGRAM_DELAY()   (g_clk_mock_delay)

void stm32h7_clock_mark_pll3_configured(bool configured)
{
  g_clk_mock_pll3_configured = configured;
}

bool stm32h7_clock_is_pll3_configured(void)
{
  return g_clk_mock_pll3_configured;
}

/* Shared test clock config referenced by hoisted stm32h7_variant_supply_init */
stm32h7_clock_config_t g_h7_test_clock_config;

#define g_stm32h7_clock_config           g_h7_test_clock_config
#define g_stm32h7_clock_variant_ops      g_h723_test_clock_variant_ops
#define stm32h7_variant_max_sdmmc_ker_hz h723_test_max_sdmmc_ker_hz
#undef MODIFY_REG
#define MODIFY_REG(REG, CLR, SET)        clk_mock_modify_reg(&(REG), (CLR), (SET))

#include <stm32h723_clock.c>
#include <stm32h7_clock_common.c>

#undef MODIFY_REG
#define MODIFY_REG(REG, CLEARMASK, SETMASK) \
  WRITE_REG((REG), (((READ_REG(REG)) & (~(CLEARMASK))) | (SETMASK)))
#undef stm32h7_variant_max_sdmmc_ker_hz
#undef g_stm32h7_clock_config
#undef g_stm32h7_clock_variant_ops
#undef __NOP

static void init_valid_hsi_cfg(stm32h7_clock_config_t *cfg)
{
  memset(cfg, 0, sizeof(*cfg));
  cfg->cpu_hz        = UINT32_C(64000000);
  cfg->hclk_hz       = UINT32_C(64000000);
  cfg->cpu_divider   = 1u;
  cfg->ahb_divider   = 1u;
  cfg->apb1_divider  = 1u;
  cfg->apb2_divider  = 1u;
  cfg->apb3_divider  = 1u;
  cfg->apb4_divider  = 1u;
  cfg->pll_source    = RCC_PLLSOURCE_HSI;
  cfg->sysclk_source = RCC_SYSCLKSOURCE_HSI;
  cfg->vos_scale     = PWR_REGULATOR_VOLTAGE_SCALE0;
}

static int run_expect_clock_fail(const stm32h7_clock_config_t *cfg,
                                 enum stm32h7_clock_stage expected_stage)
{
  g_clock_failure = 0;
  g_clk_mock_trap_active = true;
  if (setjmp(g_clk_mock_trap_buf) == 0)
    {
      (void)stm32h7_variant_clock_init(cfg);
      g_clk_mock_trap_active = false;
      return 1; /* Should have failed */
    }

  g_clk_mock_trap_active = false;
  TEST_CHECK(g_clock_failure == expected_stage);
  return 0;
}

int test_s3_bug8_h723_supply_init_ldo_and_bypass(void)
{
  stm32h7_clock_config_t cfg;
  uint32_t ws = UINT32_MAX;
  uint32_t delay = UINT32_MAX;
  RCC_PeriphCLKInitTypeDef periph;

  /* 1. STM32H7_SUPPLY_LDO -> programs LL_PWR_LDO_SUPPLY */
  h7_mock_env_reset();
  memset(&g_h7_test_clock_config, 0, sizeof(g_h7_test_clock_config));
  g_h7_test_clock_config.supply_mode = STM32H7_SUPPLY_LDO;
  g_h7_mock.pwr_scuen  = 1u;
  g_h7_mock.pwr_actvos = 1u;
  g_h7_mock.pwr_supply = 0u;

  stm32h7_variant_supply_init();
  TEST_CHECK(g_h7_mock.pwr_config_calls == 1u);
  TEST_CHECK(g_h7_mock.pwr_supply == LL_PWR_LDO_SUPPLY);

  /* 2. STM32H7_SUPPLY_EXTERNAL_BYPASS -> programs LL_PWR_EXTERNAL_SOURCE_SUPPLY */
  h7_mock_env_reset();
  memset(&g_h7_test_clock_config, 0, sizeof(g_h7_test_clock_config));
  g_h7_test_clock_config.supply_mode = STM32H7_SUPPLY_EXTERNAL_BYPASS;
  g_h7_mock.pwr_scuen  = 1u;
  g_h7_mock.pwr_actvos = 1u;
  g_h7_mock.pwr_supply = 0u;

  stm32h7_variant_supply_init();
  TEST_CHECK(g_h7_mock.pwr_config_calls == 1u);
  TEST_CHECK(g_h7_mock.pwr_supply == LL_PWR_EXTERNAL_SOURCE_SUPPLY);

  /* 3. Already-locked SCUEN == 0 with matching supply -> succeeds with 0 writes */
  g_h7_mock.pwr_scuen        = 0u;
  g_h7_mock.pwr_config_calls = 0u;
  stm32h7_variant_supply_init();
  TEST_CHECK(g_h7_mock.pwr_config_calls == 0u);
  TEST_CHECK(g_h7_mock.pwr_supply == LL_PWR_EXTERNAL_SOURCE_SUPPLY);

  /* 4. Declarative H723 flash table ceilings (no UINT32_MAX catch-all) */
  TEST_CHECK(h723_test_max_sdmmc_ker_hz() == UINT32_C(200000000));
  TEST_CHECK(stm32h7_clock_compute_flash_timing(
      &g_h723_test_clock_variant_ops, PWR_REGULATOR_VOLTAGE_SCALE0,
      UINT32_C(275000000), &ws, &delay));
  TEST_CHECK(ws == FLASH_LATENCY_3 && delay == FLASH_PROGRAMMING_DELAY_2);
  TEST_CHECK(!stm32h7_clock_compute_flash_timing(
      &g_h723_test_clock_variant_ops, PWR_REGULATOR_VOLTAGE_SCALE0,
      UINT32_C(275000001), &ws, &delay));
  TEST_CHECK(!stm32h7_clock_compute_flash_timing(
      &g_h723_test_clock_variant_ops, PWR_REGULATOR_VOLTAGE_SCALE3,
      UINT32_C(85000001), &ws, &delay));

  memset(&periph, 0, sizeof(periph));
  g_h723_test_clock_variant_ops.set_xspi_clk_sel(&periph, RCC_OSPICLKSOURCE_PLL2);
  TEST_CHECK(periph.OspiClockSelection == RCC_OSPICLKSOURCE_PLL2);

  /* 5. W1-P1-5 + R1-P1-1: pre-raise BOTH LATENCY & WRHIGHFREQ for
   * max(cfg->hclk_hz, HSI_VALUE) strictly before VOS scaling; post-lower after.
   */
  init_valid_hsi_cfg(&cfg);
  cfg.vos_scale = PWR_REGULATOR_VOLTAGE_SCALE3; /* VOS0@64M -> VOS3@64M (L1/D1) */
  g_clk_mock_acr_ro = false;
  g_clk_mock_latency = FLASH_LATENCY_0;
  g_clk_mock_delay = FLASH_PROGRAMMING_DELAY_0;
  g_clk_mock_latency_at_vos = UINT32_MAX;
  g_clk_mock_delay_at_vos = UINT32_MAX;
  g_clk_mock_rev_id = REV_ID_V;
  SystemCoreClock = UINT32_C(64000000);
  (void)stm32h7_variant_clock_init(&cfg);
  TEST_CHECK(g_clk_mock_latency_at_vos == FLASH_LATENCY_1);
  TEST_CHECK(g_clk_mock_delay_at_vos == FLASH_PROGRAMMING_DELAY_1);
  TEST_CHECK(g_clk_mock_latency == FLASH_LATENCY_1);
  TEST_CHECK(g_clk_mock_delay == FLASH_PROGRAMMING_DELAY_1);
  TEST_CHECK(!g_clk_mock_pll3_configured);

  /* R1-P1-1: VOS0@64M -> VOS3@32M must still pre-raise for live 64 MHz HSI */
  init_valid_hsi_cfg(&cfg);
  cfg.vos_scale = PWR_REGULATOR_VOLTAGE_SCALE3;
  cfg.ahb_divider = 2u;
  cfg.hclk_hz = UINT32_C(32000000);
  g_clk_mock_latency = FLASH_LATENCY_0;
  g_clk_mock_delay = FLASH_PROGRAMMING_DELAY_0;
  g_clk_mock_latency_at_vos = UINT32_MAX;
  g_clk_mock_delay_at_vos = UINT32_MAX;
  (void)stm32h7_variant_clock_init(&cfg);
  TEST_CHECK(g_clk_mock_latency_at_vos == FLASH_LATENCY_1);
  TEST_CHECK(g_clk_mock_delay_at_vos == FLASH_PROGRAMMING_DELAY_1);
  TEST_CHECK(g_clk_mock_latency == FLASH_LATENCY_0);
  TEST_CHECK(g_clk_mock_delay == FLASH_PROGRAMMING_DELAY_0);

  /* R1-P1-1: FLASH->ACR readback mismatch traps in CLOCK_STAGE_BUS_FLASH */
  g_clk_mock_latency = FLASH_LATENCY_0;
  g_clk_mock_delay = FLASH_PROGRAMMING_DELAY_0;
  g_clk_mock_acr_ro = true;
  TEST_CHECK(run_expect_clock_fail(&cfg, CLOCK_STAGE_BUS_FLASH) == 0);
  g_clk_mock_acr_ro = false;

  init_valid_hsi_cfg(&cfg);
  cfg.vos_scale = PWR_REGULATOR_VOLTAGE_SCALE0; /* 64 MHz @ VOS0 lowers to L0/D0 */
  g_clk_mock_latency = FLASH_LATENCY_2;
  g_clk_mock_delay = FLASH_PROGRAMMING_DELAY_2;
  g_clk_mock_latency_at_vos = UINT32_MAX;
  g_clk_mock_delay_at_vos = UINT32_MAX;
  g_clk_mock_latency_at_clkcfg = UINT32_MAX;
  g_clk_mock_delay_at_clkcfg = UINT32_MAX;
  (void)stm32h7_variant_clock_init(&cfg);
  TEST_CHECK(g_clk_mock_latency_at_vos == FLASH_LATENCY_2);
  TEST_CHECK(g_clk_mock_delay_at_vos == FLASH_PROGRAMMING_DELAY_2);
  TEST_CHECK(g_clk_mock_latency_at_clkcfg == FLASH_LATENCY_2);
  TEST_CHECK(g_clk_mock_delay_at_clkcfg == FLASH_PROGRAMMING_DELAY_2);
  TEST_CHECK(g_clk_mock_latency == FLASH_LATENCY_0);
  TEST_CHECK(g_clk_mock_delay == FLASH_PROGRAMMING_DELAY_0);

  /* 6. H723 forbids_vos0_rev_y == false allows Rev Y VOS0;
   *    setting forbid_vos0_rev_y = true traps in CLOCK_STAGE_VOS.
   */
  TEST_CHECK(!g_h723_test_clock_variant_ops.forbid_vos0_rev_y);
  TEST_CHECK(g_h723_test_clock_variant_ops.clear_vos0_overdrive == NULL);
  g_clk_mock_rev_id = REV_ID_Y;
  (void)stm32h7_variant_clock_init(&cfg);
  TEST_CHECK(stm32h7_variant_core_clock_hz() == UINT32_C(64000000));
  {
    stm32h7_clock_variant_ops_t forbid_ops = g_h723_test_clock_variant_ops;
    forbid_ops.forbid_vos0_rev_y = true;
    g_clock_failure = 0;
    g_clk_mock_trap_active = true;
    if (setjmp(g_clk_mock_trap_buf) == 0)
      {
        clock_configure_vos(&forbid_ops, &cfg);
        g_clk_mock_trap_active = false;
        return 1;
      }
    g_clk_mock_trap_active = false;
    TEST_CHECK(g_clock_failure == CLOCK_STAGE_VOS);
  }
  g_clk_mock_rev_id = REV_ID_V;

  /* Verify NULL cfg still publishes g_core_clock_hz (non-zero HSI fallback) */
  g_core_clock_hz = 0u;
  (void)stm32h7_variant_clock_init(NULL);
  TEST_CHECK(stm32h7_variant_core_clock_hz() == UINT32_C(64000000));

  /* 7. W1-P2-8: invalid divider fails fast */
  init_valid_hsi_cfg(&cfg);
  cfg.ahb_divider = 3u;
  TEST_CHECK(run_expect_clock_fail(&cfg, CLOCK_STAGE_BUS_FLASH) == 0);

  /* 8. W1-P2-9: CSI PLL source enables RCC_OSCILLATORTYPE_CSI; invalid mux fails */
  init_valid_hsi_cfg(&cfg);
  cfg.sysclk_source = RCC_SYSCLKSOURCE_PLLCLK;
  cfg.pll_source = RCC_PLLSOURCE_CSI;
  cfg.pll1_m = 2u;
  cfg.pll1_n = 100u;
  cfg.pll1_p = 2u;
  cfg.cpu_hz = UINT32_C(64000000);
  g_clk_mock_osc_types = 0u;
  (void)stm32h7_variant_clock_init(&cfg);
  TEST_CHECK((g_clk_mock_osc_types & RCC_OSCILLATORTYPE_CSI) != 0u);

  init_valid_hsi_cfg(&cfg);
  cfg.usb_source = (stm32h7_usb_clock_source)99u;
  TEST_CHECK(run_expect_clock_fail(&cfg, CLOCK_STAGE_PERIPH_MUX) == 0);

  /* 9. M1: clock_stop_all_plls() clears reset-default DIV{P,Q,R}{2,3}EN
   *    (0x01FF0000) so PLL3R-only init leaves DIVP3EN/DIVQ3EN == 0 (allowing
   *    stm32h7_pll3r_reconfigure()), and clock_setup_pll3() requests
   *    RCC_PERIPHCLK_PLL3_DIV{P,Q} whenever pll3_p/pll3_q != 0.
   */
  init_valid_hsi_cfg(&cfg);
  cfg.pll3_m = 4u; /* 64 MHz / 4 = 16 MHz ref */
  cfg.pll3_n = 20u; /* 320 MHz VCO */
  cfg.pll3_p = 0u;
  cfg.pll3_q = 0u;
  cfg.pll3_r = 10u; /* PLL3R-only */
  g_clk_mock_pllcfgr = UINT32_C(0x01FF0000);
  g_clk_mock_pllcfgr_before_periph = UINT32_C(0xFFFFFFFF);
  g_clk_mock_periph_sel = 0u;
  (void)stm32h7_variant_clock_init(&cfg);
  TEST_CHECK((g_clk_mock_pllcfgr_before_periph &
              (RCC_PLL2_DIVP | RCC_PLL2_DIVQ | RCC_PLL2_DIVR |
               RCC_PLL3_DIVP | RCC_PLL3_DIVQ | RCC_PLL3_DIVR)) == 0u);
  TEST_CHECK((g_clk_mock_periph_sel &
              (RCC_PERIPHCLK_PLL3_DIVP | RCC_PERIPHCLK_PLL3_DIVQ |
               RCC_PERIPHCLK_PLL3_DIVR)) == RCC_PERIPHCLK_PLL3_DIVR);
  TEST_CHECK((g_clk_mock_pllcfgr &
              (RCC_PLL3_DIVP | RCC_PLL3_DIVQ | RCC_PLL3_DIVR)) ==
             RCC_PLL3_DIVR);
  TEST_CHECK(g_clk_mock_pll3_configured);

  cfg.pll3_p = 2u;
  cfg.pll3_q = 4u;
  cfg.pll3_r = 10u;
  g_clk_mock_pllcfgr = UINT32_C(0x01FF0000);
  g_clk_mock_periph_sel = 0u;
  (void)stm32h7_variant_clock_init(&cfg);
  TEST_CHECK((g_clk_mock_periph_sel &
              (RCC_PERIPHCLK_PLL3_DIVP | RCC_PERIPHCLK_PLL3_DIVQ |
               RCC_PERIPHCLK_PLL3_DIVR)) ==
             (RCC_PERIPHCLK_PLL3_DIVP | RCC_PERIPHCLK_PLL3_DIVQ |
              RCC_PERIPHCLK_PLL3_DIVR));
  TEST_CHECK((g_clk_mock_pllcfgr &
              (RCC_PLL3_DIVP | RCC_PLL3_DIVQ | RCC_PLL3_DIVR)) ==
             (RCC_PLL3_DIVP | RCC_PLL3_DIVQ | RCC_PLL3_DIVR));

  /* 10. Unified 3-layer PLL3 contract:
   *  (a) Manual shared VCO3-only (pll3_m/n != 0, pll3_p/q/r == 0) programs
   *      VCO3 directly while leaving DIV{P,Q,R}3EN == 0 and marks PLL3
   *      configured so runtime stm32h7_pll3r_reconfigure() succeeds.
   */
  init_valid_hsi_cfg(&cfg);
  cfg.pll3_m = 4u;  /* 64 MHz / 4 = 16 MHz -> VCIRANGE_3 */
  cfg.pll3_n = 20u; /* 320 MHz -> VCOWIDE */
  cfg.pll3_p = 0u;
  cfg.pll3_q = 0u;
  cfg.pll3_r = 0u;
  g_clk_mock_pllcfgr = UINT32_C(0x01FF0000);
  g_clk_mock_periph_sel = 0u;
  g_clk_mock_pll3_vco_calls = 0u;
  g_clk_mock_pll3_vco_m = 0u;
  g_clk_mock_pll3_vco_n = 0u;
  g_clk_mock_pll3_vco_rge = UINT32_MAX;
  g_clk_mock_pll3_vco_sel = UINT32_MAX;
  g_clk_mock_pll3_vco_fracn = UINT32_MAX;
  g_clk_mock_pll3_vco_frac_disabled = false;
  (void)stm32h7_variant_clock_init(&cfg);
  TEST_CHECK((g_clk_mock_periph_sel &
              (RCC_PERIPHCLK_PLL3_DIVP | RCC_PERIPHCLK_PLL3_DIVQ |
               RCC_PERIPHCLK_PLL3_DIVR)) == 0u);
  TEST_CHECK((g_clk_mock_pllcfgr &
              (RCC_PLL3_DIVP | RCC_PLL3_DIVQ | RCC_PLL3_DIVR)) == 0u);
  TEST_CHECK(g_clk_mock_pll3_vco_calls == 1u);
  TEST_CHECK(g_clk_mock_pll3_vco_m == 4u && g_clk_mock_pll3_vco_n == 20u);
  TEST_CHECK(g_clk_mock_pll3_vco_rge == RCC_PLL3VCIRANGE_3 &&
             g_clk_mock_pll3_vco_sel == RCC_PLL3VCOWIDE);
  TEST_CHECK(g_clk_mock_pll3_vco_frac_disabled &&
             g_clk_mock_pll3_vco_fracn == 0u);
  TEST_CHECK(g_clk_mock_pll3_configured);

  /*  (b) Standalone pll3_q != 0 (usb_source == NONE) enables DIVQ3EN only */
  init_valid_hsi_cfg(&cfg);
  cfg.pll3_m = 4u;
  cfg.pll3_n = 20u;
  cfg.pll3_q = 8u;
  g_clk_mock_pllcfgr = UINT32_C(0x01FF0000);
  g_clk_mock_periph_sel = 0u;
  g_clk_mock_pll3_vco_calls = 0u;
  (void)stm32h7_variant_clock_init(&cfg);
  TEST_CHECK(g_clk_mock_pll3_vco_calls == 0u);
  TEST_CHECK((g_clk_mock_periph_sel &
              (RCC_PERIPHCLK_PLL3_DIVP | RCC_PERIPHCLK_PLL3_DIVQ |
               RCC_PERIPHCLK_PLL3_DIVR)) == RCC_PERIPHCLK_PLL3_DIVQ);
  TEST_CHECK((g_clk_mock_pllcfgr &
              (RCC_PLL3_DIVP | RCC_PLL3_DIVQ | RCC_PLL3_DIVR)) ==
             RCC_PLL3_DIVQ);
  TEST_CHECK(g_clk_mock_pll3_configured);

  /*  (c) Malformed partial PLL3 dividers trap fail-closed in PERIPH_MUX */
  init_valid_hsi_cfg(&cfg);
  cfg.pll3_r = 10u; /* pll3_m == 0, pll3_n == 0 */
  TEST_CHECK(run_expect_clock_fail(&cfg, CLOCK_STAGE_PERIPH_MUX) == 0);

  init_valid_hsi_cfg(&cfg);
  cfg.pll3_m = 4u;
  cfg.pll3_q = 8u; /* pll3_n == 0 */
  TEST_CHECK(run_expect_clock_fail(&cfg, CLOCK_STAGE_PERIPH_MUX) == 0);

  init_valid_hsi_cfg(&cfg);
  cfg.pll3_m = 4u; /* pll3_n == 0 */
  TEST_CHECK(run_expect_clock_fail(&cfg, CLOCK_STAGE_PERIPH_MUX) == 0);

  init_valid_hsi_cfg(&cfg);
  cfg.pll3_n = 20u; /* pll3_m == 0 */
  TEST_CHECK(run_expect_clock_fail(&cfg, CLOCK_STAGE_PERIPH_MUX) == 0);

  init_valid_hsi_cfg(&cfg);
  cfg.pll3_p = 2u; /* pll3_m == 0, pll3_n == 0 */
  TEST_CHECK(run_expect_clock_fail(&cfg, CLOCK_STAGE_PERIPH_MUX) == 0);

  /*  (d) H1-B: Malformed partial PLL2 VCO dividers trap fail-closed in PERIPH_MUX */
  init_valid_hsi_cfg(&cfg);
  cfg.pll2_m = 4u; /* pll2_n == 0, no PLL2 outputs/mux */
  TEST_CHECK(run_expect_clock_fail(&cfg, CLOCK_STAGE_PERIPH_MUX) == 0);

  init_valid_hsi_cfg(&cfg);
  cfg.pll2_n = 20u; /* pll2_m == 0, no PLL2 outputs/mux */
  TEST_CHECK(run_expect_clock_fail(&cfg, CLOCK_STAGE_PERIPH_MUX) == 0);

  init_valid_hsi_cfg(&cfg);
  cfg.pll2_m = 4u;
  cfg.pll2_n = 20u; /* no pll2_p/q/r and no PLL2 peripheral mux */
  TEST_CHECK(run_expect_clock_fail(&cfg, CLOCK_STAGE_PERIPH_MUX) == 0);

  init_valid_hsi_cfg(&cfg);
  cfg.pll2_p = 2u; /* pll2_m == 0, pll2_n == 0 */
  TEST_CHECK(run_expect_clock_fail(&cfg, CLOCK_STAGE_PERIPH_MUX) == 0);

  /* 11. D1: Dynamic CRS USB1/USB2 SOF sync source selection
   *  (a) CRS disabled (usb_crs_sync == false): safe no-op, never touches CRS
   */
  init_valid_hsi_cfg(&cfg);
  cfg.usb_source = STM32H7_USB_CLK_NONE;
  cfg.usb_crs_sync = false;
  CRS->CR = UINT32_C(0x12345678);
  CRS->CFGR = UINT32_C(0x0022BB7F);
  g_clk_mock_crs_config_calls = 0u;
  g_clk_mock_crs_cfgr_writes = 0u;
  (void)stm32h7_variant_clock_init(&cfg);
  TEST_CHECK(g_clk_mock_crs_config_calls == 0u);
  stm32h7_clock_select_usb_crs_sync(RCC_CRS_SYNC_SOURCE_USB1);
  stm32h7_clock_select_usb_crs_sync(RCC_CRS_SYNC_SOURCE_USB2);
  TEST_CHECK(g_clk_mock_crs_cfgr_writes == 0u);
  TEST_CHECK(CRS->CR == UINT32_C(0x12345678));
  TEST_CHECK(CRS->CFGR == UINT32_C(0x0022BB7F));

  /*  (b) CRS enabled (HSI48 + usb_crs_sync): updates SYNCSRC with CEN == 0
   *      during write, restores CEN == 1, preserves non-SYNCSRC CFGR bits,
   *      skips redundant writes, and rejects non-USB sync sources.
   */
  init_valid_hsi_cfg(&cfg);
  cfg.usb_source = STM32H7_USB_CLK_HSI48;
  cfg.usb_crs_sync = true;
  CRS->CR = 0u;
  CRS->CFGR = 0u;
  g_clk_mock_crs_config_calls = 0u;
  g_clk_mock_crs_cfgr_writes = 0u;
  (void)stm32h7_variant_clock_init(&cfg);
  TEST_CHECK(g_clk_mock_crs_config_calls == 1u);
  TEST_CHECK((CRS->CR & (CRS_CR_AUTOTRIMEN | CRS_CR_CEN)) ==
             (CRS_CR_AUTOTRIMEN | CRS_CR_CEN));
  TEST_CHECK((CRS->CFGR & CRS_CFGR_SYNCSRC) == RCC_CRS_SYNC_SOURCE_USB1);

  /* Already matching USB1 -> no-op (zero CFGR writes) */
  stm32h7_clock_select_usb_crs_sync(RCC_CRS_SYNC_SOURCE_USB1);
  TEST_CHECK(g_clk_mock_crs_cfgr_writes == 0u);

  /* Switch USB1 -> USB2: CEN must be 0 during CFGR write and restored to 1 */
  {
    uint32_t non_src_bits = CRS->CFGR & ~CRS_CFGR_SYNCSRC;
    g_clk_mock_crs_cr_at_cfgr_write = UINT32_MAX;
    stm32h7_clock_select_usb_crs_sync(RCC_CRS_SYNC_SOURCE_USB2);
    TEST_CHECK(g_clk_mock_crs_cfgr_writes == 1u);
    TEST_CHECK((g_clk_mock_crs_cr_at_cfgr_write & CRS_CR_CEN) == 0u);
    TEST_CHECK((CRS->CR & (CRS_CR_AUTOTRIMEN | CRS_CR_CEN)) ==
               (CRS_CR_AUTOTRIMEN | CRS_CR_CEN));
    TEST_CHECK((CRS->CFGR & CRS_CFGR_SYNCSRC) == RCC_CRS_SYNC_SOURCE_USB2);
    TEST_CHECK((CRS->CFGR & ~CRS_CFGR_SYNCSRC) == non_src_bits);

    /* Switch USB2 -> USB1 */
    g_clk_mock_crs_cr_at_cfgr_write = UINT32_MAX;
    stm32h7_clock_select_usb_crs_sync(RCC_CRS_SYNC_SOURCE_USB1);
    TEST_CHECK(g_clk_mock_crs_cfgr_writes == 2u);
    TEST_CHECK((g_clk_mock_crs_cr_at_cfgr_write & CRS_CR_CEN) == 0u);
    TEST_CHECK((CRS->CR & (CRS_CR_AUTOTRIMEN | CRS_CR_CEN)) ==
               (CRS_CR_AUTOTRIMEN | CRS_CR_CEN));
    TEST_CHECK((CRS->CFGR & CRS_CFGR_SYNCSRC) == RCC_CRS_SYNC_SOURCE_USB1);
    TEST_CHECK((CRS->CFGR & ~CRS_CFGR_SYNCSRC) == non_src_bits);
  }

  /* Invalid sync sources are rejected as safe no-ops */
  stm32h7_clock_select_usb_crs_sync(RCC_CRS_SYNC_SOURCE_PIN);
  stm32h7_clock_select_usb_crs_sync(RCC_CRS_SYNC_SOURCE_LSE);
  stm32h7_clock_select_usb_crs_sync(UINT32_C(0xFFFFFFFF));
  TEST_CHECK(g_clk_mock_crs_cfgr_writes == 2u);
  TEST_CHECK((CRS->CFGR & CRS_CFGR_SYNCSRC) == RCC_CRS_SYNC_SOURCE_USB1);

  return 0;
}
