/* STM32H7 shared HAL-First supply, PLL1/2/3, Flash & peripheral clock engine */
#include <nuttx/config.h>
#include <nuttx/irq.h>
#include <arch/chip/stm32h7_clock.h>
#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/platform.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stm32h7_cmsis.h>
#include <stm32h7xx_ll_pwr.h>
#include <stm32h7xx_ll_rcc.h>

#include "stm32h7_boot_internal.h"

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

typedef struct div_map_entry
{
  uint16_t div;
  uint32_t hal_val;
} div_map_entry;

typedef struct pll_range_codes
{
  uint32_t vci_0;
  uint32_t vci_1;
  uint32_t vci_2;
  uint32_t vci_3;
  uint32_t vco_med;
  uint32_t vco_wide;
} pll_range_codes;

typedef struct clock_usage_flags
{
  bool use_pll1;
  bool use_pll2;
  bool use_pll3;
  bool use_hse;
  bool use_hsi48;
  bool use_csi;
} clock_usage_flags;

/* Board crystal frequency populated strictly from board clock config */
uint32_t g_stm32h7_hse_hz = 0u;

static volatile enum stm32h7_clock_stage g_clock_failure;
static uint32_t g_core_clock_hz;
static bool g_crs_enabled;
static RCC_OscInitTypeDef g_osc_init;
static RCC_ClkInitTypeDef g_clk_init;
static RCC_PeriphCLKInitTypeDef g_periph_init;

static void clock_publish_core_hz(void)
{
  (void)HAL_RCC_GetHCLKFreq();
  __atomic_store_n(&g_core_clock_hz, SystemCoreClock, __ATOMIC_RELEASE);
}

static __attribute__((noreturn)) void clock_failed(enum stm32h7_clock_stage stage)
{
  g_clock_failure = stage;
  for (;;)
    {
      __NOP();
    }
}

/* Pre-.bss/.data supply commit: Run* mode forbids SRAM stack writes prior to
 * PWR->CR3 SCUEN lock (RM0433 §6.6 / RM0468 §6.6). Uses only r0-r3/ip.
 */
#if defined(__arm__) && defined(__NuttX__)
_Static_assert(sizeof(((const stm32h7_clock_config_t *)0)->supply_mode) == 4u,
               "supply_mode must be 32-bit for naked Thumb-2 ldr");
_Static_assert(offsetof(stm32h7_clock_config_t, supply_mode) < 4096u &&
               (offsetof(stm32h7_clock_config_t, supply_mode) & 3u) == 0u,
               "supply_mode offset must fit aligned Thumb-2 ldr imm12");
_Static_assert(STM32H7_SUPPLY_LDO == 0u &&
               STM32H7_SUPPLY_EXTERNAL_BYPASS == 1u,
               "supply_mode enum values mismatch naked asm");
_Static_assert(offsetof(PWR_TypeDef, CSR1) < 4096u &&
               offsetof(PWR_TypeDef, CR3) < 4096u,
               "PWR offsets must fit Thumb-2 ldr/str imm12");

__attribute__((naked, no_instrument_function))
void stm32h7_variant_supply_init(void)
{
  __asm__ volatile (
#  ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
    "ldr   r0, =g_stm32h7_clock_config\n"
    "ldr   r2, [r0, #%c[mode_off]]\n"
    "cmp   r2, #%c[mode_ldo]\n"
    "beq   1f\n"
    "cmp   r2, #%c[mode_bypass]\n"
    "bne   9f\n"
    "mov   r1, #%c[ll_bypass]\n"
    "b     2f\n"
    "1:\n"
    "mov   r1, #%c[ll_ldo]\n"
    "2:\n"
#  else
    "mov   r1, #%c[ll_ldo]\n"
#  endif
    "ldr   r0, =%c[pwr_base]\n"
    "ldr   r2, [r0, #%c[cr3_off]]\n"
    "tst   r2, #%c[scuen]\n"
    "beq   3f\n"
    "ldr   r3, =%c[sup_mask]\n"
    "bic   r2, r2, r3\n"
    "orr   r2, r2, r1\n"
    "str   r2, [r0, #%c[cr3_off]]\n"
    "b     4f\n"
    "3:\n"
    "ldr   r3, =%c[sup_mask]\n"
    "and   r2, r2, r3\n"
    "cmp   r2, r1\n"
    "bne   9f\n"
    "4:\n"
    "dsb   sy\n"
    "mov   ip, #0x100000\n"
    "5:\n"
    "ldr   r3, [r0, #%c[csr1_off]]\n"
    "tst   r3, #%c[actvosrdy]\n"
    "bne   6f\n"
    "subs  ip, ip, #1\n"
    "bne   5b\n"
    "9:\n"
    "nop\n"
    "b     9b\n"
    "6:\n"
    "bx    lr\n"
    :
    :
#  ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
      [mode_off]    "i"(offsetof(stm32h7_clock_config_t, supply_mode)),
      [mode_ldo]    "i"(STM32H7_SUPPLY_LDO),
      [mode_bypass] "i"(STM32H7_SUPPLY_EXTERNAL_BYPASS),
      [ll_bypass]   "i"(LL_PWR_EXTERNAL_SOURCE_SUPPLY),
#  endif
      [ll_ldo]      "i"(LL_PWR_LDO_SUPPLY),
      [pwr_base]    "i"(PWR_BASE),
      [cr3_off]     "i"(offsetof(PWR_TypeDef, CR3)),
      [csr1_off]    "i"(offsetof(PWR_TypeDef, CSR1)),
      [scuen]       "i"(PWR_CR3_SCUEN),
      [sup_mask]    "i"(PWR_SUPPLY_CONFIG_MASK),
      [actvosrdy]   "i"(PWR_CSR1_ACTVOSRDY)
  );
}
#else
__attribute__((no_instrument_function))
void stm32h7_variant_supply_init(void)
{
  uint32_t timeout = UINT32_C(0x100000);
  uint32_t supply = LL_PWR_LDO_SUPPLY;

#  ifdef CONFIG_TYPED_DRIVER_FRAMEWORK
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
#  endif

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

  __DSB();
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
#endif

uint32_t stm32h7_variant_core_clock_hz(void)
{
  uint32_t hz = __atomic_load_n(&g_core_clock_hz, __ATOMIC_ACQUIRE);

  if (hz != 0u)
    {
      return hz;
    }

  (void)HAL_RCC_GetHCLKFreq();
  return SystemCoreClock;
}

bool stm32h7_clock_compute_flash_timing(const stm32h7_clock_variant_ops_t *ops,
                                        uint32_t vos_scale,
                                        uint32_t hclk_hz,
                                        uint32_t *out_latency,
                                        uint32_t *out_delay)
{
  size_t i;

  if (ops == NULL || ops->flash_ws_table == NULL || hclk_hz == 0u ||
      out_latency == NULL || out_delay == NULL)
    {
      return false;
    }

  for (i = 0u; i < ops->flash_ws_count; i++)
    {
      const stm32h7_flash_ws_row *row = &ops->flash_ws_table[i];
      if (row->vos_scale == vos_scale && hclk_hz <= row->max_hclk_hz)
        {
          *out_latency = row->latency;
          *out_delay   = row->delay;
          return true;
        }
    }

  return false;
}

static uint32_t map_div_or_fail(const div_map_entry *tbl,
                                size_t count,
                                uint32_t div,
                                enum stm32h7_clock_stage stage)
{
  size_t i;

  for (i = 0u; i < count; i++)
    {
      if ((uint32_t)tbl[i].div == div)
        {
          return tbl[i].hal_val;
        }
    }

  clock_failed(stage);
}

static uint32_t pll_ref_hz(uint32_t pll_source,
                           uint32_t div_m,
                           enum stm32h7_clock_stage stage)
{
  uint32_t src_hz;

  if (div_m < 1u || div_m > 63u)
    {
      clock_failed(stage);
    }

  switch (pll_source)
    {
      case RCC_PLLSOURCE_HSE:
        src_hz = g_stm32h7_hse_hz;
        break;
      case RCC_PLLSOURCE_HSI:
        src_hz = (uint32_t)HSI_VALUE;
        break;
      case RCC_PLLSOURCE_CSI:
        src_hz = (uint32_t)CSI_VALUE;
        break;
      default:
        clock_failed(stage);
    }

  if (src_hz == 0u)
    {
      clock_failed(stage);
    }

  return src_hz / div_m;
}

static void validate_pll_dividers(uint32_t m, uint32_t n,
                                  uint32_t p, uint32_t q, uint32_t r,
                                  bool need_p, bool need_q, bool need_r,
                                  enum stm32h7_clock_stage stage)
{
  if (m < 1u || m > 63u || n < 4u || n > 512u ||
      p > 128u || q > 128u || r > 128u ||
      (need_p && p < 1u) || (need_q && q < 1u) || (need_r && r < 1u))
    {
      clock_failed(stage);
    }
}

static void compute_pll_ranges(uint32_t in_hz, uint64_t vco_hz,
                               const pll_range_codes *codes,
                               uint32_t *out_rge, uint32_t *out_vcosel)
{
  *out_rge = in_hz >= UINT32_C(8000000) ? codes->vci_3 :
             in_hz >= UINT32_C(4000000) ? codes->vci_2 :
             in_hz >= UINT32_C(2000000) ? codes->vci_1 :
                                          codes->vci_0;
  *out_vcosel = (in_hz < UINT32_C(2000000) && vco_hz <= UINT64_C(420000000)) ?
                codes->vco_med : codes->vco_wide;
}

static void flash_set_program_delay_checked(uint32_t delay)
{
  __HAL_FLASH_SET_PROGRAM_DELAY(delay);
  if (__HAL_FLASH_GET_PROGRAM_DELAY() != delay)
    {
      clock_failed(CLOCK_STAGE_BUS_FLASH);
    }
}

static void flash_set_latency_checked(uint32_t latency, uint32_t delay)
{
  __HAL_FLASH_SET_LATENCY(latency);
  flash_set_program_delay_checked(delay);
  if (__HAL_FLASH_GET_LATENCY() != latency)
    {
      clock_failed(CLOCK_STAGE_BUS_FLASH);
    }
}

static void clock_park_on_hsi(void)
{
  if (__HAL_RCC_GET_SYSCLK_SOURCE() == RCC_SYSCLKSOURCE_STATUS_HSI)
    {
      clock_publish_core_hz();
      return;
    }

  memset(&g_osc_init, 0, sizeof(g_osc_init));
  memset(&g_clk_init, 0, sizeof(g_clk_init));
  g_osc_init.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
  g_osc_init.HSIState            = RCC_HSI_DIV1;
  g_osc_init.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  g_osc_init.PLL.PLLState        = RCC_PLL_NONE;
  if (HAL_RCC_OscConfig(&g_osc_init) != HAL_OK)
    {
      clock_failed(CLOCK_STAGE_SAFE_HSI);
    }

  g_clk_init.ClockType    = RCC_CLOCKTYPE_SYSCLK;
  g_clk_init.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  if (HAL_RCC_ClockConfig(&g_clk_init, FLASH_LATENCY_DEFAULT) != HAL_OK)
    {
      clock_failed(CLOCK_STAGE_SAFE_HSI);
    }

  clock_publish_core_hz();
}

static void clock_stop_all_plls(void)
{
  uint32_t timeout = UINT32_C(1000000);

  stm32h7_clock_mark_pll3_configured(false);
  __HAL_RCC_PLL_DISABLE();
  __HAL_RCC_PLL2_DISABLE();
  __HAL_RCC_PLL3_DISABLE();
  while (__HAL_RCC_GET_FLAG(RCC_FLAG_PLLRDY) != 0u ||
         __HAL_RCC_GET_FLAG(RCC_FLAG_PLL2RDY) != 0u ||
         __HAL_RCC_GET_FLAG(RCC_FLAG_PLL3RDY) != 0u)
    {
      if (--timeout == 0u)
        {
          clock_failed(CLOCK_STAGE_PLL_STOP);
        }
    }

  /* RM0433/RM0468 §8.7.12: RCC->PLLCFGR resets with DIV{P,Q,R}{2,3}EN = 1;
   * clear while PLL2/PLL3 are stopped so only configured outputs are enabled.
   */
  __HAL_RCC_PLL2CLKOUT_DISABLE(RCC_PLL2_DIVP | RCC_PLL2_DIVQ | RCC_PLL2_DIVR);
  __HAL_RCC_PLL3CLKOUT_DISABLE(RCC_PLL3_DIVP | RCC_PLL3_DIVQ | RCC_PLL3_DIVR);
}

static void clock_analyze_usage(const stm32h7_clock_config_t *cfg,
                                clock_usage_flags *out)
{
  bool any_pll;

  out->use_pll1 = (cfg->sysclk_source == RCC_SYSCLKSOURCE_PLLCLK);
  out->use_pll2 = (cfg->sdmmc_source == STM32H7_SDMMC_CLK_PLL2R) ||
                  (cfg->fmc_source == STM32H7_FMC_CLK_PLL2R) ||
                  (cfg->ospi_source == STM32H7_OSPI_CLK_PLL2R) ||
                  (cfg->adc_source == STM32H7_ADC_CLK_PLL2P) ||
                  (cfg->fdcan_source == STM32H7_FDCAN_CLK_PLL2Q) ||
                  (cfg->pll2_p != 0u) || (cfg->pll2_q != 0u) ||
                  (cfg->pll2_r != 0u);
  if (!out->use_pll2 && (cfg->pll2_m != 0u || cfg->pll2_n != 0u))
    {
      clock_failed(CLOCK_STAGE_PERIPH_MUX);
    }
  out->use_pll3 = (cfg->usb_source == STM32H7_USB_CLK_PLL3Q) ||
                  (cfg->i2c1235_source == STM32H7_I2C1235_CLK_PLL3R) ||
                  (cfg->i2c4_source == STM32H7_I2C4_CLK_PLL3R) ||
                  (cfg->adc_source == STM32H7_ADC_CLK_PLL3R) ||
                  (cfg->pll3_m != 0u) || (cfg->pll3_n != 0u) ||
                  (cfg->pll3_p != 0u) || (cfg->pll3_q != 0u) ||
                  (cfg->pll3_r != 0u);
  out->use_hsi48 = (cfg->usb_source == STM32H7_USB_CLK_HSI48) ||
                   (cfg->rng_source == STM32H7_RNG_CLK_HSI48);

  any_pll = out->use_pll1 || out->use_pll2 || out->use_pll3;
  out->use_csi = (any_pll && cfg->pll_source == RCC_PLLSOURCE_CSI) ||
                 (cfg->sysclk_source == RCC_SYSCLKSOURCE_CSI) ||
                 (cfg->i2c1235_source == STM32H7_I2C1235_CLK_CSI) ||
                 (cfg->i2c4_source == STM32H7_I2C4_CLK_CSI);
  out->use_hse = (any_pll && cfg->pll_source == RCC_PLLSOURCE_HSE) ||
                 (cfg->sysclk_source == RCC_SYSCLKSOURCE_HSE) ||
                 (cfg->fdcan_source == STM32H7_FDCAN_CLK_HSE);
}

static void clock_configure_vos(const stm32h7_clock_variant_ops_t *ops,
                                const stm32h7_clock_config_t *cfg)
{
  uint32_t pre_hclk_hz = (cfg->hclk_hz > (uint32_t)HSI_VALUE)
                           ? cfg->hclk_hz
                           : (uint32_t)HSI_VALUE;
  uint32_t pre_latency = FLASH_LATENCY_DEFAULT;
  uint32_t pre_delay = FLASH_PROGRAMMING_DELAY_2;
  uint32_t cur_latency;
  uint32_t cur_delay;

  /* RM0433 / ES0392: sub-series hook flags Rev Y silicon forbidding VOS0 */
  if (ops->forbid_vos0_rev_y &&
      cfg->vos_scale == PWR_REGULATOR_VOLTAGE_SCALE0 &&
      HAL_GetREVID() <= REV_ID_Y)
    {
      clock_failed(CLOCK_STAGE_VOS);
    }

  /* Pre-raise LATENCY and WRHIGHFREQ for max(cfg->hclk_hz, HSI_VALUE) under
   * the target VOS scale (never lowering below live FLASH->ACR) before scaling
   * VCORE, since Flash is actively executing from 64 MHz HSI until ClockConfig.
   */
  if (!stm32h7_clock_compute_flash_timing(ops, cfg->vos_scale, pre_hclk_hz,
                                          &pre_latency, &pre_delay))
    {
      clock_failed(CLOCK_STAGE_BUS_FLASH);
    }

  cur_latency = __HAL_FLASH_GET_LATENCY();
  cur_delay = __HAL_FLASH_GET_PROGRAM_DELAY();
  if (cur_latency > pre_latency)
    {
      pre_latency = cur_latency;
    }

  if (cur_delay > pre_delay)
    {
      pre_delay = cur_delay;
    }

  if (pre_latency > cur_latency || pre_delay > cur_delay)
    {
      flash_set_latency_checked(pre_latency, pre_delay);
    }

  /* SYSCFG clock must be enabled prior to VOS0 scaling (Rev V ODEN / SYSCFG) */
  __HAL_RCC_SYSCFG_CLK_ENABLE();
  if (ops->clear_vos0_overdrive != NULL &&
      cfg->vos_scale != PWR_REGULATOR_VOLTAGE_SCALE0 &&
      !ops->clear_vos0_overdrive())
    {
      clock_failed(CLOCK_STAGE_VOS);
    }

  if (HAL_PWREx_ControlVoltageScaling(cfg->vos_scale) != HAL_OK)
    {
      clock_failed(CLOCK_STAGE_VOS);
    }
}

static void clock_configure_osc_and_pll1(const stm32h7_clock_config_t *cfg,
                                         const clock_usage_flags *usage)
{
  static const pll_range_codes k_pll1_ranges =
  {
    RCC_PLL1VCIRANGE_0, RCC_PLL1VCIRANGE_1,
    RCC_PLL1VCIRANGE_2, RCC_PLL1VCIRANGE_3,
    RCC_PLL1VCOMEDIUM,  RCC_PLL1VCOWIDE
  };

  if (usage->use_hse && cfg->hse_hz == 0u)
    {
      clock_failed(CLOCK_STAGE_OSC_PLL);
    }

  memset(&g_osc_init, 0, sizeof(g_osc_init));
  g_osc_init.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
  g_osc_init.HSIState            = RCC_HSI_DIV1;
  g_osc_init.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;

  if (usage->use_hse)
    {
      g_osc_init.OscillatorType |= RCC_OSCILLATORTYPE_HSE;
      g_osc_init.HSEState        = RCC_HSE_ON;
    }

  if (usage->use_hsi48)
    {
      g_osc_init.OscillatorType |= RCC_OSCILLATORTYPE_HSI48;
      g_osc_init.HSI48State      = RCC_HSI48_ON;
    }

  if (usage->use_csi)
    {
      g_osc_init.OscillatorType     |= RCC_OSCILLATORTYPE_CSI;
      g_osc_init.CSIState            = RCC_CSI_ON;
      g_osc_init.CSICalibrationValue = RCC_CSICALIBRATION_DEFAULT;
    }

  if (usage->use_pll1)
    {
      uint32_t pll_in_hz;
      uint64_t vco_hz;
      uint32_t pll_q;

      validate_pll_dividers(cfg->pll1_m, cfg->pll1_n,
                            cfg->pll1_p, cfg->pll1_q, 2u,
                            true, false, true, CLOCK_STAGE_OSC_PLL);
      pll_in_hz = pll_ref_hz(cfg->pll_source, cfg->pll1_m, CLOCK_STAGE_OSC_PLL);
      vco_hz    = (uint64_t)pll_in_hz * (uint64_t)cfg->pll1_n;
      if (cfg->pll1_q != 0u)
        {
          pll_q = cfg->pll1_q;
        }
      else
        {
          pll_q = (uint32_t)((vco_hz + UINT64_C(199999999)) /
                             UINT64_C(200000000));
          if (pll_q < 4u)
            {
              pll_q = 4u;
            }
          else if (pll_q > 128u)
            {
              pll_q = 128u;
            }
        }

      g_osc_init.PLL.PLLState  = RCC_PLL_ON;
      g_osc_init.PLL.PLLSource = cfg->pll_source;
      g_osc_init.PLL.PLLM      = cfg->pll1_m;
      g_osc_init.PLL.PLLN      = cfg->pll1_n;
      g_osc_init.PLL.PLLP      = cfg->pll1_p;
      g_osc_init.PLL.PLLQ      = pll_q;
      g_osc_init.PLL.PLLR      = 2u;
      g_osc_init.PLL.PLLFRACN  = 0u;
      compute_pll_ranges(pll_in_hz, vco_hz, &k_pll1_ranges,
                         &g_osc_init.PLL.PLLRGE, &g_osc_init.PLL.PLLVCOSEL);
    }
  else
    {
      g_osc_init.PLL.PLLState = RCC_PLL_NONE;
    }

  if (HAL_RCC_OscConfig(&g_osc_init) != HAL_OK)
    {
      clock_failed(CLOCK_STAGE_OSC_PLL);
    }
}

static void clock_configure_bus_and_flash(const stm32h7_clock_config_t *cfg,
                                          uint32_t flash_latency,
                                          uint32_t flash_delay)
{
  static const div_map_entry k_sysclk_divs[] =
  {
    { 1u,   RCC_SYSCLK_DIV1   }, { 2u,   RCC_SYSCLK_DIV2   },
    { 4u,   RCC_SYSCLK_DIV4   }, { 8u,   RCC_SYSCLK_DIV8   },
    { 16u,  RCC_SYSCLK_DIV16  }, { 64u,  RCC_SYSCLK_DIV64  },
    { 128u, RCC_SYSCLK_DIV128 }, { 256u, RCC_SYSCLK_DIV256 },
    { 512u, RCC_SYSCLK_DIV512 }
  };
  static const div_map_entry k_ahb_divs[] =
  {
    { 1u,   RCC_HCLK_DIV1   }, { 2u,   RCC_HCLK_DIV2   },
    { 4u,   RCC_HCLK_DIV4   }, { 8u,   RCC_HCLK_DIV8   },
    { 16u,  RCC_HCLK_DIV16  }, { 64u,  RCC_HCLK_DIV64  },
    { 128u, RCC_HCLK_DIV128 }, { 256u, RCC_HCLK_DIV256 },
    { 512u, RCC_HCLK_DIV512 }
  };
  static const div_map_entry k_apb1_divs[] =
  {
    { 1u, RCC_APB1_DIV1 }, { 2u, RCC_APB1_DIV2 }, { 4u, RCC_APB1_DIV4 },
    { 8u, RCC_APB1_DIV8 }, { 16u, RCC_APB1_DIV16 }
  };
  static const div_map_entry k_apb2_divs[] =
  {
    { 1u, RCC_APB2_DIV1 }, { 2u, RCC_APB2_DIV2 }, { 4u, RCC_APB2_DIV4 },
    { 8u, RCC_APB2_DIV8 }, { 16u, RCC_APB2_DIV16 }
  };
  static const div_map_entry k_apb3_divs[] =
  {
    { 1u, RCC_APB3_DIV1 }, { 2u, RCC_APB3_DIV2 }, { 4u, RCC_APB3_DIV4 },
    { 8u, RCC_APB3_DIV8 }, { 16u, RCC_APB3_DIV16 }
  };
  static const div_map_entry k_apb4_divs[] =
  {
    { 1u, RCC_APB4_DIV1 }, { 2u, RCC_APB4_DIV2 }, { 4u, RCC_APB4_DIV4 },
    { 8u, RCC_APB4_DIV8 }, { 16u, RCC_APB4_DIV16 }
  };

  if (cfg->sysclk_source != RCC_SYSCLKSOURCE_HSI &&
      cfg->sysclk_source != RCC_SYSCLKSOURCE_CSI &&
      cfg->sysclk_source != RCC_SYSCLKSOURCE_HSE &&
      cfg->sysclk_source != RCC_SYSCLKSOURCE_PLLCLK)
    {
      clock_failed(CLOCK_STAGE_BUS_FLASH);
    }

  memset(&g_clk_init, 0, sizeof(g_clk_init));
  g_clk_init.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                         RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2 |
                         RCC_CLOCKTYPE_D3PCLK1 | RCC_CLOCKTYPE_D1PCLK1;
  g_clk_init.SYSCLKSource   = cfg->sysclk_source;
  g_clk_init.SYSCLKDivider  = map_div_or_fail(
      k_sysclk_divs, sizeof(k_sysclk_divs) / sizeof(k_sysclk_divs[0]),
      cfg->cpu_divider, CLOCK_STAGE_BUS_FLASH);
  g_clk_init.AHBCLKDivider  = map_div_or_fail(
      k_ahb_divs, sizeof(k_ahb_divs) / sizeof(k_ahb_divs[0]),
      cfg->ahb_divider, CLOCK_STAGE_BUS_FLASH);
  g_clk_init.APB1CLKDivider = map_div_or_fail(
      k_apb1_divs, sizeof(k_apb1_divs) / sizeof(k_apb1_divs[0]),
      cfg->apb1_divider, CLOCK_STAGE_BUS_FLASH);
  g_clk_init.APB2CLKDivider = map_div_or_fail(
      k_apb2_divs, sizeof(k_apb2_divs) / sizeof(k_apb2_divs[0]),
      cfg->apb2_divider, CLOCK_STAGE_BUS_FLASH);
  g_clk_init.APB3CLKDivider = map_div_or_fail(
      k_apb3_divs, sizeof(k_apb3_divs) / sizeof(k_apb3_divs[0]),
      cfg->apb3_divider, CLOCK_STAGE_BUS_FLASH);
  g_clk_init.APB4CLKDivider = map_div_or_fail(
      k_apb4_divs, sizeof(k_apb4_divs) / sizeof(k_apb4_divs[0]),
      cfg->apb4_divider, CLOCK_STAGE_BUS_FLASH);

  if (HAL_RCC_ClockConfig(&g_clk_init, flash_latency) != HAL_OK)
    {
      clock_failed(CLOCK_STAGE_BUS_FLASH);
    }

  /* Lock RCC_CFGR.TIMPRE = 0 (2x APB rule) to match Stm32H7ClockPlan */
  LL_RCC_SetTIMPrescaler(LL_RCC_TIM_PRESCALER_TWICE);

  /* Lower WRHIGHFREQ strictly after HCLK & latency settle */
  if (flash_delay < __HAL_FLASH_GET_PROGRAM_DELAY())
    {
      flash_set_program_delay_checked(flash_delay);
    }
}

static void clock_setup_pll2(const stm32h7_clock_config_t *cfg, bool use_pll1)
{
  static const pll_range_codes k_pll2_ranges =
  {
    RCC_PLL2VCIRANGE_0, RCC_PLL2VCIRANGE_1,
    RCC_PLL2VCIRANGE_2, RCC_PLL2VCIRANGE_3,
    RCC_PLL2VCOMEDIUM,  RCC_PLL2VCOWIDE
  };
  bool need_p = (cfg->adc_source == STM32H7_ADC_CLK_PLL2P);
  bool need_q = (cfg->fdcan_source == STM32H7_FDCAN_CLK_PLL2Q);
  bool need_r = (cfg->sdmmc_source == STM32H7_SDMMC_CLK_PLL2R) ||
                (cfg->fmc_source == STM32H7_FMC_CLK_PLL2R) ||
                (cfg->ospi_source == STM32H7_OSPI_CLK_PLL2R);
  uint32_t in_hz;
  uint64_t vco_hz;

  validate_pll_dividers(cfg->pll2_m, cfg->pll2_n,
                        cfg->pll2_p, cfg->pll2_q, cfg->pll2_r,
                        need_p, need_q, need_r, CLOCK_STAGE_PERIPH_MUX);
  in_hz  = pll_ref_hz(cfg->pll_source, cfg->pll2_m, CLOCK_STAGE_PERIPH_MUX);
  vco_hz = (uint64_t)in_hz * (uint64_t)cfg->pll2_n;

  if (!use_pll1)
    {
      __HAL_RCC_PLL_PLLSOURCE_CONFIG(cfg->pll_source);
    }

  /* Request DIVP/DIVQ/DIVR explicitly so HAL enables outputs while PLL2ON=0 */
  if (cfg->pll2_p != 0u)
    {
      g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_PLL2_DIVP;
    }

  if (cfg->pll2_q != 0u)
    {
      g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_PLL2_DIVQ;
    }

  if (cfg->pll2_r != 0u)
    {
      g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_PLL2_DIVR;
    }

  g_periph_init.PLL2.PLL2M     = cfg->pll2_m;
  g_periph_init.PLL2.PLL2N     = cfg->pll2_n;
  g_periph_init.PLL2.PLL2P     = cfg->pll2_p != 0u ? cfg->pll2_p : 2u;
  g_periph_init.PLL2.PLL2Q     = cfg->pll2_q != 0u ? cfg->pll2_q : 2u;
  g_periph_init.PLL2.PLL2R     = cfg->pll2_r != 0u ? cfg->pll2_r : 2u;
  g_periph_init.PLL2.PLL2FRACN = 0u;
  compute_pll_ranges(in_hz, vco_hz, &k_pll2_ranges,
                     &g_periph_init.PLL2.PLL2RGE,
                     &g_periph_init.PLL2.PLL2VCOSEL);
}

static void clock_setup_pll3(const stm32h7_clock_config_t *cfg,
                             const clock_usage_flags *usage)
{
  static const pll_range_codes k_pll3_ranges =
  {
    RCC_PLL3VCIRANGE_0, RCC_PLL3VCIRANGE_1,
    RCC_PLL3VCIRANGE_2, RCC_PLL3VCIRANGE_3,
    RCC_PLL3VCOMEDIUM,  RCC_PLL3VCOWIDE
  };
  bool need_q = (cfg->usb_source == STM32H7_USB_CLK_PLL3Q);
  bool need_r = (cfg->i2c1235_source == STM32H7_I2C1235_CLK_PLL3R) ||
                (cfg->i2c4_source == STM32H7_I2C4_CLK_PLL3R) ||
                (cfg->adc_source == STM32H7_ADC_CLK_PLL3R);
  uint32_t in_hz;
  uint64_t vco_hz;

  validate_pll_dividers(cfg->pll3_m, cfg->pll3_n,
                        cfg->pll3_p, cfg->pll3_q, cfg->pll3_r,
                        false, need_q, need_r, CLOCK_STAGE_PERIPH_MUX);
  in_hz  = pll_ref_hz(cfg->pll_source, cfg->pll3_m, CLOCK_STAGE_PERIPH_MUX);
  vco_hz = (uint64_t)in_hz * (uint64_t)cfg->pll3_n;

  if (!usage->use_pll1 && !usage->use_pll2)
    {
      __HAL_RCC_PLL_PLLSOURCE_CONFIG(cfg->pll_source);
    }

  /* Request DIVP/DIVQ/DIVR explicitly so HAL enables outputs while PLL3ON=0 */
  if (cfg->pll3_p != 0u)
    {
      g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_PLL3_DIVP;
    }

  if (cfg->pll3_q != 0u)
    {
      g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_PLL3_DIVQ;
    }

  if (cfg->pll3_r != 0u)
    {
      g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_PLL3_DIVR;
    }

  g_periph_init.PLL3.PLL3M     = cfg->pll3_m;
  g_periph_init.PLL3.PLL3N     = cfg->pll3_n;
  g_periph_init.PLL3.PLL3P     = cfg->pll3_p != 0u ? cfg->pll3_p : 2u;
  g_periph_init.PLL3.PLL3Q     = cfg->pll3_q != 0u ? cfg->pll3_q : 2u;
  g_periph_init.PLL3.PLL3R     = cfg->pll3_r != 0u ? cfg->pll3_r : 2u;
  g_periph_init.PLL3.PLL3FRACN = 0u;
  compute_pll_ranges(in_hz, vco_hz, &k_pll3_ranges,
                     &g_periph_init.PLL3.PLL3RGE,
                     &g_periph_init.PLL3.PLL3VCOSEL);
}

static void clock_configure_pll3_vco_only(const RCC_PLL3InitTypeDef *pll3)
{
  /* RM0433/RM0468: clock_stop_all_plls() already stopped PLL3 and cleared
   * DIV{P,Q,R}3EN = 0. HAL_RCCEx_PeriphCLKConfig() skips RCCEx_PLL3_Config()
   * when no PLL3 DIVP/Q/R bit is selected, so program VCO3 registers directly
   * while keeping DIV{P,Q,R}3EN = 0 and PLL3ON = 0 until runtime
   * stm32h7_pll3r_reconfigure() activates DIVR3 + PLL3 on demand.
   */
  __HAL_RCC_PLL3_CONFIG(pll3->PLL3M, pll3->PLL3N,
                        pll3->PLL3P, pll3->PLL3Q, pll3->PLL3R);
  __HAL_RCC_PLL3_VCIRANGE(pll3->PLL3RGE);
  __HAL_RCC_PLL3_VCORANGE(pll3->PLL3VCOSEL);
  __HAL_RCC_PLL3FRACN_DISABLE();
  __HAL_RCC_PLL3FRACN_CONFIG(pll3->PLL3FRACN);
}

static void clock_select_ckper_hsi(void)
{
  g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_CKPER;
  g_periph_init.CkperClockSelection   = RCC_CLKPSOURCE_HSI;
}

static void clock_select_variant_muxes(const stm32h7_clock_variant_ops_t *ops,
                                       const stm32h7_clock_config_t *cfg,
                                       bool use_pll1)
{
  uint32_t xspi_idx = (uint32_t)cfg->ospi_source;
  uint32_t i2c_idx  = (uint32_t)cfg->i2c1235_source;

  g_periph_init.Usart16ClockSelection =
      (cfg->mux_flags & STM32H7_CLOCK_MUX_USART16910_HSI) != 0u ?
      ops->usart16_hsi : ops->usart16_pclk2;

  if (ops->set_xspi_clk_sel == NULL || xspi_idx > (uint32_t)STM32H7_OSPI_CLK_CLKP)
    {
      clock_failed(CLOCK_STAGE_PERIPH_MUX);
    }

  if (cfg->ospi_source == STM32H7_OSPI_CLK_PLL1Q && !use_pll1)
    {
      clock_failed(CLOCK_STAGE_PERIPH_MUX);
    }

  if (cfg->ospi_source == STM32H7_OSPI_CLK_CLKP)
    {
      clock_select_ckper_hsi();
    }

  g_periph_init.PeriphClockSelection |= ops->xspi_periph_clk;
  ops->set_xspi_clk_sel(&g_periph_init, ops->xspi_srcs[xspi_idx]);

  if (i2c_idx > (uint32_t)STM32H7_I2C1235_CLK_CSI)
    {
      clock_failed(CLOCK_STAGE_PERIPH_MUX);
    }

  g_periph_init.PeriphClockSelection |= ops->i2c_periph_clk;
  g_periph_init.I2c123ClockSelection  = ops->i2c_srcs[i2c_idx];
}

static void clock_select_domain_muxes(const stm32h7_clock_config_t *cfg,
                                      bool use_pll1)
{
  static const uint32_t k_i2c4_srcs[4] =
  {
    RCC_I2C4CLKSOURCE_D3PCLK1, RCC_I2C4CLKSOURCE_PLL3,
    RCC_I2C4CLKSOURCE_HSI,     RCC_I2C4CLKSOURCE_CSI
  };
  uint32_t i2c4_idx = (uint32_t)cfg->i2c4_source;

  if (i2c4_idx > (uint32_t)STM32H7_I2C4_CLK_CSI)
    {
      clock_failed(CLOCK_STAGE_PERIPH_MUX);
    }
  g_periph_init.I2c4ClockSelection = k_i2c4_srcs[i2c4_idx];

  switch (cfg->sdmmc_source)
    {
      case STM32H7_SDMMC_CLK_NONE:
        break;
      case STM32H7_SDMMC_CLK_PLL1Q:
        if (!use_pll1) { clock_failed(CLOCK_STAGE_PERIPH_MUX); }
        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_SDMMC;
        g_periph_init.SdmmcClockSelection   = RCC_SDMMCCLKSOURCE_PLL;
        break;
      case STM32H7_SDMMC_CLK_PLL2R:
        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_SDMMC;
        g_periph_init.SdmmcClockSelection   = RCC_SDMMCCLKSOURCE_PLL2;
        break;
      default:
        clock_failed(CLOCK_STAGE_PERIPH_MUX);
    }

  switch (cfg->fmc_source)
    {
      case STM32H7_FMC_CLK_D1HCLK:
        g_periph_init.FmcClockSelection = RCC_FMCCLKSOURCE_D1HCLK;
        break;
      case STM32H7_FMC_CLK_PLL1Q:
        if (!use_pll1) { clock_failed(CLOCK_STAGE_PERIPH_MUX); }
        g_periph_init.FmcClockSelection = RCC_FMCCLKSOURCE_PLL;
        break;
      case STM32H7_FMC_CLK_PLL2R:
        g_periph_init.FmcClockSelection = RCC_FMCCLKSOURCE_PLL2;
        break;
      case STM32H7_FMC_CLK_CLKP:
        clock_select_ckper_hsi();
        g_periph_init.FmcClockSelection = RCC_FMCCLKSOURCE_CLKP;
        break;
      default:
        clock_failed(CLOCK_STAGE_PERIPH_MUX);
    }

  switch (cfg->adc_source)
    {
      case STM32H7_ADC_CLK_NONE:
        break;
      case STM32H7_ADC_CLK_PLL2P:
        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_ADC;
        g_periph_init.AdcClockSelection     = RCC_ADCCLKSOURCE_PLL2;
        break;
      case STM32H7_ADC_CLK_PLL3R:
        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_ADC;
        g_periph_init.AdcClockSelection     = RCC_ADCCLKSOURCE_PLL3;
        break;
      case STM32H7_ADC_CLK_CLKP:
        clock_select_ckper_hsi();
        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_ADC;
        g_periph_init.AdcClockSelection     = RCC_ADCCLKSOURCE_CLKP;
        break;
      default:
        clock_failed(CLOCK_STAGE_PERIPH_MUX);
    }
}

static void clock_select_comm_muxes(const stm32h7_clock_config_t *cfg,
                                    bool use_pll1)
{
  switch (cfg->fdcan_source)
    {
      case STM32H7_FDCAN_CLK_NONE:
        break;
      case STM32H7_FDCAN_CLK_HSE:
        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_FDCAN;
        g_periph_init.FdcanClockSelection   = RCC_FDCANCLKSOURCE_HSE;
        break;
      case STM32H7_FDCAN_CLK_PLL1Q:
        if (!use_pll1) { clock_failed(CLOCK_STAGE_PERIPH_MUX); }
        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_FDCAN;
        g_periph_init.FdcanClockSelection   = RCC_FDCANCLKSOURCE_PLL;
        break;
      case STM32H7_FDCAN_CLK_PLL2Q:
        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_FDCAN;
        g_periph_init.FdcanClockSelection   = RCC_FDCANCLKSOURCE_PLL2;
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
        g_periph_init.RngClockSelection     = RCC_RNGCLKSOURCE_HSI48;
        break;
      case STM32H7_RNG_CLK_PLL1Q:
        if (!use_pll1) { clock_failed(CLOCK_STAGE_PERIPH_MUX); }
        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_RNG;
        g_periph_init.RngClockSelection     = RCC_RNGCLKSOURCE_PLL;
        break;
      default:
        clock_failed(CLOCK_STAGE_PERIPH_MUX);
    }

  switch (cfg->usb_source)
    {
      case STM32H7_USB_CLK_NONE:
        break;
      case STM32H7_USB_CLK_HSI48:
        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_USB;
        g_periph_init.UsbClockSelection     = RCC_USBCLKSOURCE_HSI48;
        break;
      case STM32H7_USB_CLK_PLL1Q:
        if (!use_pll1) { clock_failed(CLOCK_STAGE_PERIPH_MUX); }
        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_USB;
        g_periph_init.UsbClockSelection     = RCC_USBCLKSOURCE_PLL;
        break;
      case STM32H7_USB_CLK_PLL3Q:
        g_periph_init.PeriphClockSelection |= RCC_PERIPHCLK_USB;
        g_periph_init.UsbClockSelection     = RCC_USBCLKSOURCE_PLL3;
        break;
      default:
        clock_failed(CLOCK_STAGE_PERIPH_MUX);
    }
}

static void clock_configure_crs(uint32_t sync_source)
{
  RCC_CRSInitTypeDef crs;

  __HAL_RCC_CRS_CLK_ENABLE();
  memset(&crs, 0, sizeof(crs));
  crs.Prescaler             = RCC_CRS_SYNC_DIV1;
  crs.Source                = sync_source;
  crs.Polarity              = RCC_CRS_SYNC_POLARITY_RISING;
  crs.ReloadValue           = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(HSI48_VALUE, 1000u);
  crs.ErrorLimitValue       = RCC_CRS_ERRORLIMIT_DEFAULT;
  crs.HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT;
  HAL_RCCEx_CRSConfig(&crs);
  g_crs_enabled = true;
}

void stm32h7_clock_select_usb_crs_sync(uint32_t sync_source)
{
  uint32_t hw_src = sync_source;
  irqstate_t flags;

  if (sync_source != RCC_CRS_SYNC_SOURCE_USB1 &&
      sync_source != RCC_CRS_SYNC_SOURCE_USB2)
    {
      return;
    }

#ifdef USB2_OTG_FS
  if (sync_source == RCC_CRS_SYNC_SOURCE_USB2 &&
      HAL_GetREVID() <= REV_ID_Y)
    {
      hw_src = RCC_CRS_SYNC_SOURCE_PIN;
    }
#endif

  flags = up_irq_save();
  if (g_crs_enabled &&
      READ_BIT(CRS->CFGR, CRS_CFGR_SYNCSRC) != hw_src)
    {
      /* RM0433/RM0468: CRS->CFGR is write-protected while CEN == 1 */
      CLEAR_BIT(CRS->CR, CRS_CR_CEN);
      MODIFY_REG(CRS->CFGR, CRS_CFGR_SYNCSRC, hw_src);
      SET_BIT(CRS->CR, CRS_CR_CEN);
    }
  up_irq_restore(flags);
}

static void clock_configure_periph_clocks(const stm32h7_clock_variant_ops_t *ops,
                                          const stm32h7_clock_config_t *cfg,
                                          const clock_usage_flags *usage)
{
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
      RCC_USART234578CLKSOURCE_HSI : RCC_USART234578CLKSOURCE_D2PCLK1;
  g_periph_init.Lpuart1ClockSelection =
      (cfg->mux_flags & STM32H7_CLOCK_MUX_LPUART1_HSI) != 0u ?
      RCC_LPUART1CLKSOURCE_HSI : RCC_LPUART1CLKSOURCE_D3PCLK1;

  g_periph_init.Spi45ClockSelection =
      HAL_RCC_GetPCLK2Freq() <= ops->spi456_max_hz ?
      RCC_SPI45CLKSOURCE_D2PCLK2 : RCC_SPI45CLKSOURCE_HSI;
  g_periph_init.Spi6ClockSelection =
      HAL_RCCEx_GetD3PCLK1Freq() <= ops->spi456_max_hz ?
      RCC_SPI6CLKSOURCE_D3PCLK1 : RCC_SPI6CLKSOURCE_HSI;

  if (usage->use_pll1)
    {
      g_periph_init.Spi123ClockSelection = RCC_SPI123CLKSOURCE_PLL;
    }
  else
    {
      clock_select_ckper_hsi();
      g_periph_init.Spi123ClockSelection = RCC_SPI123CLKSOURCE_CLKP;
    }

  clock_select_variant_muxes(ops, cfg, usage->use_pll1);
  clock_select_domain_muxes(cfg, usage->use_pll1);
  clock_select_comm_muxes(cfg, usage->use_pll1);

  if (usage->use_pll2)
    {
      clock_setup_pll2(cfg, usage->use_pll1);
    }

  if (usage->use_pll3)
    {
      clock_setup_pll3(cfg, usage);
    }

  if (HAL_RCCEx_PeriphCLKConfig(&g_periph_init) != HAL_OK)
    {
      clock_failed(CLOCK_STAGE_PERIPH_MUX);
    }

  if (usage->use_pll3 &&
      cfg->pll3_p == 0u && cfg->pll3_q == 0u && cfg->pll3_r == 0u)
    {
      clock_configure_pll3_vco_only(&g_periph_init.PLL3);
    }

  stm32h7_clock_mark_pll3_configured(usage->use_pll3);

  if (cfg->usb_source == STM32H7_USB_CLK_HSI48 && cfg->usb_crs_sync)
    {
      clock_configure_crs(ops->crs_usb_sync_source);
    }
}

uint32_t stm32h7_variant_clock_init(const stm32h7_clock_config_t *cfg)
{
  const stm32h7_clock_variant_ops_t *ops = &g_stm32h7_clock_variant_ops;
  clock_usage_flags usage;
  uint32_t flash_latency = FLASH_LATENCY_DEFAULT;
  uint32_t flash_delay = FLASH_PROGRAMMING_DELAY_2;
  uint32_t hz;

  g_crs_enabled = false;
  clock_park_on_hsi();
  if (cfg == NULL)
    {
      stm32h7_clock_mark_pll3_configured(false);
      return stm32h7_variant_core_clock_hz();
    }

  g_stm32h7_hse_hz = cfg->hse_hz;
  if (!stm32h7_clock_compute_flash_timing(ops, cfg->vos_scale, cfg->hclk_hz,
                                          &flash_latency, &flash_delay))
    {
      clock_failed(CLOCK_STAGE_BUS_FLASH);
    }

  clock_stop_all_plls();
  clock_configure_vos(ops, cfg);
  clock_analyze_usage(cfg, &usage);
  clock_configure_osc_and_pll1(cfg, &usage);
  clock_configure_bus_and_flash(cfg, flash_latency, flash_delay);
  clock_configure_periph_clocks(ops, cfg, &usage);
  clock_publish_core_hz();

  hz = stm32h7_variant_core_clock_hz();
  if (cfg->cpu_hz != 0u && hz != cfg->cpu_hz)
    {
      clock_failed(CLOCK_STAGE_VERIFY);
    }

  return hz;
}
