#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_CLOCK_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_CLOCK_H

#include <arch/chip/stm32h7_variant.h>
#include <nuttx/typed/types.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum stm32h7_clock_mux_flags
{
  STM32H7_CLOCK_MUX_NONE            = 0u,
  STM32H7_CLOCK_MUX_USART16910_HSI  = 1u << 0,
  STM32H7_CLOCK_MUX_USART234578_HSI = 1u << 1,
  STM32H7_CLOCK_MUX_LPUART1_HSI     = 1u << 2
} stm32h7_clock_mux_flags;

typedef enum stm32h7_sdmmc_clock_source
{
  STM32H7_SDMMC_CLK_NONE  = 0u,
  STM32H7_SDMMC_CLK_PLL1Q = 1u,
  STM32H7_SDMMC_CLK_PLL2R = 2u
} stm32h7_sdmmc_clock_source;

typedef enum stm32h7_usb_clock_source
{
  STM32H7_USB_CLK_NONE  = 0u,
  STM32H7_USB_CLK_PLL3Q = 1u,
  STM32H7_USB_CLK_HSI48 = 2u,
  STM32H7_USB_CLK_PLL1Q = 3u
} stm32h7_usb_clock_source;

typedef enum stm32h7_fmc_clock_source
{
  STM32H7_FMC_CLK_D1HCLK = 0u,
  STM32H7_FMC_CLK_PLL1Q  = 1u,
  STM32H7_FMC_CLK_PLL2R  = 2u,
  STM32H7_FMC_CLK_CLKP   = 3u
} stm32h7_fmc_clock_source;

typedef enum stm32h7_ospi_clock_source
{
  STM32H7_OSPI_CLK_D1HCLK = 0u,
  STM32H7_OSPI_CLK_PLL1Q  = 1u,
  STM32H7_OSPI_CLK_PLL2R  = 2u,
  STM32H7_OSPI_CLK_CLKP   = 3u
} stm32h7_ospi_clock_source;

typedef enum stm32h7_i2c1235_clock_source
{
  STM32H7_I2C1235_CLK_D2PCLK1 = 0u,
  STM32H7_I2C1235_CLK_PLL3R   = 1u,
  STM32H7_I2C1235_CLK_HSI     = 2u,
  STM32H7_I2C1235_CLK_CSI     = 3u
} stm32h7_i2c1235_clock_source;

typedef enum stm32h7_i2c4_clock_source
{
  STM32H7_I2C4_CLK_D3PCLK1 = 0u,
  STM32H7_I2C4_CLK_PLL3R   = 1u,
  STM32H7_I2C4_CLK_HSI     = 2u,
  STM32H7_I2C4_CLK_CSI     = 3u
} stm32h7_i2c4_clock_source;

typedef enum stm32h7_adc_clock_source
{
  STM32H7_ADC_CLK_NONE  = 0u,
  STM32H7_ADC_CLK_PLL2P = 1u,
  STM32H7_ADC_CLK_PLL3R = 2u,
  STM32H7_ADC_CLK_CLKP  = 3u
} stm32h7_adc_clock_source;

typedef enum stm32h7_fdcan_clock_source
{
  STM32H7_FDCAN_CLK_NONE  = 0u,
  STM32H7_FDCAN_CLK_HSE   = 1u,
  STM32H7_FDCAN_CLK_PLL1Q = 2u,
  STM32H7_FDCAN_CLK_PLL2Q = 3u
} stm32h7_fdcan_clock_source;

typedef enum stm32h7_rng_clock_source
{
  STM32H7_RNG_CLK_NONE  = 0u,
  STM32H7_RNG_CLK_HSI48 = 1u,
  STM32H7_RNG_CLK_PLL1Q = 2u
} stm32h7_rng_clock_source;

typedef enum stm32h7_supply_mode
{
  STM32H7_SUPPLY_LDO             = 0u,
  STM32H7_SUPPLY_EXTERNAL_BYPASS = 1u
} stm32h7_supply_mode;

typedef struct stm32h7_clock_config_t
{
  uint32_t hse_hz;
  uint32_t cpu_hz;
  uint32_t hclk_hz;
  uint32_t cpu_divider;
  uint32_t ahb_divider;
  uint32_t apb1_divider;
  uint32_t apb2_divider;
  uint32_t apb3_divider;
  uint32_t apb4_divider;
  uint32_t pll1_m;
  uint32_t pll1_n;
  uint32_t pll1_p;
  uint32_t pll1_q;
  uint32_t pll2_m;
  uint32_t pll2_n;
  uint32_t pll2_p;
  uint32_t pll2_q;
  uint32_t pll2_r;
  uint32_t pll3_m;
  uint32_t pll3_n;
  uint32_t pll3_p;
  uint32_t pll3_q;
  uint32_t pll3_r;
  uint32_t pll_source;
  uint32_t sysclk_source;
  stm32h7_sdmmc_clock_source sdmmc_source;
  stm32h7_usb_clock_source usb_source;
  stm32h7_fmc_clock_source fmc_source;
  stm32h7_ospi_clock_source ospi_source;
  stm32h7_i2c1235_clock_source i2c1235_source;
  stm32h7_i2c4_clock_source i2c4_source;
  stm32h7_adc_clock_source adc_source;
  stm32h7_fdcan_clock_source fdcan_source;
  stm32h7_rng_clock_source rng_source;
  uint32_t vos_scale;
  uint32_t mux_flags;
  bool usb_crs_sync;
  stm32h7_supply_mode supply_mode;
} stm32h7_clock_config_t;

extern const stm32h7_clock_config_t g_stm32h7_clock_config;

void stm32h7_variant_supply_init(void);
uint32_t stm32h7_variant_clock_init(const stm32h7_clock_config_t *cfg);
uint32_t stm32h7_variant_core_clock_hz(void);
uint32_t stm32h7_periph_clock_hz(uint64_t hal_periph_clk);
uint32_t stm32h7_pclk3_hz(void);
uint32_t stm32h7_pclk4_hz(void);
uint32_t stm32h7_tim_clock_hz(uint8_t apb_bus);
uint32_t stm32h7_adc_clock_hz(void);
uint32_t stm32h7_fdcan_clock_hz(void);
os_result stm32h7_pll3r_reconfigure(uint8_t target_r);
void stm32h7_clock_select_usb_crs_sync(uint32_t sync_source);

#ifdef USE_HAL_DRIVER
/* Declarative sub-series Flash wait-state row (RM0468 / RM0433 Table 17).
 * Tables carry exact silicon max HCLK ceilings per VOS scale (no UINT32_MAX).
 */
typedef struct stm32h7_flash_ws_row
{
  uint32_t vos_scale;   /* PWR_REGULATOR_VOLTAGE_SCALE0..3 */
  uint32_t max_hclk_hz; /* Exact silicon ceiling in Hz */
  uint32_t latency;     /* FLASH_LATENCY_0..4 */
  uint32_t delay;       /* FLASH_PROGRAMMING_DELAY_0..3 */
} stm32h7_flash_ws_row;

/* Sub-series silicon clock descriptor implemented in chip/stm32h7<line>/ */
typedef struct stm32h7_clock_variant_ops_t
{
  uint32_t spi456_max_hz;
  uint32_t crs_usb_sync_source;
  const stm32h7_flash_ws_row *flash_ws_table;
  size_t flash_ws_count;
  uint32_t usart16_hsi;
  uint32_t usart16_pclk2;
  uint32_t xspi_periph_clk;
  uint32_t xspi_srcs[4];
  void (*set_xspi_clk_sel)(RCC_PeriphCLKInitTypeDef *init, uint32_t sel);
  uint32_t i2c_periph_clk;
  uint32_t i2c_srcs[4];
  bool     forbid_vos0_rev_y;
  bool     (*clear_vos0_overdrive)(void);
} stm32h7_clock_variant_ops_t;

extern const stm32h7_clock_variant_ops_t g_stm32h7_clock_variant_ops;

bool stm32h7_clock_compute_flash_timing(const stm32h7_clock_variant_ops_t *ops,
                                        uint32_t vos_scale,
                                        uint32_t hclk_hz,
                                        uint32_t *out_latency,
                                        uint32_t *out_delay);
#endif /* USE_HAL_DRIVER */

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_CLOCK_H */
