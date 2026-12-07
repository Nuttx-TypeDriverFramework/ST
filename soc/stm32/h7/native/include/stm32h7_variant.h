#ifndef __MODULES_ST_STM32H7_INCLUDE_STM32H7_VARIANT_H
#define __MODULES_ST_STM32H7_INCLUDE_STM32H7_VARIANT_H

#include <nuttx/typed/dma.h>
#include <nuttx/typed/platform.h>
#include <nuttx/typed/types.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef USE_HAL_DRIVER
#  ifdef UNUSED
#    undef UNUSED
#  endif
#  define UNUSED(x) ((void)(x))
#  ifdef FAR
#    define _STM32H7_SAVED_FAR
#    undef FAR
#  endif
#  include <stm32h7xx_hal.h>
#  include <stm32h7xx_ll_bus.h>
#  ifdef _STM32H7_SAVED_FAR
#    define FAR
#    undef _STM32H7_SAVED_FAR
#  endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

/* Canonical bus master IDs & cache geometry across STM32H7 (RM0468 Table 6) */

#define STM32H7_CPU_MASTER_ID         1u
#define STM32H7_DMA1_MASTER_ID        2u
#define STM32H7_DMA2_MASTER_ID        3u
#define STM32H7_BDMA_MASTER_ID        4u
#define STM32H7_MDMA_MASTER_ID        5u
#define STM32H7_SDMMC1_IDMA_MASTER_ID 6u
#define STM32H7_SDMMC2_IDMA_MASTER_ID 7u
#define STM32H7_ETH_DMA_MASTER_ID     8u
#define STM32H7_USB_OTG_DMA_MASTER_ID 9u
#define STM32H7_LTDC_MASTER_ID        10u
#define STM32H7_DMA2D_MASTER_ID       11u
#define STM32H7_DCACHE_LINE_BYTES     32u

typedef enum stm32h7_ll_bus_group
{
  STM32H7_LL_BUS_AHB1_GRP1 = 1u,
  STM32H7_LL_BUS_AHB2_GRP1 = 2u,
  STM32H7_LL_BUS_AHB3_GRP1 = 3u,
  STM32H7_LL_BUS_AHB4_GRP1 = 4u,
  STM32H7_LL_BUS_APB1_GRP1 = 5u,
  STM32H7_LL_BUS_APB1_GRP2 = 6u,
  STM32H7_LL_BUS_APB2_GRP1 = 7u,
  STM32H7_LL_BUS_APB3_GRP1 = 8u,
  STM32H7_LL_BUS_APB4_GRP1 = 9u
} stm32h7_ll_bus_group;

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

/* Boot-time RCC->RSR reset-cause flags latched once in Stage 0 before
 * clearing RCC->RSR via __HAL_RCC_CLEAR_RESET_FLAGS().
 */

typedef enum stm32h7_reset_flag
{
  STM32H7_RESET_FLAG_NONE  = 0u,
  STM32H7_RESET_FLAG_IWDG1 = 1u << 0,
  STM32H7_RESET_FLAG_WWDG1 = 1u << 1,
  STM32H7_RESET_FLAG_SFT   = 1u << 2,
  STM32H7_RESET_FLAG_PIN   = 1u << 3,
  STM32H7_RESET_FLAG_POR   = 1u << 4,
  STM32H7_RESET_FLAG_BOR   = 1u << 5,
  STM32H7_RESET_FLAG_LPWR1 = 1u << 6
} stm32h7_reset_flag;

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
  uint32_t sdmmc_source;
  uint32_t usb_source;
  uint32_t fmc_source;
  uint32_t ospi_source;
  uint32_t i2c1235_source;
  uint32_t i2c4_source;
  uint32_t adc_source;
  uint32_t fdcan_source;
  uint32_t rng_source;
  uint32_t vos_scale;
  uint32_t mux_flags;
  bool     usb_crs_sync;
  uint8_t  supply_mode;
} stm32h7_clock_config_t;

extern const stm32h7_clock_config_t g_stm32h7_clock_config;

bool stm32h7_ll_bus_clock_control(uint8_t bus_group,
                                  uint32_t periph_mask,
                                  bool enable,
                                  bool pulse_reset);

uint32_t stm32h7_periph_clock_hz(uint64_t hal_periph_clk);
uint32_t stm32h7_tim_clock_hz(uint8_t apb_bus);
uint32_t stm32h7_adc_clock_hz(void);
uint32_t stm32h7_fdcan_clock_hz(void);
uint32_t stm32h7_boot_reset_flags(void);

/* Sub-series silicon hooks (chip/stm32h7<line>/) */

typedef struct stm32h7_mpu_region_desc
{
  uint8_t  number;
  uint32_t base;
  uint8_t  size;
  uint8_t  srd;
  uint32_t access;
  uint8_t  exec;
  uint8_t  tex;
  uint8_t  cacheable;
  uint8_t  bufferable;
  uint8_t  shareable;
} stm32h7_mpu_region_desc;

void stm32h7_variant_supply_init(void);
uint32_t stm32h7_variant_clock_init(const stm32h7_clock_config_t *cfg);
uint32_t stm32h7_variant_core_clock_hz(void);
os_result stm32h7_silicon_identify_expected(uint32_t expected_dev_id,
                                            uint32_t *out_dev_id,
                                            uint16_t *out_rev_id);
os_result stm32h7_variant_silicon_identify(uint32_t *out_dev_id,
                                           uint16_t *out_rev_id);
void stm32h7_variant_mpu_config(void);
uint32_t stm32h7_variant_max_sdclk_hz(void);

os_result stm32h7_memory_initialize(const os_platform_boot_desc *boot_desc);
os_result stm32h7_memory_refresh_window(uintptr_t cpu_base,
                                        size_t size,
                                        uint8_t desired_access);
void stm32h7_enable_io_compensation(void);
void stm32h7_syscfg_config_analog_switch(uint32_t switch_id, uint32_t state);
void stm32h7_syscfg_eth_interface_select(uint32_t eth_interface);
void stm32h7_syscfg_i2c_fast_mode_plus(uint32_t fmp_mask, bool enable);

void stm32h7_mpu_apply_regions(const stm32h7_mpu_region_desc *regions,
                               size_t count);
void stm32h7_mpu_reset_external_ram_regions(void);

os_result stm32h7_mpu_config_external_ram(uint8_t region_number,
                                          uint32_t base_addr,
                                          uint32_t size_bytes,
                                          os_cache_policy cache_policy,
                                          bool allow_execute,
                                          bool read_only);
os_result stm32h7_mpu_validate_external_flash(uint8_t region_number,
                                              uint32_t base_addr,
                                              uint32_t size_bytes);
os_result stm32h7_mpu_config_external_flash(uint8_t region_number,
                                            uint32_t base_addr,
                                            uint32_t size_bytes,
                                            bool allow_execute);
void stm32h7_mpu_disable_region(uint8_t region_number);

#ifdef __cplusplus
}
#endif

#endif /* __MODULES_ST_STM32H7_INCLUDE_STM32H7_VARIANT_H */
