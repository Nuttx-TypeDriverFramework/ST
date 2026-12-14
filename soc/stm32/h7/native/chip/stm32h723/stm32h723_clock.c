/* STM32H723 declarative Flash latency table & peripheral clock descriptor */
#include <nuttx/config.h>
#include <arch/chip/stm32h7_clock.h>

#include <stddef.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>

#ifndef STM32H723xx
#  error "stm32h723_clock.c requires STM32H723xx"
#endif

/* RM0468 Table 17 / stm32h7xx_ll_utils.c (DEV_ID 0x483):
 * Exact silicon max HCLK ceilings per VOS scale (no UINT32_MAX catch-all).
 */
static const stm32h7_flash_ws_row k_h723_flash_ws[] =
{
  /* VOS0 (max 275 MHz) */
  { PWR_REGULATOR_VOLTAGE_SCALE0, UINT32_C(70000000),  FLASH_LATENCY_0, FLASH_PROGRAMMING_DELAY_0 },
  { PWR_REGULATOR_VOLTAGE_SCALE0, UINT32_C(140000000), FLASH_LATENCY_1, FLASH_PROGRAMMING_DELAY_1 },
  { PWR_REGULATOR_VOLTAGE_SCALE0, UINT32_C(185000000), FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_1 },
  { PWR_REGULATOR_VOLTAGE_SCALE0, UINT32_C(210000000), FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_2 },
  { PWR_REGULATOR_VOLTAGE_SCALE0, UINT32_C(275000000), FLASH_LATENCY_3, FLASH_PROGRAMMING_DELAY_2 },

  /* VOS1 (max 200 MHz) */
  { PWR_REGULATOR_VOLTAGE_SCALE1, UINT32_C(67000000),  FLASH_LATENCY_0, FLASH_PROGRAMMING_DELAY_0 },
  { PWR_REGULATOR_VOLTAGE_SCALE1, UINT32_C(133000000), FLASH_LATENCY_1, FLASH_PROGRAMMING_DELAY_1 },
  { PWR_REGULATOR_VOLTAGE_SCALE1, UINT32_C(200000000), FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_2 },

  /* VOS2 (max 150 MHz) */
  { PWR_REGULATOR_VOLTAGE_SCALE2, UINT32_C(50000000),  FLASH_LATENCY_0, FLASH_PROGRAMMING_DELAY_0 },
  { PWR_REGULATOR_VOLTAGE_SCALE2, UINT32_C(100000000), FLASH_LATENCY_1, FLASH_PROGRAMMING_DELAY_1 },
  { PWR_REGULATOR_VOLTAGE_SCALE2, UINT32_C(150000000), FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_2 },

  /* VOS3 (max 85 MHz) */
  { PWR_REGULATOR_VOLTAGE_SCALE3, UINT32_C(35000000),  FLASH_LATENCY_0, FLASH_PROGRAMMING_DELAY_0 },
  { PWR_REGULATOR_VOLTAGE_SCALE3, UINT32_C(70000000),  FLASH_LATENCY_1, FLASH_PROGRAMMING_DELAY_1 },
  { PWR_REGULATOR_VOLTAGE_SCALE3, UINT32_C(85000000),  FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_2 }
};

static void h723_set_xspi_clk_sel(RCC_PeriphCLKInitTypeDef *init, uint32_t sel)
{
  init->OspiClockSelection = sel;
}

const stm32h7_clock_variant_ops_t g_stm32h7_clock_variant_ops =
{
  .spi456_max_hz       = UINT32_C(125000000), /* DS13313: SPI4/5 & SPI6 <= 125 MHz */
  .crs_usb_sync_source = RCC_CRS_SYNC_SOURCE_USB1,
  .flash_ws_table      = k_h723_flash_ws,
  .flash_ws_count      = sizeof(k_h723_flash_ws) / sizeof(k_h723_flash_ws[0]),
  .usart16_hsi         = RCC_USART16910CLKSOURCE_HSI,
  .usart16_pclk2       = RCC_USART16910CLKSOURCE_D2PCLK2,
  .xspi_periph_clk     = RCC_PERIPHCLK_OSPI,
  .xspi_srcs           =
  {
    RCC_OSPICLKSOURCE_D1HCLK,
    RCC_OSPICLKSOURCE_PLL,
    RCC_OSPICLKSOURCE_PLL2,
    RCC_OSPICLKSOURCE_CLKP
  },
  .set_xspi_clk_sel    = h723_set_xspi_clk_sel,
  .i2c_periph_clk      = RCC_PERIPHCLK_I2C1235,
  .i2c_srcs            =
  {
    RCC_I2C1235CLKSOURCE_D2PCLK1,
    RCC_I2C1235CLKSOURCE_PLL3,
    RCC_I2C1235CLKSOURCE_HSI,
    RCC_I2C1235CLKSOURCE_CSI
  },
  .forbid_vos0_rev_y    = false,
  .clear_vos0_overdrive = NULL
};

uint32_t stm32h7_variant_max_sdmmc_ker_hz(void)
{
  return UINT32_C(200000000); /* DS13313: SDMMC kernel clock <= 200 MHz */
}
