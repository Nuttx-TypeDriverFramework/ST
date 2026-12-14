/* STM32H743 declarative Flash latency table & peripheral clock descriptor */
#include <nuttx/config.h>
#include <arch/chip/stm32h7_clock.h>

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stm32h7_cmsis.h>

#include "stm32h743_internal.h"

#ifndef STM32H743xx
#  error "stm32h743_clock.c requires STM32H743xx"
#endif

/* RM0433 Table 17 / stm32h7xx_ll_utils.c (DEV_ID 0x450):
 * Exact silicon max HCLK ceilings per VOS scale (no UINT32_MAX catch-all).
 */
static const stm32h7_flash_ws_row k_h743_flash_ws[] =
{
  /* VOS0 (max 240 MHz) */
  { PWR_REGULATOR_VOLTAGE_SCALE0, UINT32_C(70000000),  FLASH_LATENCY_0, FLASH_PROGRAMMING_DELAY_0 },
  { PWR_REGULATOR_VOLTAGE_SCALE0, UINT32_C(140000000), FLASH_LATENCY_1, FLASH_PROGRAMMING_DELAY_1 },
  { PWR_REGULATOR_VOLTAGE_SCALE0, UINT32_C(185000000), FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_1 },
  { PWR_REGULATOR_VOLTAGE_SCALE0, UINT32_C(210000000), FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_2 },
  { PWR_REGULATOR_VOLTAGE_SCALE0, UINT32_C(225000000), FLASH_LATENCY_3, FLASH_PROGRAMMING_DELAY_2 },
  { PWR_REGULATOR_VOLTAGE_SCALE0, UINT32_C(240000000), FLASH_LATENCY_4, FLASH_PROGRAMMING_DELAY_2 },

  /* VOS1 (max 240 MHz per RM0433 Table 17) */
  { PWR_REGULATOR_VOLTAGE_SCALE1, UINT32_C(70000000),  FLASH_LATENCY_0, FLASH_PROGRAMMING_DELAY_0 },
  { PWR_REGULATOR_VOLTAGE_SCALE1, UINT32_C(140000000), FLASH_LATENCY_1, FLASH_PROGRAMMING_DELAY_1 },
  { PWR_REGULATOR_VOLTAGE_SCALE1, UINT32_C(185000000), FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_1 },
  { PWR_REGULATOR_VOLTAGE_SCALE1, UINT32_C(210000000), FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_2 },
  { PWR_REGULATOR_VOLTAGE_SCALE1, UINT32_C(225000000), FLASH_LATENCY_3, FLASH_PROGRAMMING_DELAY_2 },
  { PWR_REGULATOR_VOLTAGE_SCALE1, UINT32_C(240000000), FLASH_LATENCY_4, FLASH_PROGRAMMING_DELAY_2 },

  /* VOS2 (max 220 MHz per RM0433 Table 17) */
  { PWR_REGULATOR_VOLTAGE_SCALE2, UINT32_C(55000000),  FLASH_LATENCY_0, FLASH_PROGRAMMING_DELAY_0 },
  { PWR_REGULATOR_VOLTAGE_SCALE2, UINT32_C(110000000), FLASH_LATENCY_1, FLASH_PROGRAMMING_DELAY_1 },
  { PWR_REGULATOR_VOLTAGE_SCALE2, UINT32_C(165000000), FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_1 },
  { PWR_REGULATOR_VOLTAGE_SCALE2, UINT32_C(220000000), FLASH_LATENCY_3, FLASH_PROGRAMMING_DELAY_2 },

  /* VOS3 (max 225 MHz per RM0433 Table 17) */
  { PWR_REGULATOR_VOLTAGE_SCALE3, UINT32_C(45000000),  FLASH_LATENCY_0, FLASH_PROGRAMMING_DELAY_0 },
  { PWR_REGULATOR_VOLTAGE_SCALE3, UINT32_C(90000000),  FLASH_LATENCY_1, FLASH_PROGRAMMING_DELAY_1 },
  { PWR_REGULATOR_VOLTAGE_SCALE3, UINT32_C(135000000), FLASH_LATENCY_2, FLASH_PROGRAMMING_DELAY_1 },
  { PWR_REGULATOR_VOLTAGE_SCALE3, UINT32_C(180000000), FLASH_LATENCY_3, FLASH_PROGRAMMING_DELAY_2 },
  { PWR_REGULATOR_VOLTAGE_SCALE3, UINT32_C(225000000), FLASH_LATENCY_4, FLASH_PROGRAMMING_DELAY_2 }
};

static void h743_set_xspi_clk_sel(RCC_PeriphCLKInitTypeDef *init, uint32_t sel)
{
  init->QspiClockSelection = sel;
}

static bool h743_clear_vos0_overdrive(void)
{
  uint32_t start_ms;

  if (!stm32h743_overdrive_is_enabled())
    {
      return true;
    }

  /* Supplement HAL_PWREx_ControlVoltageScaling() when leaving VOS0 overdrive
   * (VOS0 -> VOS1 returns HAL_OK early when ACTVOS == SCALE1; other targets
   * skip clearing ODEN). Uses weak HAL_GetTick() resolved to stm32h7_tick.c.
   */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
  start_ms = HAL_GetTick();
  while (__HAL_PWR_GET_FLAG(PWR_FLAG_ACTVOSRDY) == 0u)
    {
      if ((uint32_t)(HAL_GetTick() - start_ms) >= UINT32_C(1000))
        {
          return __HAL_PWR_GET_FLAG(PWR_FLAG_ACTVOSRDY) != 0u;
        }
    }

  return true;
}

const stm32h7_clock_variant_ops_t g_stm32h7_clock_variant_ops =
{
  .spi456_max_hz       = UINT32_C(120000000), /* DS12110: SPI4/5 & SPI6 <= 120 MHz */
  .crs_usb_sync_source = RCC_CRS_SYNC_SOURCE_USB2,
  .flash_ws_table      = k_h743_flash_ws,
  .flash_ws_count      = sizeof(k_h743_flash_ws) / sizeof(k_h743_flash_ws[0]),
  .usart16_hsi         = RCC_USART16CLKSOURCE_HSI,
  .usart16_pclk2       = RCC_USART16CLKSOURCE_D2PCLK2,
  .xspi_periph_clk     = RCC_PERIPHCLK_QSPI,
  .xspi_srcs           =
  {
    RCC_QSPICLKSOURCE_D1HCLK,
    RCC_QSPICLKSOURCE_PLL,
    RCC_QSPICLKSOURCE_PLL2,
    RCC_QSPICLKSOURCE_CLKP
  },
  .set_xspi_clk_sel    = h743_set_xspi_clk_sel,
  .i2c_periph_clk      = RCC_PERIPHCLK_I2C123,
  .i2c_srcs            =
  {
    RCC_I2C123CLKSOURCE_D2PCLK1,
    RCC_I2C123CLKSOURCE_PLL3,
    RCC_I2C123CLKSOURCE_HSI,
    RCC_I2C123CLKSOURCE_CSI
  },
  .forbid_vos0_rev_y    = true,
  .clear_vos0_overdrive = h743_clear_vos0_overdrive
};

uint32_t stm32h7_variant_max_sdmmc_ker_hz(void)
{
  return UINT32_C(240000000); /* DS12110 Rev V: SDMMC kernel clock <= 240 MHz */
}
