#ifndef STM32H7xx_HAL_CONF_H
#define STM32H7xx_HAL_CONF_H

#include <stdint.h>

#if defined(__has_include)
#  if __has_include(<nuttx/config.h>)
#    include <nuttx/config.h>
#  endif
#endif

#define HAL_MODULE_ENABLED
#ifdef CONFIG_STM32H7_UART
#  define HAL_UART_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_SPI
#  define HAL_SPI_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_I2C
#  define HAL_I2C_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_SDMMC
/* Opens stm32h7xx_ll_sdmmc.c compile gate only; HAL_SD state machine is unused ([D-9]) */
#  define HAL_SD_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_USB_DEVICE
/* Opens stm32h7xx_ll_usb.c compile gate only; stm32h7xx_hal_pcd.c and
 * stm32h7xx_hal_pcd_ex.c are NOT compiled (ST LL Plan A).
 */
#  define HAL_PCD_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_FMC_SDRAM
#  define HAL_SDRAM_MODULE_ENABLED
#endif
#if defined(CONFIG_STM32H7_ADC) || defined(CONFIG_STM32H7_ADC_CH) || \
    defined(CONFIG_STM32H7_ADC_STREAM)
#  define HAL_ADC_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_FDCAN
#  define HAL_FDCAN_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_ETH
#  define HAL_ETH_MODULE_ENABLED
#endif
#if defined(CONFIG_STM32H7_FMC_SDRAM) || defined(CONFIG_STM32H7_OSPI_FLASH) || \
    defined(CONFIG_STM32H7_QSPI_FLASH) || defined(CONFIG_STM32H7_JPEG)
#  define HAL_MDMA_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_OSPI_FLASH
#  define HAL_OSPI_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_QSPI_FLASH
#  define HAL_QSPI_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_LTDC
#  define HAL_LTDC_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_DMA2D
#  define HAL_DMA2D_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_JPEG
#  define HAL_JPEG_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_CRC
#  define HAL_CRC_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_IWDG
#  define HAL_IWDG_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_WWDG
#  define HAL_WWDG_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_RTC
#  define HAL_RTC_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_RNG
#  define HAL_RNG_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_DAC
#  define HAL_DAC_MODULE_ENABLED
#endif
#ifdef CONFIG_STM32H7_TIMER
#  ifndef HAL_TIM_MODULE_ENABLED
#    define HAL_TIM_MODULE_ENABLED
#  endif
#endif
#define HAL_RCC_MODULE_ENABLED
#define HAL_GPIO_MODULE_ENABLED
#define HAL_CORTEX_MODULE_ENABLED
#define HAL_DMA_MODULE_ENABLED
#define HAL_PWR_MODULE_ENABLED
#define HAL_FLASH_MODULE_ENABLED

#ifdef __cplusplus
extern "C" {
#endif
extern uint32_t g_stm32h7_hse_hz;
#ifdef __cplusplus
}
#endif

#ifndef HSE_VALUE
#  define HSE_VALUE                     (g_stm32h7_hse_hz)
#endif
#define HSE_STARTUP_TIMEOUT             100UL
#define HSI_VALUE                       UINT32_C(64000000)
#define HSI48_VALUE                     UINT32_C(48000000)
#define CSI_VALUE                       UINT32_C(4000000)
#define LSE_VALUE                       UINT32_C(32768)
#define LSE_STARTUP_TIMEOUT             5000UL
#define LSI_VALUE                       UINT32_C(32000)
#define EXTERNAL_CLOCK_VALUE            UINT32_C(12288000)
#define VDD_VALUE                       UINT32_C(3300)
#define TICK_INT_PRIORITY               0x0FUL
#define USE_RTOS                        0
#define USE_FLASH_ECC                   0U
#define USE_SPI_CRC                     0U
#define USE_SD_TRANSCEIVER              0U
#define USE_SDIO_TRANSCEIVER            0U
#ifdef CONFIG_STM32H7_UART
#  define USE_HAL_UART_REGISTER_CALLBACKS 0U
#endif
#ifdef CONFIG_STM32H7_SPI
#  define USE_HAL_SPI_REGISTER_CALLBACKS  0U
#endif
#ifdef CONFIG_STM32H7_I2C
#  define USE_HAL_I2C_REGISTER_CALLBACKS 0U
#endif
#ifdef CONFIG_STM32H7_USB_DEVICE
#  define USE_HAL_PCD_REGISTER_CALLBACKS  0U
#endif
#ifdef CONFIG_STM32H7_FMC_SDRAM
#  define USE_HAL_SDRAM_REGISTER_CALLBACKS 0U
#endif
#if defined(CONFIG_STM32H7_ADC) || defined(CONFIG_STM32H7_ADC_CH) || \
    defined(CONFIG_STM32H7_ADC_STREAM)
#  define USE_HAL_ADC_REGISTER_CALLBACKS 0U
#endif
#ifdef CONFIG_STM32H7_FDCAN
#  define USE_HAL_FDCAN_REGISTER_CALLBACKS 0U
#endif
#ifdef CONFIG_STM32H7_ETH
#  define USE_HAL_ETH_REGISTER_CALLBACKS 0U
#  define ETH_MDIO_BUS_TIMEOUT           5U
#  define ETH_TX_DESC_CNT                2U
#  define ETH_RX_DESC_CNT                2U
#endif
#if defined(CONFIG_STM32H7_FMC_SDRAM) || defined(CONFIG_STM32H7_OSPI_FLASH) || \
    defined(CONFIG_STM32H7_QSPI_FLASH) || defined(CONFIG_STM32H7_JPEG)
#  define USE_HAL_MDMA_REGISTER_CALLBACKS 0U
#endif
#ifdef CONFIG_STM32H7_OSPI_FLASH
#  define USE_HAL_OSPI_REGISTER_CALLBACKS 0U
#endif
#ifdef CONFIG_STM32H7_QSPI_FLASH
#  define USE_HAL_QSPI_REGISTER_CALLBACKS 0U
#endif
#ifdef CONFIG_STM32H7_LTDC
#  define USE_HAL_LTDC_REGISTER_CALLBACKS 0U
#endif
#ifdef CONFIG_STM32H7_DMA2D
#  define USE_HAL_DMA2D_REGISTER_CALLBACKS 0U
#endif
#ifdef CONFIG_STM32H7_JPEG
#  define USE_HAL_JPEG_REGISTER_CALLBACKS 1U
#endif
#ifdef CONFIG_STM32H7_WWDG
#  define USE_HAL_WWDG_REGISTER_CALLBACKS 0U
#endif
#ifdef CONFIG_STM32H7_RTC
#  define USE_HAL_RTC_REGISTER_CALLBACKS 0U
#endif
#ifdef CONFIG_STM32H7_RNG
#  define USE_HAL_RNG_REGISTER_CALLBACKS 0U
#endif
#ifdef CONFIG_STM32H7_DAC
#  define USE_HAL_DAC_REGISTER_CALLBACKS 0U
#endif
#ifdef CONFIG_STM32H7_TIMER
#  ifndef USE_HAL_TIM_REGISTER_CALLBACKS
#    define USE_HAL_TIM_REGISTER_CALLBACKS 0U
#  endif
#endif

#include <stm32h7xx_hal_flash.h>
#include <stm32h7xx_hal_pwr.h>
#include <stm32h7xx_hal_rcc.h>
#include <stm32h7xx_hal_gpio.h>
#include <stm32h7xx_hal_cortex.h>
#include <stm32h7xx_hal_dma.h>
#ifdef CONFIG_STM32H7_UART
#  include <stm32h7xx_hal_uart.h>
#endif
#ifdef CONFIG_STM32H7_SPI
#  include <stm32h7xx_hal_spi.h>
#endif
#ifdef CONFIG_STM32H7_I2C
#  include <stm32h7xx_hal_i2c.h>
#endif
#ifdef CONFIG_STM32H7_SDMMC
#  include <stm32h7xx_ll_sdmmc.h>
#endif
#ifdef CONFIG_STM32H7_USB_DEVICE
#  include <stm32h7xx_hal_pcd.h>
#endif
#if defined(CONFIG_STM32H7_FMC_SDRAM) || defined(CONFIG_STM32H7_OSPI_FLASH) || \
    defined(CONFIG_STM32H7_QSPI_FLASH) || defined(CONFIG_STM32H7_JPEG)
#  include <stm32h7xx_hal_mdma.h>
#endif
#ifdef CONFIG_STM32H7_FMC_SDRAM
#  include <stm32h7xx_hal_sdram.h>
#endif
#if defined(CONFIG_STM32H7_ADC) || defined(CONFIG_STM32H7_ADC_CH) || \
    defined(CONFIG_STM32H7_ADC_STREAM)
#  include <stm32h7xx_hal_adc.h>
#endif
#ifdef CONFIG_STM32H7_FDCAN
#  include <stm32h7xx_hal_fdcan.h>
#endif
#ifdef CONFIG_STM32H7_ETH
#  include <stm32h7xx_hal_eth.h>
#endif
#ifdef CONFIG_STM32H7_OSPI_FLASH
#  include <stm32h7xx_hal_ospi.h>
#endif
#ifdef CONFIG_STM32H7_QSPI_FLASH
#  include <stm32h7xx_hal_qspi.h>
#endif
#ifdef CONFIG_STM32H7_LTDC
#  include <stm32h7xx_hal_ltdc.h>
#endif
#ifdef CONFIG_STM32H7_DMA2D
#  include <stm32h7xx_hal_dma2d.h>
#endif
#ifdef CONFIG_STM32H7_JPEG
#  include <stm32h7xx_hal_jpeg.h>
#endif
#ifdef CONFIG_STM32H7_CRC
#  include <stm32h7xx_hal_crc.h>
#endif
#ifdef CONFIG_STM32H7_IWDG
#  include <stm32h7xx_hal_iwdg.h>
#endif
#ifdef CONFIG_STM32H7_WWDG
#  include <stm32h7xx_hal_wwdg.h>
#endif
#ifdef CONFIG_STM32H7_RTC
#  include <stm32h7xx_hal_rtc.h>
#endif
#ifdef CONFIG_STM32H7_RNG
#  include <stm32h7xx_hal_rng.h>
#endif
#ifdef CONFIG_STM32H7_DAC
#  include <stm32h7xx_hal_dac.h>
#endif
#ifdef CONFIG_STM32H7_TIMER
#  include <stm32h7xx_hal_tim.h>
#endif

#define assert_param(expr) ((void)0U)

#endif /* STM32H7xx_HAL_CONF_H */
