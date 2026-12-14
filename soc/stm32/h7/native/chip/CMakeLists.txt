if(CONFIG_TYPED_DRIVER_FRAMEWORK)
  foreach(_legacy_uart_owner CONFIG_STANDARD_SERIAL
                             CONFIG_SERIAL_CONSOLE
                             CONFIG_USART1_SERIAL_CONSOLE
                             CONFIG_USART1_SERIALDRIVER)
    if(${_legacy_uart_owner})
      message(FATAL_ERROR
        "STM32H7 typed UART requires legacy serial/console disabled: ${_legacy_uart_owner}")
    endif()
  endforeach()
endif()

set(_stm32h7_cmsis "${CMAKE_CURRENT_LIST_DIR}/../../hal/CMSIS")
set(_stm32h7_hal "${CMAKE_CURRENT_LIST_DIR}/../../hal/STM32H7xx_HAL_Driver")

set(_stm32h7_own_sources
  "${CMAKE_CURRENT_LIST_DIR}/stm32h7_start.c"
  "${CMAKE_CURRENT_LIST_DIR}/stm32h7_mpu.c"
  "${CMAKE_CURRENT_LIST_DIR}/stm32h7_syscfg.c"
  "${CMAKE_CURRENT_LIST_DIR}/stm32h7_tick.c"
  "${CMAKE_CURRENT_LIST_DIR}/stm32h7_clock_query.c"
  "${CMAKE_CURRENT_LIST_DIR}/stm32h7_clock_common.c"
  "${CMAKE_CURRENT_LIST_DIR}/stm32h7_cache.c"
  "${CMAKE_CURRENT_LIST_DIR}/stm32_allocateheap.c")

set(_stm32h7_vendor_sources
  "${_stm32h7_cmsis}/Device/ST/STM32H7xx/Source/Templates/system_stm32h7xx.c"
  "${_stm32h7_hal}/Src/stm32h7xx_hal.c"
  "${_stm32h7_hal}/Src/stm32h7xx_hal_cortex.c"
  "${_stm32h7_hal}/Src/stm32h7xx_hal_pwr.c"
  "${_stm32h7_hal}/Src/stm32h7xx_hal_pwr_ex.c"
  "${_stm32h7_hal}/Src/stm32h7xx_hal_flash.c"
  "${_stm32h7_hal}/Src/stm32h7xx_hal_flash_ex.c"
  "${_stm32h7_hal}/Src/stm32h7xx_hal_rcc.c"
  "${_stm32h7_hal}/Src/stm32h7xx_hal_rcc_ex.c"
  "${_stm32h7_hal}/Src/stm32h7xx_hal_gpio.c")

if(CONFIG_TYPED_DRIVER_FRAMEWORK)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_memory.c"
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_rcc_provider.c"
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_gpio_provider.c"
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_irq_provider.c"
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_dma_provider.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_dma.c"
    "${_stm32h7_hal}/Src/stm32h7xx_hal_dma_ex.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_UART)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/stm32h7_uart_early.c"
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_uart.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_uart.c"
    "${_stm32h7_hal}/Src/stm32h7xx_hal_uart_ex.c")
else()
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/stm32_console_stub.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_SPI)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_spi.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_spi.c"
    "${_stm32h7_hal}/Src/stm32h7xx_hal_spi_ex.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_I2C)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_i2c.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_i2c.c"
    "${_stm32h7_hal}/Src/stm32h7xx_hal_i2c_ex.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_SDMMC)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_sdmmc.c"
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_sdmmc_xfer.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_ll_sdmmc.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_USB_DEVICE)
  # ST LL Plan A: compile ONLY ll_usb.c (NEVER hal_pcd.c or hal_pcd_ex.c)
  # so HAL_PCD_IRQHandler is physically absent at link time and no dummy
  # PCD_HandleTypeDef stub is needed.
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_usb_device.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_ll_usb.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_FMC_SDRAM)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_fmc_sdram.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_sdram.c"
    "${_stm32h7_hal}/Src/stm32h7xx_ll_fmc.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_GPIO_DRIVER)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_gpio_driver.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND
   (CONFIG_STM32H7_TIM OR CONFIG_STM32H7_PWM OR CONFIG_STM32H7_ADC_STREAM))
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_tim.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_PWM)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_pwm.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND
   (CONFIG_STM32H7_ADC OR CONFIG_STM32H7_ADC_CH OR CONFIG_STM32H7_ADC_STREAM))
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_adc.c")
  if(CONFIG_STM32H7_ADC_STREAM)
    list(APPEND _stm32h7_own_sources
      "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_adc_stream.c")
  endif()
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_adc.c"
    "${_stm32h7_hal}/Src/stm32h7xx_hal_adc_ex.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_FDCAN)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_fdcan.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_fdcan.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_ETH)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_eth.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_eth.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND
   (CONFIG_STM32H7_FMC_SDRAM OR CONFIG_STM32H7_OSPI_FLASH OR
    CONFIG_STM32H7_QSPI_FLASH OR CONFIG_STM32H7_JPEG))
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_mdma.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND
   (CONFIG_STM32H7_OSPI_FLASH OR CONFIG_STM32H7_QSPI_FLASH))
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_xspi_nor_common.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_OSPI_FLASH)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_ospi_flash.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_ospi.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_QSPI_FLASH)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_qspi_flash.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_qspi.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_LTDC)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_ltdc.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_ltdc.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_DMA2D)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_dma2d.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_dma2d.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_JPEG)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_mdma.c"
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_jpeg.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_jpeg.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_CRC)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_crc.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_crc.c"
    "${_stm32h7_hal}/Src/stm32h7xx_hal_crc_ex.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_IWDG)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_iwdg.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_iwdg.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_WWDG)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_wwdg.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_wwdg.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_RTC)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_rtc.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_rtc.c"
    "${_stm32h7_hal}/Src/stm32h7xx_hal_rtc_ex.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_RNG)
  # Compile stm32h7xx_hal_rng.c ONLY (NEVER stm32h7xx_hal_rng_ex.c).
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_rng.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_rng.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_DAC)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_dac.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_dac.c"
    "${_stm32h7_hal}/Src/stm32h7xx_hal_dac_ex.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_TIMER)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_timer.c")
  list(APPEND _stm32h7_vendor_sources
    "${_stm32h7_hal}/Src/stm32h7xx_hal_tim.c"
    "${_stm32h7_hal}/Src/stm32h7xx_hal_tim_ex.c")
endif()

if(CONFIG_TYPED_DRIVER_FRAMEWORK AND CONFIG_STM32H7_INTERNAL_FLASH)
  list(APPEND _stm32h7_own_sources
    "${CMAKE_CURRENT_LIST_DIR}/typed/stm32h7_internal_flash.c")
endif()

list(REMOVE_DUPLICATES _stm32h7_vendor_sources)

set(_stm32h7_sources ${_stm32h7_own_sources} ${_stm32h7_vendor_sources})

target_sources(arch PRIVATE
  "${NUTTX_DIR}/arch/arm/src/armv7-m/arm_nvic.c"
  ${_stm32h7_sources})

set(_stm32h7_hal_includes
  "${CMAKE_CURRENT_LIST_DIR}"
  "${CMAKE_CURRENT_LIST_DIR}/../include"
  "${_stm32h7_hal}/Inc"
  "${_stm32h7_cmsis}/Core/Include"
  "${_stm32h7_cmsis}/Device/ST/STM32H7xx/Include")

target_include_directories(arch PRIVATE ${_stm32h7_hal_includes})
target_compile_definitions(arch PRIVATE USE_HAL_DRIVER)

set_source_files_properties(${_stm32h7_own_sources} TARGET_DIRECTORY arch PROPERTIES
  COMPILE_OPTIONS
  "-ffunction-sections;-fdata-sections;-include;${CMAKE_CURRENT_LIST_DIR}/../include/stm32h7_cmsis.h;-Wall;-Wextra;-Werror")
set_source_files_properties(${_stm32h7_vendor_sources} TARGET_DIRECTORY arch PROPERTIES
  COMPILE_OPTIONS
  "-ffunction-sections;-fdata-sections;-include;${CMAKE_CURRENT_LIST_DIR}/../include/stm32h7_cmsis.h;-Wall;-Werror")

# Discover sub-series variant directory (chip/stm32h7<line>/)
file(GLOB _stm32h7_variants LIST_DIRECTORIES true
  "${CMAKE_CURRENT_LIST_DIR}/stm32h7*")
foreach(_variant_dir IN LISTS _stm32h7_variants)
  if(IS_DIRECTORY "${_variant_dir}" AND EXISTS "${_variant_dir}/CMakeLists.txt")
    include("${_variant_dir}/CMakeLists.txt")
  endif()
endforeach()
