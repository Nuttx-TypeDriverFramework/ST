using CSConfig.Runtime;

namespace ST.STM32.STM32H7.ConfigDescriptions;

internal sealed class Stm32H7DriversMenu : Menu
{
    public Config<bool> Stm32h7Uart { get; private set; } = null!;
    public Config<bool> Stm32h7Spi { get; private set; } = null!;
    public Config<bool> Stm32h7I2c { get; private set; } = null!;
    public Config<bool> Stm32h7Sdmmc { get; private set; } = null!;
    public Config<bool> Stm32h7UsbDevice { get; private set; } = null!;
    public Config<bool> Stm32h7FmcSdram { get; private set; } = null!;
    public Config<bool> Stm32h7GpioDriver { get; private set; } = null!;
    public Config<bool> Stm32h7Tim { get; private set; } = null!;
    public Config<bool> Stm32h7Pwm { get; private set; } = null!;
    public Config<bool> Stm32h7Adc { get; private set; } = null!;
    public Config<bool> Stm32h7AdcCh { get; private set; } = null!;
    public Config<bool> Stm32h7AdcStream { get; private set; } = null!;
    public Config<bool> Stm32h7Fdcan { get; private set; } = null!;
    public Config<bool> Stm32h7Eth { get; private set; } = null!;
    public Config<bool> Stm32h7OspiFlash { get; private set; } = null!;
    public Config<bool> Stm32h7QspiFlash { get; private set; } = null!;
    public Config<bool> Stm32h7Ltdc { get; private set; } = null!;
    public Config<bool> Stm32h7Dma2d { get; private set; } = null!;
    public Config<bool> Stm32h7Jpeg { get; private set; } = null!;
    public Config<bool> Stm32h7Rtc { get; private set; } = null!;
    public Config<bool> Stm32h7Iwdg { get; private set; } = null!;
    public Config<bool> Stm32h7Wwdg { get; private set; } = null!;
    public Config<bool> Stm32h7Crc { get; private set; } = null!;
    public Config<bool> Stm32h7Rng { get; private set; } = null!;
    public Config<bool> Stm32h7Dac { get; private set; } = null!;
    public Config<bool> Stm32h7Timer { get; private set; } = null!;
    public Config<bool> Stm32h7InternalFlash { get; private set; } = null!;
    public Config<bool> Stm32h7UartDebug { get; private set; } = null!;
    public Config<bool> Stm32h7SpiDebug { get; private set; } = null!;
    public Config<bool> Stm32h7SdmmcDebug { get; private set; } = null!;
    public Config<bool> Stm32h7EthDebug { get; private set; } = null!;

    internal Stm32H7DriversMenu()
    {
        if (Symbols.TypedDriverFramework.Value)
        {
            Stm32h7Uart = this.Config<bool>("STM32H7_UART")
                .Default(false);

            Stm32h7Spi = this.Config<bool>("STM32H7_SPI")
                .Default(false);

            Stm32h7I2c = this.Config<bool>("STM32H7_I2C")
                .Default(false);

            Stm32h7Sdmmc = this.Config<bool>("STM32H7_SDMMC")
                .Default(false);

            Stm32h7UsbDevice = this.Config<bool>("STM32H7_USB_DEVICE")
                .Default(false);

            Stm32h7FmcSdram = this.Config<bool>("STM32H7_FMC_SDRAM")
                .Default(false);

            Stm32h7GpioDriver = this.Config<bool>("STM32H7_GPIO_DRIVER")
                .Default(false);

            Stm32h7Tim = this.Config<bool>("STM32H7_TIM")
                .Default(false);

            Stm32h7Pwm = this.Config<bool>("STM32H7_PWM")
                .Default(false);

            Stm32h7Adc = this.Config<bool>("STM32H7_ADC")
                .Default(false);

            Stm32h7AdcCh = this.Config<bool>("STM32H7_ADC_CH")
                .Default(false);

            Stm32h7AdcStream = this.Config<bool>("STM32H7_ADC_STREAM")
                .Default(false);

            Stm32h7Fdcan = this.Config<bool>("STM32H7_FDCAN")
                .Default(false);

            Stm32h7Eth = this.Config<bool>("STM32H7_ETH")
                .Default(false);

            Stm32h7OspiFlash = this.Config<bool>("STM32H7_OSPI_FLASH")
                .Default(false);

            Stm32h7QspiFlash = this.Config<bool>("STM32H7_QSPI_FLASH")
                .Default(false);

            Stm32h7Ltdc = this.Config<bool>("STM32H7_LTDC")
                .Default(false);

            Stm32h7Dma2d = this.Config<bool>("STM32H7_DMA2D")
                .Default(false);

            Stm32h7Jpeg = this.Config<bool>("STM32H7_JPEG")
                .Default(false);

            Stm32h7Rtc = this.Config<bool>("STM32H7_RTC")
                .Default(false);

            Stm32h7Iwdg = this.Config<bool>("STM32H7_IWDG")
                .Default(false);

            Stm32h7Wwdg = this.Config<bool>("STM32H7_WWDG")
                .Default(false);

            Stm32h7Crc = this.Config<bool>("STM32H7_CRC")
                .Default(false);

            Stm32h7Rng = this.Config<bool>("STM32H7_RNG")
                .Default(false);

            Stm32h7Dac = this.Config<bool>("STM32H7_DAC")
                .Default(false);

            Stm32h7Timer = this.Config<bool>("STM32H7_TIMER")
                .Default(false);

            Stm32h7InternalFlash = this.Config<bool>("STM32H7_INTERNAL_FLASH")
                .Default(false);

            if (Stm32h7Uart.Value)
            {
                Stm32h7UartDebug = this.Config<bool>("STM32H7_UART_DEBUG")
                    .Prompt("STM32H7 typed UART diagnostic counters")
                    .Default(false)
                    .Help("Optional software tuning flag visible only when STM32H7_UART is included by board.cs.");
            }

            if (Stm32h7Spi.Value)
            {
                Stm32h7SpiDebug = this.Config<bool>("STM32H7_SPI_DEBUG")
                    .Prompt("STM32H7 typed SPI diagnostic counters")
                    .Default(false)
                    .Help("Optional software tuning flag visible only when STM32H7_SPI is included by board.cs.");
            }

            if (Stm32h7Sdmmc.Value)
            {
                Stm32h7SdmmcDebug = this.Config<bool>("STM32H7_SDMMC_DEBUG")
                    .Prompt("STM32H7 typed SDMMC diagnostic counters")
                    .Default(false)
                    .Help("Optional software tuning flag visible only when STM32H7_SDMMC is included by board.cs.");
            }

            if (Stm32h7Eth.Value)
            {
                Stm32h7EthDebug = this.Config<bool>("STM32H7_ETH_DEBUG")
                    .Prompt("STM32H7 typed ETH diagnostic counters")
                    .Default(false)
                    .Help("Optional software tuning flag visible only when STM32H7_ETH is included by board.cs.");
            }
        }
    }
}
