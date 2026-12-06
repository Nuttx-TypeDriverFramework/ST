namespace ST.STM32.STM32H7;

internal readonly record struct Mapping(string InstanceMacro, string Source);

internal sealed class ResourceLayer(Dictionary<Device, Mapping> mappings, string scope)
{
    private readonly HashSet<Device> touched = [];

    private void Touch(Device device, string source)
    {
        if (!Enum.IsDefined(device) || string.IsNullOrWhiteSpace(source) || !touched.Add(device))
            throw new InvalidDataException($"OSCFG_TOPOLOGY: {scope}: unknown or contradictory change to {device} ({source})");
    }

    public void Add(Device device, string instanceMacro, string source)
    {
        Touch(device, source);
        if (string.IsNullOrWhiteSpace(instanceMacro) || !mappings.TryAdd(device, new(instanceMacro, source)))
            throw new InvalidDataException($"OSCFG_TOPOLOGY: {scope}: add cannot apply to {device} ({source})");
    }

    public void Disable(Device device, string source)
    {
        Touch(device, source);
        if (!mappings.Remove(device))
            throw new InvalidDataException($"OSCFG_TOPOLOGY: {scope}: disable cannot apply to {device} ({source})");
    }

    public void Override(Device device, string instanceMacro, string source)
    {
        Touch(device, source);
        if (string.IsNullOrWhiteSpace(instanceMacro) || !mappings.ContainsKey(device))
            throw new InvalidDataException($"OSCFG_TOPOLOGY: {scope}: override cannot apply to {device} ({source})");
        mappings[device] = new(instanceMacro, source);
    }
}

internal enum Device
{
    ADC1, ADC2, ADC3, ART, BDMA, BDMA1, BDMA2, CEC,
    COMP1, COMP2, CORDIC, CRC, CRS, CRYP, DAC1, DAC2,
    DBGMCU, DCMI, DFSDM1, DFSDM2, DMA1, DMA2, DMA2D, DMAMUX1,
    DMAMUX2, DSI, DTS, ETH, EXTI, FDCAN1, FDCAN2, FDCAN3,
    FLASH, FMAC, FMC, GFXMMU, GPIOA, GPIOB, GPIOC, GPIOD,
    GPIOE, GPIOF, GPIOG, GPIOH, GPIOI, GPIOJ, GPIOK, HASH,
    HRTIM1, HSEM, I2C1, I2C2, I2C3, I2C4, I2C5, IWDG1,
    IWDG2, JPEG, LPTIM1, LPTIM2, LPTIM3, LPTIM4, LPTIM5, LPUART1,
    LTDC, MDIOS, MDMA, OCTOSPI1, OCTOSPI2, OCTOSPIM, OPAMP, OPAMP1,
    OPAMP2, OTFDEC1, OTFDEC2, PSSI, PWR, QUADSPI, RAMECC, RAMECC1,
    RAMECC2, RAMECC3, RCC, RNG, RTC, SAI1, SAI2, SAI3,
    SAI4, SDMMC1, SDMMC2, SPDIFRX, SPI1, SPI2, SPI3, SPI4,
    SPI5, SPI6, SWPMI1, SYSCFG, TAMP, TIM1, TIM12, TIM13,
    TIM14, TIM15, TIM16, TIM17, TIM2, TIM23, TIM24, TIM3,
    TIM4, TIM5, TIM6, TIM7, TIM8, UART4, UART5, UART7,
    UART8, UART9, USART1, USART10, USART2, USART3, USART6, USB1_OTG_HS,
    USB2_OTG_FS, VREFBUF, WWDG1, WWDG2,
}
