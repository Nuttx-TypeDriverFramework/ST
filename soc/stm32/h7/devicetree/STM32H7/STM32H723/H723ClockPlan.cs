namespace ST.STM32.STM32H7.STM32H723;

public sealed class H723ClockPlan : Stm32H7ClockPlan
{
    public override required uint HseCrystalHz { get; init; }
    public override required Pll1ClockSource Pll1Source { get; init; }
    public override required uint Pll1M { get; init; }
    public override required uint Pll1N { get; init; }
    public override required uint Pll1P { get; init; }
    public override required SystemClockSource SystemSource { get; init; }
    public override required uint CpuDivider { get; init; }
    public override required uint AhbDivider { get; init; }
    public override required uint Apb1Divider { get; init; }
    public override required uint Apb2Divider { get; init; }
    public override required uint Apb3Divider { get; init; }
    public override required uint Apb4Divider { get; init; }

    protected override string ChipFamilyTag => "H723";
    protected override string Usart16HalKey => "Usart16910ClockSelection";
    protected override string Usart16Pclk2Macro => "RCC_USART16910CLKSOURCE_D2PCLK2";
    protected override string Usart16HsiMacro => "RCC_USART16910CLKSOURCE_HSI";
    protected override string Usart16KernelHzKey => "Usart16910KernelHz";
    protected override string Usart234578Pclk1Macro => "RCC_USART234578CLKSOURCE_PCLK1";

    protected override void ValidateVariantSources()
    {
        if (!Enum.IsDefined(OspiSource))
            throw new InvalidDataException("OSCFG_CLOCK: invalid H723 clock source enum");
    }

    protected override void ValidateVariantPll1()
    {
        if ((Pll1Source == Pll1ClockSource.HseCrystal && HseCrystalHz == 0) ||
            Pll1M is < 1 or > 63 || Pll1N is < 4 or > 512 ||
            Pll1P is < 1 or > 128 || (Pll1P != 1 && Pll1P % 2 != 0) ||
            PllSourceHz % Pll1M != 0 || PllSourceHz / Pll1M is < 2_000_000 or >= 4_000_000 ||
            VcoHz is < 192_000_000 or > 836_000_000 || VcoHz % Pll1P != 0 ||
            VcoHz / Pll1P > 550_000_000)
            throw new InvalidDataException("OSCFG_CLOCK: PLL1 requires a 2 to <4 MHz input, wide VCO, and legal H723 PLL1P output");
    }

    protected override void ValidateVariantPll3()
    {
        if (UsbSource == UsbClockSource.Pll3Q && (Pll3P is < 2 or > 128 || Pll3R is < 2 or > 128))
            throw new InvalidDataException("OSCFG_CLOCK: PLL3P and PLL3R must be within 2..128 to prevent RCC PLL3DIVR underflow");
        if (UsesPll3RForPeriphs && Pll3R is < 2 or > 128)
            throw new InvalidDataException("OSCFG_CLOCK: PLL3R must be within 2..128 when I2C uses PLL3R");
        if (Pll3P != 0 && Pll3P is < 2 or > 128)
            throw new InvalidDataException("OSCFG_CLOCK: PLL3P must be within 2..128");
    }

    protected override bool IsUartOnApb2(UartPeripheral instance) =>
        H723HalRoutes.Uarts.TryGetValue(instance.Name, out var uart) ? uart.Apb2 :
            throw new InvalidDataException($"OSCFG_CLOCK: unsupported H723 UART kernel clock for {instance.Name}");

    public override uint UsbKernelHz(USBPeripheral instance)
    {
        ArgumentNullException.ThrowIfNull(instance);
        return instance.Name switch
        {
            "USB1_OTG_HS" => UsbKerHz,
            _ => throw new InvalidDataException($"OSCFG_CLOCK: unsupported H723 USB kernel clock for {instance.Name}")
        };
    }

    public override uint OspiKernelHz(OCTOSPIPeripheral instance)
    {
        ArgumentNullException.ThrowIfNull(instance);
        return instance.Name switch
        {
            "OCTOSPI1" or "OCTOSPI2" => OspiKerHz,
            _ => throw new InvalidDataException($"OSCFG_CLOCK: unsupported H723 OCTOSPI kernel clock for {instance.Name}")
        };
    }

    public override uint I2cKernelHz(I2CPeripheral instance)
    {
        ArgumentNullException.ThrowIfNull(instance);
        return instance.Name switch
        {
            "I2C1" or "I2C2" or "I2C3" or "I2C5" => I2c1235KerHz,
            "I2C4" => I2c4KerHz,
            _ => throw new InvalidDataException($"OSCFG_CLOCK: unsupported H723 I2C kernel clock for {instance.Name}")
        };
    }

    public override uint FdcanKernelHz(FDCANPeripheral instance)
    {
        ArgumentNullException.ThrowIfNull(instance);
        return instance.Name switch
        {
            "FDCAN1" or "FDCAN2" or "FDCAN3" => FdcanKerHz,
            _ => throw new InvalidDataException($"OSCFG_CLOCK: unsupported H723 FDCAN kernel clock for {instance.Name}")
        };
    }
}
