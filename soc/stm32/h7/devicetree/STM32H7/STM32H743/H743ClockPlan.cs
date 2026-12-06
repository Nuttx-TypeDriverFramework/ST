namespace ST.STM32.STM32H7.STM32H743;

/// <summary>
/// STM32H743/H753 core power supply topology (RM0433 §6.6).
/// STM32H743 has NO internal SMPS; boards supply VDDLDO via the internal LDO
/// (e.g. STM32H743XIH6 Core Board V1.1 external 1.8 V LDO U9 -> VDDLDO, PWR_LDO_SUPPLY)
/// or external bypass.
/// </summary>
public enum H743SupplyMode
{
    LdoOnly = 0,
    ExternalBypass = 1
}

public sealed class H743ClockPlan : Stm32H7ClockPlan
{
    public const uint MaxCpuHzVos0 = 480_000_000;        // DS12110 Rev V VOS0 max SYSCLK = 480 MHz
    public const uint MaxHclkHzVos0 = 240_000_000;       // DS12110 Rev V VOS0 max HCLK = 240 MHz
    public const uint MaxApbHzVos0 = 120_000_000;        // DS12110 Rev V VOS0 max PCLK1/2/3/4 = 120 MHz
    public const uint MaxFmcSdclkCeilingHz = 100_000_000; // DS12110 Table 71 SDRAM SDCLK <= 100 MHz
    public const ulong MaxWideVcoRevVHz = 960_000_000UL; // RM0433 Rev V wide VCO range: 192..960 MHz

    public override required uint HseCrystalHz { get; init; }
    public H743SupplyMode SupplyMode { get; init; } = H743SupplyMode.LdoOnly;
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

    public override uint MaxFmcSdclkHz => MaxFmcSdclkCeilingHz;
    internal override OspiClockSource WireOspiSource =>
        Enum.IsDefined(QspiSource) ? (OspiClockSource)(int)QspiSource : OspiClockSource.D1Hclk;
    internal override uint WireSupplyMode => Enum.IsDefined(SupplyMode) ? (uint)SupplyMode : 0u;

    protected override string ChipFamilyTag => "H743";
    protected override uint MaxCpuHz => MaxCpuHzVos0;
    protected override uint MaxHclkHz => MaxHclkHzVos0;
    protected override uint MaxApbHz => MaxApbHzVos0;
    protected override uint MaxExplicitPll1QHz => MaxHclkHzVos0;
    protected override uint MaxSdmmcPll1QHz => MaxHclkHzVos0;
    protected override uint MaxFmcPll1QHz => MaxHclkHzVos0;
    protected override uint MaxXspiPll1QHz => MaxHclkHzVos0;
    protected override ulong MaxPll2WideVcoHz => MaxWideVcoRevVHz;
    protected override ulong MaxPll2RHz => MaxHclkHzVos0;
    protected override ulong MaxPll3ValidateWideVcoHz => MaxWideVcoRevVHz;
    protected override uint Spi456MaxKernelHz => MaxApbHzVos0;
    protected override string XspiSourceName => "QspiSource";
    protected override string VosScaleMacro =>
        CpuHz > 400_000_000u ? "PWR_REGULATOR_VOLTAGE_SCALE0" : "PWR_REGULATOR_VOLTAGE_SCALE1";

    protected override void ValidateVariantSources()
    {
        if (!Enum.IsDefined(SupplyMode) || !Enum.IsDefined(QspiSource))
            throw new InvalidDataException("OSCFG_CLOCK: invalid H743 clock source or supply mode enum");
        if (SupplyMode != H743SupplyMode.LdoOnly && SystemSource == SystemClockSource.Pll1P && CpuHz > 400_000_000u)
            throw new InvalidDataException("OSCFG_CLOCK: STM32H743 VOS0 (> 400 MHz, up to 480 MHz) requires SupplyMode=LdoOnly (PWR_LDO_SUPPLY)");
    }

    protected override void ValidateVariantPll1()
    {
        if ((Pll1Source == Pll1ClockSource.HseCrystal && HseCrystalHz == 0) ||
            Pll1M is < 1 or > 63 || Pll1N is < 4 or > 512 ||
            Pll1P is < 2 or > 128 || Pll1P % 2 != 0 ||
            PllSourceHz % Pll1M != 0)
            throw new InvalidDataException("OSCFG_CLOCK: H743 PLL1 requires legal Pll1M (1..63), Pll1N (4..512), and even Pll1P (2..128)");

        uint pll1InHz = PllSourceHz / Pll1M;
        if (pll1InHz is < 1_000_000u or > 16_000_000u)
            throw new InvalidDataException("OSCFG_CLOCK: H743 PLL1 input reference frequency must be within 1..16 MHz");

        bool validVco = pll1InHz < 2_000_000u
            ? VcoHz is >= 150_000_000UL and <= 420_000_000UL
            : VcoHz is >= 192_000_000UL and <= MaxWideVcoRevVHz;
        if (!validVco || VcoHz % Pll1P != 0 || VcoHz / Pll1P > MaxCpuHzVos0)
            throw new InvalidDataException("OSCFG_CLOCK: H743 PLL1 VCO or PLL1P output out of RM0433/DS12110 Rev V limits (VCO <= 960 MHz, SYSCLK <= 480 MHz)");
    }

    protected override bool IsUartOnApb2(UartPeripheral instance) =>
        H743HalRoutes.Uarts.TryGetValue(instance.Name, out var uart) ? uart.Apb2 :
            throw new InvalidDataException($"OSCFG_CLOCK: unsupported H743 UART kernel clock for {instance.Name}");

    public override uint UsbKernelHz(USBPeripheral instance)
    {
        ArgumentNullException.ThrowIfNull(instance);
        return instance.Name switch
        {
            "USB1_OTG_HS" or "USB2_OTG_FS" => UsbKerHz,
            _ => throw new InvalidDataException($"OSCFG_CLOCK: unsupported H743 USB kernel clock for {instance.Name}")
        };
    }

    public override uint QspiKernelHz(QUADSPIPeripheral instance)
    {
        ArgumentNullException.ThrowIfNull(instance);
        return instance.Name switch
        {
            "QUADSPI" => QspiKerHz,
            _ => throw new InvalidDataException($"OSCFG_CLOCK: unsupported H743 QUADSPI kernel clock for {instance.Name}")
        };
    }

    public override uint I2cKernelHz(I2CPeripheral instance)
    {
        ArgumentNullException.ThrowIfNull(instance);
        return instance.Name switch
        {
            "I2C1" or "I2C2" or "I2C3" => I2c1235KerHz,
            "I2C4" => I2c4KerHz,
            _ => throw new InvalidDataException($"OSCFG_CLOCK: unsupported H743 I2C kernel clock for {instance.Name}")
        };
    }

    public override uint FdcanKernelHz(FDCANPeripheral instance)
    {
        ArgumentNullException.ThrowIfNull(instance);
        return instance.Name switch
        {
            "FDCAN1" or "FDCAN2" => FdcanKerHz,
            _ => throw new InvalidDataException($"OSCFG_CLOCK: unsupported H743 FDCAN kernel clock for {instance.Name}")
        };
    }
}
