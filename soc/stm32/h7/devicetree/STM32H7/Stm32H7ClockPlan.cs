using System.Globalization;

namespace ST.STM32.STM32H7;

public abstract class Stm32H7ClockPlan
{
    public const uint HsiHz = 64_000_000;
    public const uint CsiHz = 4_000_000;
    public const uint Hsi48Hz = 48_000_000;
    public const uint UsbTargetHz = 48_000_000;
    public const uint UsbDeviceMinHz = 47_880_000;  // 48 MHz - 0.25%
    public const uint UsbDeviceMaxHz = 48_120_000;  // 48 MHz + 0.25%
    public const uint UsbHostMinHz = 47_976_000;    // 48 MHz - 500 ppm
    public const uint UsbHostMaxHz = 48_024_000;    // 48 MHz + 500 ppm
    public const uint MaxAdcKernelHz = 100_000_000; // f_ADC <= 50 MHz after async /2 prescaler
    public const uint MaxFdcanKernelHz = 100_000_000;

    public virtual uint HseCrystalHz { get; init; }
    public virtual Pll1ClockSource Pll1Source { get; init; } = Pll1ClockSource.Hsi;
    public virtual SystemClockSource SystemSource { get; init; } = SystemClockSource.Hsi;
    public virtual uint CpuDivider { get; init; } = 1u;
    public virtual uint AhbDivider { get; init; } = 1u;
    public virtual uint Apb1Divider { get; init; } = 1u;
    public virtual uint Apb2Divider { get; init; } = 1u;
    public virtual uint Apb3Divider { get; init; } = 1u;
    public virtual uint Apb4Divider { get; init; } = 1u;
    public virtual uint Pll1M { get; init; }
    public virtual uint Pll1N { get; init; }
    public virtual uint Pll1P { get; init; }
    public virtual uint? Pll1Q { get; init; }
    public uint Pll2M { get; init; }
    public uint Pll2N { get; init; }
    public uint? Pll2P { get; init; }
    public uint? Pll2Q { get; init; }
    public uint Pll2R { get; init; }
    public uint Pll3M { get; init; }
    public uint Pll3N { get; init; }
    public uint Pll3P { get; init; }
    public uint Pll3Q { get; init; }
    public uint Pll3R { get; init; }
    public UartClockSource? Usart16910Source { get; init; }
    public UartClockSource? Usart234578Source { get; init; }
    public UartClockSource? Lpuart1Source { get; init; }
    public SdmmcClockSource SdmmcSource { get; init; } = SdmmcClockSource.None;
    public UsbClockSource UsbSource { get; init; } = UsbClockSource.None;
    public FmcClockSource FmcSource { get; init; } = FmcClockSource.D1Hclk;
    public OspiClockSource OspiSource { get; init; } = OspiClockSource.D1Hclk;
    public QspiClockSource QspiSource { get; init; } = QspiClockSource.D1Hclk;
    public I2c1235ClockSource I2c1235Source { get; init; } = I2c1235ClockSource.D2Pclk1;
    public I2c4ClockSource I2c4Source { get; init; } = I2c4ClockSource.D3Pclk1;
    public AdcClockSource AdcSource { get; init; } = AdcClockSource.None;
    public FdcanClockSource FdcanSource { get; init; } = FdcanClockSource.None;
    public bool HasLseCrystal { get; init; }
    public bool UsbHostClockRequired { get; init; }

    public virtual uint MaxFmcSdclkHz => 137_500_000u;
    public virtual ulong MaxPll3WideVcoHz => 836_000_000UL;

    internal virtual OspiClockSource WireOspiSource =>
        Enum.IsDefined(OspiSource) ? OspiSource : OspiClockSource.D1Hclk;

    internal virtual uint WireSupplyMode => 0u;

    protected bool UsesPll2R =>
        SdmmcSource == SdmmcClockSource.Pll2R ||
        FmcSource == FmcClockSource.Pll2R ||
        WireOspiSource == OspiClockSource.Pll2R;

    internal bool UsesPll2 =>
        UsesPll2R || Pll2P.HasValue || Pll2Q.HasValue ||
        AdcSource == AdcClockSource.Pll2P || FdcanSource == FdcanClockSource.Pll2Q;

    protected bool UsesPll3RForPeriphs =>
        I2c1235Source == I2c1235ClockSource.Pll3R ||
        I2c4Source == I2c4ClockSource.Pll3R ||
        AdcSource == AdcClockSource.Pll3R;

    protected bool UsesExplicitPll3R => Pll3M != 0u && Pll3N != 0u && Pll3R != 0u;
    protected bool UsesPll3R => UsesPll3RForPeriphs || UsesExplicitPll3R;
    internal bool UsesPll3 => UsbSource == UsbClockSource.Pll3Q || UsesPll3R;

    public virtual bool HasZeroDividerCore =>
        CpuDivider == 0 ||
        AhbDivider == 0 ||
        (SystemSource == SystemClockSource.Pll1P && (Pll1M == 0 || Pll1P == 0 || Pll1Q is 0u)) ||
        (UsesPll2R && (Pll2M == 0 || Pll2R == 0)) ||
        ((Pll2P.HasValue || Pll2Q.HasValue || AdcSource == AdcClockSource.Pll2P || FdcanSource == FdcanClockSource.Pll2Q) && Pll2M == 0) ||
        (AdcSource == AdcClockSource.Pll2P && !Pll2P.HasValue) ||
        (FdcanSource == FdcanClockSource.Pll2Q && !Pll2Q.HasValue) ||
        Pll2P is 0u ||
        Pll2Q is 0u ||
        (UsbSource == UsbClockSource.Pll3Q && (Pll3M == 0 || Pll3Q == 0)) ||
        (UsesPll3RForPeriphs && (Pll3M == 0 || Pll3R == 0));

    public uint PllSourceHz => Pll1Source == Pll1ClockSource.HseCrystal ? HseCrystalHz : HsiHz;
    protected ulong VcoHz => Pll1M == 0 ? 0UL : (ulong)(PllSourceHz / Pll1M) * Pll1N;
    protected ulong Pll2VcoHz => Pll2M == 0 ? 0UL : (ulong)(PllSourceHz / Pll2M) * Pll2N;
    protected ulong Pll3VcoHz => Pll3M == 0 ? 0UL : (ulong)(PllSourceHz / Pll3M) * Pll3N;
    protected uint SystemHz => SystemSource == SystemClockSource.Hsi ? HsiHz : (uint)(VcoHz / Pll1P);

    public virtual uint CpuHz => SystemHz / CpuDivider;
    public virtual uint HclkHz => CpuHz / AhbDivider;
    public uint Pclk1Hz => HclkHz / Apb1Divider;
    public uint Pclk2Hz => HclkHz / Apb2Divider;
    public uint Pclk3Hz => HclkHz / Apb3Divider;
    public uint Pclk4Hz => HclkHz / Apb4Divider;
    public uint TimApb1KernelHz => Apb1Divider == 1u ? Pclk1Hz : Pclk1Hz * 2u;
    public uint TimApb2KernelHz => Apb2Divider == 1u ? Pclk2Hz : Pclk2Hz * 2u;
    public uint EffectivePll1Q => Pll1Q ?? Math.Clamp((uint)((VcoHz + 199_999_999UL) / 200_000_000UL), 4u, 128u);
    public uint Pll1QHz => SystemSource == SystemClockSource.Hsi || EffectivePll1Q == 0u ? 0u : (uint)(VcoHz / EffectivePll1Q);
    public uint Pll2PHz => Pll2P is not { } p || p == 0u || Pll2M == 0u ? 0u : (uint)(Pll2VcoHz / p);
    public uint Pll2QHz => Pll2Q is not { } q || q == 0u || Pll2M == 0u ? 0u : (uint)(Pll2VcoHz / q);
    public uint Pll2RHz => !UsesPll2R || Pll2M == 0 || Pll2R == 0 ? 0u : (uint)(Pll2VcoHz / Pll2R);
    public uint Pll3QHz => UsbSource != UsbClockSource.Pll3Q || Pll3M == 0 || Pll3Q == 0 ? 0u : (uint)(Pll3VcoHz / Pll3Q);
    public uint Pll3RHz => !UsesPll3R || Pll3M == 0 || Pll3R == 0 ? 0u : (uint)(Pll3VcoHz / Pll3R);
    public uint LtdcKerHz => Pll3RHz;
    public bool UsbCrsSync => UsbSource == UsbClockSource.Hsi48;

    public uint I2c1235KerHz => I2c1235Source switch
    {
        I2c1235ClockSource.D2Pclk1 => Pclk1Hz,
        I2c1235ClockSource.Pll3R => Pll3RHz,
        I2c1235ClockSource.Hsi => HsiHz,
        I2c1235ClockSource.Csi => CsiHz,
        _ => 0u
    };

    public uint I2c4KerHz => I2c4Source switch
    {
        I2c4ClockSource.D3Pclk1 => Pclk4Hz,
        I2c4ClockSource.Pll3R => Pll3RHz,
        I2c4ClockSource.Hsi => HsiHz,
        I2c4ClockSource.Csi => CsiHz,
        _ => 0u
    };

    public uint SdmmcKerHz => SdmmcSource switch
    {
        SdmmcClockSource.Pll1Q => Pll1QHz,
        SdmmcClockSource.Pll2R => Pll2RHz,
        _ => 0u
    };

    public uint UsbKerHz => UsbSource switch
    {
        UsbClockSource.Hsi48 => Hsi48Hz,
        UsbClockSource.Pll3Q => Pll3QHz,
        UsbClockSource.Pll1Q => Pll1QHz,
        _ => 0u
    };

    public virtual uint FmcKerHz => FmcSource switch
    {
        FmcClockSource.D1Hclk => HclkHz,
        FmcClockSource.Pll1Q => Pll1QHz,
        FmcClockSource.Pll2R => Pll2RHz,
        FmcClockSource.Clkp => HsiHz,
        _ => 0u
    };

    public uint OspiKerHz => OspiSource switch
    {
        OspiClockSource.D1Hclk => HclkHz,
        OspiClockSource.Pll1Q => Pll1QHz,
        OspiClockSource.Pll2R => Pll2RHz,
        OspiClockSource.Clkp => HsiHz,
        _ => 0u
    };

    public uint QspiKerHz => QspiSource switch
    {
        QspiClockSource.D1Hclk => HclkHz,
        QspiClockSource.Pll1Q => Pll1QHz,
        QspiClockSource.Pll2R => Pll2RHz,
        QspiClockSource.Clkp => HsiHz,
        _ => 0u
    };

    public uint AdcKerHz => AdcSource switch
    {
        AdcClockSource.Pll2P => Pll2PHz,
        AdcClockSource.Pll3R => Pll3RHz,
        AdcClockSource.Clkp => HsiHz,
        _ => 0u
    };

    public uint FdcanKerHz => FdcanSource switch
    {
        FdcanClockSource.Hse => HseCrystalHz,
        FdcanClockSource.Pll1Q => Pll1QHz,
        FdcanClockSource.Pll2Q => Pll2QHz,
        _ => 0u
    };

    // Sub-series silicon limits & HAL descriptors overridden by H723ClockPlan / H743ClockPlan
    protected virtual string ChipFamilyTag => "STM32H7";
    protected virtual uint MaxCpuHz => 550_000_000u;
    protected virtual uint MaxHclkHz => 275_000_000u;
    protected virtual uint MaxApbHz => 137_500_000u;
    protected virtual uint MaxExplicitPll1QHz => 200_000_000u;
    protected virtual uint MaxSdmmcPll1QHz => 200_000_000u;
    protected virtual uint MaxFmcPll1QHz => 275_000_000u;
    protected virtual uint MaxXspiPll1QHz => 275_000_000u;
    protected virtual ulong MaxPll2WideVcoHz => 836_000_000UL;
    protected virtual ulong MaxPll2RHz => SdmmcSource == SdmmcClockSource.Pll2R ? 200_000_000UL : 275_000_000UL;
    protected virtual ulong MaxPll3ValidateWideVcoHz => 836_000_000UL;
    protected virtual uint Spi456MaxKernelHz => 125_000_000u;
    protected virtual string XspiSourceName => "OspiSource";
    protected virtual string VosScaleMacro => "PWR_REGULATOR_VOLTAGE_SCALE0";
    protected virtual uint FlashStepHz => 70_000_000u;
    protected virtual string Usart16HalKey => "Usart16ClockSelection";
    protected virtual string Usart16Pclk2Macro => "RCC_USART16CLKSOURCE_D2PCLK2";
    protected virtual string Usart16HsiMacro => "RCC_USART16CLKSOURCE_HSI";
    protected virtual string Usart16KernelHzKey => "Usart16KernelHz";
    protected virtual string Usart234578Pclk1Macro => "RCC_USART234578CLKSOURCE_D2PCLK1";

    protected virtual void ValidateVariantSources() { }
    protected virtual void ValidateVariantPll1() { }
    protected virtual void ValidateVariantPll3() { }
    protected virtual bool IsUartOnApb2(UartPeripheral instance) =>
        throw new InvalidDataException($"OSCFG_CLOCK: unsupported {ChipFamilyTag} UART kernel clock for {instance.Name}");

    public virtual void Validate() => ValidateCommon();

    protected void ValidateCommon()
    {
        static bool CoreDivider(uint divider) => divider is 1 or 2 or 4 or 8 or 16 or 64 or 128 or 256 or 512;

        if (!Enum.IsDefined(Pll1Source) || !Enum.IsDefined(SystemSource) ||
            !Enum.IsDefined(SdmmcSource) || !Enum.IsDefined(UsbSource) ||
            !Enum.IsDefined(FmcSource) || !Enum.IsDefined(I2c1235Source) ||
            !Enum.IsDefined(I2c4Source) || !Enum.IsDefined(AdcSource) ||
            !Enum.IsDefined(FdcanSource))
            throw new InvalidDataException($"OSCFG_CLOCK: invalid {ChipFamilyTag} clock source enum");

        ValidateVariantSources();

        if (SystemSource == SystemClockSource.Pll1P)
            ValidateVariantPll1();

        if (Pll1Q is { } explicitPll1Q)
        {
            if (SystemSource != SystemClockSource.Pll1P)
                throw new InvalidDataException("OSCFG_CLOCK: explicit Pll1Q requires SystemSource=Pll1P");
            if (explicitPll1Q is < 1 or > 128)
                throw new InvalidDataException("OSCFG_CLOCK: Pll1Q divider must be within 1..128");
            if ((VcoHz + explicitPll1Q - 1UL) / explicitPll1Q > MaxExplicitPll1QHz || Pll1QHz == 0u)
                throw new InvalidDataException($"OSCFG_CLOCK: explicit {ChipFamilyTag} PLL1Q output exceeds {MaxExplicitPll1QHz / 1_000_000u} MHz ceiling");
        }

        if (SdmmcSource == SdmmcClockSource.Pll1Q &&
            (SystemSource != SystemClockSource.Pll1P || Pll1QHz == 0 || Pll1QHz > MaxSdmmcPll1QHz))
            throw new InvalidDataException($"OSCFG_CLOCK: SdmmcSource=Pll1Q requires SystemSource=Pll1P and PLL1Q <= {MaxSdmmcPll1QHz / 1_000_000u} MHz");

        if (FmcSource == FmcClockSource.Pll1Q &&
            (SystemSource != SystemClockSource.Pll1P || Pll1QHz == 0 || Pll1QHz > MaxFmcPll1QHz))
            throw new InvalidDataException($"OSCFG_CLOCK: FmcSource=Pll1Q requires SystemSource=Pll1P and PLL1Q <= {MaxFmcPll1QHz / 1_000_000u} MHz");

        if (WireOspiSource == OspiClockSource.Pll1Q &&
            (SystemSource != SystemClockSource.Pll1P || Pll1QHz == 0 || Pll1QHz > MaxXspiPll1QHz))
            throw new InvalidDataException($"OSCFG_CLOCK: {XspiSourceName}=Pll1Q requires SystemSource=Pll1P and PLL1Q <= {MaxXspiPll1QHz / 1_000_000u} MHz");

        if (FdcanSource == FdcanClockSource.Hse)
        {
            if (HseCrystalHz == 0u || HseCrystalHz > MaxFdcanKernelHz)
                throw new InvalidDataException($"OSCFG_CLOCK: FdcanSource=Hse requires 0 < HseCrystalHz <= 100 MHz (got {HseCrystalHz} Hz)");
        }
        else if (FdcanSource == FdcanClockSource.Pll1Q)
        {
            if (SystemSource != SystemClockSource.Pll1P || Pll1QHz == 0u || (VcoHz + EffectivePll1Q - 1UL) / EffectivePll1Q > MaxFdcanKernelHz)
                throw new InvalidDataException($"OSCFG_CLOCK: FdcanSource=Pll1Q requires SystemSource=Pll1P and PLL1Q <= 100 MHz (got {Pll1QHz} Hz)");
        }

        if (UsesPll2)
        {
            if ((Pll1Source == Pll1ClockSource.HseCrystal && HseCrystalHz == 0) ||
                Pll2M is < 1 or > 63 || Pll2N is < 4 or > 512 ||
                PllSourceHz % Pll2M != 0)
                throw new InvalidDataException("OSCFG_CLOCK: PLL2 requires valid shared PLL source and legal Pll2M (1..63), Pll2N (4..512) dividers");
            if (Pll2P is { } p2p && p2p is < 1 or > 128)
                throw new InvalidDataException("OSCFG_CLOCK: Pll2P divider must be within 1..128");
            if (AdcSource == AdcClockSource.Pll2P && !Pll2P.HasValue)
                throw new InvalidDataException("OSCFG_CLOCK: AdcSource=Pll2P requires a Pll2P divider (1..128)");
            if (Pll2Q is { } p2q && p2q is < 1 or > 128)
                throw new InvalidDataException("OSCFG_CLOCK: Pll2Q divider must be within 1..128");
            if (FdcanSource == FdcanClockSource.Pll2Q && !Pll2Q.HasValue)
                throw new InvalidDataException("OSCFG_CLOCK: FdcanSource=Pll2Q requires a Pll2Q divider (1..128)");
            if (UsesPll2R && Pll2R is < 1 or > 128)
                throw new InvalidDataException($"OSCFG_CLOCK: Pll2R divider must be within 1..128 when SdmmcSource=Pll2R, FmcSource=Pll2R, or {XspiSourceName}=Pll2R");
            if (!UsesPll2R && Pll2R != 0 && Pll2R > 128)
                throw new InvalidDataException("OSCFG_CLOCK: Pll2R divider must be within 1..128");
            uint pll2InHz = PllSourceHz / Pll2M;
            if (pll2InHz is < 1_000_000u or > 16_000_000u)
                throw new InvalidDataException("OSCFG_CLOCK: PLL2 input reference frequency must be within 1..16 MHz");
            bool validVco = pll2InHz < 2_000_000u
                ? Pll2VcoHz is >= 150_000_000UL and <= 420_000_000UL
                : Pll2VcoHz >= 192_000_000UL && Pll2VcoHz <= MaxPll2WideVcoHz;
            if (!validVco)
                throw new InvalidDataException($"OSCFG_CLOCK: PLL2 VCO frequency out of {ChipFamilyTag} range");
            if (Pll2P is { } p2pCheck && ((Pll2VcoHz + p2pCheck - 1UL) / p2pCheck > MaxCpuHz || Pll2PHz == 0u))
                throw new InvalidDataException($"OSCFG_CLOCK: PLL2P output exceeds {MaxCpuHz / 1_000_000u} MHz {ChipFamilyTag} VOS0 ceiling");
            if (AdcSource == AdcClockSource.Pll2P && ((Pll2VcoHz + Pll2P!.Value - 1UL) / Pll2P.Value > MaxAdcKernelHz || Pll2PHz == 0u))
                throw new InvalidDataException($"OSCFG_CLOCK: PLL2P ({Pll2PHz} Hz) exceeds 100 MHz ADC kernel clock ceiling (f_ADC <= 50 MHz after async /2)");
            if (Pll2Q is { } p2qCheck && ((Pll2VcoHz + p2qCheck - 1UL) / p2qCheck > MaxCpuHz || Pll2QHz == 0u))
                throw new InvalidDataException($"OSCFG_CLOCK: PLL2Q output exceeds {MaxCpuHz / 1_000_000u} MHz {ChipFamilyTag} VOS0 ceiling");
            if (FdcanSource == FdcanClockSource.Pll2Q && ((Pll2VcoHz + Pll2Q!.Value - 1UL) / Pll2Q.Value > MaxFdcanKernelHz || Pll2QHz == 0u))
                throw new InvalidDataException($"OSCFG_CLOCK: PLL2Q ({Pll2QHz} Hz) exceeds 100 MHz FDCAN kernel clock ceiling");
            if (UsesPll2R && ((Pll2VcoHz + Pll2R - 1UL) / Pll2R > MaxPll2RHz || Pll2RHz == 0u))
                throw new InvalidDataException($"OSCFG_CLOCK: PLL2R output exceeds {MaxPll2RHz / 1_000_000UL} MHz limit");
        }
        else if (Pll2M != 0 || Pll2N != 0 || Pll2R != 0)
        {
            throw new InvalidDataException($"OSCFG_CLOCK: Pll2M/Pll2N/Pll2R must be 0 unless PLL2 is used (SdmmcSource=Pll2R, FmcSource=Pll2R, {XspiSourceName}=Pll2R, Pll2P, or Pll2Q)");
        }

        if (UsesPll3)
        {
            if ((Pll1Source == Pll1ClockSource.HseCrystal && HseCrystalHz == 0) ||
                Pll3M is < 1 or > 63 || Pll3N is < 4 or > 512 ||
                PllSourceHz % Pll3M != 0)
                throw new InvalidDataException("OSCFG_CLOCK: PLL3 requires valid shared PLL source and legal Pll3M (1..63), Pll3N (4..512) dividers");
            if (UsbSource == UsbClockSource.Pll3Q && Pll3Q is < 1 or > 128)
                throw new InvalidDataException("OSCFG_CLOCK: Pll3Q divider must be within 1..128 when UsbSource=Pll3Q");
            if (UsbSource != UsbClockSource.Pll3Q && Pll3Q != 0 && Pll3Q > 128)
                throw new InvalidDataException("OSCFG_CLOCK: Pll3Q divider must be within 1..128");
            if (UsesPll3R && Pll3R is < 1 or > 128)
                throw new InvalidDataException("OSCFG_CLOCK: PLL3R must be within 1..128 when PLL3R is enabled");
            if (Pll3P != 0 && Pll3P is < 1 or > 128)
                throw new InvalidDataException("OSCFG_CLOCK: PLL3P must be within 1..128");
            ValidateVariantPll3();
            uint pll3InHz = PllSourceHz / Pll3M;
            if (pll3InHz is < 1_000_000u or > 16_000_000u)
                throw new InvalidDataException("OSCFG_CLOCK: PLL3 input reference frequency must be within 1..16 MHz");
            bool validVco = pll3InHz < 2_000_000u
                ? Pll3VcoHz is >= 150_000_000UL and <= 420_000_000UL
                : Pll3VcoHz >= 192_000_000UL && Pll3VcoHz <= MaxPll3ValidateWideVcoHz;
            if (!validVco)
                throw new InvalidDataException($"OSCFG_CLOCK: PLL3 VCO frequency out of {ChipFamilyTag} range");
            if (UsbSource == UsbClockSource.Pll3Q)
            {
                if (UsbHostClockRequired && Pll1Source != Pll1ClockSource.HseCrystal)
                    throw new InvalidDataException("OSCFG_CLOCK: USB Host mode requires HSE crystal reference for PLL3Q (+/-500 ppm)");
                if (!IsUsbClockInRange(Pll3VcoHz, Pll3Q, UsbHostClockRequired))
                    throw new InvalidDataException(UsbHostClockRequired
                        ? $"OSCFG_CLOCK: PLL3Q ({Pll3QHz} Hz) must be 48 MHz +/- 500 ppm for USB Host mode"
                        : $"OSCFG_CLOCK: PLL3Q ({Pll3QHz} Hz) must be 48 MHz +/- 0.25% for USB");
            }
            if (UsesPll3RForPeriphs && ((Pll3VcoHz + Pll3R - 1UL) / Pll3R > MaxApbHz || Pll3RHz == 0u))
                throw new InvalidDataException($"OSCFG_CLOCK: PLL3R output exceeds {ChipFamilyTag} I2C kernel clock ceiling ({MaxApbHz} Hz)");
            if (AdcSource == AdcClockSource.Pll3R && ((Pll3VcoHz + Pll3R - 1UL) / Pll3R > MaxAdcKernelHz || Pll3RHz == 0u))
                throw new InvalidDataException($"OSCFG_CLOCK: PLL3R ({Pll3RHz} Hz) exceeds 100 MHz ADC kernel clock ceiling (f_ADC <= 50 MHz after async /2)");
        }
        else if (Pll3M != 0 || Pll3N != 0 || Pll3P != 0 || Pll3Q != 0 || Pll3R != 0)
        {
            throw new InvalidDataException("OSCFG_CLOCK: partial manual PLL3 dividers supplied; specify complete Pll3M/Pll3N/Pll3R or leave all 0");
        }

        if (UsbSource != UsbClockSource.Pll3Q)
        {
            if (UsbSource == UsbClockSource.Pll1Q)
            {
                if (SystemSource != SystemClockSource.Pll1P)
                    throw new InvalidDataException("OSCFG_CLOCK: UsbSource=Pll1Q requires SystemSource=Pll1P");
                if (UsbHostClockRequired && Pll1Source != Pll1ClockSource.HseCrystal)
                    throw new InvalidDataException("OSCFG_CLOCK: USB Host mode requires HSE crystal reference for PLL1Q (+/-500 ppm)");
                if (!IsUsbClockInRange(VcoHz, EffectivePll1Q, UsbHostClockRequired))
                    throw new InvalidDataException(UsbHostClockRequired
                        ? $"OSCFG_CLOCK: PLL1Q ({Pll1QHz} Hz) must be 48 MHz +/- 500 ppm for USB Host mode"
                        : $"OSCFG_CLOCK: PLL1Q ({Pll1QHz} Hz) must be 48 MHz +/- 0.25% for USB");
            }
            else if (UsbSource == UsbClockSource.Hsi48)
            {
                if (UsbHostClockRequired && !HasLseCrystal)
                    throw new InvalidDataException("OSCFG_CLOCK: UsbSource=Hsi48 is rejected in USB Host mode without a 32.768 kHz LSE crystal");
            }
            else if (UsbHostClockRequired)
            {
                throw new InvalidDataException("OSCFG_CLOCK: USB Host mode requires an enabled 48 MHz USB clock source");
            }
        }

        if (!CoreDivider(CpuDivider) || !CoreDivider(AhbDivider) || SystemHz % CpuDivider != 0 ||
            CpuHz % AhbDivider != 0 || CpuHz > MaxCpuHz || HclkHz > MaxHclkHz)
            throw new InvalidDataException($"OSCFG_CLOCK: invalid {ChipFamilyTag} CPU or AHB frequency/divider");
        foreach (var divider in new[] { Apb1Divider, Apb2Divider, Apb3Divider, Apb4Divider })
            if (divider is not (1 or 2 or 4 or 8 or 16) || HclkHz % divider != 0 ||
                HclkHz / divider > MaxApbHz)
                throw new InvalidDataException($"OSCFG_CLOCK: invalid {ChipFamilyTag} APB frequency/divider");
        if (Usart16910Source is { } u16 && u16 is not (UartClockSource.Pclk2 or UartClockSource.Hsi))
            throw new InvalidDataException("OSCFG_CLOCK: Usart16910Source must be Pclk2 or Hsi");
        if (Usart234578Source is { } u23 && u23 is not (UartClockSource.Pclk1 or UartClockSource.Hsi))
            throw new InvalidDataException("OSCFG_CLOCK: Usart234578Source must be Pclk1 or Hsi");
        if (Lpuart1Source is { } lp && lp is not (UartClockSource.Pclk1 or UartClockSource.Hsi))
            throw new InvalidDataException("OSCFG_CLOCK: Lpuart1Source must be Pclk1 or Hsi");
    }

    public virtual IReadOnlyDictionary<string, string> HalFields(
        IEnumerable<(UartPeripheral Instance, UartClockSource Source)> selection)
    {
        static string N(uint value) => value.ToString(CultureInfo.InvariantCulture);
        var enabled = selection.ToArray();
        UartClockSource Group(bool apb2)
        {
            var sources = enabled.Where(u => IsUartOnApb2(u.Instance) == apb2).Select(u => u.Source).Distinct().ToArray();
            if (sources.Length > 1) throw new InvalidDataException("OSCFG_CLOCK: UARTs sharing an RCC mux must select the same source.");
            return sources.Length == 1 ? sources[0] : apb2 ? UartClockSource.Pclk2 : UartClockSource.Pclk1;
        }

        uint pll1InHz = Pll1M > 0u ? PllSourceHz / Pll1M : 0u;
        string pllRge = pll1InHz >= 8_000_000u ? "RCC_PLL1VCIRANGE_3"
            : pll1InHz >= 4_000_000u ? "RCC_PLL1VCIRANGE_2"
            : pll1InHz >= 2_000_000u ? "RCC_PLL1VCIRANGE_1"
            : "RCC_PLL1VCIRANGE_0";

        return new Dictionary<string, string>(StringComparer.Ordinal)
        {
            ["VosScale"] = VosScaleMacro,
            ["FlashStepHz"] = N(FlashStepHz),
            ["MaxHclkHz"] = N(MaxHclkHz),
            ["PLLSource"] = Pll1Source == Pll1ClockSource.HseCrystal ? "RCC_PLLSOURCE_HSE" : "RCC_PLLSOURCE_HSI",
            ["PLLM"] = N(Pll1M), ["PLLN"] = N(Pll1N), ["PLLP"] = N(Pll1P),
            ["PLLRGE"] = pllRge,
            ["SYSCLKSource"] = SystemSource == SystemClockSource.Pll1P ? "RCC_SYSCLKSOURCE_PLLCLK" : "RCC_SYSCLKSOURCE_HSI",
            ["SYSCLKDivider"] = "RCC_SYSCLK_DIV" + N(CpuDivider),
            ["AHBCLKDivider"] = "RCC_HCLK_DIV" + N(AhbDivider),
            ["APB1CLKDivider"] = "RCC_APB1_DIV" + N(Apb1Divider),
            ["APB2CLKDivider"] = "RCC_APB2_DIV" + N(Apb2Divider),
            ["APB3CLKDivider"] = "RCC_APB3_DIV" + N(Apb3Divider),
            ["APB4CLKDivider"] = "RCC_APB4_DIV" + N(Apb4Divider),
            [Usart16HalKey] = Group(true) == UartClockSource.Pclk2 ? Usart16Pclk2Macro : Usart16HsiMacro,
            ["Usart234578ClockSelection"] = Group(false) == UartClockSource.Pclk1
                ? Usart234578Pclk1Macro : "RCC_USART234578CLKSOURCE_HSI",
            [Usart16KernelHzKey] = N(Group(true) == UartClockSource.Hsi ? HsiHz : Pclk2Hz),
            ["Usart234578KernelHz"] = N(Group(false) == UartClockSource.Hsi ? HsiHz : Pclk1Hz)
        };
    }

    public virtual uint UartKernelHz(UartPeripheral instance, UartClockSource source) => source switch
    {
        UartClockSource.Pclk1 when !IsUartOnApb2(instance) => Pclk1Hz,
        UartClockSource.Pclk2 when IsUartOnApb2(instance) => Pclk2Hz,
        UartClockSource.Hsi => HsiHz,
        _ => throw new InvalidDataException($"OSCFG_CLOCK: unsupported {instance.Name} kernel source")
    };

    public virtual uint SpiKernelHz(SPIPeripheral instance)
    {
        ArgumentNullException.ThrowIfNull(instance);
        return instance.Name switch
        {
            "SPI1" or "SPI2" or "SPI3" => SystemSource == SystemClockSource.Pll1P ? Pll1QHz : HsiHz,
            "SPI4" or "SPI5" => Pclk2Hz <= Spi456MaxKernelHz ? Pclk2Hz : HsiHz,
            "SPI6" => Pclk4Hz <= Spi456MaxKernelHz ? Pclk4Hz : HsiHz,
            _ => throw new InvalidDataException($"OSCFG_CLOCK: unsupported {ChipFamilyTag} SPI kernel clock for {instance.Name}")
        };
    }

    public virtual uint SdmmcKernelHz(SDMMCPeripheral instance)
    {
        ArgumentNullException.ThrowIfNull(instance);
        return instance.Name switch
        {
            "SDMMC1" or "SDMMC2" => SdmmcKerHz,
            _ => throw new InvalidDataException($"OSCFG_CLOCK: unsupported {ChipFamilyTag} SDMMC kernel clock for {instance.Name}")
        };
    }

    public virtual uint FmcKernelHz(FMCPeripheral instance)
    {
        ArgumentNullException.ThrowIfNull(instance);
        return instance.Name switch
        {
            "FMC" => FmcKerHz,
            _ => throw new InvalidDataException($"OSCFG_CLOCK: unsupported {ChipFamilyTag} FMC kernel clock for {instance.Name}")
        };
    }

    public virtual uint TimKernelHz(TIMPeripheral instance)
    {
        ArgumentNullException.ThrowIfNull(instance);
        return instance.ApbBus switch
        {
            1 => TimApb1KernelHz,
            2 => TimApb2KernelHz,
            _ => throw new InvalidDataException($"OSCFG_CLOCK: unsupported {ChipFamilyTag} TIM kernel clock for {instance.Name}")
        };
    }

    public virtual uint AdcKernelHz(ADCPeripheral instance)
    {
        ArgumentNullException.ThrowIfNull(instance);
        return instance.Name switch
        {
            "ADC1" or "ADC2" or "ADC3" => AdcKerHz,
            _ => throw new InvalidDataException($"OSCFG_CLOCK: unsupported {ChipFamilyTag} ADC kernel clock for {instance.Name}")
        };
    }

    public virtual uint LtdcKernelHz(LTDCPeripheral instance)
    {
        ArgumentNullException.ThrowIfNull(instance);
        return instance.Name switch
        {
            "LTDC" => LtdcKerHz,
            _ => throw new InvalidDataException($"OSCFG_CLOCK: unsupported {ChipFamilyTag} LTDC kernel clock for {instance.Name}")
        };
    }

    public virtual uint UsbKernelHz(USBPeripheral instance) =>
        throw new InvalidDataException($"OSCFG_CLOCK: unsupported {ChipFamilyTag} USB kernel clock for {instance.Name}");

    public virtual uint OspiKernelHz(OCTOSPIPeripheral instance) =>
        throw new InvalidDataException($"OSCFG_CLOCK: unsupported {ChipFamilyTag} OCTOSPI kernel clock for {instance.Name}");

    public virtual uint QspiKernelHz(QUADSPIPeripheral instance) =>
        throw new InvalidDataException($"OSCFG_CLOCK: unsupported {ChipFamilyTag} QUADSPI kernel clock for {instance.Name}");

    public virtual uint I2cKernelHz(I2CPeripheral instance) =>
        throw new InvalidDataException($"OSCFG_CLOCK: unsupported {ChipFamilyTag} I2C kernel clock for {instance.Name}");

    public virtual uint FdcanKernelHz(FDCANPeripheral instance) =>
        throw new InvalidDataException($"OSCFG_CLOCK: unsupported {ChipFamilyTag} FDCAN kernel clock for {instance.Name}");

    public static bool IsUsbClockInRange(ulong vcoHz, uint divider, bool hostMode)
    {
        if (divider == 0u)
            return false;
        ulong minHz = hostMode ? UsbHostMinHz : UsbDeviceMinHz;
        ulong maxHz = hostMode ? UsbHostMaxHz : UsbDeviceMaxHz;
        return vcoHz >= minHz * divider && vcoHz <= maxHz * divider;
    }

    public static bool IsUsbHzInRange(uint hz, bool hostMode = false) =>
        hostMode
            ? hz is >= UsbHostMinHz and <= UsbHostMaxHz
            : hz is >= UsbDeviceMinHz and <= UsbDeviceMaxHz;
}
