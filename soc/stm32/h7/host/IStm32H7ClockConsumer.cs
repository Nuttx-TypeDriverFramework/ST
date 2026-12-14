using CSConfig.Hardware;

namespace ST.STM32.STM32H7.Host;

/// <summary>
/// Firmware-compiled clock context passed to <see cref="IStm32H7ClockConsumer"/> nodes
/// during cross-board compatibility verification.
/// </summary>
public sealed class Stm32H7FirmwareClockContext
{
    public Stm32H7ClockPlan Plan { get; }
    public bool HasZeroDivider { get; }
    public UartClockSource Usart16910Mux { get; }
    public UartClockSource Usart234578Mux { get; }
    public UartClockSource Lpuart1Mux { get; }
    public RngClockSource EffectiveRngSource { get; }
    public IReadOnlyList<IDeviceNode> AllFirmwareDevices { get; }

    public Stm32H7FirmwareClockContext(
        Stm32H7ClockPlan plan,
        bool hasZeroDivider,
        UartClockSource usart16910Mux,
        UartClockSource usart234578Mux,
        UartClockSource lpuart1Mux,
        IReadOnlyList<IDeviceNode> allFirmwareDevices,
        RngClockSource effectiveRngSource = RngClockSource.None)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(allFirmwareDevices);

        Plan = plan;
        HasZeroDivider = hasZeroDivider;
        Usart16910Mux = usart16910Mux;
        Usart234578Mux = usart234578Mux;
        Lpuart1Mux = lpuart1Mux;
        EffectiveRngSource = effectiveRngSource;
        AllFirmwareDevices = allFirmwareDevices;
    }
}

/// <summary>
/// Implemented by STM32H7 LTDC display nodes so <see cref="Stm32H7ClockPlan"/>
/// can automatically joint-solve a single shared PLL3 VCO3 across mainboard and derived boards.
/// </summary>
public interface IStm32H7Pll3PixelClockConsumer
{
    Stm32H7PixelClockConstraint PixelClockConstraint { get; }

    void ApplySolvedPll3(uint pll3rDiv, uint actualPixelClockHz) { }
}

/// <summary>
/// Implemented by STM32H7 peripheral device nodes that consume firmware-compiled RCC clocks,
/// inverting per-peripheral clock checks out of <see cref="Stm32H7ClockPlan"/>.
/// </summary>
public interface IStm32H7ClockConsumer
{
    void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx);

    void ValidateFirmwareClock(Stm32H7FirmwareClockContext fwClock, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(fwClock);
        ArgumentNullException.ThrowIfNull(ctx);

        if (!fwClock.HasZeroDivider)
            ValidateAgainstClockPlan(fwClock.Plan, ctx);
    }
}

internal static class Stm32H7AlsoSupportClockRegistry
{
    private static readonly IReadOnlyDictionary<string, Action<Stm32H7FirmwareClockContext, SourceRef, ValidationContext>> Validators =
        new Dictionary<string, Action<Stm32H7FirmwareClockContext, SourceRef, ValidationContext>>(StringComparer.Ordinal)
        {
            [Sdmmc.DriverRef.ConfigSymbol] = Sdmmc.ValidateAlsoSupportClock,
            [FmcSdram.DriverRef.ConfigSymbol] = FmcSdram.ValidateAlsoSupportClock,
            [OspiFlash.DriverRef.ConfigSymbol] = OspiFlash.ValidateAlsoSupportClock,
            [QspiFlash.DriverRef.ConfigSymbol] = QspiFlash.ValidateAlsoSupportClock,
            [UsbDev.DriverRef.ConfigSymbol] = UsbDev.ValidateAlsoSupportClock,
            [I2c.DriverRef.ConfigSymbol] = I2c.ValidateAlsoSupportClock,
            [Tim.DriverRef.ConfigSymbol] = Tim.ValidateAlsoSupportClock,
            [Adc.DriverRef.ConfigSymbol] = Adc.ValidateAlsoSupportClock,
            [AdcStream.DriverRef.ConfigSymbol] = AdcStream.ValidateAlsoSupportClock,
            [Fdcan.DriverRef.ConfigSymbol] = Fdcan.ValidateAlsoSupportClock,
            [Rng.DriverRef.ConfigSymbol] = Rng.ValidateAlsoSupportClock,
            [Dac.DriverRef.ConfigSymbol] = Dac.ValidateAlsoSupportClock,
            [Timer.DriverRef.ConfigSymbol] = Timer.ValidateAlsoSupportClock,
            [Jpeg.DriverRef.ConfigSymbol] = Jpeg.ValidateAlsoSupportClock,
            [Ltdc.DriverRef.ConfigSymbol] = Ltdc.ValidateAlsoSupportClock,
            [Eth.DriverRef.ConfigSymbol] = Eth.ValidateAlsoSupportClock,
            [Rtc.DriverRef.ConfigSymbol] = Rtc.ValidateAlsoSupportClock,
            [Spi.DriverRef.ConfigSymbol] = Spi.ValidateAlsoSupportClock,
            [Uart.DriverRef.ConfigSymbol] = Uart.ValidateAlsoSupportClock,
        };

    public static void Validate(
        DriverSupport support,
        Stm32H7FirmwareClockContext fwClock,
        SourceRef source,
        ValidationContext ctx)
    {
        if (fwClock.HasZeroDivider || support?.Driver?.ConfigSymbol is not { Length: > 0 } sym)
            return;

        if (Validators.TryGetValue(sym, out var validator))
            validator(fwClock, source, ctx);
    }
}

internal static class Stm32H7BindHelpers
{
    public static PartSelection? BindPart(NodeBindContext ctx, SourceRef source, string name)
    {
        if (ctx.Chip is PartSelection part)
            return part;

        ctx.Error(source, "OSCFG_TOPOLOGY",
            $"Device '{name}' requires an STM32H7 PartSelection chip, got '{ctx.Chip.Name}'.");
        return null;
    }

    public static Stm32H7ClockPlan? BindClock(NodeBindContext ctx, SourceRef source, string name)
    {
        if (ctx.Clock is Stm32H7ClockPlan plan)
            return plan;

        if (ctx.Clock is not null)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"Device '{name}' requires an Stm32H7ClockPlan, got '{ctx.Clock.GetType().Name}'.");
        }
        return null;
    }

    public static Stm32H7ClockPlan RequireClock(Stm32H7ClockPlan? boundClock, string name) =>
        boundClock ?? throw new InvalidOperationException(
            $"Device '{name}' is not bound to a clock plan. Load via HardwareProfile.From(board) or call node.Bind(chip, clock) in unit tests.");
}
