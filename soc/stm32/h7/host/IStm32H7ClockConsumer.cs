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
    public IReadOnlyList<IDeviceNode> AllFirmwareDevices { get; }

    public Stm32H7FirmwareClockContext(
        Stm32H7ClockPlan plan,
        bool hasZeroDivider,
        UartClockSource usart16910Mux,
        UartClockSource usart234578Mux,
        UartClockSource lpuart1Mux,
        IReadOnlyList<IDeviceNode> allFirmwareDevices)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(allFirmwareDevices);

        Plan = plan;
        HasZeroDivider = hasZeroDivider;
        Usart16910Mux = usart16910Mux;
        Usart234578Mux = usart234578Mux;
        Lpuart1Mux = lpuart1Mux;
        AllFirmwareDevices = allFirmwareDevices;
    }
}

/// <summary>
/// Implemented by STM32H7 LTDC display nodes so <see cref="Stm32H7ClockPlanAdapter"/>
/// can automatically joint-solve a single shared PLL3 VCO3 across mainboard and derived boards.
/// </summary>
public interface IStm32H7Pll3PixelClockConsumer
{
    Stm32H7PixelClockConstraint PixelClockConstraint { get; }

    void ApplySolvedPll3(uint pll3rDiv, uint actualPixelClockHz) { }
}

/// <summary>
/// Implemented by STM32H7 peripheral device nodes that consume firmware-compiled RCC clocks,
/// inverting per-peripheral clock checks out of <see cref="Stm32H7ClockPlanAdapter"/>.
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
            [Stm32H7SdmmcNode.DriverRef.ConfigSymbol] = Stm32H7SdmmcNode.ValidateAlsoSupportClock,
            [Stm32H7FmcSdramNode.DriverRef.ConfigSymbol] = Stm32H7FmcSdramNode.ValidateAlsoSupportClock,
            [Stm32H7OspiFlashNode.DriverRef.ConfigSymbol] = Stm32H7OspiFlashNode.ValidateAlsoSupportClock,
            [Stm32H7UsbDevNode.DriverRef.ConfigSymbol] = Stm32H7UsbDevNode.ValidateAlsoSupportClock,
            [Stm32H7I2cNode.DriverRef.ConfigSymbol] = Stm32H7I2cNode.ValidateAlsoSupportClock,
            [Stm32H7TimNode.DriverRef.ConfigSymbol] = Stm32H7TimNode.ValidateAlsoSupportClock,
            [Stm32H7AdcNode.DriverRef.ConfigSymbol] = Stm32H7AdcNode.ValidateAlsoSupportClock,
            [Stm32H7AdcStreamNode.DriverRef.ConfigSymbol] = Stm32H7AdcStreamNode.ValidateAlsoSupportClock,
            [Stm32H7FdcanNode.DriverRef.ConfigSymbol] = Stm32H7FdcanNode.ValidateAlsoSupportClock,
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
