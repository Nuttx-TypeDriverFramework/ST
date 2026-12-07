namespace ST.STM32.STM32H7;

/// <summary>
/// ADC3 internal channel indices (RM0468 / RM0433, verified against
/// stm32h7xx_ll_adc.h:951-959):
///  - STM32H723 (ADC_VER_V5_V90): VBAT/4 = 16, TempSensor = 17, VrefInt = 18
///  - STM32H743 (!ADC_VER_V5_V90): VBAT/4 = 17, TempSensor = 18, VrefInt = 19
/// </summary>
public readonly record struct Adc3InternalChannels(
    byte VbatDiv4,
    byte TempSensor,
    byte VrefInt);

/// <summary>
/// HAL regular-group external trigger encoding (EXTSEL[4:0]&lt;&lt;5 | EXTEN_0)
/// for a TIMx_TRGO source on an STM32H7 silicon line.
/// </summary>
public readonly record struct AdcTimTrgoExtsel(
    string Macro,
    ulong Value);

/// <summary>
/// Immutable silicon-line capability and register-map profile owned by each
/// STM32H7 sub-series (STM32H723, STM32H743, ...) and exposed on PartSelection
/// and Stm32H7ClockPlan. Keeps series-common host drivers free of sub-series
/// imports and hardcoded STM32H723 silicon constants.
/// </summary>
public sealed class Stm32H7LineProfile
{
    public Stm32H7LineProfile(
        string lineName,
        Adc3InternalChannels adc3Internal,
        IReadOnlyDictionary<string, AdcTimTrgoExtsel> adc12TimTrgoExtsel,
        uint maxAdcKernelHz,
        uint maxFdcanKernelHz,
        uint maxFmcSdclkHz,
        ulong maxPll3WideVcoHz,
        bool hasQuadspi = false)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(lineName);
        ArgumentNullException.ThrowIfNull(adc12TimTrgoExtsel);

        LineName = lineName;
        Adc3Internal = adc3Internal;
        Adc12TimTrgoExtsel = adc12TimTrgoExtsel;
        MaxAdcKernelHz = maxAdcKernelHz;
        MaxFdcanKernelHz = maxFdcanKernelHz;
        MaxFmcSdclkHz = maxFmcSdclkHz;
        MaxPll3WideVcoHz = maxPll3WideVcoHz;
        HasQuadspi = hasQuadspi;
    }

    public string LineName { get; }
    public Adc3InternalChannels Adc3Internal { get; }
    public IReadOnlyDictionary<string, AdcTimTrgoExtsel> Adc12TimTrgoExtsel { get; }
    public uint MaxAdcKernelHz { get; }
    public uint MaxAdcClockHz => MaxAdcKernelHz / 2u;
    public uint MaxFdcanKernelHz { get; }
    public uint MaxFmcSdclkHz { get; }
    public ulong MaxPll3WideVcoHz { get; }
    public bool HasQuadspi { get; }
}
