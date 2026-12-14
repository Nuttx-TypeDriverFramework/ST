using System.Numerics;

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
/// HAL DAC external trigger selection encoding (TSELx[3:0]&lt;&lt;2 | TENx)
/// for a TIMx_TRGO source on an STM32H7 silicon line.
/// </summary>
public readonly record struct DacTimTrgoTrigger(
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
    private static readonly IReadOnlyDictionary<string, DacTimTrgoTrigger> EmptyDacTriggers =
        new Dictionary<string, DacTimTrgoTrigger>(StringComparer.Ordinal).AsReadOnly();

    public Stm32H7LineProfile(
        string lineName,
        Adc3InternalChannels adc3Internal,
        IReadOnlyDictionary<string, AdcTimTrgoExtsel> adc12TimTrgoExtsel,
        uint maxAdcKernelHz,
        uint maxFdcanKernelHz,
        uint maxFmcSdclkHz,
        ulong maxPll3WideVcoHz,
        bool hasQuadspi = false,
        bool hasOctospi = false,
        bool hasJpeg = false,
        byte flashBankCount = 1,
        uint flashSectorBytes = 128u * 1024u,
        uint flashWordBytes = 32u,
        IReadOnlyDictionary<string, DacTimTrgoTrigger>? dac1TimTrgoTriggers = null,
        uint maxSpi123KernelHz = 250_000_000u,
        uint maxSpi456KernelHz = 125_000_000u,
        uint maxSdmmcKernelHz = 200_000_000u,
        uint? maxFmcSdclkVos0Hz = null,
        uint? maxFmcSdclkVos1Hz = null,
        uint? maxFmcSdclkVos2Hz = null,
        uint? maxFmcSdclkVos3Hz = null)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(lineName);
        ArgumentNullException.ThrowIfNull(adc12TimTrgoExtsel);

        if (flashBankCount is not (1 or 2))
        {
            throw new ArgumentOutOfRangeException(
                nameof(flashBankCount),
                flashBankCount,
                "STM32H7 FlashBankCount must be 1 or 2.");
        }

        if (flashSectorBytes == 0u || !BitOperations.IsPow2(flashSectorBytes))
        {
            throw new ArgumentOutOfRangeException(
                nameof(flashSectorBytes),
                flashSectorBytes,
                "STM32H7 FlashSectorSizeBytes must be a non-zero power of two.");
        }

        if (flashWordBytes == 0u ||
            !BitOperations.IsPow2(flashWordBytes) ||
            flashWordBytes > flashSectorBytes)
        {
            throw new ArgumentOutOfRangeException(
                nameof(flashWordBytes),
                flashWordBytes,
                "STM32H7 FlashWordBytes must be a non-zero power of two <= FlashSectorSizeBytes.");
        }

        LineName = lineName;
        Adc3Internal = adc3Internal;
        Adc12TimTrgoExtsel = adc12TimTrgoExtsel;
        Dac1TimTrgoTriggers = dac1TimTrgoTriggers ?? EmptyDacTriggers;
        MaxAdcKernelHz = maxAdcKernelHz;
        MaxFdcanKernelHz = maxFdcanKernelHz;
        MaxFmcSdclkHz = maxFmcSdclkHz;
        MaxFmcSdclkVos0Hz = maxFmcSdclkVos0Hz ?? maxFmcSdclkHz;
        MaxFmcSdclkVos1Hz = maxFmcSdclkVos1Hz ?? Math.Min(maxFmcSdclkHz, 100_000_000u);
        MaxFmcSdclkVos2Hz = maxFmcSdclkVos2Hz ?? Math.Min(maxFmcSdclkHz, 75_000_000u);
        MaxFmcSdclkVos3Hz = maxFmcSdclkVos3Hz ?? Math.Min(maxFmcSdclkHz, 42_500_000u);
        MaxSpi123KernelHz = maxSpi123KernelHz;
        MaxSpi456KernelHz = maxSpi456KernelHz;
        MaxSdmmcKernelHz = maxSdmmcKernelHz;
        MaxPll3WideVcoHz = maxPll3WideVcoHz;
        HasQuadspi = hasQuadspi;
        HasOctospi = hasOctospi;
        HasJpeg = hasJpeg;
        FlashBankCount = flashBankCount;
        FlashSectorSizeBytes = flashSectorBytes;
        FlashWordBytes = flashWordBytes;
    }

    public string LineName { get; }
    public Adc3InternalChannels Adc3Internal { get; }
    public IReadOnlyDictionary<string, AdcTimTrgoExtsel> Adc12TimTrgoExtsel { get; }
    public IReadOnlyDictionary<string, DacTimTrgoTrigger> Dac1TimTrgoTriggers { get; }
    public uint MaxAdcKernelHz { get; }
    public uint MaxAdcClockHz => MaxAdcKernelHz / 2u;
    public uint MaxFdcanKernelHz { get; }
    public uint MaxFmcSdclkHz { get; }
    public uint MaxFmcSdclkVos0Hz { get; }
    public uint MaxFmcSdclkVos1Hz { get; }
    public uint MaxFmcSdclkVos2Hz { get; }
    public uint MaxFmcSdclkVos3Hz { get; }
    public uint MaxSpi123KernelHz { get; }
    public uint MaxSpi456KernelHz { get; }
    public uint MaxSdmmcKernelHz { get; }
    public ulong MaxPll3WideVcoHz { get; }
    public bool HasQuadspi { get; }
    public bool HasOctospi { get; }
    public bool HasJpeg { get; }
    public byte FlashBankCount { get; }
    public uint FlashSectorSizeBytes { get; }
    public uint FlashWordBytes { get; }

    public uint MaxFmcSdclkHzForVos(Stm32H7VosScale vos) => vos switch
    {
        Stm32H7VosScale.Scale0 => MaxFmcSdclkVos0Hz,
        Stm32H7VosScale.Scale1 => MaxFmcSdclkVos1Hz,
        Stm32H7VosScale.Scale2 => MaxFmcSdclkVos2Hz,
        Stm32H7VosScale.Scale3 => MaxFmcSdclkVos3Hz,
        _ => 0u
    };
}
