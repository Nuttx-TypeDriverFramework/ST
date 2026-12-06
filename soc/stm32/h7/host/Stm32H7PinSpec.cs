using CSConfig.Hardware;

namespace ST.STM32.STM32H7.Host;

/// <summary>
/// Linux-style single-cell 32-bit STM32H7 pinmux &amp; GPIO specification.
/// Bit layout matches <c>stm32h7_pin_spec</c> in <c>&lt;arch/chip/stm32h7_gpio.h&gt;</c>:
/// <list type="bullet">
///   <item>[3:0]   line (0..15)</item>
///   <item>[7:4]   port_index (0=A .. 10=K)</item>
///   <item>[11:8]  mode (<see cref="Stm32H7GpioPinMode"/> 0..5)</item>
///   <item>[13:12] pull (0=NoPull, 1=PullUp, 2=PullDown)</item>
///   <item>[15:14] speed (0=Low .. 3=VeryHigh)</item>
///   <item>[19:16] af (0..15)</item>
///   <item>[20]    initial_high (0/1)</item>
///   <item>[21]    analog_switch (0/1)</item>
///   <item>[31:22] reserved (0)</item>
/// </list>
/// </summary>
public static class Stm32H7PinSpec
{
    public const uint ReservedMask = 0xFFC00000u;
    public const uint None = 0xFFFFFFFFu;

    public static uint Pack(
        uint portIndex,
        uint line,
        Stm32H7GpioPinMode mode,
        PinPull pull,
        PinSpeed speed,
        uint af = 0u,
        bool initialHigh = false,
        bool analogSwitch = false)
    {
        if (portIndex >= 11u)
            throw new InvalidDataException($"OSCFG_PIN_CONFLICT: STM32H7 port index {portIndex} out of range 0..10.");
        if (line >= 16u)
            throw new InvalidDataException($"OSCFG_PIN_CONFLICT: STM32H7 pin line {line} out of range 0..15.");
        uint modeVal = (uint)mode;
        if (modeVal > (uint)Stm32H7GpioPinMode.Analog)
            throw new InvalidDataException($"OSCFG_PIN_CONFLICT: Unsupported STM32H7 GPIO pin mode '{mode}'.");
        uint pullVal = pull switch
        {
            PinPull.None => 0u,
            PinPull.Down => 2u,
            _ => 1u
        };
        uint speedVal = speed switch
        {
            PinSpeed.Low => 0u,
            PinSpeed.Medium => 1u,
            PinSpeed.High => 2u,
            _ => 3u
        };
        if (af > 15u)
            throw new InvalidDataException($"OSCFG_PIN_CONFLICT: STM32H7 pin AF {af} out of range 0..15.");

        return ((line & 0x0Fu) << 0)
             | ((portIndex & 0x0Fu) << 4)
             | ((modeVal & 0x0Fu) << 8)
             | ((pullVal & 0x03u) << 12)
             | ((speedVal & 0x03u) << 14)
             | ((af & 0x0Fu) << 16)
             | ((initialHigh ? 1u : 0u) << 20)
             | ((analogSwitch ? 1u : 0u) << 21);
    }

    public static uint Pack(
        ChipPin pin,
        uint af,
        Stm32H7GpioPinMode mode,
        PinPull pull,
        PinSpeed speed,
        bool initialHigh = false,
        bool? closeAnalogSwitch = null)
    {
        ArgumentNullException.ThrowIfNull(pin);
        bool analogSwitch = closeAnalogSwitch ?? (mode == Stm32H7GpioPinMode.Analog ? false : pin.IsAnalogSwitchPad);
        return Pack(pin.PortIndex, pin.Line, mode, pull, speed, af, initialHigh, analogSwitch);
    }

    public static uint Line(uint spec) => spec & 0x0Fu;
    public static uint PortIndex(uint spec) => (spec >> 4) & 0x0Fu;
    public static Stm32H7GpioPinMode Mode(uint spec) => (Stm32H7GpioPinMode)((spec >> 8) & 0x0Fu);
    public static uint Pull(uint spec) => (spec >> 12) & 0x03u;
    public static uint Speed(uint spec) => (spec >> 14) & 0x03u;
    public static uint Alternate(uint spec) => (spec >> 16) & 0x0Fu;
    public static bool InitialHigh(uint spec) => ((spec >> 20) & 0x01u) != 0u;
    public static bool AnalogSwitch(uint spec) => ((spec >> 21) & 0x01u) != 0u;
}
