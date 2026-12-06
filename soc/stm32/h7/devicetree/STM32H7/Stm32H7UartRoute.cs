using CSConfig.Hardware;

namespace ST.STM32.STM32H7;

public static class Stm32H7UartRoute
{
    private const string HalHeader = "<stm32h7xx_hal.h>";

    // One 16-byte hardware FIFO, leaving half its depth for one tick of dispatch jitter.
    public static uint MaximumPolledRxTickUs(uint baud, uint frameHalfBits) =>
        checked((uint)(8UL * frameHalfBits * 500_000 / baud));

    public static uint UartAlternateFunction(this PartSelection chip, UartPeripheral peripheral, ChipPin tx, ChipPin rx)
    {
        if (peripheral.Part != chip || tx.Part != chip || rx.Part != chip)
            throw new InvalidDataException("OSCFG_TOPOLOGY: mixed chip instances in UART route.");
        _ = rx.AlternateFunction(peripheral.Name + "_RX");
        return tx.AlternateFunction(peripheral.Name + "_TX");
    }

    public static (CIdent WordLength, CIdent StopBits, CIdent Parity) ResolveHalLineIdents(
        byte dataBits,
        string parity,
        uint stopHalfBits)
    {
        bool hasParity = parity is "even" or "odd";
        CIdent wordLength = (dataBits, hasParity) switch
        {
            (7, false) => new CIdent("UART_WORDLENGTH_7B", HalHeader, 0x10000000UL, CIntKind.U32),
            (7, true) or (8, false) => new CIdent("UART_WORDLENGTH_8B", HalHeader, 0x00000000UL, CIntKind.U32),
            (8, true) => new CIdent("UART_WORDLENGTH_9B", HalHeader, 0x00001000UL, CIntKind.U32),
            _ => throw new InvalidDataException($"OSCFG_VALUE_RANGE: unsupported STM32H7 UART word length ({dataBits} data bits).")
        };
        CIdent stopBits = stopHalfBits switch
        {
            1 => new CIdent("UART_STOPBITS_0_5", HalHeader, 0x00001000UL, CIntKind.U32),
            2 => new CIdent("UART_STOPBITS_1",   HalHeader, 0x00000000UL, CIntKind.U32),
            3 => new CIdent("UART_STOPBITS_1_5", HalHeader, 0x00003000UL, CIntKind.U32),
            4 => new CIdent("UART_STOPBITS_2",   HalHeader, 0x00002000UL, CIntKind.U32),
            _ => throw new InvalidDataException($"OSCFG_VALUE_RANGE: unsupported STM32H7 UART stop half-bits ({stopHalfBits}).")
        };
        CIdent parityIdent = parity switch
        {
            "none" => new CIdent("UART_PARITY_NONE", HalHeader, 0x00000000UL, CIntKind.U32),
            "even" => new CIdent("UART_PARITY_EVEN", HalHeader, 0x00000400UL, CIntKind.U32),
            "odd"  => new CIdent("UART_PARITY_ODD",  HalHeader, 0x00000600UL, CIntKind.U32),
            _ => throw new InvalidDataException($"OSCFG_VALUE_RANGE: unsupported STM32H7 UART parity '{parity}'.")
        };
        return (wordLength, stopBits, parityIdent);
    }

    public static void ValidateUart(this PartSelection chip, UartPeripheral peripheral, ChipPin tx, ChipPin rx)
    {
        ArgumentNullException.ThrowIfNull(peripheral);
        ArgumentNullException.ThrowIfNull(tx);
        ArgumentNullException.ThrowIfNull(rx);
        if (peripheral.Name == "LPUART1")
            throw new InvalidDataException("OSCFG_TOPOLOGY: LPUART1 uses a separate clock and BDMA binding.");
        if (peripheral.Part != chip || tx.Part != chip || rx.Part != chip)
            throw new InvalidDataException("OSCFG_TOPOLOGY: mixed chip instances in UART route.");
        if (!tx.Signals.Contains(peripheral.Name + "_TX") ||
            !rx.Signals.Contains(peripheral.Name + "_RX"))
            throw new InvalidDataException("OSCFG_PIN_CONFLICT: UART pins do not belong to the selected part/instance route");
    }
}
