using System.Globalization;

namespace ST.STM32.STM32H7.Host;

internal static class Stm32H7TimPeriodSolver
{
    public static bool TrySolve(
        uint timerClkHz,
        ulong periodNs,
        bool is32Bit,
        ulong arrMax,
        uint minSteps,
        uint maxErrorPercent,
        out uint psc,
        out uint arr,
        out ulong actualPeriodNs,
        out uint errorPpm,
        out string? errorReason)
    {
        psc = 0u;
        arr = 1u;
        actualPeriodNs = 0UL;
        errorPpm = 0u;
        errorReason = null;

        if (timerClkHz == 0u)
        {
            errorReason = "timer kernel clock is 0 Hz.";
            return false;
        }

        if (periodNs == 0UL)
        {
            errorReason = "periodNs must be greater than 0.";
            return false;
        }

        UInt128 numerator = (UInt128)timerClkHz * periodNs;
        UInt128 totalTicks = (numerator + 500_000_000UL) / 1_000_000_000UL;
        if (totalTicks < minSteps)
        {
            errorReason = string.Create(
                CultureInfo.InvariantCulture,
                $"period {periodNs} ns at {timerClkHz} Hz yields only {totalTicks} timer tick(s), below minimum resolution ({minSteps} steps).");
            return false;
        }

        UInt128 arrPlus1Max = (UInt128)arrMax + 1UL;
        UInt128 minDiv = (totalTicks + arrMax) / arrPlus1Max;
        if (minDiv < 1UL)
            minDiv = 1UL;

        if (minDiv > 65_536UL)
        {
            errorReason = string.Create(
                CultureInfo.InvariantCulture,
                $"period {periodNs} ns at {timerClkHz} Hz requires prescaler divider {minDiv}, exceeding 16-bit PSC maximum (65536) for {(is32Bit ? "32-bit" : "16-bit")} timer.");
            return false;
        }

        uint solvedPsc = (uint)(minDiv - 1UL);
        UInt128 arrPlus1 = (totalTicks + (minDiv / 2UL)) / minDiv;
        if (arrPlus1 < 2UL)
            arrPlus1 = 2UL;
        if (arrPlus1 > arrPlus1Max)
            arrPlus1 = arrPlus1Max;

        if (arrPlus1 < minSteps)
        {
            errorReason = string.Create(
                CultureInfo.InvariantCulture,
                $"period {periodNs} ns at {timerClkHz} Hz achieves only {arrPlus1} resolution steps, below minimum ({minSteps}).");
            return false;
        }

        uint solvedArr = (uint)(arrPlus1 - 1UL);
        UInt128 actualTicks = (UInt128)(solvedPsc + 1UL) * arrPlus1;
        UInt128 actualNumerator = actualTicks * 1_000_000_000UL;
        UInt128 diff = actualNumerator >= numerator
            ? actualNumerator - numerator
            : numerator - actualNumerator;

        UInt128 errPpm128 = (diff * 1_000_000UL + (numerator / 2UL)) / numerator;
        errorPpm = errPpm128 > uint.MaxValue ? uint.MaxValue : (uint)errPpm128;
        UInt128 actualNs128 = (actualNumerator + (timerClkHz / 2u)) / timerClkHz;
        actualPeriodNs = actualNs128 > ulong.MaxValue ? ulong.MaxValue : (ulong)actualNs128;

        if (diff * 100UL > numerator * maxErrorPercent)
        {
            errorReason = string.Create(
                CultureInfo.InvariantCulture,
                $"period {periodNs} ns at {timerClkHz} Hz solves to actual {actualPeriodNs} ns (PSC={solvedPsc}, ARR={solvedArr}, error {errorPpm} ppm), exceeding {maxErrorPercent}% tolerance.");
            return false;
        }

        psc = solvedPsc;
        arr = solvedArr;
        return true;
    }
}
