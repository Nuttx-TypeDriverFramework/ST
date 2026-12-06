using System.Globalization;

namespace ST.STM32.STM32H7.Host;

public readonly record struct Stm32H7FdcanBitTimingSolution(
    ushort NominalPrescaler,
    ushort NominalTimeSeg1,
    byte NominalTimeSeg2,
    byte NominalSyncJumpWidth,
    uint ActualNominalBps,
    double NominalErrorPercent,
    uint ActualNominalSamplePointPermille,
    byte DataPrescaler,
    byte DataTimeSeg1,
    byte DataTimeSeg2,
    byte DataSyncJumpWidth,
    uint ActualDataBps,
    double DataErrorPercent,
    uint ActualDataSamplePointPermille,
    bool TdcEnable,
    byte TdcOffset,
    byte TdcFilter);

/// <summary>
/// RM0468 §56.4 STM32H7 FDCAN nominal/data bit timing and TDC solver.
/// Guarantees nominal/data error &lt;= 0.5%, enforces DataPrescaler &lt;= 2 and automatic
/// Transmitter Delay Compensation (TDCO = DTSEG1 * DBRP &lt;= 127) for dataBps &gt;= 2 Mbps.
/// </summary>
public static class Stm32H7FdcanBitTimingSolver
{
    public const uint MaxKernelClockHz = 100_000_000u;
    public const uint TdcThresholdBps = 2_000_000u;
    public const double MaxRelativeError = 0.005; // 0.5%
    public const uint MinSamplePointPermille = 750u;
    public const uint MaxSamplePointPermille = 875u;

    public const uint NominalPrescalerMin = 1u;
    public const uint NominalPrescalerMax = 512u;
    public const uint NominalTseg1Min = 2u;
    public const uint NominalTseg1Max = 256u;
    public const uint NominalTseg2Min = 2u;
    public const uint NominalTseg2Max = 128u;
    public const uint NominalSjwMax = 128u;

    public const uint DataPrescalerMin = 1u;
    public const uint DataPrescalerMax = 32u;
    public const uint DataPrescalerMaxHighSpeed = 2u;
    public const uint DataTseg1Min = 1u;
    public const uint DataTseg1Max = 32u;
    public const uint DataTseg2Min = 1u;
    public const uint DataTseg2Max = 16u;
    public const uint DataSjwMax = 16u;
    public const uint MaxTdcOffset = 127u;
    public const uint MaxTdcFilter = 127u;

    public static bool TrySolve(
        uint kernelHz,
        uint nominalBps,
        uint dataBps,
        bool fdEnabled,
        bool brsEnabled,
        uint nominalSamplePointPermille,
        uint dataSamplePointPermille,
        out Stm32H7FdcanBitTimingSolution solution,
        out string error,
        out string errorCategory,
        uint maxKernelHz = MaxKernelClockHz)
    {
        solution = default;
        error = string.Empty;
        errorCategory = "OSCFG_CLOCK_CONFLICT";

        if (kernelHz == 0u)
        {
            error = "FDCAN kernel clock is 0 Hz.";
            return false;
        }

        if (kernelHz > maxKernelHz)
        {
            error = string.Create(CultureInfo.InvariantCulture,
                $"FDCAN kernel clock {kernelHz} Hz exceeds STM32H7 maximum {maxKernelHz} Hz.");
            return false;
        }

        if (nominalBps == 0u || nominalBps > 1_000_000u)
        {
            errorCategory = "OSCFG_VALUE_RANGE";
            error = string.Create(CultureInfo.InvariantCulture,
                $"FDCAN nominalBps ({nominalBps}) must be within 1..1_000_000 bps.");
            return false;
        }

        if (nominalSamplePointPermille < MinSamplePointPermille ||
            nominalSamplePointPermille > MaxSamplePointPermille)
        {
            errorCategory = "OSCFG_VALUE_RANGE";
            error = string.Create(CultureInfo.InvariantCulture,
                $"FDCAN nominalSamplePointPermille ({nominalSamplePointPermille}) must be within {MinSamplePointPermille}..{MaxSamplePointPermille} (75.0%..87.5%).");
            return false;
        }

        if (!TrySolveSegment(
                kernelHz,
                nominalBps,
                nominalSamplePointPermille,
                NominalPrescalerMin,
                NominalPrescalerMax,
                NominalTseg1Min,
                NominalTseg1Max,
                NominalTseg2Min,
                NominalTseg2Max,
                NominalSjwMax,
                requireTdcBound: false,
                out uint nbrp,
                out uint ntseg1,
                out uint ntseg2,
                out uint nsjw,
                out uint actualNominalBps,
                out double nominalErrPct,
                out uint actualNominalSp))
        {
            error = string.Create(CultureInfo.InvariantCulture,
                $"No valid FDCAN nominal bit timing found for kernelHz={kernelHz} Hz, nominalBps={nominalBps} bps (target SP={nominalSamplePointPermille} permille, max error 0.5%).");
            return false;
        }

        byte dbrp = 1;
        byte dtseg1 = 1;
        byte dtseg2 = 1;
        byte dsjw = 1;
        uint actualDataBps = actualNominalBps;
        double dataErrPct = nominalErrPct;
        uint actualDataSp = actualNominalSp;
        bool tdcEnable = false;
        byte tdcOffset = 0;
        byte tdcFilter = 0;

        if (fdEnabled && brsEnabled)
        {
            if (dataBps < nominalBps)
            {
                errorCategory = "OSCFG_VALUE_RANGE";
                error = string.Create(CultureInfo.InvariantCulture,
                    $"FDCAN dataBps ({dataBps}) must be >= nominalBps ({nominalBps}).");
                return false;
            }

            if (dataBps > 8_000_000u)
            {
                errorCategory = "OSCFG_VALUE_RANGE";
                error = string.Create(CultureInfo.InvariantCulture,
                    $"FDCAN dataBps ({dataBps}) exceeds 8_000_000 bps.");
                return false;
            }

            if (dataSamplePointPermille < MinSamplePointPermille ||
                dataSamplePointPermille > MaxSamplePointPermille)
            {
                errorCategory = "OSCFG_VALUE_RANGE";
                error = string.Create(CultureInfo.InvariantCulture,
                    $"FDCAN dataSamplePointPermille ({dataSamplePointPermille}) must be within {MinSamplePointPermille}..{MaxSamplePointPermille} (75.0%..87.5%).");
                return false;
            }

            bool highSpeedTdc = dataBps >= TdcThresholdBps;
            uint maxDbrp = highSpeedTdc ? DataPrescalerMaxHighSpeed : DataPrescalerMax;

            if (!TrySolveSegment(
                    kernelHz,
                    dataBps,
                    dataSamplePointPermille,
                    DataPrescalerMin,
                    maxDbrp,
                    DataTseg1Min,
                    DataTseg1Max,
                    DataTseg2Min,
                    DataTseg2Max,
                    DataSjwMax,
                    requireTdcBound: highSpeedTdc,
                    out uint solvedDbrp,
                    out uint solvedDtseg1,
                    out uint solvedDtseg2,
                    out uint solvedDsjw,
                    out actualDataBps,
                    out dataErrPct,
                    out actualDataSp))
            {
                error = string.Create(CultureInfo.InvariantCulture,
                    $"No valid FDCAN data-phase bit timing found for kernelHz={kernelHz} Hz, dataBps={dataBps} bps (target SP={dataSamplePointPermille} permille{(highSpeedTdc ? ", DBRP<=2 & TDCO<=127 required for >=2 Mbps" : string.Empty)}).");
                return false;
            }

            dbrp = (byte)solvedDbrp;
            dtseg1 = (byte)solvedDtseg1;
            dtseg2 = (byte)solvedDtseg2;
            dsjw = (byte)solvedDsjw;

            if (highSpeedTdc)
            {
                uint tdco = solvedDtseg1 * solvedDbrp;
                if (tdco > MaxTdcOffset)
                {
                    error = string.Create(CultureInfo.InvariantCulture,
                        $"FDCAN TDC offset ({tdco}) exceeds hardware limit ({MaxTdcOffset}) at kernelHz={kernelHz} Hz, dataBps={dataBps} bps.");
                    return false;
                }

                tdcEnable = true;
                tdcOffset = (byte)tdco;
                tdcFilter = 0;
            }
        }

        solution = new Stm32H7FdcanBitTimingSolution(
            NominalPrescaler: (ushort)nbrp,
            NominalTimeSeg1: (ushort)ntseg1,
            NominalTimeSeg2: (byte)ntseg2,
            NominalSyncJumpWidth: (byte)nsjw,
            ActualNominalBps: actualNominalBps,
            NominalErrorPercent: nominalErrPct,
            ActualNominalSamplePointPermille: actualNominalSp,
            DataPrescaler: dbrp,
            DataTimeSeg1: dtseg1,
            DataTimeSeg2: dtseg2,
            DataSyncJumpWidth: dsjw,
            ActualDataBps: actualDataBps,
            DataErrorPercent: dataErrPct,
            ActualDataSamplePointPermille: actualDataSp,
            TdcEnable: tdcEnable,
            TdcOffset: tdcOffset,
            TdcFilter: tdcFilter);
        return true;
    }

    public static Stm32H7FdcanBitTimingSolution Solve(
        uint kernelHz,
        uint nominalBps,
        uint dataBps,
        bool fdEnabled = true,
        bool brsEnabled = true,
        uint nominalSamplePointPermille = 800u,
        uint dataSamplePointPermille = 750u)
    {
        if (!TrySolve(
                kernelHz, nominalBps, dataBps, fdEnabled, brsEnabled,
                nominalSamplePointPermille, dataSamplePointPermille,
                out var sol, out var err, out var cat))
        {
            throw new InvalidDataException($"{cat}: {err}");
        }

        return sol;
    }

    private static bool TrySolveSegment(
        uint kernelHz,
        uint targetBps,
        uint targetSpPermille,
        uint brpMin,
        uint brpMax,
        uint tseg1Min,
        uint tseg1Max,
        uint tseg2Min,
        uint tseg2Max,
        uint sjwMax,
        bool requireTdcBound,
        out uint bestBrp,
        out uint bestTseg1,
        out uint bestTseg2,
        out uint bestSjw,
        out uint bestActualBps,
        out double bestErrPct,
        out uint bestSpPermille)
    {
        bestBrp = 0u;
        bestTseg1 = 0u;
        bestTseg2 = 0u;
        bestSjw = 0u;
        bestActualBps = 0u;
        bestErrPct = 0.0;
        bestSpPermille = 0u;

        bool found = false;
        double bestAbsErr = double.PositiveInfinity;
        uint bestSpDiff = uint.MaxValue;
        uint minTotalTq = 1u + tseg1Min + tseg2Min;
        uint maxTotalTq = 1u + tseg1Max + tseg2Max;

        for (uint brp = brpMin; brp <= brpMax; brp++)
        {
            double idealTq = (double)kernelHz / ((double)brp * targetBps);
            if (idealTq < minTotalTq - 1.0)
                break;
            if (idealTq > maxTotalTq + 1.0)
                continue;

            uint tqLo = (uint)Math.Max(minTotalTq, Math.Floor(idealTq));
            uint tqHi = (uint)Math.Min(maxTotalTq, Math.Ceiling(idealTq));

            for (uint tq = tqLo; tq <= tqHi; tq++)
            {
                double actualBpsD = (double)kernelHz / ((double)brp * tq);
                double absErr = Math.Abs(actualBpsD - targetBps) / targetBps;
                if (absErr > MaxRelativeError + 1e-12)
                    continue;

                // Sample point permille = (1 + tseg1) * 1000 / tq
                // Choose tseg1 closest to targetSpPermille * tq / 1000 - 1.
                double idealTseg1 = (double)tq * targetSpPermille / 1000.0 - 1.0;
                uint c1 = (uint)Math.Clamp((long)Math.Floor(idealTseg1), tseg1Min, tseg1Max);
                uint c2 = (uint)Math.Clamp((long)Math.Ceiling(idealTseg1), tseg1Min, tseg1Max);

                for (uint cand = c1; cand <= c2; cand++)
                {
                    if (tq <= 1u + cand)
                        continue;

                    uint tseg2 = tq - 1u - cand;
                    if (tseg2 < tseg2Min || tseg2 > tseg2Max)
                        continue;

                    if (requireTdcBound && cand * brp > MaxTdcOffset)
                        continue;

                    uint spPermille = (uint)Math.Round(((1.0 + cand) * 1000.0) / tq);
                    if (spPermille < MinSamplePointPermille || spPermille > MaxSamplePointPermille)
                        continue;

                    uint spDiff = spPermille >= targetSpPermille
                        ? spPermille - targetSpPermille
                        : targetSpPermille - spPermille;

                    bool isBetter = !found ||
                        absErr + 1e-9 < bestAbsErr ||
                        (Math.Abs(absErr - bestAbsErr) <= 1e-9 && spDiff < bestSpDiff) ||
                        (Math.Abs(absErr - bestAbsErr) <= 1e-9 && spDiff == bestSpDiff && brp < bestBrp);

                    if (isBetter)
                    {
                        found = true;
                        bestAbsErr = absErr;
                        bestSpDiff = spDiff;
                        bestBrp = brp;
                        bestTseg1 = cand;
                        bestTseg2 = tseg2;
                        bestSjw = Math.Clamp(tseg2, 1u, sjwMax);
                        bestActualBps = (uint)Math.Round(actualBpsD);
                        bestErrPct = (actualBpsD - targetBps) * 100.0 / targetBps;
                        bestSpPermille = spPermille;
                    }
                }
            }
        }

        return found;
    }
}
