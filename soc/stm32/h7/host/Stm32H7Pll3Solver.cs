using System.Globalization;

namespace ST.STM32.STM32H7.Host;

public readonly record struct Stm32H7PixelClockConstraint(
    string Label,
    uint PclkMinHz,
    uint PclkTypHz,
    uint PclkMaxHz);

public readonly record struct Stm32H7Pll3PanelDivider(
    string Label,
    uint Pll3R,
    uint ActualPclkHz,
    double RelativeError);

public readonly record struct Stm32H7Pll3Solution(
    uint Pll3M,
    uint Pll3N,
    uint Pll3P,
    uint Pll3Q,
    uint Pll3R,
    ulong VcoHz,
    uint RefInHz,
    bool MediumVco,
    IReadOnlyList<Stm32H7Pll3PanelDivider> PanelDividers,
    double MaxRelativeError);

/// <summary>
/// Deterministic RM0433 / RM0468 PLL3 solver for STM32H7 LTDC pixel clocks (PLL3R),
/// supporting single-panel, multi-panel cross-board joint VCO3 solving (mainboard + derived boards),
/// optional shared USB 48 MHz PLL3Q, and manual (Pll3M, Pll3N, Pll3R) override validation.
/// </summary>
public static class Stm32H7Pll3Solver
{
    public const uint MinPll3M = 1u;
    public const uint MaxPll3M = 63u;
    public const uint MinPll3N = 4u;
    public const uint MaxPll3N = 512u;
    public const uint MinPll3Div = 1u;
    public const uint MaxPll3Div = 128u;

    public const uint MinRefInHz = 1_000_000u;
    public const uint WideRefInThresholdHz = 2_000_000u;
    public const uint MaxRefInHz = 16_000_000u;

    public const ulong MediumVcoMinHz = 150_000_000UL;
    public const ulong MediumVcoMaxHz = 420_000_000UL;
    public const ulong WideVcoMinHz = 192_000_000UL;
    public const ulong DefaultWideVcoMaxHz = 836_000_000UL;

    public static bool TrySolve(
        uint pllSourceHz,
        IReadOnlyList<Stm32H7PixelClockConstraint> constraints,
        out Stm32H7Pll3Solution solution,
        out string error,
        ulong maxWideVcoHz = DefaultWideVcoMaxHz,
        bool requireUsb48MHz = false,
        bool usbHostMode = false,
        uint manualPll3M = 0u,
        uint manualPll3N = 0u,
        uint manualPll3P = 0u,
        uint manualPll3Q = 0u,
        uint manualPll3R = 0u,
        bool requireUniformPll3R = false)
    {
        solution = default;
        error = string.Empty;

        if (pllSourceHz == 0u)
        {
            error = "PLL3 source clock (HSE/HSI) is 0 Hz.";
            return false;
        }

        if (constraints is null || constraints.Count == 0)
        {
            error = "At least one LTDC pixel clock constraint is required to solve PLL3.";
            return false;
        }

        if (maxWideVcoHz < WideVcoMinHz)
        {
            error = string.Create(CultureInfo.InvariantCulture,
                $"Invalid PLL3 maxWideVcoHz ({maxWideVcoHz} Hz < {WideVcoMinHz} Hz).");
            return false;
        }

        for (int i = 0; i < constraints.Count; i++)
        {
            var c = constraints[i];
            if (c.PclkMinHz == 0u || c.PclkTypHz == 0u || c.PclkMaxHz == 0u ||
                c.PclkMinHz > c.PclkTypHz || c.PclkTypHz > c.PclkMaxHz)
            {
                error = string.Create(CultureInfo.InvariantCulture,
                    $"Invalid pixel clock constraint for '{c.Label}': min={c.PclkMinHz} Hz, typ={c.PclkTypHz} Hz, max={c.PclkMaxHz} Hz.");
                return false;
            }
        }

        bool hasAnyManual = manualPll3M != 0u || manualPll3N != 0u || manualPll3P != 0u ||
                            manualPll3Q != 0u || manualPll3R != 0u;
        if (hasAnyManual)
        {
            return TryValidateManual(
                pllSourceHz, constraints, maxWideVcoHz, requireUsb48MHz, usbHostMode,
                manualPll3M, manualPll3N, manualPll3P, manualPll3Q, manualPll3R,
                requireUniformPll3R,
                out solution, out error);
        }

        bool found = false;
        double bestScore = double.PositiveInfinity;
        double bestMaxRelErr = double.PositiveInfinity;
        double bestAvgRelErr = double.PositiveInfinity;
        int bestRefBandRank = int.MaxValue;
        uint bestM = uint.MaxValue;
        uint bestN = uint.MaxValue;
        uint bestQ = 0u;
        ulong bestVco = 0UL;
        uint bestRefIn = 0u;
        bool bestMedium = false;
        Stm32H7Pll3PanelDivider[]? bestDivs = null;

        var scratchDivs = new Stm32H7Pll3PanelDivider[constraints.Count];

        for (uint m = MinPll3M; m <= MaxPll3M; m++)
        {
            if (pllSourceHz % m != 0u)
                continue;

            uint refIn = pllSourceHz / m;
            if (refIn < MinRefInHz || refIn > MaxRefInHz)
                continue;

            bool mediumVco = refIn < WideRefInThresholdHz;
            ulong vcoMin = mediumVco ? MediumVcoMinHz : WideVcoMinHz;
            ulong vcoMax = mediumVco ? MediumVcoMaxHz : maxWideVcoHz;

            uint nStart = Math.Max(MinPll3N, (uint)((vcoMin + refIn - 1UL) / refIn));
            uint nEnd = Math.Min(MaxPll3N, (uint)(vcoMax / refIn));
            if (nStart > nEnd)
                continue;

            // Prefer low-jitter wide VCO with refIn in 4..8 MHz (rank 0), then 2..4 MHz (rank 1),
            // then 8..16 MHz (rank 2), then medium VCO 1..2 MHz (rank 3).
            int refBandRank = !mediumVco
                ? (refIn is >= 4_000_000u and <= 8_000_000u ? 0 : refIn < 4_000_000u ? 1 : 2)
                : 3;
            double jitterPenalty = refBandRank switch
            {
                0 => 0.0,
                1 => 0.0002,
                2 => 0.0010,
                _ => 0.0020
            };

            for (uint n = nStart; n <= nEnd; n++)
            {
                ulong vco = (ulong)refIn * n;

                uint q = 0u;
                if (requireUsb48MHz)
                {
                    if (!TryFindUsbDivider(vco, usbHostMode, out q))
                        continue;
                }

                bool allPanelsOk = true;
                double maxRelErr = 0.0;
                double sumRelErr = 0.0;

                if (requireUniformPll3R && constraints.Count > 1)
                {
                    if (!TryFindBestUniformPanelDivider(vco, constraints, scratchDivs, out maxRelErr, out sumRelErr))
                    {
                        allPanelsOk = false;
                    }
                }
                else
                {
                    for (int i = 0; i < constraints.Count; i++)
                    {
                        var c = constraints[i];
                        if (!TryFindBestPanelDivider(vco, c, out uint r, out uint actualHz, out double relErr))
                        {
                            allPanelsOk = false;
                            break;
                        }

                        scratchDivs[i] = new Stm32H7Pll3PanelDivider(c.Label, r, actualHz, relErr);
                        if (relErr > maxRelErr) maxRelErr = relErr;
                        sumRelErr += relErr;
                    }
                }

                if (!allPanelsOk)
                    continue;

                double avgRelErr = sumRelErr / constraints.Count;
                double score = maxRelErr + 0.25 * avgRelErr + jitterPenalty;

                bool better = !found ||
                    score < bestScore - 1e-12 ||
                    (Math.Abs(score - bestScore) <= 1e-12 && (
                        maxRelErr < bestMaxRelErr - 1e-12 ||
                        (Math.Abs(maxRelErr - bestMaxRelErr) <= 1e-12 && (
                            avgRelErr < bestAvgRelErr - 1e-12 ||
                            (Math.Abs(avgRelErr - bestAvgRelErr) <= 1e-12 && (
                                refBandRank < bestRefBandRank ||
                                (refBandRank == bestRefBandRank && (
                                    m < bestM ||
                                    (m == bestM && n < bestN)))))))));

                if (better)
                {
                    found = true;
                    bestScore = score;
                    bestMaxRelErr = maxRelErr;
                    bestAvgRelErr = avgRelErr;
                    bestRefBandRank = refBandRank;
                    bestM = m;
                    bestN = n;
                    bestQ = q;
                    bestVco = vco;
                    bestRefIn = refIn;
                    bestMedium = mediumVco;
                    bestDivs = (Stm32H7Pll3PanelDivider[])scratchDivs.Clone();
                }
            }
        }

        if (!found || bestDivs is null)
        {
            string panelSummary = string.Join(", ", constraints.Select(c =>
                string.Create(CultureInfo.InvariantCulture,
                    $"{c.Label}[{c.PclkMinHz / 1e6:F2}..{c.PclkMaxHz / 1e6:F2} MHz, typ {c.PclkTypHz / 1e6:F2} MHz]")));
            if (requireUniformPll3R && constraints.Count > 1)
            {
                string lockTag = requireUsb48MHz
                    ? " while PLL3Q is locked for USB 48 MHz"
                    : " while PLL3 is shared with non-LTDC peripherals";
                string advice = requireUsb48MHz
                    ? "Use UsbSource=Hsi48 or UsbSource=Pll1Q, or panels sharing a single PLL3R."
                    : "Move shared peripherals off PLL3, or use panels sharing a single PLL3R.";
                error = string.Create(CultureInfo.InvariantCulture,
                    $"No shared STM32H7 PLL3 VCO3 with a single uniform PLL3R divider satisfies all LTDC panels{lockTag} (reprogramming PLL3R at runtime would trigger OS_CONFIG_CONFLICT): {panelSummary}. {advice}");
            }
            else
            {
                string usbSuffix = requireUsb48MHz ? " + 48 MHz USB PLL3Q" : string.Empty;
                error = string.Create(CultureInfo.InvariantCulture,
                    $"No shared STM32H7 PLL3 VCO3 satisfies all LTDC pixel clock constraints from {pllSourceHz} Hz source{usbSuffix}: {panelSummary}.");
            }
            return false;
        }

        solution = new Stm32H7Pll3Solution(
            Pll3M: bestM,
            Pll3N: bestN,
            Pll3P: 0u,
            Pll3Q: bestQ,
            Pll3R: bestDivs[0].Pll3R,
            VcoHz: bestVco,
            RefInHz: bestRefIn,
            MediumVco: bestMedium,
            PanelDividers: bestDivs,
            MaxRelativeError: bestMaxRelErr);
        return true;
    }

    private static bool TryValidateManual(
        uint pllSourceHz,
        IReadOnlyList<Stm32H7PixelClockConstraint> constraints,
        ulong maxWideVcoHz,
        bool requireUsb48MHz,
        bool usbHostMode,
        uint manualM,
        uint manualN,
        uint manualP,
        uint manualQ,
        uint manualR,
        bool requireUniformPll3R,
        out Stm32H7Pll3Solution solution,
        out string error)
    {
        solution = default;
        error = string.Empty;

        if (manualM is < MinPll3M or > MaxPll3M ||
            manualN is < MinPll3N or > MaxPll3N ||
            pllSourceHz % manualM != 0u)
        {
            error = string.Create(CultureInfo.InvariantCulture,
                $"Manual PLL3 override requires Pll3M in 1..63 dividing {pllSourceHz} Hz evenly and Pll3N in 4..512 (got M={manualM}, N={manualN}).");
            return false;
        }

        if (manualP != 0u && manualP > MaxPll3Div)
        {
            error = string.Create(CultureInfo.InvariantCulture, $"Manual Pll3P ({manualP}) must be 0 or within 1..128.");
            return false;
        }

        if (manualQ != 0u && manualQ > MaxPll3Div)
        {
            error = string.Create(CultureInfo.InvariantCulture, $"Manual Pll3Q ({manualQ}) must be 0 or within 1..128.");
            return false;
        }

        if (manualR != 0u && manualR > MaxPll3Div)
        {
            error = string.Create(CultureInfo.InvariantCulture, $"Manual Pll3R ({manualR}) must be 0 or within 1..128.");
            return false;
        }

        uint refIn = pllSourceHz / manualM;
        if (refIn < MinRefInHz || refIn > MaxRefInHz)
        {
            error = string.Create(CultureInfo.InvariantCulture,
                $"Manual PLL3 input reference ({refIn} Hz) must be within 1..16 MHz.");
            return false;
        }

        bool mediumVco = refIn < WideRefInThresholdHz;
        ulong vco = (ulong)refIn * manualN;
        ulong vcoMin = mediumVco ? MediumVcoMinHz : WideVcoMinHz;
        ulong vcoMax = mediumVco ? MediumVcoMaxHz : maxWideVcoHz;
        if (vco < vcoMin || vco > vcoMax)
        {
            error = string.Create(CultureInfo.InvariantCulture,
                $"Manual PLL3 VCO3 ({vco} Hz) lies outside {(mediumVco ? "medium" : "wide")} range [{vcoMin}..{vcoMax}] Hz.");
            return false;
        }

        uint effectiveQ = manualQ;
        if (requireUsb48MHz)
        {
            if (effectiveQ == 0u)
            {
                if (!TryFindUsbDivider(vco, usbHostMode, out effectiveQ))
                {
                    error = string.Create(CultureInfo.InvariantCulture,
                        $"Manual PLL3 VCO3 ({vco} Hz) cannot produce 48 MHz USB clock on PLL3Q.");
                    return false;
                }
            }
            else if (!Stm32H7ClockPlan.IsUsbClockInRange(vco, effectiveQ, usbHostMode))
            {
                error = string.Create(CultureInfo.InvariantCulture,
                    $"Manual PLL3Q ({vco / effectiveQ} Hz from VCO3={vco} Hz / {effectiveQ}) is out of USB 48 MHz tolerance.");
                return false;
            }
        }

        var divs = new Stm32H7Pll3PanelDivider[constraints.Count];
        double maxRelErr = 0.0;

        if (requireUniformPll3R && constraints.Count > 1)
        {
            string lockReason = requireUsb48MHz
                ? "while PLL3Q is locked for USB 48 MHz"
                : "while PLL3 is shared with non-LTDC peripherals";
            if (manualR != 0u)
            {
                ulong actual64 = vco / manualR;
                for (int i = 0; i < constraints.Count; i++)
                {
                    var c = constraints[i];
                    if (actual64 < c.PclkMinHz || actual64 > c.PclkMaxHz)
                    {
                        error = string.Create(CultureInfo.InvariantCulture,
                            $"Manual PLL3R={manualR} ({actual64} Hz) cannot satisfy '{c.Label}' [{c.PclkMinHz}..{c.PclkMaxHz}] Hz {lockReason} (reprogramming PLL3R at runtime would trigger OS_CONFIG_CONFLICT).");
                        return false;
                    }
                    uint actualHz = (uint)actual64;
                    double relErr = Math.Abs((double)actualHz - c.PclkTypHz) / c.PclkTypHz;
                    divs[i] = new Stm32H7Pll3PanelDivider(c.Label, manualR, actualHz, relErr);
                    if (relErr > maxRelErr) maxRelErr = relErr;
                }
            }
            else if (!TryFindBestUniformPanelDivider(vco, constraints, divs, out maxRelErr, out _))
            {
                string panelSummary = string.Join(", ", constraints.Select(c =>
                    string.Create(CultureInfo.InvariantCulture,
                        $"{c.Label}[{c.PclkMinHz / 1e6:F2}..{c.PclkMaxHz / 1e6:F2} MHz]")));
                error = string.Create(CultureInfo.InvariantCulture,
                    $"Manual PLL3 VCO3 ({vco} Hz) has no single uniform PLL3R in 1..128 satisfying all LTDC panels {lockReason} (reprogramming PLL3R at runtime would trigger OS_CONFIG_CONFLICT): {panelSummary}.");
                return false;
            }
        }
        else
        {
            for (int i = 0; i < constraints.Count; i++)
            {
                var c = constraints[i];
                uint r;
                uint actualHz;
                double relErr;

                if (i == 0 && manualR != 0u)
                {
                    r = manualR;
                    ulong actual64 = vco / r;
                    if (actual64 < c.PclkMinHz || actual64 > c.PclkMaxHz)
                    {
                        error = string.Create(CultureInfo.InvariantCulture,
                            $"Manual PLL3R={r} produces {actual64} Hz for '{c.Label}', outside allowed range [{c.PclkMinHz}..{c.PclkMaxHz}] Hz.");
                        return false;
                    }
                    actualHz = (uint)actual64;
                    relErr = Math.Abs((double)actualHz - c.PclkTypHz) / c.PclkTypHz;
                }
                else if (!TryFindBestPanelDivider(vco, c, out r, out actualHz, out relErr))
                {
                    error = string.Create(CultureInfo.InvariantCulture,
                        $"Manual PLL3 VCO3 ({vco} Hz) has no integer PLL3R in 1..128 hitting '{c.Label}' [{c.PclkMinHz}..{c.PclkMaxHz}] Hz.");
                    return false;
                }

                divs[i] = new Stm32H7Pll3PanelDivider(c.Label, r, actualHz, relErr);
                if (relErr > maxRelErr) maxRelErr = relErr;
            }
        }

        solution = new Stm32H7Pll3Solution(
            Pll3M: manualM,
            Pll3N: manualN,
            Pll3P: manualP,
            Pll3Q: effectiveQ,
            Pll3R: manualR != 0u ? manualR : divs[0].Pll3R,
            VcoHz: vco,
            RefInHz: refIn,
            MediumVco: mediumVco,
            PanelDividers: divs,
            MaxRelativeError: maxRelErr);
        return true;
    }

    private static bool TryFindUsbDivider(ulong vco, bool hostMode, out uint bestQ)
    {
        bestQ = 0u;
        ulong target = Stm32H7ClockPlan.UsbTargetHz;
        ulong qFloor = Math.Clamp(vco / target, MinPll3Div, MaxPll3Div);
        ulong qCeil = Math.Clamp((vco + target - 1UL) / target, MinPll3Div, MaxPll3Div);
        double bestErr = double.PositiveInfinity;

        for (ulong q = qFloor; q <= qCeil; q++)
        {
            if (Stm32H7ClockPlan.IsUsbClockInRange(vco, (uint)q, hostMode))
            {
                double err = Math.Abs((double)vco / q - target);
                if (err < bestErr)
                {
                    bestErr = err;
                    bestQ = (uint)q;
                }
            }
        }
        return bestQ != 0u;
    }

    private static bool TryFindBestUniformPanelDivider(
        ulong vco,
        IReadOnlyList<Stm32H7PixelClockConstraint> constraints,
        Stm32H7Pll3PanelDivider[] destDivs,
        out double bestMaxRelErr,
        out double bestSumRelErr)
    {
        bestMaxRelErr = double.PositiveInfinity;
        bestSumRelErr = double.PositiveInfinity;

        ulong rMin = MinPll3Div;
        ulong rMax = MaxPll3Div;
        for (int i = 0; i < constraints.Count; i++)
        {
            var c = constraints[i];
            ulong cMin = Math.Max(MinPll3Div, (vco + c.PclkMaxHz - 1UL) / c.PclkMaxHz);
            ulong cMax = Math.Min(MaxPll3Div, vco / c.PclkMinHz);
            if (cMin > rMin) rMin = cMin;
            if (cMax < rMax) rMax = cMax;
            if (rMin > rMax)
                return false;
        }

        uint bestR = 0u;
        uint bestActualHz = 0u;
        double bestScore = double.PositiveInfinity;

        for (ulong rCand = rMin; rCand <= rMax; rCand++)
        {
            ulong actual64 = vco / rCand;
            bool ok = true;
            double maxErr = 0.0;
            double sumErr = 0.0;
            for (int i = 0; i < constraints.Count; i++)
            {
                var c = constraints[i];
                if (actual64 < c.PclkMinHz || actual64 > c.PclkMaxHz)
                {
                    ok = false;
                    break;
                }
                double relErr = Math.Abs((double)actual64 - c.PclkTypHz) / c.PclkTypHz;
                if (relErr > maxErr) maxErr = relErr;
                sumErr += relErr;
            }
            if (!ok)
                continue;

            double score = maxErr + 0.25 * (sumErr / constraints.Count);
            if (bestR == 0u || score < bestScore - 1e-12 ||
                (Math.Abs(score - bestScore) <= 1e-12 && rCand < bestR))
            {
                bestR = (uint)rCand;
                bestActualHz = (uint)actual64;
                bestScore = score;
                bestMaxRelErr = maxErr;
                bestSumRelErr = sumErr;
            }
        }

        if (bestR == 0u)
            return false;

        for (int i = 0; i < constraints.Count; i++)
        {
            var c = constraints[i];
            double relErr = Math.Abs((double)bestActualHz - c.PclkTypHz) / c.PclkTypHz;
            destDivs[i] = new Stm32H7Pll3PanelDivider(c.Label, bestR, bestActualHz, relErr);
        }
        return true;
    }

    internal static bool TryFindBestPanelDivider(
        ulong vco,
        Stm32H7PixelClockConstraint c,
        out uint bestR,
        out uint bestActualHz,
        out double bestRelErr)
    {
        bestR = 0u;
        bestActualHz = 0u;
        bestRelErr = double.PositiveInfinity;

        // Valid r satisfies: PclkMinHz <= floor(vco / r) <= PclkMaxHz
        ulong rMin = Math.Max(MinPll3Div, (vco + c.PclkMaxHz - 1UL) / c.PclkMaxHz);
        ulong rMax = Math.Min(MaxPll3Div, vco / c.PclkMinHz);
        if (rMin > rMax)
            return false;

        // Ideal r is near vco / PclkTypHz; check floor/ceil clamped to [rMin, rMax].
        ulong rIdeal = vco / c.PclkTypHz;
        ulong c0 = Math.Clamp(rIdeal, rMin, rMax);
        ulong c1 = Math.Clamp(rIdeal + 1UL, rMin, rMax);

        uint foundR = 0u;
        uint foundActualHz = 0u;
        double foundRelErr = double.PositiveInfinity;

        void Consider(ulong rCand)
        {
            ulong actual64 = vco / rCand;
            if (actual64 < c.PclkMinHz || actual64 > c.PclkMaxHz)
                return;

            double relErr = Math.Abs((double)actual64 - c.PclkTypHz) / c.PclkTypHz;
            if (foundR == 0u || relErr < foundRelErr - 1e-12 ||
                (Math.Abs(relErr - foundRelErr) <= 1e-12 && rCand < foundR))
            {
                foundR = (uint)rCand;
                foundActualHz = (uint)actual64;
                foundRelErr = relErr;
            }
        }

        Consider(c0);
        if (c1 != c0) Consider(c1);
        if (foundR == 0u)
        {
            Consider(rMin);
            if (rMax != rMin) Consider(rMax);
        }

        bestR = foundR;
        bestActualHz = foundActualHz;
        bestRelErr = foundRelErr;
        return bestR != 0u;
    }
}
