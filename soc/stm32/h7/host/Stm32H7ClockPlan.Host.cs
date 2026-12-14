using System.Globalization;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;
using ST.STM32.STM32H7.Host;

namespace ST.STM32.STM32H7;

public abstract partial class Stm32H7ClockPlan : IClockPlan
{
    private const string ClockHeader = "<arch/chip/stm32h7_clock.h>";
    private const string HalRccHeader = "<stm32h7xx_hal_rcc.h>";
    private const string HalPwrExHeader = "<stm32h7xx_hal_pwr_ex.h>";

    private static readonly CType ClockConfigType = new("stm32h7_clock_config_t", ClockHeader);

    private SourceRef? cachedSource;

    public SourceRef? Source
    {
        get => cachedSource ??= !string.IsNullOrWhiteSpace(CallerFile)
            ? new SourceRef(CallerFile, string.IsNullOrWhiteSpace(CallerMember) ? nameof(BoardDefinition.Clock) : CallerMember)
            : null;
        init
        {
            cachedSource = value;
        }
    }

    internal bool HasZeroDivider() =>
        Apb1Divider == 0 ||
        Apb2Divider == 0 ||
        Apb3Divider == 0 ||
        Apb4Divider == 0 ||
        HasZeroDividerCore;

    internal static string StripOscfgPrefix(string message)
    {
        string current = message.TrimStart();
        while (current.StartsWith("OSCFG_", StringComparison.Ordinal))
        {
            int colon = current.IndexOf(':');
            if (colon <= 0)
                break;
            bool isTag = true;
            for (int i = 0; i < colon; i++)
            {
                char c = current[i];
                if (!(char.IsAsciiLetterUpper(c) || char.IsAsciiDigit(c) || c == '_'))
                {
                    isTag = false;
                    break;
                }
            }
            if (!isTag)
                break;
            current = current[(colon + 1)..].TrimStart();
        }
        return current;
    }

    public ulong SystemClockHz => HasZeroDivider() ? 0UL : CpuHz;

    public CValue Config => BuildClockStruct(
        ResolveMuxFlags(devices: [], enforceConsistency: false),
        pll3Override: null,
        EffectiveRngSource(rngEnabled: false));

    internal bool HasSharedPll3Consumer(out string reason)
    {
        var reasons = new List<string>(6);
        if (Pll3P != 0u)
            reasons.Add("Pll3P != 0 (PLL3P)");
        if (UsbSource == UsbClockSource.Pll3Q)
            reasons.Add("UsbSource=Pll3Q (PLL3Q)");
        else if (Pll3Q != 0u)
            reasons.Add("Pll3Q != 0 (PLL3Q)");
        if (I2c1235Source == I2c1235ClockSource.Pll3R)
            reasons.Add("I2c1235Source=Pll3R (PLL3R)");
        if (I2c4Source == I2c4ClockSource.Pll3R)
            reasons.Add("I2c4Source=Pll3R (PLL3R)");
        if (AdcSource == AdcClockSource.Pll3R)
            reasons.Add("AdcSource=Pll3R (PLL3R)");
        reason = string.Join(", ", reasons);
        return reasons.Count > 0;
    }

    public bool TrySolvePll3ForPixelClocks(
        IReadOnlyList<Stm32H7PixelClockConstraint> constraints,
        out Stm32H7Pll3Solution solution,
        out string error)
    {
        ArgumentNullException.ThrowIfNull(constraints);
        bool requireUsb = UsbSource == UsbClockSource.Pll3Q;
        bool pll3Locked = HasSharedPll3Consumer(out string lockReason);
        bool requireUniformR = pll3Locked && constraints.Count > 1;
        if (!Stm32H7Pll3Solver.TrySolve(
                pllSourceHz: PllSourceHz,
                constraints: constraints,
                out solution,
                out error,
                maxWideVcoHz: MaxPll3WideVcoHz,
                requireUsb48MHz: requireUsb,
                usbHostMode: UsbHostClockRequired,
                manualPll3M: Pll3M,
                manualPll3N: Pll3N,
                manualPll3P: Pll3P,
                manualPll3Q: Pll3Q,
                manualPll3R: Pll3R,
                requireUniformPll3R: requireUniformR))
        {
            return false;
        }

        // Enforce runtime stm32h7_pll3r_reconfigure() OS_CONFIG_CONFLICT guard at Host build time:
        // when USB (PLL3Q) or any modeled PLL3R consumer (I2C1235/I2C4/ADC) shares PLL3, every
        // board's LTDC must share the single Stage 0 PLL3R.
        uint primaryR = solution.Pll3R;
        if (pll3Locked && solution.PanelDividers.Any(d => d.Pll3R != primaryR))
        {
            string divs = string.Join(", ", solution.PanelDividers.Select(d => $"{d.Label}=R{d.Pll3R}"));
            error = $"{lockReason} locks PLL3 and forbids runtime PLL3R reprogramming (OS_CONFIG_CONFLICT), " +
                    $"but LTDC panels require divergent PLL3R dividers ({divs}; primary R={primaryR}). " +
                    $"Move shared consumers off PLL3 (e.g. UsbSource=Hsi48/Pll1Q), or select panels sharing one PLL3R.";
            solution = default;
            return false;
        }

        return true;
    }

    internal bool TrySolvePll3ForNodeValidation(
        Stm32H7PixelClockConstraint constraint,
        out Stm32H7Pll3Solution solution,
        out string error)
    {
        bool requireUsb = UsbSource == UsbClockSource.Pll3Q;
        bool pll3Locked = HasSharedPll3Consumer(out _);
        return Stm32H7Pll3Solver.TrySolve(
            pllSourceHz: PllSourceHz,
            constraints: [constraint],
            out solution,
            out error,
            maxWideVcoHz: MaxPll3WideVcoHz,
            requireUsb48MHz: requireUsb,
            usbHostMode: UsbHostClockRequired,
            manualPll3M: Pll3M,
            manualPll3N: Pll3N,
            manualPll3P: Pll3P,
            manualPll3Q: Pll3Q,
            manualPll3R: pll3Locked ? Pll3R : 0u,
            requireUniformPll3R: false);
    }

    public Stm32H7Pll3Solution SolvePll3ForPixelClocks(
        IReadOnlyList<Stm32H7PixelClockConstraint> constraints)
    {
        if (!TrySolvePll3ForPixelClocks(constraints, out var solution, out string error))
        {
            string loc = FormatDeviceLoc(Source);
            throw new InvalidDataException($"{loc} OSCFG_CLOCK_CONFLICT: {error}");
        }
        return solution;
    }

    private static bool HasRngAlsoSupport(IReadOnlyList<DriverSupport>? alsoSupport) =>
        alsoSupport is not null &&
        alsoSupport.Any(s => RngFamily.IsRngFamily(s.Driver.Family));

    private RngClockSource ResolveEffectiveRngSource(
        IReadOnlyList<IDeviceNode> devices,
        IReadOnlyList<DriverSupport>? alsoSupport)
    {
        bool rngEnabled = devices.Any(d => d is IRngNode) || HasRngAlsoSupport(alsoSupport);
        return EffectiveRngSource(rngEnabled);
    }

    public CObjectDecl? BuildFirmwareObject(IReadOnlyList<IDeviceNode> firmwareDevices) =>
        BuildFirmwareObjectCore(firmwareDevices, alsoSupport: null, applyPixelClockSolution: false);

    public CObjectDecl? BuildFirmwareObject(
        IReadOnlyList<IDeviceNode> firmwareDevices,
        IReadOnlyList<DriverSupport>? alsoSupport) =>
        BuildFirmwareObjectCore(firmwareDevices, alsoSupport, applyPixelClockSolution: false);

    internal CObjectDecl? BuildFirmwareObjectAndApply(
        IReadOnlyList<IDeviceNode> firmwareDevices,
        IReadOnlyList<DriverSupport>? alsoSupport = null) =>
        BuildFirmwareObjectCore(firmwareDevices, alsoSupport, applyPixelClockSolution: true);

    private CObjectDecl? BuildFirmwareObjectCore(
        IReadOnlyList<IDeviceNode> firmwareDevices,
        IReadOnlyList<DriverSupport>? alsoSupport,
        bool applyPixelClockSolution)
    {
        ArgumentNullException.ThrowIfNull(firmwareDevices);
        if (HasZeroDivider())
            return null;

        Validate();
        uint muxFlags = ResolveMuxFlags(firmwareDevices, enforceConsistency: true);
        RngClockSource effectiveRngSource = ResolveEffectiveRngSource(firmwareDevices, alsoSupport);
        if (effectiveRngSource != RngClockSource.None)
            ValidateRngClockConstraints(effectiveRngSource);

        Stm32H7Pll3Solution? solvedPll3 = null;
        var pixelConsumers = firmwareDevices
            .OfType<IStm32H7Pll3PixelClockConsumer>()
            .ToArray();
        if (pixelConsumers.Length > 0)
        {
            var pixelConstraints = pixelConsumers
                .Select(c => c.PixelClockConstraint)
                .ToArray();
            solvedPll3 = SolvePll3ForPixelClocks(pixelConstraints);
            if (applyPixelClockSolution)
            {
                for (int i = 0; i < pixelConsumers.Length; i++)
                {
                    var div = solvedPll3.Value.PanelDividers[i];
                    pixelConsumers[i].ApplySolvedPll3(div.Pll3R, div.ActualPclkHz);
                }
            }
        }

        return new CObjectDecl("g_stm32h7_clock_config", BuildClockStruct(muxFlags, solvedPll3, effectiveRngSource));
    }

    internal void ValidateCompatibleFirmwareDevices(
        IReadOnlyList<IDeviceNode> mainDevices,
        IReadOnlyList<IDeviceNode> allFirmwareDevices,
        IReadOnlyList<DriverSupport>? alsoSupport = null)
    {
        ArgumentNullException.ThrowIfNull(mainDevices);
        ArgumentNullException.ThrowIfNull(allFirmwareDevices);

        bool zeroDiv = HasZeroDivider();
        var (usart16910Mux, usart234578Mux, lpuart1Mux) = ResolveEffectiveMuxes(mainDevices, enforceConsistency: true);
        RngClockSource effectiveRngSource = ResolveEffectiveRngSource(allFirmwareDevices, alsoSupport);
        var fwClock = new Stm32H7FirmwareClockContext(
            this,
            zeroDiv,
            usart16910Mux,
            usart234578Mux,
            lpuart1Mux,
            allFirmwareDevices,
            effectiveRngSource);

        var ctx = new ValidationContext();
        foreach (var consumer in allFirmwareDevices.OfType<IStm32H7ClockConsumer>())
        {
            consumer.ValidateFirmwareClock(fwClock, ctx);
        }

        if (!zeroDiv)
        {
            var pixelConstraints = allFirmwareDevices
                .OfType<IStm32H7Pll3PixelClockConsumer>()
                .Select(c => c.PixelClockConstraint)
                .ToArray();
            if (pixelConstraints.Length > 0 &&
                !TrySolvePll3ForPixelClocks(pixelConstraints, out _, out string pll3Err))
            {
                var defaultSrc = Source ?? new SourceRef("board.cs", nameof(BoardDefinition.Clock));
                ctx.Error(defaultSrc, "OSCFG_CLOCK_CONFLICT", pll3Err);
            }
        }

        if (alsoSupport is not null)
        {
            var defaultSrc = Source ?? new SourceRef("board.cs", nameof(BoardDefinition.Clock));
            foreach (var sup in alsoSupport)
            {
                Stm32H7AlsoSupportClockRegistry.Validate(sup, fwClock, defaultSrc, ctx);
            }
        }

        ctx.ThrowIfErrors();
    }

    internal void ValidateDerivedDevices(
        IReadOnlyList<IDeviceNode> mainDevices,
        IReadOnlyList<IDeviceNode> derivedDevices,
        ValidationContext ctx,
        IReadOnlyList<DriverSupport>? alsoSupport = null)
    {
        ArgumentNullException.ThrowIfNull(mainDevices);
        ArgumentNullException.ThrowIfNull(derivedDevices);
        ArgumentNullException.ThrowIfNull(ctx);

        bool zeroDiv = HasZeroDivider();
        var (usart16910Mux, usart234578Mux, lpuart1Mux) = ResolveEffectiveMuxes(mainDevices, enforceConsistency: false);
        RngClockSource effectiveRngSource = ResolveEffectiveRngSource(mainDevices, alsoSupport);
        var fwClock = new Stm32H7FirmwareClockContext(
            this,
            zeroDiv,
            usart16910Mux,
            usart234578Mux,
            lpuart1Mux,
            mainDevices,
            effectiveRngSource);

        foreach (var consumer in derivedDevices.OfType<IStm32H7ClockConsumer>())
        {
            consumer.ValidateFirmwareClock(fwClock, ctx);
        }

        if (zeroDiv)
            return;

        var derivedPixelConsumers = derivedDevices
            .OfType<IStm32H7Pll3PixelClockConsumer>()
            .ToArray();
        if (derivedPixelConsumers.Length == 0)
            return;

        var defaultSrc = Source ?? new SourceRef("board.cs", nameof(BoardDefinition.Clock));

        // Lock mainboard's fixed PLL3 VCO3 and PLL3R (never mutate mainboard g_stm32h7_clock_config).
        ulong lockedVco3;
        uint mainPll3R;

        var mainPixelConsumers = mainDevices
            .OfType<IStm32H7Pll3PixelClockConsumer>()
            .ToArray();
        if (mainPixelConsumers.Length > 0)
        {
            var mainConstraints = mainPixelConsumers
                .Select(c => c.PixelClockConstraint)
                .ToArray();
            if (!TrySolvePll3ForPixelClocks(mainConstraints, out var mainSol, out _))
            {
                // Mainboard PLL3 error already reported in Step A; avoid cascading derived diagnostics.
                return;
            }
            lockedVco3 = mainSol.VcoHz;
            mainPll3R = mainSol.Pll3R;
        }
        else if (Pll3M != 0u && Pll3N != 0u && PllSourceHz > 0u && PllSourceHz % Pll3M == 0u)
        {
            uint refIn = PllSourceHz / Pll3M;
            bool mediumVco = refIn < Stm32H7Pll3Solver.WideRefInThresholdHz;
            ulong vcoMin = mediumVco ? Stm32H7Pll3Solver.MediumVcoMinHz : Stm32H7Pll3Solver.WideVcoMinHz;
            ulong vcoMax = mediumVco ? Stm32H7Pll3Solver.MediumVcoMaxHz : MaxPll3WideVcoHz;
            ulong vco = (ulong)refIn * Pll3N;
            if (Pll3M is < Stm32H7Pll3Solver.MinPll3M or > Stm32H7Pll3Solver.MaxPll3M ||
                Pll3N is < Stm32H7Pll3Solver.MinPll3N or > Stm32H7Pll3Solver.MaxPll3N ||
                Pll3R > Stm32H7Pll3Solver.MaxPll3Div ||
                refIn is < Stm32H7Pll3Solver.MinRefInHz or > Stm32H7Pll3Solver.MaxRefInHz ||
                vco < vcoMin || vco > vcoMax)
            {
                ctx.Error(defaultSrc, "OSCFG_CLOCK_CONFLICT",
                    string.Create(CultureInfo.InvariantCulture,
                        $"Mainboard Clock PLL3 (M={Pll3M}, N={Pll3N}, R={Pll3R}, VCO3={vco} Hz) is outside valid STM32H7 PLL3 bounds for derived LTDC panel(s)."));
                return;
            }
            lockedVco3 = vco;
            mainPll3R = Pll3R;
        }
        else
        {
            ctx.Error(defaultSrc, "OSCFG_CLOCK_CONFLICT",
                "Derived board declares LTDC display device(s), but the mainboard has no LTDC and does not explicitly configure Pll3M/Pll3N on Clock. " +
                "Set explicit Pll3M and Pll3N on the mainboard Clock so derived boards share a fixed VCO3.");
            return;
        }

        bool pll3Locked = HasSharedPll3Consumer(out string lockReason);

        foreach (var derivedConsumer in derivedPixelConsumers)
        {
            var c = derivedConsumer.PixelClockConstraint;
            if (c.PclkMinHz == 0u || c.PclkTypHz == 0u || c.PclkMaxHz == 0u ||
                c.PclkMinHz > c.PclkTypHz || c.PclkTypHz > c.PclkMaxHz)
            {
                continue;
            }

            SourceRef devSrc = (derivedConsumer as IDeviceNode)?.Source ?? defaultSrc;

            if (pll3Locked)
            {
                if (mainPll3R == 0u)
                {
                    ctx.Error(devSrc, "OSCFG_CLOCK_CONFLICT",
                        string.Create(CultureInfo.InvariantCulture,
                            $"{lockReason} locks PLL3 and forbids runtime PLL3R reprogramming (OS_CONFIG_CONFLICT), but mainboard has no LTDC and leaves Pll3R=0 so derived LTDC panel '{c.Label}' cannot enable PLL3R at runtime. Set explicit Pll3R on mainboard Clock or move shared consumers off PLL3."));
                    continue;
                }

                ulong actual64 = lockedVco3 / mainPll3R;
                if (actual64 >= c.PclkMinHz && actual64 <= c.PclkMaxHz)
                {
                    derivedConsumer.ApplySolvedPll3(mainPll3R, (uint)actual64);
                }
                else
                {
                    ctx.Error(devSrc, "OSCFG_CLOCK_CONFLICT",
                        string.Create(CultureInfo.InvariantCulture,
                            $"{lockReason} locks PLL3 and forbids runtime PLL3R reprogramming (OS_CONFIG_CONFLICT), so derived LTDC panel '{c.Label}' [{c.PclkMinHz}..{c.PclkMaxHz}] Hz must match mainboard PLL3R={mainPll3R} ({actual64} Hz from VCO3={lockedVco3} Hz). Move shared consumers off PLL3 or select a panel compatible with PLL3R={mainPll3R}."));
                }
            }
            else if (Stm32H7Pll3Solver.TryFindBestPanelDivider(lockedVco3, c, out uint r, out uint actualHz, out _))
            {
                derivedConsumer.ApplySolvedPll3(r, actualHz);
            }
            else
            {
                ctx.Error(devSrc, "OSCFG_CLOCK_CONFLICT",
                    string.Create(CultureInfo.InvariantCulture,
                        $"Derived LTDC panel '{c.Label}' [{c.PclkMinHz}..{c.PclkMaxHz}] Hz has no integer PLL3R divider in 1..128 for mainboard's fixed PLL3 VCO3 ({lockedVco3} Hz). Explicitly specify shared Pll3M and Pll3N on the mainboard Clock to cover all panels."));
            }
        }
    }

    private CStruct BuildClockStruct(
        uint muxFlags,
        Stm32H7Pll3Solution? pll3Override,
        RngClockSource rngSource)
    {
        bool zeroDivider = HasZeroDivider();
        uint cpuHz = 0u;
        uint hclkHz = 0u;
        uint cpuDiv = CpuDivider;
        uint ahbDiv = AhbDivider;
        uint pllM = 0u;
        uint pllN = 0u;
        uint pllP = 0u;
        uint pll1Q = 0u;
        uint pll2M = Pll2M;
        uint pll2N = Pll2N;
        uint pll2P = Pll2P ?? 0u;
        uint pll2Q = Pll2Q ?? 0u;
        uint pll2R = Pll2R;
        uint pll3M = pll3Override?.Pll3M ?? Pll3M;
        uint pll3N = pll3Override?.Pll3N ?? Pll3N;
        uint pll3P = pll3Override?.Pll3P ?? Pll3P;
        uint pll3Q = pll3Override?.Pll3Q ?? Pll3Q;
        uint pll3R = pll3Override?.Pll3R ?? Pll3R;
        SdmmcClockSource sdmmcSrc = Enum.IsDefined(SdmmcSource) ? SdmmcSource : SdmmcClockSource.None;
        UsbClockSource usbSrc = Enum.IsDefined(UsbSource) ? UsbSource : UsbClockSource.None;
        FmcClockSource fmcSrc = Enum.IsDefined(FmcSource) ? FmcSource : FmcClockSource.D1Hclk;
        OspiClockSource ospiSrc = WireOspiSource;
        I2c1235ClockSource i2c1235Src = Enum.IsDefined(I2c1235Source) ? I2c1235Source : I2c1235ClockSource.D2Pclk1;
        I2c4ClockSource i2c4Src = Enum.IsDefined(I2c4Source) ? I2c4Source : I2c4ClockSource.D3Pclk1;
        AdcClockSource adcSrc = Enum.IsDefined(AdcSource) ? AdcSource : AdcClockSource.None;
        FdcanClockSource fdcanSrc = Enum.IsDefined(FdcanSource) ? FdcanSource : FdcanClockSource.None;
        RngClockSource rngSrc = Enum.IsDefined(rngSource) ? rngSource : RngClockSource.None;
        bool usbCrsSync = UsbCrsSync;
        CIdent pllSrcIdent = new("RCC_PLLSOURCE_HSI", HalRccHeader, 0UL, CIntKind.U32);
        CIdent sysSrcIdent = new("RCC_SYSCLKSOURCE_HSI", HalRccHeader, 0UL, CIntKind.U32);
        CIdent vosIdent = new("PWR_REGULATOR_VOLTAGE_SCALE0", HalPwrExHeader, 0UL, CIntKind.U32);

        if (!zeroDivider)
        {
            try
            {
                cpuHz = CpuHz;
                hclkHz = HclkHz;
                pllM = Pll1M;
                pllN = Pll1N;
                pllP = Pll1P;
                if (SystemSource == SystemClockSource.Pll1P)
                    pll1Q = EffectivePll1Q;
                pllSrcIdent = Pll1Source == Pll1ClockSource.HseCrystal
                    ? new CIdent("RCC_PLLSOURCE_HSE", HalRccHeader, 2UL, CIntKind.U32)
                    : new CIdent("RCC_PLLSOURCE_HSI", HalRccHeader, 0UL, CIntKind.U32);
                sysSrcIdent = SystemSource == SystemClockSource.Pll1P
                    ? new CIdent("RCC_SYSCLKSOURCE_PLLCLK", HalRccHeader, 3UL, CIntKind.U32)
                    : new CIdent("RCC_SYSCLKSOURCE_HSI", HalRccHeader, 0UL, CIntKind.U32);
                vosIdent = VosScale switch
                {
                    Stm32H7VosScale.Scale1 => new CIdent("PWR_REGULATOR_VOLTAGE_SCALE1", HalPwrExHeader, 49152UL, CIntKind.U32),
                    Stm32H7VosScale.Scale2 => new CIdent("PWR_REGULATOR_VOLTAGE_SCALE2", HalPwrExHeader, 32768UL, CIntKind.U32),
                    Stm32H7VosScale.Scale3 => new CIdent("PWR_REGULATOR_VOLTAGE_SCALE3", HalPwrExHeader, 16384UL, CIntKind.U32),
                    _ => new CIdent("PWR_REGULATOR_VOLTAGE_SCALE0", HalPwrExHeader, 0UL, CIntKind.U32)
                };
            }
            catch (Exception ex) when (ex is InvalidDataException or DivideByZeroException)
            {
                // Partial invalid clock plans still allow Validate(ctx, chip) to report OSCFG_CLOCK_CONFLICT cleanly.
            }
        }

        CIdent sdmmcSrcVal = sdmmcSrc switch
        {
            SdmmcClockSource.Pll1Q => new CIdent("STM32H7_SDMMC_CLK_PLL1Q", ClockHeader, 1UL, CIntKind.U32),
            SdmmcClockSource.Pll2R => new CIdent("STM32H7_SDMMC_CLK_PLL2R", ClockHeader, 2UL, CIntKind.U32),
            _ => new CIdent("STM32H7_SDMMC_CLK_NONE", ClockHeader, 0UL, CIntKind.U32)
        };

        CIdent usbSrcVal = usbSrc switch
        {
            UsbClockSource.Pll3Q => new CIdent("STM32H7_USB_CLK_PLL3Q", ClockHeader, 1UL, CIntKind.U32),
            UsbClockSource.Hsi48 => new CIdent("STM32H7_USB_CLK_HSI48", ClockHeader, 2UL, CIntKind.U32),
            UsbClockSource.Pll1Q => new CIdent("STM32H7_USB_CLK_PLL1Q", ClockHeader, 3UL, CIntKind.U32),
            _ => new CIdent("STM32H7_USB_CLK_NONE", ClockHeader, 0UL, CIntKind.U32)
        };

        CIdent fmcSrcVal = fmcSrc switch
        {
            FmcClockSource.Pll1Q => new CIdent("STM32H7_FMC_CLK_PLL1Q", ClockHeader, 1UL, CIntKind.U32),
            FmcClockSource.Pll2R => new CIdent("STM32H7_FMC_CLK_PLL2R", ClockHeader, 2UL, CIntKind.U32),
            FmcClockSource.Clkp => new CIdent("STM32H7_FMC_CLK_CLKP", ClockHeader, 3UL, CIntKind.U32),
            _ => new CIdent("STM32H7_FMC_CLK_D1HCLK", ClockHeader, 0UL, CIntKind.U32)
        };

        CIdent ospiSrcVal = ospiSrc switch
        {
            OspiClockSource.Pll1Q => new CIdent("STM32H7_OSPI_CLK_PLL1Q", ClockHeader, 1UL, CIntKind.U32),
            OspiClockSource.Pll2R => new CIdent("STM32H7_OSPI_CLK_PLL2R", ClockHeader, 2UL, CIntKind.U32),
            OspiClockSource.Clkp => new CIdent("STM32H7_OSPI_CLK_CLKP", ClockHeader, 3UL, CIntKind.U32),
            _ => new CIdent("STM32H7_OSPI_CLK_D1HCLK", ClockHeader, 0UL, CIntKind.U32)
        };

        CIdent i2c1235SrcVal = i2c1235Src switch
        {
            I2c1235ClockSource.Pll3R => new CIdent("STM32H7_I2C1235_CLK_PLL3R", ClockHeader, 1UL, CIntKind.U32),
            I2c1235ClockSource.Hsi => new CIdent("STM32H7_I2C1235_CLK_HSI", ClockHeader, 2UL, CIntKind.U32),
            I2c1235ClockSource.Csi => new CIdent("STM32H7_I2C1235_CLK_CSI", ClockHeader, 3UL, CIntKind.U32),
            _ => new CIdent("STM32H7_I2C1235_CLK_D2PCLK1", ClockHeader, 0UL, CIntKind.U32)
        };

        CIdent i2c4SrcVal = i2c4Src switch
        {
            I2c4ClockSource.Pll3R => new CIdent("STM32H7_I2C4_CLK_PLL3R", ClockHeader, 1UL, CIntKind.U32),
            I2c4ClockSource.Hsi => new CIdent("STM32H7_I2C4_CLK_HSI", ClockHeader, 2UL, CIntKind.U32),
            I2c4ClockSource.Csi => new CIdent("STM32H7_I2C4_CLK_CSI", ClockHeader, 3UL, CIntKind.U32),
            _ => new CIdent("STM32H7_I2C4_CLK_D3PCLK1", ClockHeader, 0UL, CIntKind.U32)
        };

        CIdent adcSrcVal = adcSrc switch
        {
            AdcClockSource.Pll2P => new CIdent("STM32H7_ADC_CLK_PLL2P", ClockHeader, 1UL, CIntKind.U32),
            AdcClockSource.Pll3R => new CIdent("STM32H7_ADC_CLK_PLL3R", ClockHeader, 2UL, CIntKind.U32),
            AdcClockSource.Clkp => new CIdent("STM32H7_ADC_CLK_CLKP", ClockHeader, 3UL, CIntKind.U32),
            _ => new CIdent("STM32H7_ADC_CLK_NONE", ClockHeader, 0UL, CIntKind.U32)
        };

        CIdent fdcanSrcVal = fdcanSrc switch
        {
            FdcanClockSource.Hse => new CIdent("STM32H7_FDCAN_CLK_HSE", ClockHeader, 1UL, CIntKind.U32),
            FdcanClockSource.Pll1Q => new CIdent("STM32H7_FDCAN_CLK_PLL1Q", ClockHeader, 2UL, CIntKind.U32),
            FdcanClockSource.Pll2Q => new CIdent("STM32H7_FDCAN_CLK_PLL2Q", ClockHeader, 3UL, CIntKind.U32),
            _ => new CIdent("STM32H7_FDCAN_CLK_NONE", ClockHeader, 0UL, CIntKind.U32)
        };

        CIdent rngSrcVal = rngSrc switch
        {
            RngClockSource.Hsi48 => new CIdent("STM32H7_RNG_CLK_HSI48", ClockHeader, 1UL, CIntKind.U32),
            RngClockSource.Pll1Q => new CIdent("STM32H7_RNG_CLK_PLL1Q", ClockHeader, 2UL, CIntKind.U32),
            _ => new CIdent("STM32H7_RNG_CLK_NONE", ClockHeader, 0UL, CIntKind.U32)
        };

        CValue muxVal = muxFlags switch
        {
            0u => new CIdent("STM32H7_CLOCK_MUX_NONE", ClockHeader, 0UL, CIntKind.U32),
            1u => new CIdent("STM32H7_CLOCK_MUX_USART16910_HSI", ClockHeader, 1UL, CIntKind.U32),
            2u => new CIdent("STM32H7_CLOCK_MUX_USART234578_HSI", ClockHeader, 2UL, CIntKind.U32),
            4u => new CIdent("STM32H7_CLOCK_MUX_LPUART1_HSI", ClockHeader, 4UL, CIntKind.U32),
            _ => new CInt(muxFlags, CIntKind.Hex32)
        };

        CIdent supplyModeVal = WireSupplyMode switch
        {
            1u => new CIdent("STM32H7_SUPPLY_EXTERNAL_BYPASS", ClockHeader, 1UL, CIntKind.U8),
            _ => new CIdent("STM32H7_SUPPLY_LDO", ClockHeader, 0UL, CIntKind.U8)
        };

        return new CStruct(
            ClockConfigType,
            [
                new CField("hse_hz", new CInt(HseCrystalHz, CIntKind.U32)),
                new CField("cpu_hz", new CInt(cpuHz, CIntKind.U32)),
                new CField("hclk_hz", new CInt(hclkHz, CIntKind.U32)),
                new CField("cpu_divider", new CInt(cpuDiv, CIntKind.U32)),
                new CField("ahb_divider", new CInt(ahbDiv, CIntKind.U32)),
                new CField("apb1_divider", new CInt(Apb1Divider, CIntKind.U32)),
                new CField("apb2_divider", new CInt(Apb2Divider, CIntKind.U32)),
                new CField("apb3_divider", new CInt(Apb3Divider, CIntKind.U32)),
                new CField("apb4_divider", new CInt(Apb4Divider, CIntKind.U32)),
                new CField("pll1_m", new CInt(pllM, CIntKind.U32)),
                new CField("pll1_n", new CInt(pllN, CIntKind.U32)),
                new CField("pll1_p", new CInt(pllP, CIntKind.U32)),
                new CField("pll1_q", new CInt(pll1Q, CIntKind.U32)),
                new CField("pll2_m", new CInt(pll2M, CIntKind.U32)),
                new CField("pll2_n", new CInt(pll2N, CIntKind.U32)),
                new CField("pll2_p", new CInt(pll2P, CIntKind.U32)),
                new CField("pll2_q", new CInt(pll2Q, CIntKind.U32)),
                new CField("pll2_r", new CInt(pll2R, CIntKind.U32)),
                new CField("pll3_m", new CInt(pll3M, CIntKind.U32)),
                new CField("pll3_n", new CInt(pll3N, CIntKind.U32)),
                new CField("pll3_p", new CInt(pll3P, CIntKind.U32)),
                new CField("pll3_q", new CInt(pll3Q, CIntKind.U32)),
                new CField("pll3_r", new CInt(pll3R, CIntKind.U32)),
                new CField("pll_source", pllSrcIdent),
                new CField("sysclk_source", sysSrcIdent),
                new CField("sdmmc_source", sdmmcSrcVal),
                new CField("usb_source", usbSrcVal),
                new CField("fmc_source", fmcSrcVal),
                new CField("ospi_source", ospiSrcVal),
                new CField("i2c1235_source", i2c1235SrcVal),
                new CField("i2c4_source", i2c4SrcVal),
                new CField("adc_source", adcSrcVal),
                new CField("fdcan_source", fdcanSrcVal),
                new CField("rng_source", rngSrcVal),
                new CField("vos_scale", vosIdent),
                new CField("mux_flags", muxVal),
                new CField("usb_crs_sync", new CBool(usbCrsSync)),
                new CField("supply_mode", supplyModeVal),
            ]);
    }

    private uint ResolveMuxFlags(IReadOnlyList<IDeviceNode> devices, bool enforceConsistency)
    {
        var (usart16910Src, usart234578Src, lpuart1Src) = ResolveEffectiveMuxes(devices, enforceConsistency);
        return (usart16910Src == UartClockSource.Hsi ? 1u : 0u) |
               (usart234578Src == UartClockSource.Hsi ? 2u : 0u) |
               (lpuart1Src == UartClockSource.Hsi ? 4u : 0u);
    }

    private (UartClockSource Usart16910, UartClockSource Usart234578, UartClockSource Lpuart1)
        ResolveEffectiveMuxes(IReadOnlyList<IDeviceNode> devices, bool enforceConsistency)
    {
        UartClockSource? usart16910Src = Usart16910Source;
        UartClockSource? usart234578Src = Usart234578Source;
        UartClockSource? lpuart1Src = Lpuart1Source;

        foreach (var dev in devices)
        {
            if (dev is not Uart uart)
                continue;

            UartClockSource uartSrc = uart.EffectiveKernelSource;
            string loc = FormatDeviceLoc(uart.Source);
            switch (uart.Instance.ClockMuxGroup)
            {
                case UartClockMuxGroup.Lpuart1:
                    if (lpuart1Src is { } prevLp && prevLp != uartSrc)
                    {
                        if (enforceConsistency)
                            throw new InvalidDataException($"{loc} OSCFG_CLOCK_CONFLICT: LPUART1 kernel clock sources conflict ('{prevLp}' vs '{uartSrc}').");
                    }
                    else
                    {
                        lpuart1Src = uartSrc;
                    }
                    break;

                case UartClockMuxGroup.Usart16910:
                    if (usart16910Src is { } prev16 && prev16 != uartSrc)
                    {
                        if (enforceConsistency)
                            throw new InvalidDataException($"{loc} OSCFG_CLOCK_CONFLICT: UARTs sharing RCC mux Usart16910 must select the same kernel clock source ('{prev16}' vs '{uartSrc}').");
                    }
                    else
                    {
                        usart16910Src = uartSrc;
                    }
                    break;

                default:
                    if (usart234578Src is { } prev23 && prev23 != uartSrc)
                    {
                        if (enforceConsistency)
                            throw new InvalidDataException($"{loc} OSCFG_CLOCK_CONFLICT: UARTs sharing RCC mux Usart234578 must select the same kernel clock source ('{prev23}' vs '{uartSrc}').");
                    }
                    else
                    {
                        usart234578Src = uartSrc;
                    }
                    break;
            }
        }

        return (
            usart16910Src ?? UartClockSource.Pclk2,
            usart234578Src ?? UartClockSource.Pclk1,
            lpuart1Src ?? UartClockSource.Pclk4);
    }

    private string FormatDeviceLoc(SourceRef? devSrc)
    {
        var s = devSrc ?? Source;
        return s is { File.Length: > 0, Member.Length: > 0 } ? $"{s.File}:{s.Member}" : "board.cs:Clock";
    }

    public void Validate(ValidationContext ctx, IChip chip)
    {
        ArgumentNullException.ThrowIfNull(ctx);
        ArgumentNullException.ThrowIfNull(chip);

        var source = Source is { File.Length: > 0, Member.Length: > 0 }
            ? Source
            : new SourceRef("board.cs", nameof(BoardDefinition.Clock));
        if (chip is not PartSelection part)
        {
            ctx.Error(source, "OSCFG_TOPOLOGY", $"Stm32H7ClockPlan requires an STM32H7 PartSelection chip, got '{chip.Name}'.");
            return;
        }

        if (LineProfile is { } planProfile &&
            !string.Equals(planProfile.LineName, part.LineProfile.LineName, StringComparison.Ordinal))
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"Clock plan for '{planProfile.LineName}' does not match chip '{part.Part}' ({part.LineProfile.LineName}).");
        }

        if (part.Errata.Count != 0)
        {
            ctx.Error(source, "OSCFG_TOPOLOGY",
                $"Unsupported startup errata for {part.NuttxPart}: {string.Join(", ", part.Errata)}.");
        }

        bool reportedClockError = false;
        try
        {
            Validate();
        }
        catch (InvalidDataException ex)
        {
            reportedClockError = true;
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT", StripOscfgPrefix(ex.Message));
        }

        if (!reportedClockError && HasZeroDivider())
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT", "Clock plan contains a zero divider.");
        }

        if (Usart16910Source is { } u16)
        {
            ctx.CheckConsistentValue(
                new ResourceKey("clock-mux", "Usart16910"),
                u16.ToString(),
                source,
                ownerLabel: "Clock.Usart16910Source",
                conflictCategory: "OSCFG_CLOCK_CONFLICT");
        }
        if (Usart234578Source is { } u23)
        {
            ctx.CheckConsistentValue(
                new ResourceKey("clock-mux", "Usart234578"),
                u23.ToString(),
                source,
                ownerLabel: "Clock.Usart234578Source",
                conflictCategory: "OSCFG_CLOCK_CONFLICT");
        }
        if (Lpuart1Source is { } lp)
        {
            ctx.CheckConsistentValue(
                new ResourceKey("clock-mux", "Lpuart1"),
                lp.ToString(),
                source,
                ownerLabel: "Clock.Lpuart1Source",
                conflictCategory: "OSCFG_CLOCK_CONFLICT");
        }
    }
}
