using System.Runtime.CompilerServices;
using CSConfig.Hardware;

namespace ST.STM32.STM32H7.Host;

public sealed class Stm32H7ClockPlanAdapter : IClockPlan
{
    private const string VariantHeader = "<arch/chip/stm32h7_variant.h>";
    private const string HalRccHeader = "<stm32h7xx_hal_rcc.h>";
    private const string HalPwrExHeader = "<stm32h7xx_hal_pwr_ex.h>";

    private static readonly CType ClockConfigType = new("stm32h7_clock_config_t", VariantHeader);

    public Stm32H7ClockPlan Plan { get; }
    public SourceRef? Source { get; }

    public Stm32H7ClockPlanAdapter(
        Stm32H7ClockPlan plan,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
    {
        ArgumentNullException.ThrowIfNull(plan);
        Plan = plan;
        Source = source ?? (!string.IsNullOrWhiteSpace(callerFile)
            ? new SourceRef(callerFile, string.IsNullOrWhiteSpace(callerMember) ? nameof(BoardDefinition.Clock) : callerMember)
            : null);
    }

    internal bool HasZeroDivider() =>
        Plan.Apb1Divider == 0 ||
        Plan.Apb2Divider == 0 ||
        Plan.Apb3Divider == 0 ||
        Plan.Apb4Divider == 0 ||
        Plan.HasZeroDividerCore;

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

    public ulong SystemClockHz => HasZeroDivider() ? 0UL : Plan.CpuHz;

    public CValue Config => BuildClockStruct(ResolveMuxFlags(devices: [], enforceConsistency: false), pll3Override: null);

    public bool TrySolvePll3ForPixelClocks(
        IReadOnlyList<Stm32H7PixelClockConstraint> constraints,
        out Stm32H7Pll3Solution solution,
        out string error)
    {
        ArgumentNullException.ThrowIfNull(constraints);
        bool requireUsb = Plan.UsbSource == UsbClockSource.Pll3Q;
        bool requireUniformR = requireUsb && constraints.Count > 1;
        if (!Stm32H7Pll3Solver.TrySolve(
                pllSourceHz: Plan.PllSourceHz,
                constraints: constraints,
                out solution,
                out error,
                maxWideVcoHz: Plan.MaxPll3WideVcoHz,
                requireUsb48MHz: requireUsb,
                usbHostMode: Plan.UsbHostClockRequired,
                manualPll3M: Plan.Pll3M,
                manualPll3N: Plan.Pll3N,
                manualPll3P: Plan.Pll3P,
                manualPll3Q: Plan.Pll3Q,
                manualPll3R: Plan.Pll3R,
                requireUniformPll3R: requireUniformR))
        {
            return false;
        }

        // Enforce runtime stm32h7_ltdc.c OS_CONFIG_CONFLICT guard at Host build time:
        // when UsbSource=Pll3Q locks PLL3Q, every board's LTDC must share the single Stage 0 PLL3R.
        uint primaryR = solution.Pll3R;
        if (requireUsb && solution.PanelDividers.Any(d => d.Pll3R != primaryR))
        {
            string divs = string.Join(", ", solution.PanelDividers.Select(d => $"{d.Label}=R{d.Pll3R}"));
            error = $"UsbSource=Pll3Q locks PLL3 for USB 48 MHz and forbids runtime PLL3R reprogramming (OS_CONFIG_CONFLICT), " +
                    $"but LTDC panels require divergent PLL3R dividers ({divs}; primary R={primaryR}). " +
                    $"Use UsbSource=Hsi48 or UsbSource=Pll1Q, or select panels sharing one PLL3R.";
            solution = default;
            return false;
        }

        return true;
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

    public CObjectDecl? BuildFirmwareObject(IReadOnlyList<IDeviceNode> firmwareDevices) =>
        BuildFirmwareObjectCore(firmwareDevices, applyPixelClockSolution: false);

    internal CObjectDecl? BuildFirmwareObjectAndApply(IReadOnlyList<IDeviceNode> firmwareDevices) =>
        BuildFirmwareObjectCore(firmwareDevices, applyPixelClockSolution: true);

    private CObjectDecl? BuildFirmwareObjectCore(
        IReadOnlyList<IDeviceNode> firmwareDevices,
        bool applyPixelClockSolution)
    {
        ArgumentNullException.ThrowIfNull(firmwareDevices);
        if (HasZeroDivider())
            return null;

        Plan.Validate();
        uint muxFlags = ResolveMuxFlags(firmwareDevices, enforceConsistency: true);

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

        return new CObjectDecl("g_stm32h7_clock_config", BuildClockStruct(muxFlags, solvedPll3));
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
        var fwClock = new Stm32H7FirmwareClockContext(
            Plan,
            zeroDiv,
            usart16910Mux,
            usart234578Mux,
            lpuart1Mux,
            allFirmwareDevices);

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

    private CStruct BuildClockStruct(uint muxFlags, Stm32H7Pll3Solution? pll3Override)
    {
        bool zeroDivider = HasZeroDivider();
        uint cpuHz = 0u;
        uint hclkHz = 0u;
        uint cpuDiv = Plan.CpuDivider;
        uint ahbDiv = Plan.AhbDivider;
        uint pllM = 0u;
        uint pllN = 0u;
        uint pllP = 0u;
        uint pll1Q = 0u;
        uint pll2M = Plan.Pll2M;
        uint pll2N = Plan.Pll2N;
        uint pll2P = Plan.Pll2P ?? 0u;
        uint pll2Q = Plan.Pll2Q ?? 0u;
        uint pll2R = Plan.Pll2R;
        uint pll3M = pll3Override?.Pll3M ?? Plan.Pll3M;
        uint pll3N = pll3Override?.Pll3N ?? Plan.Pll3N;
        uint pll3P = pll3Override?.Pll3P ?? Plan.Pll3P;
        uint pll3Q = pll3Override?.Pll3Q ?? Plan.Pll3Q;
        uint pll3R = pll3Override?.Pll3R ?? Plan.Pll3R;
        SdmmcClockSource sdmmcSrc = Enum.IsDefined(Plan.SdmmcSource) ? Plan.SdmmcSource : SdmmcClockSource.None;
        UsbClockSource usbSrc = Enum.IsDefined(Plan.UsbSource) ? Plan.UsbSource : UsbClockSource.None;
        FmcClockSource fmcSrc = Enum.IsDefined(Plan.FmcSource) ? Plan.FmcSource : FmcClockSource.D1Hclk;
        OspiClockSource ospiSrc = Plan.WireOspiSource;
        I2c1235ClockSource i2c1235Src = Enum.IsDefined(Plan.I2c1235Source) ? Plan.I2c1235Source : I2c1235ClockSource.D2Pclk1;
        I2c4ClockSource i2c4Src = Enum.IsDefined(Plan.I2c4Source) ? Plan.I2c4Source : I2c4ClockSource.D3Pclk1;
        AdcClockSource adcSrc = Enum.IsDefined(Plan.AdcSource) ? Plan.AdcSource : AdcClockSource.None;
        FdcanClockSource fdcanSrc = Enum.IsDefined(Plan.FdcanSource) ? Plan.FdcanSource : FdcanClockSource.None;
        bool usbCrsSync = Plan.UsbCrsSync;
        CIdent pllSrcIdent = new("RCC_PLLSOURCE_HSI", HalRccHeader, 0UL, CIntKind.U32);
        CIdent sysSrcIdent = new("RCC_SYSCLKSOURCE_HSI", HalRccHeader, 0UL, CIntKind.U32);
        CIdent vosIdent = new("PWR_REGULATOR_VOLTAGE_SCALE0", HalPwrExHeader, 0UL, CIntKind.U32);

        if (!zeroDivider)
        {
            try
            {
                cpuHz = Plan.CpuHz;
                hclkHz = Plan.HclkHz;
                pllM = Plan.Pll1M;
                pllN = Plan.Pll1N;
                pllP = Plan.Pll1P;
                if (Plan.SystemSource == SystemClockSource.Pll1P)
                    pll1Q = Plan.EffectivePll1Q;
                pllSrcIdent = Plan.Pll1Source == Pll1ClockSource.HseCrystal
                    ? new CIdent("RCC_PLLSOURCE_HSE", HalRccHeader, 2UL, CIntKind.U32)
                    : new CIdent("RCC_PLLSOURCE_HSI", HalRccHeader, 0UL, CIntKind.U32);
                sysSrcIdent = Plan.SystemSource == SystemClockSource.Pll1P
                    ? new CIdent("RCC_SYSCLKSOURCE_PLLCLK", HalRccHeader, 3UL, CIntKind.U32)
                    : new CIdent("RCC_SYSCLKSOURCE_HSI", HalRccHeader, 0UL, CIntKind.U32);
                vosIdent = Plan.VosScale switch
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
            SdmmcClockSource.Pll1Q => new CIdent("STM32H7_SDMMC_CLK_PLL1Q", VariantHeader, 1UL, CIntKind.U32),
            SdmmcClockSource.Pll2R => new CIdent("STM32H7_SDMMC_CLK_PLL2R", VariantHeader, 2UL, CIntKind.U32),
            _ => new CIdent("STM32H7_SDMMC_CLK_NONE", VariantHeader, 0UL, CIntKind.U32)
        };

        CIdent usbSrcVal = usbSrc switch
        {
            UsbClockSource.Pll3Q => new CIdent("STM32H7_USB_CLK_PLL3Q", VariantHeader, 1UL, CIntKind.U32),
            UsbClockSource.Hsi48 => new CIdent("STM32H7_USB_CLK_HSI48", VariantHeader, 2UL, CIntKind.U32),
            UsbClockSource.Pll1Q => new CIdent("STM32H7_USB_CLK_PLL1Q", VariantHeader, 3UL, CIntKind.U32),
            _ => new CIdent("STM32H7_USB_CLK_NONE", VariantHeader, 0UL, CIntKind.U32)
        };

        CIdent fmcSrcVal = fmcSrc switch
        {
            FmcClockSource.Pll1Q => new CIdent("STM32H7_FMC_CLK_PLL1Q", VariantHeader, 1UL, CIntKind.U32),
            FmcClockSource.Pll2R => new CIdent("STM32H7_FMC_CLK_PLL2R", VariantHeader, 2UL, CIntKind.U32),
            FmcClockSource.Clkp => new CIdent("STM32H7_FMC_CLK_CLKP", VariantHeader, 3UL, CIntKind.U32),
            _ => new CIdent("STM32H7_FMC_CLK_D1HCLK", VariantHeader, 0UL, CIntKind.U32)
        };

        CIdent ospiSrcVal = ospiSrc switch
        {
            OspiClockSource.Pll1Q => new CIdent("STM32H7_OSPI_CLK_PLL1Q", VariantHeader, 1UL, CIntKind.U32),
            OspiClockSource.Pll2R => new CIdent("STM32H7_OSPI_CLK_PLL2R", VariantHeader, 2UL, CIntKind.U32),
            OspiClockSource.Clkp => new CIdent("STM32H7_OSPI_CLK_CLKP", VariantHeader, 3UL, CIntKind.U32),
            _ => new CIdent("STM32H7_OSPI_CLK_D1HCLK", VariantHeader, 0UL, CIntKind.U32)
        };

        CIdent i2c1235SrcVal = i2c1235Src switch
        {
            I2c1235ClockSource.Pll3R => new CIdent("STM32H7_I2C1235_CLK_PLL3R", VariantHeader, 1UL, CIntKind.U32),
            I2c1235ClockSource.Hsi => new CIdent("STM32H7_I2C1235_CLK_HSI", VariantHeader, 2UL, CIntKind.U32),
            I2c1235ClockSource.Csi => new CIdent("STM32H7_I2C1235_CLK_CSI", VariantHeader, 3UL, CIntKind.U32),
            _ => new CIdent("STM32H7_I2C1235_CLK_D2PCLK1", VariantHeader, 0UL, CIntKind.U32)
        };

        CIdent i2c4SrcVal = i2c4Src switch
        {
            I2c4ClockSource.Pll3R => new CIdent("STM32H7_I2C4_CLK_PLL3R", VariantHeader, 1UL, CIntKind.U32),
            I2c4ClockSource.Hsi => new CIdent("STM32H7_I2C4_CLK_HSI", VariantHeader, 2UL, CIntKind.U32),
            I2c4ClockSource.Csi => new CIdent("STM32H7_I2C4_CLK_CSI", VariantHeader, 3UL, CIntKind.U32),
            _ => new CIdent("STM32H7_I2C4_CLK_D3PCLK1", VariantHeader, 0UL, CIntKind.U32)
        };

        CIdent adcSrcVal = adcSrc switch
        {
            AdcClockSource.Pll2P => new CIdent("STM32H7_ADC_CLK_PLL2P", VariantHeader, 1UL, CIntKind.U32),
            AdcClockSource.Pll3R => new CIdent("STM32H7_ADC_CLK_PLL3R", VariantHeader, 2UL, CIntKind.U32),
            AdcClockSource.Clkp => new CIdent("STM32H7_ADC_CLK_CLKP", VariantHeader, 3UL, CIntKind.U32),
            _ => new CIdent("STM32H7_ADC_CLK_NONE", VariantHeader, 0UL, CIntKind.U32)
        };

        CIdent fdcanSrcVal = fdcanSrc switch
        {
            FdcanClockSource.Hse => new CIdent("STM32H7_FDCAN_CLK_HSE", VariantHeader, 1UL, CIntKind.U32),
            FdcanClockSource.Pll1Q => new CIdent("STM32H7_FDCAN_CLK_PLL1Q", VariantHeader, 2UL, CIntKind.U32),
            FdcanClockSource.Pll2Q => new CIdent("STM32H7_FDCAN_CLK_PLL2Q", VariantHeader, 3UL, CIntKind.U32),
            _ => new CIdent("STM32H7_FDCAN_CLK_NONE", VariantHeader, 0UL, CIntKind.U32)
        };

        CValue muxVal = muxFlags switch
        {
            0u => new CIdent("STM32H7_CLOCK_MUX_NONE", VariantHeader, 0UL, CIntKind.U32),
            1u => new CIdent("STM32H7_CLOCK_MUX_USART16910_HSI", VariantHeader, 1UL, CIntKind.U32),
            2u => new CIdent("STM32H7_CLOCK_MUX_USART234578_HSI", VariantHeader, 2UL, CIntKind.U32),
            4u => new CIdent("STM32H7_CLOCK_MUX_LPUART1_HSI", VariantHeader, 4UL, CIntKind.U32),
            _ => new CInt(muxFlags, CIntKind.Hex32)
        };

        CIdent supplyModeVal = Plan.WireSupplyMode switch
        {
            1u => new CIdent("STM32H7_SUPPLY_EXTERNAL_BYPASS", VariantHeader, 1UL, CIntKind.U8),
            _ => new CIdent("STM32H7_SUPPLY_LDO", VariantHeader, 0UL, CIntKind.U8)
        };

        return new CStruct(
            ClockConfigType,
            [
                new CField("hse_hz", new CInt(Plan.HseCrystalHz, CIntKind.U32)),
                new CField("cpu_hz", new CInt(cpuHz, CIntKind.U32)),
                new CField("hclk_hz", new CInt(hclkHz, CIntKind.U32)),
                new CField("cpu_divider", new CInt(cpuDiv, CIntKind.U32)),
                new CField("ahb_divider", new CInt(ahbDiv, CIntKind.U32)),
                new CField("apb1_divider", new CInt(Plan.Apb1Divider, CIntKind.U32)),
                new CField("apb2_divider", new CInt(Plan.Apb2Divider, CIntKind.U32)),
                new CField("apb3_divider", new CInt(Plan.Apb3Divider, CIntKind.U32)),
                new CField("apb4_divider", new CInt(Plan.Apb4Divider, CIntKind.U32)),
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
        UartClockSource? usart16910Src = Plan.Usart16910Source;
        UartClockSource? usart234578Src = Plan.Usart234578Source;
        UartClockSource? lpuart1Src = Plan.Lpuart1Source;

        foreach (var dev in devices)
        {
            if (dev is not Stm32H7UartNode uart)
                continue;

            string loc = FormatDeviceLoc(uart.Source);
            switch (uart.Instance.ClockMuxGroup)
            {
                case UartClockMuxGroup.Lpuart1:
                    if (lpuart1Src is { } prevLp && prevLp != uart.KernelSource)
                    {
                        if (enforceConsistency)
                            throw new InvalidDataException($"{loc} OSCFG_CLOCK_CONFLICT: LPUART1 kernel clock sources conflict ('{prevLp}' vs '{uart.KernelSource}').");
                    }
                    else
                    {
                        lpuart1Src = uart.KernelSource;
                    }
                    break;

                case UartClockMuxGroup.Usart16910:
                    if (usart16910Src is { } prev16 && prev16 != uart.KernelSource)
                    {
                        if (enforceConsistency)
                            throw new InvalidDataException($"{loc} OSCFG_CLOCK_CONFLICT: UARTs sharing RCC mux Usart16910 must select the same kernel clock source ('{prev16}' vs '{uart.KernelSource}').");
                    }
                    else
                    {
                        usart16910Src = uart.KernelSource;
                    }
                    break;

                default:
                    if (usart234578Src is { } prev23 && prev23 != uart.KernelSource)
                    {
                        if (enforceConsistency)
                            throw new InvalidDataException($"{loc} OSCFG_CLOCK_CONFLICT: UARTs sharing RCC mux Usart234578 must select the same kernel clock source ('{prev23}' vs '{uart.KernelSource}').");
                    }
                    else
                    {
                        usart234578Src = uart.KernelSource;
                    }
                    break;
            }
        }

        return (
            usart16910Src ?? UartClockSource.Pclk2,
            usart234578Src ?? UartClockSource.Pclk1,
            lpuart1Src ?? UartClockSource.Pclk1);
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

        if (Plan.LineProfile is { } planProfile &&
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
            Plan.Validate();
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

        if (Plan.Usart16910Source is { } u16)
        {
            ctx.CheckConsistentValue(
                new ResourceKey("clock-mux", "Usart16910"),
                u16.ToString(),
                source,
                ownerLabel: "Clock.Usart16910Source",
                conflictCategory: "OSCFG_CLOCK_CONFLICT");
        }
        if (Plan.Usart234578Source is { } u23)
        {
            ctx.CheckConsistentValue(
                new ResourceKey("clock-mux", "Usart234578"),
                u23.ToString(),
                source,
                ownerLabel: "Clock.Usart234578Source",
                conflictCategory: "OSCFG_CLOCK_CONFLICT");
        }
        if (Plan.Lpuart1Source is { } lp)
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

public static class Stm32H7Clock
{
    public static Stm32H7ClockPlanAdapter From(
        Stm32H7ClockPlan plan,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            plan,
            string.IsNullOrWhiteSpace(callerFile)
                ? null
                : new SourceRef(callerFile, string.IsNullOrWhiteSpace(callerMember) ? nameof(BoardDefinition.Clock) : callerMember));
}
