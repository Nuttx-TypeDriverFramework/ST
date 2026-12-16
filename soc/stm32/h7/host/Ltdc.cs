using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public enum Stm32H7LtdcBusFormat
{
    Rgb565 = 16,
    Rgb666 = 18,
    Rgb888 = 24
}

public sealed record LtdcPins
{
    public required IReadOnlyList<ChipPin> Red { get; init; }
    public required IReadOnlyList<ChipPin> Green { get; init; }
    public required IReadOnlyList<ChipPin> Blue { get; init; }
    public required ChipPin Pclk { get; init; }
    public required ChipPin Hsync { get; init; }
    public required ChipPin Vsync { get; init; }
    public required ChipPin Den { get; init; }

    public Stm32H7LtdcBusFormat? BusFormat =>
        Red is null || Green is null || Blue is null ||
        Red.Any(static p => p is null) || Green.Any(static p => p is null) || Blue.Any(static p => p is null)
            ? null
            : (Red.Count, Green.Count, Blue.Count) switch
            {
                (8, 8, 8) => Stm32H7LtdcBusFormat.Rgb888,
                (6, 6, 6) => Stm32H7LtdcBusFormat.Rgb666,
                (5, 6, 5) => Stm32H7LtdcBusFormat.Rgb565,
                _ => null
            };

    internal (int RedCount, int GreenCount, int BlueCount, int RedOffset, int GreenOffset, int BlueOffset) ExpectedLayout =>
        BusFormat switch
        {
            Stm32H7LtdcBusFormat.Rgb888 => (8, 8, 8, 0, 0, 0),
            Stm32H7LtdcBusFormat.Rgb666 => (6, 6, 6, 2, 2, 2),
            Stm32H7LtdcBusFormat.Rgb565 => (5, 6, 5, 3, 2, 3),
            _ => (0, 0, 0, 0, 0, 0)
        };

    internal IReadOnlyList<(ChipPin? Pin, string Signal)> GetSignalBindings()
    {
        var (_, _, _, rOff, gOff, bOff) = ExpectedLayout;
        int rCount = Red?.Count ?? 0;
        int gCount = Green?.Count ?? 0;
        int bCount = Blue?.Count ?? 0;
        var list = new List<(ChipPin? Pin, string Signal)>(4 + rCount + gCount + bCount)
        {
            (Pclk, "LTDC_CLK"),
            (Hsync, "LTDC_HSYNC"),
            (Vsync, "LTDC_VSYNC"),
            (Den, "LTDC_DE")
        };

        if (Red is not null)
        {
            for (int i = 0; i < Red.Count; i++)
                list.Add((Red[i], $"LTDC_R{rOff + i}"));
        }

        if (Green is not null)
        {
            for (int i = 0; i < Green.Count; i++)
                list.Add((Green[i], $"LTDC_G{gOff + i}"));
        }

        if (Blue is not null)
        {
            for (int i = 0; i < Blue.Count; i++)
                list.Add((Blue[i], $"LTDC_B{bOff + i}"));
        }

        return list;
    }
}

public sealed record Ltdc : DisplayNodeBase, IStm32H7Pll3PixelClockConsumer, IStm32H7ClockConsumer
{
    public const uint MaxHsw = 4096u;
    public const uint MaxVsh = 2048u;
    public const uint MaxHorizontalAccum = 4095u;
    public const uint MaxVerticalAccum = 2047u;
    public const uint MaxCfbPitchBytes = 8191u;
    public const uint MaxCfbLineLenBytes = 8191u;
    public const uint MaxCfbLines = 2047u;
    public const uint FbBurstAlignBytes = 64u;
    public const byte HardwareMaxLayers = 2;
    public const byte MinNvicPriority = Stm32H7Providers.MinNvicPriority;
    public const byte MaxNvicPriority = Stm32H7Providers.MaxNvicPriority;

    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string LtdcHeader = "<arch/chip/stm32h7_ltdc.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CStruct LtdcDriverConfigSchema = new(
        new CType("stm32h7_ltdc_driver_config_t", LtdcHeader),
        [
            new CField("instance", new CInt(0UL, CIntKind.UIntPtr)),
            new CField("dma_master_id", new CInt(PartSelection.LtdcMasterId, CIntKind.U32)),
            new CField("pixel_clock_hz", new CInt(51_200_000UL, CIntKind.U32)),
            new CField("default_format", DisplayFamily.MapPixelFormat(DisplayPixelFormat.Rgb888)),
            new CField("width", new CInt(1024UL, CIntKind.U16)),
            new CField("height", new CInt(600UL, CIntKind.U16)),
            new CField("hsw", new CInt(20UL, CIntKind.U16)),
            new CField("hbp", new CInt(140UL, CIntKind.U16)),
            new CField("hfp", new CInt(160UL, CIntKind.U16)),
            new CField("vsh", new CInt(3UL, CIntKind.U16)),
            new CField("vbp", new CInt(20UL, CIntKind.U16)),
            new CField("vfp", new CInt(12UL, CIntKind.U16)),
            new CField("pll3r_div", new CInt(14UL, CIntKind.U8)),
            new CField("hsync_polarity", new CInt(0UL, CIntKind.U8)),
            new CField("vsync_polarity", new CInt(0UL, CIntKind.U8)),
            new CField("de_polarity", new CInt(0UL, CIntKind.U8)),
            new CField("pclk_edge", new CInt(1UL, CIntKind.U8)),
            new CField("max_layers", new CInt(HardwareMaxLayers, CIntKind.U8))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_ltdc_driver",
        Compatible: "st,stm32h7-ltdc",
        Header: LtdcHeader,
        ConfigSymbol: "STM32H7_LTDC",
        Family: DisplayFamily.Ref,
        ConfigSchema: LtdcDriverConfigSchema,
        SupportsPoll: false,
        SupportsIrq: true,
        SupportsDma: true,
        SupportedMasterMask: 1UL << (int)PartSelection.LtdcMasterId,
        PrivStateType: new CType("stm32h7_ltdc_priv_storage", LtdcHeader));

    // Self-tagged reference type ensures pointer-atomic updates and automatic invalidation on record 'with' clones.
    private sealed record SolvedPll3(Ltdc Owner, RgbPanel Panel, uint Pll3R, uint ActualPclkHz);

    private SolvedPll3? solvedPll3Override;

    public Ltdc(
        string name,
        LTDCPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, null, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    public LTDCPeripheral Instance { get; init; }
    public required RgbPanel Panel { get; init; }
    public required LtdcPins Pins { get; init; }
    public byte NvicPriority { get; init; } = 10;

    private PartSelection? BoundPart { get; init; }
    private Stm32H7ClockPlan? BoundClock { get; init; }

    public PartSelection Part => BoundPart ?? Instance.Part;
    public bool IsBound => BoundClock is not null;

    public override ushort Width => Panel?.Width ?? 0;
    public override ushort Height => Panel?.Height ?? 0;
    public override DisplayPixelFormat DefaultFormat => Panel?.DefaultFormat ?? DisplayPixelFormat.Rgb888;
    public override bool UsesHardwareScanout => true;
    public override ushort ResetPulseMs => Panel?.ResetPulseMs ?? 10;
    public override ushort ResetSettleMs => Panel?.ResetSettleMs ?? 120;
    public override byte PowerOnBlankFrames => Panel?.PowerOnBlankFrames ?? 2;
    public override byte MaxLayers { get; init; } = HardwareMaxLayers;

    public uint EffectivePll3R => ResolveEffectivePll3().Pll3R;

    public uint EffectivePixelClockHz
    {
        get
        {
            var (_, hz) = ResolveEffectivePll3();
            return hz > 0u ? hz : (Panel?.PclkTypHz ?? 0u);
        }
    }

    public override uint PixelClockHz => EffectivePixelClockHz;
    public override DriverRef Driver => DriverRef;

    public Stm32H7PixelClockConstraint PixelClockConstraint =>
        Panel is not null
            ? new($"{Name} ({Panel.Name})", Panel.PclkMinHz, Panel.PclkTypHz, Panel.PclkMaxHz)
            : new($"{Name} (<null>)", 0u, 0u, 0u);

    public void ApplySolvedPll3(uint pll3rDiv, uint actualPixelClockHz)
    {
        if (Panel is not null)
            solvedPll3Override = new SolvedPll3(this, Panel, pll3rDiv, actualPixelClockHz);
    }

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        var clone = (Ltdc)base.Bind(ctx);
        if (ctx.IsRemapOnly)
            return clone;

        var part = Stm32H7BindHelpers.BindPart(ctx, Source, Name);
        var clock = Stm32H7BindHelpers.BindClock(ctx, Source, Name);
        var bound = clone with { BoundPart = part, BoundClock = clock };
        bound.solvedPll3Override = null;
        return bound;
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    private (uint Pll3R, uint ActualPclkHz) ResolveEffectivePll3()
    {
        if (solvedPll3Override is { } s &&
            ReferenceEquals(s.Owner, this) &&
            ReferenceEquals(s.Panel, Panel))
        {
            return (s.Pll3R, s.ActualPclkHz);
        }

        if (BoundClock is null || Panel is null)
            return (0u, 0u);

        return TrySolveSingleBoard(BoundClock, Name, Panel);
    }

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            // 1. APB3 LTDC peripheral clock gate (LL_APB3_GRP1_PERIPH_LTDC / RCC_PERIPHCLK_LTDC)
            var clockCfg = new CStruct(
                Stm32H7Providers.Rcc.ConfigType,
                [
                    new CField("bus_group", new CIdent(Instance.BusGroupMacro, VariantHeader, Instance.BusGroupVal, CIntKind.U32)),
                    new CField("ll_bus_periph", new CIdent(Instance.BusPeriphMacro, LlBusHeader, Instance.BusPeriphVal, CIntKind.Hex32)),
                    new CField("hal_periph_clk", new CIdent(Instance.PeriphClkMacro, HalHeader, Instance.PeriphClkVal, CIntKind.Hex64))
                ]);
            yield return new ResourceUse(
                Stm32H7Providers.Rcc,
                clockCfg,
                [
                    new ResourceKey("clock", Instance.Name),
                    new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.BusPeriphVal:X}")
                ]);

            // 2. Packed parallel RGB pins (e.g. 28 AF14 cells = 112 B in DTB, VeryHigh speed)
            if (Pins is not null)
            {
                var bindings = Pins.GetSignalBindings();
                var pinSpecs = new List<CValue>(bindings.Count);
                var pinClaims = new List<ResourceKey>(bindings.Count);
                for (int i = 0; i < bindings.Count; i++)
                {
                    var (pin, sig) = bindings[i];
                    if (pin is null)
                        continue;
                    uint af = TryLookupAf(pin, sig);
                    pinSpecs.Add(Stm32H7Providers.BuildPinSpec(
                        pin,
                        alternate: af,
                        mode: Stm32H7GpioPinMode.AlternatePushPull,
                        pull: PinPull.None,
                        speed: PinSpeed.VeryHigh));
                    pinClaims.Add(new ResourceKey("pin", pin.GpioName));
                }

                if (pinSpecs.Count > 0)
                {
                    yield return new ResourceUse(
                        Stm32H7Providers.Gpio,
                        Stm32H7Providers.BuildGpioConfig(pinSpecs),
                        pinClaims);
                }
            }

            // 3. NVIC LTDC_IRQn (88) — line interrupt (LIF) & shadow reload done (RRIF)
            var irqCfg = new CStruct(
                Stm32H7Providers.Irq.ConfigType,
                [
                    new CField("irqn", new CIdent(Instance.IrqMacro, HalHeader, unchecked((ulong)(long)Instance.InterruptNumber), CIntKind.I32)),
                    new CField("priority", new CInt(NvicPriority, CIntKind.U8))
                ]);
            yield return new ResourceUse(
                Stm32H7Providers.Irq,
                irqCfg,
                [new ResourceKey("irq", $"IRQ:{Instance.InterruptNumber}")]);

            // 4. NVIC LTDC_ER_IRQn (89) — FIFO underrun (FUIF) & AXI transfer error (TERRIF)
            var erIrqCfg = new CStruct(
                Stm32H7Providers.Irq.ConfigType,
                [
                    new CField("irqn", new CIdent(Instance.ErrorIrqMacro, HalHeader, unchecked((ulong)(long)Instance.ErrorInterruptNumber), CIntKind.I32)),
                    new CField("priority", new CInt(NvicPriority, CIntKind.U8))
                ]);
            yield return new ResourceUse(
                Stm32H7Providers.Irq,
                erIrqCfg,
                [new ResourceKey("irq", $"IRQ:{Instance.ErrorInterruptNumber}")]);
        }
    }

    public override CValue HwConfig => new CStruct(
        Driver.ConfigType,
        [
            new CField("instance", new CIdent(Instance.InstanceMacro + "_BASE", HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
            new CField("dma_master_id", new CInt(Instance.DmaMasterId, CIntKind.U32)),
            new CField("pixel_clock_hz", new CInt(EffectivePixelClockHz, CIntKind.U32)),
            new CField("default_format", DisplayFamily.MapPixelFormat(Panel?.DefaultFormat ?? DisplayPixelFormat.Rgb888)),
            new CField("width", new CInt(Panel?.Width ?? 0, CIntKind.U16)),
            new CField("height", new CInt(Panel?.Height ?? 0, CIntKind.U16)),
            new CField("hsw", new CInt(Panel?.Hsw ?? 0, CIntKind.U16)),
            new CField("hbp", new CInt(Panel?.Hbp ?? 0, CIntKind.U16)),
            new CField("hfp", new CInt(Panel?.Hfp ?? 0, CIntKind.U16)),
            new CField("vsh", new CInt(Panel?.Vsh ?? 0, CIntKind.U16)),
            new CField("vbp", new CInt(Panel?.Vbp ?? 0, CIntKind.U16)),
            new CField("vfp", new CInt(Panel?.Vfp ?? 0, CIntKind.U16)),
            new CField("pll3r_div", new CInt(EffectivePll3R, CIntKind.U8)),
            new CField("hsync_polarity", new CInt((uint)(Panel?.HsyncPolarity ?? 0), CIntKind.U8)),
            new CField("vsync_polarity", new CInt((uint)(Panel?.VsyncPolarity ?? 0), CIntKind.U8)),
            new CField("de_polarity", new CInt((uint)(Panel?.DePolarity ?? 0), CIntKind.U8)),
            new CField("pclk_edge", new CInt((uint)(Panel?.PixelClockEdge ?? 0), CIntKind.U8)),
            new CField("max_layers", new CInt(MaxLayers, CIntKind.U8))
        ]);

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);

        var clk = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
        if (clk.PllSourceHz != plan.PllSourceHz)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"LTDC '{Name}' clock plan PLL source ({clk.PllSourceHz} Hz) conflicts with firmware PLL source ({plan.PllSourceHz} Hz).");
        }
    }

    internal static void ValidateAlsoSupportClock(
        Stm32H7FirmwareClockContext fwClock,
        SourceRef source,
        ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(fwClock);
        ArgumentNullException.ThrowIfNull(source);
        ArgumentNullException.ThrowIfNull(ctx);

        if (fwClock.HasZeroDivider ||
            fwClock.AllFirmwareDevices.Any(static d => d is IStm32H7Pll3PixelClockConsumer))
        {
            return;
        }

        if (!fwClock.Plan.UsesExplicitPll3Vco)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"Firmware.AlsoSupport includes {DriverRef.ConfigSymbol} without a mainboard LTDC device, which requires explicit Pll3M and Pll3N on Clock so derived boards share a fixed VCO3.");
            return;
        }

        if (fwClock.Plan.HasSharedPll3Consumer(out string lockReason) &&
            fwClock.Plan.Pll3R == 0u)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"Firmware.AlsoSupport includes {DriverRef.ConfigSymbol} without a mainboard LTDC device, but {lockReason} locks PLL3 and forbids runtime PLL3R reprogramming (OS_CONFIG_CONFLICT) while Pll3R=0. Set explicit Pll3R on mainboard Clock or move shared consumers off PLL3.");
        }
    }

    public override void Validate(ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(ctx);
        var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);

        base.Validate(ctx);

        if (MaxLayers > HardwareMaxLayers && MaxLayers <= DisplayFamily.MaxLayersAbi)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"LTDC '{Name}' MaxLayers ({MaxLayers}) exceeds STM32H7 hardware limit ({HardwareMaxLayers}).");
        }

        if (Panel is null)
        {
            ctx.Error(Source, "OSCFG_CONFIG_MISSING", $"LTDC '{Name}' requires a non-null RgbPanel.");
        }
        else
        {
            Panel.Validate(ctx, Source, Name);
        }

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"LTDC peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u || Instance.DmaMasterId == 0u ||
            Instance.InterruptNumber <= 0 || Instance.ErrorInterruptNumber <= 0)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"LTDC peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        ctx.Claim(new ResourceKey("ltdc", Instance.Name), Source, Name, "OSCFG_RESOURCE_CONFLICT");

        Stm32H7Providers.ValidateNvicPriority(ctx, Source, $"LTDC '{Name}' nvicPriority", NvicPriority);

        if (Panel is not null)
        {
            // STM32H7 RM0433/RM0468 LTDC timing & layer register bit-width limits
            if (Panel.Hsw > MaxHsw)
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"LTDC '{Name}' panel '{Panel.Name}' HSW ({Panel.Hsw}) exceeds 12-bit SSCR.HSW max ({MaxHsw}).");
            }
            if (Panel.Vsh > MaxVsh)
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"LTDC '{Name}' panel '{Panel.Name}' VSH ({Panel.Vsh}) exceeds 11-bit SSCR.VSH max ({MaxVsh}).");
            }

            if (Panel.Hsw >= 1 && Panel.Vsh >= 1)
            {
                uint ahbp = (uint)Panel.Hsw + Panel.Hbp - 1u;
                uint avbp = (uint)Panel.Vsh + Panel.Vbp - 1u;
                uint aaw = (uint)Panel.Hsw + Panel.Hbp + Panel.Width - 1u;
                uint aah = (uint)Panel.Vsh + Panel.Vbp + Panel.Height - 1u;
                uint totalW = (uint)Panel.Hsw + Panel.Hbp + Panel.Width + Panel.Hfp - 1u;
                uint totalH = (uint)Panel.Vsh + Panel.Vbp + Panel.Height + Panel.Vfp - 1u;

                if (ahbp > MaxHorizontalAccum || aaw > MaxHorizontalAccum || totalW > MaxHorizontalAccum)
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"LTDC '{Name}' panel '{Panel.Name}' horizontal timing (AHBP={ahbp}, AAW={aaw}, TOTALW={totalW}) exceeds 12-bit LTDC limit ({MaxHorizontalAccum}).");
                }
                if (avbp > MaxVerticalAccum || aah > MaxVerticalAccum || totalH > MaxVerticalAccum)
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"LTDC '{Name}' panel '{Panel.Name}' vertical timing (AVBP={avbp}, AAH={aah}, TOTALH={totalH}) exceeds 11-bit LTDC limit ({MaxVerticalAccum}).");
                }
            }

            if (Panel.Height > MaxCfbLines)
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"LTDC '{Name}' panel '{Panel.Name}' height ({Panel.Height}) exceeds 11-bit LxCFBLNR limit ({MaxCfbLines}).");
            }

            uint bpp = DisplayFamily.BytesPerPixel(Panel.DefaultFormat);
            if (bpp > 0u && Panel.Width > 0)
            {
                uint activeLineBytes = checked((uint)Panel.Width * bpp);
                uint cfbll = checked(activeLineBytes + 7u);
                uint cfbp = (activeLineBytes + (FbBurstAlignBytes - 1u)) & ~(FbBurstAlignBytes - 1u);

                if (cfbp > MaxCfbPitchBytes)
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"LTDC '{Name}' panel '{Panel.Name}' 64B-aligned CFBP pitch ({cfbp} bytes) exceeds 13-bit LxCFBLR.CFBP limit ({MaxCfbPitchBytes}).");
                }
                if (cfbll > MaxCfbLineLenBytes)
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"LTDC '{Name}' panel '{Panel.Name}' CFBLL ({cfbll} bytes = {Panel.Width}*{bpp} + 7) exceeds 13-bit LxCFBLR.CFBLL limit ({MaxCfbLineLenBytes}).");
                }
            }

            if (!Enum.IsDefined(Panel.HsyncPolarity) ||
                !Enum.IsDefined(Panel.VsyncPolarity) ||
                !Enum.IsDefined(Panel.DePolarity) ||
                !Enum.IsDefined(Panel.PixelClockEdge))
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"LTDC '{Name}' panel '{Panel.Name}' contains an invalid signal polarity or pixel clock edge enum value.");
            }
        }

        // Validate pin channel counts and AF mappings
        if (Pins is null)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT", $"LTDC '{Name}' requires non-null LtdcPins.");
        }
        else
        {
            if (Pins.BusFormat is null)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"LTDC '{Name}' RGB pin counts must be (8,8,8), (6,6,6), or (5,6,5) with non-null entries, got R={Pins.Red?.Count ?? 0}, G={Pins.Green?.Count ?? 0}, B={Pins.Blue?.Count ?? 0}.");
            }

            var seenPins = new HashSet<string>(StringComparer.Ordinal);
            foreach (var (pin, sig) in Pins.GetSignalBindings())
            {
                if (pin is null)
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"LTDC '{Name}' is missing required pin for signal '{sig}'.");
                    continue;
                }
                if (!ReferenceEquals(pin.Part, Part))
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"LTDC '{Name}' pin '{pin.Name}' ({sig}) belongs to '{pin.Part.Part}', expected '{Part.Part}'.");
                    continue;
                }
                if (!seenPins.Add(pin.GpioName))
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"LTDC '{Name}' reuses GPIO line '{pin.GpioName}' across multiple LTDC signals ({sig}).");
                }
                if (!pin.Signals.Contains(sig))
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"LTDC '{Name}' pin '{pin.Name}' does not support signal '{sig}' on {Part.Part} ({Part.Package}).");
                    continue;
                }

                try
                {
                    uint af = pin.AlternateFunction(sig);
                    if (af > 15u)
                    {
                        ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                            $"LTDC '{Name}' pin '{pin.Name}' ({sig}) resolved out-of-range GPIO AF{af} (expected 0..15).");
                    }
                }
                catch (InvalidDataException ex)
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
                }
            }
        }

        // Validate single-board PLL3 pixel clock solution (cross-board joint solve is additionally
        // enforced in Stm32H7ClockPlan.ValidateCompatibleFirmwareDevices / BuildFirmwareObject).
        if (clockPlan.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"LTDC '{Name}' cannot solve PLL3 pixel clock because the clock plan contains a zero divider.");
        }
        else if (Panel is not null && Panel.PclkMinHz > 0u && Panel.PclkTypHz >= Panel.PclkMinHz && Panel.PclkMaxHz >= Panel.PclkTypHz)
        {
            if (!clockPlan.TrySolvePll3ForNodeValidation(PixelClockConstraint, out _, out string pllErr))
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", pllErr);
            }
        }
    }

    private static (uint Pll3R, uint ActualPclkHz) TrySolveSingleBoard(
        Stm32H7ClockPlan clock,
        string name,
        RgbPanel panel)
    {
        if (clock is null || panel is null || clock.HasZeroDivider() ||
            panel.PclkMinHz == 0u || panel.PclkTypHz < panel.PclkMinHz || panel.PclkMaxHz < panel.PclkTypHz)
        {
            return (0u, 0u);
        }

        var constraint = new Stm32H7PixelClockConstraint($"{name} ({panel.Name})", panel.PclkMinHz, panel.PclkTypHz, panel.PclkMaxHz);
        if (clock.TrySolvePll3ForPixelClocks([constraint], out var sol, out _))
        {
            return (sol.PanelDividers[0].Pll3R, sol.PanelDividers[0].ActualPclkHz);
        }

        return (0u, 0u);
    }

    private static uint TryLookupAf(ChipPin pin, string signal)
    {
        try
        {
            return pin.AlternateFunction(signal);
        }
        catch (InvalidDataException)
        {
            // Explicit invalid sentinel (0u) so bad pins never masquerade as AF14
            // during standalone Resources inspection; Validate() flags OSCFG_PIN_CONFLICT.
            return 0u;
        }
    }

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        DisplayFamily.Support(DriverRef, maxDevices, extraConfigSymbols: null, file: file, member: member);
}
