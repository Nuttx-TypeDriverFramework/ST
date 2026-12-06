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

public sealed class Stm32H7LtdcPins
{
    private Stm32H7LtdcPins(
        Stm32H7LtdcBusFormat busFormat,
        IReadOnlyList<ChipPin> red,
        IReadOnlyList<ChipPin> green,
        IReadOnlyList<ChipPin> blue,
        ChipPin pclk,
        ChipPin hsync,
        ChipPin vsync,
        ChipPin den)
    {
        ArgumentNullException.ThrowIfNull(red);
        ArgumentNullException.ThrowIfNull(green);
        ArgumentNullException.ThrowIfNull(blue);
        ArgumentNullException.ThrowIfNull(pclk);
        ArgumentNullException.ThrowIfNull(hsync);
        ArgumentNullException.ThrowIfNull(vsync);
        ArgumentNullException.ThrowIfNull(den);

        BusFormat = busFormat;
        Red = red.ToArray();
        Green = green.ToArray();
        Blue = blue.ToArray();
        Pclk = pclk;
        Hsync = hsync;
        Vsync = vsync;
        Den = den;
    }

    public Stm32H7LtdcBusFormat BusFormat { get; }
    public IReadOnlyList<ChipPin> Red { get; }
    public IReadOnlyList<ChipPin> Green { get; }
    public IReadOnlyList<ChipPin> Blue { get; }
    public ChipPin Pclk { get; }
    public ChipPin Hsync { get; }
    public ChipPin Vsync { get; }
    public ChipPin Den { get; }

    public static Stm32H7LtdcPins Rgb888(
        IReadOnlyList<ChipPin> red,
        IReadOnlyList<ChipPin> green,
        IReadOnlyList<ChipPin> blue,
        ChipPin pclk,
        ChipPin hsync,
        ChipPin vsync,
        ChipPin den) =>
        new(Stm32H7LtdcBusFormat.Rgb888, red, green, blue, pclk, hsync, vsync, den);

    public static Stm32H7LtdcPins Rgb666(
        IReadOnlyList<ChipPin> red,
        IReadOnlyList<ChipPin> green,
        IReadOnlyList<ChipPin> blue,
        ChipPin pclk,
        ChipPin hsync,
        ChipPin vsync,
        ChipPin den) =>
        new(Stm32H7LtdcBusFormat.Rgb666, red, green, blue, pclk, hsync, vsync, den);

    public static Stm32H7LtdcPins Rgb565(
        IReadOnlyList<ChipPin> red,
        IReadOnlyList<ChipPin> green,
        IReadOnlyList<ChipPin> blue,
        ChipPin pclk,
        ChipPin hsync,
        ChipPin vsync,
        ChipPin den) =>
        new(Stm32H7LtdcBusFormat.Rgb565, red, green, blue, pclk, hsync, vsync, den);

    internal (int RedCount, int GreenCount, int BlueCount, int RedOffset, int GreenOffset, int BlueOffset) ExpectedLayout =>
        BusFormat switch
        {
            Stm32H7LtdcBusFormat.Rgb888 => (8, 8, 8, 0, 0, 0),
            Stm32H7LtdcBusFormat.Rgb666 => (6, 6, 6, 2, 2, 2),
            Stm32H7LtdcBusFormat.Rgb565 => (5, 6, 5, 3, 2, 3),
            _ => (0, 0, 0, 0, 0, 0)
        };

    internal IReadOnlyList<(ChipPin Pin, string Signal)> GetSignalBindings()
    {
        var (_, _, _, rOff, gOff, bOff) = ExpectedLayout;
        var list = new List<(ChipPin Pin, string Signal)>(4 + Red.Count + Green.Count + Blue.Count)
        {
            (Pclk, "LTDC_CLK"),
            (Hsync, "LTDC_HSYNC"),
            (Vsync, "LTDC_VSYNC"),
            (Den, "LTDC_DE")
        };

        for (int i = 0; i < Red.Count; i++)
        {
            if (Red[i] is { } r)
                list.Add((r, $"LTDC_R{rOff + i}"));
        }

        for (int i = 0; i < Green.Count; i++)
        {
            if (Green[i] is { } g)
                list.Add((g, $"LTDC_G{gOff + i}"));
        }

        for (int i = 0; i < Blue.Count; i++)
        {
            if (Blue[i] is { } b)
                list.Add((b, $"LTDC_B{bOff + i}"));
        }

        return list;
    }
}

public sealed class Stm32H7LtdcNode : DisplayNodeBase, IStm32H7Pll3PixelClockConsumer, IStm32H7ClockConsumer
{
    public const uint MaxHsw = 4096u;
    public const uint MaxVsh = 2048u;
    public const uint MaxHorizontalAccum = 4095u;
    public const uint MaxVerticalAccum = 2047u;
    public const uint MaxCfbPitchBytes = 8191u;
    public const uint MaxCfbLineLenBytes = 8191u;
    public const uint MaxCfbLines = 2047u;
    public const uint FbBurstAlignBytes = 64u;
    public const byte MinNvicPriority = 8;
    public const byte MaxNvicPriority = 15;

    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string LtdcHeader = "<arch/chip/stm32h7_ltdc.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CStruct LtdcDriverConfigSchema = new(
        new CType("stm32h7_ltdc_driver_config_t", LtdcHeader),
        [
            new CField("instance", new CIdent("LTDC_BASE", HalHeader, 0x50001000UL, CIntKind.UIntPtr)),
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
            new CField("pclk_edge", new CInt(1UL, CIntKind.U8))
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

    private uint effectivePll3rDiv;
    private uint effectivePixelClockHz;

    public PartSelection Part { get; }
    public Stm32H7ClockPlanAdapter Clock { get; }
    public LTDCPeripheral Instance { get; }
    public RgbPanel Panel { get; }
    public Stm32H7LtdcPins Pins { get; }
    public byte NvicPriority { get; }

    public uint EffectivePll3R => effectivePll3rDiv;
    public uint EffectivePixelClockHz => effectivePixelClockHz > 0u ? effectivePixelClockHz : Panel.PclkTypHz;
    public override uint PixelClockHz => EffectivePixelClockHz;

    public Stm32H7LtdcNode(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clock,
        LTDCPeripheral instance,
        RgbPanel panel,
        Stm32H7LtdcPins pins,
        DisplayBacklight? backlight = null,
        IGpioNode? resetPin = null,
        uint defaultBrightnessPpm = DisplayFamily.DefaultBrightnessPpm,
        uint defaultBackgroundRgb888 = 0x000000u,
        byte nvicPriority = 10,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(
            name: name,
            parent: null,
            width: (panel ?? throw new ArgumentNullException(nameof(panel))).Width,
            height: panel.Height,
            pixelClockHz: panel.PclkTypHz,
            defaultFormat: panel.DefaultFormat,
            usesHardwareScanout: true,
            backlight: backlight,
            resetGpio: resetPin,
            defaultBrightnessPpm: defaultBrightnessPpm,
            defaultBackgroundRgb888: defaultBackgroundRgb888,
            resetPulseMs: panel.ResetPulseMs,
            resetSettleMs: panel.ResetSettleMs,
            powerOnBlankFrames: panel.PowerOnBlankFrames,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember)
    {
        ArgumentNullException.ThrowIfNull(part);
        ArgumentNullException.ThrowIfNull(clock);
        ArgumentNullException.ThrowIfNull(instance);
        ArgumentNullException.ThrowIfNull(pins);

        Part = part;
        Clock = clock;
        Instance = instance;
        Panel = panel;
        Pins = pins;
        NvicPriority = nvicPriority;
        (effectivePll3rDiv, effectivePixelClockHz) = TrySolveSingleBoard(clock, name, panel);
    }

    public override DriverRef Driver => DriverRef;

    public Stm32H7PixelClockConstraint PixelClockConstraint =>
        new($"{Name} ({Panel.Name})", Panel.PclkMinHz, Panel.PclkTypHz, Panel.PclkMaxHz);

    public void ApplySolvedPll3(uint pll3rDiv, uint actualPixelClockHz)
    {
        effectivePll3rDiv = pll3rDiv;
        effectivePixelClockHz = actualPixelClockHz;
    }

    /// <summary>
    /// 1-line derived-board panel override reusing the same board connector pins without
    /// repeating the 28-pin LTDC wiring table.
    /// </summary>
    public Stm32H7LtdcNode WithPanel(
        RgbPanel panel,
        IGpioNode? reset = null,
        DisplayBacklight? backlight = null,
        uint? defaultBrightnessPpm = null,
        uint? defaultBackgroundRgb888 = null,
        byte? nvicPriority = null,
        bool clearReset = false,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
    {
        ArgumentNullException.ThrowIfNull(panel);

        return new Stm32H7LtdcNode(
            name: Name,
            part: Part,
            clock: Clock,
            instance: Instance,
            panel: panel,
            pins: Pins,
            backlight: backlight ?? Backlight,
            resetPin: clearReset ? null : (reset ?? ResetGpio),
            defaultBrightnessPpm: defaultBrightnessPpm ?? DefaultBrightnessPpm,
            defaultBackgroundRgb888: defaultBackgroundRgb888 ?? DefaultBackgroundRgb888,
            nvicPriority: nvicPriority ?? NvicPriority,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);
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
                    new CField("ll_bus_periph", new CIdent(Instance.BusPeriphMacro, LlBusHeader, Instance.BusPeriphVal, CIntKind.U32)),
                    new CField("hal_periph_clk", new CIdent(Instance.PeriphClkMacro, HalHeader, Instance.PeriphClkVal, CIntKind.U64))
                ]);
            yield return new ResourceUse(
                Stm32H7Providers.Rcc,
                clockCfg,
                [
                    new ResourceKey("clock", Instance.Name),
                    new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.BusPeriphVal:X}")
                ]);

            // 2. Packed parallel RGB pins (e.g. 28 AF14 cells = 112 B in DTB, VeryHigh speed)
            var bindings = Pins.GetSignalBindings();
            var pinSpecs = new CValue[bindings.Count];
            var pinClaims = new ResourceKey[bindings.Count];
            for (int i = 0; i < bindings.Count; i++)
            {
                var (pin, sig) = bindings[i];
                uint af = TryLookupAf(pin, sig);
                pinSpecs[i] = Stm32H7Providers.BuildPinSpec(
                    pin,
                    alternate: af,
                    mode: Stm32H7GpioPinMode.AlternatePushPull,
                    pullKind: 0, // GPIO_NOPULL
                    speedKind: 3 // GPIO_SPEED_FREQ_VERY_HIGH
                );
                pinClaims[i] = new ResourceKey("pin", pin.GpioName);
            }

            yield return new ResourceUse(
                Stm32H7Providers.Gpio,
                Stm32H7Providers.BuildGpioConfig(pinSpecs),
                pinClaims);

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
            new CField("default_format", DisplayFamily.MapPixelFormat(Panel.DefaultFormat)),
            new CField("width", new CInt(Panel.Width, CIntKind.U16)),
            new CField("height", new CInt(Panel.Height, CIntKind.U16)),
            new CField("hsw", new CInt(Panel.Hsw, CIntKind.U16)),
            new CField("hbp", new CInt(Panel.Hbp, CIntKind.U16)),
            new CField("hfp", new CInt(Panel.Hfp, CIntKind.U16)),
            new CField("vsh", new CInt(Panel.Vsh, CIntKind.U16)),
            new CField("vbp", new CInt(Panel.Vbp, CIntKind.U16)),
            new CField("vfp", new CInt(Panel.Vfp, CIntKind.U16)),
            new CField("pll3r_div", new CInt(EffectivePll3R, CIntKind.U8)),
            new CField("hsync_polarity", new CInt((uint)Panel.HsyncPolarity, CIntKind.U8)),
            new CField("vsync_polarity", new CInt((uint)Panel.VsyncPolarity, CIntKind.U8)),
            new CField("de_polarity", new CInt((uint)Panel.DePolarity, CIntKind.U8)),
            new CField("pclk_edge", new CInt((uint)Panel.PixelClockEdge, CIntKind.U8))
        ]);

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);

        if (Clock.Plan.PllSourceHz != plan.PllSourceHz)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"LTDC '{Name}' clock plan PLL source ({Clock.Plan.PllSourceHz} Hz) conflicts with firmware PLL source ({plan.PllSourceHz} Hz).");
        }
    }

    public override void Validate(ValidationContext ctx)
    {
        base.Validate(ctx);
        Panel.Validate(ctx, Source, Name);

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

        if (NvicPriority is < MinNvicPriority or > MaxNvicPriority)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"LTDC '{Name}' nvicPriority ({NvicPriority}) must be within [{MinNvicPriority}..{MaxNvicPriority}].");
        }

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

        // Validate pin channel counts and AF mappings
        var (expR, expG, expB, _, _, _) = Pins.ExpectedLayout;
        if (expR == 0 || Pins.Red.Count != expR || Pins.Green.Count != expG || Pins.Blue.Count != expB)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"LTDC '{Name}' ({Pins.BusFormat}) requires R={expR}, G={expG}, B={expB} pins, got R={Pins.Red.Count}, G={Pins.Green.Count}, B={Pins.Blue.Count}.");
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
                if (af is not (9u or 13u or 14u))
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"LTDC '{Name}' pin '{pin.Name}' ({sig}) resolved unexpected AF{af}; expected LTDC AF14 (or alternate AF9/AF13).");
                }
            }
            catch (InvalidDataException ex)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT", Stm32H7ClockPlanAdapter.StripOscfgPrefix(ex.Message));
            }
        }

        // Validate single-board PLL3 pixel clock solution (cross-board joint solve is additionally
        // enforced in Stm32H7ClockPlanAdapter.ValidateCompatibleFirmwareDevices / BuildFirmwareObject).
        if (Clock.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"LTDC '{Name}' cannot solve PLL3 pixel clock because the clock plan contains a zero divider.");
        }
        else if (Panel.PclkMinHz > 0u && Panel.PclkTypHz >= Panel.PclkMinHz && Panel.PclkMaxHz >= Panel.PclkTypHz)
        {
            if (!Clock.TrySolvePll3ForPixelClocks([PixelClockConstraint], out _, out string pllErr))
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", pllErr);
            }
        }
    }

    private static (uint Pll3R, uint ActualPclkHz) TrySolveSingleBoard(
        Stm32H7ClockPlanAdapter clock,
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
}

public static class Stm32H7Ltdc
{
    public static Stm32H7LtdcNode Create(
        string name,
        PartSelection chip,
        Stm32H7ClockPlanAdapter clock,
        LTDCPeripheral instance,
        RgbPanel panel,
        Stm32H7LtdcPins pins,
        DisplayBacklight? backlight = null,
        IGpioNode? resetPin = null,
        uint defaultBrightnessPpm = DisplayFamily.DefaultBrightnessPpm,
        uint defaultBackgroundRgb888 = 0x000000u,
        byte nvicPriority = 10,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            name: name,
            part: chip,
            clock: clock,
            instance: instance,
            panel: panel,
            pins: pins,
            backlight: backlight,
            resetPin: resetPin,
            defaultBrightnessPpm: defaultBrightnessPpm,
            defaultBackgroundRgb888: defaultBackgroundRgb888,
            nvicPriority: nvicPriority,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);

    public static Stm32H7LtdcNode Create(
        string name,
        PartSelection chip,
        Stm32H7ClockPlan clock,
        LTDCPeripheral instance,
        RgbPanel panel,
        Stm32H7LtdcPins pins,
        DisplayBacklight? backlight = null,
        IGpioNode? resetPin = null,
        uint defaultBrightnessPpm = DisplayFamily.DefaultBrightnessPpm,
        uint defaultBackgroundRgb888 = 0x000000u,
        byte nvicPriority = 10,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            name: name,
            part: chip,
            clock: Stm32H7Clock.From(clock, callerFile, callerMember),
            instance: instance,
            panel: panel,
            pins: pins,
            backlight: backlight,
            resetPin: resetPin,
            defaultBrightnessPpm: defaultBrightnessPpm,
            defaultBackgroundRgb888: defaultBackgroundRgb888,
            nvicPriority: nvicPriority,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);
}
