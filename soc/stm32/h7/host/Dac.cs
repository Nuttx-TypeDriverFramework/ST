using System.Globalization;
using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public sealed record DacVref
{
    public uint Millivolts { get; }

    private DacVref(uint millivolts)
    {
        Millivolts = millivolts;
    }

    /// <summary>
    /// External VREF+ reference voltage in millivolts (1600..3600 mV on STM32H7).
    /// </summary>
    public static DacVref External(uint millivolts) => new(millivolts);
}

public sealed record DacTrigger
{
    public Tim Tim { get; }

    private DacTrigger(Tim tim)
    {
        Tim = tim ?? throw new ArgumentNullException(nameof(tim));
    }

    public static DacTrigger TimTrgo(Tim tim) => new(tim);
}

public sealed record DacChannelSpec
{
    private DacChannelSpec(
        DacOutputMode outputMode,
        ChipPin? pin,
        byte? explicitChannel,
        ushort shSampleTime,
        ushort shHoldTime,
        byte shRefreshTime)
    {
        OutputMode = outputMode;
        Pin = pin;
        ExplicitChannel = explicitChannel;
        ShSampleTime = shSampleTime;
        ShHoldTime = shHoldTime;
        ShRefreshTime = shRefreshTime;
    }

    public DacOutputMode OutputMode { get; }
    public ChipPin? Pin { get; }
    public byte? ExplicitChannel { get; }
    public ushort ShSampleTime { get; }
    public ushort ShHoldTime { get; }
    public byte ShRefreshTime { get; }

    public bool UsesExternalPin =>
        OutputMode is DacOutputMode.Buffered or DacOutputMode.Unbuffered;

    public static DacChannelSpec Buffered(ChipPin pin)
    {
        ArgumentNullException.ThrowIfNull(pin);
        return new(DacOutputMode.Buffered, pin, null, 0, 0, 0);
    }

    public static DacChannelSpec Unbuffered(ChipPin pin)
    {
        ArgumentNullException.ThrowIfNull(pin);
        return new(DacOutputMode.Unbuffered, pin, null, 0, 0, 0);
    }

    public static DacChannelSpec InternalOnly(byte channel) =>
        new(DacOutputMode.InternalOnly, null, channel, 0, 0, 0);

    public static DacChannelSpec InternalSampleHold(
        byte channel,
        ushort sampleTime = 16,
        ushort holdTime = 16,
        byte refreshTime = 16) =>
        new(DacOutputMode.InternalSampleHold, null, channel, sampleTime, holdTime, refreshTime);
}

public sealed record Dac : DacNodeBase, IBindableDeviceNode, IStm32H7ClockConsumer
{
    public const uint MinVrefMv = 1_600u;
    public const uint MaxVrefMv = 3_600u;
    public const uint MaxBufferedSampleHz = 1_000_000u;
    public const uint MaxUnbufferedSampleHz = 2_000_000u;
    public const uint MaxDmaStreamSamples = 65_535u;
    public const byte MinNvicPriority = Stm32H7Providers.MinNvicPriority;
    public const byte MaxNvicPriority = Stm32H7Providers.MaxNvicPriority;
    public const byte DefaultNvicPriority = 10;

    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string DacHeader = "<arch/chip/stm32h7_dac.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CType ChannelHwType = new("stm32h7_dac_hw_channel", DacHeader);

    private static readonly CStruct ChannelHwSchema = new(
        ChannelHwType,
        [
            new CField("hal_channel",     new CInt(0UL, CIntKind.U32)),
            new CField("sh_sample_time",  new CInt(0UL, CIntKind.U16)),
            new CField("sh_hold_time",    new CInt(0UL, CIntKind.U16)),
            new CField("sh_refresh_time", new CInt(0UL, CIntKind.U8)),
            new CField("output_mode",     new CInt(0UL, CIntKind.U8))
        ]);

    private static readonly CStruct DacDriverConfigSchema = new(
        new CType("stm32h7_dac_driver_config_t", DacHeader),
        [
            new CField("instance",      new CInt(0UL, CIntKind.UIntPtr)),
            new CField("trigger_tim",   new CRefNode(null!)),
            new CField("channels",      new CArray(ChannelHwType, [ChannelHwSchema, ChannelHwSchema], CountField: "channel_count")),
            new CField("channel_count", new CInt(1UL, CIntKind.U32)),
            new CField("tim_trigger",   new CInt(0UL, CIntKind.Hex32)),
            new CField("has_dma",       new CBool(false))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_dac_driver",
        Compatible: "st,stm32h7-dac",
        Header: DacHeader,
        ConfigSymbol: "STM32H7_DAC",
        Family: DacFamily.Ref,
        ConfigSchema: DacDriverConfigSchema,
        SupportsPoll: true,
        SupportsIrq: false,
        SupportsDma: true,
        SupportedMasterMask: (1UL << (int)PartSelection.Dma1MasterId) |
                             (1UL << (int)PartSelection.Dma2MasterId),
        PrivStateType: new CType("stm32h7_dac_priv_storage", DacHeader));

    public Dac(
        string name,
        DACPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, null, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    public DACPeripheral Instance { get; init; }
    public required IReadOnlyList<DacChannelSpec> Channels { get; init; }
    public DacVref Vref { get; init; } = DacVref.External(3300);
    public DacTrigger? Trigger { get; init; }
    public ChipDmaStream? Dma { get; init; }
    public Stm32H7DmaPriority DmaPriority { get; init; } = Stm32H7DmaPriority.High;
    public byte IrqPriority { get; init; } = DefaultNvicPriority;

    private PartSelection? BoundPart { get; init; }
    private Stm32H7ClockPlan? BoundClock { get; init; }

    public PartSelection Part => BoundPart ?? Instance.Part;
    public bool IsBound => BoundClock is not null;

    public override DriverRef Driver => DriverRef;

    public override byte ResolutionBits => 12;
    public override uint FullScaleCode => 4095u;
    public override uint VrefMv => Vref?.Millivolts ?? 3300u;
    public override byte ChannelCount => (byte)Math.Clamp(Channels?.Count ?? 0, 0, 255);

    public override bool HasDmaStream => Trigger is not null && Dma is not null;

    public override uint StreamSampleHz =>
        HasDmaStream && Trigger?.Tim is { } tim
            ? Stm32H7AdcHelpers.ComputeTimerActualHz(tim)
            : 0u;

    public override uint MaxStreamSamples =>
        HasDmaStream ? MaxDmaStreamSamples : 0u;

    public override byte StreamChannelMask =>
        HasDmaStream ? (byte)0x01 : (byte)0x00;

    public override byte DmaMasterId =>
        HasDmaStream && Dma is not null ? (byte)Dma.Controller.MasterId : (byte)0;

    public override IReadOnlyList<DacOutputMode> ChannelOutputModes =>
        Channels is null
            ? []
            : Channels.Select(static c => c?.OutputMode ?? DacOutputMode.Buffered).ToArray();

    public override DacCaps Caps
    {
        get
        {
            DacCaps caps = DacCaps.Readback;
            if (ChannelCount == 2)
                caps |= DacCaps.DualSync;

            if (HasAnyBufferedChannel())
                caps |= DacCaps.SelfCalibrate;

            if (HasDmaStream)
            {
                caps |= DacCaps.DmaStream | DacCaps.UnderrunDetect;
                if (ChannelCount == 2)
                    caps |= DacCaps.DualStream;
            }

            return caps;
        }
    }

    IEnumerable<IDeviceNode> IBindableDeviceNode.DeclaredReferences =>
        Trigger?.Tim is { } t ? [t] : [];

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        var clone = (Dac)base.Bind(ctx);
        var remappedTrigger = Trigger is not null
            ? DacTrigger.TimTrgo(ctx.Resolve(Trigger.Tim))
            : null;

        if (ctx.IsRemapOnly)
            return clone with { Trigger = remappedTrigger };

        var part = Stm32H7BindHelpers.BindPart(ctx, Source, Name);
        var clock = Stm32H7BindHelpers.BindClock(ctx, Source, Name);
        return clone with { BoundPart = part, BoundClock = clock, Trigger = remappedTrigger };
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            // 1. APB1 DAC12 peripheral clock gate (fixed PCLK1 bus clock, hal_periph_clk = 0UL)
            var clockCfg = new CStruct(
                Stm32H7Providers.Rcc.ConfigType,
                [
                    new CField("bus_group", new CIdent(Instance.BusGroupMacro, VariantHeader, Instance.BusGroupVal, CIntKind.U32)),
                    new CField("ll_bus_periph", new CIdent(Instance.BusPeriphMacro, LlBusHeader, Instance.BusPeriphVal, CIntKind.Hex32)),
                    new CField("hal_periph_clk", new CInt(0UL, CIntKind.U64))
                ]);
            yield return new ResourceUse(
                Stm32H7Providers.Rcc,
                clockCfg,
                [
                    new ResourceKey("clock", Instance.Name),
                    new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.BusPeriphVal:X}")
                ]);

            // 2. Analog output pins (only for Buffered / Unbuffered external channels)
            if (BuildAnalogPinsResource() is { } pinRes)
                yield return pinRes;

            // 3. DMA1/2 stream + TIM6_DAC_IRQn underrun IRQ (only when DMA streaming is enabled)
            if (HasDmaStream && Dma is not null)
            {
                byte firstCh = ResolveFirstPhysicalChannel();
                string reqMacro = firstCh == 2 ? Instance.Ch2DmaRequestMacro : Instance.Ch1DmaRequestMacro;
                int reqNum = firstCh == 2 ? Instance.Ch2DmaRequest : Instance.Ch1DmaRequest;

                var route = Stm32H7Providers.BuildDmaRoute(
                    Dma,
                    reqMacro,
                    reqNum,
                    DmaPriority,
                    IrqPriority);
                yield return new ResourceUse(
                    Stm32H7Providers.Dma,
                    route,
                    [
                        new ResourceKey("dma-stream", $"{Dma.Controller.Name}.{(Dma.IsBdma ? "CH" : "S")}{Dma.Number}"),
                        new ResourceKey("irq", $"IRQ:{Dma.InterruptNumber}")
                    ]);

                var irqCfg = new CStruct(
                    Stm32H7Providers.Irq.ConfigType,
                    [
                        new CField("irqn", new CIdent(Instance.IrqMacro, HalHeader, unchecked((ulong)(long)Instance.InterruptNumber), CIntKind.I32)),
                        new CField("priority", new CInt(IrqPriority, CIntKind.U8))
                    ]);
                yield return new ResourceUse(
                    Stm32H7Providers.Irq,
                    irqCfg,
                    [new ResourceKey("irq", $"IRQ:{Instance.InterruptNumber}")]);
            }
        }
    }

    public override CValue HwConfig
    {
        get
        {
            int count = Channels?.Count ?? 0;
            var items = new CValue[count];
            for (int i = 0; i < count; i++)
            {
                var spec = Channels![i];
                if (spec is null)
                {
                    items[i] = ChannelHwSchema;
                    continue;
                }

                byte chNum = TryResolveChannelNumber(spec, out byte resolved, out _) ? resolved : (byte)1;
                string halChMacro = chNum == 2 ? "DAC_CHANNEL_2" : "DAC_CHANNEL_1";
                ulong halChVal = chNum == 2 ? 0x00000010UL : 0x00000000UL;

                items[i] = new CStruct(
                    ChannelHwType,
                    [
                        new CField("hal_channel",     new CIdent(halChMacro, HalHeader, halChVal, CIntKind.U32)),
                        new CField("sh_sample_time",  new CInt(spec.ShSampleTime, CIntKind.U16)),
                        new CField("sh_hold_time",    new CInt(spec.ShHoldTime, CIntKind.U16)),
                        new CField("sh_refresh_time", new CInt(spec.ShRefreshTime, CIntKind.U8)),
                        new CField("output_mode",     new CInt((byte)spec.OutputMode, CIntKind.U8))
                    ]);
            }

            CValue timTriggerVal = new CInt(0UL, CIntKind.Hex32);
            if (HasDmaStream &&
                Trigger?.Tim?.Instance?.Name is { Length: > 0 } timInstName &&
                Part.LineProfile.Dac1TimTrgoTriggers.TryGetValue(timInstName, out var trig))
            {
                timTriggerVal = new CIdent(trig.Macro, HalHeader, trig.Value, CIntKind.Hex32);
            }

            return new CStruct(
                Driver.ConfigType,
                [
                    new CField("instance",      new CIdent(Instance.RegisterBaseMacro, HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
                    new CField("trigger_tim",   HasDmaStream && Trigger?.Tim is { } t ? new CRefNode(t) : CNull.Value),
                    new CField("channels",      new CArray(ChannelHwType, items, CountField: "channel_count")),
                    new CField("channel_count", new CInt((ulong)count, CIntKind.U32)),
                    new CField("tim_trigger",   timTriggerVal),
                    new CField("has_dma",       new CBool(HasDmaStream))
                ]);
        }
    }

    public override void Validate(ValidationContext ctx)
    {
        base.Validate(ctx);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"DAC peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u ||
            Instance.InterruptNumber < 0 ||
            string.IsNullOrWhiteSpace(Instance.RegisterBaseMacro) ||
            string.IsNullOrWhiteSpace(Instance.BusGroupMacro) ||
            string.IsNullOrWhiteSpace(Instance.BusPeriphMacro) ||
            string.IsNullOrWhiteSpace(Instance.IrqMacro) ||
            string.IsNullOrWhiteSpace(Instance.Ch1DmaRequestMacro) ||
            string.IsNullOrWhiteSpace(Instance.Ch2DmaRequestMacro))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"DAC peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        ctx.Claim(new ResourceKey("dac", Instance.Name), Source, Name, "OSCFG_RESOURCE_CONFLICT");

        if (Vref is null || Vref.Millivolts is < MinVrefMv or > MaxVrefMv)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"DAC '{Name}' Vref ({Vref?.Millivolts ?? 0} mV) must be within [{MinVrefMv}..{MaxVrefMv}] mV.");
        }

        if (Channels is null || Channels.Count is 0 or > 2)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"DAC '{Name}' must declare 1 or 2 channels (got {Channels?.Count ?? 0}).");
        }
        else
        {
            var resolvedChannels = new List<byte>(Channels.Count);
            var seenChannels = new HashSet<byte>();

            for (int i = 0; i < Channels.Count; i++)
            {
                var spec = Channels[i];
                if (spec is null)
                {
                    ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                        $"DAC '{Name}' Channels[{i}] must not be null.");
                    continue;
                }

                if (spec.OutputMode == DacOutputMode.InternalSampleHold &&
                    (spec.ShSampleTime > 1023 || spec.ShHoldTime > 1023))
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"DAC '{Name}' Channels[{i}] sample-and-hold timing (sample={spec.ShSampleTime}, hold={spec.ShHoldTime}) must be <= 1023.");
                }

                if (spec.Pin is not null && !ReferenceEquals(spec.Pin.Part, Part))
                {
                    ctx.Error(Source, "OSCFG_TOPOLOGY",
                        $"DAC '{Name}' Channels[{i}] pin '{spec.Pin.Name}' belongs to '{spec.Pin.Part.Part}', expected '{Part.Part}'.");
                }

                if (!TryResolveChannelNumber(spec, out byte chNum, out string? err))
                {
                    string cat = spec.UsesExternalPin ? "OSCFG_PIN_CONFLICT" : "OSCFG_VALUE_RANGE";
                    ctx.Error(Source, cat, $"DAC '{Name}' Channels[{i}]: {err}");
                    continue;
                }

                if (!seenChannels.Add(chNum))
                {
                    ctx.Error(Source, "OSCFG_TOPOLOGY",
                        $"DAC '{Name}' declares duplicate physical channel CH{chNum}.");
                }

                resolvedChannels.Add(chNum);
            }

            if (Channels.Count == 2 &&
                resolvedChannels.Count == 2 &&
                (resolvedChannels[0] != 1 || resolvedChannels[1] != 2))
            {
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"DAC '{Name}' dual-channel configuration must order channels as [CH1, CH2] (got [CH{resolvedChannels[0]}, CH{resolvedChannels[1]}]).");
            }
        }

        if ((Trigger is null) != (Dma is null))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"DAC '{Name}' Trigger and Dma must either both be specified (DMA streaming) or both omitted (single-shot).");
        }

        if (HasDmaStream && Trigger is not null && Dma is not null)
        {
            if (!ReferenceEquals(Dma.Controller.Part, Part))
            {
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"DAC '{Name}' DMA stream '{Dma.Controller.Name}.S{Dma.Number}' belongs to '{Dma.Controller.Part.Part}', expected '{Part.Part}'.");
            }

            if (!ReferenceEquals(Trigger.Tim.Part, Part))
            {
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"DAC '{Name}' trigger timer '{Trigger.Tim.Name}' belongs to '{Trigger.Tim.Part.Part}', expected '{Part.Part}'.");
            }

            if (Dma.IsBdma)
            {
                ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                    $"DAC '{Name}' ({Instance.Name}) resides in D2 APB1 domain and requires DMA1 or DMA2 (BDMA is not supported).");
            }

            Stm32H7Providers.ValidateNvicPriority(ctx, Source, $"DAC '{Name}' IrqPriority", IrqPriority);

            if (!Trigger.Tim.TrgoUpdate)
            {
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"DAC '{Name}' trigger timer '{Trigger.Tim.Name}' must be created with Tim.Trigger(...) (TRGO Update mode).");
            }

            ctx.Claim(
                new ResourceKey("tim-trgo", Trigger.Tim.Name),
                Source,
                Name,
                "OSCFG_RESOURCE_CONFLICT");

            if (!Part.LineProfile.Dac1TimTrgoTriggers.ContainsKey(Trigger.Tim.Instance.Name))
            {
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"DAC '{Name}' trigger timer '{Trigger.Tim.Instance.Name}' is not a valid {Instance.Name} TRGO trigger source on '{Part.LineProfile.LineName}'.");
            }

            uint maxAllowedHz = HasAnyBufferedChannel() ? MaxBufferedSampleHz : MaxUnbufferedSampleHz;
            uint sampleHz = StreamSampleHz;
            if (sampleHz > maxAllowedHz)
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    string.Create(
                        CultureInfo.InvariantCulture,
                        $"DAC '{Name}' sample rate ({sampleHz} Hz) exceeds STM32H7 maximum ({maxAllowedHz} Hz for {(HasAnyBufferedChannel() ? "buffered" : "unbuffered/internal")} output)."));
            }

            if (BoundClock is not null)
            {
                ValidateAgainstClockPlan(BoundClock, ctx);
            }
        }
        else if (BoundClock is not null)
        {
            ValidateAgainstClockPlan(BoundClock, ctx);
        }
    }

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);

        if (plan.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"DAC '{Name}' cannot verify PCLK1 because the clock plan contains a zero divider.");
            return;
        }

        uint pclk1Hz = plan.Pclk1Hz;
        if (pclk1Hz == 0u)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"DAC '{Name}' requires non-zero APB1 PCLK1 frequency.");
            return;
        }

        if (HasDmaStream)
        {
            uint sampleHz = StreamSampleHz;
            uint maxPclkRate = pclk1Hz / 4u;
            if (sampleHz > maxPclkRate)
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    string.Create(
                        CultureInfo.InvariantCulture,
                        $"DAC '{Name}' sample rate ({sampleHz} Hz) exceeds PCLK1 / 4 ({maxPclkRate} Hz at PCLK1 = {pclk1Hz} Hz)."));
            }
        }
    }

    public static void ValidateAlsoSupportClock(
        Stm32H7FirmwareClockContext fwClock,
        SourceRef source,
        ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(fwClock);
        ArgumentNullException.ThrowIfNull(ctx);

        if (fwClock.Plan.Pclk1Hz == 0u)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                "STM32H7 DAC AlsoSupport requires non-zero APB1 PCLK1 frequency.");
        }
    }

    public static DriverSupport Support(
        uint maxDevices = 1,
        bool withDma = false,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        DacFamily.Support(
            DriverRef,
            maxDevices,
            withDma,
            extraConfigSymbols: withDma ? ["STM32H7_TIM"] : null,
            file: file,
            member: member);

    private bool HasAnyBufferedChannel()
    {
        if (Channels is null)
            return false;

        foreach (var ch in Channels)
        {
            if (ch is not null && ch.OutputMode == DacOutputMode.Buffered)
                return true;
        }

        return false;
    }

    private byte ResolveFirstPhysicalChannel()
    {
        if (Channels is { Count: > 0 } &&
            Channels[0] is not null &&
            TryResolveChannelNumber(Channels[0], out byte ch, out _))
        {
            return ch;
        }

        return 1;
    }

    private bool TryResolveChannelNumber(DacChannelSpec spec, out byte channelNumber, out string? error)
    {
        if (spec.UsesExternalPin)
        {
            if (spec.Pin is null)
            {
                channelNumber = 0;
                error = "external output mode requires a non-null ChipPin.";
                return false;
            }

            string out1 = $"{Instance.Name}_OUT1";
            string out2 = $"{Instance.Name}_OUT2";
            foreach (string sig in spec.Pin.Signals)
            {
                if (string.Equals(sig, out1, StringComparison.Ordinal))
                {
                    channelNumber = 1;
                    error = null;
                    return true;
                }
                if (string.Equals(sig, out2, StringComparison.Ordinal))
                {
                    channelNumber = 2;
                    error = null;
                    return true;
                }
            }

            channelNumber = 0;
            error = $"pin '{spec.Pin.Name}' does not carry '{out1}' or '{out2}' on '{Part.Part}'.";
            return false;
        }

        if (spec.ExplicitChannel is 1 or 2)
        {
            channelNumber = spec.ExplicitChannel.Value;
            error = null;
            return true;
        }

        channelNumber = 0;
        error = $"internal channel number ({spec.ExplicitChannel?.ToString(CultureInfo.InvariantCulture) ?? "null"}) must be 1 or 2.";
        return false;
    }

    private ResourceUse? BuildAnalogPinsResource()
    {
        if (Channels is null)
            return null;

        var pinSpecs = new List<CValue>();
        var claims = new List<ResourceKey>();
        var seen = new HashSet<string>(StringComparer.Ordinal);

        foreach (var spec in Channels)
        {
            if (spec is null || !spec.UsesExternalPin || spec.Pin is null)
                continue;
            if (!seen.Add(spec.Pin.GpioName))
                continue;

            pinSpecs.Add(Stm32H7Providers.BuildPinSpec(
                spec.Pin,
                alternate: 0u,
                mode: Stm32H7GpioPinMode.Analog,
                pull: PinPull.None,
                speed: PinSpeed.Low,
                initialHigh: false,
                closeAnalogSwitch: false));
            claims.Add(new ResourceKey("pin", spec.Pin.GpioName));
        }

        return pinSpecs.Count > 0
            ? new ResourceUse(Stm32H7Providers.Gpio, Stm32H7Providers.BuildGpioConfig(pinSpecs), claims)
            : null;
    }
}
