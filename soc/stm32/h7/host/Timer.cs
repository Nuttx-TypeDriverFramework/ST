using System.Globalization;
using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public abstract record TimerMode
{
    internal TimerMode() { }

    public sealed record CounterMode(
        ulong PeriodNs,
        bool IsOneShot = false,
        bool PeriodMutable = true,
        TimerTrgo Trgo = TimerTrgo.None) : TimerMode;

    public sealed record EncoderMode(
        ChipPin ChA,
        ChipPin ChB,
        TimerEncoderScale Scale = TimerEncoderScale.X4,
        byte Filter = 4,
        PinPull Pull = PinPull.None,
        bool ChAInverted = false,
        bool ChBInverted = false) : TimerMode;

    public sealed record CaptureMode(
        TimChannel Channel,
        ChipPin Pin,
        TimerCaptureMode Mode,
        uint TickHz = 1_000_000,
        TimerCaptureEdge Edge = TimerCaptureEdge.Rising,
        byte Filter = 0,
        byte Prescaler = 1,
        PinPull Pull = PinPull.None) : TimerMode;

    public static CounterMode Counter(
        ulong periodNs = 1_000_000,
        bool periodMutable = true,
        TimerTrgo trgo = TimerTrgo.None) =>
        new(periodNs, IsOneShot: false, PeriodMutable: periodMutable, Trgo: trgo);

    public static CounterMode OneShot(
        ulong delayNs = 1_000_000,
        bool periodMutable = true,
        TimerTrgo trgo = TimerTrgo.None) =>
        new(delayNs, IsOneShot: true, PeriodMutable: periodMutable, Trgo: trgo);

    public static EncoderMode Encoder(
        ChipPin chA,
        ChipPin chB,
        TimerEncoderScale scale = TimerEncoderScale.X4,
        byte filter = 4,
        PinPull pull = PinPull.None,
        bool chAInverted = false,
        bool chBInverted = false) =>
        new(chA, chB, scale, filter, pull, chAInverted, chBInverted);

    public static CaptureMode Capture(
        TimChannel channel,
        ChipPin pin,
        TimerCaptureMode mode,
        uint tickHz = 1_000_000,
        TimerCaptureEdge edge = TimerCaptureEdge.Rising,
        byte filter = 0,
        byte prescaler = 1,
        PinPull pull = PinPull.None) =>
        new(channel, pin, mode, tickHz, edge, filter, prescaler, pull);
}

public sealed record Timer : TimerNodeBase, IStm32H7ClockConsumer
{
    public const uint ArrMax16Bit = 0xFFFFu;
    public const uint ArrMax32Bit = 0xFFFFFFFFu;
    public const uint MinCounterSteps = 2u;
    public const uint MaxTimingErrorPercent = 1u;
    public const byte MinNvicPriority = 8;
    public const byte MaxNvicPriority = 15;
    public const byte DefaultNvicPriority = 10;

    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string TimerHeader = "<arch/chip/stm32h7_timer.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CStruct TimerDriverConfigSchema = new(
        new CType("stm32h7_timer_driver_config_t", TimerHeader),
        [
            new CField("instance", new CInt(0UL, CIntKind.UIntPtr)),
            new CField("instance_number", new CInt(5, CIntKind.U32)),
            new CField("initial_psc", new CInt(0, CIntKind.U32)),
            new CField("initial_arr", new CInt(239_999, CIntKind.U32)),
            new CField("apb_bus", new CInt(1, CIntKind.U8)),
            new CField("capture_channel", new CInt(0, CIntKind.U8)),
            new CField("is_32bit", new CBool(false)),
            new CField("has_encoder", new CBool(false)),
            new CField("has_slave_mode", new CBool(false)),
            new CField("has_trgo", new CBool(false)),
            new CField("has_split_cc_irq", new CBool(false))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_timer_driver",
        Compatible: "st,stm32h7-timer",
        Header: TimerHeader,
        ConfigSymbol: "STM32H7_TIMER",
        Family: TimerFamily.Ref,
        ConfigSchema: TimerDriverConfigSchema,
        SupportsPoll: false,
        SupportsIrq: true,
        SupportsDma: false,
        PrivStateType: new CType("stm32h7_timer_priv_storage", TimerHeader));

    public Timer(
        string name,
        TIMPeripheral instance,
        Host.TimerMode? mode = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, null, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
        Mode = mode ?? Host.TimerMode.Counter();
    }

    public TIMPeripheral Instance { get; init; }
    public Host.TimerMode Mode { get; init; }
    public byte NvicPriority { get; init; } = DefaultNvicPriority;
    public PinSpeed Speed { get; init; } = PinSpeed.High;

    private PartSelection? BoundPart { get; init; }
    private Stm32H7ClockPlan? BoundClock { get; init; }

    public PartSelection Part => BoundPart ?? Instance.Part;
    public bool IsBound => BoundClock is not null;

    public override DriverRef Driver => DriverRef;

    public override TimerModeKind TimerMode => Mode switch
    {
        Host.TimerMode.CounterMode c => c.IsOneShot ? TimerModeKind.OneShot : TimerModeKind.Periodic,
        Host.TimerMode.EncoderMode => TimerModeKind.Encoder,
        Host.TimerMode.CaptureMode => TimerModeKind.Capture,
        _ => TimerModeKind.Periodic
    };

    public override ulong InitialPeriodNs => Mode is Host.TimerMode.CounterMode c ? c.PeriodNs : 0UL;
    public override uint CaptureTickHz => Mode is Host.TimerMode.CaptureMode cap ? cap.TickHz : 0u;
    public override TimerTrgo Trgo => Mode is Host.TimerMode.CounterMode c ? c.Trgo : TimerTrgo.None;
    public override TimerEncoderScale EncoderScale => Mode is Host.TimerMode.EncoderMode enc ? enc.Scale : TimerEncoderScale.None;
    public override TimerCaptureMode CaptureMode => Mode is Host.TimerMode.CaptureMode cap ? cap.Mode : TimerCaptureMode.None;
    public override TimerCaptureEdge CaptureEdge => Mode is Host.TimerMode.CaptureMode cap ? cap.Edge : TimerCaptureEdge.None;
    public override byte CaptureChannel => Mode is Host.TimerMode.CaptureMode cap ? (byte)cap.Channel : (byte)0;
    public override byte InputFilter => Mode switch
    {
        Host.TimerMode.EncoderMode enc => enc.Filter,
        Host.TimerMode.CaptureMode cap => cap.Filter,
        _ => 0
    };
    public override byte InputPrescaler => Mode is Host.TimerMode.CaptureMode cap ? cap.Prescaler : (byte)0;
    public override bool PeriodMutable => Mode is Host.TimerMode.CounterMode c && c.PeriodMutable;
    public override bool ChAInverted => Mode is Host.TimerMode.EncoderMode enc && enc.ChAInverted;
    public override bool ChBInverted => Mode is Host.TimerMode.EncoderMode enc && enc.ChBInverted;

    private bool HasSplitCcIrq =>
        Instance.CcIrq.HasValue && (Mode is Host.TimerMode.CaptureMode or Host.TimerMode.EncoderMode);

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        var clone = (Timer)base.Bind(ctx);
        if (ctx.IsRemapOnly)
            return clone;

        var part = Stm32H7BindHelpers.BindPart(ctx, Source, Name);
        var clock = Stm32H7BindHelpers.BindClock(ctx, Source, Name);
        return clone with
        {
            BoundPart = part,
            BoundClock = clock
        };
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    public uint KernelClockHz
    {
        get
        {
            var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
            if (clockPlan.HasZeroDivider() || Instance.ApbBus is not (1 or 2))
                return 0u;
            try
            {
                return clockPlan.TimKernelHz(Instance);
            }
            catch (Exception ex) when (ex is InvalidDataException or DivideByZeroException)
            {
                return 0u;
            }
        }
    }

    private (uint Psc, uint Arr) SolvedInitialPscArr
    {
        get
        {
            uint fullArr = Instance.Is32Bit ? ArrMax32Bit : ArrMax16Bit;
            if (BoundClock is null)
                return (0u, fullArr);

            uint clkHz = KernelClockHz;
            return Mode switch
            {
                Host.TimerMode.CounterMode c =>
                    TrySolveCounterTiming(clkHz, c.PeriodNs, Instance.Is32Bit,
                        out uint psc, out uint arr, out _, out _, out _)
                        ? (psc, arr)
                        : (0u, 1u),
                Host.TimerMode.CaptureMode cap =>
                    TrySolveCapturePrescaler(clkHz, cap.TickHz,
                        out uint psc, out _, out _, out _)
                        ? (psc, fullArr)
                        : (0u, fullArr),
                _ => (0u, fullArr)
            };
        }
    }

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            // 1. RCC peripheral clock gate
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
                    new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.BusPeriphVal:X}")
                ]);

            // 2. Primary NVIC IRQ (Update / Global TIM IRQ at index 0)
            var upIrqCfg = new CStruct(
                Stm32H7Providers.Irq.ConfigType,
                [
                    new CField("irqn", new CIdent(Instance.UpdateIrqMacro, HalHeader, unchecked((ulong)(long)Instance.UpdateIrq), CIntKind.I32)),
                    new CField("priority", new CInt(NvicPriority, CIntKind.U8))
                ]);

            yield return new ResourceUse(
                Stm32H7Providers.Irq,
                upIrqCfg,
                [new ResourceKey("irq", $"IRQ:{Instance.UpdateIrq}")]);

            // 3. Optional split CC IRQ (TIM1_CC_IRQn / TIM8_CC_IRQn at index 1 for Capture & Encoder)
            if (HasSplitCcIrq && Instance.CcIrq is int ccIrq)
            {
                var ccIrqCfg = new CStruct(
                    Stm32H7Providers.Irq.ConfigType,
                    [
                        new CField("irqn", new CIdent(Instance.CcIrqMacro, HalHeader, unchecked((ulong)(long)ccIrq), CIntKind.I32)),
                        new CField("priority", new CInt(NvicPriority, CIntKind.U8))
                    ]);

                yield return new ResourceUse(
                    Stm32H7Providers.Irq,
                    ccIrqCfg,
                    [new ResourceKey("irq", $"IRQ:{ccIrq}")]);
            }

            // 4. Mode-specific GPIO alternate-function pins
            if (Mode is Host.TimerMode.EncoderMode enc && enc.ChA is not null && enc.ChB is not null)
            {
                uint afA = TryLookupAf(enc.ChA, $"{Instance.Name}_CH1");
                uint afB = TryLookupAf(enc.ChB, $"{Instance.Name}_CH2");
                var specA = Stm32H7Providers.BuildPinSpec(enc.ChA, afA, Stm32H7GpioPinMode.AlternatePushPull, enc.Pull, Speed);
                var specB = Stm32H7Providers.BuildPinSpec(enc.ChB, afB, Stm32H7GpioPinMode.AlternatePushPull, enc.Pull, Speed);

                yield return new ResourceUse(
                    Stm32H7Providers.Gpio,
                    Stm32H7Providers.BuildGpioConfig([specA, specB]),
                    [
                        new ResourceKey("pin", enc.ChA.GpioName),
                        new ResourceKey("pin", enc.ChB.GpioName)
                    ]);
            }
            else if (Mode is Host.TimerMode.CaptureMode cap && cap.Pin is not null)
            {
                uint af = TryLookupAf(cap.Pin, $"{Instance.Name}_CH{(byte)cap.Channel}");
                var spec = Stm32H7Providers.BuildPinSpec(cap.Pin, af, Stm32H7GpioPinMode.AlternatePushPull, cap.Pull, Speed);

                yield return new ResourceUse(
                    Stm32H7Providers.Gpio,
                    Stm32H7Providers.BuildGpioConfig([spec]),
                    [new ResourceKey("pin", cap.Pin.GpioName)]);
            }
        }
    }

    public override CValue HwConfig
    {
        get
        {
            var (psc, arr) = SolvedInitialPscArr;
            return new CStruct(
                Driver.ConfigType,
                [
                    new CField("instance", new CIdent(Instance.InstanceMacro + "_BASE", HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
                    new CField("instance_number", new CInt(Instance.InstanceNumber, CIntKind.U32)),
                    new CField("initial_psc", new CInt(psc, CIntKind.U32)),
                    new CField("initial_arr", new CInt(arr, CIntKind.U32)),
                    new CField("apb_bus", new CInt(Instance.ApbBus, CIntKind.U8)),
                    new CField("capture_channel", new CInt(CaptureChannel, CIntKind.U8)),
                    new CField("is_32bit", new CBool(Instance.Is32Bit)),
                    new CField("has_encoder", new CBool(Instance.HasEncoder)),
                    new CField("has_slave_mode", new CBool(Instance.HasSlaveMode)),
                    new CField("has_trgo", new CBool(Instance.HasTrgo)),
                    new CField("has_split_cc_irq", new CBool(HasSplitCcIrq))
                ]);
        }
    }

    public static bool TrySolveCounterTiming(
        uint timerClkHz,
        ulong periodNs,
        bool is32Bit,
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
        if (totalTicks < MinCounterSteps)
        {
            errorReason = string.Create(
                CultureInfo.InvariantCulture,
                $"period {periodNs} ns at {timerClkHz} Hz yields only {totalTicks} timer tick(s), below minimum ({MinCounterSteps} steps).");
            return false;
        }

        ulong arrMax = is32Bit ? ArrMax32Bit : ArrMax16Bit;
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
        if (arrPlus1 < MinCounterSteps)
            arrPlus1 = MinCounterSteps;
        if (arrPlus1 > arrPlus1Max)
            arrPlus1 = arrPlus1Max;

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

        if (diff * 100UL > numerator * MaxTimingErrorPercent)
        {
            errorReason = string.Create(
                CultureInfo.InvariantCulture,
                $"period {periodNs} ns at {timerClkHz} Hz solves to actual {actualPeriodNs} ns (PSC={solvedPsc}, ARR={solvedArr}, error {errorPpm} ppm), exceeding {MaxTimingErrorPercent}% tolerance.");
            return false;
        }

        psc = solvedPsc;
        arr = solvedArr;
        return true;
    }

    public static bool TrySolveCapturePrescaler(
        uint timerClkHz,
        uint tickHz,
        out uint psc,
        out uint actualTickHz,
        out uint errorPpm,
        out string? errorReason)
    {
        psc = 0u;
        actualTickHz = 0u;
        errorPpm = 0u;
        errorReason = null;

        if (timerClkHz == 0u)
        {
            errorReason = "timer kernel clock is 0 Hz.";
            return false;
        }

        if (tickHz == 0u || tickHz > timerClkHz)
        {
            errorReason = string.Create(
                CultureInfo.InvariantCulture,
                $"capture tickHz ({tickHz} Hz) must be in [1..{timerClkHz}] Hz.");
            return false;
        }

        ulong div = ((ulong)timerClkHz + (tickHz / 2u)) / tickHz;
        if (div < 1UL)
            div = 1UL;
        if (div > 65_536UL)
        {
            errorReason = string.Create(
                CultureInfo.InvariantCulture,
                $"capture tickHz ({tickHz} Hz) at {timerClkHz} Hz requires divider {div}, exceeding 16-bit PSC maximum (65536).");
            return false;
        }

        uint solvedPsc = (uint)(div - 1UL);
        ulong achieved = ((ulong)timerClkHz + (div / 2UL)) / div;
        ulong targetScaled = (ulong)tickHz * div;
        ulong diff = timerClkHz >= targetScaled
            ? timerClkHz - targetScaled
            : targetScaled - timerClkHz;

        ulong errPpm64 = (diff * 1_000_000UL + (targetScaled / 2UL)) / targetScaled;
        errorPpm = errPpm64 > uint.MaxValue ? uint.MaxValue : (uint)errPpm64;
        actualTickHz = achieved > uint.MaxValue ? uint.MaxValue : (uint)achieved;

        if (diff * 100UL > targetScaled * MaxTimingErrorPercent)
        {
            errorReason = string.Create(
                CultureInfo.InvariantCulture,
                $"capture tickHz ({tickHz} Hz) at {timerClkHz} Hz solves to {actualTickHz} Hz (PSC={solvedPsc}, error {errorPpm} ppm), exceeding {MaxTimingErrorPercent}% tolerance.");
            return false;
        }

        psc = solvedPsc;
        return true;
    }

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);

        var clk = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
        if (Instance.ApbBus is not (1 or 2))
            return;

        uint fwTimHz = plan.TimKernelHz(Instance);
        if (fwTimHz == 0u)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"Timer '{Name}' ({Instance.Name}) requires a non-zero firmware APB{Instance.ApbBus} timer kernel clock, got 0 Hz.");
            return;
        }

        uint devTimHz = clk.HasZeroDivider() ? fwTimHz : clk.TimKernelHz(Instance);
        if (devTimHz != fwTimHz)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"Timer '{Name}' ({Instance.Name}) expects timer kernel clock {devTimHz} Hz, which conflicts with firmware APB{Instance.ApbBus} timer clock {fwTimHz} Hz compiled from the main board.");
        }
    }

    internal static void ValidateAlsoSupportClock(
        Stm32H7FirmwareClockContext fwClock,
        SourceRef source,
        ValidationContext ctx)
    {
        if (fwClock.Plan.TimApb1KernelHz == 0u && fwClock.Plan.TimApb2KernelHz == 0u)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                "Firmware.AlsoSupport includes STM32H7_TIMER, which requires non-zero APB1/APB2 timer kernel clocks.");
        }
    }

    public override void Validate(ValidationContext ctx)
    {
        base.Validate(ctx);
        var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"Timer '{Name}' peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u ||
            Instance.InstanceNumber == 0u ||
            Instance.ApbBus is not (1 or 2) ||
            Instance.UpdateIrq < 0 ||
            string.IsNullOrWhiteSpace(Instance.UpdateIrqMacro))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"Timer '{Name}' peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        // Shared TIM physical ownership namespace with Tim (PWM / ADC_STREAM)
        ctx.Claim(new ResourceKey("tim", Instance.Name), Source, Name, "OSCFG_RESOURCE_CONFLICT");

        if (NvicPriority is < MinNvicPriority or > MaxNvicPriority)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"Timer '{Name}' ({Instance.Name}) nvicPriority ({NvicPriority}) must be within [{MinNvicPriority}..{MaxNvicPriority}].");
        }

        if (!Enum.IsDefined(Speed))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"Timer '{Name}' ({Instance.Name}) speed ({Speed}) is not a valid PinSpeed value.");
        }

        if (clockPlan.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"Timer '{Name}' ({Instance.Name}) cannot compute timer kernel frequency because the clock plan contains a zero divider.");
            return;
        }

        uint clkHz;
        try
        {
            clockPlan.Validate();
            clkHz = clockPlan.TimKernelHz(Instance);
        }
        catch (InvalidDataException ex)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", Stm32H7ClockPlan.StripOscfgPrefix(ex.Message));
            return;
        }

        switch (Mode)
        {
            case Host.TimerMode.CounterMode cnt:
                if (cnt.Trgo != TimerTrgo.None && !Instance.HasTrgo)
                {
                    ctx.Error(Source, "OSCFG_TOPOLOGY",
                        $"Timer '{Name}' ({Instance.Name}) does not support TRGO master trigger output on '{Part.Part}'.");
                }
                if (cnt.PeriodNs > 0UL &&
                    !TrySolveCounterTiming(clkHz, cnt.PeriodNs, Instance.Is32Bit,
                        out _, out _, out _, out _, out string? cntReason))
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"Timer '{Name}' ({Instance.Name}): {cntReason}");
                }
                break;

            case Host.TimerMode.EncoderMode enc:
                if (!Instance.HasEncoder)
                {
                    ctx.Error(Source, "OSCFG_TOPOLOGY",
                        $"Timer '{Name}' ({Instance.Name}) does not support hardware quadrature encoder interface on '{Part.Part}'.");
                }
                if (!Enum.IsDefined(enc.Pull))
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"Timer '{Name}' ({Instance.Name}) pull ({enc.Pull}) is not a valid PinPull value.");
                }
                if (enc.ChA is null || enc.ChB is null)
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"Timer '{Name}' ({Instance.Name}) Encoder mode requires non-null ChA and ChB pins.");
                }
                else
                {
                    if (string.Equals(enc.ChA.GpioName, enc.ChB.GpioName, StringComparison.Ordinal))
                    {
                        ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                            $"Timer '{Name}' ({Instance.Name}) Encoder ChA and ChB must be distinct pins (both '{enc.ChA.GpioName}').");
                    }
                    ValidatePinAf(ctx, enc.ChA, $"{Instance.Name}_CH1", "ChA");
                    ValidatePinAf(ctx, enc.ChB, $"{Instance.Name}_CH2", "ChB");
                }
                break;

            case Host.TimerMode.CaptureMode cap:
                if (Instance.MaxChannels == 0)
                {
                    ctx.Error(Source, "OSCFG_TOPOLOGY",
                        $"Timer '{Name}' ({Instance.Name}) is a basic timer (0 channels) and does not support Input Capture.");
                }
                else if (!Enum.IsDefined(cap.Channel) || (byte)cap.Channel < 1 || (byte)cap.Channel > Instance.MaxChannels)
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"Timer '{Name}' ({Instance.Name}) capture channel CH{(byte)cap.Channel} exceeds supported range (CH1..CH{Instance.MaxChannels}).");
                }

                if (cap.Mode == TimerCaptureMode.PwmInput)
                {
                    if (!Instance.HasSlaveMode || Instance.MaxChannels < 2)
                    {
                        ctx.Error(Source, "OSCFG_TOPOLOGY",
                            $"Timer '{Name}' ({Instance.Name}) does not support dual-channel PWM Input mode (requires Slave Reset + >=2 channels).");
                    }
                    if (cap.Channel is not (TimChannel.Ch1 or TimChannel.Ch2))
                    {
                        ctx.Error(Source, "OSCFG_VALUE_RANGE",
                            $"Timer '{Name}' ({Instance.Name}) PWM Input mode only supports Ch1 or Ch2 (got {cap.Channel}).");
                    }
                }

                if (!Enum.IsDefined(cap.Pull))
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"Timer '{Name}' ({Instance.Name}) pull ({cap.Pull}) is not a valid PinPull value.");
                }

                if (cap.Pin is null)
                {
                    ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                        $"Timer '{Name}' ({Instance.Name}) Capture mode requires a non-null Pin.");
                }
                else if (Enum.IsDefined(cap.Channel) && (byte)cap.Channel >= 1 && (byte)cap.Channel <= Instance.MaxChannels)
                {
                    ValidatePinAf(ctx, cap.Pin, $"{Instance.Name}_CH{(byte)cap.Channel}", $"CH{(byte)cap.Channel}");
                }

                if (cap.TickHz > 0u &&
                    !TrySolveCapturePrescaler(clkHz, cap.TickHz,
                        out _, out _, out _, out string? capReason))
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"Timer '{Name}' ({Instance.Name}): {capReason}");
                }
                break;

            default:
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"Timer '{Name}' ({Instance.Name}) has unsupported TimerMode '{Mode?.GetType().Name ?? "null"}'.");
                break;
        }
    }

    private void ValidatePinAf(ValidationContext ctx, ChipPin pin, string signal, string role)
    {
        if (!ReferenceEquals(pin.Part, Part))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"Timer '{Name}' {role} pin '{pin.Name}' belongs to '{pin.Part.Part}', expected '{Part.Part}'.");
            return;
        }

        if (!pin.Signals.Contains(signal))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"Timer '{Name}' {role} pin '{pin.Name}' does not support signal '{signal}' on {Part.Part} ({Part.Package}).");
            return;
        }

        try
        {
            _ = pin.AlternateFunction(signal);
        }
        catch (InvalidDataException ex)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT", Stm32H7ClockPlan.StripOscfgPrefix(ex.Message));
        }
    }

    private static uint TryLookupAf(ChipPin pin, string signal)
    {
        try
        {
            return pin.AlternateFunction(signal);
        }
        catch (InvalidDataException)
        {
            return 0u;
        }
    }

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        TimerFamily.Support(DriverRef, maxDevices, file: file, member: member);
}
