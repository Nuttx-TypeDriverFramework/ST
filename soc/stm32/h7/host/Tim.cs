using System.Diagnostics.CodeAnalysis;
using System.Globalization;
using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public enum TimChannel : byte
{
    Ch1 = 1,
    Ch2 = 2,
    Ch3 = 3,
    Ch4 = 4
}

public sealed record Tim : DeviceNode, IHasChildDevices, IBindableDeviceNode, IStm32H7ClockConsumer
{
    public const uint ArrMax16Bit = 65_534u;
    public const uint ArrMax32Bit = 0xFFFFFFFEu;
    public const uint MinPwmResolutionSteps = 100u;
    public const uint MaxPeriodErrorPercent = 1u;

    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string TimHeader = "<arch/chip/stm32h7_tim.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CStruct TimDriverConfigSchema = new(
        new CType("stm32h7_tim_driver_config_t", TimHeader),
        [
            new CField("instance", new CIdent("TIM3_BASE", HalHeader, 0x40000400UL, CIntKind.UIntPtr)),
            new CField("initial_period_ns", new CInt(50_000UL, CIntKind.U64)),
            new CField("instance_number", new CInt(3, CIntKind.U32)),
            new CField("initial_psc", new CInt(0, CIntKind.U32)),
            new CField("initial_arr", new CInt(13_749, CIntKind.U32)),
            new CField("apb_bus", new CInt(1, CIntKind.U8)),
            new CField("is_32bit", new CBool(false)),
            new CField("has_bdtr", new CBool(false)),
            new CField("period_mutable", new CBool(false)),
            new CField("trgo_update", new CBool(false))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_tim_driver",
        Compatible: "st,stm32h7-tim",
        Header: TimHeader,
        ConfigSymbol: "STM32H7_TIM",
        Family: NoneFamily.Ref,
        ConfigSchema: TimDriverConfigSchema,
        SupportsPoll: true,
        SupportsIrq: false,
        SupportsDma: false,
        PrivStateType: new CType("stm32h7_tim_priv_storage", TimHeader));

    public Tim(
        string name,
        TIMPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    [SetsRequiredMembers]
    private Tim(
        string name,
        TIMPeripheral instance,
        ulong periodNs,
        uint sampleHz,
        string callerFile,
        string callerMember)
        : base(name, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
        PeriodNs = periodNs;
        PeriodPolicy = PwmPeriodPolicy.Fixed;
        TrgoUpdate = true;
        TriggerSampleHz = sampleHz;
    }

    public TIMPeripheral Instance { get; init; }
    public required ulong PeriodNs { get; init; }
    public ulong InitialPeriodNs => PeriodNs;
    public PwmPeriodPolicy PeriodPolicy { get; init; } = PwmPeriodPolicy.Fixed;
    public bool TrgoUpdate { get; init; }
    public uint? TriggerSampleHz { get; init; }
    public IReadOnlyList<Pwm> Channels { get; init; } = [];

    IEnumerable<IDeviceNode> IHasChildDevices.ChildDevices => Channels;

    private bool HadNestedChannels { get; init; }
    private PartSelection? BoundPart { get; init; }
    private Stm32H7ClockPlan? BoundClock { get; init; }

    public PartSelection Part => BoundPart ?? Instance.Part;
    public bool IsBound => BoundClock is not null;

    public override FamilyRef Family => NoneFamily.Ref;
    public override DriverRef Driver => DriverRef;
    public override InitLevel Level => InitLevel.SocInfra;
    public override CValue FamilyConfig => CNull.Value;

    public IDeviceNode Bind(NodeBindContext ctx)
    {
        if (ctx.IsRemapOnly)
            return this with { };

        var part = Stm32H7BindHelpers.BindPart(ctx, Source, Name);
        var clock = Stm32H7BindHelpers.BindClock(ctx, Source, Name);
        bool hasNestedChannels = Channels is { Count: > 0 };
        return this with
        {
            BoundPart = part,
            BoundClock = clock,
            HadNestedChannels = hasNestedChannels,
            Channels = []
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

    public (uint Psc, uint Arr) SolvedTiming
    {
        get
        {
            uint clkHz = KernelClockHz;
            return TrySolveTiming(
                clkHz, InitialPeriodNs, Instance.Is32Bit, TrgoUpdate,
                out uint psc, out uint arr, out _, out _, out _)
                ? (psc, arr)
                : (0u, 1u);
        }
    }

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            var clockCfg = new CStruct(
                Stm32H7Providers.Rcc.ConfigType,
                [
                    new CField("bus_group", new CIdent(Instance.BusGroupMacro, VariantHeader, Instance.BusGroupVal, CIntKind.U32)),
                    new CField("ll_bus_periph", new CIdent(Instance.BusPeriphMacro, LlBusHeader, Instance.BusPeriphVal, CIntKind.U32)),
                    new CField("hal_periph_clk", new CInt(0UL, CIntKind.U64))
                ]);

            yield return new ResourceUse(
                Stm32H7Providers.Rcc,
                clockCfg,
                [
                    new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.BusPeriphVal:X}")
                ]);
        }
    }

    public override CValue HwConfig
    {
        get
        {
            var (psc, arr) = BoundClock is null ? (0u, 1u) : SolvedTiming;
            return new CStruct(
                Driver.ConfigType,
                [
                    new CField("instance", new CIdent(Instance.InstanceMacro + "_BASE", HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
                    new CField("initial_period_ns", new CInt(InitialPeriodNs, CIntKind.U64)),
                    new CField("instance_number", new CInt(Instance.InstanceNumber, CIntKind.U32)),
                    new CField("initial_psc", new CInt(psc, CIntKind.U32)),
                    new CField("initial_arr", new CInt(arr, CIntKind.U32)),
                    new CField("apb_bus", new CInt(Instance.ApbBus, CIntKind.U8)),
                    new CField("is_32bit", new CBool(Instance.Is32Bit)),
                    new CField("has_bdtr", new CBool(Instance.HasBdtr)),
                    new CField("period_mutable", new CBool(PeriodPolicy == PwmPeriodPolicy.Mutable)),
                    new CField("trgo_update", new CBool(TrgoUpdate))
                ]);
        }
    }

    public static bool TrySolveTiming(
        uint timerClkHz,
        ulong periodNs,
        bool is32Bit,
        bool trgoUpdate,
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
        uint minSteps = trgoUpdate ? 2u : MinPwmResolutionSteps;

        if (totalTicks < minSteps)
        {
            errorReason = string.Create(
                CultureInfo.InvariantCulture,
                $"period {periodNs} ns at {timerClkHz} Hz yields only {totalTicks} timer tick(s), below minimum resolution ({minSteps} steps).");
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
        if (arrPlus1 < 2UL)
            arrPlus1 = 2UL;
        if (arrPlus1 > arrPlus1Max)
            arrPlus1 = arrPlus1Max;

        if (!trgoUpdate && arrPlus1 < MinPwmResolutionSteps)
        {
            errorReason = string.Create(
                CultureInfo.InvariantCulture,
                $"period {periodNs} ns at {timerClkHz} Hz achieves only {arrPlus1} resolution steps, below minimum ({MinPwmResolutionSteps}).");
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

        if (diff * 100UL > numerator * MaxPeriodErrorPercent)
        {
            errorReason = string.Create(
                CultureInfo.InvariantCulture,
                $"period {periodNs} ns at {timerClkHz} Hz solves to actual {actualPeriodNs} ns (PSC={solvedPsc}, ARR={solvedArr}, error {errorPpm} ppm), exceeding {MaxPeriodErrorPercent}% tolerance.");
            return false;
        }

        psc = solvedPsc;
        arr = solvedArr;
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
                $"TIM '{Name}' ({Instance.Name}) requires a non-zero firmware APB{Instance.ApbBus} timer kernel clock, got 0 Hz.");
            return;
        }

        uint devTimHz = clk.HasZeroDivider() ? fwTimHz : clk.TimKernelHz(Instance);
        if (devTimHz != fwTimHz)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"TIM '{Name}' ({Instance.Name}) expects timer kernel clock {devTimHz} Hz, which conflicts with firmware APB{Instance.ApbBus} timer clock {fwTimHz} Hz compiled from the main board.");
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
                "Firmware.AlsoSupport includes STM32H7_TIM, which requires non-zero APB1/APB2 timer kernel clocks.");
        }
    }

    public override void Validate(ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(ctx);
        var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"TIM '{Name}' peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u || Instance.InstanceNumber == 0u || Instance.ApbBus is not (1 or 2))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"TIM '{Name}' peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        ctx.Claim(new ResourceKey("tim", Instance.Name), Source, Name, "OSCFG_RESOURCE_CONFLICT");

        if (!Enum.IsDefined(PeriodPolicy))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"TIM '{Name}' ({Instance.Name}) periodPolicy ({PeriodPolicy}) is not a valid PwmPeriodPolicy value.");
        }

        if (TrgoUpdate)
        {
            if (HadNestedChannels || Channels is { Count: > 0 })
            {
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"TIM '{Name}' ({Instance.Name}) TRGO-only trigger timer must not declare PWM Channels.");
            }

            if (PeriodPolicy == PwmPeriodPolicy.Mutable)
            {
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"TIM '{Name}' ({Instance.Name}) TRGO trigger host must use PwmPeriodPolicy.Fixed.");
            }

            if (!Instance.HasTrgo)
            {
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"TIM '{Name}' ({Instance.Name}) does not support TRGO master trigger output on '{Part.Part}'.");
            }

            if (TriggerSampleHz is { } trigHz && trigHz > 0u)
            {
                ulong expectedNs = 1_000_000_000UL / trigHz;
                if (PeriodNs != expectedNs)
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"TIM '{Name}' ({Instance.Name}) TRGO PeriodNs ({PeriodNs}) does not match TriggerSampleHz ({trigHz} Hz -> {expectedNs} ns).");
                }
            }
        }

        if (TriggerSampleHz is 0u)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"TIM '{Name}' ({Instance.Name}) trigger sampleHz must be greater than 0.");
            return;
        }

        if (InitialPeriodNs == 0UL)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"TIM '{Name}' ({Instance.Name}) initialPeriodNs must be greater than 0.");
            return;
        }

        if (clockPlan.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"TIM '{Name}' ({Instance.Name}) cannot compute timer kernel frequency because the clock plan contains a zero divider.");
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

        if (!TrySolveTiming(
            clkHz, InitialPeriodNs, Instance.Is32Bit, TrgoUpdate,
            out _, out _, out _, out _, out string? reason))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"TIM '{Name}' ({Instance.Name}): {reason}");
        }
    }

    public static Tim Trigger(
        string name,
        TIMPeripheral tim,
        uint sampleHz,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            name: name,
            instance: tim,
            periodNs: sampleHz > 0u ? (1_000_000_000UL / sampleHz) : 0UL,
            sampleHz: sampleHz,
            callerFile: callerFile,
            callerMember: callerMember);

    public static DriverCapacity Max(
        int devices,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        new(
            Driver: DriverRef,
            MaxDevices: devices,
            Source: new SourceRef(file, member));

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "")
    {
        if (maxDevices == 0u)
            throw new ArgumentOutOfRangeException(nameof(maxDevices), "Tim Support maxDevices must be greater than 0.");

        return new DriverSupport(
            Driver: DriverRef,
            MaxDevices: maxDevices,
            Source: new SourceRef(file, member));
    }
}
