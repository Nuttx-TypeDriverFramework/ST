using System.Globalization;
using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public enum Stm32H7RtcClockSource : byte
{
    Lse = 1,
    Lsi = 2,
    HseDiv = 3
}

public enum Stm32H7RtcLseDrive : byte
{
    Low = 0,
    MediumLow = 1,
    MediumHigh = 2,
    High = 3
}

public sealed record Rtc : RtcNodeBase, IStm32H7ClockConsumer
{
    public const uint LseClockHz = 32_768u;
    public const uint LsiClockHz = 32_000u;
    public const uint MaxHseDivRtcClockHz = 1_000_000u;
    public const uint MinHseRtcDiv = 2u;
    public const uint MaxHseRtcDiv = 63u;
    public const ushort MinAsynchPrediv = 3;
    public const ushort MaxAsynchPrediv = 127;
    public const ushort MaxSynchPrediv = 32_767;
    public const ushort MinLseStartupTimeoutMs = 100;
    public const ushort MaxLseStartupTimeoutMs = 5_000;
    public const ushort DefaultLseStartupTimeoutMs = 2_000;
    public const byte MinNvicPriority = Stm32H7Providers.MinNvicPriority;
    public const byte MaxNvicPriority = Stm32H7Providers.MaxNvicPriority;
    public const byte DefaultNvicPriority = 12;

    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string RtcHeader = "<arch/chip/stm32h7_rtc.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;
    private const string RtcPublicHeader = "<nuttx/typed/rtc.h>";

    private static readonly CStruct RtcDriverConfigSchema = new(
        new CType("stm32h7_rtc_driver_config_t", RtcHeader),
        [
            new CField("instance", new CInt(0UL, CIntKind.UIntPtr)),
            new CField("clock_hz", new CInt(LseClockHz, CIntKind.U32)),
            new CField("hal_clock_source", new CInt(0x00000100UL, CIntKind.U32)),
            new CField("lse_drive", new CInt(0x00000008UL, CIntKind.U32)),
            new CField("asynch_prediv", new CInt(127UL, CIntKind.U16)),
            new CField("synch_prediv", new CInt(255UL, CIntKind.U16)),
            new CField("lse_startup_timeout_ms", new CInt(DefaultLseStartupTimeoutMs, CIntKind.U16)),
            new CField("clock_source_kind", new CInt((ulong)Stm32H7RtcClockSource.Lse, CIntKind.U8)),
            new CField("fallback_to_lsi", new CBool(true))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_rtc_driver",
        Compatible: "st,stm32h7-rtc",
        Header: RtcHeader,
        ConfigSymbol: "STM32H7_RTC",
        Family: RtcFamily.Ref,
        ConfigSchema: RtcDriverConfigSchema,
        SupportsPoll: false,
        SupportsIrq: true,
        SupportsDma: false,
        PrivStateType: new CType("stm32h7_rtc_priv_storage", RtcHeader));

    public Rtc(
        string name,
        RTCPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, null, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    public RTCPeripheral Instance { get; init; }
    public Stm32H7RtcClockSource? ClockSource { get; init; }
    public Stm32H7RtcLseDrive LseDrive { get; init; } = Stm32H7RtcLseDrive.MediumLow;
    public ushort LseStartupTimeoutMs { get; init; } = DefaultLseStartupTimeoutMs;
    public bool FallbackToLsi { get; init; } = true;
    public byte NvicPriority { get; init; } = DefaultNvicPriority;

    private PartSelection? BoundPart { get; init; }
    private Stm32H7ClockPlan? BoundClock { get; init; }

    public PartSelection Part => BoundPart ?? Instance.Part;

    public Stm32H7RtcClockSource EffectiveClockSource =>
        ClockSource ?? (BoundClock?.HasLseCrystal == true
            ? Stm32H7RtcClockSource.Lse
            : Stm32H7RtcClockSource.Lsi);

    public override DriverRef Driver => DriverRef;

    public override InitLevel Level => InitLevel.SocInfra;

    public override string? ClockSummary => EffectiveClockSource switch
    {
        Stm32H7RtcClockSource.Lse => FallbackToLsi ? "LSE 32.768 kHz (LSI fallback)" : "LSE 32.768 kHz",
        Stm32H7RtcClockSource.Lsi => "LSI 32 kHz",
        Stm32H7RtcClockSource.HseDiv => ResolveClockParams(BoundClock, out uint clkHz, out _, out _, out _, out _)
            ? string.Create(CultureInfo.InvariantCulture, $"HSE_DIV {clkHz / 1_000.0:0.###} kHz")
            : "HSE_DIV",
        _ => "rtc"
    };

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        var clone = (Rtc)base.Bind(ctx);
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

    public static bool TrySolveHseDiv(
        uint hseCrystalHz,
        out uint hseDiv,
        out uint rtcClkHz,
        out ushort asynchPrediv,
        out ushort synchPrediv)
    {
        hseDiv = 0u;
        rtcClkHz = 0u;
        asynchPrediv = 0;
        synchPrediv = 0;

        if (hseCrystalHz == 0u)
            return false;

        for (uint div = MinHseRtcDiv; div <= MaxHseRtcDiv; div++)
        {
            if ((hseCrystalHz % div) != 0u)
                continue;

            uint candidateClk = hseCrystalHz / div;
            if (candidateClk == 0u || candidateClk > MaxHseDivRtcClockHz)
                continue;

            for (uint predivA = MaxAsynchPrediv; predivA >= MinAsynchPrediv; predivA--)
            {
                uint aFactor = predivA + 1u;
                if ((candidateClk % aFactor) != 0u)
                    continue;

                uint sFactor = candidateClk / aFactor;
                if (sFactor >= 1u && (sFactor - 1u) <= MaxSynchPrediv)
                {
                    hseDiv = div;
                    rtcClkHz = candidateClk;
                    asynchPrediv = (ushort)predivA;
                    synchPrediv = (ushort)(sFactor - 1u);
                    return true;
                }
            }
        }

        return false;
    }

    private bool ResolveClockParams(
        Stm32H7ClockPlan? clockPlan,
        out uint clockHz,
        out (string Macro, ulong Value) halSrc,
        out ushort predivA,
        out ushort predivS,
        out string? errorReason)
    {
        errorReason = null;
        switch (EffectiveClockSource)
        {
            case Stm32H7RtcClockSource.Lse:
                clockHz = LseClockHz;
                halSrc = ("RCC_RTCCLKSOURCE_LSE", 0x00000100UL);
                predivA = 127;
                predivS = 255;
                return true;

            case Stm32H7RtcClockSource.Lsi:
                clockHz = LsiClockHz;
                halSrc = ("RCC_RTCCLKSOURCE_LSI", 0x00000200UL);
                predivA = 127;
                predivS = 249;
                return true;

            case Stm32H7RtcClockSource.HseDiv:
                uint hseHz = clockPlan?.HseCrystalHz ?? 0u;
                if (hseHz == 0u)
                {
                    clockHz = 0u;
                    halSrc = ("RCC_RTCCLKSOURCE_NO_CLK", 0UL);
                    predivA = 124;
                    predivS = 7999;
                    errorReason = $"RTC '{Name}' selects ClockSource=HseDiv but board Clock.HseCrystalHz is 0.";
                    return false;
                }

                if (!TrySolveHseDiv(hseHz, out uint hseDiv, out uint solvedClkHz, out ushort solvedA, out ushort solvedS))
                {
                    clockHz = 0u;
                    halSrc = ("RCC_RTCCLKSOURCE_NO_CLK", 0UL);
                    predivA = 124;
                    predivS = 7999;
                    errorReason = $"RTC '{Name}' cannot solve exact 1 Hz HSE_DIV prescalers for HseCrystalHz={hseHz} Hz (requires div in [2..63], RTCCLK <= 1 MHz, PREDIV_A in [3..127], PREDIV_S in [0..32767]).";
                    return false;
                }

                clockHz = solvedClkHz;
                halSrc = ($"RCC_RTCCLKSOURCE_HSE_DIV{hseDiv}", ((ulong)hseDiv << 12) | 0x00000300UL);
                predivA = solvedA;
                predivS = solvedS;
                return true;

            default:
                clockHz = 0u;
                halSrc = ("RCC_RTCCLKSOURCE_NO_CLK", 0UL);
                predivA = 127;
                predivS = 255;
                errorReason = $"RTC '{Name}' has unsupported ClockSource '{EffectiveClockSource}'.";
                return false;
        }
    }

    private static (string Macro, ulong Value) MapLseDriveIdent(Stm32H7RtcLseDrive drive) => drive switch
    {
        Stm32H7RtcLseDrive.Low => ("RCC_LSEDRIVE_LOW", 0x00000000UL),
        Stm32H7RtcLseDrive.MediumLow => ("RCC_LSEDRIVE_MEDIUMLOW", 0x00000008UL),
        Stm32H7RtcLseDrive.MediumHigh => ("RCC_LSEDRIVE_MEDIUMHIGH", 0x00000010UL),
        Stm32H7RtcLseDrive.High => ("RCC_LSEDRIVE_HIGH", 0x00000018UL),
        _ => ("RCC_LSEDRIVE_MEDIUMLOW", 0x00000008UL)
    };

    private static (string Macro, ulong Value) MapClockSourceKindIdent(Stm32H7RtcClockSource src) => src switch
    {
        Stm32H7RtcClockSource.Lse => ("OS_RTC_CLK_LSE", 1UL),
        Stm32H7RtcClockSource.Lsi => ("OS_RTC_CLK_LSI", 2UL),
        Stm32H7RtcClockSource.HseDiv => ("OS_RTC_CLK_HSE_DIV", 3UL),
        _ => ("OS_RTC_CLK_UNKNOWN", 0UL)
    };

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            // 1. APB4 RTCAPB register interface clock gate (always-on, IsSessionParked = false)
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

            // 2. NVIC RTC_Alarm_IRQn (41) via shared IRQ provider
            var irqCfg = new CStruct(
                Stm32H7Providers.Irq.ConfigType,
                [
                    new CField("irqn", new CIdent(Instance.AlarmIrqMacro, HalHeader, unchecked((ulong)(long)Instance.AlarmInterruptNumber), CIntKind.I32)),
                    new CField("priority", new CInt(NvicPriority, CIntKind.U8))
                ]);
            yield return new ResourceUse(
                Stm32H7Providers.Irq,
                irqCfg,
                [new ResourceKey("irq", $"IRQ:{Instance.AlarmInterruptNumber}")]);
        }
    }

    public override CValue HwConfig
    {
        get
        {
            ResolveClockParams(BoundClock, out uint clkHz, out var halSrc, out ushort predivA, out ushort predivS, out _);
            var lseDrive = MapLseDriveIdent(LseDrive);
            var srcKind = MapClockSourceKindIdent(EffectiveClockSource);

            return new CStruct(
                Driver.ConfigType,
                [
                    new CField("instance", new CIdent(Instance.RegisterBaseMacro, HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
                    new CField("clock_hz", new CInt(clkHz, CIntKind.U32)),
                    new CField("hal_clock_source", new CIdent(halSrc.Macro, HalHeader, halSrc.Value, CIntKind.U32)),
                    new CField("lse_drive", new CIdent(lseDrive.Macro, HalHeader, lseDrive.Value, CIntKind.U32)),
                    new CField("asynch_prediv", new CInt(predivA, CIntKind.U16)),
                    new CField("synch_prediv", new CInt(predivS, CIntKind.U16)),
                    new CField("lse_startup_timeout_ms", new CInt(LseStartupTimeoutMs, CIntKind.U16)),
                    new CField("clock_source_kind", new CIdent(srcKind.Macro, RtcPublicHeader, srcKind.Value, CIntKind.U8)),
                    new CField("fallback_to_lsi", new CBool(FallbackToLsi))
                ]);
        }
    }

    public override void Validate(ValidationContext ctx)
    {
        base.Validate(ctx);
        var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"RTC peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u ||
            Instance.AlarmInterruptNumber < 0 ||
            string.IsNullOrWhiteSpace(Instance.RegisterBaseMacro) ||
            string.IsNullOrWhiteSpace(Instance.AlarmIrqMacro) ||
            string.IsNullOrWhiteSpace(Instance.BusGroupMacro) ||
            string.IsNullOrWhiteSpace(Instance.BusPeriphMacro))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"RTC peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        ctx.Claim(new ResourceKey("rtc", Instance.Name), Source, Name, "OSCFG_RESOURCE_CONFLICT");

        if (ClockSource.HasValue && !Enum.IsDefined(ClockSource.Value))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"RTC '{Name}' ClockSource ({ClockSource.Value}) is not a valid Stm32H7RtcClockSource value.");
        }

        if (!Enum.IsDefined(LseDrive))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"RTC '{Name}' LseDrive ({LseDrive}) is not a valid Stm32H7RtcLseDrive value.");
        }

        if (LseStartupTimeoutMs is < MinLseStartupTimeoutMs or > MaxLseStartupTimeoutMs)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"RTC '{Name}' LseStartupTimeoutMs ({LseStartupTimeoutMs}) must be within [{MinLseStartupTimeoutMs}..{MaxLseStartupTimeoutMs}].");
        }

        Stm32H7Providers.ValidateNvicPriority(ctx, Source, $"RTC '{Name}' NvicPriority", NvicPriority);

        if (EffectiveClockSource == Stm32H7RtcClockSource.Lse)
        {
            ctx.Claim(new ResourceKey("pin", "PC14"), Source, Name, "OSCFG_PIN_CONFLICT");
            ctx.Claim(new ResourceKey("pin", "PC15"), Source, Name, "OSCFG_PIN_CONFLICT");
        }

        ValidateClockPlanCore(clockPlan, ctx);
    }

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);

        if (ReferenceEquals(plan, BoundClock))
            return;

        ValidateClockPlanCore(plan, ctx);
    }

    internal static void ValidateAlsoSupportClock(
        Stm32H7FirmwareClockContext fwClock,
        SourceRef source,
        ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(fwClock);
        ArgumentNullException.ThrowIfNull(source);
        ArgumentNullException.ThrowIfNull(ctx);

        if (fwClock.HasZeroDivider)
            return;

        uint pclk4Hz = fwClock.Plan.Pclk4Hz;
        ulong minPclk4Hz = 7UL * LsiClockHz;
        if (pclk4Hz < minPclk4Hz)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"Firmware.AlsoSupport includes {DriverRef.ConfigSymbol}, which violates RM0433 shadow-register clock ratio: APB4 PCLK4 ({pclk4Hz} Hz) must be >= 7 * LSI ({minPclk4Hz} Hz).");
        }
    }

    private void ValidateClockPlanCore(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        if (plan.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"RTC '{Name}' cannot validate APB4/RTC clock ratio because the clock plan contains a zero divider.");
            return;
        }

        if (EffectiveClockSource == Stm32H7RtcClockSource.Lse && !plan.HasLseCrystal)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"RTC '{Name}' selects ClockSource=Lse but board Clock.HasLseCrystal is false.");
        }

        if (!ResolveClockParams(plan, out uint rtcClkHz, out _, out _, out _, out string? errReason))
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", errReason!);
            return;
        }

        uint pclk4Hz = plan.Pclk4Hz;
        ulong minPclk4Hz = 7UL * rtcClkHz;
        if (pclk4Hz < minPclk4Hz)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"RTC '{Name}' violates RM0433 shadow-register clock ratio: APB4 PCLK4 ({pclk4Hz} Hz) must be >= 7 * RTCCLK ({minPclk4Hz} Hz).");
        }
    }

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        RtcFamily.Support(DriverRef, maxDevices, file: file, member: member);
}
