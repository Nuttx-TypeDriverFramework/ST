using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public sealed record Sdmmc : SdmmcSlotNodeBase, IStm32H7ClockConsumer
{
    public const uint IdentCeilingHz = 400_000u;
    public const uint MaxClkDiv = 0x3FFu;
    public const uint Max25BitSectorAlignedBytes = 0x01FFFE00u; // 65535u * 512u

    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string SdmmcHeader = "<arch/chip/stm32h7_sdmmc.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CStruct SdmmcDriverConfigSchema = new(
        new CType("stm32h7_sdmmc_driver_config_t", SdmmcHeader),
        [
            new CField("instance", new CInt(0UL, CIntKind.UIntPtr)),
            new CField("instance_number", new CInt(2, CIntKind.U32)),
            new CField("idma_master_id", new CInt(PartSelection.Sdmmc2IdmaMasterId, CIntKind.U8)),
            new CField("bus_width", MapBusWidth(SdmmcBusWidth.Width4Bit)),
            new CField("media_policy", MapMediaPolicy(SdmmcMediaPolicy.SdOnly)),
            new CField("irq_priority", new CInt(8, CIntKind.U8)),
            new CField("removable", new CBool(true)),
            new CField("cd_active_low", new CBool(true)),
            new CField("wp_active_low", new CBool(false)),
            new CField("cd_pin", new CInt(Stm32H7PinSpec.None, CIntKind.Hex32)),
            new CField("wp_pin", new CInt(Stm32H7PinSpec.None, CIntKind.Hex32))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_sdmmc_driver",
        Compatible: "st,stm32h7-sdmmc",
        Header: SdmmcHeader,
        ConfigSymbol: "STM32H7_SDMMC",
        Family: BlockFamily.Ref,
        ConfigSchema: SdmmcDriverConfigSchema,
        SupportsPoll: true,
        SupportsIrq: true,
        SupportsDma: true,
        SupportedMasterMask: (1UL << (int)PartSelection.Sdmmc1IdmaMasterId) | (1UL << (int)PartSelection.Sdmmc2IdmaMasterId),
        PrivStateType: new CType("stm32h7_sdmmc_priv_storage", SdmmcHeader));

    public Sdmmc(
        string name,
        SDMMCPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, null, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    public SDMMCPeripheral Instance { get; init; }
    public required ChipPin Ck { get; init; }
    public required ChipPin Cmd { get; init; }
    public required IReadOnlyList<ChipPin> Data { get; init; }
    public PinSignal<ChipPin>? CardDetect { get; init; }
    public PinSignal<ChipPin>? WriteProtect { get; init; }
    public InternalIo Transfer { get; init; } = Io.Dma();
    public PinPull BusPull { get; init; } = PinPull.Up;
    public PinSpeed PinSpeed { get; init; } = PinSpeed.VeryHigh;
    public byte IrqPriority { get; init; } = 8;

    private PartSelection? BoundPart { get; init; }
    private Stm32H7ClockPlan? BoundClock { get; init; }

    public PartSelection Part => BoundPart ?? Instance.Part;
    public bool IsBound => BoundClock is not null;

    public ChipPin? Cd => CardDetect?.Pin;
    public bool CdActiveLow => CardDetect?.IsActiveLow ?? true;
    public ChipPin? Wp => WriteProtect?.Pin;
    public bool WpActiveLow => WriteProtect?.IsActiveLow ?? false;

    public override TransportMode Transport => Transfer.Mode;
    public override SdmmcBusWidth BusWidth => Data?.Count switch
    {
        1 => SdmmcBusWidth.Width1Bit,
        8 => SdmmcBusWidth.Width8Bit,
        _ => SdmmcBusWidth.Width4Bit
    };

    private uint? ResolvedIdmaMasterId =>
        Transport == TransportMode.Dma && Instance.IdmaMasterId > 0u ? Instance.IdmaMasterId : null;

    protected override IChip Chip => Part;
    protected override uint? TxDmaMasterId => ResolvedIdmaMasterId;
    protected override uint? RxDmaMasterId => ResolvedIdmaMasterId;
    protected override ushort TxDmaAlignBytes => 4;
    protected override ushort RxDmaAlignBytes => 4;
    protected override uint TxDmaMaxStepBytes => Max25BitSectorAlignedBytes;
    protected override uint RxDmaMaxStepBytes => Max25BitSectorAlignedBytes;
    public override DriverRef Driver => DriverRef;

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        var clone = (Sdmmc)base.Bind(ctx);
        if (ctx.IsRemapOnly)
            return clone;

        var part = Stm32H7BindHelpers.BindPart(ctx, Source, Name);
        var clock = Stm32H7BindHelpers.BindClock(ctx, Source, Name);
        return clone with { BoundPart = part, BoundClock = clock };
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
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

            if (Ck is not null && Cmd is not null && Data is { Count: 1 or 4 or 8 } && Data.All(static p => p is not null))
            {
                var pins = new List<CValue>(12)
                {
                    BuildCkPinSpec(),
                    BuildBusPinSpec(Cmd, Instance.Name + "_CMD"),
                };
                var pinKeys = new List<ResourceKey>(12)
                {
                    new("pin", Ck.GpioName),
                    new("pin", Cmd.GpioName),
                };

                for (int i = 0; i < Data.Count; i++)
                {
                    var dp = Data[i];
                    pins.Add(BuildBusPinSpec(dp, $"{Instance.Name}_D{i}"));
                    pinKeys.Add(new ResourceKey("pin", dp.GpioName));
                }

                if (Cd is { } cdPin)
                {
                    pins.Add(BuildDetectPinSpec(cdPin, CdActiveLow, exti: Removable));
                    pinKeys.Add(new ResourceKey("pin", cdPin.GpioName));
                    if (Removable)
                    {
                        pinKeys.Add(new ResourceKey("exti-line", $"EXTI{cdPin.Line}"));
                    }
                }

                if (Wp is { } wpPin)
                {
                    pins.Add(BuildDetectPinSpec(wpPin, WpActiveLow, exti: false));
                    pinKeys.Add(new ResourceKey("pin", wpPin.GpioName));
                }

                var pinCfg = Stm32H7Providers.BuildGpioConfig(pins);
                yield return new ResourceUse(Stm32H7Providers.Gpio, pinCfg, pinKeys);
            }

            if (Transport != TransportMode.Poll)
            {
                var irqCfg = new CStruct(
                    Stm32H7Providers.Irq.ConfigType,
                    [
                        new CField("irqn", new CIdent(Instance.Name + "_IRQn", HalHeader, unchecked((ulong)(long)Instance.InterruptNumber), CIntKind.I32)),
                        new CField("priority", new CInt(IrqPriority, CIntKind.U8))
                    ]);
                yield return new ResourceUse(
                    Stm32H7Providers.Irq,
                    irqCfg,
                    [new ResourceKey("irq", $"IRQ:{Instance.InterruptNumber}")]);
            }
        }
    }

    public override CValue HwConfig => new CStruct(
        Driver.ConfigType,
        [
            new CField("instance", new CIdent(Instance.InstanceMacro + "_BASE", HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
            new CField("instance_number", new CInt(Instance.InstanceNumber, CIntKind.U32)),
            new CField("idma_master_id", new CInt(Instance.IdmaMasterId, CIntKind.U8)),
            new CField("bus_width", MapBusWidth(BusWidth)),
            new CField("media_policy", MapMediaPolicy(Media)),
            new CField("irq_priority", new CInt(IrqPriority, CIntKind.U8)),
            new CField("removable", new CBool(Removable)),
            new CField("cd_active_low", new CBool(CdActiveLow)),
            new CField("wp_active_low", new CBool(WpActiveLow)),
            new CField("cd_pin", Cd is { } cdPin ? BuildDetectPinSpec(cdPin, CdActiveLow, exti: Removable) : new CInt(Stm32H7PinSpec.None, CIntKind.Hex32)),
            new CField("wp_pin", Wp is { } wpPin ? BuildDetectPinSpec(wpPin, WpActiveLow, exti: false) : new CInt(Stm32H7PinSpec.None, CIntKind.Hex32))
        ]);

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);

        var clk = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
        uint fwSdmmcHz = plan.SdmmcKernelHz(Instance);
        if (fwSdmmcHz == 0u)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"SDMMC '{Name}' ({Instance.Name}) requires an enabled firmware SDMMC kernel clock (SdmmcSource = Pll1Q or Pll2R), got 0 Hz.");
            return;
        }
        var profile = plan.LineProfile ?? Part.LineProfile;
        uint maxKernelHz = profile.MaxSdmmcKernelHz;
        if (fwSdmmcHz > maxKernelHz)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"SDMMC '{Name}' ({Instance.Name}) firmware kernel clock ({fwSdmmcHz} Hz) exceeds {profile.LineName} limit ({maxKernelHz} Hz).");
            return;
        }
        uint devSdmmcHz = clk.HasZeroDivider() ? fwSdmmcHz : clk.SdmmcKernelHz(Instance);
        if (devSdmmcHz != fwSdmmcHz)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"SDMMC '{Name}' ({Instance.Name}) expects kernel clock {devSdmmcHz} Hz, which conflicts with firmware SDMMC clock {fwSdmmcHz} Hz compiled from the main board.");
        }
    }

    internal static void ValidateAlsoSupportClock(
        Stm32H7FirmwareClockContext fwClock,
        SourceRef source,
        ValidationContext ctx)
    {
        uint fwSdmmcHz = fwClock.Plan.SdmmcKerHz;
        uint maxKernelHz = fwClock.Plan.MaxSdmmcKernelHz;
        if (fwSdmmcHz == 0u)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                "Firmware.AlsoSupport includes STM32H7_SDMMC, which requires an enabled firmware SDMMC kernel clock (SdmmcSource = Pll1Q or Pll2R), got 0 Hz.");
        }
        else if (fwSdmmcHz > maxKernelHz)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"Firmware.AlsoSupport includes STM32H7_SDMMC, but firmware SDMMC kernel clock ({fwSdmmcHz} Hz) exceeds {fwClock.Plan.LineProfile?.LineName ?? "STM32H7"} limit ({maxKernelHz} Hz).");
        }
    }

    public override void Validate(ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(ctx);
        var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
        base.Validate(ctx);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"SDMMC peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u || Instance.IdmaMasterId == 0u)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"SDMMC peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        if (Ck is null || Cmd is null)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"SDMMC slot '{Name}' requires non-null Ck and Cmd pins.");
        }

        bool validDataList = Data is { Count: 1 or 4 or 8 } && Data.All(static p => p is not null);
        if (!validDataList)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"SDMMC slot '{Name}' Data pin list must contain 1, 4, or 8 non-null pins (got {Data?.Count ?? 0}).");
        }

        if (CardDetect is { Pin: null })
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"SDMMC slot '{Name}' CardDetect signal must not have a null pin.");
        }

        if (WriteProtect is { Pin: null })
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"SDMMC slot '{Name}' WriteProtect signal must not have a null pin.");
        }

        var seenGpioLines = new HashSet<string>(StringComparer.Ordinal);
        void CheckDistinctAndPart(ChipPin pin, string role)
        {
            if (!ReferenceEquals(pin.Part, Part))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"Pin '{pin.Name}' ({role}) belongs to '{pin.Part.Part}', expected '{Part.Part}'.");
            }
            if (!seenGpioLines.Add(pin.GpioName))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"SDMMC slot '{Name}' reuses GPIO line '{pin.GpioName}' across multiple signals ({role}).");
            }
        }

        void ValidateAfBusPin(ChipPin? pin, string suffix)
        {
            if (pin is null)
                return;

            string sig = Instance.Name + suffix;
            CheckDistinctAndPart(pin, sig);

            if (pin.IsAnalogSwitchPad)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"SDMMC slot '{Name}' high-speed signal '{sig}' cannot use analog-switch pad '{pin.Name}'; use direct digital pad '{pin.GpioName}'.");
                return;
            }

            if (!ReferenceEquals(pin.Part, Part))
                return;

            if (!pin.Signals.Contains(sig))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"Pin '{pin.Name}' does not support signal '{sig}' on {Part.Part} ({Part.Package}).");
                return;
            }

            try
            {
                _ = pin.AlternateFunction(sig);
            }
            catch (InvalidDataException ex)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
            }
        }

        ValidateAfBusPin(Ck, "_CK");
        ValidateAfBusPin(Cmd, "_CMD");
        if (validDataList && Data is not null)
        {
            for (int i = 0; i < Data.Count; i++)
            {
                ValidateAfBusPin(Data[i], $"_D{i}");
            }
        }

        if (Cd is { } cdPin)
        {
            CheckDistinctAndPart(cdPin, "CD");
            if (cdPin.IsAnalogSwitchPad)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"SDMMC slot '{Name}' card-detect pin cannot use analog-switch pad '{cdPin.Name}'; use '{cdPin.GpioName}'.");
            }
        }

        if (Wp is { } wpPin)
        {
            CheckDistinctAndPart(wpPin, "WP");
            if (wpPin.IsAnalogSwitchPad)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"SDMMC slot '{Name}' write-protect pin cannot use analog-switch pad '{wpPin.Name}'; use '{wpPin.GpioName}'.");
            }
        }

        if (!Enum.IsDefined(BusPull) || !Enum.IsDefined(PinSpeed))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"SDMMC slot '{Name}' has an invalid GPIO electrical configuration.");
        }

        Stm32H7Providers.ValidateNvicPriority(ctx, Source, $"SDMMC slot '{Name}' ({Instance.Name}) NVIC priority", IrqPriority);

        if (clockPlan.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"SDMMC slot '{Name}' cannot compute kernel frequency because the clock plan contains a zero divider.");
        }
        else
        {
            try
            {
                clockPlan.Validate();
                uint kernelHz = clockPlan.SdmmcKernelHz(Instance);
                uint maxKernelHz = Part.LineProfile.MaxSdmmcKernelHz;
                if (kernelHz == 0u)
                {
                    ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                        $"SDMMC slot '{Name}' ({Instance.Name}) kernel clock is 0 Hz; configure ClockPlan.SdmmcSource = SdmmcClockSource.Pll1Q or Pll2R.");
                }
                else if (kernelHz > maxKernelHz)
                {
                    ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                        $"SDMMC slot '{Name}' ({Instance.Name}) kernel clock ({kernelHz} Hz) exceeds {Part.LineProfile.LineName} limit ({maxKernelHz} Hz).");
                }
                else
                {
                    uint minDividedHz = (uint)(((ulong)kernelHz + (2UL * MaxClkDiv) - 1UL) / (2UL * MaxClkDiv));
                    if (minDividedHz > IdentCeilingHz)
                    {
                        ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                            $"SDMMC slot '{Name}' ({Instance.Name}) kernel clock ({kernelHz} Hz) cannot divide down to <= {IdentCeilingHz} Hz identification clock (minimum reachable is {minDividedHz} Hz).");
                    }
                    else if (MaxHz > 0u && MaxHz < minDividedHz)
                    {
                        ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                            $"SDMMC slot '{Name}' MaxHz ({MaxHz} Hz) is below minimum reachable SDMMC_CK ({minDividedHz} Hz) at kernel clock {kernelHz} Hz.");
                    }
                }
            }
            catch (InvalidDataException ex)
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
            }
        }
    }

    private CInt BuildCkPinSpec()
    {
        uint af = TryLookupAf(Ck, Instance.Name + "_CK");
        return Stm32H7Providers.BuildPinSpec(
            Ck,
            alternate: af,
            mode: Stm32H7GpioPinMode.AlternatePushPull,
            pull: PinPull.None,
            speed: PinSpeed);
    }

    private CInt BuildBusPinSpec(ChipPin pin, string signal)
    {
        uint af = TryLookupAf(pin, signal);
        return Stm32H7Providers.BuildPinSpec(
            pin,
            alternate: af,
            mode: Stm32H7GpioPinMode.AlternatePushPull,
            pull: BusPull,
            speed: PinSpeed);
    }

    private static CInt BuildDetectPinSpec(ChipPin pin, bool activeLow, bool exti) =>
        new(Stm32H7PinSpec.Pack(
                pin,
                af: 0u,
                mode: Stm32H7GpioPinMode.Input,
                pull: activeLow ? PinPull.Up : PinPull.Down,
                speed: PinSpeed.Low,
                exti: exti),
            CIntKind.Hex32);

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
        TransportMode transport = TransportMode.Dma,
        uint? bounceSectors = null,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        SdmmcSlotNodeBase.Support(
            DriverRef,
            maxDevices,
            transport,
            bounceSectors,
            file,
            member);
}
