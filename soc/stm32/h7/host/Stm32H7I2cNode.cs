using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;
using ST.STM32.STM32H7.STM32H723;

namespace ST.STM32.STM32H7.Host;

public enum I2cPinSpeed { Low = 0, Medium = 1, High = 2, VeryHigh = 3 }

public readonly record struct I2cNvic(byte I2c = 8, byte RxDma = 8, byte TxDma = 8)
{
    public I2cNvic() : this(8, 8, 8) { }
}

public sealed class Stm32H7I2cNode : I2cBusNodeBase, IStm32H7ClockConsumer
{
    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string I2cHeader = "<arch/chip/stm32h7_i2c.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CStruct I2cDriverConfigSchema = new(
        new CType("stm32h7_i2c_driver_config_t", I2cHeader),
        [
            new CField("instance", new CIdent("I2C3_BASE", HalHeader, 0x40005C00UL, CIntKind.UIntPtr)),
            new CField("instance_number", new CInt(3, CIntKind.U32)),
            new CField("timingr", new CInt(0, CIntKind.Hex32)),
            new CField("speed_hz", new CInt(400_000, CIntKind.U32)),
            new CField("dnf", new CInt(0, CIntKind.U8)),
            new CField("analog_filter", new CBool(true)),
            new CField("fm_plus", new CBool(false))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_i2c_driver",
        Compatible: "st,stm32h7-i2c",
        Header: I2cHeader,
        ConfigSymbol: "STM32H7_I2C",
        Family: I2cFamily.Ref,
        ConfigSchema: I2cDriverConfigSchema,
        SupportedMasterMask: (1UL << (int)PartSelection.Dma1MasterId) |
                             (1UL << (int)PartSelection.Dma2MasterId) |
                             (1UL << (int)PartSelection.BdmaMasterId),
        PrivStateType: new CType("stm32h7_i2c_priv_storage", I2cHeader));

    public PartSelection Part { get; }
    public Stm32H7ClockPlanAdapter ClockPlan { get; }
    public I2CPeripheral Instance { get; }
    public ChipPin Scl { get; }
    public ChipPin Sda { get; }
    public I2cPullUp PullUp { get; }
    public uint RiseTimeNs { get; }
    public uint FallTimeNs { get; }
    public bool AnalogFilter { get; }
    public byte Dnf { get; }
    public I2cPinSpeed PinSpeed { get; }
    public ChipDmaStream? RxDma { get; }
    public ChipDmaStream? TxDma { get; }
    public Stm32H7DmaPriority RxDmaPriority { get; }
    public Stm32H7DmaPriority TxDmaPriority { get; }
    public I2cNvic Nvic { get; }
    public bool FastModePlus => SpeedHz > I2cFamily.FastModeMaxHz;

    public Stm32H7I2cNode(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clockPlan,
        I2CPeripheral instance,
        ChipPin scl,
        ChipPin sda,
        uint speedHz = I2cFamily.StandardModeMaxHz,
        I2cPullUp pullUp = I2cPullUp.External,
        uint riseTimeNs = 100,
        uint fallTimeNs = 20,
        TransportMode transport = TransportMode.Irq,
        ChipDmaStream? rxDma = null,
        ChipDmaStream? txDma = null,
        bool autoRecover = true,
        uint maxSessions = 8,
        bool analogFilter = true,
        byte dnf = 0,
        I2cPinSpeed pinSpeed = I2cPinSpeed.High,
        Stm32H7DmaPriority rxDmaPriority = Stm32H7DmaPriority.Medium,
        Stm32H7DmaPriority txDmaPriority = Stm32H7DmaPriority.Medium,
        I2cNvic? nvic = null,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(
            name,
            speedHz,
            transport,
            maxSessions,
            autoRecover,
            source,
            callerFile,
            callerMember)
    {
        ArgumentNullException.ThrowIfNull(part);
        ArgumentNullException.ThrowIfNull(clockPlan);
        ArgumentNullException.ThrowIfNull(instance);
        ArgumentNullException.ThrowIfNull(scl);
        ArgumentNullException.ThrowIfNull(sda);

        Part = part;
        ClockPlan = clockPlan;
        Instance = instance;
        Scl = scl;
        Sda = sda;
        PullUp = pullUp;
        RiseTimeNs = riseTimeNs;
        FallTimeNs = fallTimeNs;
        AnalogFilter = analogFilter;
        Dnf = dnf;
        PinSpeed = pinSpeed;
        RxDma = rxDma;
        TxDma = txDma;
        RxDmaPriority = rxDmaPriority;
        TxDmaPriority = txDmaPriority;
        Nvic = nvic ?? new I2cNvic(8, 8, 8);
    }

    protected override IChip Chip => Part;
    protected override uint? TxDmaMasterId => Transport == TransportMode.Dma ? TxDma?.Controller.MasterId : null;
    protected override uint? RxDmaMasterId => Transport == TransportMode.Dma ? RxDma?.Controller.MasterId : null;
    protected override ushort TxDmaAlignBytes => 1;
    protected override ushort RxDmaAlignBytes => 1;
    protected override uint TxDmaMaxStepBytes => 65535u;
    protected override uint RxDmaMaxStepBytes => 65535u;
    public override DriverRef Driver => DriverRef;

    public uint SolvedTimingR
    {
        get
        {
            if (ClockPlan.HasZeroDivider())
                return 0u;
            try
            {
                uint kernelHz = ClockPlan.Plan.I2cKernelHz(Instance);
                return Stm32H7I2cTimingSolver.TrySolve(
                    kernelHz, SpeedHz, RiseTimeNs, FallTimeNs, AnalogFilter, Dnf, out var sol, out _)
                    ? sol.TimingR
                    : 0u;
            }
            catch (InvalidDataException)
            {
                return 0u;
            }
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
                    new CField("hal_periph_clk", new CIdent(Instance.PeriphClkMacro, HalHeader, Instance.PeriphClkVal, CIntKind.U64))
                ]);
            yield return new ResourceUse(
                Stm32H7Providers.Rcc,
                clockCfg,
                [
                    new ResourceKey("clock", Instance.Name),
                    new ResourceKey("clock-gate", $"{Instance.BusGroupVal}:0x{Instance.BusPeriphVal:X}")
                ]);

            var pinCfg = Stm32H7Providers.BuildGpioConfig(
            [
                BuildI2cPinSpec(Scl, Instance.Name + "_SCL"),
                BuildI2cPinSpec(Sda, Instance.Name + "_SDA")
            ]);
            yield return new ResourceUse(
                Stm32H7Providers.Gpio,
                pinCfg,
                [
                    new ResourceKey("pin", Scl.GpioName),
                    new ResourceKey("pin", Sda.GpioName)
                ]);

            if (Transport != TransportMode.Poll)
            {
                // Index 0: EV IRQ, Index 1: ER IRQ (identical priority sharing port->lock)
                var evIrqCfg = new CStruct(
                    Stm32H7Providers.Irq.ConfigType,
                    [
                        new CField("irqn", new CIdent(Instance.Name + "_EV_IRQn", HalHeader, unchecked((ulong)(long)Instance.EvInterruptNumber), CIntKind.I32)),
                        new CField("priority", new CInt(Nvic.I2c, CIntKind.U8))
                    ]);
                yield return new ResourceUse(
                    Stm32H7Providers.Irq,
                    evIrqCfg,
                    [new ResourceKey("irq", $"IRQ:{Instance.EvInterruptNumber}")]);

                var erIrqCfg = new CStruct(
                    Stm32H7Providers.Irq.ConfigType,
                    [
                        new CField("irqn", new CIdent(Instance.Name + "_ER_IRQn", HalHeader, unchecked((ulong)(long)Instance.ErInterruptNumber), CIntKind.I32)),
                        new CField("priority", new CInt(Nvic.I2c, CIntKind.U8))
                    ]);
                yield return new ResourceUse(
                    Stm32H7Providers.Irq,
                    erIrqCfg,
                    [new ResourceKey("irq", $"IRQ:{Instance.ErInterruptNumber}")]);
            }

            if (Transport == TransportMode.Dma && Instance.HasDmaRequests)
            {
                if (RxDma is { } rxStream)
                {
                    yield return new ResourceUse(
                        Stm32H7Providers.Dma,
                        Stm32H7Providers.BuildDmaRoute(
                            rxStream, Instance.RxDmaRequestMacro, Instance.RxDmaRequestNumber, RxDmaPriority, Nvic.RxDma),
                        [
                            new ResourceKey("dma-stream", $"{rxStream.Controller.Name}.{(rxStream.IsBdma ? "CH" : "S")}{rxStream.Number}"),
                            new ResourceKey("irq", $"IRQ:{rxStream.InterruptNumber}")
                        ]);
                }

                if (TxDma is { } txStream)
                {
                    yield return new ResourceUse(
                        Stm32H7Providers.Dma,
                        Stm32H7Providers.BuildDmaRoute(
                            txStream, Instance.TxDmaRequestMacro, Instance.TxDmaRequestNumber, TxDmaPriority, Nvic.TxDma),
                        [
                            new ResourceKey("dma-stream", $"{txStream.Controller.Name}.{(txStream.IsBdma ? "CH" : "S")}{txStream.Number}"),
                            new ResourceKey("irq", $"IRQ:{txStream.InterruptNumber}")
                        ]);
                }
            }
        }
    }

    public override CValue HwConfig => new CStruct(
        Driver.ConfigType,
        [
            new CField("instance", new CIdent(Instance.InstanceMacro + "_BASE", HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
            new CField("instance_number", new CInt(Instance.InstanceNumber, CIntKind.U32)),
            new CField("timingr", new CInt(SolvedTimingR, CIntKind.Hex32)),
            new CField("speed_hz", new CInt(SpeedHz, CIntKind.U32)),
            new CField("dnf", new CInt(Dnf, CIntKind.U8)),
            new CField("analog_filter", new CBool(AnalogFilter)),
            new CField("fm_plus", new CBool(FastModePlus))
        ]);

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);

        uint fwI2cHz = plan.I2cKernelHz(Instance);
        if (fwI2cHz == 0u)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"I2C bus '{Name}' ({Instance.Name}) requires a non-zero firmware I2C kernel clock, got 0 Hz.");
            return;
        }

        uint devI2cHz = ClockPlan.HasZeroDivider() ? fwI2cHz : ClockPlan.Plan.I2cKernelHz(Instance);
        if (devI2cHz != fwI2cHz)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"I2C bus '{Name}' ({Instance.Name}) expects kernel clock {devI2cHz} Hz, which conflicts with firmware I2C clock {fwI2cHz} Hz compiled from the main board.");
            return;
        }

        if (!Stm32H7I2cTimingSolver.TrySolve(
                fwI2cHz, SpeedHz, RiseTimeNs, FallTimeNs, AnalogFilter, Dnf, out _, out string err))
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"I2C bus '{Name}' ({Instance.Name}) cannot solve TIMINGR against firmware clock {fwI2cHz} Hz: {err}");
        }
    }

    internal static void ValidateAlsoSupportClock(
        Stm32H7FirmwareClockContext fwClock,
        SourceRef source,
        ValidationContext ctx)
    {
        if (fwClock.Plan.I2c1235KerHz == 0u && fwClock.Plan.I2c4KerHz == 0u)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                "Firmware.AlsoSupport reserves STM32H7_I2C, but neither I2C1235 nor I2C4 kernel clock is active in ClockPlan.");
        }
    }

    public override void Validate(ValidationContext ctx)
    {
        base.Validate(ctx);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"I2C peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Scl.GpioName == Sda.GpioName)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"I2C bus '{Name}' SCL and SDA must use distinct GPIO lines.");
        }

        foreach (var (pin, sig) in new[]
        {
            (Scl, Instance.Name + "_SCL"),
            (Sda, Instance.Name + "_SDA")
        })
        {
            if (!ReferenceEquals(pin.Part, Part))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"Pin '{pin.Name}' belongs to '{pin.Part.Part}', expected '{Part.Part}'.");
                continue;
            }

            if (!pin.Signals.Contains(sig))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"Pin '{pin.Name}' does not support signal '{sig}' on {Part.Part} ({Part.Package}).");
                continue;
            }

            try
            {
                _ = pin.AlternateFunction(sig);
            }
            catch (InvalidDataException ex)
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT", Stm32H7ClockPlanAdapter.StripOscfgPrefix(ex.Message));
            }
        }

        if (!Enum.IsDefined(PullUp))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"I2C bus '{Name}' has an invalid pull-up mode ({PullUp}).");
        }
        else if (PullUp == I2cPullUp.InternalWeak && SpeedHz > I2cFamily.StandardModeMaxHz)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"I2C bus '{Name}' uses I2cPullUp.InternalWeak, which is forbidden above 100 kHz (requested {SpeedHz} Hz); use external pull-up resistors.");
        }

        if (FastModePlus)
        {
            if (!Part.IsFmPlusCapablePin(Scl))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"I2C bus '{Name}' Fast-mode Plus ({SpeedHz} Hz) requires an FT_f pin for SCL, but '{Scl.Name}' is not FM+ capable.");
            }
            if (!Part.IsFmPlusCapablePin(Sda))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                    $"I2C bus '{Name}' Fast-mode Plus ({SpeedHz} Hz) requires an FT_f pin for SDA, but '{Sda.Name}' is not FM+ capable.");
            }
        }

        if (!Enum.IsDefined(PinSpeed))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"I2C bus '{Name}' has an invalid GPIO speed ({PinSpeed}).");
        }

        if (Dnf > Stm32H7I2cTimingSolver.MaxDnf)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"I2C bus '{Name}' DNF ({Dnf}) must be within 0..{Stm32H7I2cTimingSolver.MaxDnf}.");
        }

        if (!Enum.IsDefined(RxDmaPriority) || !Enum.IsDefined(TxDmaPriority))
        {
            ctx.Error(Source, "OSCFG_DMA_EXHAUSTED",
                $"I2C bus '{Name}' has an invalid DMA priority.");
        }

        if (Transport != TransportMode.Poll)
        {
            CheckNvicPriority(ctx, Nvic.I2c, $"{Instance.Name} EV/ER IRQ");
        }

        if (Transport == TransportMode.Dma)
        {
            if (!Instance.HasDmaRequests)
            {
                ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                    $"I2C peripheral '{Instance.Name}' on {Part.Part} does not support DMA requests.");
            }

            if (RxDma is null || TxDma is null)
            {
                ctx.Error(Source, "OSCFG_DMA_EXHAUSTED",
                    $"I2C bus '{Name}' uses TransportMode.Dma and requires both rxDma and txDma streams/channels.");
            }
            else
            {
                if (!ReferenceEquals(RxDma.Controller.Part, Part) || !ReferenceEquals(TxDma.Controller.Part, Part))
                {
                    ctx.Error(Source, "OSCFG_DMA_EXHAUSTED",
                        $"I2C bus '{Name}' DMA streams/channels must belong to '{Part.Part}'.");
                }
                else if (Instance.UsesBdma)
                {
                    if (!RxDma.IsBdma || !TxDma.IsBdma)
                    {
                        ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                            $"I2C bus '{Name}' ({Instance.Name}) resides in D3 domain and requires BDMA channels, got '{RxDma.Controller.Name}' / '{TxDma.Controller.Name}'.");
                    }
                }
                else if (RxDma.IsBdma || TxDma.IsBdma ||
                         (RxDma.Controller != Part.DMA1 && RxDma.Controller != Part.DMA2) ||
                         (TxDma.Controller != Part.DMA1 && TxDma.Controller != Part.DMA2))
                {
                    ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                        $"I2C bus '{Name}' ({Instance.Name}) resides in D2 domain and requires DMA1 or DMA2 streams, got '{RxDma.Controller.Name}' / '{TxDma.Controller.Name}'.");
                }

                if (RxDma == TxDma)
                {
                    ctx.Error(Source, "OSCFG_DMA_EXHAUSTED",
                        $"I2C bus '{Name}' RX and TX must use distinct DMA streams/channels.");
                }

                CheckNvicPriority(ctx, Nvic.RxDma, $"{Instance.Name} RX DMA IRQ");
                CheckNvicPriority(ctx, Nvic.TxDma, $"{Instance.Name} TX DMA IRQ");
            }
        }

        if (ClockPlan.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"I2C bus '{Name}' cannot solve TIMINGR because the clock plan contains a zero divider.");
        }
        else
        {
            try
            {
                ClockPlan.Plan.Validate();
                uint kernelHz = ClockPlan.Plan.I2cKernelHz(Instance);
                if (!Stm32H7I2cTimingSolver.TrySolve(
                        kernelHz, SpeedHz, RiseTimeNs, FallTimeNs, AnalogFilter, Dnf, out _, out string solverError))
                {
                    ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                        $"I2C bus '{Name}' ({Instance.Name}): {solverError}");
                }
            }
            catch (InvalidDataException ex)
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", Stm32H7ClockPlanAdapter.StripOscfgPrefix(ex.Message));
            }
        }
    }

    private void CheckNvicPriority(ValidationContext ctx, byte prio, string label)
    {
        if (prio is < 8 or > 15)
        {
            ctx.Error(Source, "OSCFG_IRQ_CONFLICT",
                $"I2C bus '{Name}' {label} NVIC priority ({prio}) must be within kernel-safe range 8..15.");
        }
    }

    private CInt BuildI2cPinSpec(ChipPin pin, string signal)
    {
        uint af = 0u;
        try
        {
            af = pin.AlternateFunction(signal);
        }
        catch (InvalidDataException)
        {
        }

        int pullKind = PullUp == I2cPullUp.InternalWeak ? 1 : 0;
        return Stm32H7Providers.BuildPinSpec(
            pin,
            alternate: af,
            mode: Stm32H7GpioPinMode.AlternateOpenDrain,
            pullKind: pullKind,
            speedKind: (int)PinSpeed,
            initialHigh: true);
    }
}

public static class Stm32H7I2c
{
    public static Stm32H7I2cNode Create(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clockPlan,
        I2CPeripheral instance,
        ChipPin scl,
        ChipPin sda,
        uint speedHz = I2cFamily.StandardModeMaxHz,
        I2cPullUp pullUp = I2cPullUp.External,
        uint riseTimeNs = 100,
        uint fallTimeNs = 20,
        TransportMode transport = TransportMode.Irq,
        ChipDmaStream? rxDma = null,
        ChipDmaStream? txDma = null,
        bool autoRecover = true,
        uint maxSessions = 8,
        bool analogFilter = true,
        byte dnf = 0,
        I2cPinSpeed pinSpeed = I2cPinSpeed.High,
        Stm32H7DmaPriority rxDmaPriority = Stm32H7DmaPriority.Medium,
        Stm32H7DmaPriority txDmaPriority = Stm32H7DmaPriority.Medium,
        I2cNvic? nvic = null,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            name,
            part,
            clockPlan,
            instance,
            scl,
            sda,
            speedHz,
            pullUp,
            riseTimeNs,
            fallTimeNs,
            transport,
            rxDma,
            txDma,
            autoRecover,
            maxSessions,
            analogFilter,
            dnf,
            pinSpeed,
            rxDmaPriority,
            txDmaPriority,
            nvic,
            source,
            callerFile,
            callerMember);

    public static DriverSupport Support(
        uint maxDevices = 1,
        TransportMode transport = TransportMode.Irq,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        I2cFamily.Support(Stm32H7I2cNode.DriverRef, maxDevices, transport, file, member);
}
