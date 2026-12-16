using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public enum UartPinDrive { PushPull, OpenDrain }
public enum Stm32H7DmaPriority { Low = 0, Medium = 1, High = 2, VeryHigh = 3 }

public readonly record struct UartNvic(byte Uart = 8, byte RxDma = 8, byte TxDma = 8)
{
    public UartNvic() : this(8, 8, 8) { }
}

public sealed record Uart : UartNodeBase, IStm32H7ClockConsumer
{
    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string UartHeader = "<arch/chip/stm32h7_uart.h>";
    private const string EarlyUartHeader = "<arch/chip/stm32h7_uart_early.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CType EarlyUartConfigType = new("stm32h7_early_uart_config_t", EarlyUartHeader);

    private static readonly CStruct UartDriverConfigSchema = new(
        new CType("stm32h7_uart_driver_config_t", UartHeader),
        [
            new CField("instance", new CInt(0UL, CIntKind.UIntPtr)),
            new CField("enable_fifo", new CBool(true))
        ]);

    private static readonly uint[] UartPrescalerDivs =
        [1u, 2u, 4u, 6u, 8u, 10u, 12u, 16u, 32u, 64u, 128u, 256u];

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_uart_driver",
        Compatible: "st,stm32h7-uart",
        Header: UartHeader,
        ConfigSymbol: "STM32H7_UART",
        Family: UartFamily.Ref,
        ConfigSchema: UartDriverConfigSchema,
        SupportedMasterMask: (1UL << (int)PartSelection.Dma1MasterId) |
                             (1UL << (int)PartSelection.Dma2MasterId) |
                             (1UL << (int)PartSelection.BdmaMasterId),
        PrivStateType: new CType("stm32h7_uart_priv_storage", UartHeader));

    public Uart(
        string name,
        UartPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, null, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    public UartPeripheral Instance { get; init; }
    public required ChipPin Tx { get; init; }
    public required ChipPin Rx { get; init; }
    public IoMode<ChipDmaStream> TxIo { get; init; } = Io.Irq;
    public IoMode<ChipDmaStream> RxIo { get; init; } = Io.Irq;
    public UartClockSource? KernelSource { get; init; }
    public UartClockSource EffectiveKernelSource =>
        KernelSource ?? (Instance.ClockMuxGroup == UartClockMuxGroup.Lpuart1
            ? UartClockSource.Pclk4
            : Instance.IsApb2 ? UartClockSource.Pclk2 : UartClockSource.Pclk1);
    public uint? ExpectedKernelHz { get; init; }
    public PinPull PinPull { get; init; } = PinPull.Up;
    public UartPinDrive PinDrive { get; init; } = UartPinDrive.PushPull;
    public PinSpeed PinSpeed { get; init; } = PinSpeed.VeryHigh;
    public Stm32H7DmaPriority RxDmaPriority { get; init; } = Stm32H7DmaPriority.Low;
    public Stm32H7DmaPriority TxDmaPriority { get; init; } = Stm32H7DmaPriority.Low;
    public UartNvic Nvic { get; init; } = new(8, 8, 8);

    private PartSelection? BoundPart { get; init; }
    private Stm32H7ClockPlan? BoundClock { get; init; }

    public PartSelection Part => BoundPart ?? Instance.Part;
    public bool IsBound => BoundClock is not null;
    public ChipDmaStream? RxDma => RxIo.Channel;
    public ChipDmaStream? TxDma => TxIo.Channel;

    public override TransportMode TxTransport => TxIo.Mode;
    public override TransportMode RxTransport => RxIo.Mode;
    protected override IChip Chip => Part;
    protected override uint? TxDmaMasterId => TxTransport == TransportMode.Dma ? TxDma?.Controller.MasterId : null;
    protected override uint? RxDmaMasterId =>
        RxTransport == TransportMode.Dma && IsRxEnabled
            ? RxDma?.Controller.MasterId
            : null;
    protected override ushort TxDmaAlignBytes => 1;
    protected override ushort RxDmaAlignBytes => 1;
    protected override uint TxDmaMaxStepBytes => 65535u;
    protected override uint RxDmaMaxStepBytes => 65535u;
    public override DriverRef Driver => DriverRef;

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        var clone = (Uart)base.Bind(ctx);
        if (ctx.IsRemapOnly)
            return clone;

        var part = Stm32H7BindHelpers.BindPart(ctx, Source, Name);
        var clock = Stm32H7BindHelpers.BindClock(ctx, Source, Name);
        return clone with { BoundPart = part, BoundClock = clock };
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    internal CObjectDecl? BuildEarlyUartObject()
    {
        if (Line is null || Line.Baudrate == 0 || Tx is null)
            return null;

        try
        {
            _ = Tx.AlternateFunction(Instance.Name + "_TX");
        }
        catch (InvalidDataException)
        {
            return null;
        }

        var value = new CStruct(
            EarlyUartConfigType,
            [
                new CField("enabled", new CBool(true)),
                new CField("register_base", new CIdent(Instance.InstanceMacro + "_BASE", HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
                new CField("baudrate", new CInt(Line.Baudrate, CIntKind.U32)),
                new CField("bus_group", new CIdent(Instance.BusGroupMacro, VariantHeader, Instance.BusGroupVal, CIntKind.U32)),
                new CField("ll_bus_periph", new CIdent(Instance.BusPeriphMacro, LlBusHeader, Instance.BusPeriphVal, CIntKind.Hex32)),
                new CField("hal_periph_clk", new CIdent(Instance.PeriphClkMacro, HalHeader, Instance.PeriphClkVal, CIntKind.Hex64)),
                new CField("tx_pin", BuildPinSpec(Tx, Instance.Name + "_TX"))
            ]);
        return new CObjectDecl("g_stm32h7_early_uart_config", value);
    }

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

            if (Tx is not null && Rx is not null)
            {
                var pinCfg = Stm32H7Providers.BuildGpioConfig(
                [
                    BuildPinSpec(Tx, Instance.Name + "_TX"),
                    BuildPinSpec(Rx, Instance.Name + "_RX")
                ]);
                yield return new ResourceUse(
                    Stm32H7Providers.Gpio,
                    pinCfg,
                    [new ResourceKey("pin", Tx.GpioName), new ResourceKey("pin", Rx.GpioName)]);
            }

            bool needsUartIrq = TxTransport != TransportMode.Poll || (IsRxEnabled && RxTransport != TransportMode.Poll);
            if (needsUartIrq)
            {
                var irqCfg = new CStruct(
                    Stm32H7Providers.Irq.ConfigType,
                    [
                        new CField("irqn", new CIdent(Instance.Name + "_IRQn", HalHeader, unchecked((ulong)(long)Instance.InterruptNumber), CIntKind.I32)),
                        new CField("priority", new CInt(Nvic.Uart, CIntKind.U8))
                    ]);
                yield return new ResourceUse(
                    Stm32H7Providers.Irq,
                    irqCfg,
                    [new ResourceKey("irq", $"IRQ:{Instance.InterruptNumber}")]);
            }

            if (IsRxEnabled && RxTransport == TransportMode.Dma && RxDma is { } rxStream)
            {
                int rxReq = TryDmaRequest(isRx: true);
                yield return new ResourceUse(
                    Stm32H7Providers.Dma,
                    BuildDmaConfig(rxStream, isRx: true, rxReq, RxDmaPriority, Nvic.RxDma),
                    [
                        new ResourceKey("dma-stream", $"{rxStream.Controller.Name}.{(rxStream.IsBdma ? "CH" : "S")}{rxStream.Number}"),
                        new ResourceKey("irq", $"IRQ:{rxStream.InterruptNumber}")
                    ]);
            }
            if (TxTransport == TransportMode.Dma && TxDma is { } txStream)
            {
                int txReq = TryDmaRequest(isRx: false);
                yield return new ResourceUse(
                    Stm32H7Providers.Dma,
                    BuildDmaConfig(txStream, isRx: false, txReq, TxDmaPriority, Nvic.TxDma),
                    [
                        new ResourceKey("dma-stream", $"{txStream.Controller.Name}.{(txStream.IsBdma ? "CH" : "S")}{txStream.Number}"),
                        new ResourceKey("irq", $"IRQ:{txStream.InterruptNumber}")
                    ]);
            }
        }
    }

    public override CValue HwConfig => new CStruct(
        Driver.ConfigType,
        [
            new CField("instance", new CIdent(Instance.InstanceMacro + "_BASE", HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
            new CField("enable_fifo", new CBool(true))
        ]);

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);

        var clk = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
        var src = EffectiveKernelSource;
        uint fwHz = plan.UartKernelHz(Instance, src);
        uint devHz = clk.HasZeroDivider() ? fwHz : clk.UartKernelHz(Instance, src);
        if (devHz != fwHz)
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"UART '{Name}' ({Instance.Name}) expects kernel clock {devHz} Hz, which conflicts with firmware UART clock {fwHz} Hz compiled from the main board.");
        }
    }

    public void ValidateFirmwareClock(Stm32H7FirmwareClockContext fwClock, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(fwClock);
        ArgumentNullException.ThrowIfNull(ctx);

        var src = EffectiveKernelSource;
        string inst = Instance.Name;
        switch (Instance.ClockMuxGroup)
        {
            case UartClockMuxGroup.Lpuart1:
                if (src != fwClock.Lpuart1Mux)
                {
                    ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                        $"UART '{Name}' ({inst}) selects kernel clock '{src}', which conflicts with firmware LPUART1 mux '{fwClock.Lpuart1Mux}' compiled from the main board (set Clock.Lpuart1Source explicitly on the main board if derived boards require '{src}').");
                }
                break;

            case UartClockMuxGroup.Usart16910:
                if (src != fwClock.Usart16910Mux)
                {
                    ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                        $"UART '{Name}' ({inst}) selects kernel clock '{src}', which conflicts with firmware Usart16910 mux '{fwClock.Usart16910Mux}' compiled from the main board (set Clock.Usart16910Source explicitly on the main board if derived boards require '{src}').");
                }
                break;

            default:
                if (src != fwClock.Usart234578Mux)
                {
                    ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                        $"UART '{Name}' ({inst}) selects kernel clock '{src}', which conflicts with firmware Usart234578 mux '{fwClock.Usart234578Mux}' compiled from the main board (set Clock.Usart234578Source explicitly on the main board if derived boards require '{src}').");
                }
                break;
        }

        if (!fwClock.HasZeroDivider)
            ValidateAgainstClockPlan(fwClock.Plan, ctx);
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

        if (fwClock.Plan.Pclk1Hz == 0u && fwClock.Plan.Pclk2Hz == 0u && fwClock.Plan.Pclk4Hz == 0u)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"Firmware.AlsoSupport includes {DriverRef.ConfigSymbol}, which requires non-zero APB bus clocks.");
        }
    }

    public override void Validate(ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(ctx);
        var clockPlan = Stm32H7BindHelpers.RequireClock(BoundClock, Name);
        base.Validate(ctx);

        if (Tx is null || Rx is null)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT", $"UART '{Name}' requires non-null Tx and Rx pins.");
            return;
        }

        if (Tx.GpioName == Rx.GpioName)
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT",
                $"UART '{Name}' TX and RX cannot use the same GPIO line '{Tx.GpioName}'.");
        }

        bool afOk = true;
        try
        {
            _ = Tx.AlternateFunction(Instance.Name + "_TX");
        }
        catch (InvalidDataException ex)
        {
            afOk = false;
            ctx.Error(Source, "OSCFG_PIN_CONFLICT", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
        }

        try
        {
            _ = Rx.AlternateFunction(Instance.Name + "_RX");
        }
        catch (InvalidDataException ex)
        {
            afOk = false;
            ctx.Error(Source, "OSCFG_PIN_CONFLICT", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
        }

        try
        {
            Part.ValidateUart(Instance, Tx, Rx);
            if (afOk)
                _ = Part.UartAlternateFunction(Instance, Tx, Rx);
        }
        catch (InvalidDataException ex)
        {
            if (!afOk && ex.Message.Contains("UART pins do not belong", StringComparison.Ordinal))
            {
                // Already reported per-pin AF error(s) above.
            }
            else
            {
                string category = ex.Message.StartsWith("OSCFG_CLOCK_CONFLICT:", StringComparison.Ordinal)
                    ? "OSCFG_CLOCK_CONFLICT"
                    : ex.Message.Contains("mixed chip instances", StringComparison.Ordinal)
                        ? "OSCFG_TOPOLOGY"
                        : "OSCFG_PIN_CONFLICT";
                ctx.Error(Source, category, HardwareDiagnostics.StripOscfgPrefix(ex.Message));
            }
        }

        if (Instance.ClockMuxGroup == UartClockMuxGroup.Lpuart1 &&
            Line is not null &&
            Line.StopHalfBits is not (2 or 4))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"UART '{Name}' ({Instance.Name}) supports only 1 or 2 stop bits (StopHalfBits 2 or 4), got StopHalfBits={Line.StopHalfBits}.");
        }

        if (!Enum.IsDefined(PinPull) || !Enum.IsDefined(PinDrive) || !Enum.IsDefined(PinSpeed))
        {
            ctx.Error(Source, "OSCFG_PIN_CONFLICT", $"UART '{Name}' has an invalid GPIO electrical configuration.");
        }

        if (!Enum.IsDefined(RxDmaPriority) || !Enum.IsDefined(TxDmaPriority))
        {
            ctx.Error(Source, "OSCFG_DMA_EXHAUSTED", $"UART '{Name}' has an invalid DMA priority.");
        }

        bool hasRxDma = IsRxEnabled && RxTransport == TransportMode.Dma && RxDma is not null;
        bool hasTxDma = TxTransport == TransportMode.Dma && TxDma is not null;
        Stm32H7Providers.ValidateNvicPriority(ctx, Source, $"UART '{Name}' {Instance.Name} NVIC priority", Nvic.Uart);
        if (hasRxDma)
        {
            Stm32H7Providers.ValidateNvicPriority(ctx, Source, $"UART '{Name}' RX DMA IRQ NVIC priority", Nvic.RxDma);
        }
        if (hasTxDma)
        {
            Stm32H7Providers.ValidateNvicPriority(ctx, Source, $"UART '{Name}' TX DMA IRQ NVIC priority", Nvic.TxDma);
        }

        bool ValidStream(ChipDmaStream? s) => s is not null &&
            (Instance.UsesBdma
                ? s.Controller == Part.BDMA
                : (s.Controller == Part.DMA1 || s.Controller == Part.DMA2));

        if (Instance.UsesBdma && IsRxEnabled && RxTransport == TransportMode.Dma)
        {
            ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                $"UART '{Name}' ({Instance.Name}) resides in D3 domain (BDMA) and cannot use RX DMA because static .bss RX rings live in AXI_SRAM, which is unreachable from D3 BDMA (only D3_SRAM4 is accessible; use RX Poll/IRQ/Disabled or TX-only BDMA).");
        }
        else if (IsRxEnabled && RxTransport == TransportMode.Dma && RxDma is not null)
        {
            if (!ValidStream(RxDma))
            {
                ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                    $"UART '{Name}' ({Instance.Name}) RX DMA stream must belong to DMA1 or DMA2, got '{RxDma.Controller.Name}'.");
            }
            else
            {
                try { _ = Instance.RxDmaRequestNumber; }
                catch (InvalidDataException ex)
                {
                    ctx.Error(Source, "OSCFG_DMA_EXHAUSTED", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
                }
            }
        }

        if (TxTransport == TransportMode.Dma && TxDma is not null)
        {
            if (!ValidStream(TxDma))
            {
                string expectedCtrl = Instance.UsesBdma ? "BDMA" : "DMA1 or DMA2";
                ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                    $"UART '{Name}' ({Instance.Name}) TX DMA stream must belong to {expectedCtrl}, got '{TxDma.Controller.Name}'.");
            }
            else
            {
                try { _ = Instance.TxDmaRequestNumber; }
                catch (InvalidDataException ex)
                {
                    ctx.Error(Source, "OSCFG_DMA_EXHAUSTED", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
                }
            }
        }

        if (hasRxDma && hasTxDma && RxDma == TxDma)
        {
            ctx.Error(Source, "OSCFG_DMA_EXHAUSTED",
                $"UART '{Name}' RX and TX must use distinct DMA streams.");
        }

        var effSrc = EffectiveKernelSource;
        string muxGroup = Instance.ClockMuxGroup switch
        {
            UartClockMuxGroup.Lpuart1 => "Lpuart1",
            UartClockMuxGroup.Usart16910 => "Usart16910",
            _ => "Usart234578"
        };
        ctx.CheckConsistentValue(
            new ResourceKey("clock-mux", muxGroup),
            effSrc.ToString(),
            Source,
            ownerLabel: Name,
            conflictCategory: "OSCFG_CLOCK_CONFLICT");

        if (clockPlan.HasZeroDivider())
        {
            ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                $"UART '{Name}' cannot compute kernel frequency because the clock plan contains a zero divider.");
        }
        else
        {
            try
            {
                uint kernelHz = clockPlan.UartKernelHz(Instance, effSrc);
                if (ExpectedKernelHz is uint expected && expected != kernelHz)
                {
                    ctx.Error(Source, "OSCFG_CLOCK_CONFLICT",
                        $"UART '{Name}' expected kernel frequency {expected} Hz, actual {kernelHz} Hz.");
                }
                else if (Line is not null && Line.Baudrate > 0)
                {
                    bool isLpuart = Instance.ClockMuxGroup == UartClockMuxGroup.Lpuart1;
                    ulong baud = Line.Baudrate;
                    bool solved = false;
                    bool anyBrrInRange = false;

                    foreach (uint div in UartPrescalerDivs)
                    {
                        uint kerPres = kernelHz / div;
                        if (kerPres == 0u)
                            break;

                        ulong brr;
                        ulong realBaud;
                        if (isLpuart)
                        {
                            if ((ulong)kerPres < 3UL * baud || (ulong)kerPres > 4096UL * baud)
                                continue;
                            brr = (256UL * kerPres + baud / 2UL) / baud;
                            if (brr < 0x300UL || brr > 0xFFFFFUL)
                                continue;
                            realBaud = (256UL * kerPres + brr / 2UL) / brr;
                        }
                        else
                        {
                            brr = ((ulong)kerPres + baud / 2UL) / baud;
                            if (brr < 16UL || brr > 65535UL)
                                continue;
                            realBaud = ((ulong)kerPres + brr / 2UL) / brr;
                        }

                        anyBrrInRange = true;
                        ulong diff = realBaud > baud ? realBaud - baud : baud - realBaud;
                        if (diff * 50UL <= baud)
                        {
                            solved = true;
                            break;
                        }
                    }

                    if (!solved)
                    {
                        string msg = anyBrrInRange
                            ? $"UART '{Name}' baudrate error for {Line.Baudrate} bps exceeds 2% at kernel frequency {kernelHz} Hz across hardware prescalers."
                            : $"UART '{Name}' kernel frequency {kernelHz} Hz cannot achieve {Line.Baudrate} bps within 2% across hardware prescaler/BRR range.";
                        ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", msg);
                    }
                }
            }
            catch (InvalidDataException ex)
            {
                ctx.Error(Source, "OSCFG_CLOCK_CONFLICT", HardwareDiagnostics.StripOscfgPrefix(ex.Message));
            }
        }
    }

    private CInt BuildPinSpec(ChipPin pin, string signal)
    {
        uint af = 0;
        try { af = pin.AlternateFunction(signal); }
        catch (InvalidDataException) { }

        return Stm32H7Providers.BuildPinSpec(
            pin,
            af,
            alternateFunction: true,
            openDrain: PinDrive == UartPinDrive.OpenDrain,
            pull: PinPull,
            speed: PinSpeed);
    }

    private CStruct BuildDmaConfig(ChipDmaStream stream, bool isRx, int requestNumber, Stm32H7DmaPriority priority, byte irqPriority) =>
        Stm32H7Providers.BuildDmaRoute(
            stream,
            $"{(Instance.UsesBdma ? "BDMA_REQUEST" : "DMA_REQUEST")}_{Instance.Name}_{(isRx ? "RX" : "TX")}",
            requestNumber,
            priority,
            irqPriority);

    private int TryDmaRequest(bool isRx)
    {
        try { return isRx ? Instance.RxDmaRequestNumber : Instance.TxDmaRequestNumber; }
        catch (InvalidDataException) { return 0; }
    }

    public static DriverSupport Support(
        uint maxDevices = 1,
        TransportMode txTransport = TransportMode.Irq,
        TransportMode rxTransport = TransportMode.Irq,
        uint? rxBytes = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        UartFamily.Support(DriverRef, maxDevices, txTransport, rxTransport, rxBytes, callerFile, callerMember);
}
