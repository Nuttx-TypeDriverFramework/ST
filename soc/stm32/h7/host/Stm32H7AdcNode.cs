using System.Globalization;
using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public enum AdcResolution : byte
{
    Bits16 = 16,
    Bits14 = 14,
    Bits12 = 12,
    Bits10 = 10,
    Bits8 = 8,
    Bits6 = 6
}

public enum AdcInternalInput : uint
{
    VrefInt = 1,
    TempSensor = 2,
    VbatDiv4 = 3
}

public sealed record AdcVref
{
    public uint Microvolts { get; }

    private AdcVref(uint microvolts)
    {
        Microvolts = microvolts;
    }

    /// <summary>
    /// External VREF+ reference in millivolts (VREFBUF remains high-Z / disabled).
    /// </summary>
    public static AdcVref External(uint millivolts) => new(checked(millivolts * 1000u));

    /// <summary>
    /// External VREF+ reference in microvolts (VREFBUF remains high-Z / disabled).
    /// </summary>
    public static AdcVref ExternalUv(uint microvolts) => new(microvolts);
}

public sealed record AdcChannelSpec(
    ChipPin? PosPin,
    ChipPin? NegPin,
    AdcInternalInput? InternalInput,
    uint MinSampleNs)
{
    public AdcInputMode InputMode =>
        NegPin is not null ? AdcInputMode.Differential : AdcInputMode.SingleEnded;

    public AdcInternalKind InternalKind => InternalInput switch
    {
        AdcInternalInput.VrefInt => AdcInternalKind.VrefInt,
        AdcInternalInput.TempSensor => AdcInternalKind.TempSensor,
        AdcInternalInput.VbatDiv4 => AdcInternalKind.VbatDiv4,
        _ => AdcInternalKind.None
    };

    public static AdcChannelSpec SingleEnded(ChipPin pin, uint minSampleNs = 300)
    {
        ArgumentNullException.ThrowIfNull(pin);
        return new(pin, null, null, minSampleNs);
    }

    public static AdcChannelSpec Differential(ChipPin posPin, ChipPin negPin, uint minSampleNs = 300)
    {
        ArgumentNullException.ThrowIfNull(posPin);
        ArgumentNullException.ThrowIfNull(negPin);
        return new(posPin, negPin, null, minSampleNs);
    }
}

public static class AdcStreamChannel
{
    public static AdcChannelSpec SingleEnded(ChipPin pin, uint minSampleNs = 300) =>
        AdcChannelSpec.SingleEnded(pin, minSampleNs);

    public static AdcChannelSpec Differential(ChipPin posPin, ChipPin negPin, uint minSampleNs = 300) =>
        AdcChannelSpec.Differential(posPin, negPin, minSampleNs);
}

public sealed record AdcTrigger
{
    public Stm32H7TimNode Tim { get; }

    private AdcTrigger(Stm32H7TimNode tim)
    {
        Tim = tim ?? throw new ArgumentNullException(nameof(tim));
    }

    public static AdcTrigger TimTrgo(Stm32H7TimNode tim) => new(tim);
}

internal static class Stm32H7AdcHelpers
{
    internal const string VariantHeader = Stm32H7Providers.VariantHeader;
    internal const string AdcHeader = "<arch/chip/stm32h7_adc.h>";
    internal const string HalHeader = Stm32H7Providers.HalHeader;
    internal const string LlBusHeader = Stm32H7Providers.LlBusHeader;
    internal const uint MinVrefUv = 1_600_000u;
    internal const uint MaxVrefUv = 3_600_000u;
    internal const uint MinVrefIntSampleNs = 4_300u;
    internal const uint MinTempSensorSampleNs = 9_000u;
    internal const uint MinVbatSampleNs = 9_000u;

    // Sample times in half-cycles (cycles * 2): index 0..7
    private static readonly uint[] Adc12SampleHalfCycles = [3u, 5u, 17u, 33u, 65u, 129u, 775u, 1621u];
    private static readonly uint[] Adc3SampleHalfCycles = [5u, 13u, 25u, 49u, 95u, 185u, 495u, 1281u];

    internal static readonly CType ChannelHwType = new("stm32h7_adc_hw_channel", AdcHeader);

    internal static readonly CStruct ChannelHwSchema = new(
        ChannelHwType,
        [
            new CField("channel_number", new CInt(0, CIntKind.U8)),
            new CField("sample_time_idx", new CInt(2, CIntKind.U8)),
            new CField("internal_kind", new CInt(0, CIntKind.U8)),
            new CField("differential", new CBool(false))
        ]);

    internal static readonly CValue[] SixteenChannelSchemaArray =
    [
        ChannelHwSchema, ChannelHwSchema, ChannelHwSchema, ChannelHwSchema,
        ChannelHwSchema, ChannelHwSchema, ChannelHwSchema, ChannelHwSchema,
        ChannelHwSchema, ChannelHwSchema, ChannelHwSchema, ChannelHwSchema,
        ChannelHwSchema, ChannelHwSchema, ChannelHwSchema, ChannelHwSchema
    ];

    internal static bool IsValidResolution(ADCPeripheral adc, AdcResolution resolution) =>
        adc.IsAdc3V90
            ? resolution is AdcResolution.Bits12 or AdcResolution.Bits10 or AdcResolution.Bits8 or AdcResolution.Bits6
            : resolution is AdcResolution.Bits16 or AdcResolution.Bits14 or AdcResolution.Bits12 or AdcResolution.Bits10 or AdcResolution.Bits8;

    internal static uint FullScaleCode(AdcResolution resolution) =>
        (1u << (byte)resolution) - 1u;

    internal static uint ConversionHalfCycles(bool isAdc3V90, AdcResolution resolution) =>
        isAdc3V90
            ? resolution switch
            {
                AdcResolution.Bits12 => 25u, // 12.5 cycles
                AdcResolution.Bits10 => 21u, // 10.5 cycles
                AdcResolution.Bits8  => 17u, //  8.5 cycles
                AdcResolution.Bits6  => 13u, //  6.5 cycles
                _ => 25u
            }
            : resolution switch
            {
                AdcResolution.Bits16 => 17u, // 8.5 cycles
                AdcResolution.Bits14 => 15u, // 7.5 cycles
                AdcResolution.Bits12 => 13u, // 6.5 cycles
                AdcResolution.Bits10 => 11u, // 5.5 cycles
                AdcResolution.Bits8  => 9u,  // 4.5 cycles
                _ => 17u
            };

    internal static bool TrySelectSampleTime(
        bool isAdc3V90,
        uint fAdcHz,
        uint minSampleNs,
        out byte sampleIdx,
        out uint chosenHalfCycles)
    {
        uint[] table = isAdc3V90 ? Adc3SampleHalfCycles : Adc12SampleHalfCycles;
        if (fAdcHz == 0u)
        {
            sampleIdx = 0;
            chosenHalfCycles = table[0];
            return false;
        }

        // ceil(2 * minSampleNs * fAdcHz / 1_000_000_000)
        UInt128 reqHalfCycles = ((UInt128)minSampleNs * fAdcHz * 2u + 999_999_999UL) / 1_000_000_000UL;
        for (int i = 0; i < table.Length; i++)
        {
            if (table[i] >= reqHalfCycles)
            {
                sampleIdx = (byte)i;
                chosenHalfCycles = table[i];
                return true;
            }
        }

        sampleIdx = (byte)(table.Length - 1);
        chosenHalfCycles = table[^1];
        return false;
    }

    internal static byte InternalChannelNumber(ADCPeripheral adc, AdcInternalInput input)
    {
        var ch = adc.Part.LineProfile.Adc3Internal;
        return input switch
        {
            AdcInternalInput.VbatDiv4 => ch.VbatDiv4,
            AdcInternalInput.TempSensor => ch.TempSensor,
            AdcInternalInput.VrefInt => ch.VrefInt,
            _ => 0
        };
    }

    internal static uint MinInternalSampleNs(AdcInternalInput input) => input switch
    {
        AdcInternalInput.VrefInt => MinVrefIntSampleNs,
        AdcInternalInput.TempSensor => MinTempSensorSampleNs,
        AdcInternalInput.VbatDiv4 => MinVbatSampleNs,
        _ => 0u
    };

    internal static bool TryResolvePinChannel(
        ADCPeripheral adc,
        ChipPin pin,
        string polarityTag,
        out byte channelNumber)
    {
        string prefix = $"{adc.Name}_{polarityTag}";
        foreach (string sig in pin.Signals)
        {
            if (sig.StartsWith(prefix, StringComparison.Ordinal) &&
                byte.TryParse(sig.AsSpan(prefix.Length), NumberStyles.Integer, CultureInfo.InvariantCulture, out byte ch) &&
                ch <= 19)
            {
                channelNumber = ch;
                return true;
            }
        }

        channelNumber = 0;
        return false;
    }

    internal static bool TryResolveChannelSpec(
        ADCPeripheral adc,
        AdcChannelSpec spec,
        out byte channelNumber,
        out string? errorMessage)
    {
        if (spec.InternalInput is { } internalInput)
        {
            if (!adc.SupportsInternalChannels)
            {
                channelNumber = 0;
                errorMessage = $"internal input '{internalInput}' is not supported on {adc.Name} (available only on ADC3 on {adc.Part.LineProfile.LineName}).";
                return false;
            }

            channelNumber = InternalChannelNumber(adc, internalInput);
            errorMessage = null;
            return true;
        }

        if (spec.PosPin is null)
        {
            channelNumber = 0;
            errorMessage = "channel specification must provide a positive analog pin or an internal input.";
            return false;
        }

        if (!ReferenceEquals(spec.PosPin.Part, adc.Part))
        {
            channelNumber = 0;
            errorMessage = $"pin '{spec.PosPin.Name}' belongs to '{spec.PosPin.Part.Part}', expected '{adc.Part.Part}'.";
            return false;
        }

        if (!TryResolvePinChannel(adc, spec.PosPin, "INP", out byte posCh))
        {
            channelNumber = 0;
            errorMessage = $"pin '{spec.PosPin.Name}' does not carry any {adc.Name}_INP* channel on {adc.Part.Part} ({adc.Part.Package}).";
            return false;
        }

        if (spec.NegPin is not null)
        {
            if (!ReferenceEquals(spec.NegPin.Part, adc.Part))
            {
                channelNumber = 0;
                errorMessage = $"negative pin '{spec.NegPin.Name}' belongs to '{spec.NegPin.Part.Part}', expected '{adc.Part.Part}'.";
                return false;
            }

            if (string.Equals(spec.PosPin.GpioName, spec.NegPin.GpioName, StringComparison.Ordinal))
            {
                channelNumber = 0;
                errorMessage = $"differential positive pin '{spec.PosPin.Name}' and negative pin '{spec.NegPin.Name}' must be distinct.";
                return false;
            }

            string expectedNegSig = $"{adc.Name}_INN{posCh}";
            if (!spec.NegPin.Signals.Contains(expectedNegSig))
            {
                channelNumber = 0;
                errorMessage = $"negative pin '{spec.NegPin.Name}' does not carry matching differential signal '{expectedNegSig}' paired with '{spec.PosPin.Name}' ({adc.Name}_INP{posCh}).";
                return false;
            }
        }

        channelNumber = posCh;
        errorMessage = null;
        return true;
    }

    internal static CStruct BuildHwChannelEntry(
        ADCPeripheral adc,
        uint fAdcHz,
        AdcChannelSpec spec)
    {
        byte chNum = TryResolveChannelSpec(adc, spec, out byte resolved, out _) ? resolved : (byte)0;
        byte smpIdx = TrySelectSampleTime(adc.IsAdc3V90, fAdcHz, spec.MinSampleNs, out byte idx, out _) ? idx : (byte)7;
        return new CStruct(
            ChannelHwType,
            [
                new CField("channel_number", new CInt(chNum, CIntKind.U8)),
                new CField("sample_time_idx", new CInt(smpIdx, CIntKind.U8)),
                new CField("internal_kind", new CInt((byte)spec.InternalKind, CIntKind.U8)),
                new CField("differential", new CBool(spec.NegPin is not null))
            ]);
    }

    internal static ResourceUse? BuildAnalogPinsResource(IEnumerable<AdcChannelSpec> specs)
    {
        var pinSpecs = new List<CValue>();
        var claims = new List<ResourceKey>();
        var seenPins = new HashSet<string>(StringComparer.Ordinal);

        void TryAddPin(ChipPin? pin)
        {
            if (pin is null || !seenPins.Add(pin.GpioName))
                return;

            // Analog inputs MUST use GPIO_MODE_ANALOG + GPIO_NOPULL + closeAnalogSwitch: false
            // (PA0_C/PA1_C/PC2_C/PC3_C analog switches stay OPEN to avoid parasitic digital clamping).
            pinSpecs.Add(Stm32H7Providers.BuildPinSpec(
                pin,
                alternate: 0u,
                mode: Stm32H7GpioPinMode.Analog,
                pull: PinPull.None,
                speed: PinSpeed.Low,
                initialHigh: false,
                closeAnalogSwitch: false));
            claims.Add(new ResourceKey("pin", pin.GpioName));
        }

        foreach (var spec in specs)
        {
            TryAddPin(spec.PosPin);
            TryAddPin(spec.NegPin);
        }

        if (pinSpecs.Count == 0)
            return null;

        return new ResourceUse(
            Stm32H7Providers.Gpio,
            Stm32H7Providers.BuildGpioConfig(pinSpecs),
            claims);
    }

    internal static ResourceUse BuildRccResource(ADCPeripheral adc)
    {
        var clockCfg = new CStruct(
            Stm32H7Providers.Rcc.ConfigType,
            [
                new CField("bus_group", new CIdent(adc.BusGroupMacro, VariantHeader, adc.BusGroupVal, CIntKind.U32)),
                new CField("ll_bus_periph", new CIdent(adc.BusPeriphMacro, LlBusHeader, adc.BusPeriphVal, CIntKind.U32)),
                new CField("hal_periph_clk", new CIdent(adc.PeriphClkMacro, HalHeader, adc.PeriphClkVal, CIntKind.U64))
            ]);

        return new ResourceUse(
            Stm32H7Providers.Rcc,
            clockCfg,
            [new ResourceKey("clock-gate", $"{adc.BusGroupVal}:0x{adc.BusPeriphVal:X}")]);
    }

    internal static ResourceUse BuildDmaResource(
        ADCPeripheral adc,
        ChipDmaStream dmaStream,
        Stm32H7DmaPriority dmaPriority,
        byte irqPriority)
    {
        int reqNum = adc.HasDmaRequest ? adc.DmaRequestNumber : 0;
        string reqMacro = adc.HasDmaRequest ? adc.DmaRequestMacro : "DMA_REQUEST_ADC1";
        var route = Stm32H7Providers.BuildDmaRoute(
            dmaStream, reqMacro, reqNum, dmaPriority, irqPriority);

        return new ResourceUse(
            Stm32H7Providers.Dma,
            route,
            [
                new ResourceKey("dma-stream", $"{dmaStream.Controller.Name}.{(dmaStream.IsBdma ? "CH" : "S")}{dmaStream.Number}"),
                new ResourceKey("irq", $"IRQ:{dmaStream.InterruptNumber}")
            ]);
    }

    internal static uint TryComputeAdcClockHz(Stm32H7ClockPlanAdapter clock, ADCPeripheral adc)
    {
        if (clock.HasZeroDivider())
            return 0u;
        try
        {
            uint kerHz = clock.Plan.AdcKernelHz(adc);
            return kerHz / 2u; // Async /2 prescaler (ADC_CLOCK_ASYNC_DIV2)
        }
        catch (Exception ex) when (ex is InvalidDataException or DivideByZeroException)
        {
            return 0u;
        }
    }

    internal static uint ComputeTimerActualHz(Stm32H7TimNode tim)
    {
        uint clkHz = tim.KernelClockHz;
        if (clkHz == 0u)
            return tim.TriggerSampleHz ?? 0u;
        var (psc, arr) = tim.SolvedTiming;
        ulong div = (ulong)(psc + 1u) * ((ulong)arr + 1UL);
        if (div == 0UL)
            return 0u;
        ulong hz = ((ulong)clkHz + (div / 2UL)) / div;
        return hz > uint.MaxValue ? uint.MaxValue : (uint)hz;
    }

    internal static void ValidateCommonAdcClock(
        string nodeLabel,
        ADCPeripheral adc,
        Stm32H7ClockPlanAdapter clock,
        SourceRef source,
        ValidationContext ctx,
        out uint fAdcHz)
    {
        fAdcHz = 0u;
        if (clock.HasZeroDivider())
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"{nodeLabel} ({adc.Name}) cannot compute ADC clock because the clock plan contains a zero divider.");
            return;
        }

        uint kerHz;
        try
        {
            clock.Plan.Validate();
            kerHz = clock.Plan.AdcKernelHz(adc);
        }
        catch (InvalidDataException ex)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT", Stm32H7ClockPlanAdapter.StripOscfgPrefix(ex.Message));
            return;
        }

        if (clock.Plan.AdcSource == AdcClockSource.None || kerHz == 0u)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"{nodeLabel} ({adc.Name}) requires ClockPlan.AdcSource != AdcClockSource.None (e.g., Pll2P with Pll2P <= 100 MHz).");
            return;
        }

        uint maxAdcClockHz = adc.Part.LineProfile.MaxAdcClockHz;
        fAdcHz = kerHz / 2u;
        if (fAdcHz == 0u || fAdcHz > maxAdcClockHz)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"{nodeLabel} ({adc.Name}) f_ADC ({fAdcHz} Hz from kernel {kerHz} Hz / 2) exceeds {maxAdcClockHz / 1_000_000u} MHz {adc.Part.Part} maximum.");
        }
    }

    internal static void ValidateFirmwareAdcClock(
        string nodeLabel,
        ADCPeripheral adc,
        Stm32H7ClockPlanAdapter devClock,
        Stm32H7ClockPlan fwPlan,
        SourceRef source,
        ValidationContext ctx)
    {
        uint fwKerHz = fwPlan.AdcKernelHz(adc);
        if (fwPlan.AdcSource == AdcClockSource.None || fwKerHz == 0u)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"{nodeLabel} ({adc.Name}) requires a non-zero firmware ADC kernel clock (ClockPlan.AdcSource != None).");
            return;
        }

        uint maxAdcKerHz = adc.Part.LineProfile.MaxAdcKernelHz;
        if (fwKerHz > maxAdcKerHz)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"{nodeLabel} ({adc.Name}) firmware ADC kernel clock ({fwKerHz} Hz) exceeds {maxAdcKerHz / 1_000_000u} MHz {adc.Part.Part} ceiling (f_ADC <= {adc.Part.LineProfile.MaxAdcClockHz / 1_000_000u} MHz after async /2).");
            return;
        }

        uint devKerHz = devClock.HasZeroDivider() ? fwKerHz : devClock.Plan.AdcKernelHz(adc);
        if (devKerHz != fwKerHz)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"{nodeLabel} ({adc.Name}) expects ADC kernel clock {devKerHz} Hz, conflicting with firmware ADC clock {fwKerHz} Hz.");
        }
    }

    internal static void ValidateAlsoSupportAdcClock(
        string driverSymbol,
        Stm32H7FirmwareClockContext fwClock,
        SourceRef source,
        ValidationContext ctx)
    {
        uint maxAdcKerHz = fwClock.Plan.MaxAdcKernelHz;
        if (fwClock.Plan.AdcSource == AdcClockSource.None ||
            fwClock.Plan.AdcKerHz == 0u ||
            fwClock.Plan.AdcKerHz > maxAdcKerHz)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"Firmware.AlsoSupport includes {driverSymbol}, which requires a valid firmware ADC kernel clock (0 < AdcKerHz <= {maxAdcKerHz / 1_000_000u} MHz).");
        }
    }

    internal static void ValidateIrqPriority(
        string nodeLabel,
        ADCPeripheral adc,
        byte irqPriority,
        SourceRef source,
        ValidationContext ctx)
    {
        if (irqPriority is < 8 or > 15)
        {
            ctx.Error(source, "OSCFG_VALUE_RANGE",
                $"{nodeLabel} ({adc.Name}) irqPriority ({irqPriority}) must be within kernel-allowed NVIC range 8..15.");
            return;
        }

        if (adc.InstanceNumber != 3u)
        {
            ctx.CheckConsistentValue(
                new ResourceKey("irq-shared", "ADC_IRQn"),
                irqPriority.ToString(CultureInfo.InvariantCulture),
                source,
                ownerLabel: nodeLabel,
                conflictCategory: "OSCFG_IRQ_CONFLICT");
        }
    }

    internal static void ValidateVref(
        string nodeLabel,
        PartSelection part,
        AdcVref vref,
        SourceRef source,
        ValidationContext ctx)
    {
        if (vref.Microvolts < MinVrefUv || vref.Microvolts > MaxVrefUv)
        {
            ctx.Error(source, "OSCFG_VALUE_RANGE",
                $"{nodeLabel} external Vref ({vref.Microvolts} uV) must be within {part.LineProfile.LineName} operating range {MinVrefUv}..{MaxVrefUv} uV.");
        }
    }

    internal static void ValidateDeviceName(
        ValidationContext ctx,
        SourceRef source,
        string name)
    {
        if (string.IsNullOrWhiteSpace(name))
        {
            ctx.Error(source, "OSCFG_CONFIG_MISSING", "Device node name must not be empty.");
            return;
        }

        if (!char.IsLetter(name[0]) && name[0] != '_')
        {
            ctx.Error(source, "OSCFG_CONFIG_MISSING",
                $"Device node name '{name}' must start with a letter or underscore.");
            return;
        }

        for (int i = 1; i < name.Length; i++)
        {
            char c = name[i];
            if (!char.IsLetterOrDigit(c) && c != '_' && c != '-')
            {
                ctx.Error(source, "OSCFG_CONFIG_MISSING",
                    $"Device node name '{name}' contains unsupported character '{c}'.");
                return;
            }
        }
    }

    internal static void ValidateStreamDmaReachability(
        ValidationContext ctx,
        SourceRef source,
        string nodeLabel,
        DriverRef driver,
        PartSelection part,
        uint masterId,
        string? memoryDomain,
        uint ringBytes)
    {
        if (masterId >= 64u)
        {
            ctx.Error(source, "OSCFG_DMA_DOMAIN",
                $"{nodeLabel} DMA master ID {masterId} exceeds 64-bit master mask range.");
            return;
        }

        ulong masterBit = 1UL << (int)masterId;
        if (driver.SupportedMasterMask != 0UL && (driver.SupportedMasterMask & masterBit) == 0UL)
        {
            ctx.Error(source, "OSCFG_DMA_DOMAIN",
                $"{nodeLabel} DMA master ID {masterId} is not supported by driver '{driver.Symbol}'.");
            return;
        }

        bool hasReachableTarget = false;
        foreach (var w in part.MemoryWindows)
        {
            if (w.Size == 0UL || (w.MasterMask & masterBit) == 0UL || (w.Access & MemoryAccess.ReadWrite) != MemoryAccess.ReadWrite)
                continue;
            if (!string.IsNullOrWhiteSpace(memoryDomain) &&
                !string.Equals(w.Name, memoryDomain, StringComparison.OrdinalIgnoreCase))
                continue;
            hasReachableTarget = true;
            break;
        }

        if (!hasReachableTarget)
        {
            string domainDesc = string.IsNullOrWhiteSpace(memoryDomain)
                ? "any RW SRAM window"
                : $"memory domain '{memoryDomain}'";
            ctx.Error(source, "OSCFG_DMA_DOMAIN",
                $"{nodeLabel} ring buffer ({ringBytes} B) has no DMA-reachable {domainDesc} for master ID {masterId}.");
        }
    }
}

public sealed class Stm32H7AdcNode : IDeviceNode, IStm32H7ClockConsumer, IDmaTransportNode
{
    private static readonly CStruct AdcDriverConfigSchema = new(
        new CType("stm32h7_adc_driver_config_t", Stm32H7AdcHelpers.AdcHeader),
        [
            new CField("instance", new CIdent("ADC3_BASE", Stm32H7AdcHelpers.HalHeader, 0x58026000UL, CIntKind.UIntPtr)),
            new CField("instance_number", new CInt(3, CIntKind.U32)),
            new CField("vref_uv", new CInt(3_300_000u, CIntKind.U32)),
            new CField("irqn", new CIdent("ADC3_IRQn", Stm32H7AdcHelpers.HalHeader, 127UL, CIntKind.I32)),
            new CField("irq_priority", new CInt(10, CIntKind.U8)),
            new CField("resolution_bits", new CInt(12, CIntKind.U8)),
            new CField("transport_mode", FamilyDmaCaps.MapTransportMode(TransportMode.Poll)),
            new CField("is_adc3_v90", new CBool(true))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_adc_driver",
        Compatible: "st,stm32h7-adc",
        Header: Stm32H7AdcHelpers.AdcHeader,
        ConfigSymbol: "STM32H7_ADC",
        Family: NoneFamily.Ref,
        ConfigSchema: AdcDriverConfigSchema,
        SupportsPoll: true,
        SupportsIrq: true,
        SupportsDma: true,
        SupportedMasterMask: (1UL << (int)PartSelection.Dma1MasterId) |
                             (1UL << (int)PartSelection.Dma2MasterId) |
                             (1UL << (int)PartSelection.BdmaMasterId),
        PrivStateType: new CType("stm32h7_adc_priv_storage", Stm32H7AdcHelpers.AdcHeader));

    public string Name { get; }
    public IDeviceNode? Parent => null;
    public FamilyRef Family => NoneFamily.Ref;
    public DriverRef Driver => DriverRef;
    public SourceRef Source { get; }
    public InitLevel Level => InitLevel.Bus;

    public PartSelection Part { get; }
    public Stm32H7ClockPlanAdapter Clock { get; }
    public ADCPeripheral Instance { get; }
    public AdcResolution Resolution { get; }
    public AdcVref Vref { get; }
    public TransportMode Transport { get; }
    public ChipDmaStream? DmaStream { get; }
    public Stm32H7DmaPriority DmaPriority { get; }
    public byte IrqPriority { get; }

    public bool UsesDmaTransport => Transport == TransportMode.Dma;
    public IEnumerable<StorageRequest> Storage => [];
    public CValue FamilyConfig => CNull.Value;

    public Stm32H7AdcNode(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clockPlan,
        ADCPeripheral instance,
        AdcResolution resolution = AdcResolution.Bits12,
        AdcVref? vref = null,
        TransportMode transport = TransportMode.Poll,
        ChipDmaStream? dma = null,
        Stm32H7DmaPriority dmaPriority = Stm32H7DmaPriority.Medium,
        byte irqPriority = 10,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
    {
        ArgumentNullException.ThrowIfNull(part);
        ArgumentNullException.ThrowIfNull(clockPlan);
        ArgumentNullException.ThrowIfNull(instance);

        Name = name;
        Part = part;
        Clock = clockPlan;
        Instance = instance;
        Resolution = resolution;
        Vref = vref ?? AdcVref.External(3300);
        Transport = transport;
        DmaStream = dma;
        DmaPriority = dmaPriority;
        IrqPriority = irqPriority;
        Source = source ?? new SourceRef(
            string.IsNullOrWhiteSpace(callerFile) ? "board.cs" : callerFile,
            string.IsNullOrWhiteSpace(callerMember) ? name : callerMember);
    }

    public uint EffectiveAdcClockHz => Stm32H7AdcHelpers.TryComputeAdcClockHz(Clock, Instance);

    public IEnumerable<ResourceUse> Resources
    {
        get
        {
            yield return Stm32H7AdcHelpers.BuildRccResource(Instance);
            if (Transport == TransportMode.Dma && DmaStream is not null && Instance.HasDmaRequest)
            {
                yield return Stm32H7AdcHelpers.BuildDmaResource(Instance, DmaStream, DmaPriority, IrqPriority);
            }
        }
    }

    public CValue HwConfig => new CStruct(
        Driver.ConfigType,
        [
            new CField("instance", new CIdent(Instance.InstanceMacro + "_BASE", Stm32H7AdcHelpers.HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
            new CField("instance_number", new CInt(Instance.InstanceNumber, CIntKind.U32)),
            new CField("vref_uv", new CInt(Vref.Microvolts, CIntKind.U32)),
            new CField("irqn", new CIdent(Instance.IrqMacro, Stm32H7AdcHelpers.HalHeader, unchecked((ulong)(long)Instance.InterruptNumber), CIntKind.I32)),
            new CField("irq_priority", new CInt(IrqPriority, CIntKind.U8)),
            new CField("resolution_bits", new CInt((byte)Resolution, CIntKind.U8)),
            new CField("transport_mode", FamilyDmaCaps.MapTransportMode(Transport)),
            new CField("is_adc3_v90", new CBool(Instance.IsAdc3V90))
        ]);

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);
        Stm32H7AdcHelpers.ValidateFirmwareAdcClock($"ADC '{Name}'", Instance, Clock, plan, Source, ctx);
    }

    internal static void ValidateAlsoSupportClock(
        Stm32H7FirmwareClockContext fwClock,
        SourceRef source,
        ValidationContext ctx) =>
        Stm32H7AdcHelpers.ValidateAlsoSupportAdcClock(DriverRef.ConfigSymbol, fwClock, source, ctx);

    public void Validate(ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(ctx);

        Stm32H7AdcHelpers.ValidateDeviceName(ctx, Source, Name);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"ADC '{Name}' peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u || Instance.InstanceNumber == 0u)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"ADC '{Name}' peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        ctx.Claim(new ResourceKey("adc", Instance.Name), Source, Name, "OSCFG_RESOURCE_CONFLICT");

        if (!Enum.IsDefined(Resolution) || !Stm32H7AdcHelpers.IsValidResolution(Instance, Resolution))
        {
            string allowed = Instance.IsAdc3V90 ? "12/10/8/6-bit" : "16/14/12/10/8-bit";
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"ADC '{Name}' ({Instance.Name}) does not support resolution '{Resolution}' (allowed: {allowed}).");
        }

        Stm32H7AdcHelpers.ValidateVref($"ADC '{Name}'", Part, Vref, Source, ctx);
        Stm32H7AdcHelpers.ValidateIrqPriority($"ADC '{Name}'", Instance, IrqPriority, Source, ctx);

        if (!Enum.IsDefined(Transport))
        {
            ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                $"ADC '{Name}' transport ({Transport}) is not a valid TransportMode value.");
        }
        else if (Transport == TransportMode.Dma)
        {
            if (!Instance.HasDmaRequest)
            {
                ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                    $"ADC '{Name}' ({Instance.Name}) does not support DMA requests on {Part.Part}.");
            }
            else if (DmaStream is null)
            {
                ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                    $"ADC '{Name}' ({Instance.Name}) uses TransportMode.Dma and must bind a {(Instance.UsesBdma ? "BDMA channel" : "DMA1/DMA2 stream")}.");
            }
            else if (!ReferenceEquals(DmaStream.Controller.Part, Part))
            {
                ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                    $"ADC '{Name}' DMA stream/channel belongs to '{DmaStream.Controller.Part.Part}', expected '{Part.Part}'.");
            }
            else if (Instance.UsesBdma)
            {
                if (!DmaStream.IsBdma)
                {
                    ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                        $"ADC '{Name}' ({Instance.Name}) resides in D3 domain and requires a BDMA channel, got '{DmaStream.Controller.Name}'.");
                }
            }
            else if (DmaStream.IsBdma || DmaStream.Controller.Name is not ("DMA1" or "DMA2"))
            {
                ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                    $"ADC '{Name}' ({Instance.Name}) resides in D2 domain and requires a DMA1 or DMA2 stream, got '{DmaStream.Controller.Name}'.");
            }
        }
        else if (DmaStream is not null)
        {
            ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                $"ADC '{Name}' uses TransportMode.{Transport} and must not bind a DMA stream/channel.");
        }

        Stm32H7AdcHelpers.ValidateCommonAdcClock($"ADC '{Name}'", Instance, Clock, Source, ctx, out _);
    }
}

public sealed class Stm32H7AdcChannelNode : AdcChannelNodeBase
{
    private static readonly CStruct AdcChDriverConfigSchema = new(
        new CType("stm32h7_adc_ch_driver_config_t", Stm32H7AdcHelpers.AdcHeader),
        [
            new CField("parent_adc", new CRefNode(null!)),
            new CField("channels", new CArray(Stm32H7AdcHelpers.ChannelHwType, Stm32H7AdcHelpers.SixteenChannelSchemaArray)),
            new CField("channel_count", new CInt(1, CIntKind.U32))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_adc_ch_driver",
        Compatible: "st,stm32h7-adc-ch",
        Header: Stm32H7AdcHelpers.AdcHeader,
        ConfigSymbol: "STM32H7_ADC_CH",
        Family: AdcFamily.Ref,
        ConfigSchema: AdcChDriverConfigSchema,
        SupportsPoll: true,
        SupportsIrq: true,
        SupportsDma: true,
        PrivStateType: new CType("stm32h7_adc_ch_priv_storage", Stm32H7AdcHelpers.AdcHeader));

    public Stm32H7AdcNode ParentAdc { get; }
    public IReadOnlyList<AdcChannelSpec> Channels { get; }

    public Stm32H7AdcChannelNode(
        string name,
        Stm32H7AdcNode parent,
        IReadOnlyList<AdcChannelSpec> channels,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(
            name: name,
            parent: parent ?? throw new ArgumentNullException(nameof(parent)),
            resolutionBits: (byte)parent.Resolution,
            groupChannelCount: (byte)Math.Clamp(channels?.Count ?? 0, 0, 255),
            inputMode: (channels is { Count: > 0 } ? channels[0].InputMode : AdcInputMode.SingleEnded),
            internalKind: (channels is { Count: 1 } ? channels[0].InternalKind : AdcInternalKind.None),
            fullScaleCode: Stm32H7AdcHelpers.FullScaleCode(parent.Resolution),
            vrefUv: parent.Vref.Microvolts,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember)
    {
        ArgumentNullException.ThrowIfNull(channels);
        ParentAdc = parent;
        Channels = channels;
    }

    public override DriverRef Driver => DriverRef;

    public override InitLevel Level => InitLevel.External;

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            if (Stm32H7AdcHelpers.BuildAnalogPinsResource(Channels) is { } pinRes)
                yield return pinRes;
        }
    }

    public override CValue HwConfig
    {
        get
        {
            uint fAdcHz = ParentAdc.EffectiveAdcClockHz;
            var items = new CValue[Channels.Count];
            for (int i = 0; i < Channels.Count; i++)
            {
                items[i] = Stm32H7AdcHelpers.BuildHwChannelEntry(ParentAdc.Instance, fAdcHz, Channels[i]);
            }

            return new CStruct(
                Driver.ConfigType,
                [
                    new CField("parent_adc", new CRefNode(ParentAdc)),
                    new CField("channels", new CArray(Stm32H7AdcHelpers.ChannelHwType, items)),
                    new CField("channel_count", new CInt((ulong)Channels.Count, CIntKind.U32))
                ]);
        }
    }

    public override void Validate(ValidationContext ctx)
    {
        base.Validate(ctx);

        if (Channels.Count is 0 or > 16)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"ADC channel '{Name}' must contain 1..16 channel entries (got {Channels.Count}).");
            return;
        }

        var adc = ParentAdc.Instance;
        uint fAdcHz = ParentAdc.EffectiveAdcClockHz;
        AdcInputMode expectedMode = Channels[0].InputMode;

        for (int i = 0; i < Channels.Count; i++)
        {
            var spec = Channels[i];
            if (spec is null)
            {
                ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                    $"ADC channel '{Name}' entry[{i}] must not be null.");
                continue;
            }

            if (spec.InputMode != expectedMode)
            {
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"ADC channel group '{Name}' cannot mix single-ended and differential inputs within one node.");
            }

            if (Channels.Count > 1 && spec.InternalInput.HasValue)
            {
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"ADC channel group '{Name}' cannot mix internal channel '{spec.InternalInput.Value}' in a multi-channel group.");
            }

            if (!Stm32H7AdcHelpers.TryResolveChannelSpec(adc, spec, out _, out string? pinErr))
            {
                string cat = spec.InternalInput.HasValue ? "OSCFG_TOPOLOGY" : "OSCFG_PIN_CONFLICT";
                ctx.Error(Source, cat, $"ADC channel '{Name}'[{i}]: {pinErr}");
                continue;
            }

            if (spec.InternalInput is { } intIn)
            {
                uint minRequiredNs = Stm32H7AdcHelpers.MinInternalSampleNs(intIn);
                if (spec.MinSampleNs < minRequiredNs)
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"ADC internal channel '{Name}' ({intIn}) minSampleNs ({spec.MinSampleNs} ns) is below {adc.Part.LineProfile.LineName} datasheet minimum ({minRequiredNs} ns).");
                }
            }

            if (fAdcHz > 0u && !Stm32H7AdcHelpers.TrySelectSampleTime(adc.IsAdc3V90, fAdcHz, spec.MinSampleNs, out _, out _))
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"ADC channel '{Name}'[{i}] minSampleNs ({spec.MinSampleNs} ns) exceeds maximum achievable sampling time at f_ADC = {fAdcHz} Hz.");
            }
        }
    }
}

public sealed class Stm32H7AdcStreamNode : AdcStreamNodeBase, IStm32H7ClockConsumer, IDmaRegionConsumer
{
    private static readonly CStruct AdcStreamDriverConfigSchema = new(
        new CType("stm32h7_adc_stream_driver_config_t", Stm32H7AdcHelpers.AdcHeader),
        [
            new CField("instance", new CIdent("ADC1_BASE", Stm32H7AdcHelpers.HalHeader, 0x40022000UL, CIntKind.UIntPtr)),
            new CField("trigger_tim", new CRefNode(null!)),
            new CField("ring_buf", new CRefStorage(new StorageRequest("proto_adc_stream_ring", AdcStreamFamily.DefaultRingBytes, ChipCacheGeometry.MinDmaAlignBytes))),
            new CField("channels", new CArray(Stm32H7AdcHelpers.ChannelHwType, Stm32H7AdcHelpers.SixteenChannelSchemaArray)),
            new CField("instance_number", new CInt(1, CIntKind.U32)),
            new CField("extsel", new CIdent("ADC_EXTERNALTRIG_T6_TRGO", Stm32H7AdcHelpers.HalHeader, 0x000005A0UL, CIntKind.U32)),
            new CField("ring_bytes", new CInt(AdcStreamFamily.DefaultRingBytes, CIntKind.U32)),
            new CField("channel_count", new CInt(1, CIntKind.U32)),
            new CField("irqn", new CIdent("ADC_IRQn", Stm32H7AdcHelpers.HalHeader, 18UL, CIntKind.I32)),
            new CField("irq_priority", new CInt(10, CIntKind.U8)),
            new CField("resolution_bits", new CInt(16, CIntKind.U8)),
            new CField("is_adc3_v90", new CBool(false))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_adc_stream_driver",
        Compatible: "st,stm32h7-adc-stream",
        Header: Stm32H7AdcHelpers.AdcHeader,
        ConfigSymbol: "STM32H7_ADC_STREAM",
        Family: AdcStreamFamily.Ref,
        ConfigSchema: AdcStreamDriverConfigSchema,
        SupportsPoll: false,
        SupportsIrq: false,
        SupportsDma: true,
        SupportedMasterMask: (1UL << (int)PartSelection.Dma1MasterId) |
                             (1UL << (int)PartSelection.Dma2MasterId) |
                             (1UL << (int)PartSelection.BdmaMasterId),
        PrivStateType: new CType("stm32h7_adc_stream_priv_storage", Stm32H7AdcHelpers.AdcHeader));

    public PartSelection Part { get; }
    public Stm32H7ClockPlanAdapter Clock { get; }
    public ADCPeripheral Instance { get; }
    public AdcResolution Resolution { get; }
    public AdcVref Vref { get; }
    public AdcTrigger Trigger { get; }
    public ChipDmaStream DmaStream { get; }
    public Stm32H7DmaPriority DmaPriority { get; }
    public byte IrqPriority { get; }
    public IReadOnlyList<AdcChannelSpec> Channels { get; }

    public Stm32H7AdcStreamNode(
        string name,
        PartSelection part,
        Stm32H7ClockPlanAdapter clockPlan,
        ADCPeripheral instance,
        AdcResolution resolution,
        AdcVref vref,
        AdcTrigger trigger,
        ChipDmaStream dma,
        uint ringFrames,
        IReadOnlyList<AdcChannelSpec> channels,
        Stm32H7DmaPriority dmaPriority = Stm32H7DmaPriority.High,
        byte irqPriority = 10,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(
            name: name,
            resolutionBits: (byte)resolution,
            channelCount: (byte)Math.Clamp(channels?.Count ?? 0, 0, 255),
            inputMode: (channels is { Count: > 0 } ? channels[0].InputMode : AdcInputMode.SingleEnded),
            fullScaleCode: Stm32H7AdcHelpers.FullScaleCode(resolution),
            vrefUv: (vref ?? throw new ArgumentNullException(nameof(vref))).Microvolts,
            actualSampleHz: Stm32H7AdcHelpers.ComputeTimerActualHz((trigger ?? throw new ArgumentNullException(nameof(trigger))).Tim),
            ringFrames: ringFrames,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember)
    {
        ArgumentNullException.ThrowIfNull(part);
        ArgumentNullException.ThrowIfNull(clockPlan);
        ArgumentNullException.ThrowIfNull(instance);
        ArgumentNullException.ThrowIfNull(dma);
        ArgumentNullException.ThrowIfNull(channels);

        Part = part;
        Clock = clockPlan;
        Instance = instance;
        Resolution = resolution;
        Vref = vref;
        Trigger = trigger;
        DmaStream = dma;
        DmaPriority = dmaPriority;
        IrqPriority = irqPriority;
        Channels = channels;
    }

    public override DriverRef Driver => DriverRef;

    protected override IChip Chip => Part;

    public override InitLevel Level => InitLevel.Bus;

    private bool UsesDynamicDmaRing => Instance.UsesBdma || DmaStream.IsBdma;

    public override IEnumerable<StorageRequest> Storage =>
        UsesDynamicDmaRing ? [] : base.Storage;

    public IReadOnlyList<DmaRegionBudget> DmaRegionBudgets =>
        UsesDynamicDmaRing && EffectiveRingBytes > 0u
            ? [new DmaRegionBudget(DmaStream.Controller.MasterId, EffectiveRingBytes, Part.CacheLineBytes, $"{Name} ADC circular ring")]
            : [];

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            yield return Stm32H7AdcHelpers.BuildRccResource(Instance);
            if (Stm32H7AdcHelpers.BuildAnalogPinsResource(Channels) is { } pinRes)
                yield return pinRes;
            if (Instance.HasDmaRequest)
                yield return Stm32H7AdcHelpers.BuildDmaResource(Instance, DmaStream, DmaPriority, IrqPriority);
        }
    }

    public override CValue HwConfig
    {
        get
        {
            uint fAdcHz = Stm32H7AdcHelpers.TryComputeAdcClockHz(Clock, Instance);
            var items = new CValue[Channels.Count];
            for (int i = 0; i < Channels.Count; i++)
            {
                items[i] = Stm32H7AdcHelpers.BuildHwChannelEntry(Instance, fAdcHz, Channels[i]);
            }

            var extsel = Part.LineProfile.Adc12TimTrgoExtsel.TryGetValue(Trigger.Tim.Instance.Name, out var found)
                ? found
                : new AdcTimTrgoExtsel("ADC_EXTERNALTRIG_T6_TRGO", 0x000005A0UL);
            string extselMacro = extsel.Macro;
            ulong extselVal = extsel.Value;

            return new CStruct(
                Driver.ConfigType,
                [
                    new CField("instance", new CIdent(Instance.InstanceMacro + "_BASE", Stm32H7AdcHelpers.HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
                    new CField("trigger_tim", new CRefNode(Trigger.Tim)),
                    new CField("ring_buf", (!UsesDynamicDmaRing && RingStorage is { } rs) ? new CRefStorage(rs) : CNull.Value),
                    new CField("channels", new CArray(Stm32H7AdcHelpers.ChannelHwType, items)),
                    new CField("instance_number", new CInt(Instance.InstanceNumber, CIntKind.U32)),
                    new CField("extsel", new CIdent(extselMacro, Stm32H7AdcHelpers.HalHeader, extselVal, CIntKind.U32)),
                    new CField("ring_bytes", new CInt(EffectiveRingBytes, CIntKind.U32)),
                    new CField("channel_count", new CInt((ulong)Channels.Count, CIntKind.U32)),
                    new CField("irqn", new CIdent(Instance.IrqMacro, Stm32H7AdcHelpers.HalHeader, unchecked((ulong)(long)Instance.InterruptNumber), CIntKind.I32)),
                    new CField("irq_priority", new CInt(IrqPriority, CIntKind.U8)),
                    new CField("resolution_bits", new CInt((byte)Resolution, CIntKind.U8)),
                    new CField("is_adc3_v90", new CBool(Instance.IsAdc3V90))
                ]);
        }
    }

    public void ValidateAgainstClockPlan(Stm32H7ClockPlan plan, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(plan);
        ArgumentNullException.ThrowIfNull(ctx);
        Stm32H7AdcHelpers.ValidateFirmwareAdcClock($"ADC stream '{Name}'", Instance, Clock, plan, Source, ctx);
    }

    internal static void ValidateAlsoSupportClock(
        Stm32H7FirmwareClockContext fwClock,
        SourceRef source,
        ValidationContext ctx) =>
        Stm32H7AdcHelpers.ValidateAlsoSupportAdcClock(DriverRef.ConfigSymbol, fwClock, source, ctx);

    public override void Validate(ValidationContext ctx)
    {
        base.Validate(ctx);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"ADC stream '{Name}' peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u || Instance.InstanceNumber == 0u)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"ADC stream '{Name}' peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        ctx.Claim(new ResourceKey("adc", Instance.Name), Source, Name, "OSCFG_RESOURCE_CONFLICT");

        if (!Instance.HasDmaRequest)
        {
            ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                $"ADC stream '{Name}' ({Instance.Name}) does not support DMA requests on {Part.Part}.");
        }
        else
        {
            if (!ReferenceEquals(DmaStream.Controller.Part, Part))
            {
                ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                    $"ADC stream '{Name}' DMA stream/channel belongs to '{DmaStream.Controller.Part.Part}', expected '{Part.Part}'.");
            }
            else if (Instance.UsesBdma)
            {
                if (!DmaStream.IsBdma)
                {
                    ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                        $"ADC stream '{Name}' ({Instance.Name}) resides in D3 domain and requires a BDMA channel, got '{DmaStream.Controller.Name}'.");
                }
                else
                {
                    uint masterId = DmaStream.Controller.MasterId;
                    Stm32H7AdcHelpers.ValidateStreamDmaReachability(
                        ctx, Source, $"ADC stream '{Name}'", Driver, Part, masterId, RingMemoryDomain, EffectiveRingBytes);
                }
            }
            else if (DmaStream.IsBdma || DmaStream.Controller.Name is not ("DMA1" or "DMA2"))
            {
                ctx.Error(Source, "OSCFG_DMA_DOMAIN",
                    $"ADC stream '{Name}' ({Instance.Name}) resides in D2 domain and requires a DMA1 or DMA2 stream, got '{DmaStream.Controller.Name}'.");
            }
            else
            {
                uint masterId = DmaStream.Controller.MasterId;
                Stm32H7AdcHelpers.ValidateStreamDmaReachability(
                    ctx, Source, $"ADC stream '{Name}'", Driver, Part, masterId, RingMemoryDomain, EffectiveRingBytes);
            }
        }

        if (!Enum.IsDefined(Resolution) || !Stm32H7AdcHelpers.IsValidResolution(Instance, Resolution))
        {
            string allowed = Instance.IsAdc3V90 ? "12/10/8/6-bit" : "16/14/12/10/8-bit";
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"ADC stream '{Name}' ({Instance.Name}) does not support resolution '{Resolution}' (allowed: {allowed}).");
        }

        Stm32H7AdcHelpers.ValidateVref($"ADC stream '{Name}'", Part, Vref, Source, ctx);
        Stm32H7AdcHelpers.ValidateIrqPriority($"ADC stream '{Name}'", Instance, IrqPriority, Source, ctx);

        // Validate trigger TIM node and EXTSEL mapping
        var tim = Trigger.Tim;
        if (!ReferenceEquals(tim.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"ADC stream '{Name}' trigger timer '{tim.Name}' belongs to '{tim.Part.Part}', expected '{Part.Part}'.");
        }
        if (!tim.TrgoUpdate || !tim.Instance.HasTrgo)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"ADC stream '{Name}' trigger timer '{tim.Name}' ({tim.Instance.Name}) must be created with Stm32H7Tim.CreateTrigger() on a TRGO-capable timer.");
        }
        else if (!Part.LineProfile.Adc12TimTrgoExtsel.ContainsKey(tim.Instance.Name))
        {
            string supported = string.Join("/", Part.LineProfile.Adc12TimTrgoExtsel.Keys);
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"ADC stream '{Name}' trigger timer '{tim.Name}' ({tim.Instance.Name}_TRGO) has no {Part.LineProfile.LineName} ADC regular EXTSEL trigger route (supported: {supported}).");
        }

        // Validate DMA 16-bit NDTR sample count limit
        ulong totalSamples = (ulong)RingFrames * (ulong)Channels.Count;
        if (totalSamples > 65_535UL)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"ADC stream '{Name}' total ring samples ({RingFrames} frames * {Channels.Count} ch = {totalSamples}) exceeds STM32H7 DMA 16-bit NDTR maximum (65535).");
        }

        Stm32H7AdcHelpers.ValidateCommonAdcClock($"ADC stream '{Name}'", Instance, Clock, Source, ctx, out uint fAdcHz);

        if (Channels.Count is 0 or > 16)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"ADC stream '{Name}' must contain 1..16 scan channels (got {Channels.Count}).");
            return;
        }

        AdcInputMode expectedMode = Channels[0].InputMode;
        uint convHalfCycles = Stm32H7AdcHelpers.ConversionHalfCycles(Instance.IsAdc3V90, Resolution);
        ulong totalFrameHalfCycles = 0UL;

        for (int i = 0; i < Channels.Count; i++)
        {
            var spec = Channels[i];
            if (spec is null)
            {
                ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                    $"ADC stream '{Name}' channel[{i}] must not be null.");
                continue;
            }

            if (spec.InternalInput.HasValue)
            {
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"ADC stream '{Name}' channel[{i}] cannot use internal input '{spec.InternalInput.Value}' in Phase A.");
                continue;
            }

            if (spec.InputMode != expectedMode)
            {
                ctx.Error(Source, "OSCFG_TOPOLOGY",
                    $"ADC stream '{Name}' cannot mix single-ended and differential channels within one stream.");
            }

            if (!Stm32H7AdcHelpers.TryResolveChannelSpec(Instance, spec, out _, out string? pinErr))
            {
                ctx.Error(Source, "OSCFG_PIN_CONFLICT", $"ADC stream '{Name}' channel[{i}]: {pinErr}");
                continue;
            }

            if (fAdcHz > 0u)
            {
                if (!Stm32H7AdcHelpers.TrySelectSampleTime(Instance.IsAdc3V90, fAdcHz, spec.MinSampleNs, out _, out uint smpHalf))
                {
                    ctx.Error(Source, "OSCFG_VALUE_RANGE",
                        $"ADC stream '{Name}' channel[{i}] minSampleNs ({spec.MinSampleNs} ns) exceeds maximum sampling time at f_ADC = {fAdcHz} Hz.");
                }
                else
                {
                    totalFrameHalfCycles += smpHalf + convHalfCycles;
                }
            }
        }

        if (fAdcHz > 0u && ActualSampleHz > 0u && totalFrameHalfCycles > 0UL)
        {
            // Required: sampleHz * sum(T_s + T_conv) <= f_ADC  <=>  sampleHz * totalFrameHalfCycles <= f_ADC * 2
            UInt128 requiredHalfCyclesPerSec = (UInt128)ActualSampleHz * totalFrameHalfCycles;
            UInt128 availableHalfCyclesPerSec = (UInt128)fAdcHz * 2u;
            if (requiredHalfCyclesPerSec > availableHalfCyclesPerSec)
            {
                ctx.Error(Source, "OSCFG_VALUE_RANGE",
                    $"ADC stream '{Name}' throughput ({ActualSampleHz} Hz * {totalFrameHalfCycles / 2.0:0.0} cycles/frame = {requiredHalfCyclesPerSec / 2u} cycles/s) exceeds f_ADC ({fAdcHz} Hz).");
            }
        }
    }
}

public static class Stm32H7Adc
{
    public static Stm32H7AdcNode Create(
        string name,
        PartSelection chip,
        Stm32H7ClockPlanAdapter clock,
        ADCPeripheral adc,
        AdcResolution resolution = AdcResolution.Bits12,
        AdcVref? vref = null,
        TransportMode transport = TransportMode.Poll,
        ChipDmaStream? dma = null,
        Stm32H7DmaPriority dmaPriority = Stm32H7DmaPriority.Medium,
        byte irqPriority = 10,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            name: name,
            part: chip,
            clockPlan: clock,
            instance: adc,
            resolution: resolution,
            vref: vref,
            transport: transport,
            dma: dma,
            dmaPriority: dmaPriority,
            irqPriority: irqPriority,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);

    public static DriverCapacity Max(
        int devices,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        new(
            Driver: Stm32H7AdcNode.DriverRef,
            MaxDevices: devices,
            Source: new SourceRef(file, member));

    public static DriverSupport Support(
        int maxDevices = 1,
        TransportMode transport = TransportMode.Poll,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "")
    {
        if (maxDevices <= 0)
            throw new ArgumentOutOfRangeException(nameof(maxDevices), "Stm32H7Adc Support maxDevices must be greater than 0.");

        return new DriverSupport(
            Driver: Stm32H7AdcNode.DriverRef,
            MaxDevices: (uint)maxDevices,
            Budgets: null,
            ExtraConfigSymbols: transport == TransportMode.Dma ? ["OS_DMA"] : null,
            Source: new SourceRef(file, member),
            RequestedTransports: [transport]);
    }
}

public static class Stm32H7AdcChannel
{
    public static Stm32H7AdcChannelNode SingleEnded(
        string name,
        Stm32H7AdcNode parent,
        ChipPin pin,
        uint minSampleNs = 300,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            name: name,
            parent: parent,
            channels: [AdcChannelSpec.SingleEnded(pin, minSampleNs)],
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);

    public static Stm32H7AdcChannelNode Differential(
        string name,
        Stm32H7AdcNode parent,
        ChipPin posPin,
        ChipPin negPin,
        uint minSampleNs = 300,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            name: name,
            parent: parent,
            channels: [AdcChannelSpec.Differential(posPin, negPin, minSampleNs)],
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);

    public static Stm32H7AdcChannelNode Internal(
        string name,
        Stm32H7AdcNode parent,
        AdcInternalInput input,
        uint minSampleNs = 10_000,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            name: name,
            parent: parent,
            channels: [new AdcChannelSpec(null, null, input, minSampleNs)],
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);

    public static Stm32H7AdcChannelNode Group(
        string name,
        Stm32H7AdcNode parent,
        IReadOnlyList<AdcChannelSpec> channels,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            name: name,
            parent: parent,
            channels: channels,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);

    public static DriverSupport Support(
        int maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        AdcFamily.Support(Stm32H7AdcChannelNode.DriverRef, maxDevices, file, member);
}

public static class Stm32H7AdcStream
{
    public static Stm32H7AdcStreamNode Create(
        string name,
        PartSelection chip,
        Stm32H7ClockPlanAdapter clock,
        ADCPeripheral adc,
        AdcResolution resolution,
        AdcVref vref,
        AdcTrigger trigger,
        ChipDmaStream dma,
        uint ringFrames,
        IReadOnlyList<AdcChannelSpec> channels,
        Stm32H7DmaPriority dmaPriority = Stm32H7DmaPriority.High,
        byte irqPriority = 10,
        SourceRef? source = null,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(
            name: name,
            part: chip,
            clockPlan: clock,
            instance: adc,
            resolution: resolution,
            vref: vref,
            trigger: trigger,
            dma: dma,
            ringFrames: ringFrames,
            channels: channels,
            dmaPriority: dmaPriority,
            irqPriority: irqPriority,
            source: source,
            callerFile: callerFile,
            callerMember: callerMember);

    public static DriverSupport Support(
        int maxDevices = 1,
        uint? ringBytes = null,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        AdcStreamFamily.Support(Stm32H7AdcStreamNode.DriverRef, maxDevices, ringBytes, file, member);
}
