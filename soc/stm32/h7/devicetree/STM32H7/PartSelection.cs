using System.Collections.ObjectModel;
using System.Globalization;

namespace ST.STM32.STM32H7;

public sealed record ChipPinData(string Name, string PackagePosition, int PhysicalPosition, string[] Signals);

public enum Pll1ClockSource { HseCrystal, Hsi }
public enum SystemClockSource { Pll1P, Hsi }
public enum UartClockSource { Pclk2, Hsi, Pclk1, Pclk4 }
public enum UartClockMuxGroup : byte { Usart234578 = 0, Usart16910 = 1, Lpuart1 = 2 }
public enum Stm32H7VosScale : byte { Scale0 = 0, Scale1 = 1, Scale2 = 2, Scale3 = 3 }
public enum SdmmcClockSource { None = 0, Pll1Q = 1, Pll2R = 2 }
public enum UsbClockSource { None = 0, Pll3Q = 1, Hsi48 = 2, Pll1Q = 3 }
public enum FmcClockSource { D1Hclk = 0, Pll1Q = 1, Pll2R = 2, Clkp = 3 }
public enum OspiClockSource { D1Hclk = 0, Pll1Q = 1, Pll2R = 2, Clkp = 3 }
public enum I2c1235ClockSource { D2Pclk1 = 0, Pll3R = 1, Hsi = 2, Csi = 3 }
public enum I2c4ClockSource { D3Pclk1 = 0, Pll3R = 1, Hsi = 2, Csi = 3 }
public enum AdcClockSource { None = 0, Pll2P = 1, Pll3R = 2, Clkp = 3 }
public enum FdcanClockSource { None = 0, Hse = 1, Pll1Q = 2, Pll2Q = 3 }
public enum QspiClockSource { D1Hclk = 0, Pll1Q = 1, Pll2R = 2, Clkp = 3 }

public sealed partial class PartSelection
{
    private readonly Dictionary<string, ChipPin> pins;
    private readonly Dictionary<string, Peripheral> instances;
    private readonly Func<ChipPin, string, uint> lookupAf;

    internal PartSelection(string part, string package, BondoutSourceKind sourceKind, string sourceDocument, string? sourceSha256,
        string nuttxPart, int flashBytes, string core, string architecture, string isa, IReadOnlyList<string> errata,
        int extIrqCount, uint cacheLineBytes, uint axiSramBytes, bool supportsAxiSramWorkaround,
        Stm32H7LineProfile lineProfile,
        Func<ChipPin, string, uint> lookupAlternateFunction,
        Func<PartSelection, Peripheral[]> createPeripherals, ChipPinData[] gpio,
        uint flashBase = 0x08000000u, uint axiSramBase = 0x24000000u,
        uint d2Sram12Bytes = 32u * 1024u, uint d2Sram3Bytes = 0u, uint d3Sram4Bytes = 16u * 1024u,
        Func<ChipPin, bool>? isFmPlusCapablePin = null)
    {
        ArgumentNullException.ThrowIfNull(lineProfile);
        ArgumentException.ThrowIfNullOrWhiteSpace(sourceDocument);
        if (sourceKind == BondoutSourceKind.VendorXml && !VendorBondout.IsValidSha256Hex(sourceSha256))
            throw new InvalidDataException($"OSCFG_TOPOLOGY: {part}: VendorXml provenance requires a valid 64-hex SHA-256 digest.");
        if (sourceKind == BondoutSourceKind.DatasheetTable && sourceSha256 is not null)
            throw new InvalidDataException($"OSCFG_TOPOLOGY: {part}: DatasheetTable provenance must not supply a synthetic SourceSha256.");

        Part = part;
        Package = package;
        SourceKind = sourceKind;
        SourceDocument = sourceDocument;
        SourceSha256 = sourceSha256;
        NuttxPart = nuttxPart;
        FlashBase = flashBase;
        FlashBytes = flashBytes;
        Core = core;
        Architecture = architecture;
        Isa = isa;
        Errata = errata;
        ExtIrqCount = extIrqCount;
        CacheLineBytes = cacheLineBytes;
        AxiSramBase = axiSramBase;
        AxiSramBytes = axiSramBytes;
        D2Sram12Bytes = d2Sram12Bytes;
        D2Sram3Bytes = d2Sram3Bytes;
        D3Sram4Bytes = d3Sram4Bytes;
        SupportsAxiSramWorkaround = supportsAxiSramWorkaround;
        LineProfile = lineProfile;
        lookupAf = lookupAlternateFunction;
        fmPlusLookup = isFmPlusCapablePin;
        pins = gpio.ToDictionary(pin => pin.Name.Split('(', '-')[0], pin => new ChipPin(this,
            pin.Name, pin.PackagePosition, pin.PhysicalPosition, Array.AsReadOnly(pin.Signals)), StringComparer.Ordinal);
        instances = createPeripherals(this).ToDictionary(p => p.Name, StringComparer.Ordinal);
        AvailableInstances = Array.AsReadOnly(instances.Keys.Order(StringComparer.Ordinal).ToArray());
    }

    private readonly Func<ChipPin, bool>? fmPlusLookup;

    public string Part { get; }
    public string Package { get; }
    public string NuttxPart { get; }
    public string Core { get; }
    public string Architecture { get; }
    public string Isa { get; }
    public IReadOnlyList<string> Errata { get; }
    public uint FlashBase { get; }
    public int FlashBytes { get; }
    public int ExtIrqCount { get; }
    public uint CacheLineBytes { get; }
    public uint AxiSramBase { get; }
    public uint AxiSramBytes { get; }
    public uint D2Sram12Bytes { get; }
    public uint D2Sram3Bytes { get; }
    public uint D3Sram4Bytes { get; }
    public bool SupportsAxiSramWorkaround { get; }
    public Stm32H7LineProfile LineProfile { get; }
    public BondoutSourceKind SourceKind { get; }
    public string SourceDocument { get; }
    public string? SourceSha256 { get; }
    public IReadOnlyList<string> AvailableInstances { get; }

    internal uint LookupAlternateFunction(ChipPin pin, string signal) => lookupAf(pin, signal);
    internal bool IsFmPlusCapablePin(ChipPin pin) => fmPlusLookup?.Invoke(pin) ?? false;
    internal Peripheral GpioPort(char bank) => Instance<Peripheral>("GPIO" + bank);
    private ChipPin Pin(string name) => pins.TryGetValue(name, out var pin) ? pin :
        throw new InvalidDataException($"OSCFG_PIN_CONFLICT: {Part} {Package}, board device tree chip.{name}: pin is not bonded ({SourceDocument})");
    private T Instance<T>(string name) where T : Peripheral =>
        instances.TryGetValue(name, out var instance) ? (T)instance :
            throw new InvalidDataException($"OSCFG_TOPOLOGY: {Part} {Package}, board device tree chip.{name}: peripheral unavailable");
}

public sealed partial class ChipPin
{
    internal ChipPin(PartSelection part, string name, string packagePosition, int position, ReadOnlyCollection<string> signals)
        => (Part, Name, PackagePosition, PhysicalPosition, Signals) = (part, name, packagePosition, position, signals);
    public PartSelection Part { get; }
    public string Name { get; }
    public string PackagePosition { get; }
    public int PhysicalPosition { get; }
    public string PadName => Name.Split('(', '-')[0];
    public bool IsAnalogSwitchPad => PadName.EndsWith("_C", StringComparison.Ordinal);
    public string GpioName => Name.Split('(', '-', '_')[0];
    public uint PortIndex => (uint)(Name[1] - 'A');
    public uint Line => uint.Parse(GpioName.AsSpan(2), CultureInfo.InvariantCulture);
    public uint PinId => checked((PortIndex << 4) | Line);
    public string PortMacro => Part.GpioPort(Name[1]).InstanceMacro;
    public IReadOnlyList<string> Signals { get; }
    public uint AlternateFunction(string signal) => Part.LookupAlternateFunction(this, signal);
}

public abstract class Peripheral
{
    internal Peripheral(PartSelection part, string name, string instanceMacro, string source)
        => (Part, Name, InstanceMacro, Source) = (part, name, instanceMacro, source);
    public PartSelection Part { get; }
    public string Name { get; }
    public string InstanceMacro { get; }
    public string Source { get; }
}

public sealed class UartPeripheral : Peripheral
{
    private readonly int? rxRequest;
    private readonly int? txRequest;

    internal UartPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint instanceNumber,
        uint registerBase,
        int irq,
        int? rx,
        int? tx,
        UartClockMuxGroup clockMuxGroup,
        string busGroupMacro,
        ulong busGroupVal,
        string busPeriphMacro,
        ulong busPeriphVal,
        string periphClkMacro,
        ulong periphClkVal,
        bool usesBdma = false)
        : base(part, name, instanceMacro, source)
    {
        InstanceNumber = instanceNumber;
        RegisterBase = registerBase;
        InterruptNumber = irq;
        rxRequest = rx;
        txRequest = tx;
        UsesBdma = usesBdma;
        ClockMuxGroup = clockMuxGroup;
        BusGroupMacro = busGroupMacro;
        BusGroupVal = busGroupVal;
        BusPeriphMacro = busPeriphMacro;
        BusPeriphVal = busPeriphVal;
        PeriphClkMacro = periphClkMacro;
        PeriphClkVal = periphClkVal;
    }

    public uint InstanceNumber { get; }
    public uint RegisterBase { get; }
    public int InterruptNumber { get; }
    public bool UsesBdma { get; }
    public UartClockMuxGroup ClockMuxGroup { get; }
    public bool IsApb2 => ClockMuxGroup == UartClockMuxGroup.Usart16910;
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
    public string PeriphClkMacro { get; }
    public ulong PeriphClkVal { get; }
    public int RxDmaRequestNumber => rxRequest ?? throw NoDmaRequest("RX");
    public int TxDmaRequestNumber => txRequest ?? throw NoDmaRequest("TX");
    private InvalidDataException NoDmaRequest(string direction) =>
        new($"OSCFG_DMA_EXHAUSTED: {Part.Part} {Name}.{direction} has no {(UsesBdma ? "BDMA" : "DMA1/2")} request");
}
