namespace ST.STM32.STM32H7;

public sealed class ADCPeripheral : Peripheral
{
    private readonly int? dmaRequest;

    internal ADCPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint instanceNumber = 0,
        uint registerBase = 0,
        int irq = 0,
        string irqMacro = "",
        int? dmaRequest = null,
        string dmaRequestMacro = "",
        bool usesBdma = false,
        bool isAdc3V90 = false,
        byte maxResolutionBits = 16,
        bool supportsInternalChannels = false,
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string busPeriphMacro = "",
        ulong busPeriphVal = 0,
        string periphClkMacro = "",
        ulong periphClkVal = 0)
        : base(part, name, instanceMacro, source)
    {
        InstanceNumber = instanceNumber;
        RegisterBase = registerBase;
        InterruptNumber = irq;
        IrqMacro = irqMacro;
        this.dmaRequest = dmaRequest;
        DmaRequestMacro = dmaRequestMacro;
        UsesBdma = usesBdma;
        IsAdc3V90 = isAdc3V90;
        MaxResolutionBits = maxResolutionBits;
        SupportsInternalChannels = supportsInternalChannels;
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
    public string IrqMacro { get; }
    public bool HasDmaRequest => dmaRequest.HasValue;
    public int DmaRequestNumber => dmaRequest ?? throw new InvalidDataException($"OSCFG_DMA_DOMAIN: {Part.Part} {Name} has no DMA request route.");
    public string DmaRequestMacro { get; }
    public bool UsesBdma { get; }
    public bool IsAdc3V90 { get; }
    public byte MaxResolutionBits { get; }
    public bool SupportsInternalChannels { get; }
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
    public string PeriphClkMacro { get; }
    public ulong PeriphClkVal { get; }
}
public sealed class ARTPeripheral : Peripheral
{
    internal ARTPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class CECPeripheral : Peripheral
{
    internal CECPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class COMPPeripheral : Peripheral
{
    internal COMPPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class CORDICPeripheral : Peripheral
{
    internal CORDICPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class CRCPeripheral : Peripheral
{
    internal CRCPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint registerBase = 0,
        string registerBaseMacro = "",
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string busPeriphMacro = "",
        ulong busPeriphVal = 0)
        : base(part, name, instanceMacro, source)
    {
        RegisterBase = registerBase;
        RegisterBaseMacro = registerBaseMacro;
        BusGroupMacro = busGroupMacro;
        BusGroupVal = busGroupVal;
        BusPeriphMacro = busPeriphMacro;
        BusPeriphVal = busPeriphVal;
    }

    public uint RegisterBase { get; }
    public string RegisterBaseMacro { get; }
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
}
public sealed class CRSPeripheral : Peripheral
{
    internal CRSPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class CRYPPeripheral : Peripheral
{
    internal CRYPPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class DACPeripheral : Peripheral
{
    internal DACPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint registerBase = 0,
        string registerBaseMacro = "",
        int irq = -1,
        string irqMacro = "",
        int ch1DmaRequest = -1,
        string ch1DmaRequestMacro = "",
        int ch2DmaRequest = -1,
        string ch2DmaRequestMacro = "",
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string busPeriphMacro = "",
        ulong busPeriphVal = 0)
        : base(part, name, instanceMacro, source)
    {
        RegisterBase = registerBase;
        RegisterBaseMacro = registerBaseMacro;
        InterruptNumber = irq;
        IrqMacro = irqMacro;
        Ch1DmaRequest = ch1DmaRequest;
        Ch1DmaRequestMacro = ch1DmaRequestMacro;
        Ch2DmaRequest = ch2DmaRequest;
        Ch2DmaRequestMacro = ch2DmaRequestMacro;
        BusGroupMacro = busGroupMacro;
        BusGroupVal = busGroupVal;
        BusPeriphMacro = busPeriphMacro;
        BusPeriphVal = busPeriphVal;
    }

    public uint RegisterBase { get; }
    public string RegisterBaseMacro { get; }
    public int InterruptNumber { get; }
    public string IrqMacro { get; }
    public int Ch1DmaRequest { get; }
    public string Ch1DmaRequestMacro { get; }
    public int Ch2DmaRequest { get; }
    public string Ch2DmaRequestMacro { get; }
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
}
public sealed class DBGMCUPeripheral : Peripheral
{
    internal DBGMCUPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class DCMIPeripheral : Peripheral
{
    internal DCMIPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class DFSDMPeripheral : Peripheral
{
    internal DFSDMPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class DMA2DPeripheral : Peripheral
{
    internal DMA2DPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint registerBase = 0,
        int irq = 0,
        string irqMacro = "",
        uint dmaMasterId = 0,
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string busPeriphMacro = "",
        ulong busPeriphVal = 0)
        : base(part, name, instanceMacro, source)
    {
        RegisterBase = registerBase;
        InterruptNumber = irq;
        IrqMacro = irqMacro;
        DmaMasterId = dmaMasterId;
        BusGroupMacro = busGroupMacro;
        BusGroupVal = busGroupVal;
        BusPeriphMacro = busPeriphMacro;
        BusPeriphVal = busPeriphVal;
    }

    public uint RegisterBase { get; }
    public int InterruptNumber { get; }
    public string IrqMacro { get; }
    public uint DmaMasterId { get; }
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
}
public sealed class DMAMUXPeripheral : Peripheral
{
    internal DMAMUXPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class DSIPeripheral : Peripheral
{
    internal DSIPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class DTSPeripheral : Peripheral
{
    internal DTSPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class ETHPeripheral : Peripheral
{
    internal ETHPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint registerBase = 0,
        int irq = 0,
        string irqMacro = "",
        uint dmaMasterId = 0,
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string macBusPeriphMacro = "",
        ulong macBusPeriphVal = 0,
        string txBusPeriphMacro = "",
        ulong txBusPeriphVal = 0,
        string rxBusPeriphMacro = "",
        ulong rxBusPeriphVal = 0)
        : base(part, name, instanceMacro, source)
    {
        RegisterBase = registerBase;
        InterruptNumber = irq;
        IrqMacro = irqMacro;
        DmaMasterId = dmaMasterId;
        BusGroupMacro = busGroupMacro;
        BusGroupVal = busGroupVal;
        MacBusPeriphMacro = macBusPeriphMacro;
        MacBusPeriphVal = macBusPeriphVal;
        TxBusPeriphMacro = txBusPeriphMacro;
        TxBusPeriphVal = txBusPeriphVal;
        RxBusPeriphMacro = rxBusPeriphMacro;
        RxBusPeriphVal = rxBusPeriphVal;
    }

    public uint RegisterBase { get; }
    public int InterruptNumber { get; }
    public string IrqMacro { get; }
    public uint DmaMasterId { get; }
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string MacBusPeriphMacro { get; }
    public ulong MacBusPeriphVal { get; }
    public string TxBusPeriphMacro { get; }
    public ulong TxBusPeriphVal { get; }
    public string RxBusPeriphMacro { get; }
    public ulong RxBusPeriphVal { get; }
    public ulong CombinedBusPeriphVal => MacBusPeriphVal | TxBusPeriphVal | RxBusPeriphVal;
}
public sealed class EXTIPeripheral : Peripheral
{
    internal EXTIPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class FDCANPeripheral : Peripheral
{
    internal FDCANPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint instanceNumber = 0,
        uint registerBase = 0,
        int it0Irq = 0,
        string it0IrqMacro = "",
        int it1Irq = 0,
        string it1IrqMacro = "",
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string busPeriphMacro = "",
        ulong busPeriphVal = 0,
        string periphClkMacro = "",
        ulong periphClkVal = 0)
        : base(part, name, instanceMacro, source)
    {
        InstanceNumber = instanceNumber;
        RegisterBase = registerBase;
        It0InterruptNumber = it0Irq;
        It0IrqMacro = it0IrqMacro;
        It1InterruptNumber = it1Irq;
        It1IrqMacro = it1IrqMacro;
        BusGroupMacro = busGroupMacro;
        BusGroupVal = busGroupVal;
        BusPeriphMacro = busPeriphMacro;
        BusPeriphVal = busPeriphVal;
        PeriphClkMacro = periphClkMacro;
        PeriphClkVal = periphClkVal;
    }

    public uint InstanceNumber { get; }
    public uint RegisterBase { get; }
    public int It0InterruptNumber { get; }
    public string It0IrqMacro { get; }
    public int It1InterruptNumber { get; }
    public string It1IrqMacro { get; }
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
    public string PeriphClkMacro { get; }
    public ulong PeriphClkVal { get; }
}
public sealed class FLASHPeripheral : Peripheral
{
    internal FLASHPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint registerBase = 0,
        string registerBaseMacro = "")
        : base(part, name, instanceMacro, source)
    {
        RegisterBase = registerBase;
        RegisterBaseMacro = registerBaseMacro;
    }

    public uint RegisterBase { get; }
    public string RegisterBaseMacro { get; }
}
public sealed class FMACPeripheral : Peripheral
{
    internal FMACPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class FMCPeripheral : Peripheral
{
    internal FMCPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint registerBase = 0,
        int irq = 0,
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string busPeriphMacro = "",
        ulong busPeriphVal = 0,
        string periphClkMacro = "",
        ulong periphClkVal = 0)
        : base(part, name, instanceMacro, source)
    {
        RegisterBase = registerBase;
        InterruptNumber = irq;
        BusGroupMacro = busGroupMacro;
        BusGroupVal = busGroupVal;
        BusPeriphMacro = busPeriphMacro;
        BusPeriphVal = busPeriphVal;
        PeriphClkMacro = periphClkMacro;
        PeriphClkVal = periphClkVal;
    }

    public uint RegisterBase { get; }
    public int InterruptNumber { get; }
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
    public string PeriphClkMacro { get; }
    public ulong PeriphClkVal { get; }
}
public sealed class GFXMMUPeripheral : Peripheral
{
    internal GFXMMUPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class GPIOPeripheral : Peripheral
{
    internal GPIOPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class HASHPeripheral : Peripheral
{
    internal HASHPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class HRTIMPeripheral : Peripheral
{
    internal HRTIMPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class HSEMPeripheral : Peripheral
{
    internal HSEMPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class I2CPeripheral : Peripheral
{
    private readonly int? rxRequest;
    private readonly int? txRequest;

    internal I2CPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint instanceNumber = 0,
        uint registerBase = 0,
        int evIrq = 0,
        int erIrq = 0,
        int? rx = null,
        int? tx = null,
        bool usesBdma = false,
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string busPeriphMacro = "",
        ulong busPeriphVal = 0,
        string periphClkMacro = "",
        ulong periphClkVal = 0)
        : base(part, name, instanceMacro, source)
    {
        InstanceNumber = instanceNumber;
        RegisterBase = registerBase;
        EvInterruptNumber = evIrq;
        ErInterruptNumber = erIrq;
        rxRequest = rx;
        txRequest = tx;
        UsesBdma = usesBdma;
        BusGroupMacro = busGroupMacro;
        BusGroupVal = busGroupVal;
        BusPeriphMacro = busPeriphMacro;
        BusPeriphVal = busPeriphVal;
        PeriphClkMacro = periphClkMacro;
        PeriphClkVal = periphClkVal;
    }

    public uint InstanceNumber { get; }
    public uint RegisterBase { get; }
    public int EvInterruptNumber { get; }
    public int ErInterruptNumber { get; }
    public bool HasDmaRequests => rxRequest.HasValue && txRequest.HasValue;
    public bool UsesBdma { get; }
    public int RxDmaRequestNumber => rxRequest ?? throw NoDma("RX");
    public int TxDmaRequestNumber => txRequest ?? throw NoDma("TX");
    public string RxDmaRequestMacro => UsesBdma ? $"BDMA_REQUEST_{Name}_RX" : $"DMA_REQUEST_{Name}_RX";
    public string TxDmaRequestMacro => UsesBdma ? $"BDMA_REQUEST_{Name}_TX" : $"DMA_REQUEST_{Name}_TX";
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
    public string PeriphClkMacro { get; }
    public ulong PeriphClkVal { get; }

    private InvalidDataException NoDma(string direction) =>
        new($"OSCFG_DMA_DOMAIN: {Part.Part} {Name}.{direction} has no DMA request route");
}
public sealed class IWDGPeripheral : Peripheral
{
    internal IWDGPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint instanceNumber = 0,
        uint registerBase = 0,
        string registerBaseMacro = "")
        : base(part, name, instanceMacro, source)
    {
        InstanceNumber = instanceNumber;
        RegisterBase = registerBase;
        RegisterBaseMacro = registerBaseMacro;
    }

    public uint InstanceNumber { get; }
    public uint RegisterBase { get; }
    public string RegisterBaseMacro { get; }
}
public sealed class JPEGPeripheral : Peripheral
{
    internal JPEGPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint registerBase = 0,
        string registerBaseMacro = "",
        int irq = 0,
        string irqMacro = "",
        uint dmaMasterId = 0,
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string busPeriphMacro = "",
        ulong busPeriphVal = 0)
        : base(part, name, instanceMacro, source)
    {
        RegisterBase = registerBase;
        RegisterBaseMacro = registerBaseMacro;
        InterruptNumber = irq;
        IrqMacro = irqMacro;
        DmaMasterId = dmaMasterId;
        BusGroupMacro = busGroupMacro;
        BusGroupVal = busGroupVal;
        BusPeriphMacro = busPeriphMacro;
        BusPeriphVal = busPeriphVal;
    }

    public uint RegisterBase { get; }
    public string RegisterBaseMacro { get; }
    public int InterruptNumber { get; }
    public string IrqMacro { get; }
    public uint DmaMasterId { get; }
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
}
public sealed class LPTIMPeripheral : Peripheral
{
    internal LPTIMPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class LTDCPeripheral : Peripheral
{
    internal LTDCPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint registerBase = 0,
        int irq = 0,
        string irqMacro = "",
        int erIrq = 0,
        string erIrqMacro = "",
        uint dmaMasterId = 0,
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string busPeriphMacro = "",
        ulong busPeriphVal = 0,
        string periphClkMacro = "",
        ulong periphClkVal = 0)
        : base(part, name, instanceMacro, source)
    {
        RegisterBase = registerBase;
        InterruptNumber = irq;
        IrqMacro = irqMacro;
        ErrorInterruptNumber = erIrq;
        ErrorIrqMacro = erIrqMacro;
        DmaMasterId = dmaMasterId;
        BusGroupMacro = busGroupMacro;
        BusGroupVal = busGroupVal;
        BusPeriphMacro = busPeriphMacro;
        BusPeriphVal = busPeriphVal;
        PeriphClkMacro = periphClkMacro;
        PeriphClkVal = periphClkVal;
    }

    public uint RegisterBase { get; }
    public int InterruptNumber { get; }
    public string IrqMacro { get; }
    public int ErrorInterruptNumber { get; }
    public string ErrorIrqMacro { get; }
    public uint DmaMasterId { get; }
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
    public string PeriphClkMacro { get; }
    public ulong PeriphClkVal { get; }
}
public sealed class MDIOSPeripheral : Peripheral
{
    internal MDIOSPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class OCTOSPIPeripheral : Peripheral
{
    internal OCTOSPIPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint instanceNumber = 0,
        uint registerBase = 0,
        string registerBaseMacro = "",
        uint xipBase = 0,
        string xipBaseMacro = "",
        int irq = 0,
        string irqMacro = "",
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string busPeriphMacro = "",
        ulong busPeriphVal = 0,
        string ioMgrBusPeriphMacro = "",
        ulong ioMgrBusPeriphVal = 0,
        string periphClkMacro = "",
        ulong periphClkVal = 0)
        : base(part, name, instanceMacro, source)
    {
        InstanceNumber = instanceNumber;
        RegisterBase = registerBase;
        RegisterBaseMacro = registerBaseMacro;
        XipBase = xipBase;
        XipBaseMacro = xipBaseMacro;
        InterruptNumber = irq;
        IrqMacro = irqMacro;
        BusGroupMacro = busGroupMacro;
        BusGroupVal = busGroupVal;
        BusPeriphMacro = busPeriphMacro;
        BusPeriphVal = busPeriphVal;
        IoMgrBusPeriphMacro = ioMgrBusPeriphMacro;
        IoMgrBusPeriphVal = ioMgrBusPeriphVal;
        PeriphClkMacro = periphClkMacro;
        PeriphClkVal = periphClkVal;
    }

    public uint InstanceNumber { get; }
    public uint RegisterBase { get; }
    public string RegisterBaseMacro { get; }
    public uint XipBase { get; }
    public string XipBaseMacro { get; }
    public int InterruptNumber { get; }
    public string IrqMacro { get; }
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
    public string IoMgrBusPeriphMacro { get; }
    public ulong IoMgrBusPeriphVal { get; }
    public string PeriphClkMacro { get; }
    public ulong PeriphClkVal { get; }
}
public sealed class OCTOSPIMPeripheral : Peripheral
{
    internal OCTOSPIMPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class OPAMPPeripheral : Peripheral
{
    internal OPAMPPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class OTFDECPeripheral : Peripheral
{
    internal OTFDECPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class PSSIPeripheral : Peripheral
{
    internal PSSIPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class PWRPeripheral : Peripheral
{
    internal PWRPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class QUADSPIPeripheral : Peripheral
{
    internal QUADSPIPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint registerBase = 0,
        string registerBaseMacro = "",
        uint xipBase = 0,
        string xipBaseMacro = "",
        int irq = -1,
        string irqMacro = "",
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string busPeriphMacro = "",
        ulong busPeriphVal = 0,
        string periphClkMacro = "",
        ulong periphClkVal = 0)
        : base(part, name, instanceMacro, source)
    {
        RegisterBase = registerBase;
        RegisterBaseMacro = registerBaseMacro;
        XipBase = xipBase;
        XipBaseMacro = xipBaseMacro;
        InterruptNumber = irq;
        IrqMacro = irqMacro;
        BusGroupMacro = busGroupMacro;
        BusGroupVal = busGroupVal;
        BusPeriphMacro = busPeriphMacro;
        BusPeriphVal = busPeriphVal;
        PeriphClkMacro = periphClkMacro;
        PeriphClkVal = periphClkVal;
    }

    public uint RegisterBase { get; }
    public string RegisterBaseMacro { get; }
    public uint XipBase { get; }
    public string XipBaseMacro { get; }
    public int InterruptNumber { get; }
    public string IrqMacro { get; }
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
    public string PeriphClkMacro { get; }
    public ulong PeriphClkVal { get; }
}
public sealed class RAMECCPeripheral : Peripheral
{
    internal RAMECCPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class RCCPeripheral : Peripheral
{
    internal RCCPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class RNGPeripheral : Peripheral
{
    internal RNGPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint registerBase = 0,
        string registerBaseMacro = "",
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string busPeriphMacro = "",
        ulong busPeriphVal = 0,
        string periphClkMacro = "",
        ulong periphClkVal = 0)
        : base(part, name, instanceMacro, source)
    {
        RegisterBase = registerBase;
        RegisterBaseMacro = registerBaseMacro;
        BusGroupMacro = busGroupMacro;
        BusGroupVal = busGroupVal;
        BusPeriphMacro = busPeriphMacro;
        BusPeriphVal = busPeriphVal;
        PeriphClkMacro = periphClkMacro;
        PeriphClkVal = periphClkVal;
    }

    public uint RegisterBase { get; }
    public string RegisterBaseMacro { get; }
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
    public string PeriphClkMacro { get; }
    public ulong PeriphClkVal { get; }
}
public sealed class RTCPeripheral : Peripheral
{
    internal RTCPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint registerBase = 0,
        string registerBaseMacro = "",
        int alarmIrq = -1,
        string alarmIrqMacro = "",
        int wakeupIrq = -1,
        string wakeupIrqMacro = "",
        byte backupRegCount = 0,
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string busPeriphMacro = "",
        ulong busPeriphVal = 0)
        : base(part, name, instanceMacro, source)
    {
        RegisterBase = registerBase;
        RegisterBaseMacro = registerBaseMacro;
        AlarmInterruptNumber = alarmIrq;
        AlarmIrqMacro = alarmIrqMacro;
        WakeupInterruptNumber = wakeupIrq;
        WakeupIrqMacro = wakeupIrqMacro;
        BackupRegCount = backupRegCount;
        BusGroupMacro = busGroupMacro;
        BusGroupVal = busGroupVal;
        BusPeriphMacro = busPeriphMacro;
        BusPeriphVal = busPeriphVal;
    }

    public uint RegisterBase { get; }
    public string RegisterBaseMacro { get; }
    public int AlarmInterruptNumber { get; }
    public string AlarmIrqMacro { get; }
    public int WakeupInterruptNumber { get; }
    public string WakeupIrqMacro { get; }
    public byte BackupRegCount { get; }
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
}
public sealed class SAIPeripheral : Peripheral
{
    internal SAIPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class SDMMCPeripheral : Peripheral
{
    internal SDMMCPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint instanceNumber = 0,
        uint registerBase = 0,
        int irq = 0,
        uint idmaMasterId = 0,
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string busPeriphMacro = "",
        ulong busPeriphVal = 0,
        string periphClkMacro = "",
        ulong periphClkVal = 0)
        : base(part, name, instanceMacro, source)
    {
        InstanceNumber = instanceNumber;
        RegisterBase = registerBase;
        InterruptNumber = irq;
        IdmaMasterId = idmaMasterId;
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
    public uint IdmaMasterId { get; }
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
    public string PeriphClkMacro { get; }
    public ulong PeriphClkVal { get; }
}
public sealed class SPDIFRXPeripheral : Peripheral
{
    internal SPDIFRXPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class SPIPeripheral : Peripheral
{
    private readonly int? rxRequest;
    private readonly int? txRequest;

    internal SPIPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint instanceNumber = 0,
        uint registerBase = 0,
        int irq = 0,
        int? rx = null,
        int? tx = null,
        bool usesBdma = false,
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string busPeriphMacro = "",
        ulong busPeriphVal = 0,
        string periphClkMacro = "",
        ulong periphClkVal = 0)
        : base(part, name, instanceMacro, source)
    {
        InstanceNumber = instanceNumber;
        RegisterBase = registerBase;
        InterruptNumber = irq;
        rxRequest = rx;
        txRequest = tx;
        UsesBdma = usesBdma;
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
    public bool HasDmaRequests => rxRequest.HasValue && txRequest.HasValue;
    public bool UsesBdma { get; }
    public int RxDmaRequestNumber => rxRequest ?? throw NoDma("RX");
    public int TxDmaRequestNumber => txRequest ?? throw NoDma("TX");
    public string RxDmaRequestMacro => UsesBdma ? $"BDMA_REQUEST_{Name}_RX" : $"DMA_REQUEST_{Name}_RX";
    public string TxDmaRequestMacro => UsesBdma ? $"BDMA_REQUEST_{Name}_TX" : $"DMA_REQUEST_{Name}_TX";
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
    public string PeriphClkMacro { get; }
    public ulong PeriphClkVal { get; }

    private InvalidDataException NoDma(string direction) =>
        new($"OSCFG_DMA_DOMAIN: {Part.Part} {Name}.{direction} has no DMA request route");
}
public sealed class SWPMIPeripheral : Peripheral
{
    internal SWPMIPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class SYSCFGPeripheral : Peripheral
{
    internal SYSCFGPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class TAMPPeripheral : Peripheral
{
    internal TAMPPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class TIMPeripheral : Peripheral
{
    internal TIMPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint instanceNumber = 0,
        uint registerBase = 0,
        byte maxChannels = 0,
        byte apbBus = 0,
        bool is32Bit = false,
        bool hasBdtr = false,
        bool hasTrgo = false,
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string busPeriphMacro = "",
        ulong busPeriphVal = 0,
        int updateIrq = -1,
        string updateIrqMacro = "",
        int? ccIrq = null,
        string ccIrqMacro = "",
        bool hasEncoder = false,
        bool hasSlaveMode = false)
        : base(part, name, instanceMacro, source)
    {
        InstanceNumber = instanceNumber;
        RegisterBase = registerBase;
        MaxChannels = maxChannels;
        ApbBus = apbBus;
        Is32Bit = is32Bit;
        HasBdtr = hasBdtr;
        HasTrgo = hasTrgo;
        BusGroupMacro = busGroupMacro;
        BusGroupVal = busGroupVal;
        BusPeriphMacro = busPeriphMacro;
        BusPeriphVal = busPeriphVal;
        UpdateIrq = updateIrq;
        UpdateIrqMacro = updateIrqMacro;
        CcIrq = ccIrq;
        CcIrqMacro = ccIrqMacro;
        HasEncoder = hasEncoder;
        HasSlaveMode = hasSlaveMode;
    }

    public uint InstanceNumber { get; }
    public uint RegisterBase { get; }
    public byte MaxChannels { get; }
    public byte ApbBus { get; }
    public bool Is32Bit { get; }
    public bool HasBdtr { get; }
    public bool HasTrgo { get; }
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
    public int UpdateIrq { get; }
    public string UpdateIrqMacro { get; }
    public int? CcIrq { get; }
    public string CcIrqMacro { get; }
    public bool HasEncoder { get; }
    public bool HasSlaveMode { get; }
}
public sealed class USBPeripheral : Peripheral
{
    internal USBPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint instanceNumber = 0,
        uint registerBase = 0,
        string registerBaseMacro = "",
        int irq = 0,
        string irqMacro = "",
        byte maxDeviceEndpoints = 0,
        byte maxHostChannels = 0,
        ushort fifoWords = 0,
        bool hasEmbeddedFsPhy = false,
        bool hasUlpiPhy = false,
        uint dmaMasterId = 0,
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string busPeriphMacro = "",
        ulong busPeriphVal = 0,
        string ulpiBusPeriphMacro = "",
        ulong ulpiBusPeriphVal = 0,
        string periphClkMacro = "",
        ulong periphClkVal = 0,
        string signalPrefix = "")
        : base(part, name, instanceMacro, source)
    {
        InstanceNumber = instanceNumber;
        RegisterBase = registerBase;
        RegisterBaseMacro = registerBaseMacro;
        InterruptNumber = irq;
        IrqMacro = irqMacro;
        MaxDeviceEndpoints = maxDeviceEndpoints;
        MaxHostChannels = maxHostChannels;
        FifoWords = fifoWords;
        HasEmbeddedFsPhy = hasEmbeddedFsPhy;
        HasUlpiPhy = hasUlpiPhy;
        DmaMasterId = dmaMasterId;
        BusGroupMacro = busGroupMacro;
        BusGroupVal = busGroupVal;
        BusPeriphMacro = busPeriphMacro;
        BusPeriphVal = busPeriphVal;
        UlpiBusPeriphMacro = ulpiBusPeriphMacro;
        UlpiBusPeriphVal = ulpiBusPeriphVal;
        PeriphClkMacro = periphClkMacro;
        PeriphClkVal = periphClkVal;
        SignalPrefix = signalPrefix;
    }

    public uint InstanceNumber { get; }
    public uint RegisterBase { get; }
    public string RegisterBaseMacro { get; }
    public int InterruptNumber { get; }
    public string IrqMacro { get; }
    public byte MaxDeviceEndpoints { get; }
    public byte MaxHostChannels { get; }
    public ushort FifoWords { get; }
    public bool HasEmbeddedFsPhy { get; }
    public bool HasUlpiPhy { get; }
    public uint DmaMasterId { get; }
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
    public string UlpiBusPeriphMacro { get; }
    public ulong UlpiBusPeriphVal { get; }
    public string PeriphClkMacro { get; }
    public ulong PeriphClkVal { get; }
    public string SignalPrefix { get; }
}
public sealed class VREFBUFPeripheral : Peripheral
{
    internal VREFBUFPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source) { }
}
public sealed class WWDGPeripheral : Peripheral
{
    internal WWDGPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint instanceNumber = 0,
        uint registerBase = 0,
        string registerBaseMacro = "",
        int irq = -1,
        string irqMacro = "",
        string busGroupMacro = "",
        ulong busGroupVal = 0,
        string busPeriphMacro = "",
        ulong busPeriphVal = 0)
        : base(part, name, instanceMacro, source)
    {
        InstanceNumber = instanceNumber;
        RegisterBase = registerBase;
        RegisterBaseMacro = registerBaseMacro;
        InterruptNumber = irq;
        IrqMacro = irqMacro;
        BusGroupMacro = busGroupMacro;
        BusGroupVal = busGroupVal;
        BusPeriphMacro = busPeriphMacro;
        BusPeriphVal = busPeriphVal;
    }

    public uint InstanceNumber { get; }
    public uint RegisterBase { get; }
    public string RegisterBaseMacro { get; }
    public int InterruptNumber { get; }
    public string IrqMacro { get; }
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
}
public sealed partial class PartSelection
{
    public ADCPeripheral ADC1 => Instance<ADCPeripheral>(nameof(ADC1));
    public ADCPeripheral ADC2 => Instance<ADCPeripheral>(nameof(ADC2));
    public ADCPeripheral ADC3 => Instance<ADCPeripheral>(nameof(ADC3));
    public ARTPeripheral ART => Instance<ARTPeripheral>(nameof(ART));
    public BDMAPeripheral BDMA => Instance<BDMAPeripheral>(nameof(BDMA));
    public BDMAPeripheral BDMA1 => Instance<BDMAPeripheral>(nameof(BDMA1));
    public BDMAPeripheral BDMA2 => Instance<BDMAPeripheral>(nameof(BDMA2));
    public CECPeripheral CEC => Instance<CECPeripheral>(nameof(CEC));
    public COMPPeripheral COMP1 => Instance<COMPPeripheral>(nameof(COMP1));
    public COMPPeripheral COMP2 => Instance<COMPPeripheral>(nameof(COMP2));
    public CORDICPeripheral CORDIC => Instance<CORDICPeripheral>(nameof(CORDIC));
    public CRCPeripheral CRC => Instance<CRCPeripheral>(nameof(CRC));
    public CRSPeripheral CRS => Instance<CRSPeripheral>(nameof(CRS));
    public CRYPPeripheral CRYP => Instance<CRYPPeripheral>(nameof(CRYP));
    public DACPeripheral DAC1 => Instance<DACPeripheral>(nameof(DAC1));
    public DACPeripheral DAC2 => Instance<DACPeripheral>(nameof(DAC2));
    public DBGMCUPeripheral DBGMCU => Instance<DBGMCUPeripheral>(nameof(DBGMCU));
    public DCMIPeripheral DCMI => Instance<DCMIPeripheral>(nameof(DCMI));
    public DFSDMPeripheral DFSDM1 => Instance<DFSDMPeripheral>(nameof(DFSDM1));
    public DFSDMPeripheral DFSDM2 => Instance<DFSDMPeripheral>(nameof(DFSDM2));
    public DmaPeripheral DMA1 => Instance<DmaPeripheral>(nameof(DMA1));
    public DmaPeripheral DMA2 => Instance<DmaPeripheral>(nameof(DMA2));
    public DMA2DPeripheral DMA2D => Instance<DMA2DPeripheral>(nameof(DMA2D));
    public DMAMUXPeripheral DMAMUX1 => Instance<DMAMUXPeripheral>(nameof(DMAMUX1));
    public DMAMUXPeripheral DMAMUX2 => Instance<DMAMUXPeripheral>(nameof(DMAMUX2));
    public DSIPeripheral DSI => Instance<DSIPeripheral>(nameof(DSI));
    public DTSPeripheral DTS => Instance<DTSPeripheral>(nameof(DTS));
    public ETHPeripheral ETH => Instance<ETHPeripheral>(nameof(ETH));
    public EXTIPeripheral EXTI => Instance<EXTIPeripheral>(nameof(EXTI));
    public FDCANPeripheral FDCAN1 => Instance<FDCANPeripheral>(nameof(FDCAN1));
    public FDCANPeripheral FDCAN2 => Instance<FDCANPeripheral>(nameof(FDCAN2));
    public FDCANPeripheral FDCAN3 => Instance<FDCANPeripheral>(nameof(FDCAN3));
    public FLASHPeripheral FLASH => Instance<FLASHPeripheral>(nameof(FLASH));
    public FMACPeripheral FMAC => Instance<FMACPeripheral>(nameof(FMAC));
    public FMCPeripheral FMC => Instance<FMCPeripheral>(nameof(FMC));
    public GFXMMUPeripheral GFXMMU => Instance<GFXMMUPeripheral>(nameof(GFXMMU));
    public GPIOPeripheral GPIOA => Instance<GPIOPeripheral>(nameof(GPIOA));
    public GPIOPeripheral GPIOB => Instance<GPIOPeripheral>(nameof(GPIOB));
    public GPIOPeripheral GPIOC => Instance<GPIOPeripheral>(nameof(GPIOC));
    public GPIOPeripheral GPIOD => Instance<GPIOPeripheral>(nameof(GPIOD));
    public GPIOPeripheral GPIOE => Instance<GPIOPeripheral>(nameof(GPIOE));
    public GPIOPeripheral GPIOF => Instance<GPIOPeripheral>(nameof(GPIOF));
    public GPIOPeripheral GPIOG => Instance<GPIOPeripheral>(nameof(GPIOG));
    public GPIOPeripheral GPIOH => Instance<GPIOPeripheral>(nameof(GPIOH));
    public GPIOPeripheral GPIOI => Instance<GPIOPeripheral>(nameof(GPIOI));
    public GPIOPeripheral GPIOJ => Instance<GPIOPeripheral>(nameof(GPIOJ));
    public GPIOPeripheral GPIOK => Instance<GPIOPeripheral>(nameof(GPIOK));
    public HASHPeripheral HASH => Instance<HASHPeripheral>(nameof(HASH));
    public HRTIMPeripheral HRTIM1 => Instance<HRTIMPeripheral>(nameof(HRTIM1));
    public HSEMPeripheral HSEM => Instance<HSEMPeripheral>(nameof(HSEM));
    public I2CPeripheral I2C1 => Instance<I2CPeripheral>(nameof(I2C1));
    public I2CPeripheral I2C2 => Instance<I2CPeripheral>(nameof(I2C2));
    public I2CPeripheral I2C3 => Instance<I2CPeripheral>(nameof(I2C3));
    public I2CPeripheral I2C4 => Instance<I2CPeripheral>(nameof(I2C4));
    public I2CPeripheral I2C5 => Instance<I2CPeripheral>(nameof(I2C5));
    public IWDGPeripheral IWDG1 => Instance<IWDGPeripheral>(nameof(IWDG1));
    public IWDGPeripheral IWDG2 => Instance<IWDGPeripheral>(nameof(IWDG2));
    public JPEGPeripheral JPEG => Instance<JPEGPeripheral>(nameof(JPEG));
    public LPTIMPeripheral LPTIM1 => Instance<LPTIMPeripheral>(nameof(LPTIM1));
    public LPTIMPeripheral LPTIM2 => Instance<LPTIMPeripheral>(nameof(LPTIM2));
    public LPTIMPeripheral LPTIM3 => Instance<LPTIMPeripheral>(nameof(LPTIM3));
    public LPTIMPeripheral LPTIM4 => Instance<LPTIMPeripheral>(nameof(LPTIM4));
    public LPTIMPeripheral LPTIM5 => Instance<LPTIMPeripheral>(nameof(LPTIM5));
    public UartPeripheral LPUART1 => Instance<UartPeripheral>(nameof(LPUART1));
    public LTDCPeripheral LTDC => Instance<LTDCPeripheral>(nameof(LTDC));
    public MDIOSPeripheral MDIOS => Instance<MDIOSPeripheral>(nameof(MDIOS));
    public MDMAPeripheral MDMA => Instance<MDMAPeripheral>(nameof(MDMA));
    public OCTOSPIPeripheral OCTOSPI1 => Instance<OCTOSPIPeripheral>(nameof(OCTOSPI1));
    public OCTOSPIPeripheral OCTOSPI2 => Instance<OCTOSPIPeripheral>(nameof(OCTOSPI2));
    public OCTOSPIMPeripheral OCTOSPIM => Instance<OCTOSPIMPeripheral>(nameof(OCTOSPIM));
    public OPAMPPeripheral OPAMP => Instance<OPAMPPeripheral>(nameof(OPAMP));
    public OPAMPPeripheral OPAMP1 => Instance<OPAMPPeripheral>(nameof(OPAMP1));
    public OPAMPPeripheral OPAMP2 => Instance<OPAMPPeripheral>(nameof(OPAMP2));
    public OTFDECPeripheral OTFDEC1 => Instance<OTFDECPeripheral>(nameof(OTFDEC1));
    public OTFDECPeripheral OTFDEC2 => Instance<OTFDECPeripheral>(nameof(OTFDEC2));
    public PSSIPeripheral PSSI => Instance<PSSIPeripheral>(nameof(PSSI));
    public PWRPeripheral PWR => Instance<PWRPeripheral>(nameof(PWR));
    public QUADSPIPeripheral QUADSPI => Instance<QUADSPIPeripheral>(nameof(QUADSPI));
    public RAMECCPeripheral RAMECC => Instance<RAMECCPeripheral>(nameof(RAMECC));
    public RAMECCPeripheral RAMECC1 => Instance<RAMECCPeripheral>(nameof(RAMECC1));
    public RAMECCPeripheral RAMECC2 => Instance<RAMECCPeripheral>(nameof(RAMECC2));
    public RAMECCPeripheral RAMECC3 => Instance<RAMECCPeripheral>(nameof(RAMECC3));
    public RCCPeripheral RCC => Instance<RCCPeripheral>(nameof(RCC));
    public RNGPeripheral RNG => Instance<RNGPeripheral>(nameof(RNG));
    public RTCPeripheral RTC => Instance<RTCPeripheral>(nameof(RTC));
    public SAIPeripheral SAI1 => Instance<SAIPeripheral>(nameof(SAI1));
    public SAIPeripheral SAI2 => Instance<SAIPeripheral>(nameof(SAI2));
    public SAIPeripheral SAI3 => Instance<SAIPeripheral>(nameof(SAI3));
    public SAIPeripheral SAI4 => Instance<SAIPeripheral>(nameof(SAI4));
    public SDMMCPeripheral SDMMC1 => Instance<SDMMCPeripheral>(nameof(SDMMC1));
    public SDMMCPeripheral SDMMC2 => Instance<SDMMCPeripheral>(nameof(SDMMC2));
    public SPDIFRXPeripheral SPDIFRX => Instance<SPDIFRXPeripheral>(nameof(SPDIFRX));
    public SPIPeripheral SPI1 => Instance<SPIPeripheral>(nameof(SPI1));
    public SPIPeripheral SPI2 => Instance<SPIPeripheral>(nameof(SPI2));
    public SPIPeripheral SPI3 => Instance<SPIPeripheral>(nameof(SPI3));
    public SPIPeripheral SPI4 => Instance<SPIPeripheral>(nameof(SPI4));
    public SPIPeripheral SPI5 => Instance<SPIPeripheral>(nameof(SPI5));
    public SPIPeripheral SPI6 => Instance<SPIPeripheral>(nameof(SPI6));
    public SWPMIPeripheral SWPMI1 => Instance<SWPMIPeripheral>(nameof(SWPMI1));
    public SYSCFGPeripheral SYSCFG => Instance<SYSCFGPeripheral>(nameof(SYSCFG));
    public TAMPPeripheral TAMP => Instance<TAMPPeripheral>(nameof(TAMP));
    public TIMPeripheral TIM1 => Instance<TIMPeripheral>(nameof(TIM1));
    public TIMPeripheral TIM12 => Instance<TIMPeripheral>(nameof(TIM12));
    public TIMPeripheral TIM13 => Instance<TIMPeripheral>(nameof(TIM13));
    public TIMPeripheral TIM14 => Instance<TIMPeripheral>(nameof(TIM14));
    public TIMPeripheral TIM15 => Instance<TIMPeripheral>(nameof(TIM15));
    public TIMPeripheral TIM16 => Instance<TIMPeripheral>(nameof(TIM16));
    public TIMPeripheral TIM17 => Instance<TIMPeripheral>(nameof(TIM17));
    public TIMPeripheral TIM2 => Instance<TIMPeripheral>(nameof(TIM2));
    public TIMPeripheral TIM23 => Instance<TIMPeripheral>(nameof(TIM23));
    public TIMPeripheral TIM24 => Instance<TIMPeripheral>(nameof(TIM24));
    public TIMPeripheral TIM3 => Instance<TIMPeripheral>(nameof(TIM3));
    public TIMPeripheral TIM4 => Instance<TIMPeripheral>(nameof(TIM4));
    public TIMPeripheral TIM5 => Instance<TIMPeripheral>(nameof(TIM5));
    public TIMPeripheral TIM6 => Instance<TIMPeripheral>(nameof(TIM6));
    public TIMPeripheral TIM7 => Instance<TIMPeripheral>(nameof(TIM7));
    public TIMPeripheral TIM8 => Instance<TIMPeripheral>(nameof(TIM8));
    public UartPeripheral UART4 => Instance<UartPeripheral>(nameof(UART4));
    public UartPeripheral UART5 => Instance<UartPeripheral>(nameof(UART5));
    public UartPeripheral UART7 => Instance<UartPeripheral>(nameof(UART7));
    public UartPeripheral UART8 => Instance<UartPeripheral>(nameof(UART8));
    public UartPeripheral UART9 => Instance<UartPeripheral>(nameof(UART9));
    public UartPeripheral USART1 => Instance<UartPeripheral>(nameof(USART1));
    public UartPeripheral USART10 => Instance<UartPeripheral>(nameof(USART10));
    public UartPeripheral USART2 => Instance<UartPeripheral>(nameof(USART2));
    public UartPeripheral USART3 => Instance<UartPeripheral>(nameof(USART3));
    public UartPeripheral USART6 => Instance<UartPeripheral>(nameof(USART6));
    public USBPeripheral USB1_OTG_HS => Instance<USBPeripheral>(nameof(USB1_OTG_HS));
    public USBPeripheral USB2_OTG_FS => Instance<USBPeripheral>(nameof(USB2_OTG_FS));
    public VREFBUFPeripheral VREFBUF => Instance<VREFBUFPeripheral>(nameof(VREFBUF));
    public WWDGPeripheral WWDG1 => Instance<WWDGPeripheral>(nameof(WWDG1));
    public WWDGPeripheral WWDG2 => Instance<WWDGPeripheral>(nameof(WWDG2));
    public ChipPin PA0 => Pin(nameof(PA0));
    public ChipPin PA0_C => Pin(nameof(PA0_C));
    public ChipPin PA1 => Pin(nameof(PA1));
    public ChipPin PA1_C => Pin(nameof(PA1_C));
    public ChipPin PA10 => Pin(nameof(PA10));
    public ChipPin PA11 => Pin(nameof(PA11));
    public ChipPin PA12 => Pin(nameof(PA12));
    public ChipPin PA13 => Pin(nameof(PA13));
    public ChipPin PA14 => Pin(nameof(PA14));
    public ChipPin PA15 => Pin(nameof(PA15));
    public ChipPin PA2 => Pin(nameof(PA2));
    public ChipPin PA3 => Pin(nameof(PA3));
    public ChipPin PA4 => Pin(nameof(PA4));
    public ChipPin PA5 => Pin(nameof(PA5));
    public ChipPin PA6 => Pin(nameof(PA6));
    public ChipPin PA7 => Pin(nameof(PA7));
    public ChipPin PA8 => Pin(nameof(PA8));
    public ChipPin PA9 => Pin(nameof(PA9));
    public ChipPin PB0 => Pin(nameof(PB0));
    public ChipPin PB1 => Pin(nameof(PB1));
    public ChipPin PB10 => Pin(nameof(PB10));
    public ChipPin PB11 => Pin(nameof(PB11));
    public ChipPin PB12 => Pin(nameof(PB12));
    public ChipPin PB13 => Pin(nameof(PB13));
    public ChipPin PB14 => Pin(nameof(PB14));
    public ChipPin PB15 => Pin(nameof(PB15));
    public ChipPin PB2 => Pin(nameof(PB2));
    public ChipPin PB3 => Pin(nameof(PB3));
    public ChipPin PB4 => Pin(nameof(PB4));
    public ChipPin PB5 => Pin(nameof(PB5));
    public ChipPin PB6 => Pin(nameof(PB6));
    public ChipPin PB7 => Pin(nameof(PB7));
    public ChipPin PB8 => Pin(nameof(PB8));
    public ChipPin PB9 => Pin(nameof(PB9));
    public ChipPin PC0 => Pin(nameof(PC0));
    public ChipPin PC1 => Pin(nameof(PC1));
    public ChipPin PC10 => Pin(nameof(PC10));
    public ChipPin PC11 => Pin(nameof(PC11));
    public ChipPin PC12 => Pin(nameof(PC12));
    public ChipPin PC13 => Pin(nameof(PC13));
    public ChipPin PC14 => Pin(nameof(PC14));
    public ChipPin PC15 => Pin(nameof(PC15));
    public ChipPin PC2 => Pin(nameof(PC2));
    public ChipPin PC2_C => Pin(nameof(PC2_C));
    public ChipPin PC3 => Pin(nameof(PC3));
    public ChipPin PC3_C => Pin(nameof(PC3_C));
    public ChipPin PC4 => Pin(nameof(PC4));
    public ChipPin PC5 => Pin(nameof(PC5));
    public ChipPin PC6 => Pin(nameof(PC6));
    public ChipPin PC7 => Pin(nameof(PC7));
    public ChipPin PC8 => Pin(nameof(PC8));
    public ChipPin PC9 => Pin(nameof(PC9));
    public ChipPin PD0 => Pin(nameof(PD0));
    public ChipPin PD1 => Pin(nameof(PD1));
    public ChipPin PD10 => Pin(nameof(PD10));
    public ChipPin PD11 => Pin(nameof(PD11));
    public ChipPin PD12 => Pin(nameof(PD12));
    public ChipPin PD13 => Pin(nameof(PD13));
    public ChipPin PD14 => Pin(nameof(PD14));
    public ChipPin PD15 => Pin(nameof(PD15));
    public ChipPin PD2 => Pin(nameof(PD2));
    public ChipPin PD3 => Pin(nameof(PD3));
    public ChipPin PD4 => Pin(nameof(PD4));
    public ChipPin PD5 => Pin(nameof(PD5));
    public ChipPin PD6 => Pin(nameof(PD6));
    public ChipPin PD7 => Pin(nameof(PD7));
    public ChipPin PD8 => Pin(nameof(PD8));
    public ChipPin PD9 => Pin(nameof(PD9));
    public ChipPin PE0 => Pin(nameof(PE0));
    public ChipPin PE1 => Pin(nameof(PE1));
    public ChipPin PE10 => Pin(nameof(PE10));
    public ChipPin PE11 => Pin(nameof(PE11));
    public ChipPin PE12 => Pin(nameof(PE12));
    public ChipPin PE13 => Pin(nameof(PE13));
    public ChipPin PE14 => Pin(nameof(PE14));
    public ChipPin PE15 => Pin(nameof(PE15));
    public ChipPin PE2 => Pin(nameof(PE2));
    public ChipPin PE3 => Pin(nameof(PE3));
    public ChipPin PE4 => Pin(nameof(PE4));
    public ChipPin PE5 => Pin(nameof(PE5));
    public ChipPin PE6 => Pin(nameof(PE6));
    public ChipPin PE7 => Pin(nameof(PE7));
    public ChipPin PE8 => Pin(nameof(PE8));
    public ChipPin PE9 => Pin(nameof(PE9));
    public ChipPin PF0 => Pin(nameof(PF0));
    public ChipPin PF1 => Pin(nameof(PF1));
    public ChipPin PF10 => Pin(nameof(PF10));
    public ChipPin PF11 => Pin(nameof(PF11));
    public ChipPin PF12 => Pin(nameof(PF12));
    public ChipPin PF13 => Pin(nameof(PF13));
    public ChipPin PF14 => Pin(nameof(PF14));
    public ChipPin PF15 => Pin(nameof(PF15));
    public ChipPin PF2 => Pin(nameof(PF2));
    public ChipPin PF3 => Pin(nameof(PF3));
    public ChipPin PF4 => Pin(nameof(PF4));
    public ChipPin PF5 => Pin(nameof(PF5));
    public ChipPin PF6 => Pin(nameof(PF6));
    public ChipPin PF7 => Pin(nameof(PF7));
    public ChipPin PF8 => Pin(nameof(PF8));
    public ChipPin PF9 => Pin(nameof(PF9));
    public ChipPin PG0 => Pin(nameof(PG0));
    public ChipPin PG1 => Pin(nameof(PG1));
    public ChipPin PG10 => Pin(nameof(PG10));
    public ChipPin PG11 => Pin(nameof(PG11));
    public ChipPin PG12 => Pin(nameof(PG12));
    public ChipPin PG13 => Pin(nameof(PG13));
    public ChipPin PG14 => Pin(nameof(PG14));
    public ChipPin PG15 => Pin(nameof(PG15));
    public ChipPin PG2 => Pin(nameof(PG2));
    public ChipPin PG3 => Pin(nameof(PG3));
    public ChipPin PG4 => Pin(nameof(PG4));
    public ChipPin PG5 => Pin(nameof(PG5));
    public ChipPin PG6 => Pin(nameof(PG6));
    public ChipPin PG7 => Pin(nameof(PG7));
    public ChipPin PG8 => Pin(nameof(PG8));
    public ChipPin PG9 => Pin(nameof(PG9));
    public ChipPin PH0 => Pin(nameof(PH0));
    public ChipPin PH1 => Pin(nameof(PH1));
    public ChipPin PH2 => Pin(nameof(PH2));
    public ChipPin PH3 => Pin(nameof(PH3));
    public ChipPin PH4 => Pin(nameof(PH4));
    public ChipPin PH5 => Pin(nameof(PH5));
    public ChipPin PH6 => Pin(nameof(PH6));
    public ChipPin PH7 => Pin(nameof(PH7));
    public ChipPin PH8 => Pin(nameof(PH8));
    public ChipPin PH9 => Pin(nameof(PH9));
    public ChipPin PH10 => Pin(nameof(PH10));
    public ChipPin PH11 => Pin(nameof(PH11));
    public ChipPin PH12 => Pin(nameof(PH12));
    public ChipPin PH13 => Pin(nameof(PH13));
    public ChipPin PH14 => Pin(nameof(PH14));
    public ChipPin PH15 => Pin(nameof(PH15));
    public ChipPin PI0 => Pin(nameof(PI0));
    public ChipPin PI1 => Pin(nameof(PI1));
    public ChipPin PI2 => Pin(nameof(PI2));
    public ChipPin PI3 => Pin(nameof(PI3));
    public ChipPin PI4 => Pin(nameof(PI4));
    public ChipPin PI5 => Pin(nameof(PI5));
    public ChipPin PI6 => Pin(nameof(PI6));
    public ChipPin PI7 => Pin(nameof(PI7));
    public ChipPin PI8 => Pin(nameof(PI8));
    public ChipPin PI9 => Pin(nameof(PI9));
    public ChipPin PI10 => Pin(nameof(PI10));
    public ChipPin PI11 => Pin(nameof(PI11));
    public ChipPin PI12 => Pin(nameof(PI12));
    public ChipPin PI13 => Pin(nameof(PI13));
    public ChipPin PI14 => Pin(nameof(PI14));
    public ChipPin PI15 => Pin(nameof(PI15));
    public ChipPin PJ0 => Pin(nameof(PJ0));
    public ChipPin PJ1 => Pin(nameof(PJ1));
    public ChipPin PJ2 => Pin(nameof(PJ2));
    public ChipPin PJ3 => Pin(nameof(PJ3));
    public ChipPin PJ4 => Pin(nameof(PJ4));
    public ChipPin PJ5 => Pin(nameof(PJ5));
    public ChipPin PJ6 => Pin(nameof(PJ6));
    public ChipPin PJ7 => Pin(nameof(PJ7));
    public ChipPin PJ8 => Pin(nameof(PJ8));
    public ChipPin PJ9 => Pin(nameof(PJ9));
    public ChipPin PJ10 => Pin(nameof(PJ10));
    public ChipPin PJ11 => Pin(nameof(PJ11));
    public ChipPin PJ12 => Pin(nameof(PJ12));
    public ChipPin PJ13 => Pin(nameof(PJ13));
    public ChipPin PJ14 => Pin(nameof(PJ14));
    public ChipPin PJ15 => Pin(nameof(PJ15));
    public ChipPin PK0 => Pin(nameof(PK0));
    public ChipPin PK1 => Pin(nameof(PK1));
    public ChipPin PK2 => Pin(nameof(PK2));
    public ChipPin PK3 => Pin(nameof(PK3));
    public ChipPin PK4 => Pin(nameof(PK4));
    public ChipPin PK5 => Pin(nameof(PK5));
    public ChipPin PK6 => Pin(nameof(PK6));
    public ChipPin PK7 => Pin(nameof(PK7));
}
