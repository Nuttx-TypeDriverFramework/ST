namespace ST.STM32.STM32H7;

public class DmaPeripheral : Peripheral
{
    private readonly ChipDmaStream[] streams;
    internal DmaPeripheral(PartSelection part, string name, string instanceMacro, string source, uint masterId, int[] irqs, bool isBdma = false)
        : base(part, name, instanceMacro, source)
    {
        if (irqs.Length != 8)
            throw new InvalidDataException($"OSCFG_DMA_EXHAUSTED: {name} requires eight DMA stream/channel IRQs");
        MasterId = masterId;
        IsBdma = isBdma;
        streams = irqs.Select((irq, index) => new ChipDmaStream(this, index, irq)).ToArray();
    }
    public uint MasterId { get; }
    public bool IsBdma { get; }
    protected ChipDmaStream GetStream(int index) => streams[index];
    public ChipDmaStream Stream0 => streams[0];
    public ChipDmaStream Stream1 => streams[1];
    public ChipDmaStream Stream2 => streams[2];
    public ChipDmaStream Stream3 => streams[3];
    public ChipDmaStream Stream4 => streams[4];
    public ChipDmaStream Stream5 => streams[5];
    public ChipDmaStream Stream6 => streams[6];
    public ChipDmaStream Stream7 => streams[7];
}

public sealed class BDMAPeripheral : DmaPeripheral
{
    internal BDMAPeripheral(PartSelection part, string name, string instanceMacro, string source, uint masterId, int[] irqs)
        : base(part, name, instanceMacro, source, masterId, irqs, isBdma: true)
    {
    }

    internal BDMAPeripheral(PartSelection part, string name, string instanceMacro, string source)
        : base(part, name, instanceMacro, source, PartSelection.BdmaMasterId, [0, 0, 0, 0, 0, 0, 0, 0], isBdma: true)
    {
    }

    public ChipDmaStream Channel0 => GetStream(0);
    public ChipDmaStream Channel1 => GetStream(1);
    public ChipDmaStream Channel2 => GetStream(2);
    public ChipDmaStream Channel3 => GetStream(3);
    public ChipDmaStream Channel4 => GetStream(4);
    public ChipDmaStream Channel5 => GetStream(5);
    public ChipDmaStream Channel6 => GetStream(6);
    public ChipDmaStream Channel7 => GetStream(7);
}

public sealed class ChipDmaStream
{
    internal ChipDmaStream(DmaPeripheral controller, int number, int interruptNumber)
        => (Controller, Number, InterruptNumber) = (controller, number, interruptNumber);
    public DmaPeripheral Controller { get; }
    public int Number { get; }
    public int InterruptNumber { get; }
    public bool IsBdma => Controller.IsBdma;
}

public sealed class MDMAPeripheral : Peripheral
{
    private readonly ChipMdmaChannel[] channels;

    internal MDMAPeripheral(
        PartSelection part,
        string name,
        string instanceMacro,
        string source,
        uint registerBase = 0x52000000u,
        uint masterId = PartSelection.MdmaMasterId,
        int irq = 122,
        string irqMacro = "MDMA_IRQn",
        string busGroupMacro = "STM32H7_LL_BUS_AHB3_GRP1",
        ulong busGroupVal = 3UL,
        string busPeriphMacro = "LL_AHB3_GRP1_PERIPH_MDMA",
        ulong busPeriphVal = 0x00000001UL)
        : base(part, name, instanceMacro, source)
    {
        RegisterBase = registerBase;
        MasterId = masterId;
        InterruptNumber = irq;
        IrqMacro = irqMacro;
        BusGroupMacro = busGroupMacro;
        BusGroupVal = busGroupVal;
        BusPeriphMacro = busPeriphMacro;
        BusPeriphVal = busPeriphVal;
        channels = new ChipMdmaChannel[16];
        for (int i = 0; i < 16; i++)
        {
            channels[i] = new ChipMdmaChannel(
                this,
                i,
                registerBase + 0x40u + (uint)i * 0x40u,
                $"MDMA_Channel{i}_BASE",
                masterId,
                irq,
                irqMacro);
        }
    }

    public uint RegisterBase { get; }
    public uint MasterId { get; }
    public int InterruptNumber { get; }
    public string IrqMacro { get; }
    public string BusGroupMacro { get; }
    public ulong BusGroupVal { get; }
    public string BusPeriphMacro { get; }
    public ulong BusPeriphVal { get; }
    public IReadOnlyList<ChipMdmaChannel> Channels => channels;
    public ChipMdmaChannel Channel(int index) => channels[index];
    public ChipMdmaChannel Channel0 => channels[0];
    public ChipMdmaChannel Channel1 => channels[1];
    public ChipMdmaChannel Channel2 => channels[2];
    public ChipMdmaChannel Channel3 => channels[3];
    public ChipMdmaChannel Channel4 => channels[4];
    public ChipMdmaChannel Channel5 => channels[5];
    public ChipMdmaChannel Channel6 => channels[6];
    public ChipMdmaChannel Channel7 => channels[7];
    public ChipMdmaChannel Channel8 => channels[8];
    public ChipMdmaChannel Channel9 => channels[9];
    public ChipMdmaChannel Channel10 => channels[10];
    public ChipMdmaChannel Channel11 => channels[11];
    public ChipMdmaChannel Channel12 => channels[12];
    public ChipMdmaChannel Channel13 => channels[13];
    public ChipMdmaChannel Channel14 => channels[14];
    public ChipMdmaChannel Channel15 => channels[15];
}

public sealed class ChipMdmaChannel
{
    internal ChipMdmaChannel(
        MDMAPeripheral controller,
        int number,
        uint channelBase,
        string channelBaseMacro,
        uint masterId,
        int irqNumber,
        string irqMacro)
    {
        Controller = controller;
        Number = number;
        ChannelBase = channelBase;
        ChannelBaseMacro = channelBaseMacro;
        MasterId = masterId;
        IrqNumber = irqNumber;
        IrqMacro = irqMacro;
    }

    public MDMAPeripheral Controller { get; }
    public int Number { get; }
    public uint ChannelBase { get; }
    public string ChannelBaseMacro { get; }
    public uint MasterId { get; }
    public int IrqNumber { get; }
    public string IrqMacro { get; }
}
