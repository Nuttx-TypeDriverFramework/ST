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
