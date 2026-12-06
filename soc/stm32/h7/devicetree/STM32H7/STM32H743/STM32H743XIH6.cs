namespace ST.STM32.STM32H7.STM32H743;

public static class STM32H743XIH6
{
    public static PartSelection Chip { get; } = Stm32H743DeviceTree.Package(
        part: nameof(STM32H743XIH6),
        package: "TFBGA240+25",
        sourceDoc: "DS12110-Rev10-TFBGA240+25",
        sourceSha256: "DS12110-TABLE8-TFBGA240+25",
        nuttxPart: "STM32H743XI",
        flashBytes: 2 * 1024 * 1024,
        bondout: H743PinAfData.BuildTfbga240Bondout());
}
