using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public sealed record Jpeg : JpegNodeBase
{
    public const byte MinNvicPriority = Stm32H7Providers.MinNvicPriority;
    public const byte MaxNvicPriority = Stm32H7Providers.MaxNvicPriority;
    public const byte DefaultNvicPriority = 11;

    // lcm(384, 256, 192, 64, 32) = 768 B; max <= 64,512 B (84 * 768 < 65,536 B MDMA BNDT ceiling).
    public const uint McuBufAlignmentGranularity = 768u;
    public const uint MinMcuBufBytes = 768u;
    public const uint MaxMcuBufBytes = 64_512u;
    public const uint DefaultMcuBufBytes = 12_288u;

    // JPEG FIFO threshold is 8 words (32 B); max 32 B-aligned MDMA block is 65,504 B.
    public const uint BsBufAlignmentGranularity = 32u;
    public const uint MinBsBufBytes = 1_024u;
    public const uint MaxBsBufBytes = 65_504u;
    public const uint DefaultBsBufBytes = 4_096u;

    private const string VariantHeader = Stm32H7Providers.VariantHeader;
    private const string JpegHeader = "<arch/chip/stm32h7_jpeg.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const string LlBusHeader = Stm32H7Providers.LlBusHeader;

    private static readonly CStruct JpegDriverConfigSchema = new(
        new CType("stm32h7_jpeg_driver_config_t", JpegHeader),
        [
            new CField("instance", new CInt(0UL, CIntKind.UIntPtr)),
            new CField("mcu_buf0", new CRefStorage(new StorageRequest("proto_jpeg_mcu0", DefaultMcuBufBytes, ChipCacheGeometry.MinDmaAlignBytes))),
            new CField("mcu_buf1", new CRefStorage(new StorageRequest("proto_jpeg_mcu1", DefaultMcuBufBytes, ChipCacheGeometry.MinDmaAlignBytes))),
            new CField("bs_buf0", new CRefStorage(new StorageRequest("proto_jpeg_bs0", DefaultBsBufBytes, ChipCacheGeometry.MinDmaAlignBytes))),
            new CField("bs_buf1", new CRefStorage(new StorageRequest("proto_jpeg_bs1", DefaultBsBufBytes, ChipCacheGeometry.MinDmaAlignBytes))),
            new CField("dma_master_id", new CInt(PartSelection.MdmaMasterId, CIntKind.U32)),
            new CField("mcu_buf_bytes", new CInt(DefaultMcuBufBytes, CIntKind.U32)),
            new CField("bs_buf_bytes", new CInt(DefaultBsBufBytes, CIntKind.U32)),
            new CField("in_mdma_channel", new CInt(0UL, CIntKind.U8)),
            new CField("out_mdma_channel", new CInt(1UL, CIntKind.U8)),
            new CField("nvic_priority", new CInt(DefaultNvicPriority, CIntKind.U8))
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_jpeg_driver",
        Compatible: "st,stm32h7-jpeg",
        Header: JpegHeader,
        ConfigSymbol: "STM32H7_JPEG",
        Family: JpegFamily.Ref,
        ConfigSchema: JpegDriverConfigSchema,
        SupportsPoll: false,
        SupportsIrq: true,
        SupportsDma: true,
        SupportedMasterMask: 1UL << (int)PartSelection.MdmaMasterId,
        PrivStateType: new CType("stm32h7_jpeg_priv_storage", JpegHeader));

    private StorageRequest? mcuBuf0Storage;
    private StorageRequest? mcuBuf1Storage;
    private StorageRequest? bsBuf0Storage;
    private StorageRequest? bsBuf1Storage;

    public Jpeg(
        string name,
        JPEGPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, null, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    public JPEGPeripheral Instance { get; init; }
    public ChipMdmaChannel? InMdma { get; init; }
    public ChipMdmaChannel? OutMdma { get; init; }

    // Single shared NVIC priority for both JPEG_IRQn and MDMA_IRQn to prevent equal-priority preemption races.
    public byte NvicPriority { get; init; } = DefaultNvicPriority;
    public uint McuBufBytes { get; init; } = DefaultMcuBufBytes;
    public uint BsBufBytes { get; init; } = DefaultBsBufBytes;

    private PartSelection? BoundPart { get; init; }
    public PartSelection Part => BoundPart ?? Instance.Part;

    public ChipMdmaChannel EffectiveInMdma => InMdma ?? Part.MDMA.Channel0;
    public ChipMdmaChannel EffectiveOutMdma => OutMdma ?? Part.MDMA.Channel1;

    private uint EffectiveStorageAlign => Math.Max(ChipCacheGeometry.MinDmaAlignBytes, Part.CacheLineBytes);

    private StorageRequest McuBuf0Storage =>
        StorageRequest.GetOrRebuild(ref mcuBuf0Storage, $"jpeg_{Name}_mcu0", McuBufBytes, EffectiveStorageAlign);

    private StorageRequest McuBuf1Storage =>
        StorageRequest.GetOrRebuild(ref mcuBuf1Storage, $"jpeg_{Name}_mcu1", McuBufBytes, EffectiveStorageAlign);

    private StorageRequest BsBuf0Storage =>
        StorageRequest.GetOrRebuild(ref bsBuf0Storage, $"jpeg_{Name}_bs0", BsBufBytes, EffectiveStorageAlign);

    private StorageRequest BsBuf1Storage =>
        StorageRequest.GetOrRebuild(ref bsBuf1Storage, $"jpeg_{Name}_bs1", BsBufBytes, EffectiveStorageAlign);

    public override DriverRef Driver => DriverRef;

    public override IEnumerable<StorageRequest> Storage =>
        [McuBuf0Storage, McuBuf1Storage, BsBuf0Storage, BsBuf1Storage];

    public override IDeviceNode Bind(NodeBindContext ctx)
    {
        var clone = (Jpeg)base.Bind(ctx);
        if (ctx.IsRemapOnly)
            return clone;

        var part = Stm32H7BindHelpers.BindPart(ctx, Source, Name);
        return clone with { BoundPart = part };
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    public override IEnumerable<ResourceUse> Resources
    {
        get
        {
            // 1. AHB3 JPGDEC peripheral clock gate (fixed HCLK3 kernel clock, hal_periph_clk = 0UL)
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

            // 2. NVIC JPEG_IRQn (121) using the same NvicPriority passed to stm32h7_mdma_claim() for MDMA_IRQn (122)
            var irqCfg = new CStruct(
                Stm32H7Providers.Irq.ConfigType,
                [
                    new CField("irqn", new CIdent(Instance.IrqMacro, HalHeader, unchecked((ulong)(long)Instance.InterruptNumber), CIntKind.I32)),
                    new CField("priority", new CInt(NvicPriority, CIntKind.U8))
                ]);
            yield return new ResourceUse(
                Stm32H7Providers.Irq,
                irqCfg,
                [new ResourceKey("irq", $"IRQ:{Instance.InterruptNumber}")]);
        }
    }

    public override CValue HwConfig
    {
        get
        {
            var effIn = EffectiveInMdma;
            var effOut = EffectiveOutMdma;
            return new CStruct(
                Driver.ConfigType,
                [
                    new CField("instance", new CIdent(Instance.RegisterBaseMacro, HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)),
                    new CField("mcu_buf0", new CRefStorage(McuBuf0Storage)),
                    new CField("mcu_buf1", new CRefStorage(McuBuf1Storage)),
                    new CField("bs_buf0", new CRefStorage(BsBuf0Storage)),
                    new CField("bs_buf1", new CRefStorage(BsBuf1Storage)),
                    new CField("dma_master_id", new CInt(Instance.DmaMasterId, CIntKind.U32)),
                    new CField("mcu_buf_bytes", new CInt(McuBufBytes, CIntKind.U32)),
                    new CField("bs_buf_bytes", new CInt(BsBufBytes, CIntKind.U32)),
                    new CField("in_mdma_channel", new CInt((ulong)effIn.Number, CIntKind.U8)),
                    new CField("out_mdma_channel", new CInt((ulong)effOut.Number, CIntKind.U8)),
                    new CField("nvic_priority", new CInt(NvicPriority, CIntKind.U8))
                ]);
        }
    }

    internal static void ValidateAlsoSupportClock(
        Stm32H7FirmwareClockContext fwClock,
        SourceRef source,
        ValidationContext ctx)
    {
        if (fwClock.Plan.LineProfile is not { HasJpeg: true })
        {
            ctx.Error(source, "OSCFG_TOPOLOGY",
                $"Firmware.AlsoSupport includes STM32H7_JPEG, which is not supported on SoC line '{fwClock.Plan.LineProfile?.LineName ?? "unknown"}'.");
        }
    }

    public override void Validate(ValidationContext ctx)
    {
        base.Validate(ctx);

        if (!Part.LineProfile.HasJpeg)
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"JPEG '{Name}' is not supported on '{Part.Part}' ({Part.LineProfile.LineName}).");
        }

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"JPEG peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u || Instance.DmaMasterId == 0u ||
            Instance.InterruptNumber <= 0 ||
            string.IsNullOrWhiteSpace(Instance.RegisterBaseMacro) ||
            string.IsNullOrWhiteSpace(Instance.BusGroupMacro) ||
            string.IsNullOrWhiteSpace(Instance.BusPeriphMacro) ||
            string.IsNullOrWhiteSpace(Instance.IrqMacro))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"JPEG peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        ctx.Claim(new ResourceKey("jpeg", Instance.Name), Source, Name, "OSCFG_RESOURCE_CONFLICT");

        var effIn = EffectiveInMdma;
        var effOut = EffectiveOutMdma;

        if (!ReferenceEquals(effIn.Controller.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"JPEG '{Name}' InMdma channel MDMA.CH{effIn.Number} belongs to '{effIn.Controller.Part.Part}', expected '{Part.Part}'.");
        }

        if (!ReferenceEquals(effOut.Controller.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"JPEG '{Name}' OutMdma channel MDMA.CH{effOut.Number} belongs to '{effOut.Controller.Part.Part}', expected '{Part.Part}'.");
        }

        if (effIn.Number == effOut.Number)
        {
            ctx.Error(Source, "OSCFG_RESOURCE_CONFLICT",
                $"JPEG '{Name}' InMdma and OutMdma cannot share MDMA channel {effIn.Number}.");
            ctx.Claim(new ResourceKey("mdma-channel", $"MDMA.CH{effIn.Number}"), Source, Name, "OSCFG_RESOURCE_CONFLICT");
        }
        else
        {
            ctx.Claim(new ResourceKey("mdma-channel", $"MDMA.CH{effIn.Number}"), Source, Name, "OSCFG_RESOURCE_CONFLICT");
            ctx.Claim(new ResourceKey("mdma-channel", $"MDMA.CH{effOut.Number}"), Source, Name, "OSCFG_RESOURCE_CONFLICT");
        }

        Stm32H7Providers.ValidateNvicPriority(ctx, Source, $"JPEG '{Name}' NvicPriority", NvicPriority);

        uint align = EffectiveStorageAlign;
        if (McuBufBytes < MinMcuBufBytes || McuBufBytes > MaxMcuBufBytes ||
            (McuBufBytes % McuBufAlignmentGranularity) != 0u ||
            (McuBufBytes % align) != 0u)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"JPEG '{Name}' McuBufBytes ({McuBufBytes}) must be a multiple of {McuBufAlignmentGranularity} bytes (and cache line {align} bytes) within [{MinMcuBufBytes}..{MaxMcuBufBytes}].");
        }

        uint bsAlign = Math.Max(BsBufAlignmentGranularity, align);
        if (BsBufBytes < MinBsBufBytes || BsBufBytes > MaxBsBufBytes ||
            (BsBufBytes % bsAlign) != 0u)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"JPEG '{Name}' BsBufBytes ({BsBufBytes}) must be a multiple of {bsAlign} bytes within [{MinBsBufBytes}..{MaxBsBufBytes}].");
        }
    }

    public static DriverSupport Support(
        uint maxDevices = 1,
        uint? storageBytes = null,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        JpegFamily.Support(DriverRef, maxDevices, storageBytes, file: file, member: member);
}
