using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

public abstract record FlashRegion
{
    private FlashRegion() { }

    /// <summary>
    /// Automatically binds to the board's Firmware.Dtb partition (1:1 exact match,
    /// eliminating duplicate address/size constants between Devices and Firmware.Dtb).
    /// </summary>
    public static FlashRegion DtbPartition { get; } = new DtbPartitionRegion();

    /// <summary>
    /// Explicit on-chip Flash address range (must be 128 KB sector-aligned, inside
    /// chip Per-Bank Flash bounds, and outside Sector 0 / Firmware.Dtb / firmware sectors).
    /// </summary>
    public static FlashRegion Range(uint baseAddress, uint sizeBytes) =>
        new ExplicitRangeRegion(baseAddress, sizeBytes);

    internal sealed record DtbPartitionRegion : FlashRegion;
    internal sealed record ExplicitRangeRegion(uint BaseAddress, uint SizeBytes) : FlashRegion;
}

public sealed record InternalFlash : DeviceNode, IBindableDeviceNode
{
    private const string InternalFlashHeader = "<arch/chip/stm32h7_internal_flash.h>";
    private const string HalHeader = Stm32H7Providers.HalHeader;
    private const ulong DualBank2OffsetBytes = 0x00100000UL;

    private static readonly CStruct InternalFlashDriverConfigSchema = new(
        new CType("stm32h7_internal_flash_driver_config_t", InternalFlashHeader),
        [
            new CField("reg_base", new CInt(0UL, CIntKind.UIntPtr)),
            new CField("region_base", new CInt(0UL, CIntKind.UIntPtr)),
            new CField("region_size", new CInt(128u * 1024u, CIntKind.U32)),
            new CField("sector_size", new CInt(128u * 1024u, CIntKind.U32)),
            new CField("flash_word_bytes", new CInt(32u, CIntKind.U32)),
            new CField("allow_xip_execute", new CBool(false)),
        ]);

    public static DriverRef DriverRef { get; } = new(
        Symbol: "stm32h7_internal_flash_driver",
        Compatible: "st,stm32h7-internal-flash",
        Header: InternalFlashHeader,
        ConfigSymbol: "STM32H7_INTERNAL_FLASH",
        Family: MtdFamily.Ref,
        ConfigSchema: InternalFlashDriverConfigSchema,
        SupportsPoll: true,
        SupportsIrq: false,
        SupportsDma: false,
        PrivStateType: new CType("stm32h7_internal_flash_priv_storage", InternalFlashHeader));

    // Self-tagged atomic reference (DSL v3 T3) — zero copy ctor, immune to 'with' cloning.
    private sealed record CompiledPartition(InternalFlash Owner, uint BaseAddress, uint SizeBytes);
    private CompiledPartition? compiledPartition;

    public InternalFlash(
        string name,
        FLASHPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
        : base(name, callerFile, callerMember)
    {
        ArgumentNullException.ThrowIfNull(instance);
        Instance = instance;
    }

    public FLASHPeripheral Instance { get; init; }
    public required FlashRegion Region { get; init; }
    public bool AllowXipExecute { get; init; } = false;

    private PartSelection? BoundPart { get; init; }
    public PartSelection Part => BoundPart ?? Instance.Part;

    /// <summary>
    /// Resolved partition start address; returns 0u safely if Region is DtbPartition
    /// and CompilePartitions() has not yet run on this node instance.
    /// </summary>
    public uint EffectiveRegionBase => Region switch
    {
        FlashRegion.ExplicitRangeRegion r => r.BaseAddress,
        FlashRegion.DtbPartitionRegion => compiledPartition is { } cp && ReferenceEquals(cp.Owner, this)
            ? cp.BaseAddress
            : 0u,
        _ => 0u
    };

    /// <summary>
    /// Resolved partition byte size; returns 0u safely if Region is DtbPartition
    /// and CompilePartitions() has not yet run on this node instance.
    /// </summary>
    public uint EffectiveRegionSize => Region switch
    {
        FlashRegion.ExplicitRangeRegion r => r.SizeBytes,
        FlashRegion.DtbPartitionRegion => compiledPartition is { } cp && ReferenceEquals(cp.Owner, this)
            ? cp.SizeBytes
            : 0u,
        _ => 0u
    };

    public override FamilyRef Family => MtdFamily.Ref;
    public override DriverRef Driver => DriverRef;
    public override InitLevel Level => InitLevel.Bus;
    public override IEnumerable<ResourceUse> Resources => []; // Core AHB3 Flash: always clocked, 0 pins/DMA/IRQ

    public override CValue HwConfig => new CStruct(
        new CType("stm32h7_internal_flash_driver_config_t", InternalFlashHeader),
        [
            new CField("reg_base", !string.IsNullOrWhiteSpace(Instance.RegisterBaseMacro)
                ? new CIdent(Instance.RegisterBaseMacro, HalHeader, Instance.RegisterBase, CIntKind.UIntPtr)
                : new CInt(Instance.RegisterBase, CIntKind.UIntPtr)),
            new CField("region_base", new CInt(EffectiveRegionBase, CIntKind.UIntPtr)),
            new CField("region_size", new CInt(EffectiveRegionSize, CIntKind.U32)),
            new CField("sector_size", new CInt(Part.LineProfile.FlashSectorSizeBytes, CIntKind.U32)),
            new CField("flash_word_bytes", new CInt(Part.LineProfile.FlashWordBytes, CIntKind.U32)),
            new CField("allow_xip_execute", new CBool(AllowXipExecute)),
        ]);

    public override CValue FamilyConfig => new CStruct(
        MtdFamily.Ref.FamilyConfigType,
        [
            new CField("flags", new CInt(0u, CIntKind.U32))
        ]);

    public IDeviceNode Bind(NodeBindContext ctx)
    {
        // InternalFlash holds no peer-node references; returning 'this' on IsRemapOnly
        // preserves compiledPartition.Owner reference identity without invalidating it.
        if (ctx.IsRemapOnly)
            return this;

        var part = Stm32H7BindHelpers.BindPart(ctx, Source, Name);
        var bound = this with { BoundPart = part };
        bound.compiledPartition = null;
        return bound;
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);

    /// <summary>
    /// Single-node local invariant checks only. NEVER calls ctx.Claim("internal-flash-sector", ...):
    /// platform-level DTB resolution, DTB-sector overlap rejection, and sector ResourceKey claims
    /// are exclusively owned by CompilePartitions().
    /// </summary>
    public override void Validate(ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(ctx);

        if (!ReferenceEquals(Instance.Part, Part))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"InternalFlash peripheral '{Instance.Name}' belongs to '{Instance.Part.Part}', expected '{Part.Part}'.");
        }

        if (Instance.RegisterBase == 0u || string.IsNullOrWhiteSpace(Instance.RegisterBaseMacro))
        {
            ctx.Error(Source, "OSCFG_TOPOLOGY",
                $"InternalFlash peripheral '{Instance.Name}' is not routable on '{Part.Part}'.");
        }

        if (Region is null)
        {
            ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                $"InternalFlash '{Name}' requires a non-null FlashRegion (FlashRegion.DtbPartition or FlashRegion.Range(...)).");
            return;
        }

        switch (Region)
        {
            case FlashRegion.ExplicitRangeRegion r:
                ValidateSingleNodeRange(r.BaseAddress, r.SizeBytes, isDtbBinding: false, ctx);
                break;

            case FlashRegion.DtbPartitionRegion:
                if (compiledPartition is { } cp && ReferenceEquals(cp.Owner, this))
                {
                    ValidateSingleNodeRange(cp.BaseAddress, cp.SizeBytes, isDtbBinding: true, ctx);
                }
                break;

            default:
                ctx.Error(Source, "OSCFG_CONFIG_MISSING",
                    $"InternalFlash '{Name}' has an unsupported FlashRegion '{Region.GetType().Name}'.");
                break;
        }
    }

    /// <summary>
    /// Platform-level InternalFlash compiler invoked by Stm32H7Chip.CompileBoardDevices():
    /// 1. Computes Firmware.Dtb physical erase-sector coverage;
    /// 2. Resolves FlashRegion.DtbPartition bindings (strict 1:1, never silently expands);
    /// 3. Rejects any ExplicitRangeRegion overlapping Firmware.Dtb erase-sector coverage;
    /// 4. Exclusively claims every 128 KB sector ResourceKey across all InternalFlash nodes;
    /// 5. Emits OSCFG_FLASH_SAME_BANK warning if a Dual-Bank partition touches Bank 1.
    /// </summary>
    internal static void CompilePartitions(IPlatform platform, ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(platform);
        ArgumentNullException.ThrowIfNull(ctx);

        CompilePartitionsCore(platform.Devices.OfType<InternalFlash>(), platform.Firmware?.Dtb, ctx);
    }

    internal static void CompileOverlayPartitions(
        IPlatform basePlatform,
        IReadOnlyList<IDeviceNode> overlayDevices,
        ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(basePlatform);
        ArgumentNullException.ThrowIfNull(overlayDevices);
        ArgumentNullException.ThrowIfNull(ctx);

        DtbPartition? fwDtb = basePlatform.Firmware?.Dtb;
        foreach (var baseNode in basePlatform.Devices.OfType<InternalFlash>())
        {
            if (baseNode.Region is null)
                continue;

            uint sectorSize = baseNode.Part.LineProfile.FlashSectorSizeBytes;
            ulong baseStart = 0UL;
            ulong baseSize = 0UL;
            bool hasValidRange = false;

            switch (baseNode.Region)
            {
                case FlashRegion.DtbPartitionRegion when fwDtb is not null &&
                    baseNode.IsRangeValidSilent(fwDtb.Address, fwDtb.Size):
                    baseStart = fwDtb.Address;
                    baseSize = fwDtb.Size;
                    hasValidRange = true;
                    break;

                case FlashRegion.ExplicitRangeRegion r when baseNode.IsRangeValidSilent(r.BaseAddress, r.SizeBytes):
                    baseStart = r.BaseAddress;
                    baseSize = r.SizeBytes;
                    hasValidRange = true;
                    break;
            }

            if (!hasValidRange || sectorSize == 0u)
                continue;

            for (ulong sec = baseStart; sec < baseStart + baseSize; sec += sectorSize)
            {
                ctx.TrySeedClaim(
                    new ResourceKey("internal-flash-sector", $"0x{sec:X8}"),
                    baseNode.Source,
                    baseNode.Name);
            }
        }

        CompilePartitionsCore(overlayDevices.OfType<InternalFlash>(), fwDtb, ctx);
    }

    private static void CompilePartitionsCore(
        IEnumerable<InternalFlash> rawNodes,
        DtbPartition? fwDtb,
        ValidationContext ctx)
    {
        var nodes = rawNodes.ToArray();
        if (nodes.Length == 0)
            return;

        foreach (var node in nodes)
        {
            if (node.Region is null)
                continue;

            uint sectorSize = node.Part.LineProfile.FlashSectorSizeBytes;
            bool hasDtbCoverage = TryComputeDtbSectorCoverage(fwDtb, sectorSize, out ulong dtbSecStart, out ulong dtbSecEnd);

            ulong resolvedBase = 0UL;
            ulong resolvedSize = 0UL;
            bool validForClaim = false;

            switch (node.Region)
            {
                case FlashRegion.DtbPartitionRegion:
                    if (fwDtb is null)
                    {
                        ctx.Error(node.Source, "OSCFG_CONFIG_MISSING",
                            $"InternalFlash '{node.Name}' uses FlashRegion.DtbPartition, but Firmware.Dtb is not configured.");
                        continue;
                    }

                    if (node.ValidateSingleNodeRange(fwDtb.Address, fwDtb.Size, isDtbBinding: true, ctx))
                    {
                        uint baseU32 = checked((uint)fwDtb.Address);
                        uint sizeU32 = checked((uint)fwDtb.Size);
                        node.compiledPartition = new CompiledPartition(node, baseU32, sizeU32);
                        resolvedBase = baseU32;
                        resolvedSize = sizeU32;
                        validForClaim = true;
                    }
                    else
                    {
                        node.compiledPartition = null;
                    }
                    break;

                case FlashRegion.ExplicitRangeRegion r:
                    if (hasDtbCoverage && r.SizeBytes > 0u)
                    {
                        ulong rStart = r.BaseAddress;
                        ulong rEnd = rStart + r.SizeBytes;
                        if (rStart < dtbSecEnd && dtbSecStart < rEnd)
                        {
                            ctx.Error(node.Source, "OSCFG_RESOURCE_CONFLICT",
                                $"InternalFlash '{node.Name}' explicit range [0x{rStart:X8}..0x{rEnd:X8}) overlaps Firmware.Dtb erase-sector coverage [0x{dtbSecStart:X8}..0x{dtbSecEnd:X8}). Use FlashRegion.DtbPartition to bind the board's DTB partition.");
                        }
                    }

                    if (node.IsRangeValidSilent(r.BaseAddress, r.SizeBytes))
                    {
                        resolvedBase = r.BaseAddress;
                        resolvedSize = r.SizeBytes;
                        validForClaim = true;
                    }
                    break;
            }

            if (!validForClaim)
                continue;

            for (ulong sec = resolvedBase; sec < resolvedBase + resolvedSize; sec += sectorSize)
            {
                ctx.Claim(
                    new ResourceKey("internal-flash-sector", $"0x{sec:X8}"),
                    node.Source,
                    node.Name,
                    "OSCFG_RESOURCE_CONFLICT");
            }

            if (node.Part.LineProfile.FlashBankCount == 2 && node.Part.FlashBytes > 0)
            {
                uint bank1Bytes = checked((uint)node.Part.FlashBytes / node.Part.LineProfile.FlashBankCount);
                ulong bank1Start = node.Part.FlashBase;
                ulong bank1End = bank1Start + bank1Bytes;
                if (resolvedBase < bank1End && bank1Start < resolvedBase + resolvedSize)
                {
                    ctx.Warning(
                        node.Source,
                        "OSCFG_FLASH_SAME_BANK",
                        $"InternalFlash '{node.Name}' [0x{resolvedBase:X8}..0x{resolvedBase + resolvedSize:X8}) intersects Bank 1 on dual-bank {node.Part.Part}; erasing or writing Bank 1 stalls firmware instruction fetches from Bank 1. Move this partition to Bank 2 for true Read-While-Write (RWW).");
                }
            }
        }
    }

    private static bool TryComputeDtbSectorCoverage(
        DtbPartition? dtb,
        uint sectorSize,
        out ulong sectorStart,
        out ulong sectorEnd)
    {
        sectorStart = 0UL;
        sectorEnd = 0UL;
        if (dtb is null || dtb.Size == 0UL || sectorSize == 0u || dtb.Address > ulong.MaxValue - dtb.Size)
            return false;

        ulong dtbEnd = dtb.Address + dtb.Size;
        if (dtbEnd > ulong.MaxValue - (sectorSize - 1UL))
            return false;

        sectorStart = dtb.Address - (dtb.Address % sectorSize);
        sectorEnd = ((dtbEnd + sectorSize - 1UL) / sectorSize) * sectorSize;
        return sectorEnd > sectorStart;
    }

    private bool IsRangeValidSilent(ulong baseAddr, ulong sizeBytes)
    {
        uint sectorSize = Part.LineProfile.FlashSectorSizeBytes;
        if (sizeBytes == 0UL ||
            baseAddr > uint.MaxValue ||
            sizeBytes > uint.MaxValue ||
            baseAddr > ulong.MaxValue - sizeBytes ||
            baseAddr + sizeBytes > (ulong)uint.MaxValue + 1UL)
        {
            return false;
        }

        if (baseAddr % sectorSize != 0UL || sizeBytes % sectorSize != 0UL)
            return false;

        if (!IsWithinPerBankBounds(baseAddr, sizeBytes))
            return false;

        if (baseAddr < (ulong)Part.FlashBase + sectorSize)
            return false;

        return true;
    }

    private bool ValidateSingleNodeRange(
        ulong baseAddr,
        ulong sizeBytes,
        bool isDtbBinding,
        ValidationContext ctx)
    {
        uint sectorSize = Part.LineProfile.FlashSectorSizeBytes;
        string label = isDtbBinding ? $"InternalFlash '{Name}' (Firmware.Dtb)" : $"InternalFlash '{Name}'";
        bool ok = true;

        if (sizeBytes == 0UL ||
            baseAddr > uint.MaxValue ||
            sizeBytes > uint.MaxValue ||
            baseAddr > ulong.MaxValue - sizeBytes ||
            baseAddr + sizeBytes > (ulong)uint.MaxValue + 1UL)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"{label} range [0x{baseAddr:X}, size={sizeBytes}) must be non-empty and fit within the 32-bit address space.");
            return false;
        }

        if (baseAddr % sectorSize != 0UL)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"{label} base address 0x{baseAddr:X8} must be aligned to {sectorSize}-byte Flash sector size.");
            ok = false;
        }

        if (sizeBytes % sectorSize != 0UL)
        {
            string hint = isDtbBinding
                ? $" Set Firmware.Dtb.Size explicitly to an exact multiple of {sectorSize} bytes (no silent expansion)."
                : string.Empty;
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"{label} size {sizeBytes} bytes must be an exact non-zero multiple of {sectorSize}-byte Flash sector size.{hint}");
            ok = false;
        }

        if (!IsWithinPerBankBounds(baseAddr, sizeBytes))
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"{label} range [0x{baseAddr:X8}..0x{baseAddr + sizeBytes:X8}) lies outside {Part.Part} on-chip Flash banks ({Part.FlashBytes} bytes, {Part.LineProfile.FlashBankCount} bank(s)).");
            ok = false;
        }
        else if (baseAddr < (ulong)Part.FlashBase + sectorSize)
        {
            ctx.Error(Source, "OSCFG_VALUE_RANGE",
                $"{label} range [0x{baseAddr:X8}..0x{baseAddr + sizeBytes:X8}) touches Sector 0 (0x{Part.FlashBase:X8}..0x{(ulong)Part.FlashBase + sectorSize:X8}), which holds the vector table and boot image.");
            ok = false;
        }

        return ok;
    }

    private bool IsWithinPerBankBounds(ulong baseAddr, ulong sizeBytes)
    {
        if (Part.FlashBytes <= 0)
            return false;

        byte bankCount = Part.LineProfile.FlashBankCount;
        uint totalFlashBytes = checked((uint)Part.FlashBytes);
        if (totalFlashBytes % bankCount != 0u)
            return false;

        ulong bankSize = totalFlashBytes / bankCount;
        ulong bank1Base = Part.FlashBase;
        ulong bank1End = bank1Base + bankSize;
        ulong endAddr = baseAddr + sizeBytes;

        if (bankCount == 1)
        {
            return baseAddr >= bank1Base && endAddr <= bank1End;
        }

        // Dual-bank STM32H7: Bank 2 starts at 0x08100000 (contiguous for 2 MB, gap [0x08080000..0x08100000) for 1 MB Dual-Bank).
        ulong bank2Base = Math.Max(bank1End, bank1Base + DualBank2OffsetBytes);
        ulong bank2End = bank2Base + bankSize;

        bool inBank1 = baseAddr >= bank1Base && endAddr <= bank1End;
        bool inBank2 = baseAddr >= bank2Base && endAddr <= bank2End;
        bool contiguous = (bank1End == bank2Base) && (baseAddr >= bank1Base && endAddr <= bank2End);
        return inBank1 || inBank2 || contiguous;
    }

    /// <summary>One-liner factory for binding the board's Firmware.Dtb partition as an MTD device.</summary>
    public static InternalFlash ForDtbPartition(
        string name,
        FLASHPeripheral instance,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "") =>
        new(name, instance, callerFile, callerMember) { Region = FlashRegion.DtbPartition };

    public static DriverSupport Support(
        uint maxDevices = 1,
        [CallerFilePath] string file = "",
        [CallerMemberName] string member = "") =>
        MtdFamily.Support(DriverRef, maxDevices, file: file, member: member);
}
