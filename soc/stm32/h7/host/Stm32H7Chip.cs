using System.Globalization;
using System.Runtime.CompilerServices;
using CSConfig.Hardware;
using CSConfig.NuttX;
using ST.STM32.STM32H7.Host;

namespace ST.STM32.STM32H7;

public sealed partial class ChipPin : IPin
{
}

[CSConfigModule("ST.stm32h7")]
public sealed partial class PartSelection : IChip, INuttXChipSymbols
{
    public const uint CpuMasterId = 1u;
    public const uint Dma1MasterId = 2u;
    public const uint Dma2MasterId = 3u;
    public const uint BdmaMasterId = 4u;
    public const uint MdmaMasterId = 5u;
    public const uint Sdmmc1IdmaMasterId = 6u;
    public const uint Sdmmc2IdmaMasterId = 7u;
    public const uint EthDmaMasterId = 8u;
    public const uint UsbOtgDmaMasterId = 9u;
    public const uint LtdcMasterId = 10u;
    public const uint Dma2dMasterId = 11u;

    private const ulong CpuOnlyMask = 0UL;
    private const ulong Dma1Mask = 1UL << (int)Dma1MasterId;
    private const ulong Dma2Mask = 1UL << (int)Dma2MasterId;
    private const ulong BdmaMask = 1UL << (int)BdmaMasterId;
    private const ulong MdmaMask = 1UL << (int)MdmaMasterId;
    private const ulong Sdmmc1IdmaMask = 1UL << (int)Sdmmc1IdmaMasterId;
    private const ulong Sdmmc2IdmaMask = 1UL << (int)Sdmmc2IdmaMasterId;
    private const ulong EthDmaMask = 1UL << (int)EthDmaMasterId;
    private const ulong UsbOtgDmaMask = 1UL << (int)UsbOtgDmaMasterId;
    private const ulong LtdcMask = 1UL << (int)LtdcMasterId;
    private const ulong Dma2dMask = 1UL << (int)Dma2dMasterId;

    private const ulong FlashMastersMask = Dma1Mask | Dma2Mask | MdmaMask | Sdmmc1IdmaMask | Sdmmc2IdmaMask | UsbOtgDmaMask | LtdcMask | Dma2dMask;
    private const ulong AxiSramMastersMask = Dma1Mask | Dma2Mask | MdmaMask | Sdmmc1IdmaMask | Sdmmc2IdmaMask | EthDmaMask | UsbOtgDmaMask | LtdcMask | Dma2dMask;
    private const ulong D2SramMastersMask = Dma1Mask | Dma2Mask | MdmaMask | Sdmmc2IdmaMask | EthDmaMask | UsbOtgDmaMask | LtdcMask | Dma2dMask;
    private const ulong D3SramMastersMask = BdmaMask | MdmaMask;

    public static ulong FmcMastersMask => AxiSramMastersMask;
    public static ulong SdramHeapMastersMask =>
        Dma1Mask | Dma2Mask | MdmaMask | Sdmmc1IdmaMask | Sdmmc2IdmaMask | UsbOtgDmaMask | LtdcMask | Dma2dMask;

    private IReadOnlyDictionary<string, string>? identity;
    private IReadOnlyList<MemoryWindow>? memoryWindows;
    private IReadOnlyList<string>? socCompileDefinitions;

    public string Name => Part;
    public string ArchConfigSymbol => "ARCH_ARM";
    public int AddressBits => 32;
    public IReadOnlyList<string> SocCompileDefinitions => socCompileDefinitions ??=
        [NuttxPart.Length >= 9 ? NuttxPart[..9] + "xx" : NuttxPart + "xx"];
    public string? LinkerEntrySymbol => "start";

    public IReadOnlyDictionary<string, string> Identity => identity ??= BuildIdentity();

    public IReadOnlyList<MemoryWindow> MemoryWindows => memoryWindows ??= BuildMemoryWindows();

    private IReadOnlyList<MemoryWindow> BuildMemoryWindows()
    {
        var list = new List<MemoryWindow>(7)
        {
            new("FLASH",    FlashBase,    FlashBase,    checked((ulong)FlashBytes), FlashMastersMask,   MemoryAccess.ReadExecute,      CachePolicy.WriteThrough, CacheLineBytes),
            new("ITCM",     0x00000000UL, 0x00000000UL, 64UL * 1024UL,              CpuOnlyMask,        MemoryAccess.ReadWriteExecute, CachePolicy.None,         0u),
            new("DTCM",     0x20000000UL, 0x20000000UL, 128UL * 1024UL,             CpuOnlyMask,        MemoryAccess.ReadWrite,        CachePolicy.None,         0u),
            new("AXI_SRAM", AxiSramBase,  AxiSramBase,  AxiSramBytes,               AxiSramMastersMask, MemoryAccess.ReadWrite,        CachePolicy.WriteBack,    CacheLineBytes),
        };

        if (D2Sram3Bytes > 0u)
        {
            // STM32H743/H750: 1:1 split matching MPU R6 (D2_SRAM12 256 KB @ 0x30000000) and R14 (D2_SRAM3 32 KB @ 0x30040000)
            list.Add(new("D2_SRAM12", 0x30000000UL, 0x30000000UL, D2Sram12Bytes, D2SramMastersMask, MemoryAccess.ReadWrite, CachePolicy.WriteBack, CacheLineBytes));
            list.Add(new("D2_SRAM3",  0x30040000UL, 0x30040000UL, D2Sram3Bytes,  D2SramMastersMask, MemoryAccess.ReadWrite, CachePolicy.WriteBack, CacheLineBytes));
        }
        else
        {
            list.Add(new("D2_SRAM",   0x30000000UL, 0x30000000UL, D2Sram12Bytes, D2SramMastersMask, MemoryAccess.ReadWrite, CachePolicy.WriteBack, CacheLineBytes));
        }

        list.Add(new("D3_SRAM4", 0x38000000UL, 0x38000000UL, D3Sram4Bytes, D3SramMastersMask, MemoryAccess.ReadWrite, CachePolicy.WriteBack, CacheLineBytes));
        return list;
    }

    public IReadOnlyList<IProviderNode> Providers => Stm32H7Providers.All;

    public IReadOnlyList<DmaRegionBudget> PlatformDmaBudgets { get; } =
    [
        new(BdmaMasterId, 2048u, 32u, "BDMA dynamic bounce reserve")
    ];

    public void CompileBoardDevices(IPlatform platform, ValidationContext ctx)
    {
        Fdcan.CompileSharedMessageRam(platform, ctx);
        InternalFlash.CompilePartitions(platform, ctx);
    }

    public void CompileOverlayDevices(
        IPlatform basePlatform,
        IReadOnlyList<IDeviceNode> overlayDevices,
        ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(basePlatform);
        ArgumentNullException.ThrowIfNull(overlayDevices);
        ArgumentNullException.ThrowIfNull(ctx);

        foreach (var ltdc in overlayDevices.OfType<Ltdc>())
        {
            ctx.Error(
                ltdc.Source,
                "OSCFG_TOPOLOGY",
                $"LTDC display controller '{ltdc.Name}' is forbidden in a runtime DTB overlay (PLL3 pixel clock is immutable after Stage 0).");
        }

        Fdcan.CompileOverlayMessageRam(basePlatform, overlayDevices, ctx);
        InternalFlash.CompileOverlayPartitions(basePlatform, overlayDevices, ctx);
    }

    public void ValidateDerivedDevices(
        IPlatform mainPlatform,
        IReadOnlyList<IDeviceNode> derivedDevices,
        ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(mainPlatform);
        ArgumentNullException.ThrowIfNull(derivedDevices);
        ArgumentNullException.ThrowIfNull(ctx);

        if (mainPlatform.Clock is Stm32H7ClockPlan clkPlan)
        {
            clkPlan.ValidateDerivedDevices(
                mainPlatform.Devices,
                derivedDevices,
                ctx,
                mainPlatform.Firmware.AlsoSupport);
        }
    }

    public void ValidateOverlayDevices(
        IPlatform basePlatform,
        IReadOnlyList<IDeviceNode> overlayDevices,
        ValidationContext ctx)
    {
        ArgumentNullException.ThrowIfNull(basePlatform);
        ArgumentNullException.ThrowIfNull(overlayDevices);
        ArgumentNullException.ThrowIfNull(ctx);

        // LTDC is already rejected with OSCFG_TOPOLOGY in CompileOverlayDevices;
        // omit it here so boards without explicit Pll3M/Pll3N do not emit a
        // contradictory derived-board PLL3 suggestion.
        IReadOnlyList<IDeviceNode> nonLtdc = overlayDevices.Any(static d => d is Ltdc)
            ? overlayDevices.Where(static d => d is not Ltdc).ToArray()
            : overlayDevices;
        ValidateDerivedDevices(basePlatform, nonLtdc, ctx);
    }

    public IReadOnlyList<CObjectDecl> BuildFirmwareObjects(
        IPlatform mainPlatform,
        IReadOnlyList<IDeviceNode> firmwareDevices)
    {
        ArgumentNullException.ThrowIfNull(mainPlatform);
        ArgumentNullException.ThrowIfNull(firmwareDevices);

        var objects = new List<CObjectDecl>(2);
        if (mainPlatform.Clock is Stm32H7ClockPlan clkPlan)
        {
            clkPlan.ValidateCompatibleFirmwareDevices(
                mainPlatform.Devices,
                firmwareDevices,
                mainPlatform.Firmware.AlsoSupport);
            if (clkPlan.BuildFirmwareObjectAndApply(
                    firmwareDevices,
                    mainPlatform.Firmware.AlsoSupport) is { } clkObj)
            {
                objects.Add(clkObj);
            }
        }
        else if (mainPlatform.Clock.BuildFirmwareObject(
                     firmwareDevices,
                     mainPlatform.Firmware.AlsoSupport) is { } clkObj)
        {
            objects.Add(clkObj);
        }

        if (!string.IsNullOrWhiteSpace(mainPlatform.Chosen.Console))
        {
            string consoleRef = mainPlatform.Chosen.Console.Trim();
            var consoleNode = mainPlatform.Devices.FirstOrDefault(
                d => string.Equals(d.Name, consoleRef, StringComparison.Ordinal));
            if (consoleNode is Uart consoleUart &&
                consoleUart.BuildEarlyUartObject() is { } earlyUartObj)
            {
                objects.Add(earlyUartObj);
            }
        }

        return objects;
    }

    public IReadOnlyList<NuttXConfigSymbol> GetConfigSymbols(BoardDefinition board)
    {
        ArgumentNullException.ThrowIfNull(board);
        string boardSymbol = "ARCH_BOARD_" + board.Name.ToUpperInvariant().Replace('-', '_');
        uint cpuHz = (uint)Math.Min(uint.MaxValue, board.Clock.SystemClockHz);
        uint cpuKhz = Math.Max(1u, cpuHz / 1000u);
        uint loopsPerMsec = Math.Max(1u, cpuHz / 110_000u);

        return
        [
            new("ARCH", NuttXSymbolType.String, Architecture, "board.cs"),
            new(ArchConfigSymbol, NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARCH_FAMILY", NuttXSymbolType.String, "armv7-m", "board.cs"),
            new("ARCH_CHIP", NuttXSymbolType.String, "stm32h7", "board.cs"),
            new("ARCH_BOARD", NuttXSymbolType.String, board.Name, "board.cs"),
            new("ARCH_ARMV7M", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARCH_CORTEXM7", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARM_THUMB", NuttXSymbolType.Bool, "y", "board.cs"),
            new("NCPUS", NuttXSymbolType.Int, "1", "board.cs"),
            new("ENDIAN_BIG", NuttXSymbolType.Bool, "n", "board.cs"),
            new("ARCH_CHIP_STM32H7", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARCH_CHIP_" + NuttxPart, NuttXSymbolType.Bool, "y", "board.cs"),
            new(boardSymbol, NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARCH_HAVE_MPU", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARM_HAVE_MPU_UNIFIED", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARM_MPU_NREGIONS", NuttXSymbolType.Int, "16", "board.cs"),
            new("ARCH_HAVE_FPU", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARCH_HAVE_DPFPU", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARCH_HAVE_LAZYFPU", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARM_HAVE_DSP", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARMV7M_HAVE_ICACHE", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARMV7M_HAVE_DCACHE", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARMV7M_HAVE_ITCM", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARMV7M_HAVE_DTCM", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARMV7M_HAVE_STACKCHECK", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARCH_HAVE_TICKLESS", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARCH_HAVE_TIMEKEEPING", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARCH_HAVE_RAMVECTORS", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARCH_HAVE_RAMFUNCS", NuttXSymbolType.Bool, "y", "board.cs"),
            new("TIMER", NuttXSymbolType.Bool, "y", "board.cs"),
            new("TIMER_ARCH", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARMV7M_SYSTICK", NuttXSymbolType.Bool, "y", "board.cs"),
            new("ARCH_CPUINFO_FREQ_KHZ", NuttXSymbolType.Int, cpuKhz.ToString(CultureInfo.InvariantCulture), "board.cs"),
            new("BOARD_LOOPSPERMSEC", NuttXSymbolType.Int, loopsPerMsec.ToString(CultureInfo.InvariantCulture), "board.cs"),
            new("RAM_START", NuttXSymbolType.Hex, $"0x{AxiSramBase:x8}", "board.cs"),
            new("RAM_SIZE", NuttXSymbolType.Int, AxiSramBytes.ToString(CultureInfo.InvariantCulture), "board.cs"),
            new("FLASH_START", NuttXSymbolType.Hex, $"0x{FlashBase:x8}", "board.cs"),
            new("FLASH_SIZE", NuttXSymbolType.Int, FlashBytes.ToString(CultureInfo.InvariantCulture), "board.cs"),
            new("STM32H7_EXT_IRQ_COUNT", NuttXSymbolType.Int, ExtIrqCount.ToString(CultureInfo.InvariantCulture), "board.cs"),
        ];
    }

    public static void ValidateAxiSramWorkaround(
        PartSelection chip,
        bool requested,
        [CallerFilePath] string callerFile = "",
        [CallerMemberName] string callerMember = "")
    {
        ArgumentNullException.ThrowIfNull(chip);
        if (requested && !chip.SupportsAxiSramWorkaround)
        {
            string file = string.IsNullOrWhiteSpace(callerFile) ? "board.cs" : callerFile;
            string member = string.IsNullOrWhiteSpace(callerMember) ? nameof(ValidateAxiSramWorkaround) : callerMember;
            throw new InvalidDataException(
                $"{file}:{member} OSCFG_TOPOLOGY: The AXI SRAM read-issuing workaround does not apply to {chip.Part}.");
        }
    }

    private IReadOnlyDictionary<string, string> BuildIdentity()
    {
        return new Dictionary<string, string>(StringComparer.Ordinal)
        {
            ["part"] = Part,
            ["nuttx_part"] = NuttxPart,
            ["package"] = Package,
            ["core"] = Core,
            ["isa"] = Isa,
            ["arch_family"] = "armv7-m",
            ["chip_id"] = "stm32h7",
            ["cpu_flags"] = "-mcpu=cortex-m7 -mthumb",
            ["flash_base"] = $"0x{FlashBase:x8}",
            ["flash_bytes"] = FlashBytes.ToString(CultureInfo.InvariantCulture),
            ["ram_base"] = $"0x{AxiSramBase:x8}",
            ["ram_bytes"] = AxiSramBytes.ToString(CultureInfo.InvariantCulture),
            ["ext_irq_count"] = ExtIrqCount.ToString(CultureInfo.InvariantCulture),
            ["cache_line_bytes"] = CacheLineBytes.ToString(CultureInfo.InvariantCulture),
            ["supports_axi_sram_workaround"] = SupportsAxiSramWorkaround.ToString(),
        };
    }
}
