#:project ../Stm32H7Host.csproj
#:property PublishAot=false
using System.Runtime.CompilerServices;
using System.Text.Json;
using CSConfig.Hardware;
using CSConfig.NuttX;
using CSConfig.NuttX.Families;
using ST.STM32.STM32H7;
using ST.STM32.STM32H7.Host;
using ST.STM32.STM32H7.STM32H723;
using ST.STM32.STM32H7.STM32H743;

static void Check(bool cond, string msg)
{
    if (!cond)
        throw new InvalidOperationException("H743JpegChecks failed: " + msg);
}

static void ExpectOscfgError(Action action, string expectedCategory, string expectedSubstring, string caseName)
{
    try
    {
        action();
    }
    catch (InvalidDataException ex)
    {
        Check(ex.Message.Contains(expectedCategory, StringComparison.Ordinal),
            $"[{caseName}] Expected category '{expectedCategory}', got:\n{ex.Message}");
        Check(ex.Message.Contains(expectedSubstring, StringComparison.OrdinalIgnoreCase),
            $"[{caseName}] Expected substring '{expectedSubstring}', got:\n{ex.Message}");
        return;
    }

    throw new InvalidOperationException($"[{caseName}] Expected InvalidDataException ({expectedCategory}), but succeeded.");
}

var h743 = STM32H743XIH6.Chip;
var h723 = STM32H723ZGT6.Chip;

// 1. Silicon model verification: H743 JPEG + MDMA vs H723 MDMA-only (no JPEG)
{
    Check(h743.AvailableInstances.Contains("JPEG") && h743.AvailableInstances.Contains("MDMA"),
        "H743 must expose JPEG and MDMA.");
    Check(!h723.AvailableInstances.Contains("JPEG") && h723.AvailableInstances.Contains("MDMA"),
        "H723 must expose MDMA and must NOT expose JPEG.");

    var jpeg = h743.JPEG;
    Check(jpeg.RegisterBase == 0x52003000u &&
          jpeg.RegisterBaseMacro == "JPGDEC_BASE" &&
          jpeg.InterruptNumber == 121 &&
          jpeg.IrqMacro == "JPEG_IRQn" &&
          jpeg.DmaMasterId == PartSelection.MdmaMasterId &&
          jpeg.BusGroupMacro == "STM32H7_LL_BUS_AHB3_GRP1" &&
          jpeg.BusGroupVal == 3UL &&
          jpeg.BusPeriphMacro == "LL_AHB3_GRP1_PERIPH_JPGDEC" &&
          jpeg.BusPeriphVal == 0x00000020UL,
        "H743 JPEGPeripheral route metadata mismatch.");

    foreach (var part in new[] { h743, h723 })
    {
        var mdma = part.MDMA;
        Check(mdma.RegisterBase == 0x52000000u &&
              mdma.MasterId == PartSelection.MdmaMasterId &&
              mdma.InterruptNumber == 122 &&
              mdma.IrqMacro == "MDMA_IRQn" &&
              mdma.BusGroupMacro == "STM32H7_LL_BUS_AHB3_GRP1" &&
              mdma.BusGroupVal == 3UL &&
              mdma.BusPeriphMacro == "LL_AHB3_GRP1_PERIPH_MDMA" &&
              mdma.BusPeriphVal == 0x00000001UL &&
              mdma.Channels.Count == 16,
            $"{part.Part} MDMAPeripheral metadata mismatch.");

        for (int i = 0; i < 16; i++)
        {
            var ch = mdma.Channel(i);
            Check(ReferenceEquals(ch.Controller, mdma) &&
                  ch.Number == i &&
                  ch.ChannelBase == 0x52000040u + (uint)i * 0x40u &&
                  ch.ChannelBaseMacro == $"MDMA_Channel{i}_BASE" &&
                  ch.MasterId == PartSelection.MdmaMasterId &&
                  ch.IrqNumber == 122 &&
                  ch.IrqMacro == "MDMA_IRQn",
                $"{part.Part} MDMA Channel{i} metadata mismatch.");
        }

        Check(ReferenceEquals(mdma.Channel0, mdma.Channel(0)) &&
              ReferenceEquals(mdma.Channel1, mdma.Channel(1)) &&
              ReferenceEquals(mdma.Channel15, mdma.Channel(15)),
            $"{part.Part} MDMA named Channel properties mismatch.");
    }

    // H723.JPEG access must fail immediately with OSCFG_TOPOLOGY: peripheral unavailable
    ExpectOscfgError(
        () => _ = h723.JPEG,
        "OSCFG_TOPOLOGY",
        "peripheral unavailable",
        "H723-JpegUnavailable");
}

// 2. modules/ST/soc/stm32/h7/CSConfig.cs declares promptless STM32H7_JPEG
{
    string repoRoot = ResolveRepoRoot();
    string h7CsConfig = File.ReadAllText(Path.Combine(repoRoot, "modules", "ST", "soc", "stm32", "h7", "CSConfig.cs"));
    Check(h7CsConfig.Contains("\"STM32H7_JPEG\"", StringComparison.Ordinal),
        "modules/ST/soc/stm32/h7/CSConfig.cs must declare STM32H7_JPEG.");
}

// 3. Positive H743 Jpeg mainboard + Gate 1 derived boards (omitted + custom MDMA Ch4/Ch5 & NvicPriority=12)
{
    var mainBoard = new H743JpegMainBoard();
    var derivedNoJpeg = new H743JpegDerivedOmittedBoard();
    var derivedCustomMdma = new H743JpegDerivedCustomMdmaBoard();
    var profile = HardwareProfile.From(
        mainBoard,
        [
            (derivedNoJpeg, "devicetree/derived/no_jpeg.cs"),
            (derivedCustomMdma, "devicetree/derived/custom_mdma.cs")
        ]);

    Check(profile.ConfigRequirements.Any(r => r.Symbol == "OS_JPEG" && r.Required) &&
          profile.ConfigRequirements.Any(r => r.Symbol == "STM32H7_JPEG" && r.Required) &&
          profile.ConfigRequirements.Any(r => r.Symbol == "OS_DMA" && r.Required) &&
          !profile.ConfigRequirements.Any(r => r.Symbol == "OS_DISPLAY" && r.Required) &&
          !profile.ConfigRequirements.Any(r => r.Symbol == "OS_GFX2D" && r.Required),
        "H743JpegMainBoard must require OS_JPEG, STM32H7_JPEG, and OS_DMA without pulling in OS_DISPLAY or OS_GFX2D.");

    var temp = Directory.CreateTempSubdirectory("stm32h743-jpeg-check-");
    try
    {
        PlatformArtifacts.Write(temp.FullName, profile);
        string genDir = Path.Combine(temp.FullName, "generated", "typed");
        string fwC = File.ReadAllText(Path.Combine(genDir, "typed_firmware.c"));
        string devH = File.ReadAllText(Path.Combine(genDir, "devices.h"));
        byte[] mainDtb = File.ReadAllBytes(Path.Combine(genDir, "board.dtb"));
        byte[] noJpegDtb = File.ReadAllBytes(Path.Combine(genDir, "h743jpegderivedomittedboard.dtb"));
        byte[] customMdmaDtb = File.ReadAllBytes(Path.Combine(genDir, "h743jpegderivedcustommdmaboard.dtb"));

        Check(fwC.Contains("stm32h7_jpeg_driver", StringComparison.Ordinal) &&
              !fwC.Contains("g_os_drv_priv_", StringComparison.Ordinal) &&
              fwC.Contains("OS_FAMILY_JPEG", StringComparison.Ordinal) &&
              fwC.Contains("OS_FAMILY_FLAG_SESSION_PARKED", StringComparison.Ordinal) &&
              fwC.Contains("os_jpeg_family_reset", StringComparison.Ordinal) &&
              !fwC.Contains("g_os_jpeg_devs", StringComparison.Ordinal) &&
              !fwC.Contains("g_os_jpeg_storage", StringComparison.Ordinal) &&
              fwC.Contains("JPGDEC_BASE", StringComparison.Ordinal) &&
              fwC.Contains("JPEG_IRQn", StringComparison.Ordinal) &&
              fwC.Contains("LL_AHB3_GRP1_PERIPH_JPGDEC", StringComparison.Ordinal) &&
              fwC.Contains("OS_FIELD(stm32h7_jpeg_driver_config_t, in_mdma_channel, U8)", StringComparison.Ordinal) &&
              fwC.Contains("OS_FIELD(stm32h7_jpeg_driver_config_t, out_mdma_channel, U8)", StringComparison.Ordinal) &&
              fwC.Contains("OS_FIELD(stm32h7_jpeg_driver_config_t, nvic_priority, U8)", StringComparison.Ordinal),
            "typed_firmware.c missing expected STM32H7 JPEG driver/dynamic-metadata/constant assertions.");

        Check(devH.Contains("OS_ALIAS_JPEG", StringComparison.Ordinal) &&
              devH.Contains("os_jpeg_alias", StringComparison.Ordinal) &&
              devH.Contains("<nuttx/typed/jpeg.h>", StringComparison.Ordinal),
            "devices.h missing expected OS_ALIAS_JPEG declaration.");

        using var mainDoc = JsonDocument.Parse(FdtDecoder.DecodeToJson(mainDtb));
        using var noJpegDoc = JsonDocument.Parse(FdtDecoder.DecodeToJson(noJpegDtb));
        using var customDoc = JsonDocument.Parse(FdtDecoder.DecodeToJson(customMdmaDtb));

        string mainFp = mainDoc.RootElement.GetProperty("root").GetProperty("properties")
            .GetProperty("firmware-fingerprint").GetProperty("hex").GetString()!;
        string noJpegFp = noJpegDoc.RootElement.GetProperty("root").GetProperty("properties")
            .GetProperty("firmware-fingerprint").GetProperty("hex").GetString()!;
        string customFp = customDoc.RootElement.GetProperty("root").GetProperty("properties")
            .GetProperty("firmware-fingerprint").GetProperty("hex").GetString()!;
        Check(mainFp == noJpegFp && mainFp == customFp,
            "Main board and derived boards must share identical firmware-fingerprint.");

        var mainJpeg = mainDoc.RootElement.GetProperty("root").GetProperty("nodes")
            .GetProperty("devices").GetProperty("nodes").GetProperty("jpeg0").GetProperty("nodes");
        var mainHw = mainJpeg.GetProperty("hw-config").GetProperty("properties");
        Check(mainHw.GetProperty("instance").GetProperty("value").GetUInt32() == 0x52003000u &&
              mainHw.GetProperty("dma_master_id").GetProperty("value").GetUInt32() == 5u &&
              mainHw.GetProperty("mcu_buf_bytes").GetProperty("value").GetUInt32() == 12_288u &&
              mainHw.GetProperty("bs_buf_bytes").GetProperty("value").GetUInt32() == 4_096u &&
              mainHw.GetProperty("in_mdma_channel").GetProperty("value").GetUInt32() == 0u &&
              mainHw.GetProperty("out_mdma_channel").GetProperty("value").GetUInt32() == 1u &&
              mainHw.GetProperty("nvic_priority").GetProperty("value").GetUInt32() == 11u,
            "Main board jpeg0 hw-config DTB properties mismatch.");

        var customJpeg = customDoc.RootElement.GetProperty("root").GetProperty("nodes")
            .GetProperty("devices").GetProperty("nodes").GetProperty("jpeg0").GetProperty("nodes");
        var customHw = customJpeg.GetProperty("hw-config").GetProperty("properties");
        Check(customHw.GetProperty("in_mdma_channel").GetProperty("value").GetUInt32() == 4u &&
              customHw.GetProperty("out_mdma_channel").GetProperty("value").GetUInt32() == 5u &&
              customHw.GetProperty("nvic_priority").GetProperty("value").GetUInt32() == 12u,
            "Derived custom MDMA board jpeg0 hw-config DTB properties mismatch.");
    }
    finally
    {
        temp.Delete(recursive: true);
    }
}

// 4. Positive AlsoSupport pre-reservation (zero dummy CIdents in JpegDriverConfigSchema!)
{
    var profile = HardwareProfile.From(
        new H743AlsoSupportJpegMainBoard(),
        [(new H743AlsoSupportJpegDerivedBoard(), "devicetree/derived/with_jpeg.cs")]);

    var temp = Directory.CreateTempSubdirectory("stm32h743-jpeg-alsosupport-");
    try
    {
        PlatformArtifacts.Write(temp.FullName, profile);
        string fwC = File.ReadAllText(Path.Combine(temp.FullName, "generated", "typed", "typed_firmware.c"));
        Check(fwC.Contains("stm32h7_jpeg_driver", StringComparison.Ordinal) &&
              fwC.Contains("OS_FAMILY_JPEG", StringComparison.Ordinal) &&
              !fwC.Contains("g_os_jpeg_devs", StringComparison.Ordinal) &&
              !fwC.Contains("g_os_jpeg_storage", StringComparison.Ordinal) &&
              !fwC.Contains("JPGDEC_BASE", StringComparison.Ordinal) &&
              !fwC.Contains("MDMA_Channel0_BASE", StringComparison.Ordinal),
            "AlsoSupport without main-board Jpeg node must emit zero dummy peripheral CIdent assertions and zero static pools while including driver metadata.");
    }
    finally
    {
        temp.Delete(recursive: true);
    }
}

// 5. H723 zero-impact check (no OS_JPEG / STM32H7_JPEG symbols or pools)
{
    var profile = HardwareProfile.From(new H723NoJpegBoard());
    Check(!profile.ConfigRequirements.Any(r => r.Symbol is "OS_JPEG" or "STM32H7_JPEG"),
        "H723 board without JPEG must not pull in OS_JPEG or STM32H7_JPEG.");

    var temp = Directory.CreateTempSubdirectory("stm32h723-no-jpeg-");
    try
    {
        PlatformArtifacts.Write(temp.FullName, profile);
        string fwC = File.ReadAllText(Path.Combine(temp.FullName, "generated", "typed", "typed_firmware.c"));
        Check(!fwC.Contains("OS_FAMILY_JPEG", StringComparison.Ordinal) &&
              !fwC.Contains("stm32h7_jpeg_driver", StringComparison.Ordinal) &&
              !fwC.Contains("g_os_jpeg_", StringComparison.Ordinal),
            "H723 firmware must have 0-byte JPEG footprint.");
    }
    finally
    {
        temp.Delete(recursive: true);
    }
}

// 6. Jpeg record with, GetHashCode, StorageRequest.GetOrRebuild, and Bind(IsRemapOnly) checks
{
    var j0 = new Jpeg("jpeg0", h743.JPEG);
    var s0 = j0.Storage.ToArray();
    var j1 = j0 with { Name = "jpeg1", McuBufBytes = 6_144u };
    var s1 = j1.Storage.ToArray();
    Check(j0.GetHashCode() == RuntimeHelpers.GetHashCode(j0) &&
          j1.GetHashCode() == RuntimeHelpers.GetHashCode(j1) &&
          !j0.Equals(j0 with { }) &&
          s0[0].Name == "jpeg_jpeg0_mcu0" && s0[0].Bytes == 12_288u && s0[0].Align == 32u &&
          s1[0].Name == "jpeg_jpeg1_mcu0" && s1[0].Bytes == 6_144u && s1[0].Align == 32u &&
          j0.Storage.First().Bytes == 12_288u &&
          !ReferenceEquals(s0[0], s1[0]),
        "Jpeg GetHashCode / StorageRequest.GetOrRebuild record-with behavior mismatch.");

    var remapCtx = new NodeBindContext(
        h743,
        TestClocks.MakeH743Clock(),
        assignedParent: null,
        new Dictionary<IDeviceNode, IDeviceNode>(ReferenceEqualityComparer.Instance),
        new ValidationContext(),
        isRemapOnly: true);
    var remapped = (Jpeg)j0.Bind(remapCtx);
    Check(!ReferenceEquals(remapped, j0) && ReferenceEquals(remapped.Part, h743),
        "Jpeg.Bind(IsRemapOnly) must return a shallow record clone preserving Part.");
}

// 7. Negative gates on H743 Jpeg node
{
    // 7a. Same MDMA channel for InMdma and OutMdma
    ExpectOscfgError(
        () => HardwareProfile.From(new CustomH743Board([
            new Jpeg("jpeg0", h743.JPEG) { InMdma = h743.MDMA.Channel2, OutMdma = h743.MDMA.Channel2 }
        ])),
        "OSCFG_RESOURCE_CONFLICT",
        "cannot share MDMA channel 2",
        "SameMdmaChannel");

    // 7b. Cross-device exclusive MDMA channel conflict
    ExpectOscfgError(
        () => HardwareProfile.From(new CustomH743Board([
            new Jpeg("jpeg0", h743.JPEG),
            new FakeMdmaConsumerNode("mdma_user0", 0)
        ])),
        "OSCFG_RESOURCE_CONFLICT",
        "MDMA.CH0",
        "CrossDeviceMdmaConflict");

    // 7c. Duplicate JPEG peripheral claim
    ExpectOscfgError(
        () => HardwareProfile.From(new CustomH743Board([
            new Jpeg("jpeg0", h743.JPEG) { InMdma = h743.MDMA.Channel0, OutMdma = h743.MDMA.Channel1 },
            new Jpeg("jpeg1", h743.JPEG) { InMdma = h743.MDMA.Channel2, OutMdma = h743.MDMA.Channel3 }
        ])),
        "OSCFG_RESOURCE_CONFLICT",
        "JPEG",
        "DuplicateJpegPeripheral");

    // 7d. NvicPriority out of [8..15]
    ExpectOscfgError(
        () => HardwareProfile.From(new CustomH743Board([new Jpeg("jpeg0", h743.JPEG) { NvicPriority = 7 }])),
        "OSCFG_IRQ_CONFLICT",
        "NvicPriority",
        "NvicPriorityTooLow");

    ExpectOscfgError(
        () => HardwareProfile.From(new CustomH743Board([new Jpeg("jpeg0", h743.JPEG) { NvicPriority = 16 }])),
        "OSCFG_IRQ_CONFLICT",
        "NvicPriority",
        "NvicPriorityTooHigh");

    // 7e. McuBufBytes out of range or not multiple of 768
    ExpectOscfgError(
        () => HardwareProfile.From(new CustomH743Board([new Jpeg("jpeg0", h743.JPEG) { McuBufBytes = 512u }])),
        "OSCFG_VALUE_RANGE",
        "McuBufBytes",
        "McuBufTooSmall");

    ExpectOscfgError(
        () => HardwareProfile.From(new CustomH743Board([new Jpeg("jpeg0", h743.JPEG) { McuBufBytes = 1_024u }])),
        "OSCFG_VALUE_RANGE",
        "McuBufBytes",
        "McuBufNotMultipleOf768");

    ExpectOscfgError(
        () => HardwareProfile.From(new CustomH743Board([new Jpeg("jpeg0", h743.JPEG) { McuBufBytes = 65_280u }])),
        "OSCFG_VALUE_RANGE",
        "McuBufBytes",
        "McuBufTooLarge");

    // 7f. BsBufBytes out of range or not multiple of 32
    ExpectOscfgError(
        () => HardwareProfile.From(new CustomH743Board([new Jpeg("jpeg0", h743.JPEG) { BsBufBytes = 512u }])),
        "OSCFG_VALUE_RANGE",
        "BsBufBytes",
        "BsBufTooSmall");

    ExpectOscfgError(
        () => HardwareProfile.From(new CustomH743Board([new Jpeg("jpeg0", h743.JPEG) { BsBufBytes = 1_040u }])),
        "OSCFG_VALUE_RANGE",
        "BsBufBytes",
        "BsBufNotMultipleOf32");

    ExpectOscfgError(
        () => HardwareProfile.From(new CustomH743Board([new Jpeg("jpeg0", h743.JPEG) { BsBufBytes = 65_536u }])),
        "OSCFG_VALUE_RANGE",
        "BsBufBytes",
        "BsBufTooLarge");

    // 7g. Cross-chip MDMA channel mismatch (H723 MDMA channel passed to H743 Jpeg)
    ExpectOscfgError(
        () => HardwareProfile.From(new CustomH743Board([
            new Jpeg("jpeg0", h743.JPEG) { InMdma = h723.MDMA.Channel0, OutMdma = h743.MDMA.Channel1 }
        ])),
        "OSCFG_TOPOLOGY",
        "STM32H723ZGT6",
        "CrossChipMdmaChannel");

    // 7h. Non-zero reserved flags
    ExpectOscfgError(
        () => HardwareProfile.From(new CustomH743Board([new Jpeg("jpeg0", h743.JPEG) { Flags = 1u }])),
        "OSCFG_VALUE_RANGE",
        "reserved flags",
        "NonZeroFlags");
}

Console.WriteLine("PASS: H743JpegChecks (H743 JPEG + MDMA, H723 rejection & 0-byte footprint, and all negative gates passed)");

static string ResolveRepoRoot()
{
    var dir = new DirectoryInfo(Directory.GetCurrentDirectory());
    while (dir is not null)
    {
        if (File.Exists(Path.Combine(dir.FullName, "modules", "ST", "soc", "stm32", "h7", "CSConfig.cs")))
            return dir.FullName;
        dir = dir.Parent;
    }

    throw new DirectoryNotFoundException("Could not locate repository root containing modules/ST/soc/stm32/h7/CSConfig.cs.");
}

static class TestClocks
{
    public static H743ClockPlan MakeH743Clock() => new()
    {
        HseCrystalHz = 25_000_000,
        SupplyMode = H743SupplyMode.LdoOnly,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 5, Pll1N = 192, Pll1P = 2, Pll1Q = 4,
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
    };

    public static H723ClockPlan MakeH723Clock() => new()
    {
        HseCrystalHz = 8_000_000,
        Pll1Source = Pll1ClockSource.HseCrystal,
        Pll1M = 4, Pll1N = 275, Pll1P = 1, Pll1Q = 4,
        SystemSource = SystemClockSource.Pll1P,
        CpuDivider = 1, AhbDivider = 2,
        Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2,
    };
}

sealed class H743JpegMainBoard : BoardDefinition
{
    public override IChip Chip => STM32H743XIH6.Chip;
    public override IClockPlan Clock => TestClocks.MakeH743Clock();
    public override IEnumerable<IDeviceNode> Devices =>
    [
        new Jpeg("jpeg0", STM32H743XIH6.Chip.JPEG)
    ];
    public override Aliases Aliases => [Alias.Optional("jpeg", "jpeg0")];
    public override FirmwareDecl Firmware => new()
    {
        Dtb = DtbPartition.Flash(0x081E0000UL, 0x20000UL)
    };
}

sealed class H743JpegDerivedOmittedBoard : DerivedBoard<H743JpegMainBoard>
{
    public override IEnumerable<IDeviceNode> Devices => [];
    public override Aliases Aliases => Aliases.Empty;
}

sealed class H743JpegDerivedCustomMdmaBoard : DerivedBoard<H743JpegMainBoard>
{
    public override IEnumerable<IDeviceNode> Devices =>
    [
        new Jpeg("jpeg0", STM32H743XIH6.Chip.JPEG)
        {
            InMdma = STM32H743XIH6.Chip.MDMA.Channel4,
            OutMdma = STM32H743XIH6.Chip.MDMA.Channel5,
            NvicPriority = 12
        }
    ];
    public override Aliases Aliases => [Alias.Bind("jpeg", "jpeg0")];
}

sealed class H743AlsoSupportJpegMainBoard : BoardDefinition
{
    public override IChip Chip => STM32H743XIH6.Chip;
    public override IClockPlan Clock => TestClocks.MakeH743Clock();
    public override IEnumerable<IDeviceNode> Devices => [];
    public override FirmwareDecl Firmware => new()
    {
        Dtb = DtbPartition.Flash(0x081E0000UL, 0x20000UL),
        AlsoSupport = [Jpeg.Support()],
        OptionalAliases = [("jpeg", JpegFamily.Ref)]
    };
}

sealed class H743AlsoSupportJpegDerivedBoard : DerivedBoard<H743AlsoSupportJpegMainBoard>
{
    public override IEnumerable<IDeviceNode> Devices => [new Jpeg("jpeg0", STM32H743XIH6.Chip.JPEG)];
    public override Aliases Aliases => [Alias.Bind("jpeg", "jpeg0")];
}

sealed class H723NoJpegBoard : BoardDefinition
{
    public override IChip Chip => STM32H723ZGT6.Chip;
    public override IClockPlan Clock => TestClocks.MakeH723Clock();
    public override IEnumerable<IDeviceNode> Devices =>
    [
        new Uart("uart0", STM32H723ZGT6.Chip.USART1)
        {
            Tx = STM32H723ZGT6.Chip.PA9,
            Rx = STM32H723ZGT6.Chip.PA10
        }
    ];
    public override Aliases Aliases => [Alias.Required("debug", "uart0")];
    public override Chosen Chosen => new() { Console = "uart0" };
    public override FirmwareDecl Firmware => new()
    {
        Dtb = DtbPartition.Flash(0x080E0000UL, 0x20000UL)
    };
}

sealed class CustomH743Board(IReadOnlyList<IDeviceNode> devices) : BoardDefinition
{
    public override IChip Chip => STM32H743XIH6.Chip;
    public override IClockPlan Clock => TestClocks.MakeH743Clock();
    public override IEnumerable<IDeviceNode> Devices => devices;
    public override FirmwareDecl Firmware => new()
    {
        Dtb = DtbPartition.Flash(0x081E0000UL, 0x20000UL)
    };
}

sealed record FakeMdmaConsumerNode : DeviceNode
{
    private static readonly DriverRef FakeDriver = new(
        "fake_mdma_user_driver",
        "test,fake-mdma-user",
        "<stdint.h>",
        "FAKE_MDMA_USER",
        NoneFamily.Ref,
        ConfigSchema: new CStruct(
            new CType("fake_mdma_user_driver_config_t", "<stdint.h>"),
            [new CField("ch", new CInt(0UL, CIntKind.U8))]));

    private readonly int channel;

    public FakeMdmaConsumerNode(string name, int channel) : base(name, "H743JpegChecks.cs", name)
    {
        this.channel = channel;
    }

    public override FamilyRef Family => NoneFamily.Ref;
    public override DriverRef Driver => FakeDriver;
    public override IEnumerable<ResourceUse> Resources => [];
    public override CValue HwConfig => new CStruct(
        FakeDriver.ConfigType,
        [new CField("ch", new CInt((ulong)channel, CIntKind.U8))]);
    public override CValue FamilyConfig => CNull.Value;

    public override void Validate(ValidationContext ctx)
    {
        ctx.Claim(new ResourceKey("mdma-channel", $"MDMA.CH{channel}"), Source, Name, "OSCFG_RESOURCE_CONFLICT");
    }

    public override int GetHashCode() => RuntimeHelpers.GetHashCode(this);
}
