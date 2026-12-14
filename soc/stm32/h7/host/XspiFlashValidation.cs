using System.Numerics;
using CSConfig.Hardware;
using CSConfig.NuttX.Families;

namespace ST.STM32.STM32H7.Host;

internal static class XspiFlashValidation
{
    public const uint MaxPageBytes = 512u; // Covers Dual-Flash 2 x 256 B pages / STM32H7_XSPI_MAX_PAGE_BYTES

    // Shared STM32H7 AXI D1 read-capable bus masters for OCTOSPI / QUADSPI XIP windows
    // (RM0468 / RM0433 Bus Matrix: MDMA, DMA2D, LTDC).
    public const ulong XipMasterMask =
        (1UL << (int)PartSelection.MdmaMasterId) |
        (1UL << (int)PartSelection.Dma2dMasterId) |
        (1UL << (int)PartSelection.LtdcMasterId);

    public static void ValidateProfile(
        ValidationContext ctx,
        SourceRef source,
        string controllerLabel,
        string nodeName,
        QuadNorSpec profile,
        uint requestedMaxHz,
        ulong totalBytes,
        ulong minLogicalBytes,
        ulong maxLogicalBytes,
        ulong eraseBytes,
        ulong blockBytes,
        ulong pageBytes,
        bool allow3ByteOpcodes,
        uint max24BitPerChipBytes = 16u * 1024u * 1024u)
    {
        if (!BitOperations.IsPow2(totalBytes) ||
            totalBytes < minLogicalBytes ||
            totalBytes > maxLogicalBytes)
        {
            ctx.Error(source, "OSCFG_VALUE_RANGE",
                $"{controllerLabel} flash '{nodeName}' effective TotalBytes ({totalBytes}) must be a power of two within [{minLogicalBytes}, {maxLogicalBytes}].");
        }

        if (profile.EraseSize < 4096u || !BitOperations.IsPow2(eraseBytes) ||
            (totalBytes > 0UL && totalBytes % eraseBytes != 0UL))
        {
            ctx.Error(source, "OSCFG_VALUE_RANGE",
                $"{controllerLabel} flash '{nodeName}' effective EraseSize ({eraseBytes}) must be a power of two (per-chip >= 4096) dividing TotalBytes.");
        }

        if (profile.PageSize == 0u || !BitOperations.IsPow2(pageBytes) ||
            pageBytes > MaxPageBytes ||
            (eraseBytes > 0UL && pageBytes > eraseBytes))
        {
            ctx.Error(source, "OSCFG_VALUE_RANGE",
                $"{controllerLabel} flash '{nodeName}' effective PageSize ({pageBytes}) must be a power of two <= {MaxPageBytes} and <= EraseSize.");
        }

        if (profile.BlockEraseSize != 0u)
        {
            if (!BitOperations.IsPow2(blockBytes) ||
                blockBytes < eraseBytes ||
                (totalBytes > 0UL && totalBytes % blockBytes != 0UL))
            {
                ctx.Error(source, "OSCFG_VALUE_RANGE",
                    $"{controllerLabel} flash '{nodeName}' effective BlockEraseSize ({blockBytes}) must be 0 or a power of two >= EraseSize dividing TotalBytes.");
            }

            if (profile.BlockEraseCmd == 0u)
            {
                ctx.Error(source, "OSCFG_VALUE_RANGE",
                    $"{controllerLabel} flash '{nodeName}' profile.BlockEraseCmd must be non-zero when BlockEraseSize ({profile.BlockEraseSize}) is non-zero.");
            }
        }

        if (profile.ExpectedJedecId == 0u || (profile.ExpectedJedecId & 0xFF000000u) != 0u)
        {
            ctx.Error(source, "OSCFG_VALUE_RANGE",
                $"{controllerLabel} flash '{nodeName}' profile.ExpectedJedecId (0x{profile.ExpectedJedecId:X8}) must be a non-zero 24-bit JEDEC ID.");
        }

        bool validReadCmd = allow3ByteOpcodes
            ? profile.QuadReadCmd is (0x6C or 0xEC or 0x6B or 0xEB)
            : profile.QuadReadCmd is (0x6C or 0xEC);

        if (!validReadCmd)
        {
            string allowedDesc = allow3ByteOpcodes
                ? "0x6C/0xEC (4-Byte) or 0x6B/0xEB (3-Byte)"
                : "0x6C (1-1-4 4B) or 0xEC (1-4-4 4B)";
            ctx.Error(source, "OSCFG_VALUE_RANGE",
                $"{controllerLabel} flash '{nodeName}' profile.QuadReadCmd (0x{profile.QuadReadCmd:X2}) must be {allowedDesc}.");
        }
        else
        {
            if (profile.QuadReadCmd is (0x6B or 0xEB) && profile.TotalBytes > max24BitPerChipBytes)
            {
                ctx.Error(source, "OSCFG_VALUE_RANGE",
                    $"{controllerLabel} flash '{nodeName}' uses 24-bit read opcode 0x{profile.QuadReadCmd:X2} but per-chip capacity ({profile.TotalBytes} B) exceeds 16 MiB.");
            }

            if (profile.QuadReadCmd is 0xEC or 0xEB)
            {
                if (profile.QuadReadDummy is < 2 or > 31)
                {
                    ctx.Error(source, "OSCFG_VALUE_RANGE",
                        $"{controllerLabel} flash '{nodeName}' 1-4-4 read opcode 0x{profile.QuadReadCmd:X2} requires QuadReadDummy within 2..31 (got {profile.QuadReadDummy}).");
                }
            }
            else if (profile.QuadReadDummy > 31)
            {
                ctx.Error(source, "OSCFG_VALUE_RANGE",
                    $"{controllerLabel} flash '{nodeName}' profile.QuadReadDummy ({profile.QuadReadDummy}) must be within 0..31.");
            }
        }

        if (profile.QuadProgCmd == 0u || profile.SectorEraseCmd == 0u)
        {
            ctx.Error(source, "OSCFG_VALUE_RANGE",
                $"{controllerLabel} flash '{nodeName}' profile.QuadProgCmd and SectorEraseCmd must be non-zero.");
        }

        if (profile.MaxHz == 0u)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"{controllerLabel} flash '{nodeName}' profile.MaxHz must be greater than 0.");
        }

        if (requestedMaxHz == 0u)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"{controllerLabel} flash '{nodeName}' maxHz must be greater than 0.");
        }
        else if (profile.MaxHz > 0u && requestedMaxHz > profile.MaxHz)
        {
            ctx.Error(source, "OSCFG_CLOCK_CONFLICT",
                $"{controllerLabel} flash '{nodeName}' requested maxHz ({requestedMaxHz} Hz) exceeds profile '{profile.Name}' ceiling ({profile.MaxHz} Hz).");
        }
    }
}
