using System.Globalization;
using System.Security.Cryptography;
using System.Xml.Linq;

namespace ST.STM32.STM32H7;

public enum BondoutSourceKind
{
    VendorXml,
    DatasheetTable
}

public static class VendorBondout
{
    internal static ChipPinData[] Read(string file, string package, int flashBytes, string sha256)
    {
        if (!IsValidSha256Hex(sha256))
            throw new InvalidDataException($"OSCFG_TOPOLOGY: {file}: invalid SHA-256 hex digest '{sha256}'");
        using var stream = typeof(VendorBondout).Assembly.GetManifestResourceStream(file)
            ?? throw new InvalidDataException($"OSCFG_TOPOLOGY: missing embedded ST bondout {file}");
        if (!MatchesSha256(stream, sha256))
            throw new InvalidDataException($"OSCFG_TOPOLOGY: {file}: source hash mismatch");
        stream.Position = 0;
        return ParseXml(stream, file, package, flashBytes);
    }

    private static bool MatchesSha256(Stream stream, string expectedSha256)
    {
        if (string.Equals(Convert.ToHexString(SHA256.HashData(stream)), expectedSha256, StringComparison.OrdinalIgnoreCase))
            return true;

        // Tolerate Git autocrlf=true checkout converting LF -> CRLF on Windows.
        stream.Position = 0;
        using var ms = new MemoryStream();
        stream.CopyTo(ms);
        var raw = ms.ToArray();
        var lf = new MemoryStream(raw.Length);
        for (int i = 0; i < raw.Length; i++)
        {
            if (raw[i] == (byte)'\r' && i + 1 < raw.Length && raw[i + 1] == (byte)'\n')
                continue;
            lf.WriteByte(raw[i]);
        }

        lf.Position = 0;
        return string.Equals(Convert.ToHexString(SHA256.HashData(lf)), expectedSha256, StringComparison.OrdinalIgnoreCase);
    }

    public static ChipPinData[] ParseXml(Stream stream, string file, string package, int flashBytes)
    {
        var mcu = XDocument.Load(stream).Root ?? throw new InvalidDataException($"{file}: missing MCU");
        var ns = mcu.Name.Namespace;
        if ((string?)mcu.Attribute("Package") != package ||
            (string?)mcu.Attribute("RefName") != Path.GetFileNameWithoutExtension(file) ||
            (int?)mcu.Element(ns + "Flash") * 1024 != flashBytes)
            throw new InvalidDataException($"OSCFG_TOPOLOGY: {file}: package, flash or MCU mismatch");

        if (!TryParsePackageGeometry(package, out bool isGridPackage, out int expectedPositions))
            throw new InvalidDataException($"OSCFG_TOPOLOGY: {file}: unsupported package format '{package}'");

        var rawPins = mcu.Elements(ns + "Pin")
            .Select(pin => (Position: ((string?)pin.Attribute("Position") ?? "").Trim(), Pin: pin))
            .Where(pair => pair.Position.Length > 0)
            .ToArray();

        (string Position, int NumericPosition, XElement Pin)[] orderedPins;
        if (!isGridPackage)
        {
            if (rawPins.Any(pair => !int.TryParse(pair.Position, NumberStyles.None, CultureInfo.InvariantCulture, out _)))
                throw new InvalidDataException($"OSCFG_TOPOLOGY: {file}: non-numeric physical pin position in leaded package {package}");

            orderedPins = rawPins
                .Select(pair => (pair.Position, NumericPosition: int.Parse(pair.Position, CultureInfo.InvariantCulture), pair.Pin))
                .OrderBy(pair => pair.NumericPosition)
                .ToArray();

            if (!orderedPins.Select(pair => pair.NumericPosition).SequenceEqual(Enumerable.Range(1, expectedPositions)))
                throw new InvalidDataException($"OSCFG_TOPOLOGY: {file}: incomplete/duplicate physical positions");
        }
        else
        {
            if (rawPins.Any(pair => !IsAlphanumericBallPosition(pair.Position)))
                throw new InvalidDataException($"OSCFG_TOPOLOGY: {file}: invalid alphanumeric BGA/CSP position in package {package}");

            var distinctPositions = new HashSet<string>(rawPins.Select(pair => pair.Position), StringComparer.Ordinal);
            if (distinctPositions.Count != rawPins.Length || rawPins.Length != expectedPositions)
                throw new InvalidDataException(
                    $"OSCFG_TOPOLOGY: {file}: incomplete/duplicate BGA/CSP ball positions (expected {expectedPositions}, got {rawPins.Length})");

            orderedPins = rawPins
                .OrderBy(pair => pair.Position, StringComparer.Ordinal)
                .Select(pair => (pair.Position, 0, pair.Pin))
                .ToArray();
        }

        var gpio = orderedPins.Where(pair => (string?)pair.Pin.Attribute("Type") == "I/O")
            .Select(pair => new ChipPinData(
                (string)pair.Pin.Attribute("Name")!,
                pair.Position,
                pair.NumericPosition,
                pair.Pin.Elements(ns + "Signal").Select(s => (string)s.Attribute("Name")!).ToArray()))
            .Where(pin => pin.Signals.Contains("GPIO")).ToArray();
        if (gpio.Length != (int?)mcu.Element(ns + "IONb") ||
            gpio.Select(pin => pin.Name.Split('(', '-')[0]).Distinct().Count() != gpio.Length)
            throw new InvalidDataException($"OSCFG_PIN_CONFLICT: {file}: incomplete/duplicate GPIO bondout");
        return gpio;
    }

    public static bool TryParsePackageGeometry(string package, out bool isGridPackage, out int totalPositions)
    {
        isGridPackage = false;
        totalPositions = 0;
        if (string.IsNullOrWhiteSpace(package))
            return false;

        string[] leadedPrefixes = ["LQFP", "VFQFPN", "UFQFPN", "TQFP", "QFP"];
        foreach (string prefix in leadedPrefixes)
        {
            if (package.StartsWith(prefix, StringComparison.Ordinal) &&
                int.TryParse(package.AsSpan(prefix.Length), NumberStyles.None, CultureInfo.InvariantCulture, out int count) &&
                count > 0)
            {
                isGridPackage = false;
                totalPositions = count;
                return true;
            }
        }

        string[] gridPrefixes = ["TFBGA", "UFBGA", "LFBGA", "VFBGA", "BGA", "WLCSP", "CSP"];
        foreach (string prefix in gridPrefixes)
        {
            if (package.StartsWith(prefix, StringComparison.Ordinal))
            {
                string rest = package[prefix.Length..];
                string[] parts = rest.Split('+');
                int sum = 0;
                foreach (string part in parts)
                {
                    if (!int.TryParse(part, NumberStyles.None, CultureInfo.InvariantCulture, out int n) || n <= 0)
                        return false;
                    sum += n;
                }
                if (sum > 0)
                {
                    isGridPackage = true;
                    totalPositions = sum;
                    return true;
                }
            }
        }

        return false;
    }

    public static bool IsAlphanumericBallPosition(string position)
    {
        if (string.IsNullOrEmpty(position) || position.Length is < 2 or > 4)
            return false;

        int i = 0;
        while (i < position.Length && position[i] is >= 'A' and <= 'Z')
            i++;
        if (i is < 1 or > 2)
            return false;

        int digitStart = i;
        while (i < position.Length && position[i] is >= '0' and <= '9')
            i++;
        int digitCount = i - digitStart;
        return i == position.Length && digitCount is >= 1 and <= 2;
    }

    public static bool IsValidSha256Hex(string? value)
    {
        if (value is null || value.Length != 64)
            return false;
        foreach (char c in value)
        {
            if (!Uri.IsHexDigit(c))
                return false;
        }
        return true;
    }
}
