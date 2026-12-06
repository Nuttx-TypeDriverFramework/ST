"""PC-only regression checks for the STM32H723 sub-series authoring model."""
from pathlib import Path
import re
import shutil
import subprocess
import tempfile
import unittest

HOST = Path(__file__).resolve().parents[1]

PROBE = """
using ST.STM32.STM32H7;
using ST.STM32.STM32H7.Host;
using ST.STM32.STM32H7.STM32H723;

var z = STM32H723ZGT6.Chip;
var v = STM32H723VGT6.Chip;
static void Check(bool fact) { if (!fact) throw new Exception("incorrect hardware fact"); }
static void Unavailable(Func<object> lookup, string part, string name)
{
    try { _ = lookup(); } catch (InvalidDataException e) when (
        e.Message.Contains(part) && e.Message.Contains(name)) { return; }
    throw new Exception($"expected unavailable {part} {name}");
}
Check(z.PA9.PhysicalPosition == 101 && v.PA9.PhysicalPosition == 68);
Check(!z.Errata.Contains("axi-sram-corruption") && !v.Errata.Contains("axi-sram-corruption"));
try { PartSelection.ValidateAxiSramWorkaround(z, requested: true); throw new Exception("H723 accepted AXI workaround"); }
catch (InvalidDataException e) when (e.Message.Contains("does not apply to STM32H723")) { }
Check(z.PA9.Signals.Contains("USART1_TX") && z.PG11.Part == z);
Check(z.USART1.Part == z && v.USART1.Part == v && z.USART1 != v.USART1);
Check(z.USART1.InterruptNumber == 37 && z.USART1.RxDmaRequestNumber == 41 && z.USART1.TxDmaRequestNumber == 42);
Check(z.SPI2.Part == z && v.SPI2.Part == v && z.SPI2 != v.SPI2);
Check(z.SPI4.InstanceNumber == 4 && z.SPI4.InterruptNumber == 84 && z.SPI4.RxDmaRequestNumber == 83 && z.SPI4.TxDmaRequestNumber == 84);
Check(z.PC2_C.IsAnalogSwitchPad && z.PC2_C.PadName == "PC2_C" && z.PC2_C.GpioName == "PC2" && z.PC2_C.AlternateFunction("SPI2_MISO") == 5);
Check(z.PC3_C.IsAnalogSwitchPad && z.PC3_C.PadName == "PC3_C" && z.PC3_C.GpioName == "PC3" && z.PC3_C.AlternateFunction("SPI2_MOSI") == 5);
Check(!z.PA9.IsAnalogSwitchPad && z.PA9.AlternateFunction("LPUART1_TX") == 3 && z.PB6.AlternateFunction("LPUART1_TX") == 8);
Check(z.PE12.AlternateFunction("SPI4_SCK") == 5 && z.PB4.AlternateFunction("SPI2_NSS") == 7 && z.PA5.AlternateFunction("SPI6_SCK") == 8);
Check(z.DMA1.Stream7.InterruptNumber == 47 && z.DMA1.Stream7.Controller == z.DMA1);
Check(z.SDMMC1.Part == z && v.SDMMC1.Part == v && z.SDMMC1 != v.SDMMC1);
Check(z.SDMMC1.InstanceNumber == 1 && z.SDMMC1.RegisterBase == 0x52007000u && z.SDMMC1.InterruptNumber == 49 && z.SDMMC1.IdmaMasterId == 6);
Check(z.SDMMC2.InstanceNumber == 2 && z.SDMMC2.RegisterBase == 0x48022400u && z.SDMMC2.InterruptNumber == 124 && z.SDMMC2.IdmaMasterId == 7);
Check(H723PinAfData.Signals.Count(kv => kv.Key.Signal.StartsWith("SDMMC", StringComparison.Ordinal)) == 35);
Check(z.PD6.AlternateFunction("SDMMC2_CK") == 11 && z.PA0.AlternateFunction("SDMMC2_CMD") == 9 &&
      z.PB14.AlternateFunction("SDMMC2_D0") == 9 && z.PB15.AlternateFunction("SDMMC2_D1") == 9 &&
      z.PG11.AlternateFunction("SDMMC2_D2") == 10 && z.PG12.AlternateFunction("SDMMC2_D3") == 10);
Check(z.AvailableInstances.Contains("SPI5") && v.AvailableInstances.Contains("SPI5"));
Unavailable(() => v.PG11, "LQFP100", "PG11");
Unavailable(() => z.CRYP, z.Part, "CRYP");
try { z.UartAlternateFunction(v.USART1, z.PA9, z.PA10); throw new Exception("mixed instances accepted"); }
catch (InvalidDataException) { }
try { z.UartAlternateFunction(z.USART1, z.PA10, z.PA9); throw new Exception("wrong pin direction accepted"); }
catch (InvalidDataException) { }
"""


def check_serial_routes(program, run):
    program.write_text(PROBE + r"""
var plan = new H723ClockPlan {
    HseCrystalHz = 8_000_000, Pll1Source = Pll1ClockSource.HseCrystal,
    Pll1M = 4, Pll1N = 275, Pll1P = 1, SystemSource = SystemClockSource.Pll1P,
    CpuDivider = 1, AhbDivider = 2, Apb1Divider = 4, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2 };
foreach (var property in typeof(PartSelection).GetProperties().Where(p => p.PropertyType == typeof(UartPeripheral)))
{
    var uart = (UartPeripheral)property.GetValue(z)!;
    if (uart.Name == "LPUART1") continue;
    bool apb2;
    try { apb2 = plan.UartKernelHz(uart, UartClockSource.Pclk2) == 137_500_000; }
    catch (InvalidDataException) { Check(plan.UartKernelHz(uart, UartClockSource.Pclk1) == 68_750_000); apb2 = false; }
    Console.WriteLine($"UART {uart.InstanceNumber} {uart.Name} 0x{uart.RegisterBase:x8} {uart.InterruptNumber} " +
        $"{uart.RxDmaRequestNumber} {uart.TxDmaRequestNumber} {(apb2 ? "true" : "false")}");
}
foreach (var dma in new[] { z.DMA1, z.DMA2 })
foreach (var property in typeof(DmaPeripheral).GetProperties().Where(p => p.PropertyType == typeof(ChipDmaStream)))
{
    var stream = (ChipDmaStream)property.GetValue(dma)!;
    Console.WriteLine($"STREAM {dma.Name}_Stream{stream.Number} {stream.InterruptNumber}");
}
Check(plan.SpiKernelHz(z.SPI1) == 137_500_000 && plan.SpiKernelHz(z.SPI4) == 64_000_000 && plan.SpiKernelHz(z.SPI6) == 64_000_000);
Check(plan.SdmmcKernelHz(z.SDMMC1) == 0 && plan.SdmmcKernelHz(z.SDMMC2) == 0);
var pll2Plan = new H723ClockPlan {
    HseCrystalHz = 8_000_000, Pll1Source = Pll1ClockSource.HseCrystal,
    Pll1M = 4, Pll1N = 275, Pll1P = 1,
    Pll2M = 4, Pll2N = 200, Pll2R = 2, SdmmcSource = SdmmcClockSource.Pll2R,
    SystemSource = SystemClockSource.Pll1P,
    CpuDivider = 1, AhbDivider = 2, Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2 };
pll2Plan.Validate();
Check(pll2Plan.SdmmcKernelHz(z.SDMMC1) == 200_000_000 && pll2Plan.SdmmcKernelHz(z.SDMMC2) == 200_000_000);
var pll1QPlan = new H723ClockPlan {
    HseCrystalHz = 8_000_000, Pll1Source = Pll1ClockSource.HseCrystal,
    Pll1M = 4, Pll1N = 275, Pll1P = 1, SdmmcSource = SdmmcClockSource.Pll1Q,
    SystemSource = SystemClockSource.Pll1P,
    CpuDivider = 1, AhbDivider = 2, Apb1Divider = 2, Apb2Divider = 2, Apb3Divider = 2, Apb4Divider = 2 };
pll1QPlan.Validate();
Check(pll1QPlan.SdmmcKernelHz(z.SDMMC2) == 137_500_000);
var hsiPlan = new H723ClockPlan {
    HseCrystalHz = 0, Pll1Source = Pll1ClockSource.Hsi,
    Pll1M = 0, Pll1N = 0, Pll1P = 0, SystemSource = SystemClockSource.Hsi,
    CpuDivider = 1, AhbDivider = 1, Apb1Divider = 1, Apb2Divider = 1, Apb3Divider = 1, Apb4Divider = 1 };
hsiPlan.Validate();
Check(hsiPlan.CpuHz == 64_000_000 && hsiPlan.SpiKernelHz(z.SPI1) == 64_000_000 && hsiPlan.SpiKernelHz(z.SPI4) == 64_000_000);
foreach (var property in typeof(PartSelection).GetProperties().Where(p => p.PropertyType == typeof(SPIPeripheral)))
{
    var spi = (SPIPeripheral)property.GetValue(z)!;
    string rx = spi.HasDmaRequests ? $"{spi.RxDmaRequestMacro}={spi.RxDmaRequestNumber}" : "none";
    string tx = spi.HasDmaRequests ? $"{spi.TxDmaRequestMacro}={spi.TxDmaRequestNumber}" : "none";
    Console.WriteLine($"SPI {spi.InstanceNumber} {spi.Name} 0x{spi.RegisterBase:x8} {spi.InterruptNumber} {rx} {tx}");
}
foreach (var sdmmc in new[] { z.SDMMC1, z.SDMMC2 })
{
    Console.WriteLine($"SDMMC {sdmmc.InstanceNumber} {sdmmc.Name} 0x{sdmmc.RegisterBase:x8} {sdmmc.InterruptNumber} 0x{sdmmc.BusPeriphVal:x8} 0x{sdmmc.PeriphClkVal:x8}");
}
foreach (var ((pin, sig), af) in H723PinAfData.Signals.Where(kv => kv.Key.Signal.StartsWith("SDMMC", StringComparison.Ordinal)).OrderBy(kv => kv.Key.Signal).ThenBy(kv => kv.Key.Pin))
{
    Console.WriteLine($"SDMMC_AF {pin} {sig} {af}");
}
""")
    output = run()
    rows = re.findall(r"^UART (\d+) (\w+) (0x[0-9a-f]+) (\d+) (\d+) (\d+) (true|false)$", output, re.M)
    spis = re.findall(r"^SPI (\d+) (\w+) (0x[0-9a-f]+) (\d+) (\S+) (\S+)$", output, re.M)
    sdmmcs = re.findall(r"^SDMMC (\d+) (\w+) (0x[0-9a-f]+) (\d+) (0x[0-9a-f]+) (0x[0-9a-f]+)$", output, re.M)
    sdmmc_afs = re.findall(r"^SDMMC_AF (\w+) (SDMMC[12]_\w+) (\d+)$", output, re.M)
    streams = re.findall(r"^STREAM (\w+) (\d+)$", output, re.M)
    assert len(rows) == 10 and len(spis) == 6 and len(sdmmcs) == 2 and len(sdmmc_afs) == 35 and len(streams) == 16, output
    checks = ['#include "stm32h7xx_hal.h"', '#include "stm32h7xx_hal_dma.h"', '#include "stm32h7xx_hal_gpio.h"', '#include "stm32h7xx_hal_rcc.h"']
    for number, name, reg_base, irq, rx, tx, apb2 in rows:
        bus = "APB2" if apb2 == "true" else "APB1L"
        checks.append(f'_Static_assert({name}_BASE == {reg_base}u && {name}_IRQn == {irq} && '
                      f'DMA_REQUEST_{name}_RX == {rx} && DMA_REQUEST_{name}_TX == {tx} && '
                      f'RCC_{bus}ENR_{name}EN, "{name}");')
    for number, name, reg_base, irq, rx, tx in spis:
        if rx == "none":
            dma_expr = "1"
        else:
            rx_macro, rx_num = rx.split("=", 1)
            tx_macro, tx_num = tx.split("=", 1)
            dma_expr = f"{rx_macro} == {rx_num} && {tx_macro} == {tx_num}"
        checks.append(f'_Static_assert({name}_BASE == {reg_base}u && {name}_IRQn == {irq} && {dma_expr}, "{name}");')
    for number, name, reg_base, irq, bus_mask, periph_clk in sdmmcs:
        ahb = "AHB3" if name == "SDMMC1" else "AHB2"
        checks.append(f'_Static_assert({name}_BASE == {reg_base}u && {name}_IRQn == {irq} && '
                      f'RCC_{ahb}ENR_{name}EN == {bus_mask}u && RCC_PERIPHCLK_SDMMC == {periph_clk}ULL, "{name}");')
    for pin, sig, af in sdmmc_afs:
        inst = sig.split("_")[0]
        checks.append(f'_Static_assert(GPIO_AF{af}_{inst} == {af}u, "{pin}:{sig}");')
    for name, irq in streams:
        checks.append(f'_Static_assert({name}_IRQn == {irq}, "{name}");')
    hal = HOST.parent / "hal"
    subprocess.run(["arm-none-eabi-gcc", "-fsyntax-only", "-Wundef", "-Wall", "-Wextra", "-Werror",
                    "-x", "c", "-", "-DSTM32H723xx", "-DUSE_HAL_DRIVER",
                    "-mcpu=cortex-m7", "-mthumb",
                    "-I" + str(HOST.parent / "native/chip"),
                    "-I" + str(hal / "STM32H7xx_HAL_Driver/Inc"),
                    "-I" + str(hal / "CMSIS/Core/Include"),
                    "-I" + str(hal / "CMSIS/Device/ST/STM32H7xx/Include")],
                   input="\n".join(checks), text=True, check=True)


class SelectedParts(unittest.TestCase):
    def test_selected_parts_and_overlay_rules(self):
        with tempfile.TemporaryDirectory() as work:
            root = Path(work)
            host = root / "h7" / "host"
            shutil.copytree(HOST, host, ignore=shutil.ignore_patterns("bin", "obj", ".git", "__pycache__"))
            shutil.copytree(HOST.parent / "devicetree", host.parent / "devicetree")
            app = root / "probe"
            app.mkdir()
            project = app / "probe.csproj"
            project.write_text("""<Project Sdk="Microsoft.NET.Sdk">
<PropertyGroup><TargetFramework>net10.0</TargetFramework><OutputType>Exe</OutputType>
<ImplicitUsings>enable</ImplicitUsings></PropertyGroup>
<ItemGroup><ProjectReference Include="../h7/host/Stm32H7Host.csproj" /></ItemGroup></Project>""")
            program = app / "Program.cs"

            hardware_project = HOST.parents[5] / "nuttx/tools/CSConfig/Hardware/CSConfig.Hardware.csproj"
            nuttx_project = HOST.parents[5] / "nuttx/tools/CSConfig/Hosts/NuttX/CSConfig.NuttX.csproj"
            artifacts = root / "artifacts"
            def run(expect_error=None):
                cmd = ["dotnet", "run", "--project", str(project),
                       "--artifacts-path", str(artifacts),
                       f"-p:CSConfigHardwareProject={hardware_project}",
                       f"-p:CSConfigNuttXProject={nuttx_project}"]
                result = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
                output = result.stdout.decode(errors="replace").replace("\r\n", "\n")
                if expect_error:
                    self.assertNotEqual(result.returncode, 0, output)
                    self.assertIn(expect_error, output)
                else:
                    self.assertEqual(result.returncode, 0, output)
                return output

            check_serial_routes(program, run)
            program.write_text(PROBE + "UartPeripheral invalid = z.SPI1;")
            run("CS0029")

            part = host.parent / "devicetree/STM32H7/STM32H723/STM32H723VGT6.cs"
            original = part.read_text()
            def apply(*changes):
                body = "\n".join(f"            {change};" for change in changes)
                part.write_text(original.replace("flashBytes: 1024 * 1024);",
                    "flashBytes: 1024 * 1024, changes: layer =>\n        {\n" + body + "\n        });"))

            disable = 'layer.Disable(Device.SPI4, "fixture:1")'
            replace = 'layer.Override(Device.SPI1, "TEST_SPI1", "fixture:2")'
            apply(disable, replace)
            program.write_text(PROBE + """
Unavailable(() => v.SPI4, v.Part, "SPI4");
Check(z.SPI4.Name == "SPI4" && z.SPI1.InstanceMacro == "SPI1");
Check(v.SPI1.InstanceMacro == "TEST_SPI1" && v.SPI1.Source == "fixture:2");
""")
            run()
            apply(disable, disable)
            run("contradictory change to SPI4")
            apply('layer.Override(Device.CRYP, "CRYP", "fixture:3")')
            run("override cannot apply to CRYP")
            apply('layer.Add(Device.SPI1, "SPI1", "fixture:4")')
            run("add cannot apply to SPI1")
            apply('layer.Disable(Device.CRYP, "fixture:5")')
            run("disable cannot apply to CRYP")


if __name__ == "__main__":
    unittest.main()
