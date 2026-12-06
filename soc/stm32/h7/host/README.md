# STM32H7 设备树与主机模型

板在设备树中选择一次完整芯片料号（位于对应的子系列目录，例如 `devicetree/STM32H7/<SubSeries>/`），随后通过 `chip.USART1`、`chip.PA9` 和 `chip.DMA1.Stream0` 引用该芯片料号自己的外设、引脚和 DMA 流。

| 目录 / 文件（相对 H7 模块） | 定义内容 |
| --- | --- |
| `devicetree/STM32H7/STM32H7.cs` | H7 系列共有外设基线与统一外设实例工厂 |
| `devicetree/STM32H7/<SubSeries>/` | 子系列增量外设、时钟计划、引脚复用表及各封装完整料号 |
| `devicetree/vendor/<SubSeries>/` | ST 原始封装 XML 和许可证，引脚物理位置及信号由 Host 直接读取 |
| `host/Stm32H7BaseRoutes.cs` | H7 系列共享外设路由基线（中断、DMA 请求、寄存器基址与时钟门控） |
| `host/<SubSeries>/` | 子系列增量路由表与回归单测 |
| `host/Stm32H7Host.csproj` | 编译上述 C# 并将封装 XML 嵌入主机程序集 |

以下命令在 H7 模块目录运行：

```powershell
dotnet build host/Stm32H7Host.csproj
python host/tools/test_selected_parts.py
python host/tools/import_pins.py --physical <PART_NUMBER> 101
```
