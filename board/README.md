# H723 板级接入

[board_device.h](board_device.h) 绑定总线、引脚、DMA 和设备名。[CubeMX 配置](CubeMX_Config/Flight.ioc) 与 [07](../spec/07_实时调度与板级硬件资源设计.md) 提供扩展映射。

- 常规 FinSH 在 USART1。维护命令 `flight_console usb` 切到飞控本体 USB，`flight_console uart` 切回 USART1。HIL 使用专用设备配置。[维护命令](diagnostics/device_diagnostics.c) · [HIL 接入](../doc/simulation/HIL_LINK.md)
- [board.c](board.c) 配置时钟、MPU 和 USB。[链接脚本](linker_scripts/link.lds) 定义 AXI、DTCM 和 D2 DMA 区。
