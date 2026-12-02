# Flight · QUAD_X4

Flight 是基于 STM32H723ZGT6 与 RT-Thread 5.3.0 的四旋翼飞控固件。当前普通镜像使用 `BENCH_INHIBIT`，整机尚未获飞行放行。

![Flight 控制板](figures/board.png)

## 数据流

ADIS16505、UM982、BMP585 和 BMM350 经 M2 进入 KF-GINS 导航。FMS 管理任务与输出许可，制导生成参考。控制使用 NMPC 外环和 SO(3) + ADRC + Rate PID 快环，输出守卫复核许可后处理四路需求。NMPC 将可行性反馈给 FMS，FMS 调整包线并交由制导重算参考。[总体架构](spec/01_系统总体架构与设计决议.md)

## 构建

    python tools/bootstrap_rtt_packages.py
    python tools/check_rtt_package_tree.py
    scons -Q -j8

使用 GNU Arm 工具链，可用 `RTT_EXEC_PATH` 指定目录。产物为 `Flight.elf`、`Flight.bin` 和 `Flight.map`。默认关闭板端 HIL。台架调试支持 USART1 和本体 USB CDC。[平台与驱动](spec/03_平台软件架构与驱动设计.md) · [HIL 接入](doc/simulation/HIL_LINK.md)

拆桨台架可单独构建四源闭环与 DShot 验收镜像。构建开关、输出会话和验收口径见[台架验收](spec/09_需求验证实施与发布管理.md#3-dshot-实板台架)。

需要验证避障任务时，构建前设置 `FLIGHT_M5_ADVANCED_PLANNER=1`，也可在 Kconfig 中开启同名选项。该功能默认关闭，开启后需要实时障碍观测。[M5 可选规划链](spec/04_飞控核心模块与控制系统设计.md#23-可选避障规划)

## 开发入口

| 位置 | 内容 |
|---|---|
| [applications](applications/) | 运行时、通信、采集和控制任务 |
| [middleware](middleware/) | 契约、导航、FMS、制导、控制和输出守卫 |
| [board](board/) 与 [sensor_device](sensor_device/) | 板级绑定和设备驱动 |
| [config](config/) | 车辆模型、标定与导航、控制参数 |
| [spec](spec/) | [规范索引](spec/00_工程基线与唯一权威规范.md) · [调度与硬件](spec/07_实时调度与板级硬件资源设计.md) · [验收与放行](spec/09_需求验证实施与发布管理.md) |

Host 调度、控制、传感器、执行器及 ABI 的回归入口和最新板级证据统一维护在验收规范。
