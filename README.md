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

与 Flight_Matlab 联调时，在 MATLAB 工程中运行 `script/codegen/sync_flight_mbd.ps1` 生成并验证模型代码包。把输出路径设为 `FLIGHT_MBD_BUNDLE` 后运行同一条 SCons 构建命令，即可选用已验证的着陆判定、操作权仲裁、电机分配、ADRC 和参考采样。常规构建使用 Flight 原生实现，完整失效保护由固件负责。

拆桨台架可单独构建四源闭环与 DShot 验收镜像。构建开关、输出会话和验收口径见[台架验收](spec/09_需求验证实施与发布管理.md#3-dshot-实板台架)。

需要验证避障任务时，构建前设置 `FLIGHT_M5_ADVANCED_PLANNER=1`，也可在 Kconfig 中开启同名选项。该功能默认关闭，开启后需要实时障碍观测。[M5 可选规划链](spec/04_飞控核心模块与控制系统设计.md#23-可选避障规划)

## 软件候选包

在 Linux 或 WSL 的干净提交中准备 GNU Arm、MinGW-w64 C++、SCons 和 pymavlink 2.4.49。
软件候选打包会从 Git 导出源码，锁定依赖，从两个独立目录构建并比对烧录镜像，
通过 Host、ABI 和生成配置一致性检查后生成固件、源码、校验值、测试日志和组件清单。
发布清单记录实际使用的 `rtconfig.h`、机型与整定参考配置的摘要，并将每项软件验收绑定到对应日志的 SHA-256。

```sh
uv run --no-project --with scons==4.11.1 --with pymavlink==2.4.49 \
  python tools/build_software_candidate.py --gcc-version 14.2.1 --scons-version 4.11.1 \
  --output work/flight-software-candidate.zip
```

版本参数须匹配已选定的构建工具。已有依赖缓存可用 `--dependency-cache` 指定，
构建前仍会按提交中的包锁检查。候选包记录 `BENCH_INHIBIT` 并附分发通知和链接器输入。
用 `--profile gcs-signing` 构建包含出厂签名接口的候选镜像。`--toolchain-notices` 可指定带工具链版权材料的目录。[出厂签名配置](doc/release/GCS_PROVISIONING.md)

发布前会复验候选包中的所有文件、源码版本、实际构建配置和验收日志。交付后可用同一入口复验。
通过可信渠道取得整包 SHA-256 时，可附 `--sha256` 对照整包摘要。

```sh
python tools/build_software_candidate.py --verify work/flight-software-candidate.zip
```

启用 NOR 日志的固件在执行紧急停机后，会在 H723 的 RTC 备份寄存器保留首条未归档的监督故障。
下一次运行允许写 NOR 时，Flash 任务会先验证并归档该记录，再记录本次启动。记录包含原始启动 ID 和故障原因。
时钟不可用时，时间和时间纪元均记为零。跨实板看门狗复位的留存，以及断电时备份域的持续供电，仍需板级验收。

原生硬件放行配置启用 `FLIGHT_REQUIRE_BATTERY_POLICY` 后，构建必须包含 I²C2 上的 INA228，并提供经批准的解锁、低电和临界电压阈值。阈值按整包毫伏填写，要求临界电压 < 低电电压 < 解锁电压。普通软件候选使用 `BENCH_INHIBIT`，可在阈值待确认时验证电压和电流采集。

## M5 避障软件联调

`bash tests/control/run_host_tests.sh` 使用模拟导航和障碍观测，经过 Runtime 邮箱、Mission 任务、
M4 的任务授权和参考许可、M5 规划、M6 NMPC 和 M7 的软件执行回执，并验证观测过期后停用旧参考。
同一入口还用原生制导和仓库内的 X4 仿真对象，回归直接降落、返航、双航点后返航及低电叠加 RC 失联，直到 M7 确认零输出。仿真包含电机响应与 ESC 保持模型，适用于软件验收。
H723 上的避障由 `FLIGHT_M5_ADVANCED_PLANNER` 控制。
`FLIGHT_M5_ONBOARD_OBSERVATIONS` 是可选的 Kconfig 来源选择，依赖高级规划选项。
启用高级规划后，普通自主航线、飞行中的定点辅助和返航航段自动检查障碍物。飞控优先跟踪通过检查的原轨迹，必要时尝试绕行。
观测缺失或过期、且无法证明轨迹安全时，飞控撤销移动参考，由 M4 处理后续安全动作。姿态、角速度控制保持飞手直接操纵。
签名软件候选使用 `--profile gcs-signing-m5` 选择板载观测源。地面站上传可勾选「要求固件支持避障」。[地面站任务协议](doc/gcs/QGC_CUSTOM_BUILD.md#原生签名数传)

受信任的进程内任务适配器通过 `runtime_submit_mission` 原子提交任务及其提交请求，
通过 `runtime_get_mission_status` 获取任务版本，再通过 `runtime_submit_operation_request` 提交任务启动。
板载障碍源通过 `runtime_submit_obstacle_observations` 提交本地 NED 观测，每批最多八条。
观测要用 FCU 单调时钟并匹配当前导航原点和状态版本。邮箱满时返回 `STATUS_BUFFER_FULL`，
生产者可按采样周期重试仍有效的观测。接口声明见 [Runtime](applications/runtime/runtime.h)。

PMU 与接地驱动分别用 `runtime_submit_fms_safety_observation` 提交带原生时间戳的安全观测。
两类输入独立过期，进入 M4 前校验来源、时间和取值。原生硬件生产者及其物理验收属于硬件放行。

## 开发入口

| 位置 | 内容 |
|---|---|
| [applications](applications/) | 运行时、通信、采集和控制任务 |
| [middleware](middleware/) | 契约、导航、FMS、制导、控制和输出守卫 |
| [board](board/) 与 [sensor_device](sensor_device/) | 板级绑定和设备驱动 |
| [config](config/) | 车辆模型、标定与导航、控制参数 |
| [spec](spec/) | [规范索引](spec/00_工程基线与唯一权威规范.md) · [调度与硬件](spec/07_实时调度与板级硬件资源设计.md) · [验收与放行](spec/09_需求验证实施与发布管理.md) |

Host 调度、控制、传感器、执行器及 ABI 的回归入口和最新板级证据统一维护在验收规范。
