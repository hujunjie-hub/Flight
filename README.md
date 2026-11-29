# Flight 飞控固件

Flight 是基于 RT-Thread 的嵌入式飞控固件工程，采用分层平台架构和可替换业务模块。当前实际落地目标为 **QUAD_X4 四旋翼 / STM32H723ZGT6**；其他车辆类型属于架构扩展方向，不代表已经具备对应产品实现或飞行验证。

> **当前安全状态：`BENCH_INHIBIT` / `FLIGHT_RELEASE_NOT_AUTHORIZED`。** 当前 H723 固件用于台架运行与软件集成，物理电机输出保持禁止。代码存在、Host/SIL 结果或固件能够启动，都不等于实机飞行放行。

![Flight board](figures/board.png)

## 1. 当前产品基线

| 项目 | 当前基线 | 说明 |
|---|---|---|
| 产品 | `QUAD_X4` | 当前首版实际产品目标 |
| 主控 | `STM32H723ZGT6` | Cortex-M7，单核 |
| RTOS | RT-Thread `5.3.0` | 使用 RT-Thread 原生 Device / Bus 框架 |
| 构建 | SCons + GNU Arm Embedded | 默认 Release、Cortex-M7、硬浮点 |
| 公共契约 | Schema `6.0` | Product / Port Revision：`0x00010906` |
| 规范基线 | `V1.9.1-GLOBAL-AUDIT-R3` | 详细设计以 `spec/00` 至 `spec/09` 为准 |
| GNSS | UM982 必装 | UART4 RX DMA；PPS 接入 TIM2 CH3 |
| 障碍物输入 | `NONE` | 当前 H723 产品配置未启用障碍物数据源 |
| ESC 反馈 | `NONE` | 当前没有可用于闭环诊断的实测 RPM 反馈 |
| 执行器输出策略 | `BENCH_INHIBIT` | M7 物理输出保持禁止 |
| 飞行放行状态 | `FLIGHT_RELEASE_NOT_AUTHORIZED` | 尚未取得实机飞行放行资格 |

## 2. 系统架构

系统按 M1～M7 划分业务职责。模块之间通过公共消息和 Port 契约协作，不允许跨层直接访问内部状态或绕过执行器守卫。

```mermaid
flowchart TB
    RC[RC / GCS / Companion] --> M1[M1 通信与任务入口]
    Sensors[IMU / GNSS / 气压计 / 磁力计] --> Drivers[板级驱动与采集]
    Drivers --> M2[M2 传感器管理]
    M2 --> M3[M3 INS 导航估计]
    M1 --> M4[M4 FMS 飞行管理]
    M3 --> M4
    M4 --> M5[M5 制导与轨迹]
    M3 --> M6[M6 控制器]
    M5 --> M6
    M4 -->|Permit / Safety Envelope| M7[M7 执行器守卫]
    M6 -->|ActuatorDemand| M7
    M7 --> DShot[DShot 设备驱动]
    DShot --> Motors[ESC / 电机]
    M7 -->|ActuatorStatus / Receipt| M4
    M7 -->|ActuatorStatus| M6
    subgraph HOST[Host / SIL 仿真边界]
        Plant[Plant Simulation Port / FMT-SIM]
    end
```

**Plant 边界：** Plant Simulation Port 仅用于 Host/SIL/HIL 仿真，不进入 H723 实机固件控制闭环。当前物理仿真由外部 FMT-SIM 提供；仿真真值不得反馈给实机 INS 或控制器。

| 模块 | 职责 | 主要输出 / 边界 |
|---|---|---|
| **M1 Communication** | RC、地面站、数传及 Companion 接入；协议解析、来源与时效检查、操作请求归一化 | `OperatorInput`、`OperationRequest`、链路状态；不决定飞行模式或权限 |
| **M2 Sensor Management** | 原始样本采集、解码、单位与坐标转换、校准、滤波、时间质量和样本诊断 | 标准化传感器测量与样本质量；不执行组合导航 |
| **M3 INS / Estimator** | KF-GINS_QUAD 惯导传播、异步观测融合、观测门控和导航能力评估 | `NavigationSnapshot`、导航能力与估计器健康；不拥有任务或返航决策 |
| **M4 FMS / Vehicle Management** | 任务生命周期、飞行模式、操控权仲裁、Home、Geofence、PreArm、Failsafe 和输出许可 | `VehicleDirective`、`ActuationPermit`、FMS 状态；是操作决策与权限的唯一所有者 |
| **M5 Guidance** | 航点与路径处理、连续轨迹生成、手动参考适配、轨迹可行性与安全检查 | `MotionReference`、`GuidanceFeasibility`；不推进任务、不签发 Permit |
| **M6 Control** | MPC 外环、SO(3) 姿态控制、角速度 PID、X4 控制分配和控制能力诊断 | `ActuatorDemand`、控制健康与能力；不直接访问电机寄存器 |
| **M7 Actuator** | Permit / Demand / Epoch / TTL 复核、物理限幅与变化率保护、通道映射、DShot 输出适配 | `ActuatorStatus`、提交回执与故障证据；是唯一执行器输出入口 |

`PLATFORM / HEALTH & DIAGNOSTICS` 是 M1～M7 共用的基础服务，不是额外的业务决策层。Sensor Integrity Manager 负责传感器源级健康、隔离与恢复；M2/M3 提供证据，M4 决定操作级响应。

### INS、FMS、CONTROL、PLANT 的对应关系

| 概念 | 当前工程落位 |
|---|---|
| INS | M3：`middleware/model/ins/` |
| FMS | M4：`middleware/model/fms/` |
| CONTROL | M6：`middleware/model/control/` |
| PLANT | `middleware/model/plant/`，仅 Host/SIL 仿真接口 |
| Guidance | M5：`middleware/guidance/`，位于 FMS 授权与控制跟踪之间 |

## 3. 当前软件实现

- **导航：** QUAD_X4 首版采用 KF-GINS_QUAD，包含惯导传播、GNSS/气压计等观测处理、延迟观测回放和导航能力发布。UM982 是必装器件；GNSS/PPS/UTC 质量分别判断，外部时间参考丢失时本地单调时钟与 IMU 采集仍需持续运行。当前磁力计用于诊断，磁辅助融合保持关闭。
- **FMS：** 统一管理任务、模式、操控权、安全策略和 Permit。外部命令必须经过 M1 接入和 M4 仲裁，不能由通信层直接改变飞行状态。
- **制导：** 提供任务参考、航迹/轨迹生成和验证。代码中包含局部地图及路径规划相关实现，但当前 H723 障碍物输入配置为 `NONE`，不能将其描述为已启用的实机实时避障能力。
- **控制：** QUAD_X4 控制链采用 50 Hz LTI-MPC 外环，结合 SO(3) 姿态控制、Rate PID 角速度环和 X4 推力分配。MPC 求解与 1 kHz 快环分离；求解结果过期或无效时使用受限回退路径，不等待求解器阻塞快环。
- **执行器：** M7 对 Demand、Permit、时效、Epoch、限幅和变化率进行独立复核，再交由 DShot 设备适配。当前 H723 使用 `BENCH_INHIBIT`，物理电机输出不可用；Host 仿真的受控停止策略不能移植成实机输出策略。
- **通信与记录：** 固件包含 MAVLink 通信、RC/数传接入、SD 飞行记录和 W25Q64 关键事件记录。板载 HIL 串口构建为可选项，当前 `.config` 默认未启用 `FLIGHT_SIM_LINK`。

## 4. 板级硬件与接口

| 器件 / 功能 | 板级连接 | 当前说明 |
|---|---|---|
| ADIS16505-2 IMU | SPI1，设备名 `imu` | IMU DRDY 由 TIM2 CH4 捕获；驱动管理 SPI DMA 缓冲 |
| BMM350 磁力计 | I2C1，设备名 `mag_sensor` | 样本进入 M2；当前磁辅助融合关闭 |
| BMP585 气压计 | I2C4，设备名 `barometer` | 由慢速传感器任务轮询 |
| UM982 GNSS | UART4 RX DMA，460800 baud | 必装；PPS 接 TIM2 CH3，GNSS 与本地时间服务独立运行 |
| RC 接收机 | USART3 | ELRS 实际帧格式和通道映射尚未确认，当前以接收和诊断为主 |
| 地面站 / 数传 | USART2 | MAVLink 遥测与命令链路 |
| 调试控制台 | USART1；可切换 USB CDC | RT-Thread FinSH / 维护命令 |
| DShot | TIM1 + DMA2 Stream2，设备名 `dshot` | M7 负责许可、映射与守卫；当前物理输出禁止 |
| 硬件时间基准 | TIM2 | CH4：IMU DRDY；CH3：GNSS PPS；CH1/CH2：执行器比较事件 |
| microSD | SDMMC1 | SD 卡日志；当前支持启动前插入已格式化 FAT32 卡 |
| W25Q64JV NOR | OCTOSPI1，MTD 设备 `nor0` | 关键事件记录分区；保留参数区和出厂区 |
| PMU / 电流监测 | I2C2，设备名 `current` | 当前器件型号仍待确认，不应把未验证读数作为能源安全证据 |

板级引脚、时钟、DMA、设备注册和 CubeMX 配置见 [板级外设说明](board/README.md) 与 `board/CubeMX_Config/Flight.ioc`。传感器采集时间和 PPS 映射见 [时间基准说明](sensor_device/time_base/README.md)。

## 5. 运行任务

当前应用由 `applications/main.c` 启动，`runtime_start()` 初始化运行数据和模块，再由任务管理器统一创建任务。主要任务节拍如下；这些是调度配置，不是 WCET 或实时性验收结论。

| 任务 | 触发 / 周期 | 主要工作 |
|---|---|---|
| `sensor` | IMU 事件 / 1 ms | M3 导航传播、状态发布和快环控制 |
| `mission` | 规划事件 / 20 ms | M4 FMS 更新、Permit 更新及 M5 制导 |
| `mpc` | 20 ms | 独立执行 MPC 外环求解 |
| `actuator` | 1 ms | M7 输出守卫、执行器状态与回执处理 |
| `telemetry` | 4 ms | RC、数传、地面站及 GNSS 通信处理 |
| `baro_poll` / `mag_poll` | 2 ms | 气压计和磁力计轮询 |
| `supervisor` | 100 ms | 任务心跳检查与看门狗管理 |
| `logger` / `flash` | 50 ms | SD 飞行记录和 NOR 关键事件记录（按配置启用） |

台架诊断命令包括 `flight_status`、`link_status`、`sensors`、`driver_status`、`list_thread` 和 `flight_storage`。启用台架调参时可使用 `flight_param`；参数写入受 `BENCH_INHIBIT`、DISARMED 状态和参数范围约束，重启后恢复编译默认值。具体使用方法见 [应用层说明](applications/README.md) 和 [运行集成说明](applications/runtime/README.md)。

## 6. 仓库目录

以下是当前仓库实际保留的主要目录；本说明不列出当前分支中不存在的 `tests/`、`tools/` 或 `packages/` 目录。

```text
.
├── applications/       # 固件入口、任务管理、运行时共享数据
├── board/              # STM32H723 板级配置、外设绑定、诊断
├── config/             # 车辆模型、传感器安装、导航与控制参数
├── doc/                # 器件资料、硬件清单、仿真和地面站说明
├── figures/            # 板卡与硬件图片
├── libraries/          # HAL_Drivers、CMSIS 等平台驱动依赖
├── middleware/         # M1～M7、公共契约、协议和模型实现
├── rt-thread/          # RT-Thread 内核与组件源码
├── sensor_device/      # 传感器、执行器、存储、遥测和时间设备
├── spec/               # 当前保留的 00～09 设计与验收规范
├── .github/workflows/  # GitHub Actions 工作流定义
├── .config             # 当前 Kconfig 配置
├── Kconfig             # 工程配置入口
├── SConstruct         # SCons 构建入口
├── SConscript         # 工程源码收集入口
├── rtconfig.h         # 当前 RT-Thread 配置头
└── rtconfig.py        # 工具链与编译参数配置
```

### 主要目录说明

- `sensor_device/`：具体器件驱动和硬件采集，包括 ADIS16505、BMM350、BMP585、UM982、DShot、SDMMC、W25Q64 与 Timebase。
- `middleware/`：公共契约、MAVLink/NMEA/Unicore 协议、M2 传感器处理、M5 制导、M7 执行器守卫，以及 INS/FMS/Control/Plant 模型接口和实现。
- `applications/`：固件入口、任务周期、模块生命周期、跨任务快照、遥测和日志任务。
- `board/`：STM32H723 的时钟、引脚、DMA、IRQ、CubeMX 工程、链接脚本和设备诊断。
- `config/`：`vehicle_model.yaml`、`sensor_alignment.yaml`、`estimator_tuning.yaml`、`controller_tuning.yaml` 等工程参数源文件。
- `spec/`：系统边界、接口契约、平台驱动、控制算法、FMS 安全、实时资源、配置管理和验收要求。
- `doc/`：硬件清单、器件数据手册、标定资料、HIL/MAVSDK 与 QGroundControl 接入说明。`doc/` 中的上游 no-OS 工程和资料不是本项目的固件构建入口。

## 7. 配置与构建

工程使用根目录 `Kconfig`、`.config` 和 `rtconfig.h` 管理编译配置。`rtconfig.py` 默认选择 GNU Arm GCC，Release 使用 `-O2`、Cortex-M7 hard-float；可通过 `RTT_EXEC_PATH` 指定工具链目录，通过 `RTT_BUILD=debug` 选择调试构建。

预期构建入口为根目录 `SConstruct`，正常情况下使用 SCons：

```bash
scons -Q -j8
```

> **当前构建阻塞：上述命令是工程的预期入口，不代表当前仓库快照已经能够 clean build。** 当前分支存在以下源码与构建入口不一致：

1. `SConstruct` 导入 `tools.check_rtt_package_tree`，但当前仓库没有 `tools/` 目录及该模块。
2. 根 `SConscript` 引用 `packages/SConscript`，但当前仓库没有 `packages/` 目录。
3. 当前 `.config` 启用了 `FLIGHT_TARGET_UTEST`，根 `SConscript` 因此会引用 `tests/target/SConscript`；当前仓库没有 `tests/` 目录。
4. 当前仓库也没有 `spec/validation/` 和 `spec/contracts/`。部分保留规范及运行说明仍引用这些历史路径，相关验证归档和协议源文件不能从当前树直接取得。

在恢复或正式调整上述依赖前，不应把 SCons 构建描述为已通过，也不应把某台开发机上的历史构建产物当作当前分支的可复现构建证据。

## 8. 验证与飞行放行状态

当前仓库需要区分代码实现、历史验证记录、当前分支可运行的验证流程和实机放行，不能将它们合并成一个 PASS：

- 当前 `main` 不包含 `tests/`、`tools/` 和 `spec/validation/`，因此当前分支没有随仓库提供的完整 Host/ARM 测试脚本及验证归档。
- `.github/workflows/` 中仍保留 `host-validation.yml`、`m6-m7-host-validation.yml` 和 `m7-host-validation.yml`，但这些工作流继续调用已删除的测试/工具路径。2026-11-29 清理后的最新三条工作流运行均失败；M7 工作流日志明确报出 `tests/actuation/run_host_tests.sh` 不存在。当前 CI 不能作为通过证据。
- 目标板 WCET/RTA、栈水位、DMA 可达性与 D-Cache 压力、实际 DShot 帧边界和波形、ESC 响应、SD/NOR 掉电行为，以及 HIL 和受控飞行验证，仍需要各自的目标硬件证据。
- 当前障碍物源为 `NONE`、ESC 反馈为 `NONE`，ELRS 实际协议与通道映射尚未确认；实际机体质量/惯量、推力曲线和传感器安装/标定数据也必须以实测结果为准。

因此，当前产品状态保持 **`FLIGHT_RELEASE_NOT_AUTHORIZED`**。在完成构建依赖恢复、CI 路径修复、目标资源与时序测量、执行器安全策略验证、HIL、无桨台架和受控实机验证之前，不得将固件标记为可飞行版本。

## 9. 设计与使用文档

### 设计规范

| 文档 | 内容 |
|---|---|
| [00 工程基线](spec/00_工程基线与唯一权威规范.md) | 当前产品基线、系统约束与规范归属 |
| [01 总体架构](spec/01_系统总体架构与设计决议.md) | M1～M7 职责、数据流和产品边界 |
| [02 接口契约](spec/02_接口契约与公共数据规范.md) | 公共数据、Port、时间、坐标、Epoch、TTL 与 ABI |
| [03 平台与驱动](spec/03_平台软件架构与驱动设计.md) | 目录、构建、RT-Thread、设备与启动边界 |
| [04 飞控核心](spec/04_飞控核心模块与控制系统设计.md) | M5/M6/M7、控制数学、模型与执行器边界 |
| [05 传感器与导航](spec/05_传感器采集时间基准与GNSS独立运行.md) | 采集时间、GNSS/PPS、M2/M3 与 KF-GINS |
| [06 FMS 与安全](spec/06_FMS通信与系统安全设计.md) | 通信、任务、权限、Failsafe 与安全策略 |
| [07 实时与资源](spec/07_实时调度与板级硬件资源设计.md) | 任务调度、DMA、内存、板级资源与实时预算 |
| [08 配置与参数](spec/08_产品配置插件与参数管理.md) | Product Profile、模型选择和工程调参边界 |
| [09 验收与发布](spec/09_需求验证实施与发布管理.md) | 分层验收要求、验证状态定义和实机放行条件 |

### 实现与硬件资料

- [应用层说明](applications/README.md) · [运行集成说明](applications/runtime/README.md)
- [Middleware 模块索引](middleware/README.md) · [模型层索引](middleware/model/README.md) · [M6 控制器说明](middleware/model/control/README.md)
- [板级外设说明](board/README.md) · [Timebase 说明](sensor_device/time_base/README.md)
- [硬件清单](doc/Flight.xlsx) · [ADIS16505 资料](doc/ADIS16505/adis16505.pdf) · [BMM350 资料](doc/BMM350/BMM350.pdf) · [BMP585 资料](doc/BMP585/bst-bmp585-ds003.pdf)
- [HIL 链路](doc/simulation/HIL_LINK.md) · [MAVSDK 接入](doc/simulation/MAVSDK.md) · [QGroundControl 验收](doc/simulation/QGC_ACCEPTANCE.md)
- [QGroundControl 定制构建](doc/gcs/QGC_CUSTOM_BUILD.md) · [参数与校准](doc/gcs/QGC_PARAMETERS_AND_CALIBRATION.md) · [标定资料目录](doc/calibration/README.md)
- [GitHub Actions 工作流](.github/workflows/) · [Actions 运行记录](https://github.com/hujunjie-hub/Flight/actions)

## 10. 开发约束

1. 跨模块交互使用公共契约和 Port；不要让 FMS、INS、Control 或 Guidance 直接读写其他模块的私有状态。
2. 物理执行器输出只能经过 M7。不得从应用任务、控制器或调试命令绕过 Permit、时效、Epoch 和输出守卫。
3. PlantTruth 和仿真传感器只能用于 Host/SIL/HIL；不得进入 H723 实机估计或控制路径。
4. `UNKNOWN`、`STALE`、`INVALID`、超时、预算耗尽或缺少验证证据时，按所属规范执行拒绝或降级，不得伪造有效数据。
5. 涉及公共 Schema、ABI、Product Profile、板级资源、FMS 权限或安全策略的变更，必须同步评估接口消费者和验证要求，并更新对应 `spec/` 文档。
6. 文档中的设计目标、Host/SIL 结果、Cortex-M7 编译结果和 H723 实测结果必须分别标注，不能相互替代。

---

本 README 描述当前仓库实际保留的代码与配置。若 README、代码、`.config` 和 `spec/` 之间出现不一致，应先记录差异并确认权威来源，不要根据过期路径或历史记录推断当前实现。