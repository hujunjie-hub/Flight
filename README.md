# Flight｜QUAD_X4 飞控固件

Flight 是面向多旋翼自主飞行的嵌入式飞控工程。当前唯一实物产品基线为 **QUAD_X4 四旋翼、STM32H723ZGT6、RT-Thread 5.3.0**。系统以 M1～M7 为业务边界，使用公共接口契约连接任务管理、导航、制导、控制与执行器输出。

> [!CAUTION]
> **当前状态：台架配置，禁止实机电机输出。** H723 使用 `BENCH_INHIBIT`，飞行放行状态为 `FLIGHT_RELEASE_NOT_AUTHORIZED`。源码存在、Host/SIL 历史记录或固件能够启动，都不能替代目标板和实机验收。

![QUAD_X4 flight controller](figures/board.png)

**快速入口：** [系统架构](#2-系统架构) · [硬件与时序](#3-硬件与运行基线) · [源码导航](#4-源码导航) · [构建与验证](#5-构建与验证) · [系统规范](#6-设计规范)

---

## 1. 产品基线与能力边界

| 子系统 | 当前产品配置 | 当前边界 |
|---|---|---|
| 主控与系统 | STM32H723ZGT6，单核 Cortex-M7；RT-Thread 5.3.0 | GNU Arm Release 配置；目标板资源、时序和长期稳定性仍需实测 |
| 公共契约 | Schema 6.0，Product 0x00010907，Port 0x00010907 | 公共 ABI 与消息布局以 02 号规范及其验证锁为准 |
| 导航估计（M3） | 可插拔 EstimatorPort；QUAD_X4 绑定 KF-GINS_QUAD，21 维核心 + 1 维气压偏置扩展 | 导航软件链路已集成；目标板精度、漂移和资源指标未完成验收 |
| 传感器 | ADIS16505-2、UM982、BMP585、BMM350 | UM982 为必装器件；各传感器的运行配置见第 3 章 |
| 控制（M6） | NMPC 外环、SO(3) 姿态控制、ADRC+Rate PID 和 X4 控制分配 | 机体模型、推力映射、WCET 和闭环性能仍需实测 |
| 飞行管理（M4） | 任务、模式、Authority、Home、Geofence、PreArm 和 Failsafe | 软件策略已接入；实机场景和安全动作尚未完成验收 |
| 制导（M5） | 手动参考、航点、路径与轨迹生成/验证 | 当前障碍物输入为 `NONE`，没有已接入并验收的动态避障传感器 |
| 执行器（M7） | 输出守卫、限幅、变化率约束、DShot 命令准备 | ESC RPM 反馈为 `NONE`；真实 ESC 响应与推力映射仍待实测 |

**能力声明边界：** 软件实现、配置启用、Host/SIL 验证、ARM 编译、H723 实测和实机飞行是不同证据等级。不得将前一等级的结果表述为后一等级已经通过。

## 2. 系统架构

### 2.1 软件分层

![Flight 软件分层架构](figures/software-architecture.svg)

该图表达五层系统依赖：**应用编排 → 飞控中间件 → RTOS 与设备平台 → BSP → 物理硬件**。公共契约和平台服务是跨模块能力，不是额外业务模块。

需要区分两种视角：

- **系统依赖视角：** 上图的五层结构，描述运行时能力如何向下依赖。
- **自有源码视角：** 按 [03 号规范](spec/03_平台软件架构与驱动设计.md) 组织为 applications、middleware、sensor_device 三个主要源码层；board、libraries 和 rt-thread 分别承担板级适配、平台依赖和 RTOS 内核职责。

因此，五层系统图与三层源码目录并不矛盾，也不应再把它们展开成多套重复的分层表。

### 2.2 M1～M7 业务模块

| 模块 | 核心职责 | 唯一拥有或发布 |
|---|---|---|
| **M1 Communication** | RC、地面站、数传和 Companion 接入；协议解析、来源/序号/时效检查 | OperationRequest、OperatorInput、LinkStatus |
| **M2 Sensor Management** | 消费驱动样本；单位/坐标转换、安装外参、校准、滤波、时间修正和样本质量评估 | SensorSample、SampleQuality、SourceHealthEvidence |
| **M3 INS / Estimator** | 惯导传播、异步观测融合、观测门控、延迟观测回放 | NavigationSnapshot、NavigationCapability、EstimatorHealth |
| **M4 FMS / Vehicle Management** | 任务生命周期、飞行阶段、模式、Authority、Home、Geofence、PreArm 和 Failsafe | MissionStatus、VehicleDirective、SafetyEnvelope、ActuationPermit |
| **M5 Guidance** | 消费 M4 授权任务；生成手动/自动运动参考、航点轨迹和可行性结果 | MotionReference、PilotControlReference、GuidanceFeasibility |
| **M6 Control** | NMPC 外环、SO(3) 姿态控制、ADRC+Rate PID 和 X4 推力分配 | ActuatorDemand、NmpcFeedback |
| **M7 Actuator** | 独立复核 Permit、Demand、Epoch、TTL；执行物理限幅、变化率限制、通道映射和输出提交 | PreparedActuatorFrame、ActuatorStatus、ActuatorCommitReceipt |

模块职责的完整输入/输出、字段、生命周期和拒绝行为以 [01 总体架构](spec/01_系统总体架构与设计决议.md) 和 [02 接口契约](spec/02_接口契约与公共数据规范.md) 为准；本表只作导航摘要。

### 2.3 模块协作与数据流

![M1-M7 模块协作与数据流](figures/module-dataflow.svg)

主数据路径可概括为：**操作请求经 M1 进入 M4；测量经 M2/M3 转化为导航状态；M4 授权任务给 M5；M5 生成运动参考供 M6 计算需求；M4 的 Permit 与 M6 的 Demand 在 M7 汇合并接受独立复核。** 模块健康证据和执行回执沿各自契约回传，不混入主控制命令链。

### 2.4 M6 控制闭环

![M6 飞行控制闭环](figures/control-loop.svg)

- **外环：** NMPC 设计周期为 20 ms（50 Hz），由独立任务求解；快环读取最新有效结果，不等待求解器。
- **快环：** 以 IMU 事件为主要触发，设计/调度基线约 1 kHz；执行 SO(3) 姿态控制、ADRC+Rate PID 和控制分配。该频率不是已经通过目标板 WCET 验收的实测结论。
- **回退：** MPC 结果无效或过期时使用受限 PD 回退，不无限续用旧解。
- **手动模式：** RATE、ATTITUDE 和 ALT_HOLD 复用姿态/角速度控制与分配器；ALT_HOLD 不强制进入完整 XYZ 位置 MPC。
- **执行输出：** 默认 DShot300；DShot 位速率与帧刷新率不同。当前守卫的最小帧间隔为 2.5 ms（最多 400 Hz），但 H723 仍禁止物理输出。

### 2.5 健康管理与架构不变量

健康管理是横向服务，不是第八个业务模块：

| 责任方 | 负责的证据或动作 |
|---|---|
| Driver / BSP | 设备自检、总线错误、设备离线和复位证据 |
| M2 | CRC、序号、饱和、冻结、量程、时间戳和校准质量 |
| M3 | Innovation、NIS、残差、跨源一致性和导航能力 |
| Sensor Integrity Manager | 传感器源级隔离、观察期和恢复策略 |
| M6 / M7 | 控制跟踪、饱和、输出限制、驱动和提交回执 |
| M4 | 根据车辆阶段和可用能力决定保持、返航、降落或其他安全动作 |

概念映射：**INS = M3；FMS = M4；Guidance = M5；CONTROL = M6；PLANT = 真实机体与动力系统。** PLATFORM 是 RTOS/BSP/设备驱动及基础服务，不等于 PLANT；M7 是执行器适配层，也不等于 PLANT。PlantTruth 只用于 Host/SIL/HIL，不得进入 H723 实机估计或控制路径。

跨模块必须遵守以下约束：

- **决策与执行分离：** M1 只报告输入事实；M3 只发布导航状态/能力；M4 唯一拥有任务、权限和车辆级故障决策；M5 只生成参考；M6 只计算需求；M7 是唯一物理输出入口。
- **契约与时效：** 跨模块数据通过公共 Port、Message 和 Product Contract，并携带来源、坐标系、时间戳、Epoch 和 TTL；未知、过期或无效数据必须拒绝或降级。
- **健康分层：** 样本质量、观测一致性、源级隔离、导航能力和车辆操作响应由各自 Owner 处理，不合并成单一 healthy/degraded 状态。
- **仿真隔离：** PlantTruth 只用于 Host/SIL/HIL，不得进入 H723 实机估计或控制路径。
- **变更闭环：** 修改接口、Profile、板级 DMA/IRQ、任务周期、安全策略或控制参数时，同步评估消费者、规范和验证证据。

## 3. 硬件与运行基线

### 3.1 传感器与通信

| 设备 | 接口与配置基线 | 软件使用方式 / 当前注意事项 |
|---|---|---|
| **ADIS16505-2 IMU** | SPI1；1 kHz 采样基线；DRDY 接 TIM2_CH4；SPI DMA | 每个有效样本驱动 M3 惯导传播；测量时刻需扣除经标定的内部滤波/流水线延迟 |
| **UM982 GNSS** | UART4，460800 baud；BESTNAVA 10 Hz，RECTIMEA 1 Hz，PPS 接 TIM2_CH3 | 原生 DMA 接收、时间映射与实板静置融合已测。动态对齐和超龄观测列入验收 |
| **BMP585 气压计** | I2C4；ODR 100.2 Hz；软件轮询周期 2 ms | M3 辅助观测最小接纳间隔为 30 ms（最多约 33.3 Hz）；轮询频率不等于融合频率 |
| **BMM350 磁力计** | I2C1；ODR 100 Hz；软件轮询周期 2 ms | 驱动与质量处理存在；当前 H723 运行配置关闭 MAG aiding |
| **ELRS RC** | USART3，115200 baud；DMA circular RX | 当前解析器支持 CRSF 相关帧；接收机实际型号、帧率、通道映射和 failsafe 字段仍需实物核验 |
| **地面站 / 数传** | USART2；MAVLink 2；115200 baud | 通信任务 4 ms 轮询是软件服务周期，不是 MAVLink 消息发布频率 |
| **Companion（可选）** | USART1；设计配置 115200 baud | 与 Debug/FinSH 互斥，属于可选接入，不应描述为当前默认启用的机载计算链路 |
| **PMU / 电流监测** | I2C2 | 器件型号、寄存器、量纲、ODR 和校准尚未确认，不得作为当前能源安全证据 |

### 3.2 执行器、时间与存储

| 子系统 | 接口与配置 | 当前边界 |
|---|---|---|
| DShot | TIM1 + DMA2 Stream2；默认 DShot300，DShot600 为候选配置 | 2.5 ms 是当前帧间隔基线，不是 DShot 位速率；目标波形、ESC 响应和推力映射仍待实测 |
| 本地时间 | TIM2 32 位自由运行计数器；CH4 捕获 IMU DRDY，CH3 捕获 GNSS PPS | 本地 monotonic 不依赖 GNSS 启动或持续锁定；PPS 丢失不停止本地计时 |
| W25Q64JV NOR | OCTOSPI1；RT-Thread MTD | 关键事件记录路径存在；掉电一致性和擦写寿命仍需目标板验证 |
| microSD / microTF | SDMMC1，4-bit | logger 按 50 ms 周期组织状态/事件写入；文件系统、DMA/Cache 一致性和掉电行为仍需验证 |
| IWDG | RT-Thread watchdog device | supervisor 在关键任务心跳审计通过后喂狗；目标板复位行为仍需验证 |

### 3.3 频率口径

阅读频率数据时必须区分：

1. **ODR：** 传感器内部产生新测量的频率。
2. **采集频率：** DRDY、DMA 或软件轮询触发驱动读取的频率。
3. **融合接纳频率：** M3 实际接纳并参与滤波更新的观测频率。
4. **任务调度频率：** RTOS 线程唤醒或轮询的频率。

这四种频率不能互相替代。完整引脚、DMA Stream、DMAMUX、NVIC、任务优先级、栈和缓冲预算以 [07 实时与硬件资源规范](spec/07_实时调度与板级硬件资源设计.md) 为准；采样时间、PPS 和延迟融合以 [05 传感器与导航规范](spec/05_传感器采集时间基准与GNSS独立运行.md) 为准。

## 4. 源码导航

| 路径 | 内容 |
|---|---|
| **applications/** | 固件入口、运行时初始化、任务管理和跨任务数据 |
| **applications/tasks/** | sensor、mission、mpc、actuator、communication、supervisor、logger、flash 等任务 |
| **board/** | STM32H723 BSP、CubeMX、时钟、引脚、DMA、IRQ、链接脚本和板级资源 |
| **sensor_device/** | IMU、GNSS、Baro、Mag、DShot、存储和时间设备驱动 |
| **middleware/contracts/** | 公共 Port、Message、Product Contract、数据结构和 ABI |
| **middleware/communication/**、**middleware/protocol/** | M1 通信链路、MAVLink 和 GNSS 协议适配 |
| **middleware/sensor/** | M2 样本接入、归一化、校准、滤波和源健康 |
| **middleware/model/ins/** | M3 EstimatorPort 与 KF-GINS_QUAD |
| **middleware/model/fms/** | M4 FMS、任务状态、权限与安全策略 |
| **middleware/guidance/** | M5 参考生成、路径/轨迹规划与可行性检查 |
| **middleware/model/control/** | M6 NMPC、SO(3)、ADRC+Rate PID 和 X4 控制分配 |
| **middleware/actuator/** | M7 输出守卫与执行器设备适配 |
| **middleware/model/plant/** | Host/SIL/HIL PlantSimulationPort，不进入 H723 实机路径 |
| **rt-thread/**、**libraries/** | RT-Thread 内核、组件和 HAL/CMSIS 依赖 |
| **config/** | 车辆模型、传感器安装、导航/控制整定和标定配置 |
| **spec/**、**doc/**、**figures/** | 系统规范、硬件/验证资料和项目图片 |

日常工程调参文件：

- **vehicle_model.yaml：** 质量、惯量和执行器相关车辆模型。
- **sensor_alignment.yaml：** 传感器安装方向、杆臂和时间外参。
- **estimator_tuning.yaml：** 导航噪声、滤波器和观测参数。
- **controller_tuning.yaml：** MPC 权重、内环增益和控制约束。
- **calibration.yaml：** 标定配置入口；原始标定证据保存在 doc/calibration/。

## 5. 构建与验证

### 5.1 构建入口

工程使用根目录 Kconfig、.config、rtconfig.h 和 rtconfig.py 管理配置，默认工具链为 GNU Arm GCC，目标 Cortex-M7 hard-float。RTT_EXEC_PATH 可覆盖工具链目录，RTT_BUILD=debug 可选择调试构建。

首次构建先按仓库锁定版本安装 RT-Thread 软件包，再执行编译：

```sh
python tools/bootstrap_rtt_packages.py
python tools/check_rtt_package_tree.py
scons -Q -j8
```

`build_support/rtt_package_lock.json` 固定 RT-Thread 5.3.0 所需的 CMSIS-Core、STM32H7 HAL 和 STM32H7 CMSIS 源码提交，并记录 STM32H723 startup 汇编文件的本地 EABI 属性补丁。Kconfig 中的 `latest` 是 Env 包索引的选择名。SCons 构建前核对 Git SHA、origin 和允许的补丁差异。HAL-SDK 源码按 RT-Thread Env 的共享 `libraries/` 布局安装，`packages/` 中保留生成的 SCons bridge。ARM 构建核对链接对象与最终 ELF 的枚举约定。公共契约枚举显式固定为 32 位，其布局由 `python tests/abi/abi_report.py` 验证。

Host CI 运行 Runtime 生命周期故障矩阵、NMPC/ADRC/FMS 反馈回归、M7 Guard、传感器时序和 MAVLink HIL 输入回归。当前配置未启用板载 UTest。

### 5.2 当前配置

- **已启用：** FLIGHT_RUNTIME_ENABLE、FLIGHT_BENCH_TUNING、FLIGHT_LOGGER_ENABLE、FLIGHT_NOR_LOG_ENABLE、INS_BACKEND_ENABLE、INS_REPLAY_ENABLE、SENSOR_PROCESSING_ENABLE、SENSOR_INTEGRITY_ENABLE、FMS_ENABLE、GUIDANCE_ENABLE、CONTROLLER_ENABLE。
- **未启用：** FLIGHT_SIM_LINK。

启用 H723 实机生命周期诊断命令时，可在 menuconfig 打开
`FLIGHT_RUNTIME_TARGET_VALIDATION`，或在构建前设置
`FLIGHT_RUNTIME_TARGET_VALIDATION=1`。烧录后在 MSH 执行
`flight_lifecycle_test 8`。命令只允许在 BENCH_INHIBIT 下运行，会使用
软件挂起的 EXTI0 中断检查 ISR 停止边界，并验证每轮线程清理回调确实由
RT-Thread idle 线程执行。测试前必须拆除螺旋桨。

### 5.3 当前验证状态

| 验证范围 | 当前结果 | 证据 |
|---|---|---|
| Runtime / Task Manager / Startup 与 Shutdown 故障矩阵 | PASS | [Runtime CI](https://github.com/hujunjie-hub/Flight/actions/runs/46287148014) |
| M7 Guard Host + ASan/UBSan | PASS | [M7 CI](https://github.com/hujunjie-hub/Flight/actions/runs/46287147921) |
| 完整 SCons / Cortex-M7 固件链接 | PASS | Cortex-M7 目标 ELF 与实际装载对象的 ARM EABI 检查通过 |
| NMPC、ADRC、M6 控制 Port 及 FMS 反馈 | PASS（Host） | `sh tests/control/run_host_tests.sh` |
| M3 数值回归及完整 SIL | PARTIAL | 已运行上游锁定数据集和 23,999 个历元的双引擎对照。整机 SIL/HIL 待验 |
| H723 实机资源 | PARTIAL | 四路真实传感器、组合导航、FMS/制导、NMPC、ADRC/PID、M7 抑制输出和 NOR 并发，已采集 CPU、堆和栈水位。控制闭环、超时与剩余硬件验收见 09 |
| 完整 HIL 与实机飞行 | PARTIAL | 本地 SIL 通过降落、返航和双航点任务。飞控本体 USB CDC 通过 150 s 单轴闭环，39,027 帧全部解析。多轴板级 HIL、DAPLink USART1 坏帧和飞行放行仍待验 |

当前飞行放行状态为 `FLIGHT_RELEASE_NOT_AUTHORIZED`。Host 测试通过不代表 ARM 完整构建、H723 硬件验收或实机飞行通过。

目标板资源、HIL、实机和发布门禁的唯一验收依据为 [09 需求验证与发布管理](spec/09_需求验证实施与发布管理.md)。

## 6. 设计规范

规范权威关系由 [00 工程基线](spec/00_工程基线与唯一权威规范.md) 管理。每类详细规则只在所属规范维护，README 不复制完整规范正文。

| 文档 | 负责内容 |
|---|---|
| [00 工程基线](spec/00_工程基线与唯一权威规范.md) | 产品基线、系统约束、规范归属和最新决议 |
| [01 总体架构](spec/01_系统总体架构与设计决议.md) | M1～M7 职责、系统数据流和产品边界 |
| [02 接口契约](spec/02_接口契约与公共数据规范.md) | 公共 Port、消息、时间、坐标、Epoch、TTL 和 ABI |
| [03 平台与驱动](spec/03_平台软件架构与驱动设计.md) | 源码组织、构建、RT-Thread、Device Framework 和驱动接入 |
| [04 飞控核心](spec/04_飞控核心模块与控制系统设计.md) | M2～M7 核心算法、制导、MPC、内环控制和执行器边界 |
| [05 传感器与导航](spec/05_传感器采集时间基准与GNSS独立运行.md) | 传感器采集、统一时间、GNSS/PPS 和 KF-GINS |
| [06 FMS 与安全](spec/06_FMS通信与系统安全设计.md) | 通信、权限、任务、Failsafe 和安全策略 |
| [07 实时与资源](spec/07_实时调度与板级硬件资源设计.md) | RTOS 调度、DMA、内存、引脚和资源预算 |
| [08 配置与参数](spec/08_产品配置插件与参数管理.md) | Product Profile、模型选择和参数管理 |
| [09 验收与发布](spec/09_需求验证实施与发布管理.md) | 分层验证、证据台账、发布门禁和飞行放行 |

实现入口： [应用层说明](applications/README.md) · [运行时集成](applications/runtime/README.md) · [Middleware 模块索引](middleware/README.md) · [模型层索引](middleware/model/README.md) · [板级外设接入](board/README.md) · [Timebase 说明](sensor_device/time_base/README.md)

硬件与仿真资料： [硬件清单](doc/Flight.xlsx) · [HIL 链路](doc/simulation/HIL_LINK.md) · [MAVSDK 接入](doc/simulation/MAVSDK.md) · [QGroundControl 验收](doc/simulation/QGC_ACCEPTANCE.md) · [参数与校准](doc/gcs/QGC_PARAMETERS_AND_CALIBRATION.md) · [标定资料](doc/calibration/README.md)

---

本 README 是项目入口和架构索引，不是第二份系统规范。产品事实以当前源码、配置和硬件证据为准；接口与设计规则以 spec/00～09 的权威归属为准；实机放行以 spec/09 的验收证据为准。

## 控制链验证

NMPC 求解器将当前参考的可行性、求解时限及身份版本反馈给 FMS。FMS 调整允许速度，再通过 Guidance 生成与新版包线匹配的参考。测试用 `sh tests/control/run_host_tests.sh` 验证跟踪、约束、过期状态、ADRC 补偿和反馈适配。物理台架使用 `FLIGHT_NMPC_LOAD_TEST=1` 可按 50 Hz 调度执行隔离的 NMPC 计算负载。物理许可和测试范围见 [详细控制设计](spec/04_飞控核心模块与控制系统设计.md)。
