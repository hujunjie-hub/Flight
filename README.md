# Flight｜QUAD_X4 飞控固件

Flight 是面向多旋翼自主飞行的嵌入式飞控工程。当前唯一实际产品基线为 **QUAD_X4 四旋翼，主控 STM32H723ZGT6，运行 RT-Thread 5.3.0**。工程采用 M1～M7 业务模块、公共接口契约和 RT-Thread 原生设备框架，将飞行决策、导航估计、制导、控制、执行器安全和硬件驱动分层管理。

> **当前固件状态：台架集成（BENCH_INHIBIT），禁止实机电机输出。** 当前 H723 固件使用临时/台架参数，ARM 不可用；`FLIGHT_RELEASE_NOT_AUTHORIZED`。代码存在、Host/SIL 测试通过或固件能够启动，都不代表已经完成实机飞行验证。

![Flight controller board](figures/board.png)

## 1. 产品基线与当前边界

| 项目 | 当前状态 |
|---|---|
| 产品 | `QUAD_X4`，通用 X 型四旋翼 |
| MCU | `STM32H723ZGT6`，单核 Cortex-M7，带 FPU / D-Cache |
| RTOS | RT-Thread `5.3.0` |
| 系统时基 | RT-Thread tick 1000 Hz；飞控测量时间使用 TIM2 本地单调时钟 |
| 工程构建 | SCons + GNU Arm Embedded；当前仓库构建入口存在缺失依赖，见[构建状态](#7-构建与配置) |
| 导航 | M3 可插拔 EstimatorPort；QUAD_X4 绑定 KF-GINS_QUAD，21 维核心加 1 维气压偏置扩展 |
| 控制 | 50 Hz LTI-MPC 外环；IMU 事件驱动的约 1 kHz 快环，包含 SO(3)、Rate PID 和 X4 控制分配 |
| GNSS | UM982 为必装器件；UART4 / DMA / PPS 固定接入 |
| 障碍物输入 | `NONE`；当前没有已接入并验收的机载障碍物传感器 |
| 磁力计辅助融合 | 当前 H723 运行配置关闭 MAG aiding；BMM350 采集驱动仍存在 |
| ESC 反馈 | 当前没有可用于闭环诊断的实测 RPM 反馈 |
| 执行器输出 | `BENCH_INHIBIT`；H723 物理电机输出保持禁止 |
| 飞行放行 | `FLIGHT_RELEASE_NOT_AUTHORIZED` |

当前版本的目标是先完成 H723 上的传感器、导航、任务管理、控制和安全链路集成，并通过 Host/SIL/HIL 逐层验证。尚未接入的传感器、未完成的实物参数辨识和未验证的控制性能，不作为当前产品能力宣传。

## 2. 系统架构

### 2.1 软件分层

Flight 采用**应用编排 → 飞控业务 → 项目平台服务 → RTOS 与设备驱动 → 板级硬件**的分层结构。上层表达飞行任务和控制逻辑，下层提供实时调度、公共服务和硬件访问；每层只通过约定接口使用下一层能力，不跨层访问私有实现。

```mermaid
flowchart TB
    APP["<b>01 · APPLICATION / 应用编排层</b><br/>固件入口与生命周期 · main.c / runtime<br/>任务管理 · task_manager<br/>实时任务 · comm / sensor / mission / mpc / actuator<br/>后台任务 · supervisor / logger / flash"]:::app

    BIZ["<b>02 · FLIGHT BUSINESS / 飞控业务层</b><br/><b>输入与状态</b> · M1 Communication · M2 Sensor Management · M3 INS<br/><b>任务与运动</b> · M4 FMS · M5 Guidance · M6 Control<br/><b>输出与保护</b> · M7 Actuator"]:::business

    SERVICES["<b>03 · PROJECT SERVICES / 项目平台服务层</b><br/>Time Service / Clock Sync · Parameter Store<br/>Health &amp; Sensor Integrity · Logging / Storage · Watchdog / Diagnostics"]:::services

    ADAPTER["<b>04 · RTOS ADAPTER / 实时系统适配层</b><br/>Task · Event · Semaphore · Mutex · Timer · ISR Notify<br/>隔离 RT-Thread API，向应用和服务提供统一的实时操作接口"]:::adapter

    KERNEL["<b>05 · RT-THREAD KERNEL &amp; DEVICE FRAMEWORK</b><br/>RT-Thread v5.3.0 · Scheduler · IPC · Timer<br/>I/O Device · Serial · SPI · I2C · PWM · MTD · MMC"]:::kernel

    DRIVERS["<b>06 · PROJECT DRIVERS / 器件驱动层</b><br/>传感器 · ADIS16505 / UM982 / BMP585 / BMM350<br/>通信与执行器 · ELRS / Data Radio / DShot<br/>时间与存储 · TIM2 Timebase / W25Q64 / SDMMC<br/>基于 RT-Thread Device 与 STM32 HAL 实现"]:::drivers

    BSP["<b>07 · BSP &amp; BOARD BINDING / 板级适配层</b><br/>Startup · Clock · MPU · Linker · Pinmux<br/>DMA · IRQ · Timer · Bus / Device Resource Ownership"]:::bsp

    HARDWARE["<b>08 · PHYSICAL HARDWARE / 物理硬件层</b><br/>STM32H723ZGT6 · IMU / GNSS / Barometer / Magnetometer<br/>RC / Telemetry · ESC / Motors · NOR Flash / microSD"]:::hardware

    APP -->|"调用业务接口"| BIZ
    BIZ -->|"使用公共服务"| SERVICES
    SERVICES -->|"实时能力适配"| ADAPTER
    ADAPTER -->|"内核与设备 API"| KERNEL
    KERNEL -->|"设备访问框架"| DRIVERS
    DRIVERS -->|"板级资源绑定"| BSP
    BSP -->|"连接与外设映射"| HARDWARE

    classDef app fill:#EAF2FF,stroke:#527DB5,color:#183153,stroke-width:1.6px;
    classDef business fill:#E8F4F1,stroke:#3D8B78,color:#174B40,stroke-width:1.6px;
    classDef services fill:#F1ECFA,stroke:#8068AE,color:#3E315D,stroke-width:1.6px;
    classDef adapter fill:#EEF2F6,stroke:#718096,color:#263445,stroke-width:1.4px;
    classDef kernel fill:#E9EEF3,stroke:#64748B,color:#263445,stroke-width:1.4px;
    classDef drivers fill:#FFF3E2,stroke:#C18A3B,color:#65451C,stroke-width:1.6px;
    classDef bsp fill:#F1F3F5,stroke:#7B8794,color:#374151,stroke-width:1.4px;
    classDef hardware fill:#E7EAEE,stroke:#596579,color:#263445,stroke-width:1.6px;
    linkStyle default stroke:#7C8998,stroke-width:1.5px;
```

**这张图表达的是依赖层次，不是任务执行时序，也不是 M1～M7 的串行调用链。** 各层的边界如下：

| 层次 | 核心职责 | 主要代码位置 |
|---|---|---|
| 应用编排层 | 启动、生命周期、任务创建、跨任务数据协调 | `applications/` |
| 飞控业务层 | 通信、传感器语义、导航、任务决策、制导、控制和输出守卫 | `middleware/` |
| 项目平台服务层 | 时间、参数、健康、诊断、日志、存储和看门狗等横向能力 | `middleware/`、`sensor_device/`、`applications/tasks/` |
| RTOS 适配层 | 将任务、事件、同步和定时能力封装为统一接口 | RTOS Adapter / 应用适配代码 |
| 内核与设备框架层 | 线程调度、IPC、定时器和 RT-Thread 原生设备模型 | `rt-thread/`、`libraries/HAL_Drivers/` |
| 器件驱动层 | 器件寄存器、总线事务、DMA 采集和输出波形 | `sensor_device/` |
| 板级适配层 | 芯片启动、时钟、引脚、DMA、IRQ 和外设资源唯一绑定 | `board/` |
| 物理硬件层 | MCU、传感器、通信设备、ESC、电机和存储器 | QUAD_X4 板卡 |

**应用任务与业务模块不是一一对应关系。** 当前主要调度关系是：

| 应用任务 | 主要承载的业务 |
|---|---|
| `task_comm` | M1 通信接入，并调度 RC、数传、地面站及慢速传感器输入 |
| `task_sensor` | M2 样本处理、M3 导航更新，以及 M6 高频控制快环 |
| `task_mission` | M4 FMS 决策与 M5 Guidance 更新 |
| `task_mpc` | M6 MPC 外环独立求解 |
| `task_actuator` | M7 输出守卫、执行器提交与回执处理 |
| `supervisor / logger / flash` | 系统健康监控、日志和存储后台工作 |

**横向公共契约：** `middleware/contracts/` 定义公共 Port、Message、Product Contract 和数据 ABI，约束应用层、M1～M7 与平台服务之间的数据语义，包括来源、坐标系、时间戳、Epoch 和 TTL。它是跨层接口约束，不是一个额外的业务模块或运行时任务。

**仿真边界：** `middleware/model/plant/` 中的 PlantSimulationPort 与 FMT-SIM 只用于 Host / SIL / HIL 构建。真实 H723 固件使用板载传感器、M3 导航和 M6 控制链路，不把仿真 Plant 接入实机飞行路径。

### 2.2 七大业务模块

| 模块 | 负责什么 | 不负责什么 | 当前 QUAD_X4 落地情况 |
|---|---|---|---|
| **M1 Communication** | RC、地面站、数传和 Companion 接入；协议解析、来源/序号/时效检查；形成操作输入、请求和链路状态 | 不决定飞行模式、操作权限或返航动作 | MAVLink 链路和 ELRS/CRSF 帧解析代码已存在；实际接收机输出格式、帧率和链路质量仍需实物确认 |
| **M2 Sensor Management** | 消费驱动样本；解码、单位/坐标转换、安装外参、校准、滤波、时间修正和样本质量评估 | 不拥有 SPI/I2C/UART/DMA 驱动，不执行组合导航 | 已接入 ADIS16505-2、UM982、BMP585、BMM350 的采集处理路径；各源的实际时间质量和标定状态仍需按硬件证据确认 |
| **M3 INS / Estimator** | IMU 惯导传播、异步观测融合、观测门控、延迟观测回放；发布导航快照、能力和估计器健康 | 不推进任务、不选择飞行模式、不执行路径规划或电机控制 | QUAD_X4 绑定 KF-GINS_QUAD；包含 GNSS 位置/速度、气压观测接口和 22 维状态扩展。当前 MAG aiding 关闭 |
| **M4 FMS / Vehicle Management** | 任务生命周期、飞行阶段、模式、Authority、Home、Geofence、PreArm、Failsafe 和执行器许可 | 不运行 INS、不做路径搜索、不执行 MPC/PID | QUAD_X4 FMS、操作权限仲裁、任务状态、Permit 和安全策略代码已接入运行时；实机场景验收未完成 |
| **M5 Guidance** | 消费 M4 授权任务；生成手动/自动运动参考、航点轨迹和可行性结果；检查速度、加速度、跃度、倾角、推力及地理约束 | 不推进 MissionStatus、不签发 Permit、不直接输出电机需求 | 轨迹生成、参考验证和路径规划代码存在；当前产品障碍物源为 `NONE`，不具备已验收的动态避障能力 |
| **M6 Control** | MPC 外环、SO(3) 姿态控制、角速度 Rate PID、X4 推力分配和控制健康评估 | 不决定任务/模式，不访问电机寄存器 | 50 Hz OSQP/LTI-MPC worker 与快环分离；快环不等待 MPC。实际机体参数、WCET 和闭环性能仍待验证 |
| **M7 Actuator** | 复核 Permit、Demand、Epoch、TTL；执行物理限幅、变化率限制、通道映射和 DShot 命令准备 | 不做控制分配，不直接操作 TIM/DMA 寄存器 | M7 守卫与 DShot 设备适配代码存在；当前 H723 `BENCH_INHIBIT` 禁止物理输出 |

### 2.3 模块之间如何协作

```mermaid
flowchart LR
  RC["RC / GCS / Companion"] --> M1["M1 通信入口"]
  SENS["传感器"] --> DEV["RT-Thread Device / DMA / Timebase"]
  DEV --> M2["M2 样本处理"]
  M2 --> M3["M3 INS"]
  M1 -->|"OperationRequest / OperatorInput / LinkStatus"| M4["M4 FMS"]
  M3 -->|"NavigationSnapshot / Capability"| M4
  M3 -->|"NavigationSnapshot"| M6["M6 Control"]
  M4 -->|"Authorized Mission / Directive"| M5["M5 Guidance"]
  M5 -->|"MotionReference"| M6
  M4 -->|"ActuationPermit / SafetyEnvelope"| M7["M7 Actuator Guard"]
  M6 -->|"ActuatorDemand"| M7
  M7 --> DSHOT["DShot Device Driver"]
  DSHOT --> ESC["ESC / Motors"]
  M7 -->|"ActuatorStatus / CommitReceipt"| M4
  M7 -->|"ActuatorStatus / CommitReceipt"| M6
  HEALTH["HEALTH / Sensor Integrity"] -. "质量与故障证据" .-> M4
  M2 -. "样本质量" .-> HEALTH
  M3 -. "观测一致性 / 导航健康" .-> HEALTH
  M6 -. "控制健康" .-> HEALTH
  M7 -. "执行器健康" .-> HEALTH
```

关键决策顺序：

1. **输入接入：** M1 接收 RC/GCS/Companion 数据，检查来源、序号、时效和协议完整性，只输出原始操作意图或操作请求。
2. **状态估计：** 驱动层采集硬件数据，M2 形成标准化测量，M3 维护导航状态并发布 `NavigationSnapshot` 与 `NavigationCapability`。
3. **飞行决策：** M4 综合操作输入、导航能力、控制/执行器能力、能源和环境证据，决定任务、模式、Authority、Failsafe 和安全包线。
4. **运动规划：** M5 只消费 M4 授权的任务和操作输入，生成 `MotionReference`，并发布轨迹可行性。
5. **控制计算：** M6 使用导航状态、运动参考和安全包线计算物理语义的 `ActuatorDemand`。
6. **输出保护：** M7 独立核对 M4 的 `ActuationPermit` 与 M6 的 `ActuatorDemand`，再通过平台设备驱动提交输出。
7. **反馈闭环：** M7 将状态和提交回执反馈给 M4/M6；各模块发布健康证据，M4 根据车辆阶段作操作级响应。

### 2.4 飞行控制闭环

```mermaid
flowchart TB
  REF["M5 MotionReference\n位置 / 速度 / 加速度 / yaw"] --> MPC["M6 外环：LTI-MPC\n50 Hz / 20 ms"]
  NAV["M3 NavigationSnapshot\nState Time / NED 状态"] --> FAST["M6 快环\nSO(3) 姿态 + Rate PID"]
  MPC --> CHECK["参考与控制量复核\n加速度 / jerk / 倾角 / 推力"]
  CHECK --> FAST
  FAST --> ALLOC["X4 Control Allocation\n四路物理推力 N"]
  ALLOC --> DEMAND["ActuatorDemand"]
  DEMAND --> GUARD["M7 Permit / TTL / Epoch\n限幅与变化率守卫"]
  PERMIT["M4 ActuationPermit"] --> GUARD
  GUARD --> DRIVER["DShot Device Driver"]
  DRIVER --> ESC["ESC / Motor / Airframe"]
  ESC -. "状态 / 输出回执" .-> M7FB["M7 ActuatorStatus / Receipt"]
  M7FB --> FAST
  M7FB --> M4FB["M4 FMS 重新评估"]
```

- `task_sensor` 在 IMU 发布事件或 1 ms 超时后执行导航更新和 `controller_update()` 快环；实际执行频率受有效 IMU 样本和调度影响，1 kHz 是当前设计/调度基线，不是已通过目标板时序验收的结论。
- `task_mpc` 独立以 20 ms 周期运行，即 50 Hz。MPC 结果通过快照交给快环；快环不等待求解器。MPC 结果无效或过期时使用受限 PD 回退，不无限续用旧解。
- 手动 RATE、ATTITUDE 和 ALT_HOLD 分支复用姿态/角速度控制及分配器；ALT_HOLD 不强制进入完整 XYZ 位置 MPC。
- DShot 的 bit rate 与帧刷新率不是同一个概念。当前默认配置为 DShot300；输出守卫的最小帧间隔为 2.5 ms（最多 400 Hz），但 H723 当前输出策略仍为 `BENCH_INHIBIT`。

### 2.5 健康管理与模块所有权

`HEALTH & DIAGNOSTICS` 是横向基础服务，不是第八个业务模块。故障证据必须区分：

| 证据类型 | 主要责任方 | 说明 |
|---|---|---|
| Device Health | Driver / BSP，M2 汇总 | 自检、总线错误、设备离线、复位 |
| Sample Quality | M2 | CRC、序号、饱和、冻结、量程、时间戳和校准质量 |
| Measurement Consistency | M3 | Innovation、NIS、残差及跨源一致性；单次创新超限不等于设备损坏 |
| Sensor Source Integrity | Sensor Integrity Manager | 传感器源级隔离、观察期和恢复策略 |
| Navigation Capability | M3 | 姿态、航向、位置、速度等能力及不确定度 |
| Control / Actuator Health | M6 / M7 | 控制跟踪、饱和、输出限制、驱动和回执状态 |
| Operational Response | M4 | 根据车辆阶段和可用能力决定保持、返航、降落或其他安全动作 |

FMS、INS、CONTROL、PLANT 的概念对应关系：

- **INS = M3**：导航估计器插件；QUAD_X4 首版绑定 KF-GINS_QUAD。
- **FMS = M4**：任务、模式、权限和飞行安全决策的唯一所有者。
- **CONTROL = M6**：MPC、SO(3)、Rate PID 和控制分配。
- **PLANT = 真实物理机体、ESC、电机、桨叶和动力学**；PlantSimulationPort 只用于 Host/SIL/HIL。
- **PLATFORM 不等于 PLANT**：PLATFORM 是 RTOS、BSP、设备驱动、时间和存储服务；M7 也不等于 PLANT。

## 3. 当前产品实现范围

| 能力 | 当前代码/配置状态 | 不能据此宣称 |
|---|---|---|
| IMU 惯导传播 | KF-GINS_QUAD 与 IMU 样本链路已集成；目标 1 kHz | 不能宣称目标板 WCET、长期漂移和姿态精度已验收 |
| GNSS 定位/速度 | UM982 串口驱动、Unicore ASCII BESTNAV/RECTIME 解析和 PPS 时间映射代码存在；请求配置为 BESTNAVA 10 Hz、RECTIMEA 1 Hz | 不能把代码存在等同于接收机端口、配置回读、Fix、PVT 延迟和实机融合验收通过 |
| 气压高度 | BMP585 驱动配置 100.2 Hz，M2 样本处理和 M3 辅助观测路径存在 | 不能把 100.2 Hz 原始 ODR 等同于 M3 以相同频率融合 |
| 磁航向辅助 | BMM350 驱动配置 100 Hz，采集与质量处理代码存在 | 当前 H723 运行配置明确关闭 MAG aiding，不能宣称磁航向已参与飞控融合 |
| 手动 / 姿态控制 | RATE、ATTITUDE、ALT_HOLD 控制分支存在 | 接收机实际协议、通道映射、飞手接管和实机操纵安全尚未验收 |
| 位置 / 高度 / 航迹控制 | M4、M5、M6 对应软件路径存在 | 算法实现不等于整机闭环性能和飞行能力通过 |
| 自动返航 | FMS 具备任务与安全决策框架 | Home、能源、围栏、导航能力和降落策略尚未完成实机验证 |
| 在线动态避障 | M5 有路径/轨迹规划相关实现 | 当前障碍物输入为 `NONE`，没有已接入的动态障碍物感知硬件 |
| 电机输出 | M7 守卫与 DShot 驱动代码存在 | H723 `BENCH_INHIBIT` 禁止物理电机输出；没有实机 ESC 推力响应证据 |

## 4. 板级硬件与接口

### 4.1 频率口径

阅读硬件频率表时必须区分以下四个量：

1. **ODR / Sensor Rate：** 传感器内部产生新测量的频率。
2. **采集/读取频率：** DRDY、DMA 或软件轮询触发驱动读取的频率。轮询频率高于 ODR，不会让传感器产生更多新样本。
3. **融合接纳频率：** M3 真正接纳并参与滤波更新的观测频率。受质量门控、时间有效性和计算预算约束。
4. **任务调度频率：** RTOS 任务被唤醒或轮询的频率，不等同于传感器 ODR 或有效测量频率。

表中标为“基线/目标”的频率来自当前规范或驱动配置，不代表已经通过逻辑分析仪、示波器或目标板长时间采样验收。

### 4.2 传感器与通信接口

| 设备 | 总线 / 引脚 / DMA | 器件输出频率（ODR） | 驱动采集与软件调度 | M2 / M3 使用方式与当前状态 |
|---|---|---:|---|---|
| **ADIS16505-2 IMU** | SPI1；CS PC4、RESET PC5；DRDY PA3 / TIM2_CH4；DMA1 Stream0 RX、Stream1 TX | **1 kHz 基线，1 ms** | DRDY 硬件捕获后启动 SPI DMA；`task_sensor` 由 IMU 事件或 1 ms 超时唤醒；SPI 驱动 `max_hz=1 MHz` | M3 每个有效 IMU 样本执行传播。sample time 必须由 DRDY capture time 减去已标定 pipeline/group delay 得到，不能用 DMA 完成时间代替 |
| **UM982 GNSS** | UART4；MCU RX PA1、TX PA0；DMA1 Stream2 circular RX；PPS PA2 / TIM2_CH3 | BESTNAVA 请求 **10 Hz，100 ms**；RECTIMEA 请求 **1 Hz，1 s** | UART4 配置 460800 baud；`task_comm` 每 4 ms 轮询接收队列，单次有界读取最多 1024 B | `sensor_gnss.c` 包含 Unicore ASCII BESTNAV/RECTIME 解析与 PPS 时间映射。当前请求轮换 COM1/COM2/COM3，实际接收机输出端口、配置回读和实物数据验收仍待完成 |
| **BMP585 气压计** | I2C4；SCL/SDA PB6/PB9；DRDY PE1 / EXTI1 | **100.2 Hz，约 9.98 ms** | 驱动配置压力 OSR 8x、温度 OSR 1x，并读回 ODR/配置；`baro_poll` 每 2 ms 轮询一次（500 Hz） | 轮询周期不是 ODR。M3 生产路径对 BARO 辅助观测设置 30 ms 最小接纳间隔，即最多约 33.3 Hz；未接纳样本仍可用于采集诊断/标定统计 |
| **BMM350 磁力计** | I2C1；SCL/SDA PB8/PB7；DRDY PB5 / EXTI | **100 Hz，10 ms** | 驱动配置 100 Hz、平均 2 次并读回关键配置；`mag_poll` 每 2 ms 轮询一次（500 Hz） | 当前 H723 runtime 显式清除 `PRODUCT_AIDING_MAG`，因此磁力计不参与当前运行配置的 M3 融合 |
| **ELRS RC 接收机** | USART3；RX PD9；DMA1 Stream6 circular | 接收机实际帧率未确认 | 串口 115200 baud；`task_comm` 每 4 ms 读取/解析 | 当前解析器识别 CRSF `RC_CHANNELS_PACKED` 和 `LINK_STATISTICS` 帧类型；实际接收机输出格式、帧率、通道映射和 failsafe 字段需对实物核验 |
| **地面站 / 数传** | USART2；RX PD6、TX PD5；DMA1 Stream5 RX、Stream7 TX | 不适用（通信链路） | MAVLink 2，115200 baud；通信任务 4 ms 周期（250 Hz 轮询） | 4 ms 是软件收发轮询周期，不是地面站消息发布频率 |
| **Companion（可选）** | USART1；RX PA10、TX PA9；DMA1 Stream3/4 | 不适用（通信链路） | 设计配置 115200 baud | 与 Debug/FinSH 互斥；属于可选接入，不应描述为当前默认已启用的机载计算链路 |
| **PMU / 电流监测** | I2C2；PB10/PB11；DMA2 Stream0/1 | **未知** | 当前设备适配只提供有界寄存器读取 | 器件具体型号、寄存器定义、量纲换算、ODR 和校准未确认；不得将未验证读数当作电池/能源安全证据 |

### 4.3 执行器、存储与时间基准

| 设备 / 服务 | 接口与配置 | 频率 / 运行方式 | 当前状态 |
|---|---|---|---|
| DShot 执行器 | TIM1 + DMA2 Stream2；四路 CCR 共享 DMA burst | 默认 DShot300（300 kbit/s）；DShot600 为候选配置。帧最小间隔 2.5 ms，即最多 400 Hz | 驱动与 M7 守卫代码存在；H723 `BENCH_INHIBIT` 不提交物理电机输出。波形、ESC 响应和推力映射仍需实测 |
| TIM2 Timebase | 32 位自由运行计数器；CH4 捕获 IMU DRDY，CH3 捕获 GNSS PPS，CH1/CH2 用于执行器比较事件 | 单调时间连续运行；PPS 用于外部时间映射/频率驯服 | GNSS/PPS 丢失不停止本地时钟和 IMU 采集；UTC 有效性与本地 monotonic 有效性分开管理 |
| W25Q64JV NOR | OCTOSPI1；RT-Thread MTD `nor0` | 低频关键事件记录 | 事件日志路径存在；掉电一致性和擦写寿命仍需目标板验证 |
| microSD / microTF | SDMMC1，4-bit；RT-Thread MMC/SD | logger 任务 50 ms 周期写入状态/事件，按缓冲策略刷盘 | 文件系统、DMA/cache 一致性和掉电行为仍需目标卡验证 |
| IWDG | RT-Thread `wdt` 设备 | 由 supervisor 在任务心跳审计通过后喂狗 | 任一关键 owner 心跳超时会抑制执行器并停止正常喂狗 |

### 4.4 时间戳规则

- **IMU：** TIM2_CH4 捕获 DRDY 边沿；SPI DMA complete、SPI EOT 和任务读取时刻都是处理时间，不是测量时刻。M2 必须应用经验证的 ADIS 内部滤波/流水线延迟。
- **GNSS：** TIM2_CH3 捕获 PPS；UM982 RECTIME 与 PPS 配对建立 GNSS 时间到 FCU monotonic 的映射。PPS 丢失进入 holdover/本地时间状态，不重置或跳变已发布的 monotonic 时间。
- **气压计/磁力计：** 使用 DRDY/EXTI 捕获时刻作为样本时间依据；软件轮询和 I2C 读取完成时刻只用于计算读取延迟。
- **跨模块数据：** 公共消息携带 `boot_id`、`time_epoch`、`timestamp_sample_us`、发布时刻、有效期、来源和坐标系。跨 epoch 不得直接比较时间；过期、未来、来源不匹配或时间质量不足的数据必须拒绝或降级。

## 5. RTOS 任务与运行节拍

当前应用由 `applications/main.c` 启动，`runtime_start()` 初始化模块与共享运行数据，再由任务管理器创建静态线程。RT-Thread 线程优先级数值越小，优先级越高。下表是**当前代码中的实际线程配置**，不是 spec/07 中的逻辑预算表，也不是 WCET/RTA 验收结果。

| 线程 | 优先级 | 静态栈 | 唤醒周期 / 触发 | 主要工作 |
|---|---:|---:|---|---|
| `actuator` | 6 | 2048 B | 1 ms | M7 输出守卫、帧边界检查、异步 DMA 完成轮询和回执发布 |
| `sensor` | 7 | 8192 B | IMU 事件或 1 ms 超时 | M2 样本接入、M3 导航更新、传感器健康处理和 M6 快环 |
| `baro_poll` | 10 | 3072 B | 2 ms | BMP585 低速传感器读取 |
| `mag_poll` | 10 | 3072 B | 2 ms | BMM350 低速传感器读取 |
| `mission` | 12 | 8192 B | 规划事件或 20 ms 超时 | M4 FMS 决策、Permit 更新、M5 Guidance 和运行快照发布 |
| `mpc` | 13 | 8192 B | 20 ms（50 Hz） | 独立 MPC 外环求解 |
| `sim` | 17 | 4096 B | 1 ms；仅 `FLIGHT_SIM_LINK` 启用时 | 板载 HIL 串口数据接入；当前 `.config` 未启用 |
| `telemetry` | 18 | 4096 B | 4 ms（250 Hz） | RC、数传、地面站和 GNSS 数据收发/解析 |
| `supervisor` | 20 | 2048 B | 100 ms（10 Hz） | 任务心跳审计和 IWDG 管理 |
| `logger` | 24 | 4096 B | 50 ms（20 Hz） | SD 飞行状态与事件记录；按配置启用 |
| `flash` | 25 | 2048 B | 50 ms 事件队列轮询；错误时退避 | W25Q64 关键事件日志；按配置启用 |

补充说明：

- `baro_poll` / `mag_poll` 的 2 ms 是软件读取周期，不代表 BMP585/BMM350 的器件 ODR 为 500 Hz。
- `mission` 由规划事件提前唤醒，20 ms 是最大等待超时，不应理解为严格相位锁定的 50 Hz 固定任务。
- `sensor` 任务以有效 IMU 事件为主；1 ms 超时是调度保护，不允许用任务唤醒间隔伪造 IMU `dt`。
- logger/flash 为低优先级后台工作，不得阻塞导航、控制和执行器安全任务。

## 6. 仓库目录

```text
.
├── applications/       # 固件入口、运行时、任务管理和跨任务数据
├── board/              # STM32H723 BSP、CubeMX、时钟/引脚/DMA/IRQ、链接脚本
├── config/              # 车辆模型、传感器安装、导航/控制/标定配置
├── doc/                 # 硬件清单、芯片资料、标定、HIL 与地面站资料
├── figures/             # 板卡与硬件图片
├── libraries/           # RT-Thread HAL_Drivers、CMSIS 等依赖
├── middleware/          # M1～M7、公共契约、协议、导航/控制模型
├── rt-thread/           # RT-Thread 内核与组件源码
├── sensor_device/       # IMU/GNSS/Baro/Mag/DShot/存储/时间设备驱动
├── spec/                # 00～09 系统设计与验收规范
├── .config              # 当前 Kconfig 配置
├── Kconfig              # 工程配置入口
├── SConstruct           # SCons 构建入口
├── SConscript           # 顶层源码收集
├── rtconfig.h           # 当前 RT-Thread 配置头
└── rtconfig.py          # 工具链与编译参数
```

常用源码位置：

| 目录 | 内容 |
|---|---|
| `applications/tasks/` | `task_sensor`、`task_mission`、`task_mpc`、`task_actuator`、通信、supervisor、logger 和 flash 任务 |
| `applications/runtime/` | 运行时初始化、产品配置、共享数据和安全输出策略 |
| `middleware/contracts/` | 公共 Port、消息、数据结构和接口契约 |
| `middleware/communication/`、`middleware/protocol/` | M1 通信链路、MAVLink 和 GNSS 协议适配 |
| `middleware/sensor/` | M2 样本采集适配、归一化、校准、滤波和源健康 |
| `middleware/model/ins/` | M3 EstimatorPort 与 KF-GINS_QUAD |
| `middleware/model/fms/` | M4 公共接口、QUAD_X4 FMS、安全与任务状态 |
| `middleware/guidance/` | M5 参考生成、轨迹与可行性检查 |
| `middleware/model/control/` | M6 MPC、SO(3)、Rate PID、X4 控制分配 |
| `middleware/actuator/` | M7 执行器设备适配与输出守卫 |
| `middleware/model/plant/` | Host/SIL PlantSimulationPort；不进入 H723 固件 |
| `sensor_device/` | 具体芯片和外设驱动 |
| `board/` | 板级资源、CubeMX 工程、设备注册和硬件诊断 |

工程师日常需要辨识/调整的参数集中在 `config/`：

- `vehicle_model.yaml`：质量、惯量、推力/执行器相关车辆模型。
- `sensor_alignment.yaml`：传感器安装方向、杆臂和时间外参。
- `estimator_tuning.yaml`：导航噪声、滤波器和观测参数。
- `controller_tuning.yaml`：MPC 权重、内环增益和控制约束。
- `calibration.yaml`：标定配置入口；原始标定证据保存在 `doc/calibration/`。

## 7. 构建与配置

工程使用根目录 `Kconfig`、`.config` 和 `rtconfig.h` 管理构建选项；`rtconfig.py` 默认使用 GNU Arm GCC，目标为 Cortex-M7 hard-float。可通过 `RTT_EXEC_PATH` 指定工具链目录，通过 `RTT_BUILD=debug` 选择调试构建。

预期构建命令：

```bash
scons -Q -j8
```

**当前仓库快照尚不能据此宣称 clean build 成功。** 当前 `main` 存在以下构建接入不一致：

1. `SConstruct` 导入 `tools.check_rtt_package_tree`，但仓库当前没有顶层 `tools/` 目录及该模块。
2. 顶层 `SConscript` 无条件引用 `packages/SConscript`，但当前仓库没有顶层 `packages/` 目录。
3. 当前 `.config` 启用 `FLIGHT_TARGET_UTEST`，顶层 `SConscript` 因此引用 `tests/target/SConscript`；当前仓库没有 `tests/` 目录。
4. `.github/workflows/` 中仍有工作流调用已不存在的测试脚本；最近的 Actions 记录包含因脚本路径缺失导致的失败。

在这些依赖恢复或构建入口完成一致性调整前，README 只给出预期构建命令，不把它描述为当前可复现的成功构建。

当前 `.config` 的主要功能开关包括：

- 已启用：`FLIGHT_RUNTIME_ENABLE`、`FLIGHT_BENCH_TUNING`、`FLIGHT_LOGGER_ENABLE`、`FLIGHT_NOR_LOG_ENABLE`、`INS_BACKEND_ENABLE`、`INS_REPLAY_ENABLE`、`SENSOR_PROCESSING_ENABLE`、`SENSOR_INTEGRITY_ENABLE`、`FMS_ENABLE`、`GUIDANCE_ENABLE`、`CONTROLLER_ENABLE`。
- 当前未启用：`FLIGHT_SIM_LINK`。
- 当前启用但缺少仓库测试目录支撑：`FLIGHT_TARGET_UTEST`。

## 8. 验证状态与已知差异

README 必须区分源码实现、配置目标、Host/SIL 结果、ARM 交叉编译和 H723 实测。它们不能互相替代。

| 验证项 | 当前判断 |
|---|---|
| 软件模块与运行时集成 | 代码已存在；需结合可复现构建和当前分支测试重新确认 |
| Host / SIL | 仓库当前缺少顶层 `tests/`，原工作流引用的测试入口不完整；不能把历史结果直接当作当前分支通过 |
| Cortex-M7 编译 | 当前 SCons 构建入口有缺失依赖；尚不能声明当前分支完整 ARM 构建通过 |
| 目标板调度 / WCET / RTA | 需要 H723 实测，当前任务周期和预算表不等于 WCET 证据 |
| DMA / D-Cache / SRAM / 栈水位 | 需要目标链接映射、运行时水位和压力测试证据 |
| GNSS / PPS / IMU 时间链 | 软件路径存在；接收机配置、端口、延迟和目标板长时间运行需验收 |
| DShot / ESC | 软件守卫与设备驱动存在；真实波形、ESC 响应和推力标定未完成 |
| HIL / 实机闭环 | 仍需按 09 号规范完成；没有实机飞行放行证据 |

### 当前需要继续统一的工程差异

1. **ADIS 频率注释不一致：** spec/05 与产品基线给出 1 kHz ODR；`sensor_device/imu/adis16505.c` 文件头仍有“100 Hz DMA burst”描述。必须统一注释与寄存器配置说明，并用 DRDY 计数/逻辑分析仪确认实物 ODR。
2. **M3 replay 预算不一致：** 当前 `task_sensor.c` 生产默认值为 800 µs / 5 ms；spec/07 的逻辑任务预算仍有 400 µs / 5 ms 的旧值。需要通过变更记录统一代码、规范和 RTA 预算，不能混用。
3. **GNSS 文档状态滞后：** 当前代码已有 Unicore ASCII parser，并处理 BESTNAV/RECTIME 与 PPS 映射；spec/05 中仍有“串口协议解析尚待完成”的旧描述。代码实现不等于接收机端口、命令回读和实物验收完成，规范应按这两个层次分别更新。
4. **构建与验证入口未同步：** `tools/`、`packages/`、`tests/` 已不在当前顶层树中，但 SCons 和 GitHub Actions 仍引用这些路径。应先恢复真实依赖或删除/改造失效入口，再重新建立当前分支验证证据。

因此，当前产品状态保持 **`BENCH_INHIBIT` / `FLIGHT_RELEASE_NOT_AUTHORIZED`**。在构建链恢复、CI 路径修复、目标资源及时序测量、传感器/执行器标定、HIL、无桨台架和受控实机验证完成之前，不得开放实机电机输出或标记为可飞行版本。

## 9. 设计与硬件资料

### 系统规范

| 文档 | 内容 |
|---|---|
| [00 工程基线](spec/00_工程基线与唯一权威规范.md) | 产品基线、系统约束与规范归属 |
| [01 总体架构](spec/01_系统总体架构与设计决议.md) | M1～M7 职责、数据流和产品边界 |
| [02 接口契约](spec/02_接口契约与公共数据规范.md) | 公共 Port、消息、时间、坐标、Epoch 和 TTL |
| [03 平台与驱动](spec/03_平台软件架构与驱动设计.md) | 软件分层、RT-Thread、Device Framework 和驱动接入 |
| [04 飞控核心](spec/04_飞控核心模块与控制系统设计.md) | 制导、MPC、内环控制和执行器安全边界 |
| [05 传感器与导航](spec/05_传感器采集时间基准与GNSS独立运行.md) | 传感器采集时间、GNSS/PPS 和 KF-GINS |
| [06 FMS 与安全](spec/06_FMS通信与系统安全设计.md) | 通信、权限、任务、Failsafe 和安全策略 |
| [07 实时与硬件资源](spec/07_实时调度与板级硬件资源设计.md) | RTOS 调度、DMA、内存、引脚和资源预算 |
| [08 配置与参数](spec/08_产品配置插件与参数管理.md) | Product Profile、模型选择和参数管理 |
| [09 验收与发布](spec/09_需求验证实施与发布管理.md) | 分层验证、发布门禁和飞行放行条件 |

### 实现与硬件资料

- [应用层说明](applications/README.md) · [运行时集成](applications/runtime/README.md)
- [Middleware 模块索引](middleware/README.md) · [模型层索引](middleware/model/README.md)
- [M3 INS 说明](middleware/model/ins/README.md) · [M6 Control 说明](middleware/model/control/README.md) · [Plant 仿真边界](middleware/model/plant/README.md)
- [板级外设接入](board/README.md) · [Timebase 说明](sensor_device/time_base/README.md)
- [硬件清单](doc/Flight.xlsx) · [ADIS16505 资料](doc/ADIS16505/adis16505.pdf) · [BMM350 资料](doc/BMM350/BMM350.pdf) · [BMP585 资料](doc/BMP585/bst-bmp585-ds003.pdf)
- [HIL 链路](doc/simulation/HIL_LINK.md) · [MAVSDK 接入](doc/simulation/MAVSDK.md) · [QGroundControl 验收](doc/simulation/QGC_ACCEPTANCE.md)
- [QGroundControl 定制构建](doc/gcs/QGC_CUSTOM_BUILD.md) · [参数与校准](doc/gcs/QGC_PARAMETERS_AND_CALIBRATION.md) · [标定资料](doc/calibration/README.md)

## 10. 开发约束

1. 跨模块通信使用公共契约和 Port；不得直接访问其他模块的私有状态或内部滤波器/控制器数据。
2. M4 是操作级决策与 Authority 的唯一所有者；M1 不得直接切换模式，M3 不得直接发出 RTL 命令，M5 不得推进任务状态。
3. 物理执行器输出只能经过 M7；不得绕过 Permit、Epoch、TTL、限幅和变化率守卫。
4. PlantTruth 和仿真传感器数据只用于 Host/SIL/HIL，不得进入 H723 实机 INS 或控制路径。
5. 未知、过期、无效或缺少质量证据的数据必须拒绝或降级；不得用零值、默认值或旧快照伪造有效状态。
6. 修改接口、Schema、Profile、板级 DMA/IRQ、任务周期、安全策略或控制参数时，必须同步评估消费者、更新对应规范并补充验证证据。
7. 文档中的设计目标、历史测试结果、当前分支测试、ARM 编译和 H723 实测必须分别标注。

---

本 README 只描述当前 `main` 分支能够从源码、配置和现有规范中确认的内容。对于代码、`.config`、硬件清单和 `spec/` 之间尚未统一的地方，明确标出差异，不以设计目标冒充实物事实。