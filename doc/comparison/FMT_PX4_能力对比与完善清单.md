# Flight 与 FMT-Firmware 1.2.0、PX4-Autopilot 能力对比与完善清单

> 对比日期：2026-12-04。本文回答一个问题：**以 Flight 现有的单机型、高保证四旋翼定位为基准，对标 FMT-Firmware 与 PX4，还缺哪些功能、哪些该补、哪些不该补。**
>
> 结论先行：Flight 在**控制/导航算法深度、安全授权机制、证据链**三项上已经不低于甚至领先两个参考系统；差距集中在**产品化与运维**（电源链、升级、参数持久化、日志下载、RC 协议）和**标准接口面**（MAVLink 消息/指令/围栏/Offboard），而不是飞控核心算法。参考系统大量能力属于机型广度与生态，按 Flight 当前定位不应照搬。

---

## 1. 对比口径

### 1.1 基线

| 项目 | 基线 | 说明 |
|---|---|---|
| Flight | 工作区 `D:\STM32Project\Flight`，HEAD `dbf5d267`（含未提交改动） | H723ZGT6 + RT-Thread 5.3.0，QUAD_X4，普通镜像 `BENCH_INHIBIT`，飞行未放行 |
| FMT-Firmware | `D:\STM32Project\FMT-Firmware-1.2.0\FMT-Firmware`，`v1.2.0-13-g5fce0437` | 代码内 `FMT_VERSION "v1.2.0"`；比 tag 多 13 个提交 |
| PX4-Autopilot | `D:\STM32Project\FMT-Firmware-1.2.0\PX4-Autopilot`，`main` @ `4f0bb11c`（2026-10-28） | 无 tag（CMake 回退 `v0.0.0`）；`mavlink`、`gps/devices`、`ulog_cpp`、`rl_tools`、`tflite_micro` 等子模块为空目录，相关计数标记为「未确认」 |

### 1.2 判级

- **●**：能力完整或深度对标，可直接支撑产品
- **◐**：有实现但覆盖面窄、未启用、仅台架/软件闭环，或缺少关键子项
- **○**：代码中不存在

---

## 2. 能力雷达

| 能力域 | Flight | FMT 1.2.0 | PX4 | 判据摘要 |
|---|:--:|:--:|:--:|---|
| 平台与运行时可靠性 | ● | ● | ● | Flight 有所有权/回滚/IWDG/ABI 锁；FMT 有链接段任务注册 + uMCN；PX4 有 uORB + task_watchdog |
| 机型与执行机构 | ○ | ◐ | ● | Flight 仅 QUAD_X4 + 4 路 DShot；FMT 5 类机型编译期选择；PX4 60+ 机型脚本 |
| 传感器与驱动广度 | ◐ | ● | ● | Flight 4 类核心传感器；FMT 含空速/光流/测距/UWB；PX4 37 款 IMU 等 |
| 导航与估计 | ● | ◐ | ● | Flight 22 维 KF-GINS + 延迟回放；FMT 默认互补滤波（EKF2 未被任何 target 选用）；PX4 EKF2 13 类量测源 |
| 控制与制导 | ● | ◐ | ● | Flight NMPC + SO(3) + ADRC；FMT PID 级联；PX4 模式全 + 控制分配器 + autotune |
| FMS / 飞行模式 / 安全 | ◐ | ◐ | ● | Flight 模式仅 9 个但授权链最深；FMT 7 模式、仅链路失效；PX4 31 nav_state + 38 项解锁检查 |
| 任务 / 围栏 / 规划 | ◐ | ◐ | ● | Flight 32 点、围栏编译期；FMT 8 点、无围栏；PX4 任务/围栏/rally/精度着陆齐全 |
| 通信 / MAVLink | ◐ | ● | ● | Flight 自定义子集 + 签名链路；FMT 有 FTP/日志下载/OBC；PX4 全量 |
| 参数 / 校准 / 持久化 | ◐ | ● | ● | Flight 127 项、重启丢失；FMT 238 项 XML 持久化；PX4 ~1700 项 + 元数据 |
| 日志与数据分析 | ◐ | ● | ● | Flight CSV 无下载；FMT mlog + LOG_* + 解析器；PX4 ULog + replay + Flight Review |
| 固件升级 / 引导 | ○ | ● | ● | Flight 无 bootloader；FMT 有 bootloader bin + uploader；PX4 有 bl 协议 + 安全启动 |
| 仿真 / 测试 / CI | ● | ◐ | ● | Flight Host/SIL/HIL + 3 条 CI；FMT 仅 2 个 utest 示例；PX4 159 个 gtest + mavsdk_tests |
| 载荷 / 任务设备 | ○ | ○ | ● | 仅 PX4 有相机/云台/投放/降落伞 |
| 生态（ROS2/CAN/OSD/RID） | ○ | ◐ | ● | FMT 代码在仓但 DroneCAN/XRCE/MSP 全部注释；PX4 已启用 |

**一句话读法**：Flight 不是「功能少」，而是「**产品面窄、集成面窄**」。中间五列（平台、导航、控制、仿真、测试）是 Flight 的强项；右侧产品化/生态列是主要差距。

---

## 3. 差距总览

| ID | 能力 | Flight 现状 | FMT | PX4 | 优先级 | 工作量 |
|---|---|---|---|---|---|---|
| GAP-01 | 电源/电池安全链 | 仅通用 I2C 寄存器读，无器件型号与换算；SYS_STATUS 电量填 `UINT16_MAX`；FMS 能量证据由 SIL 夹具写死 | `power_manage.c` + `battery.c`：分压/电流系数/电芯数/容量/内阻/SOC/SOH + 三级告警 | `battery_status` + `power_monitor` + `smart_battery` + `esc_battery` | **P0** | M |
| GAP-02 | 固件升级/引导 | 无 bootloader、无 OTA；仅 SWD/STM32CubeProgrammer | `target/*/bootloader/*.bin` + `uploader.py`（PX4 bl 协议），源码未入库 | `src/drivers/bootloaders` + `Tools/px4_uploader.py` + 安全启动 | **暂缓**（2026-12-05 决策） | L |
| GAP-03 | 参数分层与持久化 | 127 项中约 69 项经 MAVLink 暴露，重启回 YAML 默认值 | 238 项、8 种类型、XML 掉电保存 | ~1700 项、分层参数 + 自动保存 + 版本迁移 + FTP 元数据 | **P0** | M |
| GAP-04 | 日志下载与分析工具链 | SD 上 CSV（STATE/EVENTS），会话 64 MiB；无 LOG_*、无 FTP、无解析工具 | `mavlink_log.c` 全套 LOG_* + `utils/python_mlog_parser` | ULog + `log_writer_mavlink` + Replay + Flight Review | **P0** | M |
| GAP-05 | RC 协议与实机操作权 | 仅 CRSF/ELRS；实机 RC 路径未验证（G6） | 仅 SBUS/PPM | CRSF/DSM/GHST/SBUS + 双 RC 输入 | **P0** | S |
| GAP-06 | 校准/硬件标定实机闭环 | 陀螺/加计六面/磁/水平/气压/RC 已实现并 NOR 持久化，但六面标定、推力映射、DShot 波形均待 G4 | 陀螺/加计/磁/水平/RC/空速/外部位置 | 8 套校准 + 温度补偿 + gyro_fft | **P0** | M |
| GAP-07 | 标准 MAVLink 遥测面 | 仅 HEARTBEAT/SYS_STATUS/VFR_HUD/ALTITUDE/ATTITUDE_QUATERNION/LOCAL_POSITION_NED/GPS_RAW_INT/RC_CHANNELS + 14 条私有 | 含 GLOBAL_POSITION_INT、MISSION_CURRENT、LOG_* | 93 个 stream | P1 | S |
| GAP-08 | 地面站指令面 | 仅接受 400/22/21/20/176/262 等少数命令；未签名链路飞行命令一律 DENIED | `DO_REPOSITION`（映射暂停）、`DO_SET_SPEED` 等 | 全量 | P1 | M |
| GAP-09 | 围栏可上传 + rally | 编译期产品配置（4 多边形×32 顶点），当前未安装；无 rally/safe point | 无围栏 | `MAV_MISSION_TYPE_FENCE` + rally + safe point | P1 | M |
| GAP-10 | Offboard/伴飞入口 | 无；仅进程内 runtime 提交 | OBC 通道：`SET_ATTITUDE_TARGET`/`SET_POSITION_TARGET_*`/`VISION_POSITION_ESTIMATE`/`ODOMETRY` | 同名 + 外部模式 | P1 | M |
| GAP-11 | 任务协议完整性 | 有 COUNT/REQUEST_INT/ITEM_INT/ACK 与回读，≤32 点；`MISSION_CLEAR_ALL` 显式 DENIED | 8 点，无 `ITEM_REACHED`、进度不持久化 | 完整含 partial list | P1 | S |
| GAP-12 | 辅助传感器与风估计 | 契约已预留 `RangeSample`/`FlowSample`，**无驱动无生产者**；无空速 | 空速/测距/光流驱动 + 融合参数 | 空速选择器 + 光流/测距 + 风估计 | P1 | M |
| GAP-13 | 载荷/任务设备 | 无 | 无（云台仅 mock 信息） | 相机/云台/投放/降落伞 | P1 | L |
| GAP-14 | Remote ID / OSD / ADS-B | 无 | 无 | OSD×2、OpenDroneID、ADS-B transponder | P1 | M |
| GAP-15 | ROS2 / DroneCAN 生态 | 无 | 代码在仓但全部注释未启用 | uXRCE-DDS 70 topic、DroneCAN/Cyphal | P1 | L |
| GAP-16 | SITL/桌面仿真 | 仅 FMT-SIM 原生 HIL + Host SIL | 同板 SIH/HIL/VR/Plant + QEMU | Gazebo/JSBSim/FlightGear/X-Plane | P2 | L |
| GAP-17 | 故障注入/振动/温度/自整定 | 无 | 无 | failure_injection、gyro_fft、temperature_compensation、autotune | P2 | M |
| GAP-18 | 多机型（FW/VTOL/Rover/UUV） | 明确单机型 | 5 类机型 | 60+ 机型 | P2 | XL |
| GAP-19 | 多机/编队/云链路 | 无 | 无 | Zenoh/卫星链路/云端 | P2 | XL |

---

## 4. P0：飞行放行与首个产品版本必需

### GAP-01 电源与电池安全链

**现状**：`sensor_device/pmu/pmu.c` 只是「有界寄存器读」的通用电流监测设备，文件头明写「器件型号、地址、换算均未定」；遥测 `SYS_STATUS` 的电量字段填 `UINT16_MAX`；FMS 的 `ENERGY_LOW/CRITICAL`、返航能量估计、`PREARM_ID_BATTERY_ENERGY` 逻辑完整，但证据来自 SIL 夹具（`applications/tasks/mission/task_mission.c` 中 `battery_remaining_fraction=0.9f`、`ENERGY_NORMAL`），没有原生生产者。

**参考**：
- FMT `src/module/pmu/power_manage.c` + `src/module/pmu/battery.c`：分压比、电流系数、电芯数、容量、内阻、SOC/SOH、三级告警，是「一个 80 行就能抄明白」的完整实现。
- PX4 `src/modules/battery_status`、`src/drivers/power_monitor`（ina220/226/228/238、voxlpm）、`smart_battery`、`esc_battery`，多源聚合。

**影响**：低电迫降、返航能量门限、解锁检查全部无法在实机成立；这是当前 FMS 安全链上唯一「逻辑齐、输入空」的环节。

**建议**：确定 PMU 器件（INA228/INA226 一类）→ 写电压/电流/温度换算与电芯数 → 输出 `battery_remaining_fraction` 与 `energy_state` → 通过 `runtime_submit_fms_safety_observation` 进入 FMS。同一批把**接地接触传感器**的物理源一并确定（当前 `ground_contact_state` 同属夹具证据）。

**门禁**：对应 spec/09 §5 的 G4「PMU 与接地证据」、G6。

### GAP-02 固件升级与引导

**现状**：全仓检索 `bootloader/DFU/YModem/OTA` 零命中（RT-Thread 自带的 ymodem 组件未被使用）；QGC 固件刷写页被隐藏；现场只能 SWD。出厂凭据占用 128 KiB 末扇区（`gcs_provision`），与 bootloader 扇区规划需要一起做。

**参考**：
- FMT：每个 target 有 `bootloader/*.bin`，配套 `uploader.py` 走 PX4 bootloader 协议，并有 `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` 入口（bootloader 源码未入库，仅二进制）。
- PX4：`src/drivers/bootloaders`（`boot_app_shared` + CAN boot descriptor）、`Tools/px4_uploader.py`、`Tools/secure_bootloader`。

**影响**：没有升级通道 = 产品无法交付后维护；Flight 的双目录可复现构建、签名候选包已经做得很好，缺的正是「装进去」这一步。

**决策（2026-12-05）：暂不做自研 bootloader。** 当前 Flash 实测占用 475,564 B / 896 KiB = 51.8%，余 432 KiB；扣掉一个扇区后仍有 304 KiB（详见附录 A.6），因此「Flash 不够」目前不成立，但保留余量、避免早期锁死分区是合理选择。

**要写清的代价**：bootloader 的决策窗口在**首批发货之前**。设备一旦出厂，再补 bootloader 只能拆机 SWD 或靠 BOOT0 返修；软件层面没有「后补」路径。因此建议把「量产前是否补 bootloader」设为一个明确评审点，而不是无限期推后。

**零成本兜底（不占 Flash）**：
1. 应用内实现「跳转 ST 系统存储器 bootloader」：置升级标志后 `SCB->VTOR` 不变、直接跳到系统 bootloader 入口（H7 系统存储器 `0x1FF0_0000` 区），配合 `MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN` 扩展指令触发；不需要改链接脚本、不需要分区。
2. 板级确保 **BOOT0 可触及**（测试点或按键），并验证 USB FS 或 USART 的 ROM DFU 通路（本板 USB 用 `BSP_USBD_TYPE_HS` + 内嵌 PHY，需实测 ROM DFU 是否走通）。
3. 发布 `.dfu`/`.bin` + `dfu-util`/STM32CubeProgrammer CLI 脚本，接入地面站「固件刷写」页。
4. 局限：ROM bootloader 不验签、不回滚，中途掉电可能需 BOOT0 恢复；只用于研发/受控返修，不能替代安全升级。

**重新评估触发点**（任一满足即重新翻开）：
- 首批发货排期确定；
- 单镜像占用超过 700 KiB（约 78%）；
- 出现「现场升级」的合同/客户要求；
- 需要 A/B 回滚或固件签名校验。

**如果要做**：先定分区表（bootloader / 应用 / 出厂凭据 / 参数 / 日志），再实现最小 bootloader（UART/USB 刷写 + CRC/签名校验 + 失败回滚），最后接地面站页面。与 Option Bytes 回读、出厂签名凭据一起作为 G4 的一部分。详见附录 A。

### GAP-03 参数分层与持久化

**现状**：`middleware/protocol/mavlink/parameters/ground_parameters.md` 明确「写入只在本上电周期有效，重启后恢复 YAML 默认值」；127 项中仅 `CTL_*`、`VEH_MASS`、`RC_MODE/AUX/REV` 约 69 项经 MAVLink 暴露（`parameter_store.c::parameter_is_exposed`）。校准值走独立的 NOR A/B 日志，是持久化的。

**参考**：FMT `src/module/param/param.c` 用 `/sys/param.xml` 持久化 238 项（8 种类型）；PX4 分层参数系统 + 自动保存 + 参数版本迁移 + FTP 元数据。

**注意**：Flight 用编译期 YAML 作为权威、ABI 参与哈希，这是**正确的设计决议**，不应整体改成运行时可写。正确做法是**分层**：
1. 产品配置层（几何、惯量、质量）——保持编译期 + ABI 锁；
2. 现场整定层（控制增益、MPC 权重、RC 映射）——可写且持久化（NOR 参数区，双副本 + CRC）；
3. 校准层——维持现有 NOR 日志；
4. 只读标识层——`AUTOPILOT_VERSION`/`FCU_BUILD_INFO`。

**门禁**：与 `FLIGHT_BENCH_TUNING` 当前「重启即丢」的台架语义直接相关。

### GAP-04 日志下载与分析工具链

**现状**：`applications/tasks/logger/task_logger.c` 在 SD 卡写 `STATE.CSV`（49 列）+ `EVENTS.CSV`，50 ms 一条、64 MiB/会话；NOR 有事件环。但 `telemetry_link.h` 里没有任何 `LOG_REQUEST_LIST/DATA/ERASE/END`，也没有 `FILE_TRANSFER_PROTOCOL`，日志只能拔卡。

**参考**：
- FMT `src/module/mavproxy/mavlink_log.c` 全套 `LOG_*`，`utils/python_mlog_parser/parse_mlog.py` 提供解析。
- PX4 ULog + `log_writer_mavlink` + Replay + Flight Review 网页分析。

**影响**：事故调查与迭代效率。Flight 已有 `INS_REPLAY_ENABLE` 的内部回放能力，但外部拿不到数据，等于作废一半。

**建议**：优先实现 `LOG_REQUEST_LIST/DATA/ERASE/END`（FMT 的 200 行量级实现可直接参照）；同时写一个 Python 解析器把 STATE.CSV 转 DataFrame/绘图。是否换 ULog 可以后议——ULog 的价值主要在 Flight Review 生态，自研 CSV + 解析器成本更低。

### GAP-05 RC 协议与实机操作权

**现状**：`sensor_device/telemetry/elrs/elrs.c` 只解析 CRSF（0x16 通道、0x14 链路统计、bind），115200 固定。没有 SBUS/DSM/PPM。FMS 的「RC 先稳定 0 档 150 ms 才能接管」逻辑只有 Host 用例（`tests/runtime/test_native_rc_input.c`），实机未验。

**参考**：FMT 仅 SBUS/PPM（`src/hal/rc/`）；PX4 四协议并存。

**建议**：加 SBUS（100 kbps 反相串口）与 PPM 捕获，成本很低；实机操作权验收并入 G6。

### GAP-06 校准与硬件标定的实机闭环

**现状**：软件侧已相当完整——`sensor_calibration_service.c` 覆盖陀螺零偏、加计六面、磁硬软铁、水平、气压基准、RC 行程，结果写 NOR A/B 日志并有重刷回读证据（spec/09 §2）。缺的是 G4 列出的**六面惯导标定、实测推力映射、DShot/电调波形、真正冷上电**。

**参考**：FMT 多一个「空速零点」和「外部位置航向」校准；PX4 多温度补偿与 gyro_fft。

**判断**：这不是「写代码」的差距，是「做实验」的差距。建议把它当成一个独立的验收批次（标定台 + 推力台 + 示波器），而不是功能开发。

---

## 5. P1：标准接口与运维对齐

### 5.1 通信面（GAP-07/08/11）

Flight 的 MAVLink 是一个「私有方言 + 少量标准消息」的封闭设计，签名链路才放开运动指令。这在安全上是优点，在生态上是缺点：QGC 的多数按钮没有后端。`doc/gcs/QGC_GAP_ANALYSIS.md` 的 B1–B14 已经把这块拆得很清楚，本文不重复，只做对标补充：

| 项 | Flight | FMT | PX4 | 建议 |
|---|---|---|---|---|
| `GLOBAL_POSITION_INT` | 无 | 有 | 有 | 必补，QGC 地图/航迹依赖 |
| `HOME_POSITION` | 无（有私有 home 快照） | 无 | 有 | 补 |
| `BATTERY_STATUS` | 无 | 无（走 SYS_STATUS） | 有 | 随 GAP-01 补 |
| `RAW_IMU`/`SCALED_IMU` | 无 | 无 | 有 | 补（振动分析要用） |
| `MISSION_CURRENT`/`ITEM_REACHED` | 部分/无 | 有/无 | 有 | 补 |
| `LOG_*`/`FTP` | 无 | 有 | 有 | 随 GAP-04 补 |
| `DO_REPOSITION`/`DO_CHANGE_ALTITUDE`/`DO_CHANGE_SPEED` | 无 | 部分（映射暂停） | 有 | 制导加「外部目标」入口 |
| `DO_ORBIT`/`DO_SET_ROI`/`CONDITION_YAW` | 无 | 无 | 有 | 制导侧增量 |
| `DO_SET_HOME`(坐标) | 只接受 param1=1 | 无 | 有 | 小改动 |
| `MISSION_CLEAR_ALL` | 显式 DENIED | 有 | 有 | 小改动（DISARMED+IDLE 放宽） |
| `MANUAL_CONTROL` | 无 | 无 | 有 | 中 |
| `PREFLIGHT_CALIBRATION` 全项 | 6 项已实现 | 4+3 项 | 8 套 | 已够用 |
| `DO_MOTOR_TEST` | 无 | 无 | 有 | 台架需要 |

**建议顺序**（与 QGC 缺口文档一致，但按数据依赖重排）：`GLOBAL_POSITION_INT`/`HOME_POSITION`/`BATTERY_STATUS` → `LOG_*` → `MISSION_CLEAR_ALL`/`DO_SET_HOME` → `DO_CHANGE_ALT/SPEED`/`CONDITION_YAW` → `DO_REPOSITION`/`DO_ORBIT`/`DO_SET_ROI`。

### 5.2 围栏与任务（GAP-09/11）

- **围栏**：Flight 的 `ProductGeofenceDefinition` 明确「编译期产品配置，无运行时 SET_GEOFENCE，伴飞不可改」（`product_contract.h` 注释 CR-V191-C02）。这是安全设计决议，但意味着**作业前无法按场地画围栏**。折中方案：保留编译期围栏为「硬件安全包线」，新增一个「任务级软围栏」走 `MAV_MISSION_TYPE_FENCE` 上传，两者取交集，且软围栏必须比硬围栏更严格。FMT 没有围栏，PX4 有完整实现，可参照其 `src/lib/geofence/`。
- **Rally/safe point**：Flight 无；PX4 有 `MAV_MISSION_TYPE_RALLY` + `safe_point_land`。对单机产品可延后。
- **任务协议**：Flight 32 点 > FMT 8 点，但缺 `MISSION_CLEAR_ALL` 与进度持久化（FMT 也是「进度不持久化」）。补 CLEAR_ALL 即可。

### 5.3 Offboard 与伴飞（GAP-10）

Flight 完全没有外部位置/姿态注入通道。FMT 的 `OBC` 通道（`SET_ATTITUDE_TARGET`/`SET_POSITION_TARGET_{LOCAL_NED,GLOBAL_INT}`/`SET_ACTUATOR_CONTROL_TARGET`/`VISION_POSITION_ESTIMATE`/`ODOMETRY`，见 `src/task/comm/mavobc.c`）是一个可直接对照的最小实现。

Flight 的架构其实更容易做对：`runtime_submit_mission/operation_request` 已经是「原子提交 + 版本 + 授权」的模型，把外部目标接成一条新的 `RuntimeOwner`（带超时、限幅、来源校验）比 FMT 的裸指针注入更安全。**建议做成「伴飞目标源」而不是「Offboard 模式」**，保持 FMS 的许可链不被绕过。

### 5.4 辅助传感器与风估计（GAP-12）

契约里 `ProductSensorMeasurement` 已经预留 `RangeSample`/`FlowSample`（`product_contract.h`），但 `sensor_device/` 下没有对应驱动，也没有生产者。同时 `ProductNavExtension` 有 `wind_ned_mps` 字段但没有估计器。

- 空速：对多旋翼非必需，但如果要做风估计/抗风指标，PX4 的 `airspeed_selector` 与 FMT 的 `MS4525` + `EAS` 融合项可参照。
- 测距/光流：对「室内/无 GNSS」场景是刚需，也是避障 M5 的天然观测源（当前 M5 的板载观测源没有生产者，见 spec/09 与 `FLIGHT_M5_ONBOARD_OBSERVATIONS`）。
- **优先级建议**：测距 > 光流 > 空速。前两者同时服务导航和避障，性价比最高。

### 5.5 载荷、Remote ID、生态（GAP-13/14/15）

- 载荷：Flight 与 FMT 都没有真实实现（FMT 只有 mock 云台信息）。是否要做取决于产品形态（航拍/巡检/物流），不建议现在投入。
- Remote ID：合规驱动，不是技术驱动。若产品要进入受监管空域，需要 `OPEN_DRONE_ID_*` 广播（PX4 的 `src/lib/open_drone_id` 可参照）；否则可延后。
- OSD：FPV 场景才需要，Flight 当前无模拟视频链路，不做。
- ROS2/DroneCAN：Flight 无 CAN 外设规划、无伴飞计算机，短期不做；若未来接负载/云台，DroneCAN 比 ROS2 更贴近飞控。

---

## 6. P2：选择性能力

| 能力 | 判断 | 理由 |
|---|---|---|
| SITL（Gazebo/JSBSim） | 可选 | Flight 已有 FMT-SIM 原生 HIL，闭环证据比 SITL 更硬；SITL 的价值在「多场景批量回归」，可用 Host SIL 扩展替代 |
| 故障注入/振动分析/温度补偿/autotune | 建议中期做 | 故障注入对 G4/G5 验收直接有用；gyro_fft 与温度补偿对 IMU 选型后的实机精度有用；autotune 与 NMPC 架构冲突（NMPC 不靠带宽整定），优先级低 |
| 多机型（FW/VTOL/Rover/UUV） | 不做 | Flight 的规范、ABI、控制模型全部按 QUAD_X4 收敛，扩机型等于重做产品线 |
| 多机/编队/云链路 | 不做 | 无业务场景 |

---

## 7. Flight 已经领先或等价的部分（不要为了「对标」而改掉）

1. **控制架构**：NMPC 外环（50 Hz、20 步预测、2 ms 硬截止）+ SO(3) 姿态 + ADRC 角速度 + 1 kHz 快环 + 带回执抗饱和的 X4 分配 + 位置 PD 回退。FMT 是 PID 级联（`mc_controller`），PX4 是 PID + 控制分配器；两者都没有 NMPC。**这是 Flight 的核心资产。**
2. **导航**：22 维 KF-GINS（名义态 + 误差协方差分离、天线杆臂、NIS 门限、Joseph 更新、检查点回放、影子态追平后原子提交），上游 23,999 历元差分位置差 1.25 cm。FMT 默认 `cf_ins` 互补滤波，其 `px4_ecl` EKF2 虽在仓库但**没有任何 target 选用**；PX4 EKF2 更成熟（13 类量测源 + 多实例选择器），但 Flight 的延迟回放机制是 PX4 没有的。
3. **安全授权**：两道解锁门 + 15 项 PreArm + 25 ms 许可租约 + M7 独立复核 + 4 级失效 + 地面停止证书 + 输出守卫 fail-closed。PX4 有 38 项解锁检查与完整 failsafe 矩阵，但没有「每 25 ms 续签一次输出许可」这种进程内授权模型；FMT 仅有链路丢失返航。
4. **证据链与可复现性**：ABI 锁（145 类型/1009 字段）、双目录可复现构建、Host/SIL/HIL 三层证据、签名候选包。FMT 的单元测试只有 2 个示例；PX4 测试强，但没有 ABI 锁与双构建比对。
5. **时间基准**：TIM2 32 位自由计数 + 4 路捕获 + PPS 8 区间锁频 + UTC 映射（锁定 100 µs）。FMT/PX4 有 PPS 但无同等精度的板级映射链。

**同时要承认的健壮性差距**（不是功能，是余量）：

| 项 | 现状 | 参考 |
|---|---|---|
| IMU 冗余 | 单 ADIS16505，无第二路、无一致性投票 | FMT 支持 IMU0/IMU1；PX4 多 IMU 投票 + 失效切换 |
| 估计器冗余 | 单 KF-GINS，无备份估计器 | PX4 `attitude_estimator_q`、`local_position_estimator`、EKF2 多实例 |
| CPU 余量 | 峰值 83.67%（spec/09），台架均值 57–64%，超 60% 设计目标 | 需要 NMPC/日志/遥测的降载策略 |
| 传感器多实例 | 无 | FMT `sensor_hub` 双 IMU；PX4 `voted_sensors_update` |

---

## 8. 建议路线图

### 批次 A：放行前（与 G4–G6 并行，约 1–2 个迭代）

| 顺序 | 项 | 说明 |
|---|---|---|
| A1 | GAP-01 电源/电池 + 接地物理源 | 安全链闭合的前提 |
| A2 | GAP-06 六面标定/推力映射/DShot 波形 | 实验为主，软件已就绪 |
| A3 | GAP-05 SBUS/PPM + 实机 RC | 小改动，解锁 G6 |
| A4 | GAP-04 `LOG_*` + 解析器 | 让现有证据可交付 |
| A5 | GAP-03 参数分层（先做现场整定层持久化） | 与台架调参绑定 |
| A6 | GAP-02 升级兜底（暂不做自研 bootloader） | 零 Flash：跳 ST 系统 bootloader + BOOT0 测试点 + DFU 发布包；量产前评审 |

### 批次 B：首个产品版本（约 1 个季度）

`GAP-07` 遥测面 → `GAP-08` 指令面 → `GAP-11` CLEAR_ALL/进度 → `GAP-09` 软围栏 → `GAP-12` 测距/光流。~~`GAP-02` bootloader 实现~~（2026-12-05 决策暂缓，改用系统 bootloader 兜底；量产前评审是否恢复）。

### 批次 C：产品线扩展（按业务触发）

`GAP-10` 伴飞目标源 → `GAP-17` 故障注入 + 振动/温度 → `GAP-13/14/15` 载荷/Remote ID/生态。

### 明确不做

`GAP-18` 多机型、`GAP-19` 多机/编队/云链路、OSD。

---

## 9. 一句话总结

> Flight 的飞控内核（NMPC + KF-GINS + 许可制安全链）比 FMT 深、在控制上比 PX4 新；真正要补的不是算法，而是**「让飞机能交付、能维护、能被标准地面站操作」的那一层**：电源链、升级通道、参数持久化、日志下载、RC 兼容、标准 MAVLink 面。按批次 A/B 推进即可闭合与两个参考系统的主要差距；机型广度与生态不应作为目标。

---

## 10. 证据索引

**Flight**
- 规范：[spec/00](../../spec/00_工程基线与唯一权威规范.md) · [spec/06](../../spec/06_FMS通信与系统安全设计.md) · [spec/09 §5](../../spec/09_需求验证实施与发布管理.md)
- 代码：[pmu.c](../../sensor_device/pmu/pmu.c) · [parameter_store.c](../../middleware/param/parameter_store.c) · [task_logger.c](../../applications/tasks/logger/task_logger.c) · [task_gcs_operations.c](../../applications/tasks/communication/task_gcs_operations.c) · [telemetry_link.h](../../middleware/communication/telemetry_link/telemetry_link.h) · [product_contract.h](../../middleware/contracts/product_contract/product_contract.h) · [elrs.c](../../sensor_device/telemetry/elrs/elrs.c)
- 已有缺口文档：[doc/gcs/QGC_GAP_ANALYSIS.md](../gcs/QGC_GAP_ANALYSIS.md) · [doc/simulation/FLIGHT_LOGIC_MATRIX.md](../simulation/FLIGHT_LOGIC_MATRIX.md)

**FMT-Firmware 1.2.0**（`D:\STM32Project\FMT-Firmware-1.2.0\FMT-Firmware`）
- `src/module/pmu/power_manage.c`、`src/module/pmu/battery.c`
- `src/module/mavproxy/mavlink_log.c`、`src/module/ftp/ftp_manager.h`
- `src/module/param/param.c`
- `src/task/comm/mavgcs.c`、`src/task/comm/mavobc.c`
- `src/model/fms/mc_fms/lib/FMS_types.h`
- `src/model/ins/cf_ins/`、`src/model/ins/px4_ecl/`
- `target/sieon/s1/bootloader/`、`target/sieon/s1/uploader.py`
- `utils/python_mlog_parser/parse_mlog.py`

**PX4-Autopilot**（`D:\STM32Project\FMT-Firmware-1.2.0\PX4-Autopilot`）
- `src/modules/commander/HealthAndArmingChecks/checks/`、`src/modules/navigator/`
- `src/modules/mavlink/mavlink_ftp.cpp`、`src/modules/logger/`
- `src/lib/parameters/`、`src/modules/ekf2/EKF/aid_sources/`
- `src/drivers/bootloaders/`、`Tools/px4_uploader.py`
- `ROMFS/px4fmu_common/init.d/airframes/`
- `src/modules/uxrce_dds_client/`、`src/modules/control_allocator/`

**口径限制**：FMT 的 bootloader 源码未入库（仅 `.bin`）；PX4 的 `mavlink`/`gps/devices`/`ulog_cpp`/`rl_tools`/`tflite_micro` 子模块为空，因此 MAVLink 消息总数、GPS 型号清单、ULog 解析与神经网络控制器的实际可用性均标注为「未确认」，本文未据此下结论。

---

## 附录 A：bootloader 的 Flash/RAM 预算与推荐分区（GAP-02 细化）

> **决策记录（2026-12-05）**：本项目暂不做自研 bootloader，改用 ST 系统存储器 bootloader/DFU + SWD 作为升级与返修通道。本附录保留完整预算与分区方案，供「量产前评审」恢复该选项时直接使用。

**结论**：Flash 不需要加容量，但需要**重新分区**；H7 的擦除粒度是 128 KiB，所以 bootloader 的最小代价是**一个扇区（128 KiB）**而不是几 KiB 代码。RAM **不需要增加**，bootloader 的 RAM 只在启动阶段临时占用，跳转后由应用重新初始化。

### A.1 现状（`board/linker_scripts/link.lds`）

| 区域 | 起始 | 大小 | 用途 |
|---|---|---|---|
| ROM | `0x08000000` | 896 KiB（扇区 0–6） | Flight 应用，实测 475,264 B（约 53%） |
| FACTORY | `0x080E0000` | 128 KiB（扇区 7） | 出厂 GCS 凭据 64 B，RDP + 扇区写保护 |
| AXI SRAM | `0x24000000` | 320 KiB | 应用静态 169,092 B，链接断言保留 64 KiB 余量 |
| DTCM | `0x20000000` | 128 KiB | 应用静态 90,912 B，链接断言保留 32 KiB 余量 |
| D2 SRAM | `0x30000000` | 32 KiB | DMA arena 7,264 B，上限 12 KiB |

外部 W25Q64（8 MiB）现有分区：标定 A/B `0x011000`/`0x021000`、事件环 `0x040000–0x0FFFFF`、防重放 `0x100000–0x107FFF`；`0x200000` 以上空闲。

### A.2 推荐分区（方案 A：内部单镜像 + 外部暂存）

| 区域 | 地址 | 大小 | 变化 |
|---|---|---|---|
| Bootloader | `0x08000000` | 128 KiB（扇区 0，实际用 ~32 KiB） | 新增，建议写入 Option Bytes 写保护 |
| Flight 应用 | `0x08020000` | 768 KiB（扇区 1–6） | 起点后移、容量减少 128 KiB；占用约 62%，余量 ~290 KiB |
| 出厂凭据 | `0x080E0000` | 128 KiB（扇区 7） | **不变** |
| W25Q64 镜像暂存 | `0x200000` 起 | 1–2 MiB | 新增，放新固件与回滚备份 |

不做内部 A/B：两份 475 KiB 已超过 1 MiB 且还需保留凭据扇区，A/B 只能落在外部 NOR。

### A.3 RAM 预算

| 项 | 需求 | 放置 | 是否永久占用 |
|---|---|---|---|
| 栈 | 2–4 KiB | AXI 或 DTCM 任意空段 | 否（跳转后应用重新初始化） |
| 传输/Flash 写缓冲 | 4–16 KiB（USB DFU 另加 ~8 KiB 协议栈） | AXI | 否 |
| 跨复位共享标志（升级请求、回滚计数、镜像状态） | < 100 B | 新增 `.noinit` 段，或 H7 Backup SRAM `0x38800000`（4 KiB） | 是（唯一真实增量） |

当前链接脚本**没有** `.noinit` 段，需新增；应用现有的三条余量断言（AXI 64 KiB、DTCM 32 KiB、DMA 12 KiB）不受影响，因为 bootloader 是独立链接的另一个镜像。

### A.4 真正需要改的清单（比 Flash/RAM 更重）

1. `link.lds`：`ROM ORIGIN 0x08020000`、`LENGTH 768k`；新增 `.noinit`。
2. 向量表：定义 `VECT_TAB_OFFSET 0x20000`（`system_stm32h7xx.c` 当前默认 0），并确认 `SCB->VTOR`。
3. **D-Cache**：`board.c` 已开 I/D-Cache；bootloader 跳转前必须 clean/invalidate 并关 Cache、`HAL_DeInit()` 外设与 PLL，否则应用 `.data` 初始化会读到脏行（`drv_flash_h7.c` 已有 Disable/Enable D-Cache 的先例可参照）。
4. Option Bytes：扇区 0 加写保护，扇区 7 维持 RDP + 写保护；`runtime_gcs_provision.c` 的启动门禁同步加一项检查。
5. 发布流程：`tools/build_software_candidate.py` 从「一个镜像双目录比对」扩为「bootloader + 应用两个镜像各自双构建比对」，并锁定 bootloader 版本（不随应用迭代）。
6. 固件签名：现有出厂凭据是 MAVLink 签名密钥，不能复用为固件签名密钥；若要「只接受签名镜像」，bootloader 需内嵌公钥与 Ed25519 验签（约 2–4 KiB 代码）。
7. 恢复路径：bootloader 损坏即变砖，需保留 BOOT0 + ST 内置 ROM DFU（或 SWD）兜底。
8. 升级时序：升级只能在已上锁、地面停止、签名会话下发起，与现有 FMS 授权链和 `BENCH_INHIBIT` 语义对齐。

### A.5 三种方案对比

| 方案 | Flash 代价 | RAM 代价 | 能力 | 适用 |
|---|---|---|---|---|
| A. 自研 bootloader（扇区 0）+ 外部 NOR 暂存 | 128 KiB | ~0（<100 B 标志） | 签名校验、回滚、现场升级 | **推荐** |
| B. 用 ST 内置 ROM DFU/USART bootloader | 0 | 0 | 无签名、无回滚、需 BOOT0 人工进入 | 研发/返修兜底，不适合量产现场升级 |
| C. 内部 A/B 双镜像 | ≥ 950 KiB | — | 原子切换 | **不可行**（超出 1 MiB） |

### A.6 Flash 预算现状与护栏

| 配置 | 可用 Flash | 当前占用 | 余量 |
|---|---:|---:|---:|
| 现状（无 bootloader） | 896 KiB | 475,564 B（51.8%） | 441,940 B（432 KiB） |
| 方案 A（128 KiB bootloader） | 768 KiB | 475,564 B（60.5%） | 310,868 B（304 KiB） |
| 签名候选 r13 | 896 KiB | 487,916 B（53.2%） | 429,588 B（419 KiB） |
| USB CDC HIL profile | 896 KiB | 461,548 B（50.3%） | 455,956 B（445 KiB） |

结论：**当前 Flash 不紧张**；即使采用方案 A 仍余 304 KiB。推迟 bootloader 省下的 128 KiB 只相当于当前镜像的 27%，并不能解决「将来功能膨胀」问题——那要靠预算管理。

护栏建议（低成本、可直接进 CI）：

1. 解析 `Flight.map` 的 `.text + .data`，设两级阈值（如 600 KiB 警告、700 KiB 失败），每次提交记录增量；
2. 分区表一旦确定就写进 spec（即使暂不实现 bootloader，也把扇区 0 / 扇区 7 的归属写死，避免将来日志/参数误占）；
3. 真要压体积时的手段：`-Os`、裁剪 FINSH/MSH 与 DFS/FAT（当前 `rtconfig.h` 全开）、按 profile 分离 USB CDC、最后才考虑 LTO（RT-Thread 的链接段注册 `FSymTab`/`UtestTcTab` 需要额外 `KEEP`，LTO 会打乱，风险较高）。

一句话：**这次决策的正确理由是「暂时不需要现场升级」，不是「Flash 不够」。** 若未来把 P1 的遥测/指令/载荷/ROS2 全加上（粗估 +60–120 KiB），Flash 也仍然够用；真正需要重新评估的是发货时间点，而不是容量。

### A.7 为什么 bootloader 不放到外部 NOR

**结论：可以存放，但不能作为唯一启动源，也省不下内部 Flash 扇区，反而引入新的信任根与 XIP 风险。**

1. **复位时 OCTOSPI 不可取指**。W25Q64 当前是 indirect 模式（`w25q64jv.c` 头注释；`HAL_OSPI_MemoryMapped()` 未使用），且 QE 位按 volatile 方式每次上电使能（`0x50`/`0x31`）。CPU 在配置好时钟、命令、哑周期并切到 memory-mapped 模式之前，无法从 `0x9000_0000` 取指。因此无论 bootloader 主体放在哪里，**都必须有一段内部 Flash 的 stage-1** 来做 OCTOSPI 初始化与跳转；H7 扇区粒度 128 KiB，这一段仍然要占一个完整扇区。
2. **H72x/H73x 的启动源**是内部 Flash、系统存储器、SRAM；从外部存储器直接启动是 H7A3/H7B3 一类的特性。H723 即便把 `BOOT_ADD0` 写成 `0x9000`，ROM 也不会替你把 OCTOSPI 配好，需样机实测确认，**按「不支持」设计**。
3. **信任根不能放在应用可写介质上**。应用当前对 NOR 有完整 MTD 写权限（事件日志 `0x040000–0x0FFFFF`、标定 `0x011000/0x021000`、防重放 `0x100000`）。bootloader 放 NOR 意味着应用可以改写自己的信任根；可信根必须在内部 Flash 并配合 Option Bytes 写保护。
4. **XIP 的复杂度与收益不匹配**。需要 MPU 配置、I/D-Cache 维护、`VTOR` 指向外部总线、每次上电重配 QE/哑周期；而 bootloader 只在启动时跑一次，XIP 性能毫无意义，却多了一整类失败模式（外部 NOR 损坏/接触不良即无法启动）。

**NOR 的正确角色是「镜像」而不是「代码」**：OTA 时把新固件先写入 NOR（`0x200000` 起，空间充裕），校验签名/CRC 后再由内部 stage-1 或应用写入内部 Flash；同时保留上一版本用于回滚。

**如果坚持要做两级引导**：内部扇区 0 放 stage-1（OCTOSPI 初始化 + 镜像校验 + 跳转，约 8–16 KiB 代码，但仍占 128 KiB 扇区），NOR 里放功能完整的 main bootloader（DFU、双镜像、UI）。只有在「bootloader 需要独立于应用升级、且功能较大」时才值得这么做；单纯为了省 Flash 不成立。
