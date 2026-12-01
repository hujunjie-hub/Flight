# 通信、飞行管理与安全

## 1. 当前接入

- M1 处理 USART3 的 RC/CRSF、USART2 的 MAVLink 2 以及台架 HIL。M1 发布操作输入、请求和链路事实；M4 评估权限、模式和故障响应。
- RC 帧超时由 `task_rc.c` 记录，当前阈值 500 ms。接收机的实际帧率、失联字段和通道行为由板端证据确认。
- MAVLink 线格式和参数表已入库。原始 Dialect 与完整生成脚本未随当前仓库提供。签名、外部接管和网络级安全仍按下述验证条件准入。
- 原生 H723 当前为台架配置，PMU 能源、物理接地和正式链路授权的产品输入仍需验收。Host/SIL 的合成输入仅用于夹具。
- NMPC 的不可行、过期和可行恢复反馈按计划版本进入 M4。调速与重新生成参考的规则见 [04](04_飞控核心模块与控制系统设计.md)。

## 2. FMS 状态与权限

### 模块职责

| 子模块 | 唯一职责 | 输出/写权限 |
|---|---|---|
| M4-01 MissionManager | 任务上传/验证/提交、当前任务项、任务进度、暂停/恢复/中止/完成 | 唯一写入MissionState/MissionStatus |
| M4-02 ModeManager | FlightMode合法状态转换、模式请求校验 | 唯一写入FlightMode |
| M4-03 AuthorityManager | RC/GCS/Companion来源优先级、接管/释放、权限锁存 | 唯一写入AuthorityState；Companion仅ADVISORY |
| M4-04 HomeManager | Home采集、有效性、版本、返航目标快照 | 唯一写入HomeSnapshot |
| M4-05 GeofenceManager | 围栏配置/版本/hash、位置和轨迹约束结论 | 唯一发布ProductGeofenceSnapshot/GeofenceStatus |
| M4-06 PreArmManager | 解锁前健康、传感器、定位、执行器和配置检查 | 唯一发布PreArmStatus |
| M4-07 LandDetector | 基于导航/高度/垂向速度/执行器证据发布LandedStateSnapshot | 唯一发布LandedStateSnapshot；不直接控制电机 |
| M4-08 FailsafePermitManager | 故障分级、FailsafeLevel、SafetyEnvelope、ActuationPermit和终态策略 | 唯一写入FailsafeLevel/SafetyEnvelope/ActuationPermit |

M4内部子模块由一个串行状态更新入口协调；其他模块只能通过02定义的快照/事件请求，不得直接写M4状态。 M4是MissionStatus唯一写入者；MissionStatus通过FmsOutputView输出，授权当前项带mission_epoch/execution_token，M4核对到达条件后推进。M5只报告GuidanceStatus/GuidanceFeasibility，不能推进任务项。M5不得写MissionStatus，M6不得写FlightMode/Authority，M7不得自行选择返航/降落模式。

### 状态模型

M4 QUAD Policy使用五个正交状态域。`PREARM_CHECK`是派生检查流程，不是FlightMode；`TERMINATED`不作为与Arm/Mode并列的万能状态。

| 状态域 | 唯一Owner | 合法值 |
|---|---|---|
| `ArmState` | M4 | DISARMED、ARMING、ARMED、DISARMING |
| `FlightMode` | M4 | NONE（DISARMED/未授权）、MANUAL_RATE、MANUAL_ATTITUDE、ALT_HOLD、POS_HOLD、AUTO_MISSION、AUTO_RETURN、AUTO_LAND、EMERGENCY_LAND |
| `Authority` | M4 | NONE、PILOT、MISSION、GCS_SUPERVISED |
| `FailsafeLevel` | M4 | NORMAL、DEGRADED、ACTION_REQUIRED、TERMINAL |
| `MissionState` | M4 | IDLE、LOADED、RUNNING、PAUSED、ABORTED、COMPLETED |

`PreArmCheckResult`输出聚合mask/首个拒绝原因，逐项结果经FCU_PREARM_STATUS发布。Authority表示普通操作权归属；SAFETY不是Authority枚举值，而是对所有普通请求生效的强制约束。Companion永远是ADVISORY，不拥有飞行Authority。

M4内部LandDetector唯一发布02定义的`LandedStateSnapshot`，FMS状态机消费。合法值为LANDED/IN_AIR/TAKEOFF/LANDING/UNKNOWN；证据不足必须UNKNOWN。不得仅凭低油门、短时零速度或单一高度读数判定LANDED。普通Disarm和AUTO_LAND完成必须要求LANDED及稳定dwell；实机地面接触证据未提供时固定UNKNOWN，相关自动完成/普通Disarm不成立。Host/SIL使用显式fixture：ground_contact=CONTACT、|v_D|≤0.15m/s、|a_D|≤0.5m/s²连续2s才LANDED；|v_D|>0.3m/s或ground_contact=NO_CONTACT持续200ms即IN_AIR；其余UNKNOWN。该fixture不导入实机Profile。该子模块只消费既有NavigationSnapshot/ActuatorStatus等外部接口，不修改INS内部实现。

M4 持有围栏并发布 `ProductGeofenceSnapshot`，M5 只读。围栏版本、坐标系、导航原点、有效期、安全缓冲和几何都必须有效，否则拒绝依赖围栏的任务。FMS 提供初始化前安装编译配置的 `fms_configure_product_geofence`，当前 Runtime 尚未安装量产围栏。配置布局和安装契约见 [02](02_接口契约与公共数据规范.md)。

### 权限仲裁

- M1只报告RC/GCS/Companion链路事实和原始OperationRequest/OperatorInput，不授予权限、不选择RTL。
- M4唯一生产AuthorityStatus、AuthorizedOperatorInput、VehicleDirective和ActuationPermit；唯一决定FlightMode/Failsafe/MissionState。
- M5只执行M4授权任务并生成MotionReference；不授予权限、不改变飞行模式。
- M6只消费有效NavigationSnapshot、MotionReference、VehicleDirective和ActuatorCapability，输出物理ActuatorDemand；不决定返航/降落。
- M7只做Permit/epoch/TTL/执行器范围/变化率复核、协议输出和本地故障保护；不做控制分配。
- 硬件电气Kill若真实存在属于独立硬件安全链；当前项目尚无已核验的原理图证据，软件不得宣称已具备物理Kill/BKIN。

权限/安全仲裁顺序：已验证的硬件电气保护（若硬件确实存在）→ M7本地输出边界保护 → M4强制Failsafe/SafetyEnvelope → 导航/姿态/执行器能力门控 → 明确Pilot takeover → 已授权Mission → GCS任务请求 → Companion建议。RC恢复不自动接管；人工接管默认锁存，摇杆回中不自动恢复AUTO。GCS心跳不能掩盖RC丢失，RC有效也不自动授予GCS控制权。

### 状态转换

1. DISARMED收到有效Arm请求后进入ARMING；只有PreArmCheck全部必需项通过且M7报告输出就绪，才进入ARMED。失败保持DISARMED并返回具体拒绝原因。
2. FlightMode只在当前ArmState、导航能力、执行器能力和SafetyEnvelope允许时切换；POS_HOLD/AUTO_MISSION必须有有效位置/速度能力与匹配Origin；AUTO_RETURN另要求Home有效，只有引用相对Home高度的普通任务才额外要求Home。
3. AUTO_RETURN期间RC恢复但没有明确接管动作时继续AUTO_RETURN；明确接管后M4递增authority_epoch并进入对应人工模式。
4. Pilot接管后保持锁存；摇杆回中不自动恢复任务。再次进入AUTO必须有新的显式请求、重新校验任务/轨迹/Home/围栏和Epoch。
5. RC失联由接收机failsafe或QUAD Profile唯一参数`rc_lost_timeout_us`触发；该参数必须依据实际接收机帧周期、漏帧行为和failsafe输出实测确定，未取得证据前为`SOURCE_EVIDENCE_PENDING`，不得把300ms冻结为飞行阈值。Flight.xlsx与05已统一名称ELRS；准确接收机型号/串口帧协议仍待BOM和抓包确认。GCS/Companion丢失不自动改变模式，除非当前任务明确依赖该链路并由M4策略决定。
6. FailsafeLevel与FlightMode分开更新；TERMINAL进入后锁存，只有落地/解锁状态满足维护清除条件并通过完整健康检查后才允许清除；不得在空中自动回到NORMAL。TERMINAL不自动等于电机归零。四旋翼空中输出策略必须由危险分析定义，禁止通用Permit过期即关闭电机。

#### 状态迁移表

| 状态域 | 当前状态 | 事件/守卫 | 新状态 | 强制副作用 |
|---|---|---|---|---|
| ArmState | DISARMED | ArmRequest且PreArm检查启动 | ARMING | 锁存请求来源；输出仍保持未解锁 |
| ArmState | ARMING | 所有必需检查通过且M7 ready | ARMED | 递增相关决策序号；启用已授权控制链 |
| ArmState | ARMING | 任一必需检查失败/超时 | DISARMED | 返回原因码；不部分解锁 |
| ArmState | ARMED | DisarmRequest或策略要求地面停机 | DISARMING | 进入受控停机流程；不绕过M7 |
| ArmState | DISARMING | 输出状态确认安全停机 | DISARMED | 清除普通Authority和活动Permit |
| Authority | NONE/MISSION/GCS_SUPERVISED | 明确有效Pilot takeover动作且RC新鲜 | PILOT | M4递增authority_epoch；任务按策略暂停/中止 |
| Authority | PILOT | 摇杆回中/RC恢复 | PILOT | 保持接管锁存，不自动切回AUTO |
| Authority | PILOT | 显式释放人工控制且任务重新校验通过 | MISSION或NONE | M4递增authority_epoch；新Directive/Permit |
| MissionState | IDLE | 已验证Mission原子提交 | LOADED | 保存mission_id/hash/profile hash |
| MissionState | LOADED | 显式Start且M4授权 | RUNNING | Authority=MISSION（若无Pilot takeover） |
| MissionState | RUNNING | Pause请求/可恢复故障 | PAUSED | 冻结任务进度，轨迹按TTL失效策略处理 |
| MissionState | PAUSED | Resume且全量重验通过 | RUNNING | 新Directive/reference epoch |
| MissionState | RUNNING/PAUSED | Abort/Clear/不可恢复任务错误 | ABORTED/IDLE | 清除活动任务引用，禁止复用旧轨迹 |
| FailsafeLevel | NORMAL | 可降级故障/单源异常 | DEGRADED | 发布健康原因和能力降级 |
| FailsafeLevel | DEGRADED | 需要M4主动动作 | ACTION_REQUIRED | M4选择返航/降落/人工接管等策略 |
| FailsafeLevel | 任意非TERMINAL | 不可恢复安全条件 | TERMINAL | 按产品安全包线执行；不等价于电机立即归零 |

所有状态迁移在M4单线程/事件序列化上下文内提交。

#### 地面停机证书

`ARMED → DISARMING → DISARMED` 是 FMS 状态机的受控停机状态迁移；当前证书 producer 采用更严格的签发条件，并不是在刚进入 DISARMING 时就签发。`fms_build_ground_stop_certificate()` 只接受 `LANDED + DISARMED`、`output_policy_id=2 (SIM_CONTROLLED_STOP)`、新鲜且 epoch 匹配的 M4 DecisionEvent，以及同一 FMS 输出中已撤销的 M4 Permit。当前只为“首次参考超时地面上锁”和“显式 Disarm”两类决策签发；空中 failsafe 撤销绝不生成地面 ramp。证书的 `lifecycle` 当前固定为 `LANDED`，有效期 200 ms；虽然公共类型和 M7 guard 接受 `DISARMING` 枚举，当前 producer 尚未发出该值。

M4 `task_mission_step()` 将证书写入 ControlBundle；当前 FMS 输出不符合签发条件时清除缓存，无新输出时只允许原始租约自然到期。M7 `task_actuator_step()` 只有在 `actuator_guard_ground_stop()` 接受证书后才抑制队列中的 M6 Demand；接受后由输出守卫独占帧、执行有界 ramp，驱动异步完成轮询确认后发布 receipt，零目标 receipt 才锁存 DISARMED。该实现只适用于 Host/SIL `SIM_CONTROLLED_STOP`；H723 使用 `BENCH_INHIBIT`，物理输出保持禁止。Host/SIL 通过不能替代 H723 输出时序、ESC 响应、HIL 或飞行验收。

参考/Permit切换规则唯一引用02：M5候选READY足以供M4签发匹配Permit，M6在READY+匹配Permit下可执行，M5随后确认ACTIVE，不能互相等待ACTIVE。普通重规划可维持原有效bundle至新bundle完整提交；安全撤销立即发布，新旧epoch不得混用。

首次地面解锁可先签IDLE_ONLY scope的短lease（reference_epoch=0），M7只执行已验证地面arming-idle策略，不接受M6控制Demand。收到候选READY且全套条件有效后再签CONTROL_ACTIVE scope、非零reference_epoch的Permit；Takeoff/运动任务必须等该链路建立。每次IDLE_ONLY lease≤25ms，仅凭新鲜地面证据续租；自ARMING请求起绝对100ms内未建立CONTROL_ACTIVE或失去LANDED证据，拒绝运动并按地面受控Disarm/产品策略处理，不无限续租IDLE_ONLY。空中模式切换先准备可用参考再提交普通模式；必须立即撤销的安全事件优先撤销，随后执行已批准SAFE_ACTION，不能用等待新参考来延长旧权限。

首次地面握手中，M6在收到首个有效CONTROL_ACTIVE后才能产出有效ControlCapability。M4在地面且尚未建立控制链路时允许等待首帧，仍执行首参考超时和执行器故障检查。仿真策略主动撤销旧运动参考时，允许在两个许可周期内等待匹配的新参考及控制能力；此间 M7 拒绝旧 Demand。缺失控制能力在等待窗口结束后触发终止。显式报告的控制故障在等待期间同样触发终止。

仿真机体和控制参数见 [08](08_产品配置插件与参数管理.md)。

PC 端 FMT-SIM 联机走通信层的仿真适配。HIL 模式通过回环 UDP 接收 `FMT_EXTERNAL_STATE`，由 Host 测试入口转换为合成传感器样本，估计器仍按原路径运行。上行仅将 M7 实际提交的四路虚拟电机值转换为 `HIL_ACTUATOR_CONTROLS`。过期状态停止供样并发送虚拟停机。SIH 模式单独接收 `HIL_STATE` 位姿用于显示。

对外先发布一致的状态快照，再发布新Directive/Permit。状态快照包含同一boot_id和对应Epoch，禁止多个模块分别维护“当前飞行模式”副本。

### 解锁检查

检查表中CONTROL_MODEL同时检查NMPC 的悬停可行性 `T_min ≤ m*g ≤ T_max`，不满足返回CONTROL_REASON_MPC_HOVER_OUTSIDE_APPROX_DOMAIN。基于NONE障碍能力的普通任务只在明确不要求避障时允许，要求避障的任务拒绝；当前没有目标/安全证据时不宣称Flight模式已开放。

PreArm Check ID 使用稳定注册表，不允许按位号临时重排：PLATFORM_READY、IMU_READY、ESTIMATOR_ATTITUDE、ESTIMATOR_POSITION（按模式要求）、RC_INPUT（按模式要求）、ACTUATOR_OUTPUT_READY、BATTERY_ENERGY、BARO_HEIGHT（按模式要求）、GNSS_HOME_ORIGIN（按模式要求）、COMPASS_HEADING（按模式要求）、CONTROL_MODEL、CONTROL_SOLVER、SAFETY_ENVELOPE、GEOFENCE（按模式要求）、STORAGE_EVENT_LOG（按安全策略）。每项结果包含PASS/FAIL/WARNING、reason_code、evidence timestamp、适用模式和恢复条件。Arm请求必须绑定最新check_epoch；过期PreArm结果不得用于解锁。SD卡不可用不自动阻止基础手动飞行；关键事件存储失效按产品安全策略降级。

`COMPASS_HEADING`为既有稳定PreArm Check ID，名称保留以兼容注册表；在KF-GINS_QUAD中其语义是“估计器航向能力满足当前模式门限”，不是要求BMM350必须在线。磁力计可按质量策略关闭；只有其他经过验证的航向来源仍满足`heading_std_rad`与新鲜度门限时，位置相关模式才可通过。

**KF-GINS_QUAD导航能力门控：** M4只根据02号`NavigationCapability`的能力mask/聚合标准差字段，以及`NavigationSnapshot`中公开的`attitude_std_rad[]`、`position_std_m[]`、`velocity_std_mps[]`、数据年龄、`origin_id/state_epoch`和Home有效性进行模式/任务门控；禁止读取22维协方差或KF-GINS私有状态。姿态稳定模式要求有效姿态/角速度；定高/垂向任务要求有效垂向能力；位置保持/航迹/位置RTL要求水平位置、速度、航向/姿态、Origin和不确定度全部满足QUAD_X4 Profile门限。BMM350磁航向辅助可以关闭，但关闭后必须由其他有效航向能力满足门限；单天线GNSS course不得被当作机体yaw。GNSS失锁后能力随协方差增长而退化，M4根据当前能力选择限制/保持/返航/降落，不得因INS仍在传播就认为位置有效。

Home 作为当前飞行的固定起飞点。已解锁时，M4 用新鲜且满足位置保持门限的导航证据续期，保持捕获位置、时间、标识与修订号。Origin 或 state epoch 变化立即使旧 Home 失效。连续缺少续期证据达到策略期限时 Home 过期，恢复导航后需重新授权捕获。

任务成功后在位置保持阶段收到普通返航请求，M4 接受并准备返航。当前保持参考需要匹配有效控制许可，且 M6 在许可生效后报告有效控制能力。导航三轴速度范数小于 0.15 m/s、加速度范数小于 0.4 m/s² 连续 1 s 后，M4 才撤销保持许可并切入返航。准备限时 6 s，超时报告失败并保持原模式。飞手接管、强制安全动作、Home 或模式失效取消准备。强制失联和能源动作按既有优先级执行。该判据使用飞控估计与能力，仿真真值仅用于验收。

接地确认需新鲜接地证据、有效水平及垂直速度和垂向加速度。水平速度不超过 0.20 m/s、垂直速度绝对值不超过 0.15 m/s、垂向加速度绝对值不超过 0.5 m/s² 持续满足原接地停留时间后确认 LANDED。证据丢失、反弹或滑移在当周期清除 LANDED 及停留时间，解除解锁和着陆完成均使用重新确认的状态。

平坦 Host/SIL Profile 对 FMT-SIM 帧间推力和接地震荡使用同一份运动证据。按有效导航的 State Time，使用三轴速度与其 250 ms 一阶滤波值之差除以时间常数，估算持续加速度。返航与接地沿用上述速度、加速度门限和停留时间。接地证据逐周期判断。原始加速度范数超过 6 m/s²、导航证据失效、时间回退、State Time 间隔超过 100 ms 或 boot/time/state/origin 变化时重置估计并清除稳定计时。连续积累至少 250 ms 新导航证据后才重新计时。实机策略继续使用原始判据，直到有接地及飞行数据支持独立整定。

普通地面站起飞、降落和返航请求与 SET_MODE 一样服从显式飞手接管锁存。命令去重同时比较命令码和载荷。长操作的进度和结束结果更新回执缓存，认证来源可用新鲜报文重取最近结果，原请求的执行时限约束首次执行。

**门限归属与判定规则：** 导航能力的数值门限由C维护的QUAD_X4 FMS Safety Policy定义，不由KF-GINS内部硬编码，也不放入`estimator_tuning.yaml`作为普通滤波调参项。Policy至少固定以下门限：姿态/航向/水平位置/垂向位置/水平速度/垂向速度最大标准差、NavigationSnapshot最大age、允许的Origin/Home状态、各能力的进入/退出滞回和dwell。每种模式分别声明必需能力：MANUAL_RATE要求有效角速度及该产品允许的姿态门控；MANUAL_ATTITUDE要求姿态/角速度；ALT_HOLD再要求垂向能力；POS_HOLD要求水平位置/速度/航向；AUTO_MISSION增加有效当前项token/GuidanceFeasibility/Reference；AUTO_RETURN增加Home/Origin和返航路径能力。AUTO_LAND/EMERGENCY_LAND还必须满足已批准的垂向/着陆证据策略，缺项拒绝该自动模式。未配置或未验证的门限按fail-closed处理：对应自动/位置模式不可用，但不阻止基础手动模式。门限值必须由数据集、SIL/HIL和受控飞行证据确定，不得由M3算法Agent自行放宽。

## 3. Failsafe 场景决策矩阵

### 适用范围

本文件定义 QUAD_X4 首版 Aerial FMS 的场景策略原则。具体阈值和动作由 Aerial FMS Policy、接收机 Link Supervision 契约及车辆能源/能力安全分析确定；这些是受控安全策略，不是普通工程调参项。表中“建议动作”是决策顺序，不替代实测危险分析。

### RC / 操作员场景

| ID | 场景 | 必须检查 | 默认策略 | 禁止行为 |
|---|---|---|---|---|
| RC-01 | MANUAL/ASSISTED 中 RC 失联 | 接收机 failsafe、帧时效、导航能力、Home、能源、路径、围栏 | 满足返航条件则 RTL；否则按剩余能力定高/姿态稳定/受控降落 | 无位置能力时盲目生成 RTL |
| RC-02 | AUTO_MISSION 中 RC 失联 | 任务是否允许无人监督、Home、能源、围栏、障碍物 | 默认暂停/中止任务并评估 RTL；只有明确配置且风险证明允许才继续任务 | 默认无限继续任务 |
| RC-03 | RTL 中 RC 仍丢失 | 当前状态、返航可行性、能源、执行器能力 | 继续 RTL；条件变化时从当前位置重新规划 | 复用失效旧轨迹 |
| RC-04 | RTL 中 RC 恢复、摇杆中位、模式开关仍 AUTO/RTL | Link 恢复稳定、输入新鲜、模式开关 | 继续 RTL；不恢复 Pilot Authority | 把 link recovered 当 takeover |
| RC-05 | RTL 中 RC 恢复、模式开关明确切到 Pilot/Assisted | 链路稳定、导航能力、能源/围栏/阶段、安全接管允许 | M4 显式授权，增加 authority_epoch，进入所选人工/辅助模式 | M1 或 M5 直接接管 |
| RC-06 | 接管后摇杆回中 | 当前 Pilot 模式、导航能力、模式开关 | 默认保持 LATCHED Pilot Authority；中位按当前模式解释 | 自动恢复 RTL/原任务 |
| RC-07 | 摇杆接管手势抖动/噪声 | deadband、dwell、帧质量、开关状态 | 未满足连续确认不接管；使用滞回 | 单帧偏移触发接管 |
| RC-08 | Pilot 接管后再次 RC 失联 | 当前人工/辅助模式、当前位置、能源、Home、导航能力 | 重新执行 RC Loss Policy，从当前状态决策 | 无条件重放最初 RTL 轨迹 |
| RC-09 | RC 链路恢复但无人工接管直到到达 Home | RTL 轨迹和终点可行性、能源、着陆能力 | 继续 RTL；终点按 LAND_IF_VALID / 有限保持 / 替代降落策略 | 因等待超时切回手动或无限悬停 |
| RC-10 | Pilot 接管时电量已 critical | 能源、着陆点、围栏、控制能力 | 允许飞手在安全边界内选择更合适降落点，但不得取消强制能源安全动作 | 允许普通手动命令无限延迟迫降 |

### GCS / Companion 场景

| ID | 场景 | 默认策略 |
|---|---|---|
| COM-01 | GCS 丢失、RC 正常 | 不触发 RC Loss；拒绝过期 GCS 命令，当前模式按监督依赖策略继续/中止 |
| COM-02 | RC 丢失、GCS 正常 | 仍按 RC Loss Policy；GCS 在线不自动成为 Pilot |
| COM-03 | RC/GCS 同时丢失 | 按 RC Loss Policy，同时停止依赖实时地面监督的任务 |
| COM-04 | Companion heartbeat丢失 | 立即使外部地图/障碍/路径建议过期；H723本机Guidance继续，必要时由M4选择安全模式 |
| COM-05 | Companion数据恢复但reset_counter/origin改变 | 不续用旧建议；先处理state reset/origin变更，再由H723 M5重新验证/规划 |
| COM-06 | GCS 命令重放/过期/未认证 | M1 拒绝，M4 不改变状态，记录审计事件 |

### 导航能力场景（仅消费INS外部能力接口）

| ID | 场景 | 能力变化 | FMS 策略原则 |
|---|---|---|---|
| NAV-01 | GNSS 丢失，其他位置源可用 | GNSS source degraded；位置能力按其他源重新评估 | 任务可行则限能力继续，否则 RTL/降落 |
| NAV-02 | GNSS 疑似 spoof/jamming | GNSS 位置/速度可信度降低或拒绝 | 不使用可疑 GNSS 位置执行 RTL；检查其他来源、Home 和围栏 |
| NAV-03 | 磁力计受干扰 | 航向能力退化，其他能力可能保持 | 不将其等同于全导航失效；限制依赖绝对航向的任务 |
| NAV-04 | 气压计异常 | 高度能力降级 | 评估 range/GNSS 等替代；不直接判定位置失效 |
| NAV-05 | 单个 IMU 故障且冗余 IMU 可用 | 估计器切换/重初始化，短时能力退化 | 降低机动、检查姿态解稳定性；必要时降落 |
| NAV-06 | 所有姿态 IMU 失效 | 姿态/角速度估计无效 | 进入产品紧急处置；软件不承诺继续稳定飞行 |
| NAV-07 | VIO reset/重定位 | state_epoch/origin 改变 | 暂停依赖旧轨迹的控制，重新建立参考；FMS 评估是否继续任务 |
| NAV-08 | 单次 GNSS innovation 超限 | 当前观测拒绝 | 不直接永久隔离 GNSS；等待多证据判断 |

### 运动/控制/执行器场景

| ID | 场景 | 默认策略原则 |
|---|---|---|
| DYN-01 | 突发阵风，传感器本体健康，多源支持真实运动 | M6 尽力恢复跟踪并报告余量；M4 可限速/限倾角/退出任务/降落，不隔离健康传感器 |
| DYN-02 | 碰撞/鸟撞疑似 | 标记 IMPACT_SUSPECTED；检查结构振动、IMU 饱和、执行器反馈和控制能力；必要时尽快降落 |
| DYN-03 | 持续模型失配 | 限制模型适用域外机动，切换经过验证的控制模型/备用控制；M4 决定任务降级 |
| DYN-04 | MPC timeout/infeasible | 拒绝本次结果，切已验证 fallback；不无限期沿用旧 MPC 输出 |
| DYN-05 | 电机输出饱和但反馈正常 | 识别 CONTROL_LIMITATION；降低轨迹要求/速度/倾角或退出任务 |
| DYN-06 | 电机/ESC响应异常 | 当前Profile反馈能力为NONE时只能报告响应可疑/不可观测；不得直接确认单电机失速。具备独立反馈且通过验证后，才可升级为故障确认 |
| DYN-07 | 电池低 | 告警、限制任务/返航评估，按能源模型决策 |
| DYN-08 | 电池 critical | 进入强制能源策略；飞手仍可在安全边界内改变降落地点，但不能取消安全约束 |
| DYN-09 | 地理围栏接近/越界 | M4 Safety Policy 限制/拒绝冲突指令，M5 生成边界内可行轨迹 |

### 恢复和解除 failsafe

- `LINK_RECOVERED` 只更新链路事实，不自动清除 `FAILSAFE_ACTIVE`。
- `SENSOR_RECOVERED` 需要源级 probation，不自动恢复旧导航状态/旧任务。
- `NAV_VALID` 恢复后，M4 仍需重新检查 Home、任务、轨迹、能源、围栏和控制能力。
- Failsafe 清除必须由 M4 产生 DecisionEvent，说明触发原因已消失、能力满足和新模式为何安全。
- 自动任务恢复必须新建 directive/authority epoch；旧轨迹不得自动复活。
- 当前 QUAD_X4 策略在解锁期间锁存已确认的 `ENERGY_CRITICAL`。电量回弹、能源报文过期或与 RC 丢失叠加时，继续强制降落；自动降落已经可行时，单纯 RC 丢失也不切换到返航。当前策略尚未提供安全边界内的迫降点人工调整，普通运动命令与模式开关不能取消迫降。只有已验证接地并上锁后才可在新的解锁周期重新评估能源。已锁存的 TERMINAL 在满足维护清除条件前拒绝 ARM。
- M5 对当前返航指令的明确不可行结果触发降级。M4 校验 authority/directive/state/origin 和 reference 对应关系，转入具备导航能力的降落策略。旧指令的不可行结果不能影响当前返航；失联持续时，避免重复选择已拒绝的返航。
- ARM 使用上一份已发布的预检 epoch，同时重新检查本周期输入。新发生的能源、链路、导航或执行器故障按当前必需项拒绝请求，严重 FaultSummary 同样拒绝。落地/返航操作离开对应模式时，结束被中断的命令跟踪并报告取消。
- Host/SIL 已建立控制后的受控模式切换立即撤销旧许可。最多等待两个许可周期以建立新参考与控制能力，重复切换不延长窗口。不可控、执行器故障、时间/状态 epoch 变化仍按各自的保护判据处理。M7 在等待期间逐帧执行原有许可校验。实机输出策略按目标证据另行验证。

### 验证

每个场景都应有正常路径、边界路径和失败路径；验证 mode/authority epoch、消息有效期、轨迹/current_item/execution_token epoch、参数hash、状态转移、告警/日志、执行器输出和最终能力。没有实测依据的阈值保留 TBD，不能在测试中临时调到“通过”。

## 4. 通信与审计

### 拓扑和端点

- RC：USART3/115200，独立输入M1 RC Adapter，不经过MAVProxy/MAVSDK；实际接收机型号/协议以BOM和抓包确认为准。
- FCU数传：USART2/MAVLink 2/115200，接入M1 MAVLink Gateway。
- Companion临时占位：USART1/MAVLink 2/115200，与Debug/FinSH互斥；Companion断开不影响H723本机M5基础功能。
- MAVSDK：地面端或Companion上的高层客户端，不是FCU内部模块。
- MAVProxy：地面/Companion主机侧MAVLink路由器，负责多Master/多Out/UDP fan-out；不进入飞控实时闭环，不拥有Authority。

推荐地面侧：`FCU USART2 ↔ 数传链路 ↔ MAVProxy Router ↔ QGC / MAVSDK Application / Recorder`。如果QGC或MAVSDK直连FCU，则作为独立Gateway endpoint登记；禁止MAVProxy形成回环、重复转发风暴或把地面路由状态当作飞行权限。

MAVProxy路由配置必须保持有向无环：输入master不得作为自己的output回送；两个Router不得互相全量转发形成环；QGC、MAVSDK、Recorder使用不同的UDP endpoint/端口并在部署配置中登记。Router只负责转发和路由状态，不做命令授权；FCU Gateway按source system/component白名单和命令策略最终过滤。冗余master切换必须避免同一命令被两条路径重复执行，非幂等操作使用OperationRequest ID/mission transaction ID去重。

### 当前地面站命令

USART2 接收路径校验帧长度、CRC、源地址和目标。MAVLink 2 不兼容位包含签名标志时拒绝该帧。台架允许公开参数读取、受控参数写入、校准及原生 RTCM 注入；RTCM 注入需要当前 DISARMED 并处于禁止输出模式。飞行命令与任务上传会收到拒绝，普通参数事务不能改写围栏或执行器映射。

经授权的运行时请求由 FMS 对时效、任务 epoch、请求者和操作状态进行校验。任务上传需要分片完整性、容量和事务绑定。FMS 发布与当前航点及执行 token 匹配的 `AuthorizedMissionSnapshot`，由 M5 生成参考。命令 ACK 与任务完成状态分别发布，详见第 12 节。

### 签名链路准入

正式远程控制需增加端点密钥、来源认证、防重放与掉电恢复。密钥不进入日志或普通参数。中继须原样转发签名帧。链路序号仅用于丢包统计。重启后缺少可证明的会话连续性时，由受控有线维护恢复授权。

### 地面站状态上报

标准MAVLink消息首版频率：

| 消息 | 频率/触发 | 主要内容 |
|---|---|---|
| HEARTBEAT | 1Hz | 系统类型、飞行器状态、模式 |
| SYS_STATUS | 1Hz | 系统/传感器健康摘要 |
| BATTERY_STATUS | 1Hz | 电压、电流、电量 |
| ATTITUDE_QUATERNION | 10Hz | 姿态四元数、角速度 |
| LOCAL_POSITION_NED | 10Hz | 本地位置/速度 |
| GLOBAL_POSITION_INT | 2–5Hz（有有效全球位置时） | 全球位置、高度、航向 |
| GPS_RAW_INT | 2Hz（GNSS启用时） | GNSS fix/卫星/精度 |
| ESTIMATOR_STATUS | 2Hz | 导航估计器健康 |
| VFR_HUD | 2–5Hz | 高度、速度、爬升率 |
| EXTENDED_SYS_STATE | 1Hz/状态变化 | 着陆/飞行阶段 |
| HOME_POSITION | 建立/更新/清除时 | Home位置 |
| MISSION_CURRENT | 1Hz/航点变化 | 当前任务进度 |
| AUTOPILOT_VERSION | 连接时/请求时 | 固件、能力和版本 |
| STATUSTEXT | 事件触发 | 人类可读告警/诊断摘要 |

FCU Dialect 定义 14 个私有消息：`FCU_OPERATION_STATUS`、`FCU_NAV_STATUS`、`FCU_SENSOR_HEALTH`、`FCU_CONTROL_STATUS`、`FCU_ACTUATOR_STATUS`、`FCU_LINK_STATUS`、`FCU_STORAGE_STATUS`、`FCU_RESOURCE_STATUS`、`FCU_TIME_STATUS`、`FCU_EVENT`、`FCU_PREARM_STATUS`、`FCU_RC_INPUT_STATUS`、`FCU_BUILD_INFO`、`FCU_SENSOR_METRICS`。其中PREARM_STATUS提供逐项检查ID/结果/原因/检查版本；RC_INPUT_STATUS提供帧新鲜度、质量和failsafe；BUILD_INFO提供Firmware/ABI/Profile/参数集标识。SENSOR_METRICS 提供逐字段有效的衍生诊断，GNSS 星座计数使用独立的更新时间。消息 ID 43000–43013 的当前编译布局保留在 `middleware/protocol/mavlink/fcu_mavlink_layout.h`，`wire_generation.json` 记录布局来源与生成信息。当前仓库未保留可复现的私有 Dialect 生成输入链，因此14条消息清单仅描述现存编译布局，不等于协议源文件可在仓库内再生成。修改消息 ID、字段或 CRC_EXTRA 前，必须先建立受控协议源并重新核验；在此之前不得宣称协议生成闭环已完成。

原始1kHz IMU、KF-GINS_QUAD内部协方差、MPC矩阵、完整地图Cell和高频调试数据默认写SD，按需导出，不持续通过115200链路发送。

### 115200带宽与拥塞策略

115200 baud、8N1理论字节上限为11520 B/s。持续遥测预算初始不超过理论上限60%（6912 B/s）。私有消息目标合计不超过 3500 B/s，标准消息、ACK 和突发事件保留至少 2500 B/s。实际预算按每条消息`payload + MAVLink header/checksum + 可选13B签名`计算，并用真实Dialect生成帧测量。拥塞顺序：丢弃P3调试/日志→降低P2常规遥测→保留P1 HEARTBEAT/ACK/安全状态；任何网络拥塞不得阻塞RC、M4、M6或M7。

### 事件与安全审计

每次Arm/Disarm、FlightMode变化、Authority变化、Failsafe变化、Mission提交/启动/中止、命令拒绝、签名/重放失败、Permit/Demand Epoch不匹配都记录结构化事件，至少包含事件ID、source、reason、monotonic时间、旧/新状态和关联Epoch。遥测发送失败不影响本地事件记录。

### 命令字段、结果和资源边界

所有字段以02 ProductOperationPayload.valid_mask显式存在；未声明/不允许字段必须零，非有限/越界拒绝。ARM必需PREARM_EPOCH；SET_MODE必需REQUESTED_MODE且在0..8枚举内；TAKEOFF必需ALTITUDE_ABOVE_HOME（>0且包线内，Home有效）；SET_HOME必需TARGET_NED（与当前Origin匹配）且DISARMED；MISSION_COMMIT必需MISSION_ID+MISSION_TRANSACTION+非零mission_hash并匹配上传source/session；START/PAUSE/RESUME/ABORT/CLEAR必需MISSION_ID、VALID_MISSION_EPOCH置位且mission_epoch非零并等于M4当前任务epoch（bit8清零、epoch=0或同mission_id旧epoch一律拒绝，记reason并保留当前任务）；SETTINGS_AUTHORIZE必需SETTINGS_TRANSACTION且有维护权限；LAND/RETURN/DISARM无位置字段。未支持的payload组合返回INVALID_ARGUMENT，紧急终止不能伪装普通DISARM。

M1只在认证成功后分配source_id/session，session在换key/重建维护身份时新建且不复用；request_id为该session递增uint32，耗尽换session。32 项固定去重缓存记录键、命令码、规范化载荷字节、阶段/结果与 ACK 路由；保留60s，满时拒绝新非幂等操作，不逐出运行中的请求。CommandAck.Header.source_id为发布者M4，request_source_id/source_session_id回显请求方。MAVLink8bit seq与confirmation字段均不是完整事务ID：普通standard command同一source/session/command只允许一项运行，参数一致重传关联原request_id；完成后60s内相同参数视为重传，重新执行需显式本项目request_id协议/新会话。MISSION协议使用其staging transaction；禁止以payload时间戳猜唯一性。

同时最多4个长操作tracker，request入队TTL≤1s，M4首次处理超期拒绝；运行deadline单独为ARM100ms、DISARM2s（地面策略）、MISSION_COMMIT1s、其余长运动120s或任务明确更小的受控deadline。IN_PROGRESS每1s一次，超期先撤销关联授权并报FAILED/TIMEOUT；已有实时安全动作不因ACK失败而停止。Takeoff完成需已授权模式且高度误差≤0.2m、|v_D|≤0.2m/s保持1s（Host/SIL fixture）；LAND完成需LANDED，RETURN完成需到达当前Home token且终端动作完成。实机这些数值由verified policy提供，否则相应长运动UNSUPPORTED。SET_MODE/任务提交/启停的成功仅表示状态原子提交，任务到达另由MissionStatus报告。

PreArm ID按上述检查表次序固定0..14，禁止重排；状态0UNKNOWN、1PASS、2FAIL、3WARNING。mask bit=id，required_mask由请求模式决定，UNKNOWN/FAIL的必需项一律拒绝。FCU_PREARM_STATUS每条携带单项ID/state/reason/evidence_time/mode_mask/recovery_condition，不声称PreArmCheckResult结构本身包含15份detail。FCU_BUILD_INFO携带完整SHA256分片；遥测hash字段不能替代完整发布manifest。

五状态域枚举按本章表列顺序从0起固定，LandedState等以02显式C枚举为准。first-reference绝对100ms超时独立于25ms许可租约，FMS任务不得阻塞等待M5；ARMING期间软件保持抑制输出，BENCH_INHIBIT在所有状态均不使能物理输出。

签名使用[官方Signing规范](https://mavlink.io/en/guide/message_signing.html)的48bit/10µs时间戳及(system,component,link)流防重放。当前无可信跨掉电高水位/密钥保护证据，H723默认REMOTE_MUTATION=DISABLED；只读非敏感遥测可用。重新启用必须有可信时钟/持久高水位方案的目标证据，或地面本地换新key并重建source_session。不得发明不在协议中的“自动可信握手”。
