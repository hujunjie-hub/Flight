# 飞行管理与安全决策

**先分清三个输出**。`VehicleDirective` 指定下一步做什么，`SafetyEnvelope` 限定能做到什么程度，`ActuationPermit` 授权特定参考能否送入输出链。三者由 M4 决定，M5、M6 和 M7 各自检查自己消费的版本和期限。

## 1. 当前有哪些输入

| 来源 | 当前运行路径 | 读取入口 |
|---|---|---|
| 原生 RC／USART3 | 接收 CRSF，向 M4 同步发布校准后的操作输入与链路视图。操作帧超过 60 ms 或上行链路质量不可用时撤销输入。 | [task_rc.c](../applications/tasks/communication/task_rc.c) |
| 数传／USART2 | MAVLink 2 遥测和台架维护。启用 `FLIGHT_GCS_SIGNING` 并配置凭据后，验签的地面站可上传和回读任务，并请求启动任务、返航和降落。参数写入、校准、重启及 RTCM 要求 `BENCH_INHIBIT` 与有效的 `DISARMED` 状态。延迟重启在执行时复核状态，通信任务重启时撤销旧请求。 | [task_gcs.c](../applications/tasks/communication/task_gcs.c) |
| 闭环台架与 Host/SIL | 夹具提交操作输入和链路证据，输出由干跑或仿真适配器处理。 | [task_mission.c](../applications/tasks/mission/task_mission.c) |
| 板端 HIL／Companion | HIL 从独占端口注入模拟观测。Companion 保留建议契约，当前缺少实机飞行链路。 | [HIL 说明](../doc/simulation/HIL_LINK.md) |

签名入口绑定一个地面站的系统号、组件号、链路号和凭据代次。报文必须过 CRC、验签、时间窗和持久化防重放检查才带会话身份进入任务适配器。任务提交、飞行模式和指令执行继续受 M4 状态、权限、导航和围栏约束。台架固件保留输出抑制策略。[地面站签名与任务接口](../doc/gcs/QGC_CUSTOM_BUILD.md#原生签名数传)

## 2. 一个 FMS 周期怎样运行

![FMS 周期流程](figures/fms-cycle.png)

启动会话与时钟版本先校验。飞行期间遇到不连续的 boot 或 time 上下文，FMS 撤销许可并拒绝本周期。导航 state 或 origin 变化也使已有参考绑定失效。然后执行权限仲裁与请求处理，故障策略仍可覆盖普通命令。本周期读取的制导状态来自上次规划，M4 输出先交给 M7，再供 M5 生成下一份参考。[周期执行顺序](../middleware/model/fms/quad_x4/flight_state_machine/fms.c)

拿当前位置保持举例。M4 的指令保留保持目标，安全包线限定允许的速度和推力，许可则绑定当前经检查的位置参考。若导航重建原点，即使保持的模式名称没变，旧参考的位置仍表达在旧坐标中。M4 必须重新确认参考与新上下文的绑定，下游据此判断哪份命令有效。

### 2.1 为什么要分别保存状态

| 状态维度 | 回答的问题 | 常见转换 |
|---|---|---|
| 解锁 `ArmState` | 本次能否开放输出许可？ | DISARMED → ARMING → ARMED |
| 飞行模式 `FlightMode` | 当前采用哪种控制与导航能力组合？ | POS_HOLD → AUTO_RETURN |
| 操作权限 `Authority` | 谁可以驱动当前模式？ | MISSION → PILOT |
| 任务 `MissionState` | 当前项是否执行、暂停或结束？ | RUNNING → PAUSED |
| 故障 `FailsafeLevel` | 安全策略需要限制或覆盖什么？ | DEGRADED → ACTION_REQUIRED |

接管要求新鲜 RC 和明确边沿。原生 RC 要求先稳定停留在已配置的 0 档，再切换到 1–4 中一个有效的操纵模式；两档均需稳定 150 ms。上电、换历元和链路恢复后重新确认 0 档。权限切换到 PILOT 后保持锁存，链路恢复或摇杆回中只更新输入证据。Home 保存捕获位置及其导航绑定。当前原生 Runtime 尚未安装量产围栏配置。

## 3. 从解锁到任务完成

### 3.1 解锁是两道门，首参考还有独立期限

![DISARMED 到 ARMED 的状态转换](figures/fms-arm.png)

1. 请求要绑定上次已发布的 PreArm epoch。上一结果须在 1 s 内，本周期仍重新检查证据。随后选择一个能力满足的初始模式。
2. 进入 ARMING 后检查 Home 与执行器，任何必需条件失败都回到 DISARMED。通过后形成 ARMED，轮到 M5 建立首个参考。
3. 首个有效参考的默认绝对等待窗口为 100 ms。等待时仅已确认接地才可获得 IDLE_ONLY。超期时，接地可执行地面上锁，其他情况撤销许可并触发安全动作。闭环台架可在 DISARMED 使用隔离的干跑许可。

真实接地所需证据与普通上锁见 [§5.2](#52-接地确认与地面停止)。

### 3.2 航点怎么推进

![航点推进与参考绑定](figures/fms-waypoint.png)

M4 持有航点数组、当前索引和执行令牌。M5 只能对当前授权项生成参考，M4 签发许可时核对参考的任务 epoch、航点 ID 和令牌。

到达判定中的 p 和 p_wp 分别是当前导航位置与目标航点位置，采用同一 NED 原点、以 m 表示。r_wp 是航点接受半径。v 是三轴 NED 速度，v_arrive 是策略设置的到达最大速度，均采用 m/s。第一项限制到航点的三维距离，第二项用速度模过滤高速掠过航点的情况，两项要同时成立。

$$
\lVert \mathbf p-\mathbf p_{\mathrm{wp}}\rVert_2\le r_{\mathrm{wp}}
\quad\land\quad
\lVert\mathbf v\rVert_2\le v_{\mathrm{arrive}} .
$$

有效导航首次满足两条条件时开始停留计时。后续有效检查仍满足且已到规定时长时推进。有效检查发现距离或速度出界则清计时标志。导航无效的周期暂停推进，由故障路径处理能力丢失。航点推进后当前索引和参考绑定都会变化，暂停后恢复也会重新核对权限、能力和坐标并签发新令牌。

普通返航先检查 Home、导航和路径能力。由任务或位置保持交接时，等到保持控制绑定有效再切入返航，准备最长 6 s。到达 Home 附近且确认接地才完成操作。[任务推进代码](../middleware/model/fms/quad_x4/mission_lifecycle/mission_lifecycle.c) · [返航操作跟踪](../middleware/model/fms/quad_x4/flight_state_machine/fms.c)

SIL 分段规划会记录当前目标及其任务、授权、指令和导航绑定。中间段达到位置、速度和停留条件后，推进至下一段。进入最终段后，即使短时越过 Home，也沿同一参考收敛。目标或绑定变化后才重新分段，避免重新签发中间目标而打断进近。[仿真航段规划](../middleware/model/fms/quad_x4/flight_state_machine/fms.c)

## 4. 故障怎么改变决策

### 4.1 先分级，再选择动作

故障分级只使用已通过校验的证据，并优先处理更严重的条件。能源危急在解锁期间锁存。电量回弹或信号恢复不能单独解除已启动的动作。

| 顺序 | 条件 | 结果 |
|---:|---|---|
| 1 | 已锁存终止、严重故障、空中姿态无效、执行器或控制失效 | TERMINAL，挂起任务，撤销许可 |
| 2 | 能源危急、已启用的原生电量观测失效、RC 失联、模式能力不足、自动航线或空中定点的避障参考拒绝 | ACTION_REQUIRED，选择可执行动作 |
| 3 | 链路降级、低电量或导航解降级 | DEGRADED，报告降级并按当前能力运行 |
| 4 | 无上述条件 | NORMAL |

制导拒绝须与当前引用和版本一致。首参考等待窗口在控制建立前提供有界豁免，真实故障仍可触发终止。

### 4.2 ACTION_REQUIRED 的动作顺序

![故障动作优先顺序](figures/fms-failsafe.png)

返航可用要求匹配的 Home 和位置能力，并且当前返航未被有效制导拒绝、能源危急未锁存。已可行的降落保持进行。故障恢复后，重新验证模式、任务和参考并生成新的绑定。恢复证据不直接重新开放旧许可。[故障分级与动作](../middleware/model/fms/quad_x4/operator_authority/operator_authority.c)

启用避障时，当前航线、定点或返航的避障参考被拒绝后，M4 优先交给已有授权且输入新鲜的飞手，以高度辅助或姿态模式接管。自动垂直应急降落需要可靠的姿态和垂向导航、当前有效的 Home 平面，且当前配置没有围栏。切换时撤销旧许可，M4 最多等待 50 ms 完成新参考和控制绑定。严重执行器故障与姿态失效仍立即终止，超期也锁存终止。50 ms 是软件重新绑定时限，实板输出间隔另行测量。

配置为必需的围栏缺失、Home 绑定失效或当前实测位置越界时，M4 拒绝进入自主航线和返航。此入口门禁覆盖新指令，飞行中越界的整机处置仍需配置与验证。

## 5. 许可如何交给 M6 和 M7

### 5.1 参考身份、许可租约和下游复核

![M4、M5、M6、M7 的许可与提交时序](figures/fms-permit.png)

许可在签发后至多有效 25 ms，同时不得晚于参考到期。同一绑定可续租，参考或授权语义变化使用新 epoch。

已有控制许可时，M5 产出新的可行 `READY` 参考，或现有许可不足以覆盖下次调度及交接、新鲜参考仍有效，Mission 在同一 20 ms 周期内最多立即唤醒一次 M4。交接预留 3 ms，覆盖一次调度节拍及 M4 到 M7 的许可交接。新参考须取得匹配许可才能用于输出，续签沿用原有签发和校验规则。

t_now 是签发评估时刻，t_ref,exp 是参考到期时刻，t_permit,exp 是最后可消费边界，均在同一 FCU 单调时间轴上。若签发时参考只余 12 ms，许可也只有 12 ms。若参考还余 50 ms，许可按 25 ms 到期。时限防止下游在上游停止刷新以后继续沿用旧决定。

$$
t_{\mathrm{permit,exp}}=\min(t_{\mathrm{now}}+25\,\mathrm{ms},\,t_{\mathrm{ref,exp}}).
$$

READY 参考取得匹配的有效许可即可消费，M5 随后确认 ACTIVE。M4 保留撤销直至 M7 确认该代次，期间暂停签发替代许可。送达失败时 M7 先抑制旧需求，M4 在后续周期重试。确认后，M7 保留撤销高水位以拒绝旧许可。[签发与撤销](../middleware/model/fms/quad_x4/flight_safety/actuation_permit.c)

### 5.2 接地确认与地面停止

LandDetector 要求新鲜接地证据，同时三个运动量都在下列范围内持续 2 s。证据丢失立即取消 LANDED。Host/SIL 提供显式接地证据，量产真实接地证据仍待验证。

接地候选进入确认窗口时，LandDetector 立即发布 UNKNOWN 和接地提示。采用 Home 平面的仿真着陆在此时锁定水平位置与航向，垂向沿用受限下降探测。LANDED 及停机授权继续等待完整确认窗口，制导收到 LANDED 后才锁定高度。

进入最终下降时要求水平位置误差不超过 0.15 m。参考到达 Home 平面后，车辆在最后 0.20 m 制动范围内、水平位置误差不超过 0.30 m 且满足速度判据，即可沿同一水平目标进入受限探测。接地判据仍由 LandDetector 执行。

v_NE 是水平速度向量，v_D 是 Down 速度，a_D 是 Down 运动加速度。对后两项取绝对值，表示升、降两个方向都要足够小。悬停可以满足这三项运动条件，因此流程还要求有效的接地证据。

$$
\|\mathbf v_{\mathrm{NE}}\|_2\le0.20\,\mathrm{m/s},\qquad
|v_D|\le0.15\,\mathrm{m/s},\qquad |a_D|\le0.5\,\mathrm{m/s^2}.
$$

在启用地面停机适配的 SIM_CONTROLLED_STOP 路径，显式上锁或地面首参考超时，需要可信接地、已上锁状态和匹配的撤销决策，才产生租约 200 ms 的独立证书。M7 接纳后按受控斜率降低四路推力，确认零目标帧提交后锁存。105.5 ms 是软件确认预算。真实电气保护和空中失效处置的验收见 [09](09_需求验证实施与发布管理.md)。[接地判据](../middleware/model/fms/quad_x4/flight_safety/fms_safety.c) · [停机证书](../middleware/model/fms/quad_x4/flight_safety/ground_stop_adapter.c)
