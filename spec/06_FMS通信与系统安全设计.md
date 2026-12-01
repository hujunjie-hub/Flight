# 飞行管理、通信与安全流程

M4 是模式、权限、任务和许可的唯一决策者。在 Mission 任务中串行调用。当前原生 H723 为禁止输出台架，完整接入范围见下表。

| 输入 | 当前 Runtime 接入 |
|---|---|
| 原生 RC／USART3 | CRSF 接收、校准和遥测，通信层新鲜度阈值 500 ms。FMS 所需的原生操作输入和链路视图尚未接入。 |
| 数传／USART2 | MAVLink 2 状态与台架维护。签名帧、飞行命令和任务上传拒绝。参数写入、校准、重启及 RTCM 按台架状态受限。 |
| 闭环台架／Host SIL | 夹具提交操作输入与链路证据。使用干跑或模拟输出。 |
| 板端 HIL／Companion | HIL 独占配置端口注入虚拟观测。Companion 只保留建议契约，当前缺少正式链路。 |

[RC 适配](../applications/tasks/communication/task_rc.c) · [GCS 适配](../applications/tasks/communication/task_gcs.c) · [Mission 装配](../applications/tasks/mission/task_mission.c)

## 1. 每个 FMS 周期

```mermaid
flowchart TD
    A["读取快照、请求及上周期制导"] --> B{"时钟和导航版本可用？"}
    B -->|"boot 或 time 异常且处于解锁状态"| X["撤销许可，拒绝本周期"]
    B -->|"继续处理"| C["分类链路，更新接地、Home 与模式能力"]
    C --> D["仲裁权限，按会话与请求号处理命令"]
    D --> E["故障策略，推进任务，处理 NMPC 反馈"]
    E --> F["签发、续租或撤销 Permit"]
    F --> G["更新长操作结果和 PreArm 快照"]
    G --> H["发布模式、指令、包线和回执"]
```

导航 state／origin 变化触发旧许可撤销和任务上下文重评估。飞手接管要求显式边沿和新鲜 RC，接管后保持锁存。Home 绑定捕获位置与导航版本。当前 Runtime 尚未安装量产围栏配置。[FMS 周期](../middleware/model/fms/quad_x4/flight_state_machine/fms.c)

## 2. 解锁、任务和返航

```mermaid
stateDiagram-v2
    [*] --> DISARMED
    DISARMED --> ARMING: ARM 请求合法，预检 epoch 和本周期复核通过，有可用初始模式
    ARMING --> ARMED: Home 有效，四路输出可用且无故障
    ARMING --> DISARMED: 任一必需条件失败
    ARMED --> DISARMING: 当前接地满足显式上锁
    ARMED --> DISARMED: 首参考超时且条件允许地面上锁
    DISARMING --> DISARMED: 撤销普通权限并发布地面停机决策
```

绑定的上次预检结果须在 1 s 内。ARM 后首个有效参考的默认绝对窗口为 100 ms。窗口内只有已确认接地才可获得 IDLE_ONLY。成功建立控制后，许可依赖匹配参考。闭环台架在 DISARMED 时可用隔离的干跑许可路径。

```mermaid
flowchart LR
    A["候选任务校验并提交"] --> B["LOADED"]
    B -->|"显式 START"| C["RUNNING，授权当前项和令牌"]
    C -->|"结果匹配令牌且满足导航到达条件"| D{"还有下一项？"}
    D -->|"有，换令牌"| C
    D -->|"无"| E["COMPLETED"]
    C -->|"暂停"| P["PAUSED"]
    P -->|"重新验证并分配新令牌"| C
    C -->|"中止或不可恢复错误"| X["ABORTED"]
    P -->|"中止"| X
```

普通返航先检查 Home、导航和路径能力。从任务或位置保持交接时，等待保持控制绑定，准备时限 6 s。超时结束请求，飞手接管、强制处置或绑定变化可取消准备。到达 Home 附近并确认接地后，才完成返航操作。[任务生命周期](../middleware/model/fms/quad_x4/mission_lifecycle/mission_lifecycle.c)

## 3. 失效保护的优先顺序

```mermaid
flowchart TD
    A["已解锁时评估故障"] --> B{"终止已锁存，或触发终止条件？"}
    B -->|"是"| T["TERMINAL，挂起任务并撤销许可"]
    B -->|"否"| C{"能源危急、RC 失联、模式能力不足或当前制导拒绝？"}
    C -->|"否"| H["按链路、能量和导航证据保持 NORMAL 或 DEGRADED"]
    C -->|"是"| D{"已在可行降落？"}
    D -->|"是"| L["继续降落"]
    D -->|"否"| R{"RC 失联且未锁存能源危急，当前返航可行？"}
    R -->|"是"| U["AUTO_RETURN"]
    R -->|"否"| P{"AUTO_LAND 仍可用？"}
    P -->|"是"| L
    P -->|"否"| M{"飞手权限和姿态模式仍有效？"}
    M -->|"是"| V["MANUAL_ATTITUDE"]
    M -->|"否"| T
```

终止条件包括严重故障、空中姿态不可用和执行器或控制失效。确认为能源危急后在解锁期间锁存，信号恢复和电量回弹不解除该动作。制导拒绝须匹配当前计划版本才触发。恢复自动任务须重新校验能力与授权并建立新绑定。[故障与权限仲裁](../middleware/model/fms/quad_x4/operator_authority/operator_authority.c)

## 4. 许可到输出

```mermaid
sequenceDiagram
    participant G as M5 制导
    participant F as M4 FMS
    participant C as M6 控制
    participant A as M7 守卫
    G->>F: READY、可行性、参考身份与有效期
    F->>F: 核对模式、能力、版本与令牌
    F->>A: 先提交匹配 Permit 或撤销
    F->>C: 发布相互匹配的控制计划
    Note over G,C: READY 配有效许可即可消费，M5 随后确认 ACTIVE
    C->>A: 同绑定的四路推力 Demand
    A->>A: 帧边界复核时效、撤销高水位和输出限制
    A-->>C: 已完成提交的回执
```

Permit 期限取当前时刻加 25 ms 和参考期限的最早值。相同绑定可续租，新的语义使用新 epoch。普通上锁和着陆完成均要求可信接地与稳定停留。SIM_CONTROLLED_STOP 的显式上锁或地面首次参考超时可产生独立停机证书，证书租约 200 ms。M7 接纳后受控降推，零目标帧完成后锁存。105.5 ms 是软件确认预算。真实接地、空中失效策略与电气保护待 [09](09_需求验证实施与发布管理.md) 验收。[Permit 实现](../middleware/model/fms/quad_x4/flight_safety/actuation_permit.c) · [停机证书](../middleware/model/fms/quad_x4/flight_safety/ground_stop_adapter.c)
