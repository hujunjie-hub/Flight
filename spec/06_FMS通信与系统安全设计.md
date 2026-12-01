# 飞行管理与安全决策

**先分清三个输出**。`VehicleDirective` 指定下一步做什么，`SafetyEnvelope` 限定能做到什么程度，`ActuationPermit` 授权特定参考能否送入输出链。三者由 M4 决定，M5、M6 和 M7 各自检查自己消费的版本和期限。

## 1. 当前有哪些输入

| 来源 | 当前运行路径 | 读取入口 |
|---|---|---|
| 原生 RC／USART3 | 接收 CRSF、提供校准与遥测。通信层 500 ms 判新鲜度。原生 Runtime 尚未把对应操作输入与链路视图交给 M4。 | [task_rc.c](../applications/tasks/communication/task_rc.c) |
| 数传／USART2 | MAVLink 2 状态和台架维护。当前拒绝签名帧、飞行命令和任务上传。参数写入、校准、重启及 RTCM 受台架状态限制。 | [task_gcs.c](../applications/tasks/communication/task_gcs.c) |
| 闭环台架与 Host/SIL | 夹具提交操作输入和链路证据，输出由干跑或仿真适配器处理。 | [task_mission.c](../applications/tasks/mission/task_mission.c) |
| 板端 HIL／Companion | HIL 从独占端口注入模拟观测。Companion 保留建议契约，当前缺少实机飞行链路。 | [HIL 说明](../doc/simulation/HIL_LINK.md) |

## 2. 一个 FMS 周期怎样运行

```mermaid
%%{init: {"flowchart":{"curve":"linear","rankSpacing":26,"nodeSpacing":20}}}%%
flowchart TB
    A["01  读取快照<br/>链路、导航、请求、制导"]
    B["02  更新证据<br/>接地、Home、模式能力"]
    C["03  作出决策<br/>权限、故障与任务推进"]
    D["04  发布结果<br/>许可、预检与回执"]
    A --> B --> C --> D
    classDef step fill:#eaf2ff,stroke:#5579ae,color:#172d4c
    classDef publish fill:#e5f5ef,stroke:#428575,color:#123c34
    class A,B,C step
    class D publish
```

启动会话与时钟版本先校验。飞行期间遇到不连续的 boot 或 time 上下文，FMS 撤销许可并拒绝本周期。导航 state 或 origin 变化也使已有参考绑定失效。然后执行权限仲裁与请求处理，故障策略仍可覆盖普通命令。本周期读取的制导状态来自上次规划，M4 输出先交给 M7，再供 M5 生成下一份参考。[周期执行顺序](../middleware/model/fms/quad_x4/flight_state_machine/fms.c)

### 2.1 为什么要分别保存状态

| 状态维度 | 回答的问题 | 常见转换 |
|---|---|---|
| 解锁 `ArmState` | 本次能否开放输出许可？ | DISARMED → ARMING → ARMED |
| 飞行模式 `FlightMode` | 当前采用哪种控制与导航能力组合？ | POS_HOLD → AUTO_RETURN |
| 操作权限 `Authority` | 谁可以驱动当前模式？ | MISSION → PILOT |
| 任务 `MissionState` | 当前项是否执行、暂停或结束？ | RUNNING → PAUSED |
| 故障 `FailsafeLevel` | 安全策略需要限制或覆盖什么？ | DEGRADED → ACTION_REQUIRED |

接管要求新鲜 RC 和明确边沿。权限切换到 PILOT 后保持锁存，链路恢复或摇杆回中只更新输入证据。Home 保存捕获位置及其导航绑定。当前原生 Runtime 尚未安装量产围栏配置。

## 3. 从解锁到任务完成

### 3.1 解锁是两道门，首参考还有独立期限

```mermaid
%%{init: {"flowchart":{"curve":"linear","rankSpacing":24,"nodeSpacing":20}}}%%
flowchart TB
    A["DISARMED<br/>收到 ARM 请求"]
    B{"预检及初始模式<br/>通过？"}
    C["ARMING<br/>捕获或确认 Home"]
    D{"Home 与输出<br/>可用？"}
    E["ARMED<br/>开始等待首个参考"]
    A --> B
    B -->|"通过"| C --> D
    D -->|"通过"| E
    B -->|"拒绝"| F["保持 DISARMED"]
    D -->|"失败"| G["回到 DISARMED"]
    classDef action fill:#eaf2ff,stroke:#5579ae,color:#172d4c
    classDef decision fill:#fff4dc,stroke:#b8873d,color:#4a3214
    classDef pass fill:#e5f5ef,stroke:#428575,color:#123c34
    classDef reject fill:#fcebe6,stroke:#ad6455,color:#5b2b24
    class A,C action
    class B,D decision
    class E pass
    class F,G reject
```

1. 请求要绑定上次已发布的 PreArm epoch。上一结果须在 1 s 内，本周期仍重新检查证据。随后选择一个能力满足的初始模式。
2. 进入 ARMING 后检查 Home 与执行器，任何必需条件失败都回到 DISARMED。通过后形成 ARMED，轮到 M5 建立首个参考。
3. 首个有效参考的默认绝对等待窗口为 100 ms。等待时仅已确认接地才可获得 IDLE_ONLY。超期时，接地可执行地面上锁，其他情况撤销许可并触发安全动作。闭环台架可在 DISARMED 使用隔离的干跑许可。

真实接地所需证据与普通上锁见 [§5.2](#52-接地确认与地面停止)。

### 3.2 航点怎么推进

```mermaid
%%{init: {"flowchart":{"curve":"linear","rankSpacing":26,"nodeSpacing":21}}}%%
flowchart TB
    A["LOADED<br/>已提交完整候选任务"]
    B["RUNNING<br/>授权当前航点及唯一令牌"]
    C{"满足到达判据？"}
    A -->|"显式启动且校验通过"| B --> C
    C -->|"尚未满足"| W["保持当前项<br/>等待下一周期"]
    C -->|"满足且还有下一项"| N["换到下一航点<br/>换令牌并撤销旧绑定"]
    C -->|"满足且为最后一项"| E["COMPLETED"]
    classDef action fill:#eaf2ff,stroke:#5579ae,color:#172d4c
    classDef decision fill:#fff4dc,stroke:#b8873d,color:#4a3214
    classDef outcome fill:#e5f5ef,stroke:#428575,color:#123c34
    class W fill:#f0f4f8,stroke:#8798ab,color:#23354a
    class A,B action
    class C decision
    class N,E outcome
```

M4 持有航点数组、当前索引和执行令牌。M5 只能对当前授权项生成参考，M4 签发许可时核对参考的任务 epoch、航点 ID 和令牌。到达判定由 M4 直接使用有效导航执行：

$$
\lVert \mathbf p-\mathbf p_{\mathrm{wp}}\rVert_2\le r_{\mathrm{wp}}
\quad\land\quad
\lVert\mathbf v\rVert_2\le v_{\mathrm{arrive}} .
$$

只有连续满足策略规定的停留时间才推进。暂停撤回令牌，恢复需重新检查权限、能力和坐标后发新令牌。普通返航先检查 Home、导航和路径能力。由任务或位置保持交接时，等到保持控制绑定有效再切入返航，准备最长 6 s。到达 Home 附近且确认接地才完成操作。[任务推进代码](../middleware/model/fms/quad_x4/mission_lifecycle/mission_lifecycle.c) · [返航操作跟踪](../middleware/model/fms/quad_x4/flight_state_machine/fms.c)

## 4. 故障怎么改变决策

### 4.1 先分级，再选择动作

故障分级只使用已通过校验的证据，并优先处理更严重的条件。能源危急在解锁期间锁存。电量回弹或信号恢复不能单独解除已启动的动作。

| 顺序 | 条件 | 结果 |
|---:|---|---|
| 1 | 已锁存终止、严重故障、空中姿态无效、执行器或控制失效 | TERMINAL，挂起任务，撤销许可 |
| 2 | 能源危急、RC 失联、模式能力不足、当前返航或任务制导拒绝 | ACTION_REQUIRED，选择可执行动作 |
| 3 | 链路降级、低电量或导航解降级 | DEGRADED，报告降级并按当前能力运行 |
| 4 | 无上述条件 | NORMAL |

制导拒绝须与当前引用和版本一致。首参考等待窗口在控制建立前提供有界豁免，真实故障仍可触发终止。

### 4.2 ACTION_REQUIRED 的动作顺序

```mermaid
%%{init: {"flowchart":{"curve":"linear","rankSpacing":24,"nodeSpacing":26}}}%%
flowchart TB
    A{"降落已有效？"}
    B{"失联且可返航？"}
    C{"可自动降落？"}
    D{"可由飞手控姿？"}
    A -->|"否"| B -->|"否"| C -->|"否"| D -->|"否"| T["锁存 TERMINAL"]
    A -->|"是"| L["继续降落"]
    B -->|"是"| R["AUTO_RETURN"]
    C -->|"是"| N["AUTO_LAND"]
    D -->|"是"| M["MANUAL_ATTITUDE"]
    classDef decision fill:#fff4dc,stroke:#b8873d,color:#4a3214
    classDef outcome fill:#e5f5ef,stroke:#428575,color:#123c34
    classDef stop fill:#fcebe6,stroke:#ad6455,color:#5b2b24
    class A,B,C,D decision
    class L,R,N,M outcome
    class T stop
```

返航可用要求匹配的 Home 和位置能力，并且当前返航未被有效制导拒绝、能源危急未锁存。已可行的降落保持进行。故障恢复后，重新验证模式、任务和参考并生成新的绑定。恢复证据不直接重新开放旧许可。[故障分级与动作](../middleware/model/fms/quad_x4/operator_authority/operator_authority.c)

## 5. 许可如何交给 M6 和 M7

### 5.1 参考身份、许可租约和下游复核

```mermaid
%%{init: {"sequence":{"actorMargin":34,"messageMargin":24,"diagramMarginX":12,"useMaxWidth":true}}}%%
sequenceDiagram
    participant P as Mission · M4／M5
    participant A as M7 守卫
    participant C as M6 控制
    Note over P: 上周期制导 READY，M4 核对参考与可行性
    P->>A: 01 更新 Permit 或撤销
    P->>C: 02 发布匹配的控制计划
    C->>A: 03 提交同绑定的推力需求
    Note over A: 帧边界复核时效、撤销高水位与限制
    A-->>C: 04 返回帧提交回执
```

Permit 期限为 $\min(t_{\mathrm{now}}+25\,\mathrm{ms},\,t_{\mathrm{ref,exp}})$。同一绑定可续租，参考或授权语义变化使用新 epoch。READY 参考一旦取得匹配的有效许可即可消费，M5 随后确认 ACTIVE。撤销先交 M7，旧快照即使还能读到也无法恢复旧许可。[签发与撤销](../middleware/model/fms/quad_x4/flight_safety/actuation_permit.c)

### 5.2 接地确认与地面停止

LandDetector 要求新鲜接地证据，以及同时满足 $\|\mathbf v_{NE}\|\le0.20\,\mathrm{m/s}$、$|v_D|\le0.15\,\mathrm{m/s}$、$|a_D|\le0.5\,\mathrm{m/s^2}$ 持续 2 s。证据丢失时立即取消 LANDED。Host/SIL 提供显式接地证据，量产真实接地证据仍待验证。

在启用地面停机适配的 SIM_CONTROLLED_STOP 路径，显式上锁或地面首参考超时，需要可信接地、已上锁状态和匹配的撤销决策，才产生租约 200 ms 的独立证书。M7 接纳后按受控斜率降低四路推力，确认零目标帧提交后锁存。105.5 ms 是软件确认预算。真实电气保护和空中失效处置的验收见 [09](09_需求验证实施与发布管理.md)。[接地判据](../middleware/model/fms/quad_x4/flight_safety/fms_safety.c) · [停机证书](../middleware/model/fms/quad_x4/flight_safety/ground_stop_adapter.c)
