# 传感器时间基准与组合导航

M2 在 `middleware/sensor`，M3 在 `middleware/model/ins`。ADIS16505-2 由 TIM2_CH4 捕获 DRDY 后启动 SPI DMA；M2 应用标定、安装旋转和内部延迟补偿。BMP585 与 BMM350 关联各自 DRDY；读取完成时刻用于诊断延迟。UM982 的 PPS 由 TIM2_CH3 捕获，RECTIMEA 建立外部时间映射，BESTNAVA 提供位置和速度。

本地 TIM2 单调时间独立于 GNSS。外部时间映射、PVT 有效性和定位质量分别判断。GNSS 暂失时保留本地计时与惯导，M4 按导航能力决定模式。[时间服务](../sensor_device/time_base/README.md) · [09 实测状态](09_需求验证实施与发布管理.md)

## KF-GINS_QUAD 导航估计器（规范性）

### 1. 设计决议与适用范围

#### 1.1 唯一算法基线

QUAD_X4首版M3导航估计器采用**KF-GINS为算法基础的工程化适配实现**，实现名为`KF-GINS_QUAD`。不再把15-state ESKF作为首版默认实现，也不把原始KF-GINS桌面程序直接搬入MCU。

上游设计输入固定为官方 https://github.com/i2Nav-WHU/KF-GINS commit `8291a93e49de513fe9d21f819500d39082ded611`。当前 main 保留 `middleware/model/ins/kf_gins/UPSTREAM_LOCK.json`、`MODIFICATIONS.md`、裁剪核心与项目 adapter；上游锁/修改记录不等于当前数值回归或目标验收通过。后续变更必须更新同目录锁与修改清单，保留 GPL-3.0；桌面动态分配/文件IO不进入H723。

#### 1.2 首版适配范围

本项目保留KF-GINS的核心数学路线和21维惯导误差状态模型，并针对当前Flight.xlsx硬件配置作如下飞控化扩展：

1. 保留21维核心误差状态和双子样INS机械编排。
2. 增加UM982 GNSS速度观测更新；上游基础实现的GNSS位置更新不能被误认为已经包含本项目的GNSS速度更新。
3. 增加BMP585气压高度观测；在21维核心状态之外增加1维气压高度偏置状态，QUAD_X4首版完整滤波误差状态为**22维**。
4. BMM350磁力计提供可选航向观测/初始航向辅助；Flight.xlsx配置为I2C1 100Hz、PB5 EXTI5。M2记录EXTI数据就绪时刻，I2C完成时刻只作为读取延迟；必须经过标定、磁场模长/倾角/创新门控和电机运行干扰验证。不得无条件融合磁力计。
5. UM982/PPS固定接入；运动中有效GNSS信号丢失时仍运行IMU惯导传播，气压计/磁力计只提供各自可观测维度辅助；不得宣称IMU+气压计+磁力计可长期提供无漂移水平位置。
6. 光流、测距、VIO/外部里程计等保留02号ICD的扩展入口，但不列入当前Flight.xlsx首版已安装传感器，也不在当前Profile中假设存在。
7. 上游KF-GINS目前要求外部提供完整初始导航状态/初始协方差，不提供本项目需要的自动静态对准流程；QUAD_X4必须实现自己的Alignment/Initialization层，完成后再调用KF-GINS核心初始化。

#### 1.2.1 上游与项目扩展

源提交和本地修改见 [KF-GINS 实现目录](../middleware/model/ins/kf_gins/)。项目增加静态对准、NED 速度观测、气压偏置、磁航向和固定容量异步回放。实时实现使用固定矩阵及 SPD 求解，失败回滚并发布健康证据。

#### 1.3 算法与工程边界

- 设备层负责SPI/I2C/UART底层收发、寄存器/原始burst采集、DMA/EXTI/DRDY/PPS硬件捕获和驱动级错误；M2 负责传感器payload语义解析（包括UM982 PVT/历元字段）、单位标准化、安装方向/标定应用、物理sample-time/group-delay修正和样本质量标记，最终输出02号ICD的标准化测量结构。
- M3/KF-GINS Adapter唯一负责IMU增量构造、INS机械编排、协方差传播、观测时间对齐、观测模型、创新/NIS门控、误差反馈、导航状态和不确定度输出。
- Sensor Integrity Manager唯一负责传感器源级健康、隔离和恢复；它消费M2/M3证据，不修改KF-GINS内部滤波状态。
- M4/FMS只消费NavigationSnapshot、NavigationCapability和EstimatorHealth，负责是否允许位置模式、返航、降落等操作，不访问KF-GINS私有状态/协方差。
- M5/M6只消费02号ICD导航快照，不知道KF-GINS、21/22维状态、矩阵布局或观测队列实现。

#### 1.4 QUAD_X4 INS数据流

```mermaid
flowchart LR
  IMU[ADIS16505-2 1kHz] --> M2[M2解码/标定/时间修正]
  GNSS[UM982 10Hz PVT] --> M2G[M2 GNSS解析/历元映射]
  BARO[BMP585 100Hz] --> M2B[M2 Baro样本]
  MAG[BMM350 100Hz] --> M2M[M2 Mag标定/质量]
  M2 --> ADP[KF-GINS Adapter / Δθ Δv]
  M2G --> Q[异步观测队列]
  M2B --> Q
  M2M --> Q
  ADP --> HIST[固定滞后IMU历史 / Replay]
  HIST --> CORE[21维KF-GINS核心 + 1维Baro bias]
  Q --> CORE
  M2 --> ALIGN[M3 Alignment / Initialization]
  M2G --> ALIGN
  M2M --> ALIGN
  ALIGN --> CORE
  CORE --> NAV[NavigationSnapshot / Capability / EstimatorHealth]
  NAV --> FMS[M4 FMS能力门控]
  NAV --> CTRL[M5/M6只读消费]
  M2 --> FDIR[Sensor Integrity Manager证据]
  NAV --> FDIR
  FDIR --> FMS
```

图中M2负责设备样本语义，KF-GINS_QUAD负责融合，Sensor Integrity Manager负责源级状态，M4负责操作级响应。M5/M6不得订阅KF-GINS私有状态。
- PLATFORM/A只负责驱动、DMA、硬件时间戳、RTOS、内存区和构建工具链；不实现滤波模型。

### 2. 算法内部结构与状态定义

#### 2.1 21维KF-GINS核心状态

内部误差状态排列固定为：

`δx21 = [δp_NED(3), δv_NED(3), δφ(3), δb_g(3), δb_a(3), δs_g(3), δs_a(3)]ᵀ`

其中位置/速度误差在导航NED系，姿态误差使用KF-GINS的Phi-angle误差模型；陀螺/加速度计零偏和比例因子误差在IMU机体系。状态排列、误差正负号和误差反馈规则只属于`KF-GINS_QUAD`内部ABI，不得复制到公共ICD或被M4/M5/M6直接访问。实现必须逐项对照锁定后的上游源码和算法文档，不能仅依据本表重写误差符号。

#### 2.2 QUAD_X4扩展状态

首版将气压计相对高度偏置作为一阶随机游走状态。名义状态增加标量`b_h`，误差状态增加`δb_h`：

`δx22 = [δp_NED(3), δv_NED(3), δφ(3), δb_g(3), δb_a(3), δs_g(3), δs_a(3), δb_h]ᵀ`

索引采用0-based内部约定，已与当前官方`gi_engine.h`中的StateID顺序核对：`δp[0:3]`、`δv[3:6]`、`δφ[6:9]`、`δb_g[9:12]`、`δb_a[12:15]`、`δs_g[15:18]`、`δs_a[18:21]`、`δb_h[21]`。上游噪声顺序为`VRW[0:3]`、`ARW[3:6]`、`BGSTD[6:9]`、`BASTD[9:12]`、`SGSTD[12:15]`、`SASTD[15:18]`；扩展噪声`w_bh[18]`。固定commit导入后必须再次以头文件/单测核对，扩展状态不得改变前21维既有顺序。

上游18维过程噪声驱动项扩展为19维，新增`w_bh`。首版偏置采用随机游走：`dot(b_h)=w_bh`，离散化时`Q_bh = q_bh·Δt`；`q_bh`为气压偏置随机游走谱密度，单位和离散化必须在参数schema中明确。首版连续误差系统矩阵按`F22 = diag(F21, 0)`、噪声驱动矩阵按`G22 = diag(G21, 1)`扩展；离散状态转移为`Φ22 = I22 + F22·Δt`。连续噪声协方差`Qc19 = diag(Qc18, q_bh)`（19×19，G为22×19），其中新增噪声索引18驱动状态索引21。离散`Qd22`沿用上游同一离散化：先计算`Q0 = G22·Qc19·G22ᵀ·Δt`，再按上游梯形近似`Qd22 = (Φ22·Q0·Φ22ᵀ + Q0)/2`。由于新增偏置是随机游走且`F(21,:)=F(:,21)=0`，偏置方差增量为`q_bh·Δt`。实现须使用与锁定上游相同的离散化阶次/数值方法，并验证状态交叉协方差由观测更新自然产生；不得每次更新后清零`P(0:21,21)`等交叉项。

`b_h`吸收本地气压高度基准误差和缓慢气压变化。GNSS椭球高、气压高度和Home相对高度不是同一垂直基准；不得直接相减。必须先建立M3本地气压基准`h_baro0`，绝对高度转换另行显式处理椭球高/大地水准面/压力参考差。若后续证明不需要该状态，必须通过CR、可观性分析和同一数据集对比后才能删除，不得在实现中私自改回21维。

磁力计航向观测作为观测模型，不增加状态维数；GNSS位置/速度观测也不增加状态维数。

#### 2.3 22维状态扩展的数学一致性约束

新增Baro bias不是独立外挂的平滑器。22维滤波必须统一执行：名义状态传播、22×22协方差传播、Baro观测Jacobian、创新协方差、Kalman增益、Joseph协方差更新、误差反馈、误差状态reset和checkpoint序列化。每一处都必须包含第21号索引（0-based）的`δb_h`。

Baro相对高度观测定义为`z_b = h_baro - h_baro0`，预测观测为`h_b = -p_D + b_h`（局部NED的Down为正，气压高度Up为正）。按本文件沿用的KF-GINS位置误差反馈约定，KF-GINS上游更新约定采用“预测观测减实测观测”的innovation：GNSS位置代码以`dz = predicted - measured`构造残差，随后执行`dx = K·dz`，位置误差按`p_hat ← p_hat - δp`反馈。沿用同一约定，Baro innovation定义为`dz_b = h_b_hat - z_b`；由`p_true = p_hat - δp`、`b_true = b_hat + δb_h`可得`dz_b ≈ -δp_D - δb_h`，因此在该约定下Baro观测Jacobian非零元素为`H_b[0,2]=-1`、`H_b[0,21]=-1`。若项目统一采用`measured - predicted`残差，必须同时反转innovation与H的符号，不能只改其中一个。锁定commit源码核对发现位置误差定义或坐标排列不同，必须先提交符号/索引CR。代码评审必须附有限差分Jacobian校验：按误差重缩p_true=p_hat-δp、b_true=b_hat+δb施加微扰，差分对象为h(x_hat)-h(retract(x_hat,δx))，与H[-1,-1]比较；不能把名义b的普通导数+1误作此error-state H。误差反馈时`b_h ← b_h + δb_h`并将误差状态归零；Baro bias标量reset Jacobian为1，完整协方差reset仍必须保留21维核心与bias的交叉项。该符号组合与上游`stateFeedback()`中位置/速度减去误差、IMU bias/scale加上误差的实现一致。

初始化固定`b_h=0`，h_baro0由同一已验证静止窗口锁存，`P(21,21)=σ²_bh,0`；该方差必须非零且与压力基准置信度相符。M3 Origin改变时，必须按明确策略重建`h_baro0`并同步处理`b_h`与协方差；禁止只修改基准而保留不一致的旧bias。观测更新失败不得破坏当前有效状态。

名义状态与公共输出见2.4。

#### 2.4 名义状态与公共输出

名义状态至少包含LLH位置、NED速度、body-FRD到nav-NED四元数、陀螺/加速度计零偏和比例因子、气压高度偏置。内部滤波固定使用double精度基线；发布到02号`NavStateCore`时进行有限值检查后转换为float。公共输出坐标严格采用02号ICD：局部NED、机体FRD、四元数`q_nb_wxyz`表示body-FRD到nav-NED。

KF-GINS内部使用的地理坐标/地球模型与公共局部NED之间，由M3内部Origin管理完成转换，通过NavigationOriginSnapshot公开所需锚点。M4更新Home不改变Origin、气压基准或state_epoch；仅M3受控Origin重建重置h_baro0/b_h/P并发StateResetEvent。`origin_id`变化必须发布`StateResetEvent`并增加`state_epoch`；普通滤波误差反馈、GNSS/气压计/磁力计正常更新不得增加`state_epoch`。

### 3. 传感器输入与观测模型

#### 3.1 ADIS16505-2 IMU主传播链

硬件基线沿用Flight.xlsx：ADIS16505-2、SPI1、ODR 1000Hz、PA3/TIM2_CH4捕获DRDY。Flight.xlsx明确ADIS外部SYNC/PPS当前未分配，因此首版不假设ADIS与UM982硬件同步；使用TIM2_CH4 DRDY捕获建立IMU capture_time，再按已辨识的ADIS内部pipeline/group delay修正为`timestamp_sample_us`；使用TIM2_CH3 PPS映射UM982 GNSS epoch到同一FCU monotonic时间轴。具体burst字段、滤波/decimation、温度补偿和group delay以M2驱动配置及标定证据为准。DRDY capture_time取TIM2_CH4捕获时刻，不取SPI DMA完成或任务处理时刻；`timestamp_sample_us = capture_time - calibrated_pipeline_delay`。ADIS内部数字滤波延迟必须通过数据手册/实测确认后写入time correction；未标定前不得把DRDY边沿宣称为物理测量中心时刻，必须保留时间不确定度/模型状态。

处理链：

`ADIS raw burst → M2解码/标定/安装旋转/时间修正 → ImuSample(gyro_radps, accel_mps2, FRD, sample_time) → KF-GINS Adapter → Δθ/Δv → 22-state INS propagation`

KF-GINS机械编排输入为IMU增量，不是角速度/比力瞬时值。Adapter必须使用连续有效样本和真实sample time构造增量：

- `Δt_k = t_k - t_(k-1)`，时间只使用FCU monotonic sample time；不得使用DMA完成时间或任务唤醒时间代替。
- 基础积分固定梯形：Δθ=0.5*(ω[k-1]+ω[k])*dt，Δv=0.5*(f[k-1]+f[k])*dt；首样本只作种子。随后仅由KF-GINS机械编排执行一次圆锥/划桨补偿，M2不重复。
- KF-GINS双子样圆锥/划桨补偿要求采样间隔满足其推导假设。当前ODR目标为1kHz，必须监控实际Δt和样本序号；缺样、重复、倒退或明显非均匀采样不得伪造连续增量。dt要求950..1100us、相邻dt比值偏差≤1%；超出此窗口时记录`IMU_GAP/TIMING_DEGRADED`，暂停该段正常传播并使导航能力降级。
- M2不得对高频IMU增加未建模的重滤波；若启用额外滤波，必须将群延迟/相位延迟纳入sample-time模型和数据集回归。
- IMU增量必须保留原始sample sequence、校准版本、起止时间、dt和质量标志；不得把多个样本合并后丢失实际积分区间。
- M2必须通过静止重力方向、已知轴向旋转和机体安装方向测试确认ADIS轴序/符号已正确映射到FRD；KF-GINS输入的specific force符号必须通过静止水平放置时的重力响应验证，不得仅凭传感器丝印猜测。

#### 3.2 UM982 GNSS位置与速度观测

UM982 是主要 GNSS 器件。UART4 使用 460800 baud 和 10 Hz PVT，PA1 MCU_RX 接模块 TXD，PA0 MCU_TX 接模块 RXD，PA2/TIM2_CH3 捕获 PPS。原生 GNSS 线程验证 BESTNAVA/RECTIMEA 的 CRC 和时间映射后提交位置、速度及方差。失锁、数据中断或 PPS 丢失经质量与健康状态上报，采集和捕获继续运行。当前固件按 `GNSS_EVENT_VALIDITY_US` 执行 50 ms 入口有效期，并记录消费时延和拒绝。动态对齐、运动数据质量、配置回读及波形验收见 09。BESTNAVB 仍是协议候选。

M3对GNSS至少提供两类独立观测更新：

1. **位置更新：** 使用有效经纬度/WGS-84椭球高及其标准差，沿用KF-GINS松组合位置观测思想；天线相位中心位置按`p_ant^n = p_imu^n + C_b^n l_ant^b`计算，必须补偿IMU测量中心到GNSS天线相位中心的杆臂。
2. **速度更新：** 使用UM982输出的NED速度及速度方差，新增速度观测矩阵/观测噪声。天线速度预测必须包含杆臂旋转项及NED导航系旋转项（实现时按本项目`C_b^n`、`ω_in^n`符号约定推导），不能简单把IMU原点速度当作天线速度；不能把GNSS地速方向直接当作机体航向。

速度杆臂项的连续时间几何关系按`v_ant^n = v_imu^n + C_b^n(ω_ib^b × l_ant^b) - ω_in^n × (C_b^n l_ant^b)`实现；若采用不同的速度/角速度定义，必须在观测模型文档中明确变换并用转台/旋转数据验证，禁止只保留第一项而遗漏导航系旋转补偿。这里的`ω_ib^b`必须使用时间对齐、已补偿bias/scale factor的IMU角速度；`l_ant^b`是IMU测量中心指向GNSS天线相位中心的FRD杆臂。GNSS速度更新的观测预测、残差、H和R必须由该天线速度模型共同推导，不能只在位置更新中补偿杆臂而忽略速度杆臂。首版可按接收机提供的每轴速度方差构造R；若接收机只提供标量速度精度，必须依据接收机协议定义合理映射并记录，不得把标量精度复制成虚假的独立各轴测量证据。

位置与速度各自携带有效标志和协方差；M2按02号`GNSS_Q_POSITION_VALID`、`GNSS_Q_VELOCITY_VALID`及对应covariance valid位分别标记。仅在接收机状态、样本时间、坐标、速度/位置方差、跳变和NIS门控全部满足时融合。Fix有效不自动代表速度观测有效；位置有效不自动代表航向可观。

GNSS消息内部测量历元优先于UART接收时刻；PPS仅用于时间映射/频率驯服，不把PPS边沿时刻直接当作GNSS位置测量时刻。首版ADIS无外部SYNC输入，IMU/GNSS通过各自sample-time与PPS映射关联，不宣称硬件同步；若后续分配ADIS SYNC引脚，必须走硬件CR并重新验证时间模型。GNSS epoch映射到FCU monotonic后进入有界异步观测队列。

#### 3.3 BMP585气压高度观测

硬件基线：BMP585、I2C4 400kHz、100Hz、PE1 EXTI1数据就绪（引脚和总线以Flight.xlsx为准）。M2以EXTI数据就绪时刻标记sample time，I2C事务完成时刻不替代传感器sample time。M2读取压力和温度，首版使用标准压力参考值`p0 = 101325 Pa`转换为压力高度，并输出`BaroSample`（sample time、校准版本、压力高度和方差），按02号`BARO_Q_ALTITUDE_VALID`、`BARO_Q_VARIANCE_VALID`、`BARO_Q_REFERENCE_VALID`标记；原始压力/温度用于诊断记录。该压力高度只是统一的气压观测量，不宣称为绝对海拔；M3通过本地`h_baro0`形成相对高度。M2不维护Home/Origin，也不计算导航相对高度；M3在Origin建立时保存本地压力高度基准`h_baro0`，仅在高度、方差和压力转换参考均有效时执行Baro更新。

M3以局部NED垂向位置、Origin基准压力高度`h_baro0`和气压偏置构造标量高度观测；先计算`h_baro_relative = h_baro_sample - h_baro0`，再按NED Down正方向使用`h_baro_relative = -p_D + b_h + noise`。`h_baro0`是M3内部、绑定origin_id/state_epoch的基准，不属于M2传感器校准值。对应观测残差、H矩阵符号必须严格服从2.3节所述KF-GINS误差定义和有限差分校验。Baro测量噪声R包含样本级白噪声和当前气流/温度动态扰动；本地基准锁存不确定度进入`P(21,21)`初始方差并由`b_h`估计，不得同时重复计入每次观测R。必须完成以下处理：

- M3在Origin建立时锁存`h_baro0`并绑定当前`origin_id/state_epoch`，本地相对气压高度由M3计算；M2不得持有Home/Origin状态。Origin重置时同步重建基准并发布StateResetEvent。
- 首版以本地起飞/原点压力高度作为相对高度零点；若Origin建立时GNSS垂向位置有效，同时锁存`h_gnss0`，后续构造`h_gnss_relative = h_ellipsoid - h_gnss0`作为同一局部原点下的低频垂向参考。气压与GNSS仅比较相对高度变化，不把压力高度当作椭球高；若飞行区域/距离使大地水准面变化不可忽略，必须加入模型或增大GNSS垂向观测方差。
- 22维`b_h`状态通过Baro相对高度与独立垂向参考（首版主要为GNSS椭球高相对变化）之间的长期差异估计。GNSS垂向无效/被拒绝时，Baro仍可辅助相对高度传播，但不能仅凭Baro自身宣称`b_h`已收敛；偏置不确定度按随机游走模型维持/增长，不得人为压低。
- 气压计噪声按propwash、桨流、温度和动态压力影响进行质量评估；明显桨流/突变/冻结样本拒绝或提高测量噪声。
- GNSS垂向观测与气压高度互补：气压计提供短期平滑垂向约束，GNSS相对椭球高提供低频垂向锚定；两者R分别建模。GNSS垂向精度不足时允许降低其权重，但必须如实反映垂向和Baro bias的不确定度。
- 气压观测丢失时只失去气压辅助，不能停止IMU传播；垂向不确定度按模型增长。GNSS与Baro同时失效时，不能宣称有持续可靠的绝对高度/垂向位置能力。

#### 3.4 BMM350磁力计航向辅助

硬件基线：BMM350、I2C1 400kHz、100Hz、PB5 EXTI5数据就绪。M2以EXTI边沿时刻标记样本，I2C读取完成时刻只用于计算服务延迟；M2必须先应用硬铁/软铁校准和安装旋转，输出机体系磁场向量及质量/方差，并按02号`MAG_Q_FIELD_VALID`、`MAG_Q_CALIBRATED`、`MAG_Q_DISTURBANCE_SUSPECTED`标记。M3仅在FIELD_VALID和CALIBRATED有效且未标记DISTURBANCE_SUSPECTED时进入后续物理门控。

磁力计不是无条件的姿态真值。M3仅在以下条件同时满足时允许航向更新：标定版本有效；磁场模长/倾角处于当地模型允许范围；样本时间新鲜；姿态倾斜补偿有效；观测创新/NIS通过；没有电机/电流相关磁扰动证据。磁场异常只拒绝当前观测并发布证据，不直接将BMM350永久隔离。

磁观测固定为旋转后的水平磁场方位残差：m_n=C_b^n*m_b（安装/硬软铁已补偿），dz=wrap(atan2(m_E,m_N)-D)，D为真北到当地磁北向East为正的磁偏角。r²=m_N²+m_E²必须>已标定水平场强下界，否则拒绝。沿用C_true=Exp(δφ)*C_hat及预测减实测约定，H_phi=[m_N*m_D/r²,m_E*m_D/r²,-1]，其他列0；R由机体系磁场协方差经atan2和C旋转Jacobian投影，再加磁偏角方差floor，不重复加入已在P中的姿态不确定度。wrap范围[-π,π)，精确π取-π。不能混用measured-predicted的Euler yaw残差或直接覆盖名义yaw。参数D/磁强有效域缺证据则MAG_AIDING=DISABLED。

首版Profile允许关闭飞行中磁航向更新。是否启用由磁环境/电机运行数据验证决定；未通过电机停转与电机运行对比验证前，磁力计只能用于启动辅助/诊断，不能作为持续飞行航向的唯一来源。

#### 3.5 当前不启用的观测

当前Flight.xlsx没有确认安装光流、测距、双天线GNSS、视觉相机或外部里程计。02号ICD保留的Flow/Range/ExternalOdometry类型只是扩展接口，不代表首版硬件存在。新增观测必须同时提供传感器硬件事实、sample-time/clock mapping、frame/origin、标定、噪声模型、观测方程、门控和资源预算后，通过Product Profile启用。

### 4. 初始化、对准与能力建立

#### 4.1 启动状态机

M3内部状态至少包含：`UNINITIALIZED → IMU_WARMUP → STATIC_ALIGNMENT → NAV_READY_DEGRADED/NAV_READY → RUNNING → DEGRADED → REINITIALIZING`。状态名称为Estimator插件私有状态，不扩展为FMS飞行模式。

#### 4.2 初始对准

**上游差异：** KF-GINS当前公开实现要求在配置中给定完整初始位置、速度、姿态、IMU误差及其初始标准差；它不自动从Flight.xlsx传感器流完成静态对准。下列Alignment/Initialization是本项目新增模块，必须先生成完整`InitState + InitCovariance`，再调用KF-GINS核心初始化，不能把它描述成上游已有功能。

1. 检查IMU设备/样本质量、时间连续性、温度和校准版本。
2. 在确认静止窗口内估计初始陀螺零偏和重力方向；用重力确定roll/pitch初值，初始化相应协方差。
3. 初始化位置优先使用有效GNSS位置；速度使用有效GNSS速度或静止零速约束（只有静止检测证据充分时才可使用）。
4. 初始航向优先使用通过校准和磁场质量门控的BMM350；磁场不可用时，航向不确定度必须保持较大并标记航向能力未建立。单天线GNSS course/ground track不得直接等同机体yaw，尤其多旋翼可横移/侧滑。
5. 在动态运动中可通过GNSS速度观测和机动激励逐步改善航向/姿态可观性，但多旋翼允许横移、侧滑和任意机头朝向，单天线GNSS地速course不能作为机体yaw观测；只有经过可观性条件、速度阈值、运动激励和创新检验后，才可作为受限的运动方向辅助信息，默认不替代航向源。
6. 静止重力只能确定roll/pitch，不能确定绝对yaw。首版无双天线GNSS/视觉航向硬件，若BMM350在电机停转状态下也无法通过磁环境质量门控，则M3必须保持`HEADING_VALID`未建立/降级；不能伪造一个确定yaw，也不能仅凭GNSS Fix把导航能力标为完整。位置模式/RTL是否允许由M4按NavigationCapability、安全门限和产品策略决定。
7. 磁力计在地面静止时完成初始航向估计，不代表电机运行后磁航向持续可信；飞行中磁更新独立受质量门控，拒绝磁更新后依靠陀螺传播并增长航向不确定度。
8. 初始化未完成时M3可发布有限的姿态/健康快照，但必须按能力mask明确标记位置/速度/航向无效或降级。

#### 4.3 FMS使用边界

- 姿态稳定所需能力与位置控制所需能力分开判断。
- 位置保持/航迹跟踪要求水平位置、水平速度、航向/姿态、origin和不确定度满足QUAD_X4安全门限。
- 位置RTL要求当前global/local位置能力、Home、origin、state_epoch和不确定度满足06号FMS安全契约；不满足时不得假设可返航。
- GNSS丢失后可以继续惯导传播，但水平位置不确定度必须随时间增长；M3只报告能力退化，M4决定继续、限速、返航或降落。
- 不允许M3因初始化失败自行切换飞行模式、发出返航或直接控制执行器。

### 5. 异步观测、时间对齐与延迟融合


#### 5.0 导航状态估计器与控制器的时间关系（规范性）

组合导航（M3/Estimator）是飞行器状态估计器：它根据IMU运动模型进行状态传播，并用GNSS、气压计、磁力计等外部观测修正状态和不确定度。它输出的是“在明确State Time时刻的状态估计”，不是无时间标签的当前真值，也不是控制指令。M6是反馈控制器，必须把导航状态与M5参考轨迹对齐到同一个`control_time_us`后计算误差。

M3与M6之间的时序契约：
- M3每次发布`NavigationSnapshot`时，`ContractHeader.timestamp_sample_us`表示状态对应时刻（State Time），`timestamp_publish_us`表示发布时刻；两者必须分开。
- M6快环由新导航快照/有效IMU传播完成事件驱动，控制评估时刻首版取该快照State Time；禁止用任务调度开始时刻覆盖State Time。
- M5参考按`control_time_us`插值；M6的导航状态和参考必须同一时刻、同一frame/origin/state_epoch。MPC 50Hz同样按统一评估时刻构造初始状态与参考序列。
- 首版M6不自行外推Estimator状态。未来如需状态预测补偿，必须由M3提供明确的目标时刻预测快照（注明预测目标时刻、预测时长、协方差增长、有效期和模型版本），或通过CR批准独立预测接口；不得在M6重复实现一套隐藏的导航传播模型。
- `T_act`只用于参考预瞄/执行延迟补偿，不改变导航状态时间戳。状态估计时刻、控制评估时刻、预计执行生效时刻是三个不同概念。
- M6必须拒绝跨`boot_id/time_epoch/state_epoch/origin_id`快照，拒绝超过导航快照TTL/最大年龄/时间不确定度门限的输入；拒绝原因通过ControlHealth/ControlCapability发布，M4负责模式响应。
- 必须记录并统计`state_to_control_age_us`、`publish_latency_us`、`reference_alignment_error_us`、`control_compute_us`、`control_to_actuator_latency_us`的最大值/分位数/超限次数。验收门限由07任务表和09验收矩阵统一维护。

**时间同步不是要求所有传感器在同一物理瞬间采样。** 它要求每个测量都能映射到同一FCU monotonic时间轴，并且Estimator按测量时刻融合，Controller按统一评估时刻消费估计状态和参考。异步传感器允许不同采样频率和到达延迟，但不允许丢失其测量时刻语义。

#### 5.1 主传播与观测解耦

有效 IMU 以约 1 kHz 推进。辅助观测按测量时刻排序。接收、DMA 完成和解析时刻用于延迟诊断。BMM350 完成校准且通过质量门控后参与航向融合。

#### 5.2 固定历史与观测日志

当前 H723 启用原生全速率辅助观测，气压和磁场保持采集频率，GNSS 使用 PPS 映射后的观测历元。紧凑配置才对原生 Baro/Mag 使用 30 ms 最小间隔；标准串口 HIL 保留模拟器的来源节奏。容量和预算见 [07](07_实时调度与板级硬件资源设计.md)。

#### 5.3 延迟观测处理和提交协议

1. 校验消息来源、时刻、校准、映射版本与使用策略。队列满、超龄、无有效检查点或跨度超限时分别计数。
2. 由检查点启动影子回放。观测纳入有界日志，以已传播的 IMU 边界为目标。导航任务在同一所有者内分段推进；任务规划或 NMPC 保留窗口可推迟非紧急回放。
3. 回放期间到达的新观测进入同一日志。若观测顺序跨过当前游标，回放重新选择基点，避免漏用观测。
4. 候选抵达最后完成的 IMU 边界后，复核时钟、导航原点、融合版本和日志闭合，通过后才覆盖活动解。
5. 全速率回放提交时替换路径中已覆盖的检查点，并使受修正影响的旧检查点失效。

入口拒绝、创新拒绝、到期丢弃和换代注销分别统计。对齐数据、隔离源影子检验与已融合数据也分别判定。

#### 5.4 数值稳定性

上游实现中存在Eigen动态矩阵和显式矩阵求逆路径；H723固件移植不得原样保留这些运行时行为。适配要求：

- 21/22维状态、噪声矩阵、观测矩阵、协方差和临时矩阵全部改为编译期固定维数。
- 运行期禁止Eigen动态resize、堆分配、`new/delete`、文件IO、YAML解析、控制台输出和异常传播。
- 卡尔曼增益通过对称正定分解/线性方程求解获得，禁止显式计算`S.inverse()`。
- 协方差更新采用Joseph形式；更新后强制对称化，并检查有限值、对角线正值和正定性/分解成功状态。
- 观测更新失败不得破坏上一份有效导航状态；数值异常计数上报EstimatorHealth并进入受控降级/重初始化流程。
- double内部运算作为初始数值基线；若后续为了WCET改用float或混合精度，必须以同一数据集比较位置/速度/姿态误差、协方差一致性、NIS统计和长时间数值稳定性后提交CR。

### 6. H723固件移植与依赖裁剪

#### 6.1 源码组织

上游原始/受控裁剪源码归 `middleware/model/ins/kf_gins/`，与项目适配、来源锁和复现工具同目录整体绑定，不在插件目录复制整套上游工程。当前实现由 `middleware/model/ins/` 的公共 Port 编排与 `middleware/model/ins/kf_gins/` 的后端两部分组成：

```text
middleware/model/ins/
  ins_interface.c/.h               # 公共 estimator_* 和 ins_* 入口
  ins_model.h                      # 所选模型须提供的内部接口
  kf_gins/
    navigation_estimator/                    # 初始化、状态、重置、原点与 SIM_ONLY 配置
    observation_replay/                        # 观测门控、历史、checkpoint、日志与 shadow 回放
    backend_adapter/                       # IMU 增量构造与后端私有 C ABI
    trimmed_core/include/kfgins/            # quad_core.hpp、quad_earth.hpp、quad_math.hpp、
                                    # quad_models.hpp、quad_types.hpp
    trimmed_core/src/                       # quad_core.cpp（22 维机械编排/误差状态滤波）、
                                    # quad_models.cpp（GNSS-P/V、Baro、Mag 观测模型）
    upstream/                       # 锁定 commit 原样源码，仅参考/差分，不参与编译
    tools/                          # gen_locks.py、verify_golden_sums.py、
                                    # dataset_dual_compare.cpp、run_dataset_evidence.ps1
  # 只读参数头规划由 build/generated/ 提供（当前未生成），不在本目录手工维护副本
```

`ins_interface.c` 导出 02 定义的公共 C Port。`kf_gins/navigation_estimator/` 管理生命周期和状态发布，`kf_gins/observation_replay/` 管理历史、日志与回放。`kf_gins/trimmed_core/src/quad_core.cpp` 提供固定维数核心与 QUAD 扩展，`kf_gins/backend_adapter/kf_gins_quad_port.h` 声明后端私有 C 接口。模型层 SCons 清单选入模型实现，并引用 KF-GINS 的裁剪内核构建清单。

#### 6.1.1 M3内部生命周期与单写者规则

以下是`KF-GINS_QUAD`私有模块接口语义，不新增或修改02号公共ICD。下表同时给出当前代码中的实际符号，便于核对：

| 私有操作 | 唯一职责 | 实际实现符号（经公共入口） | 调用上下文/约束 |
|---|---|---|---|
| 初始化 | 校验静态配置、初始化名义状态/P/Origin/epoch | `kfg::QuadCore::initialize()`（经 `estimator_init()`） | 初始化阶段；不得在ISR调用 |
| IMU接纳 | 校验序号/时间/质量，构造有界IMU增量并写入历史 | `kfg::ImuIncrementBuilder::push()`、`ins::InsHistory::pushImu()`（经 `estimator_push_imu()`） | M3 IMU主路径；固定容量、无heap |
| 传播 | 对一个连续IMU区间执行机械编排和协方差预测 | `kfg::QuadCore::propagate()`（经 `estimator_update()`） | 1kHz主传播任务；不得等待异步观测 |
| 观测入队 | 时间映射校验、排序、去重并入有界观测队列 | `ins::acceptGnssSample()` 等、`ins::InsHistory::acceptObservation()`（经 `estimator_push_measurement()`） | 异步观测入口；队列满必须拒绝并计数 |
| 回放分片 | 在影子工作区执行延迟观测回放 | `ins::ReplayEngine`、`ins_update_with_replay_deferred()` 和 `ins_set_replay_budget()` | 由 `sensor` 任务分段推进，不持有运行时数据长锁 |
| 提交回放候选 | 在IMU边界核对epoch/序号后提交回放候选 | `ins::ReplayCandidate` 提交守卫 | 由主状态唯一Owner执行；过期候选拒绝 |
| 发布快照 | 发布双缓冲NavigationSnapshot/Capability/Health | `estimator_get_snapshot()`、`estimator_get_capability()`、`estimator_get_health()` | 只读快照；消费者不得访问内部状态/P |
| 重置Origin | 重置本地Origin/Home气压基准并管理state_epoch | `estimator_reset()`、`ins_take_reset_event()`、`ins_get_pending_origin()` | 仅受控状态转换调用；发布StateResetEvent |

观测模型入口为 `kfg::QuadCore::updateGnssPosition()`、`updateGnssVelocity()`、`updateBaro()`、`updateHeading()`；checkpoint 为 `saveCheckpoint()`/`restoreCheckpoint()`。这些符号属插件私有，不进入公共头。

**单写者规则。** `sensor` 任务独占活动导航状态和协方差。影子回放从检查点构造候选，提交条件见 5.3 节。发布后由 Runtime 在短锁内复制导航快照。

**失败原子性：** 初始化失败、IMU时间断裂、矩阵分解失败、观测更新失败或回放失败，均不得把部分写入的状态发布为有效导航快照。所有候选更新先在工作副本完成，检查有限值、协方差对称性/分解状态和epoch，再原子提交；失败时保留最后有效状态并递增对应诊断计数。

#### 6.2 上游复现、项目Host与H723依赖边界

必须分成三个独立构建目标，不能为了“用最新版”而同时升级上游依赖并把算法差异误判为移植误差：

1. **Pristine Upstream Host：** 使用锁定commit中原样的KF-GINS源码、CMake和ThirdParty依赖，先复现官方数据集，形成不可变黄金参考。不得在该目标中升级Eigen/yaml-cpp/Abseil或先行修改算法。
2. **Project Host Reference：** 将KF-GINS_QUAD适配代码放入本项目Host构建，依赖版本按后端来源锁统一；若与上游原版的第三方版本不同，必须通过同一输入数据的数值差分报告证明差异来自依赖/编译环境而非算法改动。
3. **H723 Firmware：** 仅编译裁剪后的固定维数算法核心和项目适配层；不编译桌面main、YAML解析、Abseil工具、文件IO、数据集解析和控制台输出。

具体规则：

- H723 使用裁剪内核自带的固定维数矩阵，采用 03 的 GNU Arm/C++14 构建。矩阵维数、工作区和历史缓冲固定，运行期无堆分配。替换矩阵库须重跑 ARM 编译、数值和资源验证。
- yaml-cpp 0.9.0仅供Project Host配置校验/数据集工具使用；构建期生成`kf_gins_config.hpp`静态只读参数，不进入H723。
- Abseil 20260817.0仅在Project Host工具确有依赖时使用；不进入H723。Pristine Upstream Host仍使用上游锁定的原始ThirdParty版本。
- 上游原始CMake target只用于Pristine Upstream Host；H723 使用现有根 SCons 入口，通过包/应用各自 `SConscript` 选择裁剪算法源，不继承上游桌面依赖图。
- fileloader/filesaver、命令行入口、数据集文本解析、`std::cout`/日志输出全部留在Host工具，不链接进MCU固件。
- C++语言标准按上游C++14起点适配现有工具链；RTOS构建必须显式禁用异常/RTTI并审查静态初始化、标准库和浮点ABI。禁止把桌面CMake可执行程序直接作为固件组件。
- Host和H723均启用无动态分配检查；任何意外堆分配在Host测试和固件断言中均视为缺陷。

#### 6.3 上游源码锁定步骤

- 从官方仓库克隆后立即记录远端URL、分支、`git rev-parse HEAD`、提交日期、`git status --porcelain`和递归子模块状态。
- 只允许以完整40位commit SHA作为实现输入；`main`、tag别名、短SHA、下载页面“最新”字样都不能作为锁定值。
- 生成`git archive`或受控源码包并计算SHA-256；ThirdParty目录逐项记录版本、许可证和文件hash。
- 原版Host、项目Host和H723结果必须分别验证；任何上游commit变化都必须重新执行数值回归。
- 当前上游来源由同目录 `UPSTREAM_LOCK.json` 锁定；来源锁不代表上游原版Host复现、项目数值差分或H723数值验证通过，这些验证状态按09记录。

#### 6.4 许可证与分发

上游许可证为GPL-3.0。导入或分发时必须保留许可证、版权、来源和修改清单，并核对第三方依赖许可证及适用义务；不得预设个人使用或无需审查。

### 7. 参数、标定与Profile

#### 7.1 sensor_alignment.yaml

唯一保存几何/时间外参：IMU到FRD安装旋转；IMU测量中心到UM982天线相位中心杆臂；IMU到BMM350安装旋转；IMU/Baro安装位置；已辨识的剩余sample-time/group-delay修正。原始标定数据和报告只放`doc/calibration/`，不能在KF-GINS源码或其他YAML中复制第二份。

#### 7.2 estimator_tuning.yaml

只保存经辨识/数据回放整定的算法参数：陀螺ARW、加速度VRW、陀螺/加速度计bias标准差与相关时间、scale-factor先验、22维完整初始协方差（21维核心+Baro bias及初始交叉项）、气压偏置初始标准差/随机游走谱密度、GNSS位置/速度噪声floor、Baro噪声floor、Mag航向噪声模型和是否启用Mag aiding。NIS门限按观测自由度与固定置信策略由算法计算，不作为随意放宽的调参项。

#### 7.3 Profile默认值与硬件映射

QUAD_X4首版使用Flight.xlsx已列硬件：ADIS16505-2 1kHz、主要必装UM982 10Hz、BMP585 100Hz、BMM350 100Hz。GNSS位置/速度及硬件接入固定支持，实际融合只接纳通过质量/时间门控的观测；不能由“主要器件”推定每个样本都有效。Baro/Mag按各自证据接纳。当前不声明光流、测距、双天线航向或VIO硬件能力。

### 8. 导航能力、故障与恢复

M3通过02号`NavigationCapability`报告姿态、航向、水平位置、垂直位置、水平速度、垂直速度、来源、数据年龄和不确定度。不得用一个`navigation_valid`覆盖所有能力。

- IMU设备/数据链路故障：主传播不可信，快速降低姿态/速度/位置能力；M3不自行发出飞行模式命令。
- GNSS失锁/跳点/疑似欺骗：拒绝异常GNSS观测，惯导继续传播，位置/速度协方差增长；恢复后重新检查epoch、位置/速度一致性和创新，不能直接重置到接收机位置。
- Baro异常：拒绝气压高度观测，垂向估计依靠其他有效来源并增大不确定度。
- Mag异常：拒绝磁航向观测；如果没有其他有效航向信息，降低heading capability，不把磁场异常直接判为IMU故障。
- 时间映射失效：拒绝无法可靠映射到FCU monotonic的异步观测；IMU本地sample-time传播不依赖GNSS/PPS。

UM982 的源级无数据超时为 250 ms，覆盖两个 10 Hz 周期与 50 ms 交付预算。单个观测仍须满足 50 ms 有效期、PPS 映射与创新检验，硬故障继续立即隔离。纯无数据隔离后经恢复观察进入降权使用。
- 历史ring溢出/延迟超过窗口：拒绝该迟到观测并记录，不破坏当前活动导航状态。
- 协方差非有限/非正定、滤波器状态非有限：保留最后有效快照并发布EstimatorHealth异常；按受控重初始化策略恢复，不输出伪造的零状态。

GNSS恢复不得自动清除FMS failsafe、自动恢复旧任务或改变Authority；M4根据新的NavigationCapability和自身状态机决定是否恢复位置任务。

### 9. 首版实时与内存预算约束

- 采集和融合节奏见第 5.2 节，硬件资源见 07。
- M3主传播独立于异步观测任务；滤波观测和replay不得持有跨模块长锁；同一数值内核成本和资源接纳必须满足07。传感器 ODR、任务 poll 周期和估计器实际融合率必须分别报告，不得把100Hz ODR写成100Hz融合。
- 22×22 double协方差单矩阵约3.8KiB；矩阵/分解/临时workspace全部静态分配，M3活动与shadow固定工作区合计目标上限30KiB（DTCM独立active/shadow arena各15,360B=14,104B workspace+1,256B per-instance固定开销，禁止并发复用同一scratch，最终按linker map核验）。
- 固定滞后历史按07号预算：256×32B IMU增量8KiB、24×2304B checkpoint 54KiB、64×320B观测日志20KiB、索引/版本/对齐6KiB，合计88KiB AXI SRAM。IMU delta slot采用6个float增量（24B）+dt_us（4B）+sequence（4B）；ring保存base_sample_time_us并由dt_us累积重建每个采样时刻。若真实结构sizeof超出预算，必须调整07号唯一内存表，不得静默超配。
- H723 的严格满采样配置保留 PPS 映射后的 GNSS 观测时刻和源健康门控。只有候选成功提交时，回放过程中生成的中间检查点才进入正式历史。失败重放分离有问题的最老观测时刻或已经超期的记录，其余记录留待后续处理。
- BMP585 优先使用 EXTI 捕获。捕获缺失时，用最近一次观测低电平的 8 ms 时间窗，或上次成功清除就绪状态至本次有效转换的 16 ms 时间窗确定上下界，提交带 `EVENT_BRACKETED` 标志的中点时刻和有界不确定度。M3 按垂向运动造成的时间误差增加气压观测方差。
- H723 实时运行的 NMPC 调度窗口可暂缓非紧急影子回放。保留已入队观测、回放进度和剩余预算。IMU 主传播、快照发布、已就绪候选提交及临期回放仍执行。窗口时限和执行顺序见 07。
- M3主传播初始WCET预算按07号任务表；shadow replay采用分片调度，任何单次slice有明确预算；实际WCET、stack watermark和数值稳定性由目标构建/测试报告给出，不在设计文档中预先宣称通过。

### 10. 验收与实施阶段

1. **原版算法复现：** 固定完整上游commit和ThirdParty快照，使用官方数据集复现原始输出；核对坐标、单位、IMU增量、初始状态、协方差和时间语义。
2. **项目Host移植：** 在不改算法的前提下先复现21维核心；每个改动以独立patch提交，逐patch与原版输出做差分。
3. **ADIS适配：** 使用Flight.xlsx的ADIS16505-2、SPI1、1kHz、PA3/TIM2_CH4；回放原始burst并验证单位、轴序、FRD安装旋转、sample-time/group-delay、dt抖动、缺样/重复/饱和和增量积分。
4. **GNSS P/V：** 位置、速度分别有效/无效；验证天线杆臂位置和速度补偿、NED转换、方差映射、PPS/epoch映射、延迟和NIS门控。
5. **22维扩展：** 对Baro bias随机游走、Phi/Q扩展、观测H、Joseph更新、误差反馈、checkpoint存取进行单元测试；有限差分验证H；检查Baro bias与垂向位置交叉协方差不被错误清零。
6. **Baro/Mag：** 验证压力基准、Home/Origin切换、温漂、propwash、冻结和偏置阶跃；验证BMM350硬/软铁、倾斜补偿、磁偏角、Phi-angle Jacobian、电机停转/起转/油门变化磁扰动和恢复滞回。
7. **初始化可观性：** 验证静止重力只建立roll/pitch；Mag不可用时heading capability保持未建立；单天线GNSS course不被当作机体yaw；GNSS无Fix时系统不等待外部PPS启动。
8. **延迟与异常：** 注入 0–50 ms 的观测交付延迟，覆盖超龄、乱序、位置跳点、速度异常、丢包和 150 ms 历史压力。50 ms 为当前固件的入口有效期。调整生效时限前应验证已匹配的实时预算、物理历史和目标板回放容量。
9. **数值验证：** 与Pristine Upstream Host及Project Host参考实现比较；检查P对称性/正定性、NIS统计、长时漂移、有限值、误差反馈、状态重置和数值故障回退。
10. **资源验证：** H723目标编译、无heap检查、固定矩阵/内存映射、M3 1kHz WCET、shadow replay CPU占用、stack watermark和DTCM/AXI预算。
11. **闭环验证：** SIL/HIL验证位置/高度/航迹/返航能力门限与GNSS失锁/恢复行为；飞行放行仍由09号统一门禁决定。

### 11. KF-GINS设计决议摘要

- **采用：** KF-GINS 21维核心ESKF、双子样INS机械编排、误差反馈、GNSS松组合路线。
- **扩展：** GNSS速度观测（含天线杆臂速度补偿）、Baro高度观测和1维Baro bias；22维扩展统一覆盖Φ/Q/H/Joseph/误差反馈/checkpoint；Mag航向为质量门控的可选观测，初始化必须遵守yaw可观性约束。
- **不采用：** 原始桌面CMake可执行程序、动态Eigen矩阵/堆分配、yaml-cpp/abseil/file IO进入H723、GNSS course直接当机体yaw、GNSS丢失即停止INS传播。
- **公共边界：** 02号EstimatorPort与NavigationSnapshot/Capability/Health保持唯一；KF-GINS私有状态和协方差不外泄。
- **硬件基线：** 以 `doc/Flight.xlsx` 作为设计清单，并与现有 `board/` 源文件核验，不修改硬件清单；未来上机只通过CR更新实测差异。

##### 11.1 首版误差反馈与可选辅助源接纳

22维误差反馈reset遵循锁定KF-GINS的首阶Phi-angle算法：每次Joseph更新成功后立即stateFeedback、δx置零，reset Jacobian=I22；不另行引入未定义的高阶SO3协方差reset。Baro bias按+δb_h反馈，完整P保留交叉项。若改为高阶误差重置，必须升级数值参考/CR，不能声称与原上游逐步结果相同。

GNSS速度模型按3.2式；解析H采用同一error retraction，禁止留给实现者选择符号。设L=C*l、W=C*(ω×l)、Ω=ω_in^n，Ω_p/Ω_v为上游地球模型对局部NED位置/速度的导数，B=diag(1/(1+s_g))，S=diag(ω/(1+s_g))，skew为叉乘矩阵，则H_p=skew(L)Ω_p，H_v=I+skew(L)Ω_v，H_phi=skew(W)-skew(Ω)skew(L)，H_bg=-C*skew(l)*B，H_sg=-C*skew(l)*S，其余列0。式中 `l` 为**机体系**杆臂（IMU测量中心指向天线相位中心），`L=C·l` 为同一杆臂在NED系中的表示，因此由 `C·skew(l)=skew(C·l)·C` 可得等价形式 `H_bg=-skew(L)·C·B`、`H_sg=-skew(L)·C·S`。实现必须按机体系 `l` 与上述矩阵次序计算；把NED系 `L` 直接代入 `-C·skew(L)·B` 属于框架错误，会产生量级为杆臂×角速度的H偏差（本项目有限差分回归中表现为4–10%），不得以“两种写法等价”为由混用。残差=预测天线速度减实测，v反馈为减δv。Ω_p必须包含纬度/高度的Dr_inv转换，不能将m偏差直接加到rad。解析实现用按同retraction的中心差分验证，不用差分计算替代目标高频路径。

BMP585首版压力高度固定h=44330.77*(1-(p/101325)^(0.1902632))m，p为Pa且>0；温度仅用于芯片补偿/诊断，不额外套未定义温度公式。压力方差经dh/dp=-44330.77*0.1902632/101325*(p/101325)^(-0.8097368)平方传播，另加已标定floor。OSR/IIR/ODR必须readback且有效ODR≤100Hz；没有配置/延迟/噪声证据时BARO_AIDING=DISABLED。BMM350读取必须处理数据手册规定的I2C dummy与补偿/自检，不复制裸寄存器值当µT；MAG_AIDING同样默认DISABLED直到固定版本适配与标定通过。禁用辅助源是明确的Profile行为，IMU传播仍独立，自动位置/高度能力不虚构为有效。

##### 11.2 Checkpoint固定记录与回放量化边界

Checkpoint内部持久历史记录固定2304B（非公共网络格式），LE：offset0 schema:u16/flags:u16；4 generation:u32；8 sample_time:u64；16 imu_sequence:u32；20 fusion_revision:u32；24 journal_cursor:u32；28 calibration_version:u32；32 policy_revision:u32；36 previous_imu_sequence:u32；40 time_epoch:u32；44 state_epoch:u32；48 origin_id:u32；52 mapping_epoch:u32；56 boot_id:u64；64起23个double名义量顺序LLH3/vNED3/q_wxyz4/bg3/ba3/sg3/sa3/bh1（184B）；248起253个double P上三角（2024B）；2272..2303为内部扩展区：offset 2272/2273 分别存 GNSS position/velocity NIS 连续拒绝计数（u8，饱和到5）；其余字节与对齐填充为0。Checkpoint schema version=2，sizeof仍为2304B。previous_imu_sequence必须仍在delta ring，否则该checkpoint不可用。策略/标定版本引用在历史有效期间不可回收，容量不足拒绝新辅助job。δx恒为0，不偷偷序列化另一份22维向量。

最近IMU端点量化需等待左右两端样本均可见，刚到未来端点的观测最多等1100us，计入60ms job deadline。精确半间隔取较早端点；排序键仍用原始sample_time，额外记录chosen_imu_sequence。量化误差≤550us只在原始相邻dt≤1100us时成立；跨gap拒绝。观测恰在checkpoint时刻，先应用checkpoint已含的journal_cursor，再从下一条开始，禁止重复融合边界观测。

##### 11.3 IMU名义状态到公共CG导航状态

KF-GINS内部p/v及checkpoint LLH为IMU测量中心；QUAD公共Nav/Plant/Controller参考点统一CG。以l_c=IMU→CG的FRD杆臂（从vehicle_model中IMU安装点与重心唯一推导）输出p_CG=p_IMU+C*l_c，v_CG=v_IMU+C*(ω_ib×l_c)-ω_in×(C*l_c)。q和机体角速度不因平移改变。该变换不得再次改变Origin或把GNSS天线当CG。

公开位置误差Jacobian Jp=[I,0,skew(C*l_c),0...]；速度Jacobian使用本文件GNSS天线速度H同样的块结构，将l替换l_c，不增加接收机噪声R。公共std从J*P*Jᵀ对角开方，不能直接复制IMU点的方差。输出CG加速度需包含α×l和ω×(ω×l)及导航系项且时间对齐；首版未验证该补偿时ACCELERATION位清零，MPC/姿态控制不要求该可选位。

Host传感器模型反向计算IMU点运动再生成比力，PlantTruth与公共NavigationSnapshot都表示CG；用非零安装杆臂的旋转fixture验证不会出现同名position实际不同参考点。l_c与天线杆臂/电机位置都从各自唯一来源生成，不在不同YAML手填重复值。
