# 四源时间同步与组合导航设计

**读法**。先确认每条样本在同一根时间轴上的位置，再看 IMU 如何产生连续预测，最后看三种辅助观测为何能修正对应状态。观测晚于其测量时刻抵达时，按 §4 回到正确的历史时刻更新，再追赶当前状态。

## 1. 四路数据怎样对齐

### 1.1 先保留物理时刻，再处理到达时刻

![四源时间基准](figures/sensor-time.png)

每行从器件读到导航量。**样本时刻**决定该观测在滤波器哪一步生效。**到达时刻**决定它还有多少时间可供处理。**发布时刻**记录快照何时对下游可见。SPI DMA、I2C 事务和 UART 解码的完成时间属于到达路径。

| 来源 | 采样基准 | 原生事件有效期 |
|---|---|---:|
| ADIS16505-2／1 kHz | TIM2_CH4 捕获 DRDY，扣除配置的管线延迟 | 5 ms |
| UM982／10 Hz | TIM2_CH3 PPS 配合 RECTIMEA，映射 BESTNAVA 的测量历元 | 50 ms |
| BMP585／约 100 Hz | 优先 DRDY，缺沿时只接受符合条件的受控转换时间窗 | 20 ms |
| BMM350／100 Hz | DRDY，本地时标。常规融合需要有效磁校准 | 20 ms |

### 1.2 从 PPS 间隔计算时钟斜率

设 n 是扩展后的 TIM2 原始 tick。每个连续映射段由原始锚点、对应单调微秒时刻和换算斜率确定。

$$
t_{\mathrm{mono}}(n)=t_i+\alpha_i(n-n_i).
$$

相邻正常 PPS 对应一秒。用若干有效 PPS 间隔估计每秒 tick 数，再将一秒的微秒数除以该估计值得到目标换算斜率。实现限制频偏及斜率变化速度。切换映射时先由旧段计算新锚点。

$$
\begin{aligned}
\Delta n_j&=n_j-n_{j-1},\qquad
\alpha_{\mathrm{target}}=\frac{10^6}{\overline{\Delta n}}\;\mathrm{\mu s/tick},\\
t_*&=t_i+\alpha_i(n_*-n_i),\\
t_{\mathrm{mono}}(n)&=t_*+\alpha_{i+1}(n-n_*)\quad(n\ge n_*).
\end{aligned}
$$

新旧两段在切换处都取同一个锚点，单调时钟连续。旧捕获仍按其所属区间转换。IMU 还要从 DRDY 时刻扣除管线时延。

$$
t_{\mathrm{IMU}}=t_{\mathrm{mono}}(n_{\mathrm{DRDY}})-\delta_{\mathrm{pipe}}.
$$

PPS 间隔给出速率，RECTIMEA 给 PPS 边沿关联外部历元。BESTNAVA 的测量历元使用该外部映射换算。这样，串口排队增加的是观测年龄，观测仍落在原有物理时刻。失去外部参考后，IMU 和本地单调时间仍运行。普通 GNSS 辅助允许的映射不确定度上限为 1 ms，原点重建使用 100 µs。[时间服务](../sensor_device/time_base/systime.c) · [GNSS 历元换算](../middleware/sensor/sample_acquisition/sensor_gnss.c) · [入口时效](../middleware/contracts/contract_checks/algorithm_checks.h)

## 2. IMU 怎样产生惯导预测

![ESKF 递推。名义状态和协方差分别由 IMU 驱动，辅助观测通过创新检验后，更新两者供下一拍使用。](figures/eskf-recursion.png)

图的上支路传播名义位置、速度和姿态，下支路传播误差协方差。辅助观测到来时，用同历元的预测生成创新。通过检验的量测同时纠正名义状态与协方差，随后返回两条预测支路。未通过检验的量测不进入校正步骤。

### 2.1 从角速度和比力到增量

以下 b 表示机体系 FRD，n 表示 NED。C 的下标是源坐标系，上标是目标坐标系。角速度的两个下标依次为参考系和运动系，上标为表达坐标系。方括号下标 × 表示叉乘矩阵。M2 给出安装与静态校准后的角速度和比力，按两个样本间的实际间隔作梯形积分。

$$
\Delta\boldsymbol\theta_k
=\frac{\Delta t}{2}(\boldsymbol\omega_{k-1}+\boldsymbol\omega_k),\qquad
\Delta\mathbf v_k
=\frac{\Delta t}{2}(\mathbf f_{k-1}+\mathbf f_k).
$$

相邻间隔仅在 950–1,100 µs 内使用，且间隔比值偏差不得超过 1%。首条有效样本只建立前值，断序按间隙处理。再从积分量扣除剩余零偏、除以比例因子。以单个陀螺轴为例。

$$
\Delta\theta_{\mathrm{corr}}=\frac{\Delta\theta-b_g\Delta t}{1+s_g}.
$$

下式输入均为已做零偏和比例补偿的增量。结合当前与上一增量作圆锥和划桨修正。

$$
\begin{aligned}
\Delta\boldsymbol\theta_{\mathrm c}
 &=\Delta\boldsymbol\theta_k
   +\tfrac1{12}\Delta\boldsymbol\theta_{k-1}\times\Delta\boldsymbol\theta_k,\\
\Delta\mathbf v_{\mathrm c}^b
 &=\Delta\mathbf v_k
   +\tfrac12\Delta\boldsymbol\theta_k\times\Delta\mathbf v_k\\
 &\quad+\tfrac1{12}\left(
  \Delta\boldsymbol\theta_{k-1}\times\Delta\mathbf v_k
  +\Delta\mathbf v_{k-1}\times\Delta\boldsymbol\theta_k\right).
\end{aligned}
$$

有限转动的次序会影响姿态，积分期间比力方向也在变。第一式修正前后转动的耦合，第二式修正比力在转动期间的积分。生产实现只在惯导机械编排中执行这组修正。[样本积分](../middleware/model/ins/kf_gins/backend_adapter/kf_gins_adapter.cpp) · [圆锥与划桨](../middleware/model/ins/kf_gins/trimmed_core/src/quad_core.cpp)

### 2.2 从比力得到 NED 速度与姿态

IMU 读到的是比力。旋转到 NED 后加当地重力，并计入转动坐标系补偿：

$$
\begin{aligned}
\dot{\mathbf v}^{\,n}
 &=\mathbf C_b^n\mathbf f^b+\mathbf g^n
   -(2\boldsymbol\omega_{ie}^n+\boldsymbol\omega_{en}^n)\times\mathbf v^n,\\
\dot{\mathbf C}_b^n
 &=\mathbf C_b^n[\boldsymbol\omega_{ib}^b]_\times
   -[\boldsymbol\omega_{in}^n]_\times\mathbf C_b^n,\quad
\boldsymbol\omega_{in}^n=\boldsymbol\omega_{ie}^n+\boldsymbol\omega_{en}^n .
\end{aligned}
$$

i 为惯性系，e 为地固系。速度方程包含地球自转率和沿地球表面移动产生的导航系转率。实现先做半步预测，再在中点重算转率、重力和比力旋转，得到整步更新。水平静止且机体系与 NED 对齐时，比力沿 FRD 上方、大小接近 g。加上重力后速度增量接近零，可用这一例子核对安装方向和符号。

名义位置内部采用 WGS‑84 纬度、经度和椭球高。静止对准用重力建立横滚和俯仰，可信磁场辅助建立航向。单天线 GNSS 地速方向不能单独证明机头航向。

控制器使用重心状态。从 IMU 位置走到重心，先把机体杆臂转到 NED 再相加。对该位移在惯性系内求两次导数，杆臂加速度分为切向和向心两项。

$$
\mathbf a_{\mathrm{lever}}^b
=\dot{\boldsymbol\omega}^{\,b}\times\mathbf l_{\mathrm{CG}}
+\boldsymbol\omega^b\times(\boldsymbol\omega^b\times\mathbf l_{\mathrm{CG}}).
$$

发布时把杆臂项旋转到 NED，并按实现加入地球转率修正。杆臂非零却缺少可信角加速度时，清除公开加速度有效位。这个边界决定了 NMPC 何时用实测加速度初始化、何时改用它的命令种子。[重心运动学实现](../middleware/model/ins/kf_gins/navigation_estimator/cg_acceleration.hpp)

### 2.3 误差定义决定观测符号

名义状态用于动力学传播，22 维小误差用于表达不确定性和观测修正。按项目顺序：

$$
\delta\mathbf x=
\left[\delta\mathbf p^\mathsf T,\delta\mathbf v^\mathsf T,\delta\boldsymbol\phi^\mathsf T,
\delta\mathbf b_g^\mathsf T,\delta\mathbf b_a^\mathsf T,
\delta\mathbf s_g^\mathsf T,\delta\mathbf s_a^\mathsf T,\delta b_h\right]^\mathsf T .
$$

位置、速度用“名义减误差”。姿态用导航系小角度左乘。IMU 零偏、比例和气压偏置用“名义加误差”。在局部切空间：

$$
\begin{aligned}
\mathbf p_{\mathrm{true}}&\simeq\widehat{\mathbf p}-\delta\mathbf p,\qquad
\mathbf v_{\mathrm{true}}=\widehat{\mathbf v}-\delta\mathbf v,\\
\mathbf C_{\mathrm{true}}&=\exp([\delta\boldsymbol\phi]_\times)\widehat{\mathbf C},\qquad
b_{h,\mathrm{true}}=\widehat b_h+\delta b_h .
\end{aligned}
$$

实际位置反馈通过地球曲率矩阵把局部位置误差换算为大地坐标增量。下文的 Jacobian 都由这一套误差反馈定义推导。[完整误差反馈与状态索引](../middleware/model/ins/kf_gins/trimmed_core/include/kfgins/quad_types.hpp)

### 2.4 协方差为什么要单独传播

误差动力学线性化为状态项加过程白噪声项，噪声谱密度记为 Qc。在单个协方差区间内用代表值建立误差转移矩阵，再以区间两端的梯形近似积分噪声。

$$
\begin{aligned}
\delta\dot{\mathbf x}&=F\delta\mathbf x+G\mathbf w,\qquad
\Phi=\exp(F\Delta t_c)\simeq I+F\Delta t_c,\\
Q_0&=GQ_cG^\mathsf T\Delta t_c,\\
Q_d&\simeq\tfrac12(\Phi Q_0\Phi^\mathsf T+Q_0),\\
P^-&=\Phi P^+\Phi^\mathsf T+Q_d .
\end{aligned}
$$

气压偏置按随机游走建模，名义步内保持，误差协方差增量等于偏置谱密度乘传播时长。与其他状态的相关性来自联合观测更新。每条有效 IMU 推进名义状态，多个连续增量可聚合计算协方差，使用固定双精度工作区。检查点在协方差边界形成，回放同时还原名义状态与协方差。[连续模型与协方差递推](../middleware/model/ins/kf_gins/trimmed_core/src/quad_core.cpp)

## 3. 辅助观测怎样改正状态

### 3.1 GNSS 位置和速度的杆臂

小写 l 是 IMU 指向天线的 FRD 杆臂，大写 L 是转到 NED 后的同一杆臂。天线位置等于 IMU 位置加 L。求速度时，将 §2.2 的旋转方程乘以固定杆臂，对 L 求导。

$$
\begin{aligned}
\mathbf L&=\mathbf C_b^n\mathbf l,\qquad \mathbf p_{\mathrm{ant}}=\mathbf p+\mathbf L,\\
\mathbf v_{\mathrm{ant}}
 &=\mathbf v+\mathbf C_b^n(\boldsymbol\omega_{ib}^b\times\mathbf l)
   -\boldsymbol\omega_{in}^n\times\mathbf L.
\end{aligned}
$$

绕轴转动也会改变天线速度。位置 Jacobian 从 §2.3 的左乘误差定义出发。小角度扰动产生一项叉积，在预测减实测残差中取负，交换叉积两项后得到姿态块。

$$
\begin{aligned}
\mathbf L_{\mathrm{true}}&\simeq\mathbf L+\delta\boldsymbol\phi\times\mathbf L,\\
\mathbf r_p&\simeq\delta\mathbf p-\delta\boldsymbol\phi\times\mathbf L
           =\delta\mathbf p+[\mathbf L]_\times\delta\boldsymbol\phi,\\
H_p&=I,\qquad H_\phi=[\mathbf L]_\times.
\end{aligned}
$$

速度的完整 Jacobian 还考虑机体转动、导航系转率及陀螺剩余误差。[GNSS 观测函数与导数](../middleware/model/ins/kf_gins/trimmed_core/src/quad_models.cpp)

### 3.2 气压高度的符号与偏置

把压力高度减去当前原点的气压参考得到观测。气压高度向上为正，所以预测由 Down 位置取反，再加气压偏置。将 §2.3 中的真实位置与偏置代入，忽略噪声后，预测减实测的残差为

$$
\widehat z_h-z_h
 =(-\widehat p_D+\widehat b_h)
  -[-(\widehat p_D-\delta p_D)+(\widehat b_h+\delta b_h)]
 =-\delta p_D-\delta b_h .
$$

因此气压 Jacobian 在 Down 位置和气压偏置分量上均为 −1。气压与 GNSS 的垂向证据共同区分高度变化和气压慢漂。气压使用估计采样时刻时，垂向速度造成的时间误差纳入观测方差。

### 3.3 磁场怎样提供航向

在观测对应的回放姿态上用横滚和俯仰补偿机体磁场。取水平投影的反正切，与磁偏角 D 组合得到观测。创新取最短角差。

$$
\psi_m=D-\operatorname{atan2}(m_2,m_1),\qquad
r_\psi=\operatorname{remainder}(\widehat\psi-\psi_m,2\pi).
$$

水平场强过小或俯仰接近表示奇异时拒绝更新。普通构建依赖有效磁校准。磁场不确定度和磁偏角不确定度进入航向噪声，航向只改正其可观误差。[回放磁观测](../middleware/model/ins/kf_gins/observation_replay/ins_replay.cpp)

### 3.4 先检验创新，再更新协方差

残差统一取预测减实测。若预测误差和测量噪声独立，创新协方差是这两项协方差之和。用 Cholesky 分解及三角求解将残差按协方差缩放，得到尺度无关的检验量。

$$
\begin{aligned}
r&=\widehat z-z\simeq H\delta\mathbf x+\eta,\qquad
S=HP^-H^\mathsf T+R,\\
S&=LL^\mathsf T,\qquad L\mathbf y=r,\\
\nu&=r^\mathsf T S^{-1}r=\mathbf y^\mathsf T\mathbf y.
\end{aligned}
$$

GNSS 的位置和速度分别检验。对每类观测，水平 2 自由度门限 9.2103，垂直 1 自由度门限 6.6349。水平通过而垂直失败时仅保留水平分量。水平失败时整条位置或速度观测拒绝。无法可靠分解时使用三自由度门限。单次创新拒绝与源隔离分开，GNSS 源级无数据门限为 250 ms。

检验通过后，求增益与误差估计。更新后误差由剩余预测误差与经增益传播的测量噪声组成。取协方差即 Joseph 形式，展开并合并含增益的二阶项得到实现使用的等价式。

$$
\begin{aligned}
K&=P^-H^\mathsf TS^{-1},\qquad
\delta\widehat{\mathbf x}=Kr,\qquad e^+=(I-KH)e^--K\eta,\\
P^+&=(I-KH)P^-(I-KH)^\mathsf T+KRK^\mathsf T\\
   &=P^- -KHP^- -(KHP^-)^\mathsf T+KSK^\mathsf T .
\end{aligned}
$$

生产代码求解小规模创新系统，校验更新的协方差并反馈名义状态。数值检查失败时保留上一个有效协方差。[创新检验、反馈与故障回退](../middleware/model/ins/kf_gins/trimmed_core/src/quad_core.cpp)

## 4. 为什么延迟数据要回放

GNSS 观测历元早于到达时刻。若拿到达时的位置直接计算残差，会把两时刻之间的运动也算成测量误差。回放从观测历元之前或同一时刻的检查点恢复影子状态，按历元重放 IMU 和辅助观测，追到最近已完成的 IMU／协方差边界才交换活动状态。

![延迟观测回放与原子提交](figures/fusion-replay.png)

原生全速率按来源节奏接纳辅助观测。NMPC 或规划窗口可推迟非紧急回放，主传播照常运行。新观测落在影子游标已执行区间时，必须用新的起点覆盖。回放跨度和作业期限独立于样本入队有效期。

| 排查现象 | 先查哪一段 |
|---|---|
| 设备样本存在，未入队 | 采集解码、时钟映射、数据／标定质量和入口有效期 |
| 已入队，未追到活动状态 | 队列容量、检查点是否覆盖、回放是否超期 |
| 已评估，未修正活动状态 | 该源的使用策略、创新门限和影子评估类型 |
| 输出有状态，位置模式仍不可用 | 导航能力有效位、不确定度与时效，以及 M4 对模式的要求 |

M3 发布重心状态、能力和诊断。M4 依据能力选择模式。[回放控制与提交](../middleware/model/ins/kf_gins/navigation_estimator/kf_gins_ins.cpp) · [资源与回放预算](07_实时调度与板级硬件资源设计.md) · [实测证据](09_需求验证实施与发布管理.md)
