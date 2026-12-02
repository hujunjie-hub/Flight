# 四源时间同步与组合导航设计

组合导航要回答一个反复出现的问题。**一条量测在什么时刻、对哪个状态提供了多少新信息？** 以 UM982 的一条速度为例，§1 用 PPS 和接收机历元确定量测时刻，§2 说明 IMU 如何预测这时的运动，§3 把预测速度换到天线处再比较，§4 说明迟到的量测如何修正历史并追赶当前状态。气压与磁场也沿这条路径进入，只是观测模型和检验量不同。

| 工程问题 | 查阅入口 |
|---|---|
| 样本时刻和串口到达时刻相差多少，时间映射是否可信？ | [§1 四源对时](#1-四路数据怎样对齐) |
| IMU 比力为何加重力，发布状态为何要移到重心？ | [§2 惯导预测](#2-imu-怎样产生惯导预测) |
| 同一条 GNSS 报文中，位置采纳却出现速度创新拒绝，怎样解释？ | [§3.4 创新检验](#34-先检验创新再更新协方差) |
| 已入队却在当前导航输出找不到校正，应看哪里？ | [§4 回放与提交](#4-为什么延迟数据要回放) |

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

时间服务先要把本地计数器变成统一的微秒轴，再把 GNSS 历元贴到这条轴上。第一个问题是**速率**，第二个问题是**对应关系**。PPS 的相邻有效边沿提供实测的每秒 tick 数。RECTIMEA 把其中一个边沿关联到接收机的外部历元。

设 n 是扩展后的 TIM2 整数计数，nᵢ 是第 i 个本地映射段的原始锚点，tᵢ 是它对应的单调微秒时刻。斜率 αᵢ 的单位为 µs/tick。计数变化乘斜率得到相对锚点的实际时长。

$$
t_{\mathrm{mono}}(n)=t_i+\alpha_i(n-n_i).
$$

Δnⱼ 表示第 j 个有效 PPS 间隔的原始计数差，带横线的 Δn 是用于换算的每秒 tick 数估计。若一秒内计数偏多，每个 tick 的微秒值就应稍小。例如用于示意的计数器每秒累计 1,000,050 tick 时，目标斜率约为 0.999950 µs/tick。实现限制频偏及变化速度。以 n* 表示切换计数，先用旧斜率求其单调时刻 t*，再启用新斜率。

$$
\begin{aligned}
\Delta n_j&=n_j-n_{j-1},\qquad
\alpha_{\mathrm{target}}=\frac{10^6}{\overline{\Delta n}}\;\mathrm{\mu s/tick},\\
t_*&=t_i+\alpha_i(n_*-n_i),\\
t_{\mathrm{mono}}(n)&=t_*+\alpha_{i+1}(n-n_*)\quad(n\ge n_*).
\end{aligned}
$$

新旧两段在切换处都取同一个锚点，所以速率变化时钟值仍连续。旧捕获仍按其所属区间转换。IMU 的 n_DRDY 是硬件锁存的沿计数，δ_pipe 是配置管线时延（µs）。数据就绪发生在物理采样之后，所以从沿对应时刻扣除这段时延。

$$
t_{\mathrm{IMU}}=t_{\mathrm{mono}}(n_{\mathrm{DRDY}})-\delta_{\mathrm{pipe}}.
$$

PPS 间隔给出速率，RECTIMEA 给 PPS 边沿关联外部历元。BESTNAVA 的测量历元使用该外部映射换算。这样，串口排队增加的是观测年龄，观测仍落在原有物理时刻。失去外部参考后，IMU 和本地单调时间仍运行。普通 GNSS 辅助允许的映射不确定度上限为 1 ms，原点重建使用 100 µs。[时间服务](../sensor_device/time_base/systime.c) · [GNSS 历元换算](../middleware/sensor/sample_acquisition/sensor_gnss.c) · [入口时效](../middleware/contracts/contract_checks/algorithm_checks.h)

正常与降级策略交接时，仍在有效期内的迟到 GNSS 历元可沿用上一策略对应的观测窗口，融合时取两者较保守的噪声。该观测归入原策略的统计。隔离会关闭旧窗口。

## 2. IMU 怎样产生惯导预测

![ESKF 递推。名义状态和协方差分别由 IMU 驱动，辅助观测通过创新检验后，更新两者供下一拍使用。](figures/eskf-recursion.png)

图的上支路传播名义位置、速度和姿态，下支路传播误差协方差。辅助观测到来时，用同历元的预测生成创新。通过检验的量测同时纠正名义状态与协方差，随后返回两条预测支路。未通过检验的量测不进入校正步骤。

### 2.1 从角速度和比力到增量

以下 b 表示机体系 FRD，n 表示导航系 NED。C 的下标是源坐标系，上标是目标坐标系。角速度的两个下标依次为参考系和运动系，上标为表达坐标系。方括号下标 × 表示叉乘矩阵。

M2 给出安装与静态校准后的角速度 ω（rad/s）和比力 f（m/s²）。k 表示当前有效 IMU 样本，Δt 是它和前一样本的物理间隔（s）。用区间两端的平均值近似该段内的变化，再乘实际间隔，得到转角增量 Δθ（rad）与比力积分 Δv（m/s）。Δv 仍是机体系增量，后续必须旋转并加重力才能更新导航速度。

$$
\Delta\boldsymbol\theta_k
=\frac{\Delta t}{2}(\boldsymbol\omega_{k-1}+\boldsymbol\omega_k),\qquad
\Delta\mathbf v_k
=\frac{\Delta t}{2}(\mathbf f_{k-1}+\mathbf f_k).
$$

相邻间隔仅在 950–1,100 µs 内使用，且间隔比值偏差不得超过 1%。首条有效样本只建立前值，断序按间隙处理。滤波器估计的剩余陀螺零偏 b_g 以 rad/s 表示，乘间隔后是累积到这一步的角度误差。s_g 是无量纲比例误差，所以校正时先扣零偏造成的增量，再除以一加比例误差。

$$
\Delta\theta_{\mathrm{corr}}=\frac{\Delta\theta-b_g\Delta t}{1+s_g}.
$$

下式的当前和上一增量均已做零偏和比例补偿。下标 c 表示圆锥或划桨修正后的量。连续两次转动若轴向不同，交换次序会改变最终姿态，所以圆锥修正保留前后转角的叉乘。旋转期间比力方向也在改变，划桨项用本段转角对本段速度增量的叉乘，以及前后增量的交叉项补偿这种变化。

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

例如相邻转角同轴时，圆锥叉乘为零。若整个区间没有转动，划桨附加项也为零。修正在惯导机械编排中执行一次。[样本积分](../middleware/model/ins/kf_gins/backend_adapter/kf_gins_adapter.cpp) · [圆锥与划桨](../middleware/model/ins/kf_gins/trimmed_core/src/quad_core.cpp)

### 2.2 从比力得到 NED 速度与姿态

加速度计读到的是比力，也就是非重力作用产生的单位质量力。将 fᵇ 乘姿态矩阵换到 NED，再加当地重力 gⁿ，才得到用于运动传播的加速度。导航系也在旋转，速度方程的叉乘项和姿态方程的第二项分别补偿这种旋转对速度与姿态表达的影响。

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

i 为惯性系，e 为地固系。ω_ie 是地球自转率，ω_en 是随位置移动产生的导航系运输角速度，ω_in 为两者之和。三者在公式中用 NED 表达，单位 rad/s。ω_ib 用机体系表达，可由陀螺增量得到。速度方程中的 2 倍地球自转项是科氏补偿。实现先做半步预测，再在中点重算转率、重力和比力旋转，得到整步更新。

**检查符号。** 水平静止且 FRD 与 NED 对齐时，机体 Down 轴测得的比力约为 −9.81 m/s²，重力的 Down 分量约为 +9.81 m/s²。两项抵消，水平速度也近零，因而这一拍速度增量应接近零。只看加速度计的重力大小，无法由此判定机头朝向。

名义位置内部采用 WGS‑84 纬度、经度和椭球高。静止对准用重力建立横滚和俯仰，可信磁场辅助建立航向。单天线 GNSS 地速方向不能单独证明机头航向。

控制器需要重心状态。记 l_CG 为 IMU 指向重心的 FRD 杆臂（m），将它转到 NED 加到 IMU 位置。机体转动时，两点的速度和加速度也会不同。对该位移从惯性系求两次导数，角加速度 ω̇（rad/s²）与杆臂形成切向项，角速度 ω（rad/s）两次叉乘形成向心项。下式先在 FRD 表达两项，最后转到 NED 供发布。

$$
\mathbf a_{\mathrm{lever}}^b
=\dot{\boldsymbol\omega}^{\,b}\times\mathbf l_{\mathrm{CG}}
+\boldsymbol\omega^b\times(\boldsymbol\omega^b\times\mathbf l_{\mathrm{CG}}).
$$

发布时把杆臂项旋转到 NED，并按实现加入地球转率修正。杆臂非零却缺少可信角加速度时，清除公开加速度有效位。这个边界决定了 NMPC 何时用实测加速度初始化、何时改用它的命令种子。[重心运动学实现](../middleware/model/ins/kf_gins/navigation_estimator/cg_acceleration.hpp)

### 2.3 误差定义决定观测符号

名义状态携带实际导航解，用完整运动学传播。ESKF 另外估计名义值附近的小误差，因此姿态误差可用三个小角度表达，再通过旋转注入名义姿态。22 个分量按代码顺序如下。

| 分组 | 维数 | 单位与坐标 |
|---|---:|---|
| δp、δv | 3 + 3 | 局部 NED 位置误差 m、速度误差 m/s |
| δφ | 3 | 导航系小转角 rad，左乘姿态 |
| δb_g、δb_a | 3 + 3 | 陀螺和加速度计剩余零偏误差，分别为 rad/s 和 m/s² |
| δs_g、δs_a | 3 + 3 | 陀螺和加速度计剩余比例误差，无量纲 |
| δb_h | 1 | 气压高度偏置误差 m |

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

帽子表示名义估计，“true”表示真实状态。假如北向名义位置比真值大 0.4 m，按本工程定义北向 δp 就是 +0.4 m，注入时应从名义位置中减掉这一估计。实际实现先用局部曲率矩阵换算成大地坐标增量。§3 的残差符号从这个约定出发，包括姿态和高度偏置各自的注入方向。[完整误差反馈与状态索引](../middleware/model/ins/kf_gins/trimmed_core/include/kfgins/quad_types.hpp)

### 2.4 协方差为什么要单独传播

同一名义位置可以来自刚收到的有效 GNSS，也可以来自长时间纯惯导传播，估计可信度不同。协方差 P 记录各误差的方差和相互关联，提供下一次观测的融合增益。F 描述误差怎样随状态传播，G 映射过程白噪声 w，Q_c 是该噪声的连续谱密度，Δt_c 是本次协方差传播区间（s）。区间内用代表值建立转移矩阵 Φ，I 为 22 阶单位阵。

传播前的 P⁺ 经过 Φ 从两侧变换，反映已有误差的传播。然后加上区间内新注入的噪声 Q_d。Q₀ 是将噪声强度乘区间时长，梯形近似取其区间两端传播贡献的平均。式中的 P⁻ 是预测协方差，供后续观测检验使用。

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

每种量测先生成“用当前预测能看到什么”，然后用它与实际观测作差。GNSS 看到的是天线的位置与速度，气压看到的是包含偏置的相对高度，磁力计提供的是参考磁场在机体中的方向。三个模型共享 §2 的状态与误差定义。

### 3.1 GNSS 位置和速度的杆臂

小写 l 是 IMU 指向天线的 FRD 杆臂，大写 L 是转到 NED 后的同一杆臂，两者都用 m。p 与 v 是 IMU 处的预测位置和速度，下标 ant 是天线处的预测。位置只需要加转过的杆臂。速度还要对杆臂在 NED 中的表达求导。将 §2.2 旋转方程乘固定杆臂后，第一项是机体转动造成的线速度，第二项扣掉导航系自身旋转的贡献。

$$
\begin{aligned}
\mathbf L&=\mathbf C_b^n\mathbf l,\qquad \mathbf p_{\mathrm{ant}}=\mathbf p+\mathbf L,\\
\mathbf v_{\mathrm{ant}}
 &=\mathbf v+\mathbf C_b^n(\boldsymbol\omega_{ib}^b\times\mathbf l)
   -\boldsymbol\omega_{in}^n\times\mathbf L.
\end{aligned}
$$

例如天线离转轴 0.20 m、机体以 1 rad/s 绕该轴匀速转动，杆臂垂直于转轴时，忽略地球和导航系转率，天线比 IMU 多出 0.20 m/s 的切向速度。即使 IMU 位置静止，这部分也应进入 GNSS 速度预测。

位置 Jacobian 从 §2.3 的左乘误差定义出发。小角度扰动产生一项叉积，在预测减实测残差中取负，交换叉积两项后得到姿态块。r_p 是位置残差（m），H_p、H_φ 分别表示它对位置误差和小角度误差的灵敏度。I 是三阶单位矩阵。例如杆臂为零时，姿态块也消失，位置观测就不再通过这条直接几何关系感知姿态误差。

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

z_h 是相对原点的实测气压高度，ẑ_h 是模型预测，b_h 是气压高度偏置，p_D 是 NED 的 Down 位置。四者都以 m 表示，气压高度向上为正、p_D 向下为正。于是预测由 Down 位置取反再加偏置。把 §2.3 的真实位置和真实偏置代入实测模型，即得到两个负号。

$$
\widehat z_h-z_h
 =(-\widehat p_D+\widehat b_h)
  -[-(\widehat p_D-\delta p_D)+(\widehat b_h+\delta b_h)]
 =-\delta p_D-\delta b_h .
$$

例如真实位置在原点上方 2 m，Down 位置为 −2 m。若气压正偏置 0.3 m，则模型气压观测为 +2.3 m。单条气压能约束的是高度与偏置的组合，因此还需要 GNSS 等独立垂向证据区分升高和气压慢漂。气压采用估计采样时刻时，机体垂向速度越大，同样的时间误差就会带来越大的高度误差，故时间不确定度也计入观测方差。

### 3.3 磁场怎样提供航向

磁力计量到的是机体坐标的磁场。即使航向不变，横滚或俯仰也会改变机体前、右轴上的读数，所以要先消除倾斜。代码使用观测历元的横滚、俯仰和零偏航构造旋转，再取补偿磁场的水平分量 m₁、m₂。两者用相同磁场单位，atan2 给出水平场方向。D 是地理磁偏角，ψ_m 是对此航向的观测，ψ̂ 是同历元航向预测，r_ψ 是角度残差，均为 rad。

$$
\psi_m=D-\operatorname{atan2}(m_2,m_1),\qquad
r_\psi=\operatorname{remainder}(\widehat\psi-\psi_m,2\pi).
$$

例如预测 179°、观测 −179°，残差是 −2°。水平磁场过弱时，两个分量受轻微噪声就会造成很大的角度变化。俯仰接近表示奇异点时，欧拉航向也不适合更新。普通构建还要求磁校准有效。磁场和磁偏角的不确定度进入航向测量方差。[回放磁观测](../middleware/model/ins/kf_gins/observation_replay/ins_replay.cpp)

### 3.4 先检验创新，再更新协方差

**先问差异有多异常。** r 是预测与观测之差。H 把 22 维误差映射到当前观测的分量，η 是加到残差上的测量噪声，R 是它的协方差。例如果要检验东向速度，r 用 m/s，S 的方差分量用 m²/s²。S 还包含预测误差经 H 映射到观测空间的贡献，故相同大小的残差在不同不确定度下可能得到不同结论。

Cholesky 将 S 分解为下三角矩阵 L 与其转置，解出无量纲的白化残差 y，再对它取平方和。结果 ν 称为 NIS（归一化创新平方）。代码用三角求解即可得到该量。

$$
\begin{aligned}
r&=\widehat z-z\simeq H\delta\mathbf x+\eta,\qquad
S=HP^-H^\mathsf T+R,\\
S&=LL^\mathsf T,\qquad L\mathbf y=r,\\
\nu&=r^\mathsf T S^{-1}r=\mathbf y^\mathsf T\mathbf y.
\end{aligned}
$$

**分别看位置、速度和方向分量。** GNSS 位置与速度各做一次检验。水平检验用北、东的 2×2 边缘协方差块，并保留北东相关项。垂直用 Down 的方差。ν_NE、ν_D 是两个检验量，S_NE 与 S_DD 是相应协方差块。

$$
\nu_{\mathrm{NE}}=\mathbf r_{\mathrm{NE}}^\mathsf T
                  S_{\mathrm{NE}}^{-1}\mathbf r_{\mathrm{NE}},
\qquad
\nu_D=\frac{r_D^2}{S_{DD}}.
$$

| 一类 GNSS 观测的检验结果 | 滤波行为 |
|---|---|
| 水平 ≤ 9.2103，垂直 ≤ 6.6349 | 使用三轴更新 |
| 水平通过，垂直超界 | 使用北、东两轴，记一次该类的垂直拒绝 |
| 水平超界 | 本次整条位置或速度观测拒绝 |
| 水平块无效，无法可靠进行拆分 | 使用完整三轴 NIS 和 11.3449 门限 |

例如只有一轴有 0.30 m/s 的速度残差，其创新标准差为 0.10 m/s 时，平方归一值为 9。若标准差为 0.30 m/s，值为 1。以这一轴为 Down 时，前者越过垂直门限 6.6349，后者通过。排查 GNSS 创新拒绝时，核对观测类型、分量、残差和创新方差。

本机 PVT 必须在原测量历元后的 50 ms 内进入 Runtime FIFO。若有效 PVT 在队列中跨过该边界，M3 可在入队后的 3 ms 内处理，仍按原测量历元回放，并核对当前映射代、历元和传感器策略。

GNSS 的 250 ms 无数据计时由进入 M3 的 PVT 刷新。创新评估独立更新一致性和融合权重，连续不一致可使源降级。驱动故障和真实断流仍触发隔离。台架分别记录收包、入口拒绝、创新拒绝和队列丢弃，便于判断有效数据停在哪一层。

**通过后再决定改多少。** K 是从观测空间回到误差状态空间的增益，乘残差得到小误差估计。e⁻、e⁺ 分别是注入前后的剩余误差。把校正量从原误差中扣掉，剩余误差包括两部分：原估计未被修正的部分，以及经 K 进入的测量噪声。假定两者独立，取协方差得到 Joseph 形式。展开乘积并用 S 代换二阶项，即得代码使用的等价式。

$$
\begin{aligned}
K&=P^-H^\mathsf TS^{-1},\qquad
\delta\widehat{\mathbf x}=Kr,\qquad e^+=(I-KH)e^--K\eta,\\
P^+&=(I-KH)P^-(I-KH)^\mathsf T+KRK^\mathsf T\\
   &=P^- -KHP^- -(KHP^-)^\mathsf T+KSK^\mathsf T .
\end{aligned}
$$

用一个仅有位置的标量例子核对符号。若预测位置比观测大 0.40 m、预测方差为 0.25 m²、测量方差为 0.75 m²，则 K 为 0.25，估得位置误差 +0.10 m。按 §2.3 的符号约定，名义位置向观测方向减去 0.10 m。协方差则由 0.25 m² 降到 0.1875 m²。实际 22 维滤波也会利用交叉协方差修正相关状态。

生产代码求解小规模创新系统，校验更新的协方差并反馈名义状态。数值检查失败时保留上一个有效协方差。[拆分门限与状态定义](../middleware/model/ins/kf_gins/trimmed_core/include/kfgins/quad_types.hpp) · [创新检验、反馈与故障回退](../middleware/model/ins/kf_gins/trimmed_core/src/quad_core.cpp)

## 4. 为什么延迟数据要回放

GNSS 观测历元早于到达时刻。若拿到达时的位置直接计算残差，会把两时刻之间的运动也算成测量误差。辅助观测对齐到最近的 IMU 边界，回放从该边界之前的检查点恢复影子状态，追到最近已完成的 IMU／协方差边界才交换活动状态。

新的辅助观测到达时，如果对齐的 IMU 边界已经被当前影子状态越过，M3 保留观测并从更早的检查点重放。这个判断也覆盖观测时间略晚于检查点、但最近的 IMU 边界恰好等于检查点的情况。[回放游标](../middleware/model/ins/kf_gins/observation_replay/ins_replay.cpp)

按一个示意时序阅读下图。速度为 3 m/s 时，一条早 30 ms 的位置量测对应的位置比现在少走了 0.09 m。若把这 0.09 m 直接当作创新，会把真实运动误认为估计误差。回放先在历史处计算并注入更新，再用随后 IMU 和观测把修正传到现在。

![延迟观测回放与原子提交](figures/fusion-replay.png)

原生全速率按来源节奏接纳辅助观测。NMPC 或规划窗口可推迟非紧急回放，主传播照常运行。新观测落在影子游标已执行区间时，必须用新的起点覆盖。回放跨度和作业期限独立于样本入队有效期。

**检查点**保存可恢复的名义状态和协方差。**活动状态**是 M3 当前向下游提供的解。**影子状态**是后台从检查点重算的候选。只有影子追到完整边界且版本和日志一致时才提交，所以下游不会读取到一半已校正、一半尚未追赶的状态。

H723 的检查点槽由估计器单独持有，链接到 CPU 专用 DTCM。重置历史归零环索引与计数，并使已有检查点失效。新样本写入后才可访问对应槽。这样重建原点或重启估计器时，无需清零整块历史，也不会从前一代检查点恢复。[内存分配](07_实时调度与板级硬件资源设计.md#4-缓冲与内存)

| 排查现象 | 先查哪一段 |
|---|---|
| 设备样本存在，未入队 | 采集解码、时钟映射、数据／标定质量和入口有效期 |
| 已入队，未追到活动状态 | 队列容量、检查点是否覆盖、回放是否超期 |
| 已评估，未修正活动状态 | 该源的使用策略、创新门限和影子评估类型 |
| 输出有状态，位置模式仍不可用 | 导航能力有效位、不确定度与时效，以及 M4 对模式的要求 |

M3 发布重心状态、能力和诊断。M4 依据能力选择模式。[回放控制与提交](../middleware/model/ins/kf_gins/navigation_estimator/kf_gins_ins.cpp) · [资源与回放预算](07_实时调度与板级硬件资源设计.md) · [实测证据](09_需求验证实施与发布管理.md)
