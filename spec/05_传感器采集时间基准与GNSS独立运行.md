# 四源时间同步与组合导航设计

**读法**。先确认每条样本在同一根时间轴上的位置，再看 IMU 如何产生连续预测，最后看三种辅助观测为何能修正对应状态。观测晚于其测量时刻抵达时，按 §4 回到正确的历史时刻更新，再追赶当前状态。

## 1. 四路数据怎样对齐

### 1.1 先保留物理时刻，再处理到达时刻

```mermaid
%%{init: {"flowchart":{"curve":"linear","nodeSpacing":20,"rankSpacing":28}}}%%
flowchart TB
    I["ADIS<br/>DRDY 捕获"] --> TI["TIM2_CH4<br/>扣除管线延迟"]
    G["UM982<br/>BESTNAVA 历元"] --> TG["TIM2_CH3 PPS<br/>配对 RECTIMEA 后映射"]
    B["BMP585／BMM350<br/>DRDY 捕获"] --> TB["本地单调时间<br/>气压可用受控时间窗"]
    classDef source fill:#f0f4f8,stroke:#8798ab,color:#23354a
    classDef time fill:#eaf2ff,stroke:#5579ae,color:#172d4c
    class I,G,B source
    class TI,TG,TB time
```

上排是各器件的物理时刻，下排是换算为 FCU 单调微秒的路径。**样本时刻**决定该观测在滤波器哪一步生效。**到达时刻**决定它还有多少时间可供处理。**发布时刻**记录快照何时对下游可见。SPI DMA、I2C 事务和 UART 解码的完成时间属于到达路径。

| 来源 | 采样基准 | 原生事件有效期 |
|---|---|---:|
| ADIS16505-2／1 kHz | TIM2_CH4 捕获 DRDY，扣除配置的管线延迟 | 5 ms |
| UM982／10 Hz | TIM2_CH3 PPS 配合 RECTIMEA，映射 BESTNAVA 的测量历元 | 50 ms |
| BMP585／约 100 Hz | 优先 DRDY，缺沿时只接受符合条件的受控转换时间窗 | 20 ms |
| BMM350／100 Hz | DRDY，本地时标。常规融合需要有效磁校准 | 20 ms |

### 1.2 从 PPS 间隔计算时钟斜率

设 $n$ 是扩展后的 TIM2 原始 tick。第 $i$ 个连续映射段由原始锚点 $n_i$、对应单调微秒时刻 $t_i$ 和速率 $\alpha_i$ 决定：

$$
t_{\mathrm{mono}}(n)=t_i+\alpha_i(n-n_i).
$$

相邻正常 PPS 对应一秒，原始间隔为 $\Delta n_j=n_j-n_{j-1}$。若若干有效间隔估计出的每秒 tick 数为 $\overline{\Delta n}$，其目标换算斜率为 $10^6/\overline{\Delta n}$ 微秒每 tick。实现以有界频偏和有界变化率更新斜率。在原始 tick $n_*$ 切换映射时，先由旧段计算新锚点：

$$
t_* = t_i+\alpha_i(n_*-n_i),\qquad
t_{\mathrm{mono}}(n)=t_*+\alpha_{i+1}(n-n_*)\quad(n\ge n_*).
$$

两式在 $n_*$ 处取值相同，所以修正的是速率，单调时钟在切换点连续。旧捕获仍按该时刻对应的映射转换。IMU 的物理样本时刻为 $t_{\mathrm{IMU}}=t_{\mathrm{mono}}(n_{\mathrm{DRDY}})-\delta_{\mathrm{pipe}}$。

PPS 间隔给出速率，RECTIMEA 给 PPS 边沿关联外部历元。BESTNAVA 的测量历元使用该外部映射换算。这样，串口排队增加的是观测年龄，观测仍落在原有物理时刻。失去外部参考后，IMU 和本地单调时间仍运行。普通 GNSS 辅助允许的映射不确定度上限为 1 ms，原点重建使用 100 µs。[时间服务](../sensor_device/time_base/systime.c) · [GNSS 历元换算](../middleware/sensor/sample_acquisition/sensor_gnss.c) · [入口时效](../middleware/contracts/contract_checks/algorithm_checks.h)

## 2. IMU 怎样产生惯导预测

### 2.1 从角速度和比力到增量

用 $\mathbf C_b^n$ 表示 FRD 到 NED 的旋转，$[\,\cdot\,]_\times$ 表示叉乘矩阵，$\boldsymbol\omega_{ab}^c$ 表示坐标系 $b$ 相对 $a$ 的角速度并用 $c$ 表达。上标 $b$ 为机体系，上标 $n$ 为 NED。M2 先处理安装和静态校准，给出角速度与比力。两条相邻样本的有效间隔为 $\Delta t$，梯形积分产生：

$$
\Delta\boldsymbol\theta_k
=\frac{\Delta t}{2}(\boldsymbol\omega_{k-1}+\boldsymbol\omega_k),\qquad
\Delta\mathbf v_k
=\frac{\Delta t}{2}(\mathbf f_{k-1}+\mathbf f_k).
$$

相邻间隔仅在 950–1,100 µs 内使用，且间隔比值偏差不得超过 1%。首条有效样本只建立前值，断序按间隙处理。滤波器在积分量上扣除当前估计的剩余零偏并除以比例：例如每个陀螺轴按 $(\Delta\theta-b_g\Delta t)/(1+s_g)$ 补偿。随后，用补偿后的当前增量与上一增量加上圆锥和划桨修正：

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

$i$ 为惯性系、$e$ 为地固系。$\boldsymbol\omega_{ie}^n$ 是地球自转项，$\boldsymbol\omega_{en}^n$ 是沿地球表面移动产生的导航系转率。实现先做半步预测，再用中点位置与速度重新评估转率、重力和比力旋转，得到整步更新。在水平静止且机体系与 NED 对齐的近似下，$\mathbf f^b\simeq(0,0,-g)^\mathsf T$，加重力后速度增量接近零。用这个例子可以检查 FRD 安装方向与重力符号。

名义位置内部采用 WGS‑84 纬度、经度和椭球高。静止对准用重力建立横滚和俯仰，可信磁场辅助建立航向。单天线 GNSS 地速方向不能单独证明机头航向。

控制器使用重心状态。设 $\mathbf l_{\mathrm{CG}}$ 是 IMU 指向重心的固定机体杆臂，位置要加上 $\mathbf C_b^n\mathbf l_{\mathrm{CG}}$。对该位移求两次导数，惯性系中的杆臂加速度由切向与向心两项组成：

$$
\mathbf a_{\mathrm{lever}}^{,b}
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

线性化误差模型为 $\delta\dot{\mathbf x}=F\delta\mathbf x+G\mathbf w$，$\mathbf w$ 是谱密度为 $Q_c$ 的过程白噪声。把一个协方差区间内的 $F,G$ 视作代表值，有 $\Phi=\exp(F\Delta t_c)\simeq I+F\Delta t_c$。过程噪声积分用区间两端作梯形近似：

$$
\begin{aligned}
Q_0&=GQ_cG^\mathsf T\Delta t_c,\\
Q_d&\simeq\tfrac12(\Phi Q_0\Phi^\mathsf T+Q_0),\\
P^-&=\Phi P^+\Phi^\mathsf T+Q_d .
\end{aligned}
$$

气压偏置按随机游走建模，名义步内保持，误差协方差每步增加 $q_{b_h}\Delta t_c$。与其他状态的相关性来自联合观测更新。实现对每条有效 IMU 推进名义状态，对多个连续增量聚合计算协方差，使用固定双精度工作区。检查点在协方差边界形成，回放需要同时还原名义状态与协方差。[连续模型与协方差递推](../middleware/model/ins/kf_gins/trimmed_core/src/quad_core.cpp)

## 3. 辅助观测怎样改正状态

### 3.1 GNSS 位置和速度的杆臂

设 $\mathbf l$ 为 IMU 指向天线的 FRD 杆臂，$\mathbf L=\mathbf C_b^n\mathbf l$。局部位置预测为 $\mathbf p_{\mathrm{ant}}=\mathbf p+\mathbf L$。速度要对 $\mathbf L$ 求导，将 §2.2 的旋转方程乘以固定杆臂，得到：

$$
\mathbf v_{\mathrm{ant}}
 =\mathbf v+\mathbf C_b^n(\boldsymbol\omega_{ib}^b\times\mathbf l)
   -\boldsymbol\omega_{in}^n\times\mathbf L.
$$

因此，绕轴转动也会改变天线速度。位置的 Jacobian 同理从误差定义求出：$\mathbf L_{\mathrm{true}}\simeq\mathbf L+\delta\boldsymbol\phi\times\mathbf L$，所以预测减实测的位置残差近似为 $\delta\mathbf p+[\mathbf L]_\times\delta\boldsymbol\phi$。这给出 $H_p=I$、$H_\phi=[\mathbf L]_\times$。速度的完整 Jacobian 考虑机体转动、导航系转率及陀螺剩余误差。[GNSS 观测函数与导数](../middleware/model/ins/kf_gins/trimmed_core/src/quad_models.cpp)

### 3.2 气压高度的符号与偏置

把压力高度减去当前原点的气压参考，得到观测 $z_h$。以 NED Down 量书写的预测为 $\widehat z_h=-\widehat p_D+\widehat b_h$。代入 $p_{D,\mathrm{true}}=\widehat p_D-\delta p_D$ 和 $b_{h,\mathrm{true}}=\widehat b_h+\delta b_h$，忽略噪声后：

$$
\widehat z_h-z_h
 =(-\widehat p_D+\widehat b_h)
  -[-(\widehat p_D-\delta p_D)+(\widehat b_h+\delta b_h)]
 =-\delta p_D-\delta b_h .
$$

因此气压 Jacobian 在 Down 位置和气压偏置分量上均为 $-1$。气压与 GNSS 的垂向证据共同区分高度变化和气压慢漂。气压使用估计采样时刻时，垂向速度造成的时间误差纳入观测方差。

### 3.3 磁场怎样提供航向

在观测对应的回放姿态上，用当前横滚和俯仰补偿机体磁场。对补偿后的水平投影 $(m_1,m_2)$，磁偏角为 $D$，航向观测为

$$
\psi_m=D-\operatorname{atan2}(m_2,m_1),\qquad
r_\psi=\operatorname{remainder}(\widehat\psi-\psi_m,2\pi).
$$

水平场强过小或俯仰接近表示奇异时拒绝更新。普通构建依赖有效磁校准。磁场不确定度和磁偏角不确定度进入航向噪声，航向只改正其可观误差。[回放磁观测](../middleware/model/ins/kf_gins/observation_replay/ins_replay.cpp)

### 3.4 先检验创新，再更新协方差

统一令 $r=\widehat z-z$，$r\simeq H\delta\mathbf x+\eta$，$\eta$ 的协方差为 $R$。误差与测量噪声独立时，创新协方差是 $S=HP^-H^\mathsf T+R$。用 Cholesky 分解 $S=L L^\mathsf T$，求解 $L\mathbf y=r$，得到尺度无关的检验量：

$$
\nu=r^\mathsf T S^{-1}r=\mathbf y^\mathsf T\mathbf y .
$$

GNSS 的位置和速度分别检验。对每类观测，水平 2 自由度门限 9.2103，垂直 1 自由度门限 6.6349。水平通过而垂直失败时仅保留水平分量。水平失败时整条位置或速度观测拒绝。无法可靠分解时使用三自由度门限。单次创新拒绝与源隔离分开，GNSS 源级无数据门限为 250 ms。

通过检验后，计算 $K=P^-H^\mathsf TS^{-1}$ 和 $\delta\widehat{\mathbf x}=Kr$。以 $e^+=(I-KH)e^- -K\eta$ 为更新后误差，可直接求得 Joseph 形式及实现中的等价式：

$$
\begin{aligned}
P^+&=(I-KH)P^-(I-KH)^\mathsf T+KRK^\mathsf T\\
   &=P^- -KHP^- -(KHP^-)^\mathsf T+KSK^\mathsf T .
\end{aligned}
$$

生产代码求解小规模创新系统，校验更新的协方差并反馈名义状态。数值检查失败时保留上一个有效协方差。[创新检验、反馈与故障回退](../middleware/model/ins/kf_gins/trimmed_core/src/quad_core.cpp)

## 4. 为什么延迟数据要回放

如果 GNSS 在 $t_a$ 抵达，而其测量对应 $t_m<t_a$，用 $t_a$ 的位置计算残差会混进 $[t_m,t_a]$ 内的运动。回放从 $t_c\le t_m$ 的检查点恢复影子状态，按观测历元重放 IMU 和辅助观测，追到最近已完成的 IMU／协方差边界才交换活动状态。

```mermaid
%%{init: {"flowchart":{"curve":"linear","rankSpacing":28,"nodeSpacing":20}}}%%
flowchart TB
    J["01  入队<br/>检验时效、质量与版本"]
    H["02  选检查点<br/>恢复影子状态"]
    R["03  限额回放<br/>追到已完成边界"]
    V{"04  能否提交？"}
    J --> H --> R --> V
    V -->|"版本一致且日志闭合"| OK["提交候选<br/>更新覆盖的检查点"]
    V -->|"日志或边界仍在变化"| WAIT["后续继续或重选基点"]
    V -->|"过期或不可恢复"| DROP["保留活动状态<br/>统计失败或丢弃原因"]
    classDef run fill:#eaf2ff,stroke:#5579ae,color:#172d4c
    classDef decision fill:#fff4dc,stroke:#b8873d,color:#4a3214
    classDef ok fill:#e5f5ef,stroke:#428575,color:#123c34
    classDef hold fill:#f0f4f8,stroke:#8798ab,color:#23354a
    classDef stop fill:#fcebe6,stroke:#ad6455,color:#5b2b24
    class J,H,R run
    class V decision
    class OK ok
    class WAIT hold
    class DROP stop
```

原生全速率按来源节奏接纳辅助观测。NMPC 或规划窗口可推迟非紧急回放，主传播照常运行。新观测落在影子游标已执行区间时，必须用新的起点覆盖。回放跨度和作业期限独立于样本入队有效期。

| 排查现象 | 先查哪一段 |
|---|---|
| 设备样本存在，未入队 | 采集解码、时钟映射、数据／标定质量和入口有效期 |
| 已入队，未追到活动状态 | 队列容量、检查点是否覆盖、回放是否超期 |
| 已评估，未修正活动状态 | 该源的使用策略、创新门限和影子评估类型 |
| 输出有状态，位置模式仍不可用 | 导航能力有效位、不确定度与时效，以及 M4 对模式的要求 |

M3 发布重心状态、能力和诊断。M4 依据能力选择模式。[回放控制与提交](../middleware/model/ins/kf_gins/navigation_estimator/kf_gins_ins.cpp) · [资源与回放预算](07_实时调度与板级硬件资源设计.md) · [实测证据](09_需求验证实施与发布管理.md)
