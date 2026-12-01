# 时间同步与组合导航

```mermaid
flowchart LR
    IMU["ADIS DRDY"] --> T["TIM2 捕获"]
    GPS["UM982 PPS"] --> T
    T --> S["连续 tick 到单调微秒映射"]
    GPS2["UM982 RECTIMEA"] --> C["外部历元与 PPS 配对"]
    S --> C
    GPS3["UM982 BESTNAVA"] --> C
    S --> U["IMU 捕获时刻减管线延迟"]
    U --> P["KF-GINS 名义惯导传播"]
    C --> J["辅助观测日志"]
    B["BMP585／BMM350 DRDY"] --> J
    P --> H["IMU 增量与检查点"]
    H --> R["有界影子回放"]
    J --> R
    R -->|"同一 IMU 边界提交"| P
    P --> O["重心状态、能力与健康"]
```

## 1. 从硬件沿到样本时刻

在第 i 段映射，以原始 tick $n_i$、单调时刻 $t_i$ 为连续锚点。PPS 观测间隔 $n_j-n_{j-1}$ 对应约 1 s，用于估计转换斜率。每次变更从原映射计算新锚点 $t_i$，斜率有界调整。历史捕获继续使用当时的映射。

$$
t_\mathrm{mono}(n)=t_i+\alpha_i(n-n_i),\qquad
\alpha_\mathrm{target}\simeq\frac{10^6}{\overline{n_j-n_{j-1}}}\ \mathrm{\mu s/tick},\qquad
t_{\mathrm{IMU}}=t_\mathrm{mono}(n_\mathrm{DRDY})-\delta_\mathrm{pipe}.
$$

PPS 负责本地频率修正及外部历元锚定。RECTIMEA 建立外部映射，BESTNAVA 使用自身测量历元。外部映射失效时，IMU 和本地单调时钟继续。GNSS 辅助允许映射不确定度 ≤1 ms，原点重建 ≤100 µs。[时间服务](../sensor_device/time_base/) · [GNSS 历元处理](../middleware/sensor/sample_acquisition/sensor_gnss.c)

| 观测 | 时间来源 | 原生 TTL |
|---|---|---:|
| ADIS16505-2／1 kHz | TIM2_CH4 捕获 DRDY，扣除管线延迟 | 5 ms |
| UM982／10 Hz | TIM2_CH3 PPS 与接收机历元映射 | 50 ms |
| BMP585／约 100 Hz | DRDY；捕获缺失可用受控转换时间窗并报告不确定度 | 20 ms |
| BMM350／100 Hz | DRDY，常规融合要求磁校准 | 20 ms |

## 2. 惯导预测与误差状态

静止对准用重力确定横滚和俯仰，可信磁场辅助航向。地理初始化使用有效 GNSS 或配置锚点。GNSS course 只描述地速方向。

M2 输出标定后的 FRD 比力 $f$ 和角速度 $\omega$。用真实采样间隔 $\Delta t$ 构造增量，滤波器再做剩余零偏／比例修正和一次双子样圆锥划桨补偿。

$$
\Delta\theta_k=\tfrac{\Delta t}{2}(\omega_{k-1}+\omega_k),\qquad
\Delta v_k=\tfrac{\Delta t}{2}(f_{k-1}+f_k).
$$

样本间隔 950–1,100 µs，相邻间隔比值偏差 ≤1%。主传播对每个有效增量执行。22 维误差分量为 $\delta x=(\delta p,\delta v,\delta\phi,\delta b_g,\delta b_a,\delta s_g,\delta s_a,\delta b_h)$。用 $F,G$ 表示 KF-GINS 线性化系统及过程噪声映射，在协方差步长 $\Delta t_c$ 上：

$$
\Phi=I+F\Delta t_c,\qquad Q_0=GQ_cG^\top\Delta t_c,\qquad
P^-=\Phi P^+\Phi^\top+\tfrac12(\Phi Q_0\Phi^\top+Q_0).
$$

气压偏置为随机游走，所以该维 $\Phi_{b_h b_h}=1$、$Q_{d,b_h b_h}=q_{b_h}\Delta t_c$。H723 内核用固定双精度工作区，名义传播与协方差分段节奏独立，检查点在协方差边界保存。[IMU 适配](../middleware/model/ins/kf_gins/backend_adapter/kf_gins_adapter.cpp) · [预测与更新](../middleware/model/ins/kf_gins/trimmed_core/src/quad_core.cpp)

## 3. 观测方程与门控

令 $C$ 把 FRD 旋转到 NED，$l$ 为 IMU 到天线的机体杆臂。在局部切空间，位置观测近似为 IMU 位置加 $Cl$，速度由旋转杆臂求导，包含导航系角速度 $\omega_{in}^n$。

$$
p_\mathrm{ant}=p_\mathrm{IMU}+Cl,\qquad
v_\mathrm{ant}=v_\mathrm{IMU}+C(\omega_{ib}^b\times l)-\omega_{in}^n\times(Cl).
$$

气压观测用原点绑定的压力高度 $h_{\mathrm{baro},0}$ 对齐，预测值为 $-p_D+b_h$。实现采用预测减观测残差。由 $p_\mathrm{true}=\hat p-\delta p$、$b_{h,\mathrm{true}}=\hat b_h+\delta b_h$ 得 $H_{p_D}=H_{b_h}=-1$。气压时间不确定度随垂向运动进入观测噪声。

磁场按回放时刻的横滚与俯仰进行倾斜补偿。补偿后水平磁场为 $(m_N,m_E)$，观测航向为 $\psi_m=D-\operatorname{atan2}(m_E,m_N)$。当水平场强不足时拒绝，否则用包装到主值域的 $\hat\psi-\psi_m$ 做标量更新。[观测模型](../middleware/model/ins/kf_gins/trimmed_core/src/quad_models.cpp) · [回放观测调用](../middleware/model/ins/kf_gins/observation_replay/ins_replay.cpp)

$$
S=HP^-H^\top+R,\qquad \nu=r^\top S^{-1}r,\qquad K=P^-H^\top S^{-1},
\qquad
P^+=(I-KH)P^-(I-KH)^\top+KRK^\top .
$$

残差统一取 $r=\hat z-z$。用 Cholesky 求解而后反馈 $\delta x=Kr$。GNSS 位置、速度各自检验。对每类观测，水平 2 自由度门限 9.2103，垂直 1 自由度门限 6.6349。水平通过而垂直失败时只用水平分量，水平失败时拒绝该次观测。无法可靠分解时使用 3 自由度门限。单次创新拒绝与源隔离分别计数。GNSS 源级无数据门限 250 ms，隔离源的影子评估只产生一致性证据。

## 4. 回放提交

```mermaid
flowchart TD
    A["校验时间、质量、版本并写日志"] --> B["选取历史检查点"]
    B --> C["影子状态按观测时刻分片追赶"]
    C --> D{"有新观测落在游标之前？"}
    D -->|"是，重选基点"| B
    D -->|"否"| E{"已到最新完成的 IMU 边界，日志与版本一致？"}
    E -->|"继续追赶且未超期"| C
    E -->|"通过"| F["提交候选并更新覆盖的检查点"]
    E -->|"超期或版本不符"| G["保留活动状态，分别计数"]
```

原生全速率保留辅助观测的采集节奏。规划和 NMPC 窗口只推迟可延后的回放。活动滤波名义位置在 IMU 中心，发布经杆臂换算的 CG 状态。位置、速度、航向、姿态和加速度按证据分别标记有效性。导航能力决定模式的规则见 [06](06_FMS通信与系统安全设计.md)，固定内存与回放期限见 [07](07_实时调度与板级硬件资源设计.md)。
