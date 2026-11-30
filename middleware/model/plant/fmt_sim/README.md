# FMT-SIM 物理模型

当前模型由外部 FMT-SIM SIH 提供。串口和 UDP 桥传输 HIL 测量与执行器需求。工程入口见 [HIL 链路说明](../../../../doc/simulation/HIL_LINK.md)。

## NMPC 与 ADRC 场景

运动场景应记录预测可行性、包线版本、快环控制和执行器提交。主机算法用例与 FMT-SIM 闭环各自保留结果。 [仿真链路](../../../../doc/simulation/HIL_LINK.md)
