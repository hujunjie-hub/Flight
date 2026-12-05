# 模型层

| 目录 | 角色 |
|---|---|
| [ins](ins/) | EstimatorPort 和 KF-GINS 后端 |
| [fms](fms/) | QUAD_X4 任务、模式、权限与安全策略 |
| [control](control/) | 预测、NMPC、姿态／角速度控制和分配 |

[SConscript](SConscript) 指定实际固件源集。制导位于 [guidance](../guidance/)，M7 位于 [actuator](../actuator/)。[HIL 与 FMT-SIM 接入](../../doc/simulation/HIL_LINK.md) · [Profile 与参数](../../spec/08_产品配置插件与参数管理.md)
