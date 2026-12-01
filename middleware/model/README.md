# 模型层

| 目录 | 角色 |
|---|---|
| [ins](ins/) | EstimatorPort 和 KF-GINS 后端 |
| [fms](fms/) | QUAD_X4 任务、模式、权限与安全策略 |
| [control](control/) | 预测、NMPC、姿态／角速度控制和分配 |
| [plant](plant/) | 主机物理仿真接口 |

[SConscript](SConscript) 指定实际固件源集。制导位于 [guidance](../guidance/)，M7 位于 [actuator](../actuator/)。[Profile 与参数](../../spec/08_产品配置插件与参数管理.md)
