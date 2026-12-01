# Runtime 集成

[Runtime](runtime.c) 负责 Profile 和模块启停，[任务管理器](../tasks/task_manager.c) 负责启动、协作退出与 idle 清理确认。停止先撤销许可并确认输出抑制，再等待任务退出。超时保持可重试状态。[生命周期规则](../../spec/03_平台软件架构与驱动设计.md)

- [runtime_data.c](runtime_data.c) 管理共享数据、事件和有界队列；[快照 API](runtime_data_snapshot.c) 在短锁内复制数据。
- Mission 发布新规划，快环和 NMPC worker 分别读取所需计划字段和最新导航。快环额外保存执行器回执以支持抗饱和。NMPC 反馈由 FMS 核对身份与版本。
- 首个可信 GNSS 位置可唤醒 Mission 申请原点重建。M3 复核候选并处理换代。
- [校准](runtime_calibration.c)、[NOR 保存](runtime_calibration_storage.c) 和 [控制参数](runtime_parameters.c) 各自维护生效边界。

[启动故障矩阵](../../tests/runtime/STARTUP_FAULT_MATRIX.md) · [停止故障矩阵](../../tests/runtime/SHUTDOWN_FAULT_MATRIX.md) · [验收证据](../../spec/09_需求验证实施与发布管理.md)
