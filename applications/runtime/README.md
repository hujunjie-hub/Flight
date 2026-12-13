# Runtime 集成

[runtime.c](runtime.c) 管理启动、停止和回收权。[runtime_profile.c](runtime_profile.c) 选择并校验产品 Profile 与默认参数。[runtime_resources.c](runtime_resources.c) 按依赖顺序获取和释放资源，保留失败阶段的所有权供重试。[runtime_service.c](runtime_service.c) 管理主线程的唤醒与退避。

[任务管理器](../tasks/task_manager.c) 负责启动、协作退出与 idle 清理确认。回收时先关闭 RuntimeData 入口、抑制输出并撤销许可，再等待任务和在途调用退出。核心资源释放后，主线程继续处理剩余的 SD 卸载重试。[生命周期规则](../../spec/03_平台软件架构与驱动设计.md)

- [runtime_data.c](runtime_data.c) 管理共享数据、事件和有界队列；[快照 API](runtime_data_snapshot.c) 在短锁内复制数据。
- Mission 发布新规划，快环和 NMPC worker 分别读取所需计划字段和最新导航。快环额外保存执行器回执以支持抗饱和。NMPC 反馈由 FMS 核对身份与版本。
- 首个可信 GNSS 位置可唤醒 Mission 申请原点重建。M3 复核候选并处理换代。
- [校准](runtime_calibration.c)、[NOR 保存](runtime_calibration_storage.c) 和 [控制参数](runtime_parameters.c) 各自维护生效边界。

[启动故障矩阵](../../tests/runtime/STARTUP_FAULT_MATRIX.md) · [停止故障矩阵](../../tests/runtime/SHUTDOWN_FAULT_MATRIX.md) · [验收证据](../../spec/09_需求验证实施与发布管理.md)
