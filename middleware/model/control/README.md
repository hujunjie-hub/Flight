# M6 控制器

[control_interface.c](control_interface.c) 是 Port。外环由 [NMPC 求解器](outer_loop/quad_x4/mpc_solver/) 和 [预测模型](outer_loop/quad_x4/prediction_model/) 实现。快环由 [SO(3) 与 ADRC/Rate PID](inner_loop/quad_x4/attitude_rate_control/) 和 [X4 分配器](inner_loop/quad_x4/control_allocation/) 实现。

Mission 发布计划版本后唤醒 NMPC。快环读取最新有效结果，过期时按同一约束走位置 PD 回退。M4 消费求解可行性并调整包线。分配输出单位为 N，M7 负责设备映射和提交。

NMPC 结果通过单份快照交换。快环为回执匹配保留八笔需求的绑定与四路推力。

[模型生成器](inner_loop/quad_x4/simulation_config/generate_sim_config.py) · [控制回归](../../../tests/control/run_host_tests.sh) · [详细控制设计](../../../spec/04_飞控核心模块与控制系统设计.md)
