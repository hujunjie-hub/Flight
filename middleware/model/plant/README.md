# 被控对象仿真接口

Host 通过 `plant_interface_bind` 绑定模型，再用 `plant_sim_init/reset/step` 推进。PlantTruth 用于模拟传感器和误差评估。M6 预测模型位于控制外环。

[FMT-SIM 接入](fmt_sim/) · [HIL 与测试](../../../doc/simulation/HIL_LINK.md)
