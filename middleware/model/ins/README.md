# M3 组合导航

[ins_interface.c](ins_interface.c) 提供 EstimatorPort，[KF-GINS](kf_gins/) 实现 21 维误差核心和 1 维气压偏置。有效 IMU 持续传播；GNSS、气压和磁场按各自测量时刻入队与回放。

H723 原生配置保留各源采样节奏。入口、回放提交、创新拒绝和换代注销分别计数。隔离源使用独立影子检验。M6 消费带时效、状态版本和原点版本的导航快照。

[时间与回放](../../../spec/05_传感器采集时间基准与GNSS独立运行.md) · [传感器回归](../../../tests/sensors/run_host_tests.sh) · [实测证据](../../../spec/09_需求验证实施与发布管理.md)
