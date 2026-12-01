# 时间服务

[timer_capture.c](timer_capture.c) 注册 Timebase，使用 TIM2_CH4 捕获 IMU DRDY、CH3 捕获 PPS 并提供比较事件。[systime.c](systime.c) 实现单调时间、PPS 频偏修正和外部时钟映射。[systime_rtthread.c](systime_rtthread.c) 接入设备与 PPS 工作线程。

TIM2 自由运行。本地计时、PPS 频偏校正与 UTC 参考分别维护。PPS 中断后继续计时。[时间与导航](../../spec/05_传感器采集时间基准与GNSS独立运行.md)
