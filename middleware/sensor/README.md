# M2 传感器处理

| 目录 | 职责 |
|---|---|
| [sample_acquisition](sample_acquisition/) | 原生设备读取、采样时间映射、测量交接和 HIL 输入切换 |
| [sample_normalization](sample_normalization/) | 组装标准 IMU、气压与 GNSS 样本 |
| [measurement_filter](measurement_filter/) | 气压和磁场有效性、GNSS 时效与位置跳变筛选 |
| [calibration](calibration/) | 偏置、尺度、非正交修正和安装旋转 |
| [source_health](source_health/) | 源级健康、隔离、降级和恢复 |

器件的字节顺序、校验和、物理量换算及专用命令归 [sensor_device](../../sensor_device/) 的型号实现。M2 采集按板上实际型号引用驱动头文件，通过 RT-Thread 取得读数，使用 [time_base](../../sensor_device/time_base/) 映射计数和捕获时间，再向应用交付统一样本。GNSS 报文由 [protocol](../protocol/) 解码。

工程参数见 [config](../../config/)，标定资料见 [doc/calibration](../../doc/calibration/)。

## 满负荷测试中的四源计数

同时记录驱动、队列、估计器与创新检验，按源核对缺口。BMP585 和 BMM350 的 DRDY 中断记录计数器并通知各自的读取线程，2 ms 超时后执行状态检查。融合继续使用经归属校验的采样时间。执行器禁止时用于检验采集频率、回放和并发资源。 [传感器时基](../../spec/05_传感器采集时间基准与GNSS独立运行.md)

原生 GNSS 由独立的 2 ms 线程读取 UART4 DMA，按 PPS 映射的观测历元检查时效。GNSS 线程统一发送接收机命令和 RTCM，遥测线程读取位置显示快照和提交待发 RTCM。
