# 线协议

[mavlink](mavlink/) 提供 MAVLink 2 封帧、CRC、HIL 和 RTCM；[unicore_ascii](unicore_ascii/) 解码 UM982 BESTNAVA 和 RECTIMEA；[nmea](nmea/) 提供 NMEA 基础解码。

传输及队列归 [M1 通信](../communication/)，采样时刻与观测发布归 [M2](../sensor/)。[FCU 布局来源](mavlink/wire_generation.json)
