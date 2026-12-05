# MAVSDK 和地面 MAVLink 路由

Flight 的 MAVLink 系统和组件编号为 `1/1`。RC 使用 USART3，板端数传使用 USART2 的 115200 baud、8N1。板载 HIL 启用时，USART2 供仿真桥以 921600 baud 使用。

| 本机端口 | 用途 |
|---|---|
| UDP 14540 | Linux 路由或直连时由 MAVSDK 监听 |
| UDP 14550 | Linux 路由时由 QGroundControl 监听 |
| TCP 5760 | Windows MAVProxy 的 MAVSDK 端口 |
| TCP 5761 | Windows MAVProxy 的 QGroundControl 端口 |
| UDP 14560 | 路由器接收 Flight Host SIL 地面站流 |
| UDP 14653 | Flight Host 与 FMT-SIM 的动态仿真链路 |

## 连接路由器

Linux 数传使用 [mavlink-router.conf](../../config/mavlink-router.conf)。按实际设备填写 `Device`，然后在项目根目录运行。SIL 使用单独的配置。

```sh
mavlink-routerd -c config/mavlink-router.conf
# SIL 场景改用
mavlink-routerd -c config/mavlink-router-sil.conf
```

Windows 可用 MAVProxy。以下两条命令分别用于数传和 SIL。数传应替换为实际 COM 号。QGC 添加指向 `127.0.0.1:5761` 的 TCP 链路，MAVSDK 连接 5760。使用 TCP 输出可避免 Windows 上 MAVProxy 的 UDP 输出占用客户端的监听端口。

```powershell
mavproxy.exe "--master=COM8,115200" --out=tcpin:127.0.0.1:5761 --out=tcpin:127.0.0.1:5760 --cmd="set mavfwd True"
mavproxy.exe --master=udpin:127.0.0.1:14560 --out=tcpin:127.0.0.1:5761 --out=tcpin:127.0.0.1:5760 --cmd="set mavfwd True"
```

## MAVSDK 连接

在 MAVSDK 客户端使用上表中的 UDP 或 TCP 端口。连接 H723 台架后，可检查心跳、版本、公开参数和扩展系统状态。台架固件收到飞行动作时返回带策略原因的 `MAV_RESULT_DENIED`。

板端 HIL 验证见 [标准串口 HIL 桥接](HIL_LINK.md#3-标准串口-hil-桥接)。原有动态 SIL 命令来自已归档的交付包。

[MAVSDK Action 文档](https://mavsdk.mavlink.io/main/en/cpp/guide/taking_off_landing.html) · [MAVProxy 路由选项](https://ardupilot.org/mavproxy/docs/getting_started/starting.html) · [mavlink-router 配置参考](https://github.com/mavlink-router/mavlink-router/blob/master/examples/config.sample)
