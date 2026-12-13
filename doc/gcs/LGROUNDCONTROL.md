# Flight 与 LGroundControl

Flight 以 MAVLink 2 四旋翼接入 LGroundControl，飞控类型为 Generic。地面站从飞控读取实时数据和公开参数。

## 连接

1. 在 H723 上使用原生 Flight 固件。地面站数传连接飞控的遥测串口 `uart2`。在 LGroundControl 的通信链接中选择该数传设备在 Windows 上对应的 COM 口，波特率设为 `115200`。
2. 本机软件联调时使用 UDP 回环，向 `127.0.0.1:14550` 发送 MAVLink 2。收到心跳后，LGroundControl 会识别飞行器并查询协议版本、能力和模式。
3. 在飞行页查看地图、速度、高度、电量和 GNSS 状态。在齿轮菜单进入 **分析工具 → MAVLink 检测**，选择对应载具查看消息与字段。

## 数据对应

| 数据 | 消息 | 来源和可用条件 |
| --- | --- | --- |
| 飞行器标识、解锁与故障状态、模式编号 | `HEARTBEAT`、`CURRENT_MODE` | 运行时飞行管理状态。厂商版顶部可能将 Flight 的模式显示为 `Custom:0x…`。 |
| 协议、能力及模式表 | `PROTOCOL_VERSION`、`AUTOPILOT_VERSION`、`AVAILABLE_MODES` | 按地面站请求回传。模式表为只读，切换权限由 Flight 原有入口控制。 |
| 姿态、角速度 | `ATTITUDE`、`ATTITUDE_QUATERNION` | 来自有效导航快照。角速度缺失时标为未知。 |
| 地图位置、返航点、定位品质及高度 | `GLOBAL_POSITION_INT`、`HOME_POSITION`、`GPS_RAW_INT`、`LOCAL_POSITION_NED`、`ALTITUDE`、`VFR_HUD` | 地图与返航点依赖有效的地理基准和 Home 数据。相对高度字段表示相对 Home 的遥测高度。 |
| 落地状态、预检及传感器汇总 | `EXTENDED_SYS_STATE`、`SYS_STATUS` | 取自落地、预检和传感器状态快照。 |
| 电池 | `BATTERY_STATUS`、`SYS_STATUS` | 启用 INA228 的原生固件发送实测整包电压及电流和电量告警等级。剩余百分比和单节电压无实测来源时保持未知。 |
| 遥控通道、磁场 | `RC_CHANNELS`、`HIGHRES_IMU` | 来自有效遥控样本及经标定的磁场样本。 |
| 参数 | `PARAM_VALUE` | 读取板端公开参数，目录和含义见 [参数与校准](QGC_PARAMETERS_AND_CALIBRATION.md)。 |

已安装的 LGroundControl v1.1.1 可显示标准 MAVLink 遥测，Generic 车辆设置受限。Flight 的预检明细、导航和传感器诊断、控制器、执行器、链路、存储、资源、时间、事件及构建信息使用 [FCU 方言](../../spec/contracts/FCU.xml)。这些字段可在 Flight_GroundControl 的 **飞控诊断** 页面读取。要显示在厂商版 LGroundControl 内，需要其源码集成该方言和对应界面。

Flight 的任务写入、启动、返航、降落和机载日志读取按固件原有 MAVLink 签名、授权和状态条件执行。读取遥测和模式表不会改变这些条件。

## 本机联调记录

LGroundControl v1.1.1 的 MAVLink 检测器收到 Flight 通信代码生成的姿态、位置、Home、参数、协议版本和模式数据，并依次请求了全部 9 个模式。最终编译版本用独立 UDP 客户端复测了 `SYS_STATUS` 请求、MAVLink 2.0、9 个只读模式、当前模式、两种姿态表示和 133 个公开参数。上述结果的输入为软件测试快照或 SIL。H723 串口和实测 INA228 数据待接板验证。
