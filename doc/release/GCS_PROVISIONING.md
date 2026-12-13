# H723 出厂签名配置

签名候选使用 `--profile gcs-signing`。每台 H723 的内部 Flash 最后一扇区保存 64 B 凭据，起始地址为 `0x080E0000`。链接器将普通固件限制在前 896 KiB。W25Q64 的 `0x100000–0x107FFF` 独占用于防重放，和标定及事件日志使用不同扇区。出厂配置使用独立于固件包的受控工作站和编程流程。[STM32H723 参考手册 RM0468](https://www.st.com/resource/en/reference_manual/dm00603761.pdf#page=152)

在受保护的设备配置目录运行 `tools/create_gcs_provision.py`。UID 是 STM32 UID 寄存器按地址顺序读取的三个 32 位字。出厂工作站使用经校验的 UTC。

```sh
python3 tools/create_gcs_provision.py --output device-provision \
    --uid 0x00000001 0x00000002 0x00000003 --epoch 1 \
    --peer 255 --component 190 --peer-link 3 --local-link 4
```

UID 数值用于说明格式，工单填写实测值。工具生成随机的每机 32 B 密钥。`credential.bin` 对应内部 Flash 保留扇区，`replay-seed.bin` 对应已擦除 NOR 区域的起始地址，`ground-signing-key.bin` 经受控通道发给配对地面站。两处写入均在进入受保护状态前回读校验。启动门禁要求内部 Flash 读出保护和第 7 扇区写保护，并验证设备 UID、记录完整性和同代次的 NOR 防重放种子。正式编程单元的 Option Bytes 设置及回读属于硬件放行。固件启动代码只读内部凭据区。

在 QGC 的签名密钥管理中添加该设备的 32 B 原始密钥。工单里的 `--peer`、`--component`、`--peer-link` 应匹配地面站实际发出的 MAVLink 源和签名链路号。QGC 用当前 MAVLink 通道号作为发出的签名链路号。FCU 获得有效 UTC 后开始签发心跳和遥测，供 QGC 自动匹配密钥。启动签名后若 UTC 暂不可用，该链路暂停遥测签发，恢复有效时间后继续。

换钥由出厂或返修配置路径执行。递增 `--epoch`，使用 `--previous-epoch` 检查上一代次，生成不同的每机密钥，并用同批次的凭据和新 NOR 种子成对更换。现场固件包保留凭据扇区及 NOR 防重放区域。升级工具应按编程工单实施定址写入，留存凭据版本和编程记录。

对新验证报文，通信线程暂存一个报文并请求保留新的时间戳窗口。NOR 线程保存带 HMAC 的记录并回读，完成前无线操作保持未授权。重启后恢复当代凭据的最大有效时间戳，等待地面站时间超过已保留水位，正常窗口约 5 s。失效或整区丢失时入口关闭。防重放记录针对传输层重放和正常掉电恢复设计。物理访问者若完整替换成此前的真实 NOR 映像，外部 NOR 本身无法提供防回滚证明。抵御该威胁需要设备增加独立的防回滚信任源。

包含真实密钥的工单和文件存放于受保护的出厂目录。Windows 工具运行前应由工站设定该目录的访问控制，Unix 工具创建的密钥文件权限为 `0600`。软件候选包仅包含工具、固件和公开格式，设备专属凭据在出厂工站单独生成。[MAVLink 密钥管理](https://mavlink.io/en/guide/message_signing.html#secret-key-management)

## 现场整定和日志导出

签名版的 `PARAM_SET` 使用目标系统和组件 `1/1`。原生固件在输出抑制、未解锁时接受整定。地面站收到与写入值一致的 `PARAM_VALUE` 表示该值已应用。连续编辑停止约 1 秒后，NOR 任务提交控制参数并回读验证。地面站收到 `Flight: controller tuning saved to NOR` 后可以断电，也可以通过本地 `flight_storage` 查看保存状态。控制参数的 A/B 扇区位于 `0x108000` 和 `0x109000`。上电恢复要求板卡 UID、固件配置及参数目录兼容。

带 SD 记录功能的签名版在未解锁时接受发给目标 `1/1` 的 `LOG_REQUEST_LIST`、`LOG_REQUEST_DATA` 和 `LOG_REQUEST_END`。同一会话先列表，再按 ID 和偏移读取。列表最多包含 256 个已关闭的 CSV 文件，返回的 ID 在该导出会话内有效。正在记录的文件会在关闭后进入后续会话列表。数据每帧最多 90 字节，支持按偏移重试。解锁会取消传输，也可用 END 或等待 60 秒无活动结束会话。板端读取 SD 上的 `STATE.CSV` 和 `EVENTS.CSV`，拒绝 `LOG_ERASE`。 [MAVLink 日志消息](https://mavlink.io/en/messages/common#LOG_REQUEST_LIST)

下载后可用 Python 3.10 以上版本查看同一架次的状态和事件。工具从文件头识别类型，也支持地面站自动改名后的文件。摘要输出到终端，`--timeline` 可将飞行模式、授权、失效保护、导航有效位和事件原因码按同一上电标识、时钟代次及单调时间写入一个新的 CSV。

```sh
python tools/analyze_flight_log.py STATE.CSV EVENTS.CSV --timeline timeline.csv
```

## 标准位置与任务维护

全球位置和返航点消息使用同一导航原点和同一时钟代次的有效快照。全球位置还需要当前返航点及可验证的平均海平面高度参考。返航点可通过 `MAV_CMD_REQUEST_MESSAGE` 请求。

签名会话支持普通解锁、锁定、起飞、返航、降落，以及任务开始、暂停和继续。解锁请求绑定当前通过的预检代次，飞行动作由 FMS 根据当时状态和输出许可决定。

航线、围栏和备降点按 MAVLink `mission_type` 独立上传、回读与清空。航线支持 1–32 个相对高度航点，FMS 校验高度窗口、速度、围栏和导航原点后提交。上传围栏需要有效的导航原点，支持包含区与禁止区的多边形和圆形，并占用板端编译围栏余下的槽位。飞控重启会清除上传的附加围栏和备降点。备降点当前用于规划数据保存与回读，自动返航仍使用飞控的 Home。上传和清空需要飞控未解锁，FMS 还会拒绝运行或暂停任务期间的航线清空及围栏更改。

飞控通过 `EXTENDED_SYS_STATE` 上报 FMS 判定的地面、飞行、起飞和降落状态。签名版还按已提交航线发送 `MISSION_CURRENT` 和 `MISSION_ITEM_REACHED`，供地面站更新当前航点和到达状态。飞行日志记录电源采样、避障失败原因、许可原因和执行器故障位。
