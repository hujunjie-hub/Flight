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
