# 线协议

[mavlink](mavlink/) 提供 MAVLink 2 封帧、CRC、HIL 和 RTCM。[unicore_ascii](unicore_ascii/) 解码 UM982 BESTNAVA 和 RECTIMEA。

传输及队列归 [M1 通信](../communication/)，采样时刻与观测发布归 [M2](../sensor/)。[FCU 方言](../../spec/contracts/FCU.xml)定义板端自有的遥测消息。[FCU 布局](mavlink/fcu_mavlink_layout.h)随固件编译，[生成记录](mavlink/wire_generation.json)保存哈希、消息长度及 CRC。

```sh
uv run --no-project --with pymavlink==2.4.49 python tools/generate_fcu_mavlink_layout.py --check
```

修改方言后，省略 `--check` 重新生成布局和记录。生成器处理 FCU 方言中的本地消息，标准 MAVLink 消息沿用 `common.xml`。
