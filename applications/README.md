# 应用层

固件入口为 [main.c](main.c)，[任务管理器](tasks/task_manager.c) 管理静态线程和资源回收。周期、优先级和栈见 [07](../spec/07_实时调度与板级硬件资源设计.md)。

| 目录 | 职责 |
|---|---|
| [sensor](tasks/sensor/) | 原生辅助源采集、导航和控制快环 |
| [communication](tasks/communication/) | RC、数传、遥测和独立 HIL 输入 |
| [mission](tasks/mission/) | FMS、制导及计划发布 |
| [mpc](tasks/mpc/) | 独立 NMPC worker |
| [actuator](tasks/actuator/) | M7 输出守卫 |
| [supervisor](tasks/supervisor/) | 心跳与看门狗 |
| [logger](tasks/logger/) 与 [flash](tasks/flash/) | SD 快照、NOR 事件与校准 |
| [runtime](runtime/) | 生命周期、校准、参数、IPC 与快照 |

在 FinSH 使用 `flight_param CTL_RATE_KP_X` 查看会话增益，在禁止输出且 DISARMED 时可更新 `CTL_*`。使用 `flight_cal` 校准，`flight_storage` 查看存储状态。SD 日志启动用 FAT32 卡，记录 `STATE.CSV` 与 `EVENTS.CSV`。[参数生效](../spec/08_产品配置插件与参数管理.md)
