# 飞控中间件

- [contracts](contracts/) 定义公共接口，[param](param/) 管理会话参数。
- [communication](communication/) 管理传输，[protocol](protocol/) 解析帧和消息。
- [sensor](sensor/) 提供观测，[model](model/) 提供导航、FMS 和控制。
- [guidance](guidance/) 生成参考，[actuator](actuator/) 负责输出守卫与设备适配，[storage](storage/) 定义事件和校准记录格式。

[架构和数据流](../spec/01_系统总体架构与设计决议.md) · [公共接口](../spec/02_接口契约与公共数据规范.md)
