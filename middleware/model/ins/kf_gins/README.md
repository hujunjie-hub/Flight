# KF-GINS_QUAD 后端

| 目录 | 内容 |
|---|---|
| [upstream](upstream/) | 锁定的上游参考源 |
| [trimmed_core](trimmed_core/) | 固定矩阵、WGS-84、传播及观测 |
| [backend_adapter](backend_adapter/) | IMU 增量和私有接口 |
| [navigation_estimator](navigation_estimator/) | 生命周期、对准、观测门控和发布 |
| [observation_replay](observation_replay/) | 历史日志和延迟回放 |
| [tools](tools/) | 来源校验与数据集对照 |

H723 将检查点环放入 DTCM，按全速率与紧凑配置分别占 54 KiB 和 27 KiB。历史重置使旧检查点失效，回放容量与双精度检查点格式沿用当前配置。[板级资源](../../../../spec/07_实时调度与板级硬件资源设计.md#4-缓冲与内存)

来源提交和文件摘要见 [来源锁](UPSTREAM_LOCK.json)，变更及许可见 [修改记录](MODIFICATIONS.md)、[GPL-3.0](LICENSE)。构建以 [SConscript](SConscript) 和 [模型源集](../../SConscript) 为准。
