# Flight 固件第三方分发材料

候选包的 `sbom.cdx.json` 和 `linker-inputs.txt` 绑定同一构建。RT-Thread 核心按 Apache 2.0 记录，FatFs 及随 RT-Thread 编入的其他组件以各自文件版权声明为准。STM32 HAL、CMSIS 及 Bosch 驱动的许可证随包附带，依赖提交在源码包内的 RT-Thread 包锁中记录。[RT-Thread 许可证说明](https://www.rt-thread.io/document/site/)

MAVLink 签名配置使用 Pymavlink 提供的 SHA-256 实现，版权声明和 BSD 许可证随包附带。链接器清单记录 `libgcc.a`、`libc.a` 和 `libm.a`。工具链材料包含 GCC Runtime Library Exception、GPL 3.0 文本和发行版提供的 Newlib 版权材料。GCC 例外的适用条件依官方条款及实际链接代码确定。[GCC 运行时库例外说明](https://www.gnu.org/licenses/gcc-exception-3.1-faq.html)

源码包保留各源文件的版权头和原许可证。链接器清单可用于审核额外组件。对外交付的资质或合同结论由发布方按实际发行形式确认。
