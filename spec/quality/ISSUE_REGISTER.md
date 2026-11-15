# Flight 问题登记清单入口

本文件是当前本地正式问题登记入口。`GITHUB_PUBLICATION = PARTIAL`：GitHub Issues #8–#19、#21–#34 已用于当前部分问题在线跟踪；历史 FLIGHT-LOCAL 编号不保证与线上 Issue 一一映射，只有明确登记的映射有效。不得虚构 GitHub Issue 编号，也不得出现本地 CLOSED、GitHub OPEN 的状态冲突。

- [全部开放问题](https://github.com/hujunjie-hub/Flight/issues?q=is%3Aissue+is%3Aopen)
- [开放的安全问题](https://github.com/hujunjie-hub/Flight/issues?q=is%3Aissue+is%3Aopen+label%3Akind%3Asafety)
- [开放的 S0 问题](https://github.com/hujunjie-hub/Flight/issues?q=is%3Aissue+is%3Aopen+label%3Aseverity%3AS0)
- [开放的 M5 问题](https://github.com/hujunjie-hub/Flight/issues?q=is%3Aissue+is%3Aopen+label%3Aarea%3AM5)

## 新问题登记前检查

- [ ] 是否能用一个明确的根因描述问题？多个根因应拆成多个 Issue。
- [ ] 是否记录首次发现 commit、当前 baseline commit 和分支？
- [ ] 是否记录测试 ID、完整命令、环境、工具链和 RUN_ID？
- [ ] 是否保留完整日志、退出码、checks、failures 和 SHA256？
- [ ] 随机测试是否记录 seed、生成器版本、失败输入和最小反例？
- [ ] 是否判断安全影响、fail-closed 结果和阻断里程碑？
- [ ] 是否按 S0–S3 选择严重度并指定责任人？
- [ ] 是否使用 [Issue 模板](../../.github/ISSUE_TEMPLATE/flight-validation-issue.md)？

## 状态维护

状态必须按 [Issue 工作流](ISSUE_WORKFLOW.md) 更新；关闭前必须完成 [Issue 关闭清单](ISSUE_CLOSURE_CHECKLIST.md)。

GitHub Issues #8–#19、#21–#24 已在线跟踪；#8 已因项目方明确豁免独立审查且技术复核完成而关闭（不代表第三方独立 APPROVED）。未映射的历史 FLIGHT-LOCAL 编号仍按本地状态管理；未完成适用的复验/审查不得 VERIFIED/CLOSED。MR-009/#8 的豁免仅限该项，不得扩展到其他安全/数学问题。下方带日期的 R16–R31/CI 条目保留当时快照；其中 GITHUB_PUBLICATION=PENDING、MR-009 WAITING_INDEPENDENT_REVIEW 和旧资源数字均非当前状态，当前状态以本段、末尾 ENG-07 当前记录和 BLOCKER_BOARD 顶部摘要为准。BLOCKER_BOARD.md 只是本文件的派生视图，不得维护独立状态。

## 历史本地正式登记（部分映射 GitHub Issues）

以下条目保留 R1–R16 draft 的
原编号与证据；线上 Issue 映射见本文件末尾。未完成适用的复验/审查前不得进入
VERIFIED/CLOSED；FLIGHT-LOCAL-04/MR-009 当前为 OWNER_WAIVED_INDEPENDENT_REVIEW / TECHNICAL_REVIEW_COMPLETED_WITH_CORRECTION。B01–B07 的详细阻塞视图见 [BLOCKER_BOARD.md](BLOCKER_BOARD.md)。

| ID | 严重度 | 根因 | 修复/基线 | 验证 | 状态 |
|---|---|---|---|---|---|
| FLIGHT-LOCAL-01 | S2 | Windows 检出把 *.sh 转 CRLF | R2 修复；`tools/check_line_endings.py` | line_endings PASS | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-02 | S2 | Cortex-M7 只编译 8/14 M5 源 | R2 补全 | M5 ARM 14 对象 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-03 | S2 | 历史 packages/SConscript 缺失导致链接阻塞 | R3 安装；2026-11-12/13 三包 commit 锁定并核对安装 HEAD | M5-06 接管复验：M4/M5 测试配置 Flight.elf 链接 PASS；完整 Release 产品链接/目标运行仍需复核 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-04 | S2 | MR-009 binary32 consumer/validator error envelope；同轴误差合成缺口已修正 | R31 rounded vf/af derivative、S06-107 oracle、S06-099 Fraction offsets、18 mutation FP audit；同轴误差先按轴合成再做 3-D outward norm，修复 commit 4f1b76d | 项目方 2026-11-14 明确豁免独立审查；S06-116 old-expression fail / corrected-expression pass；Host/ASan 复测通过；GitHub #8 已关闭 | OWNER_WAIVED_INDEPENDENT_REVIEW / TECHNICAL_REVIEW_COMPLETED_WITH_CORRECTION |
| FLIGHT-LOCAL-05 | S2 | spec/ABI 证据曾钉住 CRLF 哈希 | R3 efc28d7 LF 重基线 | 当前 CI：Spec Audit 145 types / 8 checks PASS；生产 ABI 144 types / 0 mismatch / 0 unexpected Host/ARM | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-06 | S2 | RT-Thread 三个包曾使用 latest，依赖不可复现 | OWNER 批准后固定三个 40-hex commit；跟踪源与锁文件一致 | `check_rt_packages_lock.py` PASS；14 个负向用例；当前 Host CI 未单独重跑此 job | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-07 | S1 | 验收脚本 assert 可被 -O 剥离 | R2 修复 | test_audit_optimized PASS | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-08 | S1 | 围栏净空未减消费曲线误差 | R5 修复 | S06-097 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-09 | S2 | FP 圆整/环境假设缺运行时证据 | R5 修复 | S06-098 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-10 | S1 | 时间量化不等式错误 | R6 修复 | S06-099 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-11 | S2 | FP 报告描述旧模型 | R7 修复 | consumer_fp MATCH | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-12 | S1 | R7 旧差分碰撞夹具超出产品包线、仅中点采样不足 | R8 撤回旧夹具；改用产品包线内 S06-100..102 | S06-100..102 Host/ASan 各 322,337 checks / 0 failures；GitHub #15 仍 OPEN / RETESTING | RETESTING / OPEN |
| FLIGHT-LOCAL-13 | S2 | S06-103 名义时间、S06-104 采样代连续 | R9/R10 修复 | S06-103/104 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-14 | S2 | 时间参考用舍入 h、固定系数结论 | R10 撤回/修复 | S06-103/105 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-15 | S2 | 时间/系数/包线方法缺口 | R11/R12 修复 | S06-105/107 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-16 | S2 | 测试 API 曾复制静态 SafetyEnvelope | R14b 595b1b7 | S06-111 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-17 | S0 | R14 初版 jerk 6/d³ 欠界 | R14b 595b1b7 | S06-110b/112 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-18 | S2 | S06-108 仅下一段；S06-109 float+epsilon | R15 a2fd81a | S06-108/109 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-19 | S0 | R14b 尾段 Bernstein 当幂基 | R16 fa1de8f | S06-112 1080 checks | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-20 | S1 | S06-108 漏 active 不变；C 注入不真实 | R16 fa1de8f | S06-108/113 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-21 | S2 | 非零错误 profile_hash 未拒绝 | R16 fa1de8f | S06-111 negative | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-22 | S1 | 历史 `-O0` Validator 最坏链 4,248 B 超过 4,096 B | 2026-11-14 重建 `-O2` / `-O0` 专用镜像并完成调用图复核 | `-O2` 3,576/4,096 B；`-O0` 3,968/4,096 B；调用图 COMPLETE，`-O0` 余量 128 B | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-23 | S2 | R15 工具链 SHA/archive 字段不一致 | R16/R17 归档流程 | R16 manifest/bundle | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-24 | S1 | 历史 R16/R17/R18 栈路径漏计，曾报告 4,128/4,232/4,248 B | 2026-11-14 专用镜像重建并完成调用图分析 | `-O2` 3,576/4,096 B；`-O0` 3,968/4,096 B；调用图 COMPLETE | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-25 | S0 | H723 栈水位/WCET/RTA/HIL/实机避障 NOT_RUN | 无硬件；B07 | NOT_RUN | BLOCKED |
| FLIGHT-LOCAL-26 | S1 | `roll_map_to_position` 旧栈拷贝 32,840 B，Planner 产品化阻断 | R18/R19 逐轴原地滚动；R22 完整 40+64+24=128 B | 1000-case random + deterministic；legacy 32,840 B Host-only | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-27 | S2 | ICD+M4 静态 RAM 余量低于 1 KiB 警戒线 | 删除重复 mission staging 后重新核对 Release map 和预算 | 48,888/49,152 B，余量 264 B；仍须监控后续增长 | OPEN / RISK |
| FLIGHT-LOCAL-28 | S1 | S06-112 把所有 C API 拒绝都计为预期 fail-closed，可能掩盖合法样本意外拒绝 | R19 8b112f0279735f4f9977f4314b81dccf203b14c3 状态码区分；次正规仅接受 NUMERIC | S06-112 140 legal/20 subnormal status=2 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-29 | S2 | R18 地图原地滚动报告 104 B，漏算 map_cell_at 24 B；真实 128 B | R19 8b112f0279735f4f9977f4314b81dccf203b14c3 反汇编/.su 修正 | roll 40 + axis 64 + map_cell_at 24 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-30 | S2 | R18 Manifest 归档字段/外部 sidecar 未闭环 | R19 8b112f0279735f4f9977f4314b81dccf203b14c3 archive script + external report | r19 archive report/sidecar | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-31 | S2 | S06-112 历史结果文件未明确标记过期，存在证据混用风险 | R20 173360d49882dd98cb2a11ac26d189fc0e2f57a4 证据索引/状态 | S06_112_EVIDENCE_INDEX.md；r20 唯一 current | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-32 | S2 | R19 阻塞视图、Manifest、资源摘要历史基线描述滞后 | R20 173360d49882dd98cb2a11ac26d189fc0e2f57a4 | 文档/Manifest 基线统一 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-33 | S1 | S06-112 次正规拒绝及旧公式负向断言不足，单个拒绝即可 PASS | R21 0642bdaf9ba370c079b3b447a3d4acc4cd0bc514 严格矩阵/R14b 细节 | 160/140/20 status2/420；R14b 6/60 underbound | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-34 | S2 | S06-112 证据索引绑定错误代码 SHA | R21 0642bdaf9ba370c079b3b447a3d4acc4cd0bc514 索引 | 索引/library/Manifest 一致 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-35 | S2 | analysis_p2 资源摘要与当前基线不一致 | R29 fd8198d 文首 R29 摘要 + HISTORICAL 标记 | R29 blocker/analysis 检查 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-36 | S2 | R28 归档后元数据提交导致 Archive HEAD 漂移 | R29 两阶段 prepare/archive 协议 | R29 manifest/archive 检查 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-37 | S2 | Host/ARM 测试环境记录过期或缺少精确工具链绑定 | R29 r29_environment.json | environment 检查 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-38 | S2 | 回归证据缺少逐项 RUN_ID 绑定，历史 Manifest 未标记 | R29 r29_test_results.json + source manifest | test-results 检查 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-39 | S1 | S06-112 JSON 需按 R29 RUN_ID/code 重新绑定 | R29 real seed + JSON/log 分离 | S06-112 420/0 JSON_OK | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-40 | S1 | 测试结果收集器/证据检查器需 R29 严格复验 | R29 collector 28 + checker 33 负向 | collector/checker selftest normal/-O | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-41 | S2 | R22 原始工作区字节不可完整恢复 | R29 有范围搜索；保留 R27/R28 原始副本 | R27 worktree manifest SHA | BLOCKED |
| FLIGHT-LOCAL-51 | S1 | 回归入口接受空选择、错误 SHA 或以 0 退出掩盖门禁失败 | `36d7b7c` 校验选择和 HEAD，传播结果，按 RUN_ID 准备清单 | T24、T30，本地 8 项通过 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-52 | S1 | 静态栈分析会放过可达帧冲突或无界动态帧，递归会崩溃 | `36d7b7c` 对不完整帧证据返回 UNKNOWN | T26、T27、T29，8 项自测 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-53 | S1 | 固件验证链接前只核对包锁声明，安装源码可能偏离锁定 commit | `36d7b7c` 在链接前核对实际 HEAD 和跟踪源文件 | T14、T18、T22，HAL 头文件负向对照 | FIXED_WAITING_RETEST |
| FLIGHT-LOCAL-54 | S2 | GNU ld 报告 32 位枚举对象与输出 enum-size 属性不一致 | 链接日志已保留，待 ABI 负责人核对边界和工具链库属性 | T18 链接 exit 0；当前生产 ABI CI 144 types / 0 spec mismatch，但 Tag_ABI_enum_size 警告仍待 ABI 负责人确认 | OPEN |
| FLIGHT-LOCAL-55 | S1 | Ubuntu CI 的 spec/ABI 检查硬编码 Windows 编译器路径 | 使用平台工具链查找，CI 安装 ARM/Newlib 和 MinGW | WSL、Windows 和 Host validation 复验 | FIXED_WAITING_RETEST |

历史 draft 01–20 保留在 `build/validation/issue_drafts/`；本表按根因去重，不删除
任何失败记录。


详细记录：`spec/quality/R29_ISSUE_DETAILS.md`；R28/R27/R25/R24 记录保留为历史。

FLIGHT-LOCAL-51..54 的复现与复测见 `M5-06-TAKEOVER-20261113` 归档内 `build/validation/regenerated/baseline-reproduction`、`import-reproduction` 和逐项台账。

FLIGHT-LOCAL-54 的 `readelf -A` 复查显示，CubeCLT `crtbegin.o`、`crtend.o` 和 `Flight.elf` 的 `Tag_ABI_enum_size` 为 `small`，项目 `board.o` 为 `int`。ABI 负责人待确认跨对象接口影响，现有 `-fno-short-enums` 和 ABI 锁继续生效。

## 2026-11-13 规范同步前 CI 复核（2a0237）

当前实现基线 `2a0237bf42963f5a4457af24da1b713cd6f957d1`（`opt/stage-02-m5-06-safety-validator`）的 Host validation、M6/M7 host validation、M7 host validation 均 SUCCESS，详见 `spec/09_需求验证实施与发布管理.md`。CI 对 Spec Audit、生产 ABI、M4/M5/M6/M7 Host、Sanitizer、runtime SIL 和 Cortex-M7 模块编译提供当前基线证据。

本轮 CI 不会自动关闭本地问题；`FIXED_WAITING_RETEST` 仍须独立复验。FLIGHT-LOCAL-27 因 GroundStopCertificate 双快照重新计入后只估算剩余 8 B，继续 OPEN / RISK。FLIGHT-LOCAL-54 的 enum-size 属性差异仍 OPEN。GitHub Issue 发布状态仍为 `GITHUB_PUBLICATION = PENDING`。本次 SPEC 同步 commit 的验证必须重新运行，不继承上述旧 SHA 的 PASS。

## 2026-11-13 规范同步后 CI 复核（b6b2c8）

验证基线 `b6b2c8d1fbe2483ac76164993e7798a18af1e697` 的三组工作流全部通过：[Host validation 6/6](https://github.com/hujunjie-hub/Flight/actions/runs/43410120128)、[M6/M7 host validation 5/5](https://github.com/hujunjie-hub/Flight/actions/runs/43410120115)、[M7 host validation 2/2](https://github.com/hujunjie-hub/Flight/actions/runs/43410120239)。生产 ABI 144 types / 0 mismatch / 0 unexpected Host/ARM；Spec Audit 145 types / 8 checks PASS；M4/M5/M6/M7 Cortex-M7 模块编译、M6/M7 Host/Sanitizer 和 M4→M7 runtime SIL 均 PASS。

本轮通过不关闭尚需独立复验的问题。FLIGHT-LOCAL-27 因 GroundStopCertificate 双快照重新计入后只估算剩余 8 B，继续 OPEN / RISK；`check_memory_budget.py` 和最终 map 仍待复验。FLIGHT-LOCAL-54 的 enum-size 属性差异仍 OPEN。GitHub Issue 发布状态仍为 `GITHUB_PUBLICATION = PENDING`。MR-009 R31 内部预审已完成但仍 WAITING_INDEPENDENT_REVIEW；M5-06 仍受 S06-100..102 与 B07 等独立发布门禁阻塞，M5-07 不得启动。


## 2026-11-13 MR-009 R31 三轮内部预审记录（独立审查仍待完成）

以下三轮是作者侧内部预审、代码修正与测试记录。它们不替代项目要求的独立数学审查，也不构成 APPROVED 或 CLOSED。

- 数学轮：修复 velocity/acceleration time-shift derivative bound，使用实际 binary32 rounded vf/af 系数导数；确认 position cf'、Horner 10/12/10、gamma 定向舍入、RN overflow midpoint 与次正规传播。
- 实现轮：对照 M6 consumer 与 M5 validator 的系数、局部时间和 Horner 运算顺序；双源 FP source audit 覆盖 consumer/validator time-domain、expanded s_eval_max、三组 Horner 与 cf'/vf'/af' 时间导数，18 个 mutation cases。
- 测试轮：S06-099 60,002 offsets 双时间模型 Fraction 检查；S06-107 oracle 覆盖 rounded derivative coefficients；Host #43446380866 6/6、M6/M7 #43446380836 5/5、M7 #43446380724 2/2 全部 SUCCESS。
- 代码修正 79f23d0200c31ebe934bfc8793e65d7af1e6bdd4；oracle a55071966209a1af615ff6137963eab4631e8bae；双源/expanded-time audit ad9df36687b68b43f9118ae6e26be8716d900c90；最终审计基线 8dcb60b3ac18e6a763c939d3e810984092cdd321。
- disposition：**OWNER_WAIVED_INDEPENDENT_REVIEW / TECHNICAL_REVIEW_COMPLETED_WITH_CORRECTION**；项目方已明确豁免该项独立审查，技术复核发现已修正，GitHub Issue #8 已关闭；不声称第三方独立 APPROVED。


## ENG-07 原生 FMT-SIM 本机复测登记

### R36 最新归档（FAIL；当前 main 已提交修复，等待 R37 原生复测）

- RUN_ID：`FMT-SIM-LOCAL-20261114T150346337Z-3fb4dc23`；测试 branch `main`；测试 HEAD `3fb4dc237e36b55899d3bcf0ca450470e72250ae`；HEAD 与 origin/main 精确匹配，worktree 运行前后 clean/stable，fetch exit 0。
- ZIP SHA256 `d81bae7ea6684bb4a42b7b523a355dc1f5ff855746542257162c00d9de557ea3`；manifest SHA256 `a48dc4c70b8bc75fcb628add77386c932a0ef37972f7f4a589f89d72fb6ddc99`；104 entries CRC PASS，内部 102 项 SHA256 全部通过。Manifest `overall=FAIL`、`issue_closure_eligible=false`。
- FMT-SIM EXE SHA256 `4f9a0f12c78e3964b3e472ee579c547d13ea629456dc6a4c7fe72ea18ae2a6d6`；settings SHA256 `f556717bcd96a32206065d5dbb97a8f9e57e2267c055bd75e3d6bc501102948b`；构建 PASS，build/sil_flight.exe SHA256 `74491e6624b0b78f5cfd7be7c4df5effb8aa7215729329ce70eb766a15b0dae1`。
- 正式门禁全部有效：main/upstream/clean-worktree、loopback 显式确认、UDP 14653、hover 0.62、350 ms；三个场景独立进程。PowerShell 7.6.10、MinGW GCC/G++ 16.2.0、Python 3.14.8、Git 2.55.0。
- R36：Land 48,801/3、Return 48,802/4、Mission 67,112/3；总计 164,715 checks / 10 failures。最长状态间隔 92.3 / 147.2 / 112.5 ms，均低于 350 ms。
- 最后 0.50 m 最大下降速度：Land 0.336、Return 0.338、Mission 0.351 m/s，均满足 0.40 m/s 上限。Return touchdown 0.220 m；Mission touchdown 0.387 m、两个航点最近距离 0.250 / 0.367 m。
- 首次物理接地时水平速度：Land 0.220 m/s（t=21.940 s）、Return 0.234 m/s（t=26.200 s）、Mission 0.246 m/s（t=36.840 s），均超过 M4 0.20 m/s 地面稳定门槛。Land/Mission 最终 landed=UNKNOWN；Return 最终 contact=NO_CONTACT、landed=IN_AIR。三个场景 terminal ACK、DISARM ACK、DISARMED 失败。
- 根因：旧 M5 LANDING_APPROACH 初始选择及退出条件允许水平速度达到 0.25 m/s，未与 M4 0.20 m/s 地面稳定门槛和 M5 0.15 m/s 最终低速门槛对齐，导致水平运动尚未收敛即开始垂直下降。R36 未复现 R35 reason 1550/JERK/M6 -11/FAILSAFE_TERMINAL；M4→M5 advisory evidence=0x1 仍到达。
- R36 后修复：`866f2d79dff583280b9b1e6f657eb29959b46df5` 统一水平对准误差 0.15 m、速度 0.15 m/s 门槛并新增 `landing_speed_only_requires_horizontal_brake`；`507133064b5f9c4176ff793ede8fa6e8a42fcad1` 将 brake-to-final 也纳入相同门槛。M4 阈值、2 s dwell、0.40/0.12 m/s 下降限制和 DISARM 策略均未放宽。
- 精确最终 HEAD `507133064b5f9c4176ff793ede8fa6e8a42fcad1` CI 全部 SUCCESS：Host [#43612480283](https://github.com/hujunjie-hub/Flight/actions/runs/43612480283) 6/6；M6/M7 [#43612480319](https://github.com/hujunjie-hub/Flight/actions/runs/43612480319) 5/5；M7 [#43612480345](https://github.com/hujunjie-hub/Flight/actions/runs/43612480345) 2/2。
- #17/#18/#19 继续 OPEN；#21 下降速度指标通过但按完整批次规则保持 OPEN；#22 独立安全复核待完成；#23 原 M5 plan rejection 在 R36 未复现但完整批次/独立复核仍未闭环；新问题 #24 跟踪水平减速与下降阶段不一致。
- 完整证据与逐场景 SHA256 见 [R36 归档复核报告](../validation/FMT_SIM_LOCAL_20261114_3FB4DC23_REVIEW.md)。R36 修复后原生复测 NOT_RUN；Owner 下一轮必须在最新 main 完整运行 Land → Return → Mission。

### R35 最新归档（FAIL；R36 修复后复测待 Owner 执行）

- RUN_ID：`FMT-SIM-LOCAL-20261114T134046188Z-ac2d47ff`；测试 branch `main`；测试 HEAD `ac2d47ff3d36153960d6103056ae2aff1832a8a1`。测试 HEAD 与当时 `origin/main` 精确匹配；worktree clean/stable；fetch exit 0；loopback 显式确认；UDP 14653、hover 0.62、350 ms 均有效。
- ZIP SHA256 `00c926b92fd95d28494bff2b5daa3b7cc9488402ab18643ece6f7e0e090b4e7d` 与 sidecar 匹配；manifest SHA256 `4d1155034f09dc993c18aa5433706caea462a881d3ef21039189b1c78b28c93c`；104 entries CRC PASS，内部 102 项 SHA256 全部通过。Manifest `issue_closure_eligible=false`。
- FMT-SIM EXE SHA256 `4f9a0f12c78e3964b3e472ee579c547d13ea629456dc6a4c7fe72ea18ae2a6d6`；settings SHA256 `f556717bcd96a32206065d5dbb97a8f9e57e2267c055bd75e3d6bc501102948b`；Host SIL 构建 PASS，exit 0，binary SHA256 `3d88ddba5aab3f1293e8e5712e32836acb8c3077110f7bd61bd1aa18ddfcaa43`。
- R35 结果：Land 48,801/4 FAIL；Return 39,389/4 FAIL；Mission 67,112/3 FAIL；总计 155,302 checks / 11 failures。最长状态间隔分别 95.0 / 108.8 / 92.7 ms，全部低于 350 ms。
- 最后 0.50 m 最大下降速度：Land 0.340、Return 0.316、Mission 0.330 m/s，三者均满足 0.40 m/s 上限。Mission 两个航点最近距离 0.257 / 0.327 m，Return touchdown 距 Home 0.067 m。R34 的 Mission 0.674 m/s 超限在 R35 已不再复现；#21 的速度指标通过，但因 Mission 整场仍失败，Issue #21 按既有整批 closure 规则继续 OPEN。
- Land：接地候选在 t=23.100 s 到达时，水平速度约 0.248 m/s；M5 过早锁定实测接触点。最终 contact=NO_CONTACT、landed=UNKNOWN，terminal ACK、DISARM ACK、DISARMED 和 ground-contact 断言失败。
- Return：接地候选在 t=25.780 s 到达时，水平速度约 0.200 m/s；t=25.800 s M5 重新规划以 reason 1550 / JERK constraint=4 拒绝，随后 control rejected=-11、FMS FAILSAFE_TERMINAL。Near-ground speed 0.316 m/s、touchdown 0.067 m 均通过，但终端 ACK、DISARM ACK 和 DISARMED 失败。
- Mission：接地候选在 t=37.020 s 到达时，水平速度约 0.301 m/s；M5 过早锁定接触点。航点、下降速度和 touchdown 距离指标均通过，但最终 landed=UNKNOWN，terminal ACK、DISARM ACK 和 DISARMED 失败。
- 根因：M5 把 M4 的 UNKNOWN + GROUND_CONTACT advisory evidence 当作立即进入 CONTACT_HOLD 的充分条件，没有确认导航实测速度与当前有效轨迹参考速度已进入低速区间。用当前实测位置作为新目标时，活动参考仍带有较大速度，Return 会产生 JERK 不可行；Land/Mission 则过早停止 Home 末段收敛，不能稳定完成接地。
- 完整逐帧证据见 [R35 归档复核报告](../validation/FMT_SIM_LOCAL_20261114_AC2D47FF_REVIEW.md)。

### R35 后 main 修复与自动化验证

- 修复提交 `69626899249e1fd926a0a903447f2ad763f24ba1`：M5 仅在导航实测速度和活动参考速度的水平/垂直分量均不超过 0.15 m/s 时，才消费 UNKNOWN 接地候选并锁定 CONTACT_HOLD；已确认 LANDED 时保留当前已验证轨迹目标，不再进行末端不必要重规划。
- 新增回归 `landing_contact_waits_for_low_speed`：同一高速 Home-return 参考下，有无 advisory contact hint 的输出必须一致；原接地瞬态回归调整为低速条件，继续覆盖 vD=0.128 m/s 与 raw aD=2.95 m/s²。
- 精确 HEAD `69626899249e1fd926a0a903447f2ad763f24ba1` 三组 CI 全部 SUCCESS：Host [#43603447251](https://github.com/hujunjie-hub/Flight/actions/runs/43603447251) 6/6；M6/M7 [#43603447288](https://github.com/hujunjie-hub/Flight/actions/runs/43603447288) 5/5；M7 [#43603447340](https://github.com/hujunjie-hub/Flight/actions/runs/43603447340) 2/2。
- Host 证据：M4 969/0；M5 329,670/0；M5 ASan/UBSan 329,670/0；M4/M5 integration 与 integration sanitizer 各 1,042/0；MR-009 focused 430/0；Spec Audit round 3（145 types / 8 checks）PASS；Cortex-M7 M4/M5/M6/M7 production-module compile PASS。
- R35 测试 HEAD `ac2d47ff` 早于 `69626899`；R35 之后的原生 FMT-SIM 仍 NOT_RUN。#17/#18/#19/#21/#23 均保持 OPEN，#22 继续等待独立安全复核。下一轮 Owner 必须 fetch 最新 `origin/main` 后运行完整 Land → Return → Mission 批量入口；不放宽 350 ms、速度、接地、2 s dwell 或 DISARM 条件。

### R34 历史归档（FAIL；已由 R35 更新后续状态）

- RUN_ID：`FMT-SIM-LOCAL-20261114T125449954Z-85f02af5`；测试 HEAD：`85f02af5ff2208f805b870d70593a73733db2f5c`。
- ZIP SHA256 `aaa98517fdcd5da799942a739eec47eddec6a5aa8fe23267b1617a7172d464c0` 与 sidecar 匹配；manifest SHA256 `8a8813929ba6733b12553b9ef0992e2943fbe2601283bdda69e33cfcf1b4bf82`；104 entries 完整，内部 102 项 SHA256 全部通过。
- main / origin/main 匹配、worktree clean/stable、loopback、UDP 14653、hover 0.62、350 ms 门禁有效；构建 PASS。
- R34 结果：Land 33,837/4 FAIL；Return 33,346/4 FAIL；Mission 49,123/5 FAIL；总计 116,306 checks / 13 failures。最长状态间隔 96.1–113.3 ms，均低于 350 ms。
- Land / Return 在 contact=1、landed=UNKNOWN、evidence=0x1 时，M5 规划分别以 reason 1550 / SPEED constraint=2 拒绝；Mission 以 reason 1550 / ACCELERATION constraint=3 拒绝。随后 control rejected=-11、ACK FAILED reason=12、FMS FAILSAFE_TERMINAL。Mission 末段下降速度 0.674 m/s（限值 0.40），返航落点 0.050 m，航点最近距离 0.205 / 0.283 m。
- 根因与完整日志见 [R34 report](../validation/FMT_SIM_LOCAL_20261114_85F02AF5_REVIEW.md)：接地候选触发时旧 M5 实现丢弃活动轨迹并从 raw nav p/v/a 重规划；Mission 另有水平对准与下降耦合导致近地速度超限。

### R34 后的 main 修复与自动化验证

- `c9cd17926239e088c105b8506052354fdda0d503` 保留 M5 活动计划作为 contact-hold 重规划边界，避免把接地瞬态 raw nav 加速度当作新轨迹起点。
- `d8ea0f05915d0dc52bd73d606c1f3963fff7d25b` 将 LAND/RETURN 分成水平对准（保持当前高度）、垂直下降至 0.60 m、0.20 m 制动、Home 平面和探针阶段；M4 安全门槛未放宽。
- 测试提交 `1f9b4ecdbbe90b3e8be9439ec2170478a8083de2` 增加接地瞬态 raw nav 速度/加速度回归，以及水平未对准时保持当前高度的测试。
- 精确 HEAD `d8ea0f05915d0dc52bd73d606c1f3963fff7d25b` 的 CI：Host [#43599814765](https://github.com/hujunjie-hub/Flight/actions/runs/43599814765) 6/6、M6/M7 [#43599814768](https://github.com/hujunjie-hub/Flight/actions/runs/43599814768) 5/5、M7 [#43599814733](https://github.com/hujunjie-hub/Flight/actions/runs/43599814733) 2/2 SUCCESS；M4 969/0、M5 329,654/0、M5 ASan/UBSan 329,654/0、M4/M5 integration 1,042/0、integration sanitizer 1,042/0、MR-009 focused 430/0，Cortex-M7 M4/M5/M6/M7 production compile PASS。
- R35 测试 HEAD `ac2d47ff` 早于 `69626899`；新修复后的原生 FMT-SIM 尚 NOT_RUN。#17/#18/#19/#21/#23 均保持 OPEN，等待完整 R36 原生复测；#22 单独跟踪 M4 advisory contact evidence handoff，R34/R35 均确认 evidence=0x1 到达 M5，仍等待独立安全复核。

### R33 历史归档（不是最新代码结果）

- RUN_ID：`FMT-SIM-LOCAL-20261114T084723472Z-5e3b74f4`；测试 HEAD：`5e3b74f40293a005de693eceb61af4c055f1efdb`。ZIP SHA256 `0d6b75c578e2ae71b501f9f26b827559fe8b0887598253af55d09d09f63cdcfb`，manifest SHA256 `6604b49d3fe889c9c022b63dec313b762880d7aa8cc12e736975257e2490971d`，内部 102 项通过。
- R33 结果：Land 39,388/0、Return 40,485/0 PASS；Mission 67,112/3 FAIL；总计 146,985/3。Mission 下降速度 0.374 m/s、touchdown 0.171 m；终端 ACK、DISARM ACK、arm state 未 DISARMED。
- R33 后的 M4 advisory contact evidence / nav_ok guard 已在 `419f5696` / `15a33756` 提交；R34 证明还需要 M5 侧使用有效参考状态安全接管。

Owner 在 Windows 本机运行；Agent 负责代码、Host/SIL/CI、归档分析和文档。统一方案：`spec/validation/FMT_SIM_LOCAL_HANDOFF.md`；批量入口 `tests/simulation/run_fmt_sim_regression.ps1`。严格门槛为 main、UDP 14653、350 ms、hover 0.62、显式 loopback 127.0.0.1、clean worktree 且 HEAD 与刚 fetch 的 origin/main 一致。FMT-SIM PASS 不替代 B07 H723 实机/HIL/WCET/栈水位/飞行证据。

## 2026-11-14 R30 归档复核登记

- 归档：`FMT-SIM-R30-20261114.zip`；SHA256 `eb52b0d6430662cc0a88869570dcf23c00c964add676d2ef31870c4ae9909063`；sidecar 匹配，内部 31 项哈希全部匹配。
- 测试 HEAD：`3299a4f0702083ca4374ccc978edccb5d0c900da`；工作区 DIRTY，归档 upstream `51e7e923...`。复核时 GitHub 当前目标分支 HEAD `9063f31053ac301b71c806858a67e84f69402414`，较测试 HEAD 前进 181 commits，包含后续 ENG-07 修复。
- 结果：Land 5、Return 6、Mission 9、Land single 5、Land Beach 4 failures；共 201,306 checks / 29 failures。最长状态间隔 67.1–208.4 ms，低于 350 ms。
- 分类：`DIAGNOSTIC_ONLY / STALE_HEAD / DIRTY_WORKTREE / FORMAL_MANIFEST_MISSING`。不构成修复后复测，不关闭 #17/#18/#19；不基于此旧 HEAD 重复修改生产代码。
- 下一步：新建干净克隆检出当前分支，使用 `tests/simulation/run_fmt_sim_regression.ps1`，显式 `-ConfirmLoopbackAddress`，并回传 manifest、summary、完整日志和 ZIP sidecar。详细记录见 [R30 归档复核报告](../validation/FMT_SIM_R30_20261114_ARCHIVE_REVIEW.md)。

## 2026-11-14 main 唯一分支与 ENG-07 R31 本机复测状态

- 当前唯一远程开发/测试/交付分支为 `main`。PR [#20](https://github.com/hujunjie-hub/Flight/pull/20) 已合并，合并 HEAD 为 `eacb966b502b7f9cb547617e866641504346a5fd`；此前 `opt/spec-sync-review` 的 83 个提交和 stage-02 后续 94 个提交均包含在完整 177 提交历史中。 两个旧 opt 分支已由清理 workflow run [#43567201449](https://github.com/hujunjie-hub/Flight/actions/runs/43567201449) 删除；远程分支列表仅剩 `main`。 Main HEAD `d7666c5aa093dbef36fef11b82909e91fdc61491` 的三组工作流全部 SUCCESS：Host [#43567633122](https://github.com/hujunjie-hub/Flight/actions/runs/43567633122) 6/6、M6/M7 [#43567633103](https://github.com/hujunjie-hub/Flight/actions/runs/43567633103) 5/5、M7 [#43567633072](https://github.com/hujunjie-hub/Flight/actions/runs/43567633072) 2/2；Host PowerShell runner parse step PASS。
- R31 本机 FMT-SIM RUN_ID `FMT-SIM-LOCAL-20261114T045144621Z-304fbd12` 测试的是旧 HEAD `304fbd12078679d46b80cb626aba9eb0727b6914`，比合并源 HEAD `bcbe4db5e665e5f678069afc1b206a00ae1cd36d` 落后 7 commits。Land 36,600/4、Return 36,601/3、Mission 43,692/6，合计 116,893 checks / 13 failures；构建 PASS，三场景 FAIL。
- ZIP SHA256 `af97c2ac451c2937fab186ccd5e1a9f553b4ee6d699470ab9963e0b105505d26` 与 sidecar 一致，内部 102 项哈希全部匹配。该结果有效绑定旧 HEAD，但不验证后续 7 个提交或当前 main。
- GitHub Issues #17 Land、#18 Return、#19 Mission 均保持 OPEN。等待 Owner 在干净的 `main` / `origin/main` 同步 checkout 上完成正式 350 ms 批量复测；不得用旧 HEAD 失败直接判定当前 main 失败，也不得用 Host/CI PASS 关闭原生 FMT-SIM Issue。
- 具体失败断言、工具链、FMT-SIM/settings 哈希及逐场景日志哈希见 [R31 归档复核报告](../validation/FMT_SIM_LOCAL_20261114_304FBD12_REVIEW.md)。


## 2026-11-14 ENG-07 R32 本机复测与修复状态

- 归档 RUN_ID `FMT-SIM-LOCAL-20261114T072713056Z-e470f00c`，测试 HEAD `e470f00cd539f438b1923b0faa844456ba2d3b59`；main/origin/main 精确匹配，worktree clean/stable，fetch 成功，正式 350 ms / UDP 14653 / hover 0.62 / loopback gate 全部满足。
- 归档完整性 PASS：ZIP SHA256 `93f9ad1289a0b30f0a92afa3dee039b37b1e8c03435db54354a2986cdf3eb76d` 与 sidecar 匹配；manifest SHA256 `50cd771b3b810bdf8d5dd08c761b201b4e5a19770ee4b9405d93799d0e039234` 匹配；内部 102 项哈希全部通过。
- R32：Land 48,043/0 PASS；Return 44,667/0 PASS；Mission 62,793/3 FAIL；合计 155,503 checks / 3 failures。最大状态间隔 145.3 ms。Mission 剩余：近地 0.50 m 最大下降速度 0.665 m/s、DISARMED ACK reason 11、arm state 未 DISARMED。
- 代码根因：M5 旧约束仅覆盖最后 0.20 m 的 0.12 m/s，缺少最后 0.50 m 的 0.40 m/s 包络；LANDED 后继续追 Home XY 导致 touchdown handoff 水平速度短暂越过 FMS 0.20 m/s 稳定门槛。FMS 安全门槛不应放宽。
- 修复 main commit `3d8d29b5dfda21237f8ed02db3c31223c656bfbe`：增加 0.50 m / 0.40 m/s 速度约束；LANDED 后锁存 touchdown XY 并在快照短暂丢失时保持；SIL 增加 landed stable/evidence/confidence 和 near-ground peak 日志。
- Fix commit `3d8d29b5dfda21237f8ed02db3c31223c656bfbe` passed Host validation [#43574875444](https://github.com/hujunjie-hub/Flight/actions/runs/43574875444) 6/6, M6/M7 [#43574875363](https://github.com/hujunjie-hub/Flight/actions/runs/43574875363) 5/5 and M7 [#43574875394](https://github.com/hujunjie-hub/Flight/actions/runs/43574875394) 2/2. M5 Host and ASan/UBSan each passed 326,004/0; M4 Host 945/0; M4/M5 integration and its sanitizer each 1,018/0; MR-009 focused 430/0. New tests `landing_alignment_and_speed` and `landing_contact_latches_xy` passed.
- #17 Land、#18 Return 在 R32 各自场景 PASS，但整份 manifest `issue_closure_eligible=false`，因为 #19 Mission 仍 FAIL；三个 Issue 继续 OPEN，等待修复后完整三场景复测。R32 完整证据见 [R32 report](../validation/FMT_SIM_LOCAL_20261114_E470F00C_REVIEW.md)。

## 2026-11-15 R37 原生 FMT-SIM 复测（main / 2d219ead）

- RUN_ID `FMT-SIM-LOCAL-20261114T160601185Z-2d219ead`；测试 HEAD `2d219ead6e3bcdbc5adff2fb7dfa365ab2a15bbb`（含 `866f2d79`、`50713306`）；`main`/`origin/main` 一致，clean/stable，正式 350 ms / UDP 14653 / hover 0.62 / loopback 满足。
- 结果：Land **FAIL 48,801/3**、Return **FAIL 17,088/6**、Mission **FAIL 67,112/4**；合计 133,001 checks / 13 failures。
- Land：无 failsafe，末端 `nav_vh=0.166`（达标）但 `nav_ad=0.529` 超 0.5 门槛，LANDED 未锁存；近地 0.315 m/s 通过。
- Return：**新回归 [#25](https://github.com/hujunjie-hub/Flight/issues/25)**。RETURN 后约 80 ms、真值高度约 1.99 m 处报 `guidance=4/1550`（JERK→SPEED），估计垂向加速度约 8.62 m/s²；permit 撤销、`t=11.200 s` 进入 `FAILSAFE_TERMINAL`（cause 18），RETURN ACK 取消。
- Mission：近地 0.340 m/s、两航点与无 failsafe 均通过，但返航落点 **0.504 m** 超 0.50 m 限值（`FAIL 1732`），LANDED 未锁存（末端 `nav_vh=0.236`）。
- 问题：#25 新登记（S1/M5）；#24 部分有效；#23 仍阻塞 LANDED；#19 增加 4 mm 落点超限；#17/#18 保持 OPEN；#21 Land/Mission 通过、Return 不可测。均未 VERIFIED/CLOSED。
- 证据：manifest SHA256 `dca7ed70…`；ZIP SHA256 `f08b39235e99265abed27520b84a8998a569e3fdd552d93fd534431fd213073c`；内部 102 项全部匹配；日志 SHA256 Land `1cf9b825…`、Return `04eba8b6…`、Mission `793cc286…`。详见 [R37 归档复核报告](../validation/FMT_SIM_LOCAL_20261114_2D219EAD_REVIEW.md)。
- 未放宽任何阈值、断言或场景输入。

## 2026-11-15 ENG-07 R38/R39 与新增登记

### R38（main `a5df9070`，FAIL）与 R39（main `547f3788`，FAIL）

- R38 RUN_ID `FMT-SIM-LOCAL-20261114T165250972Z-a5df9070`，ZIP SHA256 `77cdd5701334aea8a50a97e8f9149a98634173068d6f5ccce9dfdc620cc2790b`：Land 48,801/3、Return 43,167/4、Mission 61,238/4。`5ed2f3d7` 的 #25 修复生效（Return 不再 12.2 s 失败）。
- R38 定位单一根因：CONTACT_HOLD 通过"从运动参考重新规划到实测接地点"实现。Return `t=28.28 s`、Mission `t=40.12 s` 在接地瞬间以 1550/JERK 拒绝整份参考并锁存 `FAILSAFE_TERMINAL`；Land 因 0.25 m/s 高于 0.15 m/s 等待门限永不进入该分支，在地面持续滑移。
- 修复：`a9a38bbb`（静态零速度保持、接地采信条件）、`547f3788`（冻结保持、失去接地释放、SIL 参考日志）。回归 `landing_contact_hold_is_ground_gated`。M5 Host/ASan 各 330,302/0。
- R39 RUN_ID `FMT-SIM-LOCAL-20261114T174058156Z-547f3788`，ZIP SHA256 `3a09ba6f4e2f7adda930ffb1633f498f3c8bb31f3c1d581ccc8043cdeeb78dfb`：Land **48,801/3**、Return **48,802/3**、Mission **67,112/5**。无 `FAILSAFE_TERMINAL`、无控制拒绝；剩余失败全部为终端链 `terminal_ack`/`disarm_ack`/`DISARMED`（Mission 另加近地 0.496 m/s 与结束时 `contact=NO_CONTACT`）。
- Return touchdown 0.143 m、Mission 0.315 m、航点 0.292/0.413 m、近地下降 0.300/0.293 m/s。R37 的 Mission 0.504 m 落点超限未复现。
- 剩余根因：[#26](https://github.com/hujunjie-hub/Flight/issues/26)（S1/M6 近地水平旋转极限环，~0.2 m/s、~1.4 s 周期，导航速度与 FMT 真值一致）。M5 两种保持语义均复现，接地前静态参考下同样存在，2 m 悬停 `hold_error=0.019–0.028 m`。

### 本轮新增或更新

| Issue | 严重度 | 状态 | 说明 |
|---|---|---|---|
| [#26](https://github.com/hujunjie-hub/Flight/issues/26) | S1 | NEW | M6 近地水平极限环阻断 LANDED；需 M6/MPC 阻尼工作与独立复核 |
| [#27](https://github.com/hujunjie-hub/Flight/issues/27) | S2 | NEW | 固化证据不可由当前生成器复现（abi_layout 顺序、round3 handoff 检查、memory-budget 对象新鲜度） |
| [#28](https://github.com/hujunjie-hub/Flight/issues/28) | S2 | NEW | 仅记录在 spec/09 的验收工作流（Bootloader/MAVLink 安全/设置回滚/长航段/故障场景） |
| #17/#18/#19 | S1 | OPEN / R45 三场景 PASS，正式关闭待 R46 | R45 在 ada6bd65 三场景 0 failures；该运行不是 Stage B1 后的 exact-main 复测，仍须 R46 |
| #21 | S1 | OPEN / R45 指标通过 | R45 三场景近地下降峰值 0.319/0.347/0.322 m/s；R46 exact-main 复测待完成 |
| #23 | S1 | OPEN / 修复已验证 | R45 未复现 1550/JERK 拒绝；R46 复测及接地闭环证据待完成 |
| #24 | S1 | OPEN / 部分有效 | R45 三场景通过；仍须 exact-main R46 和独立审查 |
| #25 | S1 | OPEN / 修复已验证 | R45 未复现 RETURN handoff 拒绝；R46 exact-main 复测与独立复核待完成 |

## 线上 Issue 映射（本文件末尾）

`GITHUB_PUBLICATION = PARTIAL`。下表是本文件承诺的本地编号与线上 Issue 映射；未列出的 #9–#12 目前没有对应的 FLIGHT-LOCAL 编号，不得臆造。

| GitHub Issue | 本地编号 | 关系 |
|---|---|---|
| [#8](https://github.com/hujunjie-hub/Flight/issues/8) | FLIGHT-LOCAL-04 | 已关闭（OWNER_WAIVED_INDEPENDENT_REVIEW） |
| [#15](https://github.com/hujunjie-hub/Flight/issues/15) | FLIGHT-LOCAL-12 | 同一差分碰撞夹具问题 |
| [#16](https://github.com/hujunjie-hub/Flight/issues/16) | FLIGHT-LOCAL-25 | B07 目标/HIL 未执行 |
| [#13](https://github.com/hujunjie-hub/Flight/issues/13) | FLIGHT-LOCAL-27 | ICD+M4 静态余量风险 |
| [#14](https://github.com/hujunjie-hub/Flight/issues/14) | FLIGHT-LOCAL-54 | Release enum-size ABI 差异 |
| [#17](https://github.com/hujunjie-hub/Flight/issues/17) | — | ENG-07 Land 终端 |
| [#18](https://github.com/hujunjie-hub/Flight/issues/18) | — | ENG-07 Return 终端 |
| [#19](https://github.com/hujunjie-hub/Flight/issues/19) | — | ENG-07 Mission 终端 |
| [#21](https://github.com/hujunjie-hub/Flight/issues/21) | — | 近地下降速度指标 |
| [#22](https://github.com/hujunjie-hub/Flight/issues/22) | — | M4 advisory contact handoff |
| [#23](https://github.com/hujunjie-hub/Flight/issues/23) | — | contact-hold 拒绝/锁存 |
| [#24](https://github.com/hujunjie-hub/Flight/issues/24) | — | 下降先于水平收敛 |
| [#25](https://github.com/hujunjie-hub/Flight/issues/25) | — | RETURN handoff 回归 |
| [#26](https://github.com/hujunjie-hub/Flight/issues/26) | — | M6 近地极限环（R40 新增） |
| [#27](https://github.com/hujunjie-hub/Flight/issues/27) | — | 固化证据不可复现（R40 新增；对象新鲜度项已修 `dd1ef142`） |
| [#28](https://github.com/hujunjie-hub/Flight/issues/28) | — | 仅记录在 spec/09 的验收工作流（R40 新增） |
| [#29](https://github.com/hujunjie-hub/Flight/issues/29) | — | R41 FMT-SIM 触发路径由 UDP 状态帧覆盖定位并由 ada6bd65 修复；28748c71 加入 5 连续 NIS 拒绝的 M3 fail-closed capability latch，R46 exact-main 复测待完成 |
| [#30](https://github.com/hujunjie-hub/Flight/issues/30) | — | Bootloader 验收（TEST-V191-BOOT，由 #28 拆分） |
| [#31](https://github.com/hujunjie-hub/Flight/issues/31) | — | MAVLink 安全验收（TEST-V191-MAVSEC，由 #28 拆分） |
| [#32](https://github.com/hujunjie-hub/Flight/issues/32) | — | 非安全设置持久化（TEST-V191-PARAM，由 #28 拆分） |
| [#33](https://github.com/hujunjie-hub/Flight/issues/33) | — | 长航段任务/返航分段（TEST-M5-TIME-LATTICE，由 #28 拆分） |
| [#34](https://github.com/hujunjie-hub/Flight/issues/34) | — | 组合软件故障注入（spec/09 4.3，由 #28 拆分） |
| [#35](https://github.com/hujunjie-hub/Flight/issues/35) | — | 估计器套件未进 CI（R42 新增；已修 `125227df`，Job 16 s 通过） |

> 注意事项：映射表首列必须是 Issue 链接，不得以 `| FLIGHT-LOCAL-` 开头；`tools/check_validation_evidence.py` 用该前缀识别正式登记表并检查编号唯一性。

## 2026-11-15 ENG-07 R41：导航发散与消费端门控

- R41 定位：Mission 在延长视界下导航与 FMT 真值分离最多 10.441 m（`return_error` 16.927 m），而 `nav.valid_mask=0xff`、`horizontal_position_std` 由 0.062 升到 0.81、导航加速度出现 -80.7/-137.6 m/s²。这不是调参产物：**控制器未改动**同样复现。登记为 [#29](https://github.com/hujunjie-hub/Flight/issues/29)。
- 因此撤回 R40 中"内环调参导致 Mission 发散"的初步归因；调参只是改变了触发时机。Mission 的终端断言在估计器可信前不具判定意义。
- SIL 增加 `ESTIMATOR_DIVERGENCE` 断言与 `[nav] max` 统计（`7fd57508`）：armed 状态下导航与真值持续 500 ms 超过 1.0 m 水平 / 0.8 m 垂直即明确失败。实测在 `t=30610 ms`、`dh=1.37 m`、`pos_std=0.11` 时触发。
- M6 增加消费端 fail-closed 门控（`7b55218e`）：有效标志下的导航加速度超过 20 m/s²/轴即 `STATUS_MODEL_OUT_OF_DOMAIN`，不再把发散估计转成姿态指令。M6 guard 26→28 checks。
- memory-budget 拒绝过期对象（`dd1ef142`）：旧对象会报 24 B 而非 264 B 余量；修复后双向验证。
- R45 已定位并修复 R41 的直接 FMT-SIM 触发因素：UDP 接收端突发报文覆盖状态帧；ada6bd65 改为每个 SIL tick 交付一帧并保留队列。R45 三场景 0 failures、Mission 535 对位置/速度观测无 NIS 拒绝、最大水平偏差 0.055 m。该证据不等于生产 INS 永无 NIS 恢复风险。
- 28748c71 增加 GNSS position/velocity 独立连续 NIS 拒绝计数（5 次饱和），随 2304 B Checkpoint v2 保存；M3 锁存撤销对应 NavigationCapability 有效位，solution_state=DEGRADED。NIS 门限不变，不自动接受观测，不修改源级 SensorUsePolicy；显式授权 reset/re-alignment 才清除。Stage B2 受控重新对准仍开放，R46 exact-main FMT-SIM 复测待完成。


## 2026-11-15 FLIGHT-29 Stage B1 最新状态（main 28748c71）

| 项目 | 状态 | 证据 / 后续 |
|---|---|---|
| R41 原生仿真发散触发 | FIXED / LOCALLY VERIFIED | FMT-SIM UDP burst frame overwrite；ada6bd65 单帧交付与队列保留；R45 三场景 0 failures |
| NIS 连续拒绝计数 | IMPLEMENTED / CI PASS | position/velocity 分开计数、5 次饱和、成功同类观测清零、Checkpoint v2 保持 replay 一致性 |
| M3 导航能力 fail-closed | IMPLEMENTED / CI PASS | 对应 position/velocity valid bits 锁存撤销，solution_state DEGRADED；不隔离 GNSS source、不自动接受被拒观测 |
| M4 安全响应 | EXISTING REGRESSION PASS | nav_loss_recovery_dwell；水平位置能力丢失后 Mission PAUSED / AUTO_LAND |
| R46 原生整批 | NOT_RUN | 必须在最新 main 上执行 Land → Return → Mission，并确认 Stage B1 代码提交 28748c717e83b868ae58957c04bcd9dbe1c23e1b 是当前 HEAD 的祖先；记录精确 HEAD |
| Stage B2 受控重新对准 | OPEN | 需要独立源健康证据与地面/DISARMED 授权，不允许空中自动 re-seed |

CI：Host #43667830819（7/7）、M6/M7 #43667830805（5/5）、M7 #43667830814（2/2）全部 SUCCESS。FLIGHT-29 保持 OPEN，不得因 Stage B1 或 R45 通过而关闭。


## 2026-11-15 ENG-07 R46 exact-main 两次执行结果

- 被测代码 HEAD：`7d8473401bad88bd9c9238c29b5d575976e55278`（Stage B1 是其祖先）；测试前后 worktree 均 0 项、`stable=true`，`main == origin/main`。
- 运行 1：Land PASS / Return FAIL 3 / Mission PASS。
- 运行 2：Land PASS / Return PASS / Mission 进程退出码 `-1`。两次结果不一致，不能将运行 1/2 合并成一次通过。
- Return 失败类别：`terminal_ack`、`disarm_ack`、`arm_state`；另观察到导航垂向加速度与 FMT 真值不一致。当前缺少正式归档的原始日志与 SHA256，尚不能确定偏差来自 INS、Plant、坐标/时序转换还是控制反馈。
- FLIGHT-26 近地水平振荡机制再次复现。#17/#18/#19/#21/#23/#24/#25 继续 OPEN；#26、#29 继续 OPEN。
- 手工副本 `work/validation/archives/eng07-r46-20261115-7d847340/` 不是正式归档。归档脚本 main-only 守卫、manual evidence import、参数目录规范 LF 哈希和只读检查已修复；工具提交 `62bea0420357c7da901b9ab6acce386e2448d09f`，Host/M6-M7/M7 CI 在 `0e38ddebfdb645e329918217ea10434f02d95e7f` 全部 PASS。下一步先用新的正式 RunId 将手工目录导入归档，使用 `-ValidatedCodeCommit 7d8473401bad88bd9c9238c29b5d575976e55278` 绑定真实测试代码，执行 `--check archive`，再依据原始日志决定 Return 垂向加速度专项定位。不得放宽任何安全阈值。
- 本轮没有运行 CI；H723、HIL、WCET/RTA、栈水位和飞行仍 NOT_RUN。

## 2026-11-15 FLIGHT-36 M3 CG 加速度参考点与 M4 消费契约

| 项目 | 状态 | 证据 / 后续 |
|---|---|---|
| M3 CG 加速度重建 | FIXED / HOST VERIFIED | cg_acceleration.hpp 纯函数 + kf_gins_ins.cpp 用上一帧 IMU 陀螺求 alpha；缺 alpha、dt/杆臂/数值越界时清零并清除 NAV_VALID_ACCELERATION |
| 杆臂唯一来源 | IMPLEMENTED | config/vehicle_model.yaml 新增 imu_position_frd_m，生成 quad_x4_estimator_geometry.h；l_c = -imu_position，当前 FMT 机体为 0 |
| M4 消费契约 | FIXED / HOST VERIFIED | Host/SIL 速度微分路径与 LANDED 不再要求可选位；生产策略仍要求并 fail-closed；RETURN 绑定仅要求速度能力 |
| 阈值 | UNCHANGED | 0.20 m/s、0.15 m/s、0.5 m/s²、2 s dwell、0.45/0.50 m、terminal ACK、DISARM、350 ms 全部保持 |
| 回归 | PASS | algorithms host 5,718/0 + 131/0；arm PASS；M4 host 1,023/0；integration 1,096/0；ASan/UBSan 1,023/0 与 1,096/0；M4/M5 Cortex-M7 COMPILE_OK |
| 独立审查 | OPEN | 不得关闭本 Issue；H723、HIL、WCET、飞行仍 NOT_RUN；M5 仍要求 NAV_VALID_ACCELERATION，非零杆臂实机化前必须复核 |

GitHub Issue: [#36](https://github.com/hujunjie-hub/Flight/issues/36)（S1 / kind:safety / area:INS / area:M4，保持 OPEN）。
