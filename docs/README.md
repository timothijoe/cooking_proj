# Chop Wok 开发文档

## 2027-01-01 当前进展

| 任务 | 现状与入口 |
|---|---|
| 感知接手 | [数据与时间对齐](perception-handoff.md) · [无刀三角面复核](agent/simulation/chronicles/2027-01-01-ring-real2sim.md) · [甲盖配准](agent/replay/chronicles/2027-01-01-golden-replay.md) |
| 无刀倒手 | [本体反馈专家](agent/simulation/evolution/potato.md)在七种条件下完成八轮，尚未实机验证 |
| 双手切片 | [B 调力五刀](agent/cutting/evolution/guard-guided.md#b-方案逐指调力)严格通过 12/19。[机位选择](agent/replay/evolution/display.md#土豆五刀机位) |
| 跨机复现 | [本机资产集合](agent/assets/chronicles/2027-01-01-asset-mark.md)等待对端核对。[清理与恢复](agent/assets/chronicles/2027-01-01-cleanup.md) · [离线验收](verification.md) |

## 专项入口

**双机资产互传**　[本机标记 5fcf39ab3706bf5b](agent/assets/chronicles/2027-01-01-asset-mark.md) · [版本对比与增量操作](../tutorials/asset_updates.md#两台电脑轮流修改时)

**2027-01-01 · 土豆切片与感知接手**　[感知交接单](perception-handoff.md) · [动态三视角](../local/media/videos/potato_force_b_v2/views/dynamic.mp4) · [固定三视角](../local/media/videos/potato_force_b_v2/views/fixed.mp4) · [B 调力与 19 种摆放](agent/cutting/chronicles/2027-01-01-potato-force-b.md)

**右手倒手 · 当前主线**　[Real2Sim 接手与复现](real2sim-handoff.md) · [2026-12-31 进展总览、八轮数据与无名指证据](agent/simulation/chronicles/2026-12-31-potato-real2sim.md) · [实拍同屏 1×](../local/media/videos/potato_v2_measured/steady/V2-steady-1x.mp4)

**换机复算**　[12 月 31 日离线分析包、原始日志与视频索引](../tutorials/produce_review.md)

**12 月 31 日右手联调交接**　[手指负载核查与后续验证](agent/simulation/chronicles/2026-12-31-produce-load.md) · [16:50 土豆八轮与橘子三轮对比](agent/simulation/chronicles/2026-12-31-potato-real.md)

**16:06 橘子真机三轮**　[三指跟踪、指腹退让和录像分析](agent/simulation/chronicles/2026-12-31-orange-real.md)

**橘子真机入口**　[V5-B 原阻抗与逐次 X（最多十轮）](agent/simulation/chronicles/2026-12-31-orange-trial.md)

**三方案同屏五轮**　[重建橘子自由滚动仿真与视频](agent/simulation/chronicles/2026-12-31-orange-roll.md) · [橘子、土豆样本库](../manifests/produce/README.md)

**橘子曲面倒手 · 固定球面仿真**　[V5-B 被动柔顺实验、限制与 V5-C 待办](agent/simulation/chronicles/2026-12-31-orange-v5b.md)

**右臂与右手当前版本 · 2026-12-31**　[C+ v4 操作、14:48 低位真机四轮、回位与排查](agent/simulation/chronicles/2026-12-31-right-arm-cplus-v4.md)

**右臂与右手联调交接 · 2026-12-30**　[实测进展、未回位与 J2 跟踪问题](agent/simulation/chronicles/2026-12-30-right-arm-status.md) · [ROS 2、天机 SDK 与控制器分工](agent/simulation/evolution/wuji2-teleop.md#右臂真机控制架构)

**右臂水平后退 5 mm 再回位**　[现场按键、操作限制与仿真回放](agent/simulation/chronicles/2026-12-30-retreat5.md)

**右臂真机联调**　[平掌悬停 01、C+ 悬空倒手与回位记录](agent/simulation/chronicles/2026-12-30-right-arm-air.md)

**Wuji 2 右手遥操作**　[坐标系、旋转中心与中指方向](agent/simulation/evolution/wuji2-teleop.md) · [三组实验、视频和复现](agent/simulation/chronicles/2026-12-30-wuji2-teleop.md)

**Wuji 1 左手持刀**　[20 轴参考角与左右手转换](agent/cutting/evolution/mixed-hands.md#wuji-1-左手握刀参考角) · [32 号复现、轨迹与接触检查](agent/cutting/chronicles/2026-12-30-wuji1-left-knife.md) · 左手回放（本机缺少历史文件 `research/experiments/wuji2_left_knife_32/Wuji1-left-knife.mp4`）

**Wuji 2 右手切菜保护套**　[E2 三款阶段交接与复算](agent/cutting/chronicles/2026-12-30-wuji2-e2.md) · [曲面、装配和待验证项目](agent/cutting/evolution/wuji2-guard.md) · 模型与录像包（本机缺少历史文件 `research/experiments/wuji2_full_arc_01/E2-comparison.zip`）

**Wuji 2 右手阶段交接**　[安装角排查、迁移、海绵视频与暂停点](agent/simulation/chronicles/2026-12-29-wuji2-handoff.md)

**OMI V3**　[三指倒手与海绵接触](agent/assets/chronicles/omi-import-2026-12-29.md) · [离线复现](../tutorials/omi_offline.md)

**2026-12-29 · [数据盘进展](/data/atimothy_transfer_history/dec29_transfer_summary/README.md)**　确认保留 `/data/home_local/` 作为多项目一级目录，现有 `chop_wok_cooking_proj/`、`dec_ws/` 和 `omi_projects/`。本项目没有迁移或改名。15 个历史帧目录仍依赖数据盘，正式备份中的链接也指向这批帧。[路径与恢复核对](agent/assets/chronicles/2026-12-28-home-local.md)

**真人倒手视频**　[跨设备交接单、77 段索引与复切规则](agent/replay/evolution/human-regrasp-handoff.md)

**OMI V2**　[迁移清单与后续同步](agent/assets/evolution/omi-migration.md) · [B 臂反馈、倒手限制与仿真复验](agent/assets/chronicles/omi-import-2026-12-28.md)

**海绵 V1 · Sim2Real 首项任务**　[纪传体](agent/simulation/evolution/sponge.md) · [四组基线与复验证据](agent/simulation/chronicles/2026-12-28-sponge.md) · [操作教程](../tutorials/sponge.md)

**资产版本**　[查看各层 ID 和迁移增量](../tutorials/asset_updates.md) · [当前目录与版本规则](agent/assets/evolution/storage.md) · [本次分层和增量验证](agent/assets/chronicles/2026-12-28-layers.md)

## Version 02 当前进展

本分支 `chop_wok_version_02_branch` 以 `118cbcd` 为起点，引入 TJ 的 `a7c0a53` 改动，合入原机资产并修复历史场景和手套蒙皮的路径。配套源码快照额外包含打包时的未提交改动。

| 能力 | 已验证的结果 | 入口 |
|---|---|---|
| 右刀与食材 | MuJoCo 43 号指定样本九刀、三次倒手，22.88 秒。豆腐 V4 三刀，两者报告与基线一致 | [切割现状](agent/cutting/current.md) |
| 左刀与回放 | Isaac Sim 左 Wuji 1 持刀、右 Wuji 2.2 扶料。九刀后十块，复验生成八段视频 | [动作与判据](agent/fastcut/evolution/natural-tilt.md) · [回放](agent/replay/evolution/display.md#左刀三视角) |
| 工作站 | V7 静态场景载入五台相机、55 个网格，当前未重做拟合 | [模型与坐标限制](agent/assets/evolution/real2sim-look.md) |
| 真机与遥操作 | 右手腕指协同回放 11 段，独立包通过 147 项离线测试，未验证真机带刀操作 | [离线教程](../tutorials/omi_offline.md) |
| 资产与迁移 | TJ 原有 500 个 essential 文件不变，补回的 616 个文件全部放在选装模型包。日常切菜仿真传输 132.50 MB，加真机包共 153.75 MB | [纪传体与增量表](agent/assets/evolution/migration.md) · [换机交接单](handoff.md) |

**编年体**　[原机恢复和仿真复验](agent/assets/chronicles/2026-12-28-restore.md) → [分包与空目录复验](agent/assets/chronicles/2026-12-28-bundles.md) → [核对 TJ 资产差异](agent/assets/chronicles/2026-12-28-essential-diff.md)

## 专题入口

[dec27_2026 版本备份与恢复入口](agent/assets/evolution/backup-dec27-2026.md)

**真机与遥操作**　[机械臂控制、手柄遥操作与灵巧手](capabilities.md) · [离线复验](../tutorials/omi_offline.md)

**灵巧手腕指协同**　[纪传体 · 方法与结论](agent/replay/evolution/omi-wrist.md) · [编年体 · 11 段记录与复现](agent/replay/chronicles/omi-wrist-2026-12-27.md) · [对照视频](../local/media/videos/omi_right/omi_replay.mp4)

**真机与遥操作 · 资产来源**　[快照、目录与后续迁移](agent/assets/evolution/omi-migration.md) · [验收记录](agent/assets/chronicles/omi-import-2026-12-27.md)

**2026-12-27 Isaac 左刀九刀保留版**　[三视角主片与七段辅助录像](agent/replay/evolution/display.md#左刀三视角) · [左 Wuji1 持刀、右 Wuji2.2 倒手](agent/cutting/evolution/mixed-hands.md#左刀右扶) · [自然倾倒与复现](agent/fastcut/evolution/natural-tilt.md) · [验收](verification.md#左刀九刀验收)

**Real2Sim V7**　[五路对齐、模型和全景视频](agent/assets/evolution/real2sim-look.md) · [V1 至 V7 演进与误差对照](agent/assets/chronicles/2026-12-27-real2sim-joint.md)

**2026-12-27 新机复现**　[安装目录与环境](agent/assets/evolution/storage.md) · [MuJoCo 九刀与 Isaac 16 目标录像](agent/replay/evolution/display.md#新机录像) · [本机验收](verification.md#新机双仿真复验)

[当前换机步骤](../tutorials/migrate.md) · [资源分层](agent/assets/evolution/storage.md) · [本次整理及复验](agent/assets/chronicles/resource-layout-2026-12-27.md)

[食材物理 V4 · 中指护具贴刀与豆腐三连切](agent/cutting/evolution/food-physics-v4.md) · [实验记录、视频时间与文件位置](agent/cutting/chronicles/2026-12-26-tofu-guard-v4.md)

[食材物理 V3 · 左手在豆腐上逐指倒手](agent/cutting/evolution/food-physics-v3.md)记录三指退腕、换指、滑移和局部压缩对照。

[食材物理 V2 · 椒类空腔与豆腐受压](agent/cutting/evolution/food-physics-v2.md)提供独立模型、试切和压入回弹录像，V1 保留。

[食材物理 V1](agent/cutting/evolution/food-physics.md)保留原平底土豆，另接入八件 V5 食材。[九种试切与双臂九刀结果](agent/cutting/chronicles/2026-12-25-food-physics.md) · [调参教程](../tutorials/cutting.md)

**独立备菜台与 Wuji 四手**　[查看模型、旋转视频和版本区别](agent/assets/evolution/prep-station.md) · [恢复 2026-12-25 17:33 快照](agent/assets/chronicles/2026-12-25-prep-station.md)

[43 号空载标定与误差训练](design/proprioceptive-calibration43.md)：空载误报 14.33%→0.18%，九刀三次倒手完成 14/58→17/58，但全部检查通过 8/58→3/58。保留为估计器实验，不能宣称整体更稳定。[通过与未通过样本的三视角视频](design/proprioceptive-calibration43.md#新版三视角视频)

[42 号摩擦、质量和补偿误差验证](design/proprioceptive-robustness42.md) · [41 号弱接触优化与黑色手套双模型](design/proprioceptive-cutting41.md)

[40 号关节信号估计接入九刀](design/proprioceptive-cutting.md)：基准完成九刀三次倒手，但有 3.17 N 瞬时指腹峰值；额外五个种子新旧版均为 2/5 完成，弱护指器接触估计仍有漏判。

[39 号无特权接触输入倒手](design/proprioceptive-regrasp.md)使用关节位置、速度和目标差值学习负载代理，替换全部接触相关执行判断；八组闭环仿真通过，真实接触仅用于训练标签和独立评估。

[38 号 MIT_V2 空载补偿与受阻停止](design/mit-v2-tracking.md)增加有界积分前馈：空载按原始终点验收到位，受阻锁定目标与补偿；附同时间轴对比视频。

[37 号 MIT_V2 位置偏差接触探针](design/mit-v2-contact-probe.md)面向 Hand 2.2 后续真机验证：先空载标定，再按目标与实际位置偏差探触；单指仿真已验证，SDK 适配层尚未实机验收。

[36 号三指无触觉接触检测](agent/simulation/evolution/contact-estimation.md)仅用关节位置、速度和力矩做旁路判断，记录误报、漏判与延迟，尚未替代原接触反馈。

双手协同基线见 [35 与 35a 双手协同 PPO](agent/cutting/chronicles/2026-12-24-coordination.md)。35a 采用末轮最大概率动作，35 展示训练期间的成功样本。复算入口见[切片教程](../tutorials/cutting.md)。

[34 号](agent/cutting/chronicles/2026-12-24-faster-knife.md)保留为速度对照，可从[本地快照](agent/replay/chronicles/2026-12-24-checkpoint34.md)恢复。观察指尖固定时的两次退腕请对照 [33 与 33a](agent/cutting/chronicles/2026-12-24-version-33.md)。真人示范与仿真结果分开存放，见[动作资料库](agent/replay/chronicles/2026-12-24-motion-library.md)。

## 两种读法

- **[纪传体 · 按能力读](agent/cutting/evolution/README.md)**　从双臂装配和三指支撑开始，沿刀具控制、食材分块、学习策略和回放查看现行实现。
- **[编年体 · 按阶段读](agent/cutting/chronicles/README.md)**　追溯双手安装、三刀换指、连续跟刀、定节拍和神经网络实验。全部领域见[项目时间线](timeline.md)。

**历史基线与对照**　[26 号](agent/cutting/chronicles/2026-12-24-cadence.md)保留为精度基线，[27 号](agent/replay/chronicles/2026-12-24-checkpoint27.md)是提速保存点。[28 号](agent/cutting/chronicles/2026-12-24-residual-ppo.md)实现了提刀末段与退腕重叠，复测时仍容易在首次换组附近中止。

[第一次倒手的 1.13 秒用在哪里](agent/cutting/chronicles/2026-12-24-reseat-review.md)给出各阶段耗时、载荷和 10 个新种子的结果。

## 其他入口

| 问题 | 入口 |
|---|---|
| 指尖保持支撑时如何加快退腕 | [33 号阶段总结](agent/cutting/chronicles/2026-12-24-version-33.md) · [护指跟刀实现](agent/cutting/evolution/guard-guided.md) |
| 左手换指还能多快，仿真速度能否代表真机 | [31 号换指与惯量对照](agent/cutting/chronicles/2026-12-24-finger-transfer.md) |
| 刀具升降能否进一步提速 | [34 号速度实验与局限](agent/cutting/chronicles/2026-12-24-faster-knife.md) |
| 提刀后如何减少反向回撤 | [24 号连续跟刀实验](agent/cutting/chronicles/2026-12-24-continuous.md) · [运行命令](../tutorials/cutting.md) |
| 如何看清刀与护指器的接触 | [三视角回放](agent/replay/evolution/display.md) · [播放与导出](../tutorials/recording_and_replay.md) |
| 能做什么、哪些尚未验证 | [能力表](capabilities.md) · [基线与验证](verification.md) |
| 如何安装、运行或恢复 | [开发快速检查](quickstart.md) · [操作教程](../tutorials/README.md) · [版本恢复](../tutorials/restore.md) |
| 当时怎么做、为什么改 | [编年总索引](timeline.md) · [设计和决定](design/README.md) |
| 每项能力现在怎么实现 | [五个领域与纪传体](agent/README.md) · [稳定边界](agent/interfaces/README.md) |
| 历史演示是否能用当前代码重跑 | [01–35 实验索引](experiments.md) |
| 资源在哪里 | [资源清单](../manifests/README.md) · [解析规则](agent/interfaces/local-resources.md) |
| 变更要注意什么 | [安全](safety.md) · [文档规则](design/documentation-system.md) |

[项目首页](../README.md)

**文档占用**　截至 2026-12-29 12:26，烹饪机器人的本目录实占 1.07 MiB，含 181 份 Markdown。[统计口径与明细](/data/docs/dec29_document_storage.md)
