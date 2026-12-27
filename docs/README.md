# Chop Wok 开发文档

[新机器交接单：拉代码、恢复资产、安装依赖和跑仿真](handoff.md)：代码从 GitHub 获取，约 61 MB 运行资产包另行恢复；最新视频约 18 MB，可选。训练数据、旧备份和运行时不打包。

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
