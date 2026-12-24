# Chop Wok 开发文档

最新进展见 [35 与 35a 双手协同 PPO](agent/cutting/chronicles/2026-12-24-coordination.md)。35a 采用末轮最大概率动作，35 展示训练期间的成功样本。复算入口见[切片教程](../tutorials/cutting.md)。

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
