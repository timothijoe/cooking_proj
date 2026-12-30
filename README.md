# Chop Wok · 单手倒手与双臂切片

**OMI V3**　[右手倒手与海绵接触](docs/agent/assets/chronicles/omi-import-2026-12-29.md) · [两轮对照视频](local/research/experiments/omi_v3_sponge_01/wuji2_sponge.mp4) · [十轮侧视](local/research/experiments/omi_v3_sponge_01/wuji2_ten_rounds.mp4)

**Sim2Real 首项任务**　[白色海绵压缩与回弹](tutorials/sponge.md) · [仿真与实测边界](docs/agent/simulation/evolution/sponge.md)

[资产版本与增量更新](tutorials/asset_updates.md) · [新机器交接](docs/handoff.md)

[Version 02 本机恢复记录](docs/agent/assets/chronicles/2026-12-28-restore.md) · [资产位置](docs/agent/assets/evolution/storage.md) · [换机步骤](tutorials/migrate.md)

[真机与遥操作 · 右臂与灵巧手离线复验](tutorials/omi_offline.md) · [上游目录与增量迁移](docs/agent/assets/evolution/omi-migration.md)

项目以 MuJoCo 模拟双臂切片，使用 MCUT 做刚体分块。两台 Marvin M6S-Lite CCS 750 搭配带手套的 Wuji 2.2 左手和 Wuji 1 右手。左手按住土豆，腕部退三次，右刀沿中指护指器切三刀，随后左手换位。刀具与右掌固定，切割阻力由仿真合成。

当前新增[43 号空载标定与含误差训练](docs/design/proprioceptive-calibration43.md)：空载误报降低，但完整切菜的严格通过数下降，仍为实验版本。[食材物理 V4](docs/agent/cutting/evolution/food-physics-v4.md)另验证豆腐三连切与交替换指，尚未验证连续九刀。

换机请按[分层恢复教程](tutorials/migrate.md)准备匹配源码和运行包，视频另选。

**35a 双手协同 PPO 基线保留。** 在固定底层种子下，末轮策略完成九刀用时 22.21 秒，比 34 号快 0.27 秒。额外十个底层种子中，完成次数从 9 次降到 6 次。保留 34 号作为速度对照。35 号是训练中挑出的单次样本。[查看指标和失败原因](docs/agent/cutting/chronicles/2026-12-24-coordination.md)

比较精度看 26 号，观察两次指尖不离开食材的退腕看 33 号。恢复调速训练前的工作区见 [34 号独立保存点](docs/agent/replay/chronicles/2026-12-24-checkpoint34.md)。

- [纪传体](docs/agent/cutting/evolution/README.md)按能力说明装配、倒手、切片、训练和回放。
- [编年体](docs/agent/cutting/chronicles/README.md)按阶段记录为什么改、改了什么和验证结果。
- [左手倒手实测](docs/agent/cutting/chronicles/2026-12-24-reseat-review.md)拆解抬指、横移、落指与恢复支撑的用时。

基础单手实验使用 MARVIN M6-S 与 Wuji Hand 2 Beta 2。单手入口默认只加载左臂，启用 `--dual` 时右臂保持原位。双臂持刀和批量切块使用独立的[切片入口](tutorials/cutting.md)。

## 从哪里开始

| 目标 | 入口 |
|---|---|
| 查看成果 | [01–35 录像索引](docs/experiments.md) · [播放与三维回放](tutorials/recording_and_replay.md) |
| 在本机运行 | [环境安装](tutorials/environment_setup.md) · [单手](tutorials/simulation.md) · [双臂和批量切片](tutorials/cutting.md) · [Isaac 并行切割](tutorials/fastcut.md) |
| 继续开发 | [开发文档总目录](docs/README.md) · [功能纪传体](docs/agent/README.md) · [编年体](docs/timeline.md) · [接口](docs/agent/interfaces/README.md) |
| 复核和恢复 | [基线与证据](docs/verification.md) · [资源清单](manifests/README.md) · [快照恢复](tutorials/restore.md) · [安全边界](docs/safety.md) |

## 运行

在仓库根目录操作，先按[教程](tutorials/README.md)准备模型和库。Git 不包含 `vendor/`、`local/`、虚拟环境及系统安装。看本机成片只需视频播放器。

```bash
ffplay -an -loop 0 local/research/experiments/greedy35_5/evaluation/contact.mp4
```

[35a 复算与训练](tutorials/cutting.md)需要本地权重。下面是基础仿真入口，依次检查 Python 环境、计算一轮单手倒手、重算 20 号 750 九刀并离屏导出全景。

```bash
uv run --locked python -m cooking --help
uv run --locked python -m cooking
MUJOCO_GL=egl uv run --locked python -m cooking.cutting --m6lite750 --cycles 3 --video
```

新结果写入 `local/research/experiments/` 下的独立目录。19 与 20 号采用相同动作，20 号只改变机位。旧工程的 TLMPM、双臂四目标和拨片实验另见[来源说明](docs/experiments.md)。
