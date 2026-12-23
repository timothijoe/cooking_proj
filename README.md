# Chop Wok · 单手倒手与双臂切片

**当前展示为 20 号固定全景。** M6Lite 750 双臂配 Wuji 2.2 手套版左手、护指器和一代右手。三轮倒手完成九刀，平底土豆分成十块。右手使用固定握持约束，切割采用合成阻力和 MCUT 刚体几何分割。仅限仿真。

基础实验使用天机 MARVIN M6-S 左臂带动 Wuji Hand 2 Beta 2 左手，在 MuJoCo 中扶住一块可自由移动的平底土豆。食指、中指、无名指按接触力调整高度，保持指尖位置并退腕，再抬指换位、重新压稳。单手入口默认只加载左臂，启用 `--dual` 时右臂保持原位。双臂持刀和批量切块使用独立的 [切片入口](tutorials/cutting.md)。

## 从哪里开始

| 目标 | 入口 |
|---|---|
| 查看成果 | [01–20 录像索引](docs/experiments.md) · [播放与三维回放](tutorials/recording_and_replay.md) |
| 在本机运行 | [环境安装](tutorials/environment_setup.md) · [单手](tutorials/simulation.md) · [双臂和批量切片](tutorials/cutting.md) · [Isaac 并行切割](tutorials/fastcut.md) |
| 继续开发 | [开发文档总目录](docs/README.md) · [功能纪传体](docs/agent/README.md) · [编年体](docs/timeline.md) · [接口](docs/agent/interfaces/README.md) |
| 复核和恢复 | [基线与证据](docs/verification.md) · [资源清单](manifests/README.md) · [快照恢复](tutorials/restore.md) · [安全边界](docs/safety.md) |

## 运行

在仓库根目录操作，先按[教程](tutorials/README.md)准备模型和库。Git 不包含 `local/`、虚拟环境及系统安装。看本机成片只需视频播放器。

```bash
ffplay -an -loop 0 local/outputs/m6lite750_front/demo.mp4
```

以下命令依次检查 Python 入口、计算一轮单手倒手、重新计算 750 九刀并离屏导出全景。

```bash
uv run --locked python -m cooking --help
uv run --locked python -m cooking
MUJOCO_GL=egl uv run --locked python -m cooking.cutting --m6lite750 --cycles 3 --video
```

新结果写入 `local/outputs/` 下的独立目录。`runs` 为本机兼容链接。19 与 20 号采用相同动作，20 号只改变机位。旧工程的 TLMPM、双臂四目标和拨片实验另见[来源说明](docs/experiments.md)。
