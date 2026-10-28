# 仿真接口

安装入口：`twin-sim = twin_sim.cli:main`。

当前子命令：`view`、`gamepad-teleop`、`hand-demo`、`joint`、`cartesian`、`chop`、
`line-chop`、`pick-place`、`guarded-chop`、`recorded-hand-guarded-chop`、
`guarded-chop-replay`。所有自动验证优先使用 `--headless`；Viewer 仅用于人工视觉验收。

包内 API 使用 SI 单位。模型依赖 `local/assets/robot_assets` 与 `local/assets/MarvinCCS`；
录制/回放文件应位于 `local/data/`。任务结果必须显式报告成功、阶段计数和安全指标。

## 倒手与二代实验入口

以下均为 `scripts/simulation/` 下的直接 Python 脚本，不是新增 `twin-sim` 子命令：

Isaac 原生机器人参考流程另用 `run_isaac_wuji2_chopping.sh` 包装：先通过原模型导出器与独立
NVIDIA 资产环境生成 USD，再以最小 Kit 启动 `run_isaac_wuji2_chopping.py --exec` 路径。
控制器接收 PhysX 实际关节/刚体/接触数据；`mj_step` 运行时被禁止。
环境、输出与独立检查见[Isaac 教程](../../../tutorials/isaac_wuji2_chopping.md)。

| 入口 | 输入/输出与约束 |
| --- | --- |
| `run_regrasp_microskill.py` | `--hand-model wuji1/wuji2`，默认一代；`--support-repeats 1/3`；报告在 `--output` |
| `train_regrasp_rl.py` / `run_regrasp_rl.py` | 一代 354 维观测、8 维动作；策略路径显式给定 |
| `run_wuji2.py` | 二代独立模型，默认 Beta 2 左手；不加载硬件 SDK |
| `wuji2_minimal_rl.py` | `reference/train/replay`，`--bundle` 保存参考、策略及清单；34 维观测、3 维动作 |
| `view_wuji2_replay.py` | `targets(T,27)` 的后 20 列，或 `positions(T,20)` 加时间戳；位置驱动回放 |

二代纯 NumPy `JointReplayController` 每 20 ms 接收 27 轴反馈与 3 维动作并输出目标；
顺序按策略包 `joint_names`，不可假定就是硬件顺序。约束见[最小 RL](../simulation/evolution/wuji2-minimal-rl.md)。
模型与数据依赖见[倒手说明](../simulation/evolution/potato-regrasp.md)，新操作从[教程](../../../tutorials/regrasp_microskill.md)开始。

## 本机 Demo 包装与姿态兼容

`scripts/setup/create_potato_env.sh` 创建/补齐 `.venv` 仿真及视频依赖；
`scripts/simulation/run_potato_demo.sh wuji1|wuji2|wuji2-chop [options]` 为 Shell 包装，
其余参数传给对应 Python 入口。`wuji1 --export`、`wuji2 --video` 默认使用 EGL；
`--view` 打开交互窗口。它不是 `twin-sim` 子命令，也不连接硬件。
输出目录与资源约定见[土豆能力说明](../simulation/evolution/potato-regrasp.md)。
`wuji2-chop` 运行独立 `run_wuji2_chopping.py`，支持 `--view` 或 `--video`；
只写入尚不存在的输出目录，保存 `report.json`、状态 NPZ 及可选视频。
完整成功要求九刀、三次移指、三次跟刀及位移/落点验收，失败退出码非零。

实验 Python API `Wuji2RegraspSkill(config, *, park_auxiliary=True)` 默认启用二代
拇指/小指弯曲避让；`False` 保留旧零位。命名角度、元数据与验收见
[二代倒手](../simulation/evolution/wuji2-regrasp.md)。`MinimalWuji2Env` 根据冻结参考
选择兼容初态，再核对完整关节位置；不改写旧策略，见[最小 RL](../simulation/evolution/wuji2-minimal-rl.md)。
