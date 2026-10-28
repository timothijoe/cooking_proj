# 二指自适应倒手

使用 Wuji Hand 2 左手的食指、中指完成桌面土豆倒手，其余三指保持避让。
这是独立的规则控制仿真入口，没有加载 RL 策略；原三指版本见
[单手自适应倒手](single_hand_adaptive_regrasp.md)。

## 环境准备

以下命令均从 `cooking_proj` 根目录运行。本机已有 `.venv` 时直接使用；新机器先按
[环境安装教程](environment_setup.md) 创建环境，并按
[资源清单](../manifests/local-assets.yaml) 恢复本地资源。

本实验需要：

- `local/assets/robot_assets/` 和 `local/assets/MarvinCCS/` 中的机器人模型；
- `local/assets/wuji-description/hand2/` 中的二代手模型，恢复命令见
  [二代手模型位置与恢复](wuji2_simulation.md#模型位置与恢复)；
- `local/data/recordings/recorded_hand_guarded_chop_200hz_latest.npz`，用于初始化机械臂姿态。

官方手模型固定提交为 `c2cd7f8d1ef8b6dc8cb907c17daa5a88b4442d95`。
环境安装不会自动下载这些模型或录制文件。设置 `COOKING_LOCAL_ROOT` 后，资源和默认输出
使用该目录替代 `local/`。Viewer 需要可用的桌面图形环境。

## 先运行无窗口演示

```bash
# 一段退腕，然后换一次落点
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_two_finger_adaptive.py

# 三段退腕，然后换一次落点
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_two_finger_adaptive.py --retreat-repeats 3
```

成功时终端结果包含 `phase: HOLD`、`reason: succeeded`、`completed: 1`。
`wrist_retreats` 对应 1 或 3；失败时查看 `reason`，进程会以非零状态退出。

动作顺序为下降建立两指接触、支撑退腕、两指一起抬起换落点并重新压稳。
三段模式把总计约 5 mm 的支撑退腕分成三段，随后指尖换落点约 10 mm。
它不是三次完整倒手，也不是每段都后退 5 mm。

## 打开三维窗口

```bash
# 单次演示，结束后保持最后一帧
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_two_finger_adaptive.py \
  --view --retreat-repeats 3

# 循环播放，适合反复观察
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_two_finger_adaptive.py \
  --view --loop --retreat-repeats 3

# 放慢循环播放，便于观察接触与换落点
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_two_finger_adaptive.py \
  --view --loop --view-steps 1 --retreat-repeats 3
```

窗口标题文字为 `TWO FINGERS: INDEX + MIDDLE | WUJI2`，与三指演示区分。
空格暂停/继续；关闭窗口退出并保存报告。
`--view-steps` 默认是 4，设为 1 可降低播放速度，实际速度还取决于渲染性能。

`--loop` 会先计算一次成功仿真，再反复播放该轨迹，窗口出现前需要等待计算完成。
每轮末尾停留约一秒，然后跳回起点。此模式不是在物体当前状态上连续执行多轮控制。
`--loop` 必须与 `--view` 一起使用。

## 输出和读数

默认输出到 `local/outputs/potato/two_finger_adaptive/<timestamp>/`：

- `report.json`：最终结果、阶段事件、逐步观测与模型元数据；
- `rollout.npz`：逐步 `qpos`、`qvel` 和控制周期 `dt`。

可用 `--output` 指定新目录，例如：

```bash
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_two_finger_adaptive.py \
  --output local/outputs/potato/two_finger_adaptive/my_first_run
```

指定目录必须不存在；再次运行时使用新的目录名。循环模式只保存那一次仿真，
不会为每次重播累加记录。Viewer 仍打开时尚未写出报告。

`fingertip_tactile_n` 中两个数依次对应食指、中指，单位 N；每个数是该指末节外壳与
传感垫接触网格的法向载荷汇总。它是仿真代理，不是真实指甲传感器或电流。
独立的 `sensor_pad_loads_n` 可能为零，即使外壳接触使总载荷非零。

## 常见问题和适用范围

- 提示 `Missing Wuji Hand 2 model`：按上述二代模型教程恢复固定版本资源。
- 提示初始化录制文件不存在：恢复上述 NPZ 文件，只有手模型不足以运行此任务。
- 提示输出目录已存在：去掉 `--output` 使用时间戳目录，或换一个新目录。
- 单次窗口停住：检查是否已到 `HOLD`；反复观察请使用 `--loop`。
- 两指同时离开物体：这是换落点阶段，此时物体由桌面支撑。

当前只验证了固定标称土豆，尚未验证苹果、形状泛化或真机；PIP/DIP 连续明显展开仍未完成。
开发接口、验证数据和限制详见[二指开发文档](../docs/agent/simulation/evolution/two-finger-adaptive-regrasp.md)。
