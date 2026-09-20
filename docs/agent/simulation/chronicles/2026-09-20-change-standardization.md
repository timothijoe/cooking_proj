# 2026-09-20：最近工作区改动核查与文档标准化

## 目标与范围

按[文档体系设计](../../../design/documentation-system.md)核查 `cooking_proj` 最近改动，
将阶段记录、功能现状、设计提议和操作教程分开，形成可接手维护的 Markdown 文档。

本次“今天”按 Asia/Shanghai 的 **2026-09-20** 理解。整理前未发现该日新提交；
最近提交为 `d7e86bb`（作者时间 2026-09-19 15:55:06 +0800，标题 `ok`）。
现有 71 个改动/未跟踪文件的修改时间均落在 9 月 19 日，因此实际审阅范围是
**相对 `d7e86bb` 的最近未提交工作区**，不是声称所有功能都在 9 月 20 日开发。
文件 mtime 仅支持最近落盘时间，不能证明原创开发时间；一代迁入资料自述日期为 9 月 18 日。

## 改动清单

整理前 Git 状态为 11 个已跟踪文件修改、60 个未跟踪文件；`git diff --stat` 的
69 行新增、7 行删除仅覆盖已跟踪部分，不能代表完整新增工作量。

| 改动 | 主要文件/位置 | 当前结论 |
| --- | --- | --- |
| 单姿态持久化 | `local_angle_bar.py`、`send_pose_to_wuji_hand.py`、对应测试及教程 | 默认保存到 `local/data/recordings/wuji_hand/poses/`，打开保存框前建目录；该默认值尚不跟随 `COOKING_LOCAL_ROOT` |
| 土豆场景与切菜倒手 | `potato_env.py`、`potato_contact.py`、`potato_cli.py`、`dynamic_regrasp.py`、`finger_regrasp.py`、`pip_guard.py` | 一代切菜 V1 源码与测试迁入；历史策略未恢复 |
| 独立微技能与一代 PPO | `regrasp_microskill.py`、`regrasp_rl.py`，运行/训练/九段回放脚本 | 参考控制、354 维观测/8 维动作和九段退腕展示；历史权重与演示记录缺失 |
| 二代模型与挂载 | `wuji2.py`、`wuji2_regrasp.py`、模型和三轮测试、`manifests/local-assets.yaml` | 官方 Beta 1/2 模型、左臂安装和参考倒手；仅仿真安装假设 |
| 二代最小 RL | `wuji2_minimal_control.py`、`wuji2_minimal_rl.py`、同名脚本与测试 | 34 维观测/3 维残差、固定场景单次倒手；本地策略包和报告可核对 |
| 二代硬件/录制回放 | 六个 `scripts/hardware/wuji2_*.py`、`view_wuji2_replay.py` | 单手接入、播放、录制、检查、复位、弯曲保持；本次不做硬件复验 |
| 依赖与文档 | `pyproject.toml`、README、领域文档、教程、证据 JSON | 增加 `potato` 可选依赖；原先存在重复现状和职责混放 |
| 本地产物 | 根目录 `MUJOCO_LOG.TXT`、`pose_recording.png` | 保留原状，未将其当作源码或单凭其存在宣称验收 |

源码模块目录为 `packages/cooking_simulation/src/twin_sim/`；姿态工具在
`packages/wuji_hand/src/`。近期实现阶段另见[9 月 19 日编年](2026-09-19-regrasp-and-wuji2.md)。

## 标准化结果

| 文档职责 | 规范位置与处理 |
| --- | --- |
| 当前摘要与导航 | 更新仿真/真机 `README.md`、`current.md`；根 `README_REGRASP.md` 收敛为入口 |
| 功能级现状 | 在 `evolution/` 维护倒手总览、独立参考、一代 PPO、九段演示、二代最小 RL 和二代硬件工具 |
| 阶段历史 | V1 按原文日期归档到 `chronicles/2026-09-18-potato-regrasp-v1.md` 并加来源说明；新增 9 月 19 日迁入和本次核查记录 |
| 设计提议 | 两篇未全部实现的方案归入 `docs/design/`，明确与实现清单的区别 |
| 人类操作 | 补齐独立倒手、二代训练和真机教程；从最小 RL 教程移出内部契约/测试台账；土豆教程保留有效配方 |
| API/数据约束 | 更新 `interfaces/simulation.md`、`interfaces/wuji-hand.md`，说明脚本入口、数组形状和连接语义 |
| 旧链接 | 六个原领域根目录文档保留跳转，不再维护第二份现状；已有编年不改写 |

本次只修改 Markdown 文档，没有调整控制实现、测试、依赖、资产或历史数据，没有提交或推送。
没有把普通路径调整写成新的架构决定。

## 验证证据

### 本次重新执行的离线回归

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OMP_NUM_THREADS=1 .venv/bin/python -m pytest \
  tests/simulation/test_wuji2_minimal_rl.py tests/simulation/test_wuji2_regrasp.py \
  tests/simulation/test_regrasp_microskill.py tests/simulation/test_wuji2.py \
  tests/simulation/test_regrasp_rl.py tests/simulation/test_local_angle_bar.py \
  tests/repository -q
```

结果：**60 passed，51.41 s**。关闭环境继承的无关 pytest 插件，保留实际 MuJoCo 动力学检查。
不是全仓测试，也未因此宣称所有 GUI 或硬件入口可用。

切菜 V1 另外执行下列未与上组重复的测试：

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OMP_NUM_THREADS=1 .venv/bin/python -m pytest \
  tests/simulation/test_hand_first_knife.py tests/simulation/test_knife_direction.py \
  tests/simulation/test_continuous_knife.py tests/simulation/test_dynamic_regrasp.py -q
```

结果：**12 passed，30.52 s**；两组合计 **72 项通过**。这一组不加载缺失的历史 PPO 权重。

### 文档与改动边界检查

- 本次新增或编辑 37 个 Markdown 文件，其中包括保留兼容路径的跳转页。
- 检查这些文件的 195 个本地 Markdown 链接，目标均存在；不把此检查当成联网核实外部来源。
- `git diff --check` 通过；对新增/编辑文件另行检查行尾空白与代码围栏。
- 整理前已有编年文件逐字节保持不变；整理前所有非 Markdown 改动文件的 SHA-256 保持不变。

### 已有文件核对

`local/outputs/potato/wuji2_minimal_rl/manifest.json` 中 `training_steps=8192`；
`policy.zip`、`reference.npz` 的 SHA-256 均与清单一致。
已有标称参考/PPO 及三个微扰工况报告成功，数值见[二代 RL 纪传体](../evolution/wuji2-minimal-rl.md)。
这是对已保存证据的核对，本次未重新训练、重新生成视频或重跑该历史策略评估。

### 历史记录与证据缺口

- 一代切菜 V1、16,384 步独立 PPO 以及九段演示的数值来自迁入资料；当前不能完整复现其历史策略。
- `4497280`、`4b1928e` 在当前 Git 对象库不可解析，旧文档的 checkout/恢复建议只适用于原项目。
- 二代手接入数值来自原[9 月 19 日编年](../../real_robot/chronicles/2026-09-19-wuji-hand2-commissioning.md)；本次未连接设备。
- 原 458 passed、35 passed 等数字按所属历史阶段保留，不冒充本次结果。

## 限制与后续影响

二代脚本的 `--dry-run` 会连接设备，`--passive` 会使能并发布目标；若干运动脚本尚未满足
真机章程的统一 `--execute` 门槛，微动脚本也无离线帮助模式。本次已明确记入
[二代工具现状](../../real_robot/evolution/wuji2-hand-tools.md)，未以文档整理替代代码修复。

仍需恢复历史资源、核对实机安装与反馈、完善硬件执行协议、验证更多形状和扰动。
单手播放轨迹、仿真测试及策略文件存在都不能证明联合闭环 sim2real 已完成。
后续维护从[仿真当前状态](../current.md)与[真机当前状态](../../real_robot/current.md)进入。
