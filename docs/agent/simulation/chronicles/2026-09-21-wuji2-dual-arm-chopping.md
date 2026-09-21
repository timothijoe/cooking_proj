# 2026-09-21 二代双臂切菜与左手倒手

## 目标与保留

在[二代辅助指姿态修正](2026-09-21-local-reproduction.md)之后，用户要求保留二代现有进展，
另外复现一代“右臂持刀、左手倒手”的协同动作。
修改前将二代参考/最小 RL 源码、入口、测试和说明保存到
`local/outputs/checkpoints/wuji2_regrasp_20260921_before_dual_arm.tar.gz`。
原无刀入口、姿态参数、历史视频和 PPO 权重保留；新增独立模块、脚本与输出目录。
基线为 `4d6a275` 加未提交工作区，没有提交或 push。

## 实现结果

新增 `wuji2_chopping.py`、`run_wuji2_chopping.py`，Shell 包装新增 `wuji2-chop` 模式。
通过场景构建及物理子步观察钩子复用左手参考，恢复原右臂模型、驱动器、传感器与
结构碰撞排除，形成 34 驱动器场景。默认无刀类仍保持 27 驱动器及原行为。

采用三轮、每轮三次 24 mm 下刀/抬刀。刀与左手支撑退腕共享原时钟，避免额外停顿
改变原接触动力学；三指腾空及落指时刀固定，落稳并验证载荷/速度后再跟进。
增加刀路 IK/间隙预检、实际每子步间隙/接触检查、支撑丢失与跟刀等待超时停止。
最终继续保持两秒，仍使用原 5 mm 位移、3 mm 落点验收门槛。

## 验证证据

`local/outputs/potato/wuji2_chopping/demo_v1/` 中保存 `report.json`、
`rollout.npz`、`demo.mp4` 与 `preview.png`。实际 headless 动力学结果：

| 指标 | 结果 |
| --- | ---: |
| success / fault | `true` / 空 |
| 下刀往返 / 左手移指 / 退腕段 / 跟刀 | 9 / 3 / 9 / 3 |
| 最终仿真时钟（包含初始化 0.5 s） | 24.34 s |
| 全程最大土豆位移 | 4.135 mm |
| 最终相对落点最大误差（保持后） | 0.460 mm |
| 三轮落点检查中的最大误差 | 1.792 mm |
| 刀手最小 Y 分离间隙 | 10.107 mm |
| 刀食物最小 Z 分离间隙 | 7.392 mm |
| 刀具接触 / 手自接触 / 辅助指碰土豆 | 0 / 0 / 0 N |

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OMP_NUM_THREADS=1 .venv/bin/python -m pytest \
  tests/simulation/test_wuji2_chopping.py tests/simulation/test_wuji2_regrasp.py \
  tests/simulation/test_wuji2_minimal_rl.py -q
```

20 passed（119.08 s）。新增四项覆盖完整动力学、移指期间刀目标不变、跟刀时序、
实际刀具位移、刀路预检原子性及穿透拒绝、缺支撑时等待超时和运动中停止；
另复验原二代四种形状倒手及最小 RL 参考/策略包链路。
视频预览已检查两臂、刀具与二代手的可见性。

## 限制与后续影响

这是新二代参考控制下的任务级动作复现，不是同一份一代 PPO 权重的复现。
一代角度门控未迁移，二代仍使用原参考阶段时钟。刚体土豆不产生切片，刀具留有间隙，
不能称为刀具真实接触切割或力控。末节壳体继续参与手部支撑，末态三块主指传感垫
载荷为零，不应称为纯触觉垫闭环。右臂执行器可达力矩上限，尚无硬件适用性证明。
新双臂任务仅完成标称形状验证，未声称广泛形状/扰动泛化；没有连接真机。

最新功能说明见[二代双臂纪传体](../evolution/wuji2-chopping.md)，
操作见[教程](../../../../tutorials/wuji2_chopping.md)。

交付检查：视频为 H.264、960×720、25 fps、23.84 s；新双臂 Viewer 已实际打开，
窗口标题 `Wuji2 dual-arm chopping + left-hand regrasp`，原一代与二代无刀窗口保留。
这证明新 GUI 入口启动，不代替用户人工验收。检查本轮改动涉及的 125 个 Markdown
本地链接，无失效；Shell 语法与 `git diff --check` 通过。快照及生成视频均被 Git 忽略。
