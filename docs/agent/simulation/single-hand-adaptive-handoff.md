# 单手自适应倒手开发交接

更新于 2026-09-21。本文件给后续接手者使用，记录当前单手倒手入口的可运行事实、接口和未完成工作。
功能级现状见[单手自适应倒手纪传体](evolution/single-hand-adaptive-regrasp.md)，阶段证据见
[单手入口编年记录](chronicles/2026-09-21-single-hand-adaptive-regrasp.md)和
[初始 PIP/DIP 修正记录](chronicles/2026-09-21-single-hand-initial-joint-lead.md)。

## 先运行

从仓库根目录：

```bash
# 一轮单手下降、固定指尖退腕、换落点
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_single_hand_adaptive.py

# Viewer；空格暂停，2 侧视，关闭窗口退出
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_single_hand_adaptive.py --view

# 固定指尖连续观察三段后退，再换落点
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_single_hand_adaptive.py \
  --view --view-steps 4 --retreat-repeats 3

# 循环观察同一轮动作；先计算一次仿真，再反复播放该轨迹
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_single_hand_adaptive.py \
  --view --loop --retreat-repeats 3
```

`--loop` 仅用于 Viewer：每次播放完成后停留约一秒，再回到轨迹起点；空格暂停/继续。
循环播放复用一次成功仿真的记录，报告和轨迹也只保存该次仿真，不代表连续多轮倒手验收。

输出默认写入 `local/outputs/potato/single_hand_adaptive/<timestamp>/`，包括 `report.json` 和
`rollout.npz`。指定的输出目录必须不存在；Viewer 完成后停在最后一帧，关闭窗口才结束进程并写报告。

## 当前代码入口

| 文件 | 作用 | 接手注意 |
| --- | --- | --- |
| `packages/cooking_simulation/src/twin_sim/single_hand_adaptive.py` | 单手 Hand 2 控制器与观测契约 | 继承 `Wuji2RegraspSkill`；只创建左手，不含刀具/右臂 |
| `packages/cooking_simulation/src/twin_sim/regrasp_microskill.py` | 三阶段状态机、接触积分、通用 IK | 默认后退方向 +Y；`retreat_direction()` 是方向钩子 |
| `packages/cooking_simulation/src/twin_sim/wuji2_regrasp.py` | Hand 2 模型、安装变换、触觉代理 | 官方网格和执行器限制保留 |
| `packages/cooking_simulation/src/twin_sim/wuji2_pip_guidance.py` | `MiddleLeadSolver` | 单手复用 PIP–DIP 领先几何约束；不要与双臂专用 Plant 混用 |
| `scripts/simulation/run_single_hand_adaptive.py` | headless/Viewer 包装 | `--retreat-repeats 1|3` |
| `tests/simulation/test_single_hand_adaptive.py` | 单手观测、阶段和初始领先断言 | 当前两项测试 |

## 三阶段状态机

1. `APPROACH` / `ESTABLISH_SUPPORT`：从初始化腕位垂直下降。桌面高度来自
   `MicroSkillConfig.board_height_estimate_m`，默认为 0.230 m，是下降边界，不是土豆高度。
   指尖触觉代理调节目标高度。
2. `SUPPORT_RETREAT`：冻结三枚工作指尖目标，腕部沿 `retreat_direction()` 后退。默认
   世界方向为 `[0, 1, 0]`；`--retreat-repeats 3` 将 2.4 s 支撑时钟分成三段。
3. `RELEASE_MOVE` → `RESEAT` → `SETTLE`：抬指、换落点、重新建立载荷并稳定。落点预检和
   接触/有限值检查仍由父类执行，成功后为 `HOLD`。

`retreat_m=0.010` 是换落点距离。支撑阶段腕部平移使用其中一半；因此单次固定指尖退腕约
5 mm，三段模式报告 `wrist_retreats=3`。不要把换落点距离直接写成固定指尖腕部位移。

## 观测契约

`AdaptiveSingleHandWuji2.observation()` 返回：

```text
joint_position             当前手部关节 qpos
joint_velocity             当前手部关节 qvel
wrist_position_world       left_palm_tcp_site 世界位置
wrist_quaternion_wxyz      同一腕部姿态
fingertip_position_world   食指、中指、无名指指尖位置
fingertip_tactile_n        三枚工作指尖触觉代理，单位 N
table_height_m             桌面高度估计
retreat_direction_world    单位化后退方向
phase                      当前阶段
```

土豆高度不在观测里。当前 `fingertip_tactile_n` 使用每个工作指末节/指甲邻近接触网格的法向力，
因为官方小触觉垫在该网格中不总生成独立接触对；这是仿真代理，不是硬件标定读数。拇指和小指
不参与这组三枚观测。

## 初始几何约束

单手专用初始腕位偏移为 Y 5 mm、Z 31 mm。`MiddleLeadSolver` 的目标是
`DIP_y - PIP_y = +4 mm`，世界前方定义为 -Y。对当前模型，初始化实际测得：

- PIP 比中节指骨几何中心领先约 2.14 mm（三指近似相同）；
- DIP 比远节指骨几何中心领先约 2.0、3.1、2.5 mm（食指、中指、无名指）。

这里的“领先”检查使用对应骨段几何中心，是可重复的代理指标；目前只在初始化断言，
下降、支撑后退和换落点阶段没有持续的 PIP/中节、DIP/远节领先门控。

## 验证结果

已运行：

```text
单轮单手：HOLD / succeeded / completed=1 / wrist_retreats=1
三段退腕：HOLD / succeeded / wrist_retreats=3
单手回归 + 原 Wuji2 回归：7 passed in 91.19 s
```

单轮旧记录的最大漂移约 0.719 mm；采用初始领先修正后重新运行最大漂移约 0.942 mm。
三段后退重新运行最大漂移约 0.858 mm。记录和输出目录中的数值以实际报告为准。

## 未完成事项

- 退腕中 PIP/DIP 还没有按用户目标连续明显打开；当前控制器只复用 PIP–DIP 初始领先约束。
- 当前单手“形状适配”是接触负载调节、目标高度更新和有界 IK，不是学习控制器。
- 触觉仍是官方网格接触代理，未接入真实指甲传感器；固定标称土豆形状尚未做形状泛化验收。
- 当前成功只证明单轮参考动作和三段退腕可运行，不能外推到真机安全或任意土豆形状。

下一步建议先记录每个控制步的三指尖位置、载荷、PIP/DIP 角度和腕部位姿，再设计保持
指尖接触的联合腕指轨迹；验收同时要求指尖漂移、载荷、物体漂移、桌面边界和两个关节的
逐步展开。

## 维护边界

单手改动应优先落在 `single_hand_adaptive.py` 或其专用测试中。修改父类状态机时，必须
重跑单手测试和 `tests/simulation/test_wuji2_regrasp.py`，因为默认 +Y 方向和原三轮倒手
共用 `RegraspMicroSkill`。不要删除 `local/outputs/` 中已有报告、视频或源码快照；它们是
本地证据，不进入 Git。未经明确授权不连接实体机器人、不提交或推送 Git。
