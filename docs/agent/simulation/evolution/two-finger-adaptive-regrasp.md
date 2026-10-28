# 二指自适应倒手

更新于 2026-09-22。独立实验入口为 `twin_sim.two_finger_adaptive.AdaptiveTwoFingerWuji2`，
运行脚本为 `scripts/simulation/run_two_finger_adaptive.py`。原三指控制器与运行入口保留。
环境准备、操作步骤与常见问题见[二指操作教程](../../../../tutorials/two_finger_adaptive_regrasp.md)。

## 控制与观测

工作指为食指、中指；拇指、无名指和小指保持避让目标。无名指使用
MCP flex/abd、PIP、DIP = 10°/0°/65°/35°，保留实体碰撞网格。
初始化复用三指版的悬空几何求解，再在物理积分前收起无名指并移除其在线求解器。
三阶段状态机、有界 IK 和接触反馈复用现有实现；没有修改共享父类，也没有加载 RL 策略。

`fingertip_tactile_n` 为长度 2 的法向载荷数组，顺序为食指、中指；
`fingertip_position_world` 为 `(2, 3)`。关节观测仍包含完整机械臂与手，
桌面高度、腕部位姿和后退方向接口沿用原版，不暴露土豆高度。
触觉仍是末节外壳与传感垫网格接触的仿真代理，未对接真实指甲传感器或电流。

两指各自调节载荷，均建立接触后才开始退腕。支撑阶段腕部后退目标为 5 mm，
换落点目标为 10 mm；三段模式分段执行同一个退腕目标。
换落点时两指同时抬起，期间由桌面支撑物体。

新增无名指接触监测并纳入父类辅助指碰撞故障条件；记录物体相对初始化姿态的最大旋转角。
旋转角目前是诊断指标和标称测试断言，不是在线故障阈值。

## 运行

从 `cooking_proj` 根目录运行：

```bash
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_two_finger_adaptive.py
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_two_finger_adaptive.py --retreat-repeats 3
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_two_finger_adaptive.py --view --loop --retreat-repeats 3
```

Viewer 空格暂停/继续，关闭窗口退出。`--loop` 先计算一次成功的物理仿真，
反复播放该轨迹，每轮末尾停留约一秒；不是连续多轮倒手控制。
报告与轨迹保存至 `local/outputs/potato/two_finger_adaptive/<timestamp>/`；
Viewer 关闭后写入文件，指定输出目录必须不存在。

## 首次结果与限制

固定标称土豆单轮：`HOLD / succeeded`，最大物体漂移 1.989 mm，最大旋转 0.371°。
三段模式：`HOLD / succeeded`，最大物体漂移 3.108 mm，最大旋转 0.786°。
两种模式中无名指、其他辅助指与物体的接触力峰值均为零，手部自碰撞载荷为零。
三段模式食指/中指最终载荷约 1.000/0.646 N，落点误差约 -0.265/0.920 mm。

二指物体漂移高于已有三指结果；尚未验证苹果、形状泛化或真机。
原版尚未完成的 PIP/DIP 连续明显展开要求也没有在本版解决。
专用回归覆盖一段/三段模式、两路观测、辅助指目标保持、物体漂移/旋转、重置和缺失一路接触反馈。
二指专用测试与原单手、Wuji2 回归合计 `10 passed in 85.03 s`。
运行证据见[二指开发记录](../chronicles/2026-09-21-two-finger-adaptive-regrasp.md)。

## 维护与验证

实现、入口和测试分别位于 `two_finger_adaptive.py`、`run_two_finger_adaptive.py` 和
`tests/simulation/test_two_finger_adaptive.py`；二指调整优先落在这些独立文件中。
三指实现和父类保持原行为，已有本地报告与轨迹保留。

```bash
OMP_NUM_THREADS=1 .venv/bin/python -m pytest \
  tests/simulation/test_two_finger_adaptive.py \
  tests/simulation/test_single_hand_adaptive.py \
  tests/simulation/test_wuji2_regrasp.py -q
```

上述 10 项通过属于 2026-09-21 的实现验证；2026-09-22 仅补齐文档和教程，未重新运行物理回归。
