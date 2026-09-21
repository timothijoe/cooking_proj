# 单手自适应倒手

更新于 2026-09-21。入口为 `twin_sim.single_hand_adaptive.AdaptiveSingleHandWuji2`，
脚本为 `scripts/simulation/run_single_hand_adaptive.py`。它只包含左手，不加载右臂和刀具。

## 三个阶段

1. `APPROACH` / `ESTABLISH_SUPPORT`：从初始化腕位垂直下降。指尖目标的 Z 坐标和腕部
   下降由接触反馈调节，桌面高度 `board_height_estimate_m` 是下降边界；土豆高度不进入观测。
2. `SUPPORT_RETREAT`：冻结三枚工作指尖的目标位置，腕部沿 `retreat_direction_world`
   缓慢后退。默认方向是世界 +Y，默认换落点距离 10 mm，固定指尖阶段使用其中一半的腕部移动。
3. `RELEASE_MOVE` / `RESEAT` / `SETTLE`：手指抬起并沿同一方向换落点，继续调用指尖接触反馈、
   目标高度调节和有界 IK；稳定后进入 `HOLD`。

## 观测接口

`observation()` 返回：

- `joint_position`、`joint_velocity`：当前手部关节；
- `wrist_position_world`、`wrist_quaternion_wxyz`：初始化腕部位姿和运行时位姿；
- `fingertip_position_world`、`fingertip_tactile_n`：食指、中指、无名指指尖位置与触觉代理；
- `table_height_m`：桌面高度估计；
- `retreat_direction_world`：单位化的默认向后方向；
- `phase`：当前阶段。

Hand 2 官方网格的独立小触觉垫在当前场景不总是生成接触对，`fingertip_tactile_n` 使用每个
工作指尖的末节/指甲邻近接触网格作为仿真触觉代理；它不是硬件标定读数。拇指和小指不参与
这组观测，也不承担土豆支撑。

初始化使用单手专用腕位偏移 Y 5 mm、Z 31 mm 和 PIP–DIP 前后差 4 mm 的指尖 IK。
按世界 -Y 为前方，三主指 PIP 比中节几何中心领先约 2.14 mm，DIP 比远节几何中心
领先约 2.0/3.1/2.5 mm。此处只保证初始化的几何中心关系；后续下降与倒手期间
尚未加入两处领先关系的持续门控。

## 运行与验证

```bash
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_single_hand_adaptive.py
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_single_hand_adaptive.py --view

# 三段指尖保持、腕部后退，再换落点
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_single_hand_adaptive.py --view --retreat-repeats 3
```

输出写入 `local/outputs/potato/single_hand_adaptive/`，包含 `report.json` 和 `rollout.npz`。
最新一次 `current_check` 完成一轮：`HOLD`、`completed=1`、退腕段 1 次、最大土豆漂移
0.719 mm；这属于修正前的运行记录。修正后单轮完成、最大漂移约 0.942 mm，三段
退腕模式完成、最大漂移约 0.858 mm；两项单手回归测试通过。

这是固定标称土豆形状的参考控制器，仍未连接真实触觉、未做形状泛化和真机验证。三阶段的
形状适配目前是接触负载调节加有界 IK，不是学习策略。
