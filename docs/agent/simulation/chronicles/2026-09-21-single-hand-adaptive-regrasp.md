# 2026-09-21：单手自适应倒手入口

## 需求落地

本阶段把范围收窄为单手倒手，明确三段动作：从固定初始化腕位垂直下降并依据食指、
中指、无名指指尖反馈适应土豆；指尖保持、腕部沿默认向后方向慢退；手指换落点时继续
使用指尖反馈适配。观测包含手部关节、腕部位置与角度、三枚指尖位置/触觉、桌面高度和
倒手方向，不暴露土豆高度。

## 实现

新增 `twin_sim.single_hand_adaptive.AdaptiveSingleHandWuji2` 和
`scripts/simulation/run_single_hand_adaptive.py`。控制器复用 Hand 2 左手安装、接触积分、
有界 IK、落点预检和载荷调节；新增单位化后退方向钩子，使支撑退腕和换落点沿同一方向。
`RegraspMicroSkill` 的默认 +Y 行为保持不变。单手默认 `support_repeats=1`、
`retreat_m=10 mm`，不创建右臂、刀具或切菜场景。

为单手观测增加腕部四元数、三枚指尖世界位置、桌面高度和方向。由于官方 Hand 2 小触觉
垫在此网格中不总形成独立接触对，三枚 `fingertip_tactile_n` 使用对应末节/指甲邻近接触
网格的法向力作为仿真代理，并在元数据中明示这一点。

## 验证证据

无窗口运行：

```text
Output: local/outputs/potato/single_hand_adaptive/current_check
phase=HOLD, reason=succeeded, completed=1, wrist_retreats=1
time=9.84 s, first_support=7.38 s, max_drift=0.719 mm
final tactile proxy=0.938/1.007/1.073 N
```

`tests/simulation/test_single_hand_adaptive.py` 两项测试通过，覆盖观测字段、阶段顺序、
桌面高度而不暴露土豆高度，以及反向后退方向的运行。完整双臂和无刀入口未在本阶段修改。

## 限制与后续

当前的“自动适配”是指尖接触负载调节、目标高度更新和有界 IK；土豆形状仍是本地固定标称
模型，未做形状随机化验收。触觉值是网格接触代理，不是硬件指甲传感器。下一步可在不改变
观测契约的前提下替换接触控制器或接入真实触觉。
