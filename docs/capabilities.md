# 能力清单

## 仿真

- 单关节与 Cartesian IK 运动；
- Xbox Cartesian 位置和腕部姿态遥操作；
- 单刀、巡线五刀、抓取放置和双臂护手切菜；
- 真实 Wuji 录制驱动的同步切菜；
- NPZ 状态录制、独立倍速回放、轨迹和接触力日志。
- 独立 TLMPM 软食物切割、持久分离和刀面推动；尚未接入双臂倒手，见[物理切割](agent/simulation/evolution/physical-cutting.md)。
- Isaac 发行版最小 Kit＋原生 PhysX 的 Tianji 双臂/Wuji2 九刀、三次倒手和跟刀参考流程；仍为刚体食物，见[Isaac 双臂切菜](agent/simulation/evolution/isaac-wuji2-chopping.md)。
- 一代刚体土豆切菜参考演示、两代三轮独立倒手和二代单次 PPO 回放；
  当前能力与策略边界见[土豆倒手](agent/simulation/evolution/potato-regrasp.md)。

## Wuji Hand

- 左右手 20 关节 MuJoCo 模型与角度条控制；
- MCAP/NPZ 读取、右手套到左手重定向、桌面后退和循环回放；
- 姿态保存、动作录制、单帧发送、轨迹播放、复位、半握拳和小幅关节测试。

## Tianji

- 位置、关节阻抗、Cartesian 阻抗、MOVLA 和采样 IK 实验；
- 双臂以及双臂加手的批量流式发送与回放；
- 反馈诊断、轨迹平移、键盘点动和两种 Xbox 遥操作。

## 成熟度

- 完整机器人真实切割：未完成。九刀动作流程通过与独立材料分离原型通过，尚未构成同一个切割倒手任务；见[阶段检查点](agent/simulation/chronicles/2026-10-29-cutting-checkpoint.md)。
- 仿真 CLI 和离线数据处理：已实现，可自动测试。
- Wuji/Tianji 真机脚本：已迁移，仍需逐台设备复验。
- 新增的角度条、批量发送与仿真风格遥操作：实验中。
- ROS 2：本阶段未迁移。
- 一代切土豆参考动作完成但稳定性未过线，历史 PPO 权重缺失；二代三轮参考倒手已验证，
  新增独立双臂九刀/三次倒手参考演示，土豆仍为刚体。最新证据见[仿真当前状态](agent/simulation/current.md)。
