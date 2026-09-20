# 土豆倒手能力与版本边界

更新于 2026-09-20。原项目的切菜倒手与独立微技能源码已迁入当前工作区，
阶段证据见[改动核查记录](../chronicles/2026-09-20-change-standardization.md)。

## 当前实现

| 能力 | 核心模块与脚本 | 控制与模型边界 |
| --- | --- | --- |
| 一代切菜 V1 | `dynamic_regrasp.py`、`finger_regrasp.py`、`pip_guard.py`；`run_dynamic_regrasp.py` | 左手落稳后右刀跟进；169 维观测、4 维动作；土豆为刚体，不产生切片 |
| 一代独立倒手 | `regrasp_microskill.py`；`run_regrasp_microskill.py` | 无右臂与刀；参考状态机、接触反馈、IK；默认一轮一段退腕 |
| 一代残差 PPO | `regrasp_rl.py`；`train_regrasp_rl.py`、`run_regrasp_rl.py` | 354 维观测、8 维参数动作，连续三次移指；与切菜 V1 权重不兼容 |
| 九段退腕演示 | `show_regrasp_nine.py`、`view_regrasp_nine_3d.py` | 三段退腕后移指，重复三轮；使用一代旧策略，未按新节奏重训 |
| 二代参考倒手 | `wuji2_regrasp.py`；`run_regrasp_microskill.py --hand-model wuji2` | 官方二代模型安装到左臂，默认九段退腕/三次移指；不用一代权重 |
| 二代最小 PPO | `wuji2_minimal_control.py`、`wuji2_minimal_rl.py`；同名脚本 | 固定场景、单次倒手、冻结参考；34 维无触觉观测、3 维手指残差 |

模块在 `packages/cooking_simulation/src/twin_sim/`，脚本在 `scripts/simulation/`。
`potato_env.py`、`potato_contact.py`、`potato_cli.py` 提供场景、接触及原型任务；
稳定的 `twin-sim` 子命令列表未因此增加这些实验脚本。

## 数据流与约束

本地模型、录制首帧 → 场景初始化 → 参考控制/策略残差 → 位置目标 → MuJoCo 积分 → 观测与报告。
正常在线执行不以直接写 `qpos/qvel` 代替动力学；独立状态回放用于展示，不能作为在线控制证据。

参考微技能用理想接触载荷建立支撑，固定腕部朝向并同步移动三根主指。
独立环境尚未实现中节角度触发，不能把切菜 V1 的角度门控算到它上面。
二代最小 PPO 在线只使用关节反馈与阶段信息；仿真真值用于外部验收，尚无真机后端。

## 资源与验证状态

- 一代机器人资产：`local/assets/robot_assets`、`local/assets/MarvinCCS`；初态录制在 `local/data/recordings/`。
- 二代官方资产：`local/assets/wuji-description`；身份见[二代模型](wuji2-simulation.md)。
- 二代最小策略包：`local/outputs/potato/wuji2_minimal_rl/`，本机有策略、冻结参考、清单和评估报告。
- 一代 `dynamic_regrasp_angle_gate/policy.zip`、`regrasp_rl_v1/policy.zip` 及 `regrasp_nine/seed_100.json` 本机缺失，旧结果只按迁入证据引用。
- 原交接引用 `4497280`、`4b1928e` 均不是当前可解析 Git 对象；核查基线为 `d7e86bb` 加工作区改动。

自动回归可验证当前源码，不会补齐历史策略或证明真机迁移。本次未重做历史训练、GUI 或硬件验收。
原切菜指标见[归档 V1](../chronicles/2026-09-18-potato-regrasp-v1.md)及[证据摘要](../evidence/potato-regrasp-v1.json)。

## 详细现状与后续工作

- [参考微技能](regrasp-microskill.md)、[一代 PPO](regrasp-rl.md)、[九段退腕](regrasp-nine-demo.md)。
- [二代挂载和接触控制](wuji2-regrasp.md)、[二代最小 RL](wuji2-minimal-rl.md)。
- [微技能设计](../../../design/regrasp-microskill-env-design.md)与[长期提议](../../../design/potato-regrasp-rl-sim2real-next.md)保存目标，不作为已实现清单。

近期缺口为传感垫主导接触、安装/关节映射标定、可靠反馈与停止协议、更多形状和扰动验证，
以及对照证明策略收益。单手离线轨迹播放已有实验记录，联合闭环倒手仍未验收。
