# 土豆倒手能力与版本边界

更新于 2026-09-21。原项目的切菜倒手与独立微技能源码已迁入当前工作区，
当前执行证据见[本机复现记录](../chronicles/2026-09-21-local-reproduction.md)，
迁入核查见[早期记录](../chronicles/2026-09-20-change-standardization.md)。

## 当前实现

| 能力 | 核心模块与脚本 | 控制与模型边界 |
| --- | --- | --- |
| 一代切菜 V1 | `dynamic_regrasp.py`、`finger_regrasp.py`、`pip_guard.py`；`run_dynamic_regrasp.py` | 左手落稳后右刀跟进；169 维观测、4 维动作；土豆为刚体，不产生切片 |
| 一代独立倒手 | `regrasp_microskill.py`；`run_regrasp_microskill.py` | 无右臂与刀；参考状态机、接触反馈、IK；默认一轮一段退腕 |
| 一代残差 PPO | `regrasp_rl.py`；`train_regrasp_rl.py`、`run_regrasp_rl.py` | 354 维观测、8 维参数动作，连续三次移指；与切菜 V1 权重不兼容 |
| 九段退腕演示 | `show_regrasp_nine.py`、`view_regrasp_nine_3d.py` | 三段退腕后移指，重复三轮；使用一代旧策略，未按新节奏重训 |
| 二代参考倒手 | `wuji2_regrasp.py`；`run_regrasp_microskill.py --hand-model wuji2` | 官方二代模型安装到左臂，默认九段退腕/三次移指；不用一代权重 |
| 二代最小 PPO | `wuji2_minimal_control.py`、`wuji2_minimal_rl.py`；同名脚本 | 固定场景、单次倒手、冻结参考；34 维无触觉观测、3 维手指残差 |
| 二代双臂切菜 | `wuji2_chopping.py`；`run_wuji2_chopping.py` | 独立参考任务，九刀、三次移指、三次跟刀；保留无刀入口，不加载 PPO |

模块在 `packages/cooking_simulation/src/twin_sim/`，脚本在 `scripts/simulation/`。
`potato_env.py`、`potato_contact.py`、`potato_cli.py` 提供场景、接触及原型任务；
稳定的 `twin-sim` 子命令列表未因此增加这些实验脚本。

本机安装入口为 `scripts/setup/create_potato_env.sh`，在项目 `.venv` 中补齐土豆任务、
CPU PyTorch 与视频依赖；不恢复本地模型或缺失权重。
`scripts/simulation/run_potato_demo.sh wuji1|wuji2` 是直接 Python 脚本的包装：
一代运行切菜 V1 配方的零残差参考控制，二代运行无刀三轮参考倒手。
新增 `wuji2-chop` 模式运行[二代双臂切菜](wuji2-chopping.md)，不改变 `wuji2` 的含义。
默认输出 `local/outputs/potato/demos/<model>_<timestamp>_<pid>/`，支持
`COOKING_LOCAL_ROOT` 与显式 `--output`；操作见[本机教程](../../../../tutorials/potato_demo_local.md)。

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
- 当前复现基线为 `4d6a275` 加未提交工作区；旧交接提交身份的核查保留在编年记录中。

本机实测：一代切菜参考完成三轮，但最大位移 8.375 mm 超过 5 mm 门槛，
`is_success=false`，与归档 reference 一致；一代独立三轮倒手位移 4.529 mm。
二代修正后的三轮参考位移 2.158 mm，旧单次 PPO 位移 3.920 mm 且验收成功。
二代拇指/小指默认弯曲避让，旧 PPO 根据冻结参考保留原零位初态，详见相应纪传体。

自动回归不会补齐历史策略或证明真机迁移。本次已导出视频并打开 Viewer 供用户观察，
未重做历史训练、未连接硬件，也未完成全套 GUI 交互验收。
原切菜指标见[归档 V1](../chronicles/2026-09-18-potato-regrasp-v1.md)及[证据摘要](../evidence/potato-regrasp-v1.json)。

## 详细现状与后续工作

- [参考微技能](regrasp-microskill.md)、[一代 PPO](regrasp-rl.md)、[九段退腕](regrasp-nine-demo.md)。
- [二代挂载和接触控制](wuji2-regrasp.md)、[二代最小 RL](wuji2-minimal-rl.md)。
- [微技能设计](../../../design/regrasp-microskill-env-design.md)与[长期提议](../../../design/potato-regrasp-rl-sim2real-next.md)保存目标，不作为已实现清单。

近期缺口为传感垫主导接触、安装/关节映射标定、可靠反馈与停止协议、更多形状和扰动验证，
以及对照证明策略收益。单手离线轨迹播放已有实验记录，联合闭环倒手仍未验收。
