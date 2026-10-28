# Tianji Cooking

Wuji 二代手模型已下载，独立仿真运行方法见 [Wuji Hand 2 仿真](tutorials/wuji2_simulation.md)。

轻量化的 Tianji 双臂与 Wuji Hand 烹饪机器人工作区。

当前阶段：Isaac / PhysX 中的双臂和 Wuji2 动作、支撑与倒手流程已跑通，**完整机器人演示仍未
真正切开土豆**。独立 TLMPM 材料切割与机器人尚未闭环集成；阶段成果和缺口见
[2026-10-29 检查点](docs/agent/simulation/chronicles/2026-10-29-cutting-checkpoint.md)。

当前整理三条能力线：

- 双臂、灵巧手与切菜任务的 MuJoCo 仿真；
- Wuji Hand 数据处理、仿真、遥操作与真机工具；
- Tianji 双臂轨迹、诊断、遥操作与真机实验。

ROS 2 暂不包含在本阶段。模型、厂商 SDK、录制数据和运行输出统一放在被 Git
忽略的 `local/`；仓库只保存代码、配置模板和资源清单。

土豆倒手当前进展、训练结果、九次动作三维回放与后续开发，见
[倒手项目 README](README_REGRASP.md)。

## 快速开始

```bash
./scripts/setup/create_env.sh
.venv/bin/twin-sim --help
.venv/bin/tianji-robot --help
```

真机工具使用独立环境：

```bash
./scripts/setup/create_hardware_env.sh
```

规范真机入口要求默认不运动。新增二代实验脚本尚未统一采用 `--execute`，直接运行部分脚本
会使能或发送目标；先读[二代手教程](tutorials/hardware/wuji2_hand.md)，并在设备旁完成急停、空间和反馈检查。

实际操作从[使用教程](tutorials/README.md)开始。Agent 和维护者查阅
[开发知识库](docs/agent/README.md)；项目总览另见[能力清单](docs/capabilities.md)和
[安全边界](docs/safety.md)。

土豆切菜复现见[操作教程](tutorials/potato_tactile.md)，独立倒手见[微技能教程](tutorials/regrasp_microskill.md)。
本机已配置的一代切菜参考演示与二代倒手启动方式见[本机 Demo 教程](tutorials/potato_demo_local.md)。
二代新增“右臂持刀、左手倒手”的独立演示见[双臂教程](tutorials/wuji2_chopping.md)，原无刀倒手保留。
此前 MuJoCo 本机复现、二代手形修正与验证见[2026-09-21 记录](docs/agent/simulation/chronicles/2026-09-21-local-reproduction.md)，
功能现状从[仿真当前状态](docs/agent/simulation/current.md)进入。
独立的食指、中指倒手与循环播放见[二指倒手教程](tutorials/two_finger_adaptive_regrasp.md)。
可分离食物的材料切割、刀具反力和切后推动见[物理切割教程](tutorials/physical_cutting.md)；
当前为独立导向刀任务，尚未与双臂倒手联动。
Tianji 双臂＋Wuji2 的原生 PhysX 九刀/三次倒手参考流程见
[Isaac 切菜教程](tutorials/isaac_wuji2_chopping.md)；此入口保留刚体食物，不产生切片。

希望在其他项目复用同一套整理方法时，复制
[通用项目文档整理 Prompt](PROMPTS/documentation_organizer.md)并填写开头的项目参数。
