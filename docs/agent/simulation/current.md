# 仿真当前状态

更新于 2026-09-21，基于 `4d6a275` 与当前未提交工作区。

稳定入口为 `.venv/bin/twin-sim`，保留独立手部、关节/笛卡尔运动、切菜、抓放、双臂护手切菜、
录制联动和回放。详见[运行时](evolution/mujoco-runtime.md)、[护手切菜](evolution/guarded-chopping.md)
和[Wuji 仿真](evolution/wuji-hand-simulation.md)。

新增实验能力为[土豆倒手](evolution/potato-regrasp.md)、[二代官方模型](evolution/wuji2-simulation.md)、
[二代参考倒手](evolution/wuji2-regrasp.md)和[二代最小 PPO](evolution/wuji2-minimal-rl.md)。
参考倒手支持连续三轮；二代 PPO 当前只做固定场景单次倒手，不能混用一代策略。

二代策略包及 8,192 步训练的评估报告在本机存在；一代历史策略和九段演示数据尚缺。
本机环境、演示视频与本次验证见[复现记录](chronicles/2026-09-21-local-reproduction.md)，
更早资源核查见[整理记录](chronicles/2026-09-20-change-standardization.md)。
一代参考切土豆完成三轮但位移超验收线，缺历史权重，不能称作原 V1 PPO 完整复现。
二代已补齐拇指/小指避让姿态，三轮参考倒手与旧 PPO 兼容回放通过；详见
[二代倒手](evolution/wuji2-regrasp.md)与[最小 PPO](evolution/wuji2-minimal-rl.md)。
原二代无刀场景保持独立；新增[二代双臂切菜](evolution/wuji2-chopping.md)，
默认要求 PIP 初始领先中节末端、实际前后对齐后才移指；原定时版本保留。
最新视频实跑完成九刀、三次倒手与跟刀，最大位移 2.578 mm、最终落点误差 2.247 mm。
固定指尖阶段实际退腕约 5 mm；DIP 仍蜷缩，渐进展开需求未完成。实际轨迹及此前
“10 mm 退腕、DIP 12°”的勘误见[进展记录](chronicles/2026-09-21-wuji2-extension-progress.md)。
22 项回归通过属于此前 PIP 门控阶段，不是当前软展开控制器的回归验收。
新增[单手自适应倒手](evolution/single-hand-adaptive-regrasp.md)：下降、固定指尖退腕、
指尖反馈换落点一轮已跑通，观测契约和两项回归测试通过；当前触觉仍是接触网格代理。
单手初始 PIP/DIP 已按对应指骨中心检查并修正为领先姿态，见[初始姿态记录](chronicles/2026-09-21-single-hand-initial-joint-lead.md)。
此入口为刚体食物上的参考浅下刀动作，不是实际切片或新的切菜 PPO。
旧迁移阶段的 458 passed、6 skipped、4 xfailed 属于当时记录，不是新增功能的全量验收。

尚未完成广泛形状/扰动泛化、实机标定及机械臂与手的闭环倒手迁移。
新增独立[二指自适应倒手](evolution/two-finger-adaptive-regrasp.md)：食指、中指工作，
无名指避让；一段/三段模式成功，最大物体漂移分别 1.989/3.108 mm。
二指专用与原单手、Wuji2 回归合计 10 项通过；原三指版本保留，尚未验证苹果或真机。
Viewer 已打开供用户观察，不能据此认定全部交互工况验收或真机安全；
直接启动见[本机 Demo 教程](../../../tutorials/potato_demo_local.md)。
