# 仿真当前状态

更新于 2026-10-29，基于 `b98309e` 与本阶段工作区。

已新增 **Tianji＋Wuji2 真正切片初版**：MuJoCo 推进完整机器人，TLMPM 推进软食材，
材料接触反作用返回真实关节动力学。两刀切成三个机械连接体，退刀后保持分离，并可由刀面推开。
独立重评记录到约 11.6 mm 相对切片运动；实际半切接触对照仍保持一个连接体。
这是合成软食材上的平行直切实验，完整九刀、三轮倒手与真实土豆力学标定仍未完成。
当前断开主要由刀刃扫过的几何历史决定，接触功仅调节前沿阻力；临界断裂能与新切面生成尚未严格闭环。
不能保证任意切点/轨迹都能切开，数值验收通过也不代表真实食材动力学已经准确。
实现和入口见[物理切割](evolution/physical-cutting.md)，证据见
[2026-10-29 切片记录](chronicles/2026-10-29-robot-physical-slicing.md)。
原生 PhysX 的九刀参考流程继续保留；其刀食物间隙约 7.033 mm、刀接触力为 0，仍不能算实际切割。
此前缺口与提交检查点保留在[阶段记录](chronicles/2026-10-29-cutting-checkpoint.md)。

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
2026-10-28 新增独立[物理切割](evolution/physical-cutting.md)：TLMPM 材料、动态导向刀、
持久切口、材料反力和切后刀面推动。默认合成土豆两刀切成三块的独立验收通过；
该任务尚未与现有双臂/手的倒手流程联动，原刚体浅下刀演示继续保留。
2026-10-29 的 `run_robot_slicing.py` 已把 Tianji＋Wuji2 与 TLMPM 做双向接触耦合，
先完成两刀切片与刀面推动，尚未实现切后主体上的连续倒手。
同日另完成 [Isaac/PhysX 接触探针](chronicles/2026-10-28-isaac-physx-probe.md)：
最小 Kit 无窗口 GPU FEM 的刚体代理按压/释放已实跑；刀形浅压保持连接，深压出现单元翻转。
该结果不包含真实机器人、断裂或 RTX 渲染验证，没有切换项目主后端。
随后已新增 [Tianji＋Wuji2 原生 PhysX 参考流程](evolution/isaac-wuji2-chopping.md)：
34 个受控关节、原生接触反馈、九次浅下刀、三次倒手和跟刀已实际完成。
运行物理只由 PhysX 推进，MuJoCo 用于规划模型 FK/IK 与离线显示；食物仍为刚体。
新增独立[二指自适应倒手](evolution/two-finger-adaptive-regrasp.md)：食指、中指工作，
无名指避让；一段/三段模式成功，最大物体漂移分别 1.989/3.108 mm。
二指专用与原单手、Wuji2 回归合计 10 项通过；原三指版本保留，尚未验证苹果或真机。
此前 Viewer 曾打开供观察，不能据此认定全部交互工况验收或真机安全；
直接启动见[本机 Demo 教程](../../../tutorials/potato_demo_local.md)。
