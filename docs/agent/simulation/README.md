# 仿真文档

先读[章程](charter.md)与[当前状态](current.md)，再读具体功能；运行步骤见[教程](../../../tutorials/README.md)。

## 纪传体：当前功能现状

- [MuJoCo 运行时](evolution/mujoco-runtime.md)、[护手切菜](evolution/guarded-chopping.md)、[Wuji 仿真](evolution/wuji-hand-simulation.md)。
- [土豆倒手能力与版本边界](evolution/potato-regrasp.md)。
- [独立参考微技能](evolution/regrasp-microskill.md)、[一代 PPO](evolution/regrasp-rl.md)、[九段退腕](evolution/regrasp-nine-demo.md)。
- [二代模型](evolution/wuji2-simulation.md)、[二代参考倒手](evolution/wuji2-regrasp.md)、[二代最小 PPO](evolution/wuji2-minimal-rl.md)。
- [二代双臂切菜与左手倒手](evolution/wuji2-chopping.md)，独立于原无刀入口。
- [可分离食物的物理切割](evolution/physical-cutting.md)，含独立导向刀和 Tianji＋Wuji2 双向耦合切片。
- [Isaac Sim / PhysX 软体接触实跑](chronicles/2026-10-28-isaac-physx-probe.md)，独立候选评估，含失败记录。
- [Isaac / PhysX Tianji＋Wuji2 切菜与倒手](evolution/isaac-wuji2-chopping.md)，真实机器人模型的原生刚体参考流程。
- [单手自适应倒手](evolution/single-hand-adaptive-regrasp.md)，只使用左手和三枚工作指尖观测。
- [二指自适应倒手](evolution/two-finger-adaptive-regrasp.md)，独立的食指、中指版本，保留原三指入口。
- [单手自适应倒手开发交接](single-hand-adaptive-handoff.md)，供后续继续实现和验证。

## 编年体：阶段与证据

- [2026-10-29 Tianji＋Wuji2 真正切片初版](chronicles/2026-10-29-robot-physical-slicing.md)。
- [2026-10-29 机器人流程检查点：真实切割目标未完成](chronicles/2026-10-29-cutting-checkpoint.md)。
- [2026-07-08 双臂切菜](chronicles/2026-07-08-dual-arm-chopping.md)。
- [2026-09-18 原项目切菜 V1](chronicles/2026-09-18-potato-regrasp-v1.md)。
- [2026-09-19 倒手迁入与二代仿真链路](chronicles/2026-09-19-regrasp-and-wuji2.md)。
- [2026-09-20 最近改动核查与文档标准化](chronicles/2026-09-20-change-standardization.md)。
- [2026-09-21 本机环境复现、Viewer 与二代辅助指姿态修正](chronicles/2026-09-21-local-reproduction.md)。
- [2026-09-21 二代双臂切菜复现](chronicles/2026-09-21-wuji2-dual-arm-chopping.md)。
- [2026-09-21 PIP 领先姿态与移指几何门控](chronicles/2026-09-21-wuji2-pip-guidance.md)。
- [2026-09-21 退腕阶段手指渐进展开需求](chronicles/2026-09-21-wuji2-finger-extension-requirement.md)。
- [2026-09-21 渐进展开进展、可视化与轨迹勘误](chronicles/2026-09-21-wuji2-extension-progress.md)。
- [2026-09-21 单手自适应倒手入口](chronicles/2026-09-21-single-hand-adaptive-regrasp.md)。
- [2026-09-21 单手初始 PIP/DIP 领先修正](chronicles/2026-09-21-single-hand-initial-joint-lead.md)。

## 约束与设计

- [本地大资源决定](decisions/001-local-assets.md)、[仿真接口](../interfaces/simulation.md)。
- [微技能设计](../../design/regrasp-microskill-env-design.md)、[长期 sim2real 提议](../../design/potato-regrasp-rl-sim2real-next.md)。

领域根目录的旧功能文档仅保留跳转入口；详细现状以 `evolution/` 为准。
