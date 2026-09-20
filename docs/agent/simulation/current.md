# 仿真当前状态

更新于 2026-09-20，基于 `d7e86bb` 与未提交工作区。

稳定入口为 `.venv/bin/twin-sim`，保留独立手部、关节/笛卡尔运动、切菜、抓放、双臂护手切菜、
录制联动和回放。详见[运行时](evolution/mujoco-runtime.md)、[护手切菜](evolution/guarded-chopping.md)
和[Wuji 仿真](evolution/wuji-hand-simulation.md)。

新增实验能力为[土豆倒手](evolution/potato-regrasp.md)、[二代官方模型](evolution/wuji2-simulation.md)、
[二代参考倒手](evolution/wuji2-regrasp.md)和[二代最小 PPO](evolution/wuji2-minimal-rl.md)。
参考倒手支持连续三轮；二代 PPO 当前只做固定场景单次倒手，不能混用一代策略。

二代策略包及 8,192 步训练的评估报告在本机存在；一代历史策略和九段演示数据尚缺。
本次离线验证、历史测试记录及资源缺口见[核查记录](chronicles/2026-09-20-change-standardization.md)。
旧迁移阶段的 458 passed、6 skipped、4 xfailed 属于当时记录，不是新增功能的全量验收。

尚未完成广泛形状/扰动泛化、实机标定及机械臂与手的闭环倒手迁移。
仿真测试不等于 GUI 人工验收或真机安全证明；操作入口见[教程](../../../tutorials/README.md)。
