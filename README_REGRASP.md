# 土豆倒手开发入口

更新于 2026-09-20。功能现状统一维护在 `docs/agent/simulation/evolution/`，本页只提供导航。

- [能力与版本边界](docs/agent/simulation/evolution/potato-regrasp.md)：切菜 V1、独立微技能、一代 PPO 与二代链路的区别。
- [二代参考倒手](docs/agent/simulation/evolution/wuji2-regrasp.md)与[二代最小 PPO](docs/agent/simulation/evolution/wuji2-minimal-rl.md)。
- [最近改动核查与标准化记录](docs/agent/simulation/chronicles/2026-09-20-change-standardization.md)：日期依据、改动清单、验证及资源缺口。
- [独立倒手教程](tutorials/regrasp_microskill.md)、[二代仿真](tutorials/wuji2_simulation.md)、[二代训练与回放](tutorials/wuji2_minimal_rl.md)。
- [二代真机工具现状](docs/agent/real_robot/evolution/wuji2-hand-tools.md)：已有单手实验记录与未完成的闭环迁移边界。

一代策略与九次演示数据尚未在本机恢复；二代最小 RL 策略包保存在忽略的 `local/` 中。
单手轨迹播放不等于机械臂与手联合倒手完成 sim2real。
