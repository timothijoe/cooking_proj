# 能力与验收边界

当前快照为 2026-12-24 的 20 号展示版。下面按任务选择入口。`--m6lite750` 是显式装配选项，默认双臂实验仍是 M6-S。

| 任务 | 模块和选项 | 证据 | 限制与详情 |
|---|---|---|---|
| 单手扶持、退腕、移指 | `cooking` | 测试、无窗口、Viewer 开窗 | [平底土豆，三种高度](agent/simulation/evolution/regrasp.md) |
| 右臂停放对照 | `cooking --dual` | 无窗口 | [同一单手控制](agent/simulation/evolution/kinematics.md) |
| 默认双臂切割 | `cooking.cutting` | 无窗口、录像 | [右臂直接装简化刀](agent/cutting/evolution/dual.md) |
| 750 两代手九刀 | `cooking.cutting --m6lite750` | 测试、完整复算、录像播放 | [固定握持、合成阻力](agent/cutting/evolution/mixed-hands.md) |
| 预摆 1–16 片 | `cooking.cutting --batch 16` | 测试、无窗口、录像 | [夹具和示意刀](agent/cutting/evolution/topology.md) |
| 原生 16 片 | `cooking.fastcut` | Isaac 原生仿真与 RTX 录像 | [非机器人任务](agent/fastcut/evolution/native.md) |
| 增量更新耗时 | `cooking.fastcut --benchmark` | 70 个事件 | [受控负载](agent/fastcut/evolution/latency.md) |
| 模型与厨具 | 工程外共享库、本地实体包 | 文件哈希、单体、组合仿真 | [型号](agent/assets/evolution/library.md)和[几何](agent/assets/evolution/utensils.md) |
| 回放与版本核对 | `cooking.cutting --replay`、视频目录 | 加载、解码与文件比对 | [记录和展示](agent/replay/evolution/display.md) |

[旧版软材料、斜切、拨片及双臂四目标](experiments.md) 有结果可看，当前分支没有对应的完整业务入口。没有真机 dry-run、只读或实机运动验收。下一步应先验证握持与安装几何，再扩大切割工况。

[模块参数](agent/interfaces/cli.md) · [验证证据](verification.md)
