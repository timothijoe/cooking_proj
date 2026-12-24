# 能力与验收边界

最新学习实验为 [35a](agent/cutting/chronicles/2026-12-24-coordination.md)。按目标选择 [26 号精度、33 号退腕或 34 号速度对照](agent/cutting/evolution/README.md)。默认双臂实验仍为 M6-S，`--guard-guided` 自动选用 750 双臂。

| 任务 | 模块和选项 | 证据 | 限制与详情 |
|---|---|---|---|
| 单手扶持、退腕、移指 | `cooking` | 测试、无窗口、Viewer 开窗 | [平底土豆，三种高度](agent/simulation/evolution/regrasp.md) |
| 右臂停放对照 | `cooking --dual` | 无窗口 | [同一单手控制](agent/simulation/evolution/kinematics.md) |
| 默认双臂切割 | `cooking.cutting` | 无窗口、录像 | [右臂直接装简化刀](agent/cutting/evolution/dual.md) |
| 750 两代手九刀 | `cooking.cutting --m6lite750` | 测试、完整复算、录像播放 | [固定握持、合成阻力](agent/cutting/evolution/mixed-hands.md) |
| 750 左手定距 | `cooking.cutting --guard-guided` | 九刀、固定全景 | [三次退腕后移指、护指器接触与误差](agent/cutting/evolution/guard-guided.md) |
| 23 号刀面接触回放 | `cooking.cutting --replay DIR --contact-view` | 九刀三视角同步、逐帧几何复查 | [金圈的含义与受力统计](agent/replay/evolution/display.md) |
| 24 号组内连续跟刀 | `cooking.cutting --continuous --contact-view` | 九刀、三视角、刃口轨迹复查 | [换指前仍需让位](agent/cutting/chronicles/2026-12-24-continuous.md) |
| 切片模仿学习与强化学习 | `cooking.learning` | 专家复算、九刀复测 | [部分控制量，同一仿真场景](agent/cutting/evolution/learning.md) |
| 26 号定节拍切片 | `cooking.learning --policy manifests/cadence26.json` | 复算九刀、检查八个间隔 | [完整周期与落指补偿](agent/cutting/chronicles/2026-12-24-cadence.md) |
| 27 号提速 | `cooking.retime` | 独立复算、轨迹对照 | [精度与速度取舍](agent/cutting/chronicles/2026-12-24-retime.md) |
| 28 号提刀与退腕重叠 | `cooking.ppo`、`cooking.coupled` | 固定种子复算、10 个新种子 | [仅两次新抽样完成九刀](agent/cutting/chronicles/2026-12-24-residual-ppo.md) |
| 29 号落指调力与判断 | `cooking.touch` | 固定种子与 10 个额外种子 | [支撑恢复更快，九刀完成率未提高](agent/cutting/chronicles/2026-12-24-learned-touch.md) |
| 30 号提速 | `cooking.touch --timing manifests/tempo30.json` 加已有模型 | 固定种子复算与 10 次额外评估 | [速度和精度取舍](agent/cutting/chronicles/2026-12-24-fast-lift.md) |
| 31 号左手换指 | `cooking.touch --finger-transfer manifests/hand31.json` 配合 30 号参数 | 首次移指惯量对照、九刀复测 | [未标定真机](agent/cutting/chronicles/2026-12-24-finger-transfer.md) |
| 33 号带压退腕 | `cooking.touch` 配合 `--loaded-retreat-ms 360 --follow-limit-mm-s 18.5` | 九刀轨迹、同步对照和额外十个种子 | [33 号阶段总结](agent/cutting/chronicles/2026-12-24-version-33.md)，复测五次完成九刀 |
| 34 号刀具提速 | `cooking.touch` 配合 tempo34.json 与 33 号左手参数 | 复算轨迹、十个底层种子 | [固定样本每刀 1.86 秒](agent/cutting/chronicles/2026-12-24-faster-knife.md)，额外复测九次完成 |
| 35 与 35a 逐刀调速 | `cooking.coordination` | 五轮训练、最大概率动作与两种抽样复测 | [末轮策略](agent/cutting/chronicles/2026-12-24-coordination.md)在十个底层种子中六次完成，均未通过节拍筛选 |
| 预摆 1–16 片 | `cooking.cutting --batch 16` | 测试、无窗口、录像 | [夹具和示意刀](agent/cutting/evolution/topology.md) |
| 原生 16 片 | `cooking.fastcut` | Isaac 原生仿真与 RTX 录像 | [非机器人任务](agent/fastcut/evolution/native.md) |
| 增量更新耗时 | `cooking.fastcut --benchmark` | 70 个事件 | [受控负载](agent/fastcut/evolution/latency.md) |
| 模型与厨具 | 工程外共享库、本地实体包 | 文件哈希、单体、组合仿真 | [型号](agent/assets/evolution/library.md)和[几何](agent/assets/evolution/utensils.md) |
| 回放与版本核对 | `cooking.cutting --replay`、视频目录 | 加载、解码与文件比对 | [记录和展示](agent/replay/evolution/display.md) |

[旧版软材料、斜切、拨片及双臂四目标](experiments.md) 有结果可看，当前分支没有对应的完整业务入口。没有真机 dry-run、只读或实机运动验收。下一步应先验证握持与安装几何，再扩大切割工况。

[模块参数](agent/interfaces/cli.md) · [验证证据](verification.md)
