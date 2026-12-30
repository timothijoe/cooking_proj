# 能力与验收边界

最新接触估计实验见 [43 号空载标定与误差训练](design/proprioceptive-calibration43.md)，整体严格通过数尚未改善。双手调速基线为 [35a](agent/cutting/chronicles/2026-12-24-coordination.md)。按目标选择 [26 号精度、33 号退腕或 34 号速度对照](agent/cutting/evolution/README.md)。默认双臂实验仍为 M6-S，`--guard-guided` 自动选用 750 双臂。

| 任务 | 模块和选项 | 证据 | 限制与详情 |
|---|---|---|---|
| Wuji 2 右手遥操作仿真 | [平移与定点旋转](agent/simulation/evolution/wuji2-teleop.md) | [三组运动学对照与复算](agent/simulation/chronicles/2026-12-30-wuji2-teleop.md) | 合成手柄输入，未验证接触或实机 |
| 海绵压缩与回弹 | `cooking.sponge` | 两种载荷、两档步长，四份轨迹一致 | [首项 Sim2Real 任务](agent/simulation/evolution/sponge.md)，待实物标定 |
| M6Lite750 与 Wuji 2 静态 Real2Sim | [27 关节基准与四路图像](agent/simulation/chronicles/2026-12-30-wuji2-review.md) | [同姿态跨视角复核](agent/simulation/chronicles/2026-12-29-wuji2-pixel.md)和[整臂对照](agent/simulation/chronicles/2026-12-30-wuji2-arm-feedback.md) | 其他手势、基座标定、动态接触待验证 |
| Wuji 2 右手倒手 | `cooking.sponge.omi_cycle` | 悬空抬升约 8 mm，完成两轮对照与十轮失效观察 | [接触支撑与行程边界未通过](agent/simulation/chronicles/2026-12-29-wuji2-handoff.md) |
| 真机与遥操作 | `cooking.real`、`ros2/arm_delta_cmd` | 手柄控制逻辑测试、11 段灵巧手腕指协同记录回放 | [离线复验](../tutorials/omi_offline.md)，未验证真机带刀切割 |
| 单手扶持、退腕、移指 | `cooking` | 测试、无窗口、Viewer 开窗 | [平底土豆，三种高度](agent/simulation/evolution/regrasp.md) |
| 无特权接触输入倒手 | `cooking.proprio_regrasp` | 八组闭环运行、真实载荷独立验收、评估通道篡改复核 | [39 号](design/proprioceptive-regrasp.md)，监督学习负载代理，未重训整套切菜 PPO |
| 无真实接触力反馈的九刀与倒手 | `cooking.proprio_cutting` | 原版配对、基准九刀、五个留出种子、零审计隔离复核 | [40 号](design/proprioceptive-cutting.md)，瞬时载荷和弱接触漏判尚未解决 |
| 三指无触觉接触检测 | `cooking.contact_probe` | 独立运行划分、无土豆对照、逐帧与事件评估 | [36 号旁路检测](agent/simulation/evolution/contact-estimation.md)，理想关节信号，未替代原反馈 |
| MIT_V2 单指位置偏差探触 | `cooking.mit_contact_bench` | 空载标定、探触/解除/空载 18 次仿真、SDK 假设备测试 | [37 号设计](design/mit-v2-contact-probe.md)，固定手腕台架，尚未实机验收 |
| MIT_V2 空载补偿、受阻停止 | `cooking.mit_tracking_bench` | 三指各自的原始终点检查、两种阻挡位置、12 次对照 | [38 号设计](design/mit-v2-tracking.md)，有界积分前馈，未接实机 |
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
| 双手九刀与落片 | `bash cooking/fastcut/swapped.sh` | Isaac 左刀右扶，九片倾倒 | [运动学刀路与动态切片](agent/fastcut/evolution/natural-tilt.md) |
| 原生 16 片 | `cooking.fastcut` | Isaac 原生仿真与 RTX 录像 | [非机器人任务](agent/fastcut/evolution/native.md) |
| 增量更新耗时 | `cooking.fastcut --benchmark` | 70 个事件 | [受控负载](agent/fastcut/evolution/latency.md) |
| 模型与厨具 | 工程外共享库、本地实体包 | 文件哈希、单体、组合仿真 | [型号](agent/assets/evolution/library.md)和[几何](agent/assets/evolution/utensils.md) |
| 备菜台与两代手套外观 | 独立工程 `../prep_station_v1/` | GLB 复建、USD 加载、Blender 重开、转台录像 | [四手模型与版本](agent/assets/evolution/prep-station.md)，固定手势，仅用于外观对照 |
| 回放与版本核对 | `cooking.cutting --replay`、视频目录 | 加载、解码与文件比对 | [记录和展示](agent/replay/evolution/display.md) |

[旧版软材料、斜切、拨片及双臂四目标](experiments.md) 有结果可看，当前分支没有对应的完整业务入口。没有真机 dry-run、只读或实机运动验收。下一步应先验证握持与安装几何，再扩大切割工况。

[模块参数](agent/interfaces/cli.md) · [验证证据](verification.md)
