# 双臂切割与工具装配 · 当前摘要

2026-12-30 [Wuji 1 左手持刀参考角](evolution/mixed-hands.md#wuji-1-左手握刀参考角)来自 32 号九刀右手复跑与左手指尖拟合。切片阶段 861 个采样中五指均接触刀柄代理盒。起始 0.19 秒存在食指与刀身模型相交。刀与手掌固定，未验证自由握持。[回放、数据与复算](chronicles/2026-12-30-wuji1-left-knife.md)

2026-12-30 [右手切菜保护套 E2](evolution/wuji2-guard.md)保留 R40、R60、R80。32 号右手映射回放的三次换指中，最小刀板间隙约 6.40 mm。第七刀提刀时三款重叠最深，R80 最小。切片指环与中指外罩、早期海绵护板与食指的相交仍待处理。尚未重算受力或加工。[三款数据、视频与恢复](chronicles/2026-12-30-wuji2-e2.md)

[Isaac 左刀右扶](evolution/mixed-hands.md#左刀右扶)用原生左 Wuji1 握刀、右 Wuji2.2 三指倒手，双手绑定黑色手套。已完成九刀三次倒手的轨迹复现，未验证抓握力闭环。[换手记录](chronicles/2026-12-27-swapped.md)

[Version 02 仿真包复验](../assets/chronicles/2026-12-28-bundles.md)与[原机复验](chronicles/2026-12-27-mujoco.md)通过 43 号指定样本与豆腐 V4 三刀。见[九刀验收条件](evolution/guard-guided.md#新机九刀验收)和[12 月 27 日录像说明](../replay/evolution/display.md#新机录像)。

[43 号空载标定与误差训练](../../design/proprioceptive-calibration43.md)已完成同条件复测。空载误报从 14.33% 降至 0.18%，但 58 次闭环尝试的全部检查通过数由 8 降至 3；护指接触、位置跟踪和卸载确认仍有限制，保留为估计器实验。[三视角视频及对应报告](../../design/proprioceptive-calibration43.md#新版三视角视频)同时保留通过和未通过检查的样本。

[42 号动力学误差验证](../../design/proprioceptive-robustness42.md)已完成 86 次冻结网络试验。摩擦、质量和补偿偏差会产生持续假接触或受力低估，当前网络不足以直接作为可靠的实机压力反馈。两套装配均出现问题，完整失败记录与空载对照已保留。

[41 号弱接触与缓和落指](../../design/proprioceptive-cutting41.md)：保留原物理模型和配套 URDF 导入模型，均适配可动黑色手套。同组六种子各 2/6 通过独立检查，40 号为 0/6；完整九刀三次倒手仍为各 3/6，尚不能称为稳定完成。三视角同种子对比与失败记录均已保留。

[40 号无真实接触力反馈接入](../../design/proprioceptive-cutting.md)以 35a 为对照。基准学生完成九刀三次倒手，22.25 秒，首次换位存在 3.17 N 瞬时峰值；五个留出种子新旧版均为 2/5 完成。模型使用真实力标签训练，执行仅用关节信号估计力。尚未通过完整独立载荷验收或实机验证。

[35 号双手协同 PPO](chronicles/2026-12-24-coordination.md)已接入切片误差和接触反馈。选出的九刀样本用时 22.17 秒，间隔极差 50 ms，尚未达到匀速要求。35a 末轮策略为 22.21 秒，间隔极差 20 ms。十个底层种子中完成 6 次，低于 34 号的 9 次。

[34 号刀具升降提速](chronicles/2026-12-24-faster-knife.md)固定样本达到 1.86 秒一刀。十个额外种子都未同时满足节拍和受力要求，保留为速度实验。

**33 号用于观察三指持续支撑时的两次退腕，32 号用于原速对照。** 每组第一、二刀后各主动退腕 0.36 秒，到位保持 0.75 秒。第三刀后才卸载换指，继续沿用 31 号的 0.14 秒移指指令。见[33 号阶段总结](chronicles/2026-12-24-version-33.md)。

固定样本的切片节拍为每刀 2.20 秒，最大指尖漂移 0.911 mm。十个额外种子中五次因漂移超限停止，其中四次发生在第四刀后。优先检查首次换组后指尖锚点和载荷变化。

[按能力选择实现](evolution/README.md) · [按阶段追溯](chronicles/README.md) · [运行与比较](../../../tutorials/cutting.md)

## 当前能力

- [V4 豆腐三连切](chronicles/2026-12-26-tofu-guard-v4.md)在三刀内保持中指护具贴刀，食指、无名指各后移一次。加密网格最大局部压缩 11.94%，接近 12% 假设阈值。中指重新落位与九刀衔接尚未验证。
- [食材物理 V1](evolution/food-physics.md)支持九种网格独立试切，平底土豆另有 750 双臂九刀，物性尚未实测标定。
- [MCUT 切面、状态继承与批量切割](evolution/topology.md)
- [双臂时序、接触与刀路](evolution/dual.md)
- [750 混合双手、虎口与双肘](evolution/mixed-hands.md)
- [左手定距与护指跟刀](evolution/guard-guided.md)
- [切片动作的模仿学习与强化学习](evolution/learning.md)
- [神经网络模仿与残差 PPO](evolution/residual-ppo.md)
- [重新落指后的学习控制](evolution/learned-touch.md)

[变更时间线](chronicles/README.md) · [验证记录](../../verification.md)
