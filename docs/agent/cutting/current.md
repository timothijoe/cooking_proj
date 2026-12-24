# 双臂切割与工具装配 · 当前摘要

[35 号双手协同 PPO](chronicles/2026-12-24-coordination.md)已接入切片误差和接触反馈。选出的九刀样本用时 22.17 秒，间隔极差 50 ms，尚未达到匀速要求。35a 末轮策略为 22.21 秒，间隔极差 20 ms。十个底层种子中完成 6 次，低于 34 号的 9 次。

[34 号刀具升降提速](chronicles/2026-12-24-faster-knife.md)固定样本达到 1.86 秒一刀。十个额外种子都未同时满足节拍和受力要求，保留为速度实验。

**33 号用于观察三指持续支撑时的两次退腕，32 号用于原速对照。** 每组第一、二刀后各主动退腕 0.36 秒，到位保持 0.75 秒。第三刀后才卸载换指，继续沿用 31 号的 0.14 秒移指指令。见[33 号阶段总结](chronicles/2026-12-24-version-33.md)。

固定样本的切片节拍为每刀 2.20 秒，最大指尖漂移 0.911 mm。十个额外种子中五次因漂移超限停止，其中四次发生在第四刀后。优先检查首次换组后指尖锚点和载荷变化。

[按能力选择实现](evolution/README.md) · [按阶段追溯](chronicles/README.md) · [运行与比较](../../../tutorials/cutting.md)

## 当前能力

- [MCUT 切面、状态继承与批量切割](evolution/topology.md)
- [双臂时序、接触与刀路](evolution/dual.md)
- [750 混合双手、虎口与双肘](evolution/mixed-hands.md)
- [左手定距与护指跟刀](evolution/guard-guided.md)
- [切片动作的模仿学习与强化学习](evolution/learning.md)
- [神经网络模仿与残差 PPO](evolution/residual-ppo.md)
- [重新落指后的学习控制](evolution/learned-touch.md)

[变更时间线](chronicles/README.md) · [验证记录](../../verification.md)
