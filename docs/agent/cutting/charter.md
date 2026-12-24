# 双臂切割与工具装配 · 长期章程

从实测刀具运动判断切割，保持食材和机器人状态连续，让握持姿态、左手支撑与分块结果可以分别验证。

- 刀路编排调用控制器。接触和几何求交依赖实时场景。展示层只消费已记录结果。
- 在切面、支撑、载荷或间隙检查不成立时退出。单独记录夹具、接触代理与固定连接。
- 新装配须验证安装方向、关节范围、碰撞、切片运动和完整轨迹。视频观感与计数都不能单独代表成功。

## 能力边界与细则

- [MCUT 切面、状态继承与批量切割](evolution/topology.md)
- [双臂时序、接触与刀路](evolution/dual.md)
- [750 混合双手、虎口与双肘](evolution/mixed-hands.md)
- [左手定距与护指跟刀](evolution/guard-guided.md)
- [切片动作的模仿学习与强化学习](evolution/learning.md)
- [神经网络模仿与残差 PPO](evolution/residual-ppo.md)
- [重新落指后的学习控制](evolution/learned-touch.md)
