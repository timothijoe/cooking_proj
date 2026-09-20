# Wuji Hand 2 仿真适配

2026-09-19：下载官方 `wuji-description` 的 Beta 1/2 左右手 URDF、MJCF、STL，
固定 `v2026.9.11 / c2cd7f8d1ef8b6dc8cb907c17daa5a88b4442d95`。资源保持在
`local/assets/wuji-description`，来源、许可和恢复方法见资源清单及
[人工教程](../../../../tutorials/wuji2_simulation.md)。

`twin_sim.wuji2.Wuji2Simulation` 是二代手独立仿真入口。默认 Beta 2 左手，
支持两版、左右手、带/不带安装座。采用官方 2 ms RK4 模型及有限力位置驱动，
仅补充预览灯光与绝对网格路径，未调整官方惯量、增益、限位或碰撞排除。

关节顺序按五指各四关节显式定义：拇指 CMC flex/abd、MCP、IP；其余四指
MCP flex/abd、PIP、DIP。从 actuator transmission 找对应驱动器，不依赖编译顺序。
模型中的 `l_/r_` 前缀保留，未假装兼容旧的 `left_fingerN_jointN`。

- `command(target)`：20 维有限弧度，越界报错，校验失败不改变目标。
- `step(duration_s)`：物理步长的正整数倍，持续真实积分并检查有限值与警告。
- `observation()`：关节位置、速度、目标、驱动力矩、五个官方 fingertip site 的位置。
- `fingertip_loads_n()`：Beta 2 五块 sensor-frame 碰撞网格的理想法向载荷聚合；
  Beta 1 不支持。载荷可来自任何接触物体，不提供接触对象语义或 taxel 阵列。

验证：`tests/simulation/test_wuji2.py` 共 10 项通过，覆盖八种模型的 URDF/MJCF
关节名称/轴/限位、网格依赖、真实驱动运动，以及无效输入原子性、真实接触载荷。
Beta 2 左手的一秒开合最大目标跟踪误差约 0.04694 rad，无 MuJoCo 警告，
已成功 EGL 渲染并检查模型外观。交互窗口尚未人工验收。

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 OMP_NUM_THREADS=1 .venv/bin/python -m pytest tests/simulation/test_wuji2.py -q
```

当前终端继承的 ROS pytest 插件依赖缺失 `yaml`，因此该命令关闭无关插件自动加载；
没有为此变更项目 Python 环境。

后续已完成 [Tianji 挂载与三轮参考倒手迁移](wuji2-regrasp.md)，通过显式
`--hand-model wuji2` 选择。旧 PPO 仍属于一代，倒手训练默认配置尚未切换。
二代仿真不导入硬件 SDK。
