# Isaac 左刀九刀与土豆片自然倾倒

本机复验样本为 `local/research/experiments/wuji21-symmetric/run-20261228-001101/`。先看[三视角主片](../../../../local/media/videos/wuji21-symmetric/run-20261228-001101/wuji21.mp4)或[倾倒特写](../../../../local/media/videos/wuji21-symmetric/run-20261228-001101/slices.mp4)。[换手装配](../../cutting/evolution/mixed-hands.md#左刀右扶)沿用 MuJoCo 43 号任务的时序，食材在 Isaac Sim 5.1 headless 中重新切分和求解。与[16 目标夹具演示](native.md)分别验收。

## 入口与输入

从仓库根目录执行。需要[新机环境](../../assets/evolution/storage.md)、MCUT、[双手模型、源轨迹与工作树快照](../../interfaces/local-resources.md#左刀九刀归档)、`local/runtime/bin/ffmpeg` 和中文字体。`.venv` 负责重定向，`.venv-isaac` 配合 `$ISAAC_CUTTING_RUNTIME/python.sh` 运行仿真，SDK 默认位于 `$HOME/simulators/isaac-sim-5.1.0`。

```bash
bash cooking/fastcut/swapped.sh
```

[swapped.sh](../../../../cooking/fastcut/swapped.sh) 默认从 `local/baseline/cutting_v43/replay/` 读取相对路径场景和轨迹，重定向缓存位于 `local/cache/wuji21_motion.npz`。指定其他输入目录时会单独生成该次运动文件。每次运行生成新的 `run-YYYYMMDD-HHMMSS/` 和同名 `.log`。

## 从刀路到落片

1. [swapped.py](../../../../cooking/fastcut/swapped.py) 拒绝含 `SWEEP` 阶段或 `sweep_offset` 的动作。24 Hz 姿态目标按帧插值，每帧推进 10 个 240 Hz 物理步。手、刀及未切余料受运动学约束。
2. 土豆在 32 mm 以下收圆，底部 Y 向缩至 12/73。刀的碰撞楔从 0.28 mm 刃口过渡到 5.7 mm 刀身。食材静、动摩擦系数为 0.22、0.14，刀面为 0.10、0.07。
3. 每次到达切断事件，MCUT 按当次刀刃 Y 坐标切开余料。保留大块供下一刀，切片立即交给 PhysX，以凸包参与刀面、案板和片间碰撞。没有额外外拨、预设倾角、手工分片冲量或片尾移位。独立片体从生成帧起持续可见。

## 判据与结果

倾角为 `asin(|R[2,1]|)` 换算成度，切面竖直时为 0°，水平时为 90°。`landing` 中各片的 `first_60_s` 记录第一次达到 60° 的源时间。末帧另查各片倾角 ≥60°，所有顶点满足 `|x| < 180 mm`、`|y| < 210 mm`，最低点高于 −2 mm。`on_board` 允许片间倚靠、堆叠和小量数值穿透。

[运行报告](../../../../local/research/experiments/wuji21-symmetric/run-20261228-001101/report.json)的 `success` 为真。九刀、三次倒手、十个闭合块，体积相对误差约 1.11×10⁻¹⁶，九片质心相对释放位置的末帧位移为 21.41–83.96 mm。按切下顺序，末帧倾角为 81.37°、90.00°、89.89°、89.88°、65.42°、65.38°、65.38°、65.36°、65.37°。最低点约 −0.51 mm。全部达到倾倒判据，只有部分片接近平放。

这是单条既定刀路下的刚体结果。底部形状和摩擦经过本样本调节，不能推断真实土豆材料参数或其他刀路的成功率。见[外拨对照与取舍](../chronicles/2026-12-27-natural-tilt.md)、[逐帧数据](../../interfaces/data-formats.md#左刀九刀数据)、[验收记录](../../../verification.md#左刀九刀验收)。
