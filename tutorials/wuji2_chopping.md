# Wuji2 双臂切菜与左手倒手

这是独立的新仿真入口。原 `run_potato_demo.sh wuji2` 仍是无刀三轮倒手，
其弯曲避让姿态、原视频、历史 PPO 包均保留。

环境与资源沿用[本机 Demo 教程](potato_demo_local.md)。从仓库根目录执行：

```bash
# 无窗口：计算完整三轮，保存状态轨迹与报告
./scripts/simulation/run_potato_demo.sh wuji2-chop

# 实时 MuJoCo；空格暂停，1 总览，2 侧视，关闭窗口退出
./scripts/simulation/run_potato_demo.sh wuji2-chop --view

# 等准备好观察后，按空格从头开始
./scripts/simulation/run_potato_demo.sh wuji2-chop --view --start-paused

# 无窗口视频，包装脚本默认使用 EGL
./scripts/simulation/run_potato_demo.sh wuji2-chop --video
```

这是 Shell 包装，底层直接运行 `scripts/simulation/run_wuji2_chopping.py`，
不是 `twin-sim` 子命令。默认输出使用独立时间戳目录；可用 `--output` 指定一个
尚不存在的新目录。目录已存在时拒绝覆盖。

预期右臂持刀先接近，左手建立三指支撑，每轮三个支撑退腕段各配合一次下刀/抬刀；
左手腾空换指和落指时刀具保持，左手落稳后刀再跟进，连续三轮。
每轮开始 PIP 朝刀具方向领先中节末端约 4 mm，随后逐渐对齐；固定指尖时手腕退约 5 mm，
三指实际前后差均进入 ±0.5 mm 后才允许移指。画面显示 `PIP lead mm`，正值表示 PIP 领先。
远节目前仍蜷缩，尚未实现中节和远节一起明显展开的目标；不能按 DIP 12° 预期观察效果。
合计九次刀具往返、九段退腕、三次移指和三次跟刀，最后保持两秒。
完成或故障后 Viewer 停止积分、保留最后画面；重新运行命令可重播。
开始时先接近并建立支撑，约 11 秒仿真时间后开始支撑退腕；实时计算可能更慢。
画面会显示 RUNNING 或 PAUSED，暂停时按空格继续。
Viewer 默认每帧推进 4 个控制步，可用 `--view-steps 1` 逐控制步显示；
这不改变物理步长，也不保证真实时间速度。报告在关闭窗口时保存，窗口存在或 CPU 占用
不能证明动作仍在推进，应结合画面阶段和计数判断。
提前关闭窗口会保存未完成报告，不算任务成功。无窗口运行用 Ctrl+C 停止。

输出 `report.json`、`rollout.npz`；加 `--video` 另生成 `demo.mp4` 与 `preview.png`。
报告应为 `success=true`、`fault` 为空；失败返回非零退出码。
当前完整视频为 [demo.mp4](../local/outputs/potato/wuji2_chopping/pip_progressive_extension_visual/demo.mp4)，
同目录包含 `preview.png`、`report.json`、`rollout.npz`。视频约第 10.5 秒开始第一轮支撑退腕，
约第 13 秒开始移指；首轮对比可观察第 10.5–13 秒。
需要对照原定时双臂版本时，在上述命令追加 `--legacy-timed`；原 `demo_v1` 视频仍保留。

土豆仍是刚体：刀在食物上方做 24 mm 浅下刀动作，保留间隙，不产生切片。
此演示采用二代参考控制，不加载一代 PPO，也未训练新的二代切菜策略。
它沿用两指弯曲避让姿态；不连接实体机器人。
控制细节和验证范围见[二代双臂说明](../docs/agent/simulation/evolution/wuji2-chopping.md)。
