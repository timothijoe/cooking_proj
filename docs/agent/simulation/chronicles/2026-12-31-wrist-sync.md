# 延迟与卡顿下的腕指协同

[原速双视角](../../../../local/media/videos/wrist_sync_v1/wrist_live.mp4) · [慢放对照](../../../../local/media/videos/wrist_sync_v1/wrist_sync.mp4) · [支撑点复核](../../../../local/research/experiments/wrist_sync_v1/final/surface.json)

在 779e27a 的平掌悬停 V6 场景，用 MuJoCo 3.15.0、M6Lite750 B 臂、Wuji 2 右手 C+ 手型与自由海绵做单轮离线实验。按[前期联动实验](2026-12-30-arm-hand-k.md)的线性近似换算存档 K/D，采用理想重力补偿。沿用 mild 水平偏移，额外下压 0.85 mm 以建立三指接触，预加载 1.6 s 不计入表内时长。物理步长 0.5 ms，协调周期 10 ms。先移食指，再移中指和无名指，目标抬指 6 mm，每半步退腕 2.5 mm。

只给臂指令增加 120 ms 延迟，每半步第 1.04 s 开始保持上一目标 400 ms，恢复后每拍最多追赶 0.04 mm。物理仿真始终运行。延迟与卡顿是人为设定的压力测试，未拟合现场 J2 故障。腕姿、指腹位置、力反馈取自模拟器，未加观测延迟、噪声和标定误差。没有连接设备。

| 条件 | 时长 s | 腕部实退 mm | 支撑指世界偏移峰值 mm | 相对表面水平偏移峰值 mm | 最低支撑力 N |
|---|---:|---:|---:|---:|---:|
| 按时间执行，延迟与卡顿 | 5.88 | 4.329 | 2.208 | 1.596 | 0.066 |
| 双向协同，延迟与卡顿 | 9.45 | 4.796 | 0.055 | 0.689 | 0.089 |
| 双向协同，无额外延迟或卡顿 | 9.37 | 4.789 | 0.045 | 0.644 | 0.089 |
| 双向协同，卡顿延长到 5 s | 3.02 中止 | 0.096 | 0.017 | 0.337 | 0.126 |

按时间组的记录在计划结束后停止采样。双向组在第 5.89 s 换组，三指最终各移约 5 mm。两组用相同的阻尼逆解，改变进度控制、补偿和换组复核，因此差值包含减速等待的收益。早期仅限制进度的试验在第一半步超时，增加有界的腕部位置修正后才通过。长卡顿组在第一半步尚未落指时中止。

每根手指跟踪预压后指腹碰撞网格上同一顶点。按每段支撑开始时的位置计三维误差，每 10 ms 采样，法向力取每拍 20 个物理步的均值。相对表面指标取首个支撑样本投影到海绵上表面三角形的重心坐标，跟随该材料点计算相对水平位移。它包含软体变形和滚动。双向组海绵节点平均水平位移峰值 0.700 mm，按时间组 0.618 mm。稳住手指后仍需单独控制材料运动。

## 复现

工程根运行，输出目录每次新建。需本机海绵环境和 779e27a 资产包中的 flat_hover_01 场景。两个视频采用同批轨迹。

```bash
source local/runtime/sponge_v1/activate_offline.sh
out=$(mktemp -d local/research/experiments/wrist_sync_XXXXXX)
python -m tools.real.wrist_sync_sim "$out/clock" clock
python -m tools.real.wrist_sync_sim "$out/coupled" coupled
python -m tools.real.wrist_sync_sim "$out/clean" coupled --delay 0 --stall 0
python -m tools.real.wrist_sync_sim "$out/stuck" coupled --stall 5000
python -m tools.real.wrist_sync_review "$out"
python -m tools.real.wrist_sync_video "$out" "$out/video"
python -m tools.real.wrist_sync_video "$out" "$out/video" --live
```
