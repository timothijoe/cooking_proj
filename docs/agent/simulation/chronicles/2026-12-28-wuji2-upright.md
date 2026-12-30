# 2026-12-28 · 手掌回正，保持食指收拢

[同机位两轮对照](../../../../local/media/videos/wuji2_upright_tj_v1/low/compare.mp4) · [正视图](../../../../local/media/videos/wuji2_upright_tj_v1/low/compare.png) · [A 点侧视](../../../../local/media/videos/wuji2_upright_tj_v1/low/side.png) · [标准抬升对照](../../../../local/media/videos/wuji2_upright_tj_v1/endpoint/compare.mp4) · [复现](../evolution/wuji2-sponge.md#正姿收拢)

## 正姿约束

[侧倾版](2026-12-28-wuji2-compact.md)通过绕 Y 轴 16°、绕 Z 轴 2° 调整腕姿。此次将两项旋转都归零，按原台架 PALM 方向保持手掌朝向，换位时只平移腕部。固定右中指 Guard/g72 的网格和安装变换，开启护具碰撞。使用自由海绵 V1，无刀，未连接硬件。

腕部起始目标相对台架初值平移 (−4, 16, 3) mm。三指初始 XY 目标依次为 (−16, −2)、(4, 13)、(29, 9) mm。食指 PIP 和 DIP 逆解种子偏移 (−16°, +16°)，中指偏移 (+5°, −5°)，小指屈曲初值减 8°。以上是逆解初值，执行角由轨迹求解和仿真反馈决定。

初次低抬升在整体起始高度 +3 mm 时，[A 点出现 0.000293 mm 回摆](../../../../local/research/experiments/wuji2_upright_tj_v1/final/low_3/report.json)。保留严格的逐步单调判据，将第二步末段的后退预留量从 0.60 增至 0.72 mm。两轮仍各分食指、中指和无名指两步，腕部每步退 4 mm。

## 同一抬升目标下对比

食指、中指、无名指目标分别为 6、6.5、6 mm。[侧倾版数据](../../../../local/media/videos/wuji2_upright_tj_v1/low/baseline.csv)与[正姿版数据](../../../../local/media/videos/wuji2_upright_tj_v1/low/upright.csv)各自保留原时间，视频按换位步骤同步。掌部侧倾为安装座横轴与水平面的夹角绝对值，每 5 ms 以正运动学测量。固定顶点 205 和所有护具顶点沿 +Y 最前的位置每 0.5 ms 分别检查。

| 量 | 侧倾版 | 正姿版 |
|---|---:|---:|
| 掌部侧倾峰值 ° | 16.003 | 0.0033 |
| 初始食指与中指横向间距 mm | 20.03 | 20.01 |
| 初始两指尖三维距离 mm | 23.03 | 25.36 |
| 食指末节初始屈曲角 ° | 69.41 | 78.81 |
| 食指与护具最小间隙 mm | 3.41 | 2.34 |
| A 点首轮上抬 mm | 6.25 | 6.24 |
| A 点两轮后退 mm | 16.01 | 16.02 |
| A 点最大水平回摆 mm | 0 | 0 |

[正姿低抬升报告](../../../../local/research/experiments/wuji2_upright_tj_v1/level/low_0/report.json)中，实际腕姿相对台架正姿的三维旋转角偏差峰值为 0.046°。四步累计 A 点退距为 3.331、8.021、11.291、16.019 mm，支撑指水平漂移最大 0.229 mm。食指末节峰值约 83.7°，正姿下屈曲更多。A 点起始位置相对侧倾版沿 +Y 前移 0.65 mm、升高 1.41 mm。

## 初始高度复测

两档抬升分别以 −3、0、+3 mm 初始偏移复测。六组都完成两轮，A 点及护板最前缘均无水平回摆。低抬升版的食指与护具最小间隙分别为 2.62、2.34、1.99 mm，[标准 8.5 mm 版](../../../../local/research/experiments/wuji2_upright_tj_v1/level/endpoint_0/report.json)分别为 1.82、1.49、1.08 mm。后续优先用低抬升正姿版。仿真间隙未计入实物误差，不代表防切覆盖。

基于 TJ 分支 1e8a937 的未提交工作树，MuJoCo 3.15.0。[源码快照](../../../../local/research/experiments/wuji2_upright_tj_v1/level/source.zip)和[校验清单](../../../../local/research/experiments/wuji2_upright_tj_v1/level/SHA256SUMS)另存本机。
