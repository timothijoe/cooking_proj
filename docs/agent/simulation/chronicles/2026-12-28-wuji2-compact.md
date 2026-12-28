# 2026-12-28 · 原护具下收拢食指与腕部侧倾

[低抬升两轮视频](../../../../local/media/videos/wuji2_compact_tj_v1/low/compare.mp4) · [正面换位](../../../../local/media/videos/wuji2_compact_tj_v1/low/swing.png) · [侧视与 A 点世界轨迹](../../../../local/media/videos/wuji2_compact_tj_v1/low/side.png) · [标准抬升视频](../../../../local/media/videos/wuji2_compact_tj_v1/endpoint/compare.mp4) · [复现](../evolution/wuji2-sponge.md#收拢食指与腕部侧倾)

## 约束与选择

[上一版](2026-12-28-wuji2-fixed-guard.md)将食指向外移给护具让位。此次保留右手 Guard/g72 的顶点、三角面、安装变换、碰撞分块与质量假设。自由海绵 V1、退腕和换组控制不变。以食指和中指的横向间距、食指掌指关节外展角绝对值为主要指标，同时复核三维距离、支撑、接触、关节限位、护具间隙和 A 点。经代表姿态逆解筛选后，在 MuJoCo 3.15.0 中跑完整闭环。选择一组通过六种工况的姿态，未证明全局最优。

- 腕部起始目标在世界坐标相对原版平移 (+14, +12, −3) mm，掌姿左乘 Rz(2°) Ry(16°)，倒手中维持该姿态。第一步抬腕目标 1.2 mm，第二步 3.2 mm，每步后退 4 mm。手指补偿使用同一目标姿态和实测腕姿。
- 食指和中指目标 XY 从 (−41, −1)、(8, 13) 改为 (−17, 2)、(3, 13) mm。无名指保持 (29, 9) mm。食指 PIP、DIP 逆解初值分别偏移 −16°、+16°。小指掌指屈曲初值调整 −14°，避免腕部侧倾时小指先碰海绵。
- [第一版低起点复测](../../../../local/research/experiments/wuji2_compact_tj_v1/low_-3/report.json)中，食指过早触及海绵，峰值 1.098 N 超过仿真 1 N 判据。将找触前的三指起始高度统一提高 1.5 mm，仍在此基础上复测初始高度 ±3 mm，未改变换位抬升目标或验收标准。

## 低抬升前后对照

三指目标均为食指 6、中指 6.5、无名指 6 mm。起点取第一步换位前，间距是两指尖参考点之差，不是两指表面间隙。关节和指尖每 5 ms 取样，A 点和食指至护具间隙每 0.5 ms 取样。视频按四步分别对齐，原始时间保存在[原姿态 CSV](../../../../local/media/videos/wuji2_compact_tj_v1/low/baseline.csv)和[收拢后 CSV](../../../../local/media/videos/wuji2_compact_tj_v1/low/compact.csv)。

| 量 | 原姿态 | 收拢后 |
|---|---:|---:|
| 起始横向间距 mm | 49.11 | 20.03 |
| 起始三维距离 mm | 51.11 | 23.03 |
| 食指掌指外展角绝对值峰值 ° | 30.90 | 1.18 |
| 食指末节初始屈曲角 ° | 41.38 | 69.41 |
| 食指与护具最小间隙 mm | 2.92 | 3.41 |
| A 点首轮 / 次轮上抬 mm | 5.59 / 5.51 | 6.25 / 6.18 |
| A 点两轮后退 mm | 15.97 | 16.01 |
| A 点最大水平回摆 mm | 0 | 0 |

[两轮汇总](../../../../local/media/videos/wuji2_compact_tj_v1/low/summary.json)和[仿真验收](../../../../local/research/experiments/wuji2_compact_tj_v1/final/low_0/report.json)中，收拢版四步的累计退距为 3.295、8.017、11.339、16.015 mm。支撑指最大水平漂移 0.228 mm。A 点固定为顶点 205。另逐物理步跟踪所有顶点中世界 +Y 最前的位置，其相对 A 点最多突出 0.232 mm，也未检出回摆。

## 初始高度复测与限制

| 抬升目标 mm | −3 mm 间隙 | 标称间隙 | +3 mm 间隙 | 三组 A 点及最前缘水平最大回摆 |
|---|---:|---:|---:|---:|
| 6 / 6.5 / 6 | 3.17 mm | 3.41 mm | 3.54 mm | 0 mm |
| 8.5 / 8.5 / 8.5 | 2.06 mm | 2.25 mm | 2.32 mm | 0 mm |

[标准高度对照](../../../../local/media/videos/wuji2_compact_tj_v1/endpoint/summary.json)首轮 A 点上抬从 7.41 增至 8.27 mm，食指与护具间隙从 3.03 降至 2.25 mm。优先保留低抬升候选。低抬升版 A 点起点相对旧姿态向刀侧移 8.80 mm、降低 4.57 mm。需重新核对刀面位置。固定 A 点与护具最前缘都不能代替真实接触点。全程无刀，未验证防切覆盖、真实装配或硬件执行。

TJ 分支记录时 HEAD 为 a103a7b，仿真源码含未提交改动。[源码快照](../../../../local/research/experiments/wuji2_compact_tj_v1/final/source.zip)和[校验清单](../../../../local/research/experiments/wuji2_compact_tj_v1/final/SHA256SUMS)保存在本机。倒手、贴刀共 10 项回归通过。两段视频已完整解码检查。
