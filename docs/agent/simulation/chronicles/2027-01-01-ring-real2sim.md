# 2027-01-01 · 无刀倒手的无名指轻触复核

[1× 同屏与剖面](../../../../local/research/experiments/real2sim_ring_20270101_v1/ring-1x.mp4) · [横向误差对照](../../../../local/research/experiments/real2sim_ring_20270101_v1/sensitivity.png) · [逐轮明细](../../../../local/research/experiments/real2sim_ring_20270101_v1/rounds.csv) · [上次结论](2026-12-31-potato-real2sim.md) · [离线交接](../../../real2sim-handoff.md)

本次针对 V2 右手无刀实测，固定 16:50 的手腕位姿、20 轴实际反馈、V6 手套、camera.npy 和视频修形土豆。独立于带刀五切和专家策略。工作树基线 66dcae8。无设备连接、控制或策略变化。

## 最值得看的一段

土豆第 3 轮（日志累计第 5 轮）前半轮，食指换位。原片第 188～196 帧附近，对应日志 455～482。假设时间偏移 +0.388 秒，约为原片 6.26～6.53 秒。在剪掉等待的 1× 视频中约为 4.17～4.43 秒。估计最近点位于针织层侧缘，持续承重仍缺少证据。

- 旧版按手套候选顶点筛选，再从候选点向土豆原三角面求交，得到 28 个连续重叠采样，最大约 0.233 mm。本次将无名指末节权重超过 0.5 的顶点所关联的三角面纳入检查，按两组三角面在 XY 平面投影的交集顶点计算最小竖直差。正数为分离，负数为模型重叠，单位 mm。该差是同一水平坐标处的竖直差，不是最短欧氏距离或压缩量。
- 在 98 个采样中针织层有 34 个负值。原来的连续 28 个仍在，另 6 个位于索引 488～492 和 500，重叠均不足 0.03 mm。最大值 0.247 mm 在日志 476。中间支撑窗内 25/30 个负值。防滑点与甲盖的最小竖直差分别为 +4.66、+1.15 mm，均未重叠。其余七轮前半轮未发现针织层重叠。临界时刻用 GEOS 独立交叠求解，三个索引乘三种摆放共九组差异小于 1e−7 mm。
- 手套外观与指腹刚性凸包要分开。该支撑窗凸包最短距离中位数仍为 0.638 mm。按同一换指进度插值两轮空载 B，日志 455～482 的无名指额外退让中位数约 −0.007 mm，均方根 0.031 mm。两轮空载之间的均方根为 0.029 mm。两次空载不足以标定触力或做显著性推断。按窗口先取中位数再扣基线的历史结果为 −0.011 mm，统计方法和区间不同。
- 视频用原片 299 帧与对应时刻插值的手型，图线用约 100 Hz 日志，剖面随最近处移动。这解释了原片第 194 帧重叠约 0.23 mm，邻近原始日志最大约 0.25 mm。原片不覆盖最后三轮。

## 位置敏感性

保持手和相机不动，仅扰动模型土豆。轮廓偏差依旧按侧面和底部 64 个方向的投影极值计算。前 175 帧和后 124 帧来自同一原片。

| 土豆横向变化 | 针织层重叠采样 / 98 | 前段平均偏差 px | 后段平均偏差 px |
|---|---:|---:|---:|
| −0.25 mm | 98 | 0.762 | 1.335 |
| 0 | 34 | 0.728 | 1.141 |
| +0.25 mm | 2 | 0.774 | 1.011 |
| +0.50 mm | 0 | 0.878 | 0.947 |

仅将土豆上表面降低和升高 0.25 mm 时，重叠计数分别为 0 和 98。小于一像素的拟合差异仍允许完全不同的接触解释。所有偏移均为敏感性试验，未覆盖原配准。若后续另行授权，优先补拍同步低侧视和带尺度的俯视，保留原腕姿同速度空载及独立测力。先固定其他参数，再单独检验手套局部厚度和泡沫垫沉降。

## 复核路径

[源码和结果](../../../../local/research/experiments/real2sim_ring_20270101_v1/)位于本机 local，晚于 12 月 31 日的补充包。[几何逐帧](../../../../local/research/experiments/real2sim_ring_20270101_v1/details.csv) · [摆放扫描](../../../../local/research/experiments/real2sim_ring_20270101_v1/variation.csv) · [同期关节反馈](../../../../local/research/experiments/real2sim_ring_20270101_v1/feedback.csv) · [独立交叉验证](../../../../local/research/experiments/real2sim_ring_20270101_v1/validation.log)

在项目根沿用交接单的 A、D、W、O、PYTHONPATH 和离线环境。需要修形后的 render 缓存、samples.npz 和 gaps.npy。复核用 Shapely 2.2.0，本地构建 vertical.so。仅加载自己在本次目录生成的 cuts.pkl。使用新目录执行：

```bash
set -e
unset COOKING_OMI_HARDWARE
src=local/research/experiments/real2sim_ring_20270101_v1
dest=$(mktemp -d local/research/experiments/ring_XXXXXXXX)
cp "$src"/*.py "$src/vertical.cpp" "$dest/"
g++ -O3 -shared -fPIC "$dest/vertical.cpp" -o "$dest/vertical.so"
for s in run analysis verify section film picture; do .venv/bin/python "$dest/$s.py"; done
```
