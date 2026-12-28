# 2026-12-28 · 护具侧翼让位、碰撞复测与指尖抬升

[最近时刻](../../../../local/media/videos/wuji2_guard_fit_tj_v1/closest.png) · [新旧护具对比](../../../../local/media/videos/wuji2_guard_fit_tj_v1/compare.mp4) · [A 点正侧视](../../../../local/media/videos/wuji2_guard_fit_tj_v1/motion/side.mp4) · [指标](../../../../local/media/videos/wuji2_guard_fit_tj_v1/metrics.json) · [复现](../evolution/wuji2-sponge.md#食指侧翼让位与碰撞复测)

沿用[上一轮动作和 A 点](2026-12-28-wuji2-guard-side.md)。只对食指一侧的护板重新塑形，质量和安装点不变。新版启用碰撞响应，仍为无刀的右手海绵仿真。

## 食指与护具

第一轮共 2.315 s，每 5 ms 回放一次，包括起止帧。对旧护具保存的姿态启用相同分块碰撞检查，464 帧中有 354 帧检出护具与食指接触，其中 353 帧还直接观察到护具网格边穿过食指三角面。新护具动力学仿真没有触发接触，回放碰撞帧为 0。红点标出旧护具的三角面交点，新版白点间的连线表示三维最近点对。

[标准高度的两轮仿真](../../../../local/research/experiments/wuji2_guard_fit_tj_v1/endpoint/report.json)每 0.5 ms 检查间隙，在第一步开始后 0.3575 s 达到最小值 2.407 mm。另以 5 ms 间隔对全部食指碰撞几何和护具分块逐对求距，结果与加速查询一致。初始腕和指尖目标高度同时升高 3 mm 或降低 3 mm 时，最近间隙分别为 2.256 mm 和 2.459 mm。只覆盖这些姿态与模型，不代表真机装配余量。

## A 点与手指

优化动作下，两版护具第一轮同一时刻的 A 点世界坐标最大三维差约 0.00012 mm，只作仿真数值比较。两步净退 3.36 和 4.65 mm，累计 8.01 mm，最大上抬 7.44 mm。三组起始高度下，新护具两轮均无水平反向采样。

| 第一轮抬起的手指 | 指尖标记相对本步起点上抬 mm | 指腹最低点相对本步起点上抬 mm | 指腹最低点高于未受压顶面的峰值 mm |
|---|---:|---:|---:|
| 食指 | 8.10 | 7.50 | 6.24 |
| 中指 | 8.14 | 8.06 | 6.43 |
| 无名指 | 8.10 | 7.84 | 6.76 |

控制器指尖目标为 8.5 mm。第一列按 0.5 ms 采样。后两列按 5 ms 重放，取末节与传感器碰撞网格中最低顶点。未受压海绵顶面高度 30.49973 mm，包含接触半径。这里用固定参考平面估算抬起空间，未求与实时变形表面的最近距离。[指腹数据](../../../../local/research/experiments/wuji2_guard_fit_tj_v1/endpoint/pad_height.csv) · [计算脚本](../../../../local/research/experiments/wuji2_guard_fit_tj_v1/endpoint/pad_height.py)
