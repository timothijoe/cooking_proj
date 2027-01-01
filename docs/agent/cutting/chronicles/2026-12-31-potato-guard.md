# 2026-12-31 · 右手交替倒手与左刀贴板五切

[双视角视频，1×](../../../../local/media/videos/potato_guard_v1/potato-5.mp4) · [默认报告](../../../../local/research/experiments/potato_guard_v1/report.json) · [反馈对照](../../../../local/research/experiments/potato_guard_v2b/report.json) · [动作设计](../evolution/guard-guided.md#右手交替倒手与左刀五切)

**离线策略实验。** 读过[实测八轮与几何复核](../../simulation/chronicles/2026-12-31-potato-real2sim.md)和[交接单](../../../real2sim-handoff.md)后，单独创建实验。实测回放、V3 台架、原手型及原始资产不变。未连接设备。目标是先验证护板能否把一次交替倒手转成约 5 mm 的刀距。

## 怎样看录像

左侧看两手，右上看刀侧与青色护板，右下为三个手指与刀板接触法向力的 5 ms 均值。2.20～4.14 s 是第一次交接，食指先走，再换中指和无名指。4.57～4.98 s 是第二刀下行。25 fps、1600 × 900、369 帧，时长 14.76 s。

| 刀次 | 切断时刻 s | 切面 Y mm | 相邻间距 mm |
|---|---:|---:|---:|
| 1 | 1.84 | −31.779 | 端头 |
| 2 | 4.98 | −26.778 | 5.001 |
| 3 | 8.12 | −21.810 | 4.968 |
| 4 | 11.26 | −16.750 | 5.060 |
| 5 | 14.40 | −11.781 | 4.969 |

- 4 次完整交接，腕部累计退 20 mm。支撑角色在各半轮的最小法向力为 0.115 N。换位组横移时未检出超过 0.001 N 的拖碰。相对每半轮第一帧，支撑指末端碰撞体中心的三维位移峰值为 1.050 mm，超过旧方案的 1 mm 参考线。这个量包含末节转动，不能解释为表面滑移。
- 下行时刃高低于 58 mm 的物理子步全部测得刀板法向力超过 0.001 N，刀板峰值 0.635 N，单指峰值 1.447 N。控制帧的右手碰撞网格与钢体 Y 投影间距最小 7.153 mm。上述判据只适用于本台架。
- MCUT 共得到 6 个闭合块，总体积相对误差约 1.1 × 10⁻¹⁶。切片另行释放，最后倾角约 69～80°。0.060 mm 是四个几何切面间距的最大目标偏差，未测实物厚度，未覆盖不同摆放。
- **失败与对照**　早期用距离查询的零值找接触高度，第二和第五刀前出现食指未接住的窗口。改用逐指碰撞对找落点。直接按指腹偏差纠偏及固定末节俯仰的探试均触发支撑中止。按载荷调节纠偏的版本完成五刀，峰值位移 1.049 mm，最低支撑 0.114 N。保留无额外指腹纠偏的方案作为默认。不能把 0.001 mm 级的差别解释成可靠改善。

## 复算

在仓库根目录使用本机 Python 3.12、MuJoCo 3.10、SciPy、trimesh、Pillow、FFmpeg、Noto CJK 字体与已构建的 MCUT。依赖交接补充包中的修形 GLB、原始分析包的 V6 目录、右手 URDF，以及旧左刀归档 `local/research/experiments/wuji21-symmetric/archive-20261227-212426/motion.npz`。最后一个文件含 G72、刀模及左手蒙皮，需单独携带。新结果目录必须不存在。

```bash
unset COOKING_OMI_HARDWARE
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl
export PYTHONPATH=.:local/research/experiments/produce_review_20261231/deps:local/runtime/learning/food_v2_deps:local/runtime/real2sim_deps
name=potato_guard_$(date +%Y%m%d_%H%M%S)
out=local/research/experiments/$name
.venv/bin/python -m tools.potato_cut "$out"
.venv/bin/python -m tools.potato_cut_video "$out" "local/media/videos/$name"
.venv/bin/python -m pytest -q tests/test_potato_cut.py tests/test_wrist_sync.py
```

首条仿真命令加 `--feedback` 可在另一新目录复算载荷调节版。无 GPU 可设 `LIBGL_ALWAYS_SOFTWARE=1`。默认实验的 `trace.npz` 每 5 ms 保存关节状态、刀位、支撑标记、刀手投影间距和 10 个物理子步的四路力。`slices.npz` 保存切面、闭合块和落片姿态。复算检查共 14 项测试通过，另对 2952 个控制帧复查中止条件并完整解码视频。

## 每退一指切一刀

[2.5 mm 录像](../../../../local/media/videos/potato_one_finger/2.5mm/potato-5.mp4) · [5 mm 录像](../../../../local/media/videos/potato_one_finger/5mm/potato-5.mp4) · [薄片报告](../../../../local/research/experiments/potato_one_finger/2.5mm/report.json) · [厚片报告](../../../../local/research/experiments/potato_one_finger/5mm/report.json) · [原指环投影复核](../../../../local/research/experiments/potato_one_finger/compare.txt)

无名指、食指、中指、无名指、食指依次换位。每刀前只有一指离面，另外两指支撑。三指落稳后再进刀。右上小窗在换指时隐藏护板，用橙色指甲标出移动指。主视角始终显示护板。两版均为 1×、12 秒、五次换指与五刀，第一刀在 3.00 秒，后续每 2.16 秒一刀。上一版刀间隔 3.14 秒。

| 结果 | 2.5 mm 刀距 | 5 mm 刀距 |
|---|---:|---:|
| 单指名义步长 | 7.5 mm | 15 mm |
| 换位指实际退距范围 | 7.37～8.10 mm | 14.89～15.67 mm |
| 支撑标记相对换位起点的最大水平位移 | 0.438 mm | 1.196 mm |
| 最大三维位移 | 0.969 mm | 2.085 mm |
| 两个支撑指的最低单指法向力 | 0.111 N | 0.097 N |
| 最小刀手 Y 投影间距 | 7.757 mm | 4.491 mm |
| 结束时倾角至少 60° 的切片 | 5/5 | 3/5 |

**关键区别**　冻结新轨迹，把原刚性中指护板投影回相同手型。5 mm 档各刀前的护板进给分别为 1.30、10.28、3.31、0.94 mm。该对照只复核几何。正式单指试验以腕部为护板安装基准，模拟一个阻尼弹簧滑座，支架连杆仅示意。腕台规定进给，刀距因此接近设定值。没有验证原指环结构能做到同样精度。切片仍为第二遍动力学，5 mm 档末两片直立。

**敏感性**　5 mm 档沿用原指果接触时间常数 5 ms 时，前三次换位曾有物理子步支撑不足，触发原门槛。两档单指试验统一采用 9 ms 的模拟接触时间常数，门槛仍为 0.08 N。5 mm 档另以 0.25 ms 步长复算换位与贴板，未复现该中止。2.5 mm 档首个端头在米制 MCUT 分块时遇到浮动多边形分割错误，改用毫米单位重算同一切面，回到米制检查闭合与体积。两组分块均为六个闭合块。未校准实物参数。

复现时按上节准备环境，另选新目录，在仿真命令末尾加 `--single 2.5` 或 `--single 5`，再运行同一视频命令。未传此选项时保留中指指环与原两个半轮，复算轨迹与原版一致。

## 两侧指快退与中指跟进

[原速五刀，8.80 秒](../../../../local/media/videos/potato_pair_fast_v1/potato-5.mp4) · [前两刀四分之一速](../../../../local/media/videos/potato_pair_fast_v1/slow.mp4) · [逐刀报告](../../../../local/research/experiments/potato_pair_fast_v1/report.json) · [原理](../evolution/guard-guided.md#两侧指一起快速换位)

五刀前各完成一次倒手，青色 G72 装回中指。右上近景在换指时隐藏护板，橙色标记当组移动指。首轮 1.20～1.42 s 食指与无名指一起移动，1.42～1.64 s 中指换位，1.64～1.72 s 三指保持，至 1.95 s 完成对齐。五次切断在 2.36、3.88、5.40、6.92、8.44 s。后续间隔由原两组方案的 3.14 s 缩至 1.52 s。抬刀、对齐和下刀时序不变，整轮换位从 1.94 s 缩至 0.44 s，落稳后保持从 200 ms 缩至 80 ms。

- 物理步长 0.5 ms。每轮以完整的 5 ms 窗统计两侧指同时低于 0.001 N 的时间，分别为 135、135、135、135、140 ms。各半轮支撑指最低 0.135 N，三维标记点最大位移 0.935 mm。下行刃高低于 58 mm 时刀板反馈全程超过 0.001 N，峰值 0.661 N。四个刀距 4.922、5.033、4.947、4.910 mm。
- MCUT 五次分块得到六个闭合块。末帧前四片倾角在 71～82°，第五片约 2°，仍直立。余料固定，落片由独立刚体回放计算。没有完整双臂或真实刀阻，也没有真机测试。
- 旧指果接触时间常数 5 ms 下，快速动作在多个半轮短暂失压。改用单指试验的 9 ms，支撑门槛仍为 0.08 N。缩至每半轮 180 ms 的试验也有失压，未采用。原版和快版存在分组、时间常数和落点差异，不能把结果仅归因于速度。
- 物理步长 0.25 ms 另算腕指与贴刀，最低支撑约 0.154 N，刀距约 4.92～5.13 mm，刀板峰值约 1.87 N。峰值对步长敏感。见同目录 fine.npz。19 个原有检查和 2 个新增检查通过，三种旧模式的目标序列与改动前相同。
- 按本页复算环境使用新目录执行 `python -m tools.potato_cut "$out" --fast-pair`，再按原视频命令渲染。此选项与 `--single` 互斥。默认入口仍使用旧分组。
