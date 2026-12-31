# V5-B · 重建橘子在桌面上自由滚动，三方案同屏五轮

[正面与斜侧特写](../../../../local/research/experiments/orange_roll_02/orange-v5b.mp4) · [侧面 0.5 倍与正面特写](../../../../local/research/experiments/orange_roll_02/orange-v5b-slow.mp4) · [汇总画面](../../../../local/research/experiments/orange_roll_02/summary.png) · [逐轮统计](orange-v5b/free-roll.json)

用[本次入库的橘子 001](../../../../manifests/produce/README.md)替换[固定球面](2026-12-31-orange-v5b.md)。三组从相同初态开始，橘子有六个自由度，手腕按同一时间表退 5 × 5 mm。不复位果实或手指，不用接触力调节动作。只运行离线模型，没有使用相机、手柄或真机。

## 怎样读画面

三栏从左到右为原 C+ 基准、原 C+ 三指刚度减半、固定弧形预摆配两侧半刚度和中指四分之一刚度。蓝、绿、紫对应食指、中指、无名指。上方指示块亮起代表该指刚过去 5 ms 的平均法向载荷超过 0.001 N，仅作可视化。果皮黑白十字固定在网格上。上图观察姿态和果实，下图观察指腹。正片以正常时间接近，约第 6.5 秒开始倒手，结尾显示全程峰值。侧面慢放略过大部分接近过程，曲线仍含接近历史。

| 方案 | 最大水平位移 mm | 最大倾角变化 ° | 最终水平位移 mm | 仅五轮相对起步最大倾角变化 ° | 单指载荷峰值 N |
|---|---:|---:|---:|---:|---:|
| 原 C+ 基准 | 2.91 | 3.93 | 2.02 | 4.26 | 1.67 |
| 原 C+ 三指减半 | 2.43 | 3.82 | 1.88 | 3.48 | 0.92 |
| 弧形预摆，中指更软 | 2.11 | 3.59 | 1.76 | 1.97 | 0.70 |

橘子小幅倾转并平移，五轮内没有持续滚离。位移取质心相对接近前静置终点的水平距离，倾角变化取该时刻朝上的物体轴与此后竖直方向的夹角，不含绕竖直轴的自转。两者都不是累计滚动距离，不能排除滑移。第四列之后的五轮倾角另以首轮前一帧为零点，因此可大于全程相对初态峰值。载荷取每个手指各接触点法向力之和的 5 ms 均值，再取峰值。

弧形方案的横移阶段换位指峰值从第一轮约 0.125 N 降至第五轮 0，但第五轮最低支撑也降至约 0.054 N。相同几何目标并不保证每次都能抬离或稳定支撑。桌面滑动摩擦系数降到 0.3 时，三组最大水平位移依次为 3.61、2.64、2.79 mm，弧形组在此条件下并非位移最小。保留弧形作为下一轮候选，不据此设置真机增益。

## 模型边界与复算

- 图像使用 GLB 原始外形和顶点色，碰撞采用由该网格生成的凸包，顶点上限 900。假设均匀密度、总质量 190 g。果实刚体不能反映果皮压缩和内部变形。桌面滑动摩擦系数基准 0.5，滚动摩擦参数 0.0003 m，指果滑动摩擦系数 0.65。以上均未实测。
- 采用右手 URDF 和「平掌悬停 01」的朝向，手与位置台重力补偿。以原手型中指最低点对齐网格外包盒顶高、沿退腕轴偏移 −10 mm 作为基准。自由落稳 2 秒后，模拟位置台由高 3 mm 移至低 9 mm，速度 2 mm/s。它只是对照台架的规定相对运动，与真实腕部高度和果皮压入量无对应关系。
- 物理步长 0.5 ms。另以 0.25 ms 重算，三组水平位移峰值分别为 3.08、2.56、2.17 mm。全部实验的三组初始质心轨迹和退距序列一致，已核对空载关节与预摆一致。保留基准、减半步长、摩擦 0.3 和 0.7 的统计。没有改变 V4 或开启 V5-C。
- [仿真](../../../../tools/real/orange_roll.py)与[渲染](../../../../tools/real/orange_movie.py)分开。下列命令使用本机可选依赖、NVIDIA EGL、Noto CJK 字体和项目 ffmpeg，输出须用新目录。基准代码 `8ab41ac` 加本轮未提交的 V5-B 脚本与样本库。

```bash
cd ~/chop_wok_ws/cooking_proj
unset COOKING_OMI_HARDWARE
export PYTHONPATH=local/runtime/orange_render:local/runtime/learning/food_v2_deps OPENBLAS_NUM_THREADS=1
out=local/research/experiments/orange_roll_replay
.venv/bin/python -m tools.real.orange_roll "$out"
.venv/bin/python -m tools.real.orange_movie "$out"
.venv/bin/python -m tools.real.orange_movie "$out" --slow
.venv/bin/python -m pytest -q tests/real/test_{orange_roll,cplus_orange_b,cplus_position}.py
```
