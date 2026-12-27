# 750 工作站 V7 · 固定头部外观与五路对齐

**当前用途是离线检查外观和相机投影。** 以同组实拍为基准，V7 联合优化后的 Cam5 肩线偏差为 2.2 px，槽内螺钉仍有 9.8 px 偏差。完整结果见[版本演进与误差对照](../chronicles/2026-12-27-real2sim-joint.md)。模型没有可控关节或执行器，碰撞关闭。不能用它生成实机动作、验证切菜碰撞或判断刀具与砧板之间的实际距离。

## 如何查看

换机直接加载 `local/baseline/real2sim_v7/station.xml`，同级保存网格、位姿、标定拟合结果和误差表。完整实验目录为 `local/research/experiments/real2sim-joint-v7/`，以下路径均相对该目录。大文件和含实拍的对比页保留在本机。

| 目的 | 文件与操作 |
|---|---|
| 看全景 | `V7-360.mp4`，1080p、30 fps、39 秒。前 24 秒环绕一周，随后每 5 秒依次展示头部相机、肩座和底座。`preview.jpg` 为预览。展示时隐藏两面墙并替换地面，模型保持静止 |
| 看五路对齐 | 浏览器打开 `compare.html`，左侧 V6，右侧 V7。拖动滑块改变仿真透明度，可关闭边缘叠加 |
| 看静态对比 | `views.jpg` 从左至右为实拍、V6、V7。`edges.jpg` 叠加轮廓。`details.png` 放大三倍，白十字为人工标注，彩色圆为模型投影 |
| 查模型 | Blender 打开 `station.blend`，通用查看器打开 `station.glb`。MuJoCo 解压 `V7-mujoco.zip` 后加载 `station.xml`，保留相邻 `meshes/` |
| 查参数 | `rig.json` 存光心、旋转、光轴和原始内参。`alignment.json` 存相机组增量和各机位姿。`geometry.json` 存尺寸。`metrics.json` 存前后误差及逐点残差 |

## 坐标与拟合方法

[实机参考片](../chronicles/2026-12-27-head-reference.md)提供姿态与支架参考，[标定文件](storage.md#五相机标定)提供相机间的相对位姿。[V1 初始模型](../chronicles/2026-12-27-real2sim-look.md)使用肩部中心 (0, 0, 1.21) m，地面 Z=0，X 向桌面前方，Y 向机器人左侧。展示世界坐标与切菜任务坐标尚未配准。

- 标定采用候选约定 Xcam = R Xref + t，平移按毫米解释，光心为 −Rᵀt。`rig.json` 的 `center_m` 用米，`camera_to_world` 将 OpenCV 相机坐标转到展示世界。MuJoCo 相机使用相反的 Y、Z 方向。
- 实拍来自 `local/research/recordings/camera-preview/session_20261227-200033/`。Cam1、Cam2 暂用鱼眼模型，Cam3–5 用普通五系数模型。重映射到 MuJoCo 针孔视口，比较分辨率统一为 960 × 540。V5 的 `verification.json` 保存缩放前的投影矩阵。
- 从 V6 起点联合优化相机组的三维平移、旋转向量和 15 个几何变量。内参、机间相对位姿和双臂姿态固定。Cam1–4 的特征点、边缘和 Cam1、Cam2 肩线进入带参数范围及先验约束的鲁棒最小二乘。Cam5 及两枚后脚检查点留出。肩线在求解时用 V6 深度近似，评分时重新渲染分割图。
- `geometry.json` 中 `names` 与 `mm` 一一对应，带 `half` 的量是半尺寸，前后排螺钉的 X 坐标之差才是排距。额外的 `socket_top_mm` 为螺钉顶面相对肩轴的高度。`alignment.json` 的增量已反映在最终位姿中，读取 `rig.json` 后无需再次叠加。

头部使用固定姿态。当前未建立由三个头部关节反馈更新外参的链路。相机换姿后需要重新验证位姿。Cam5 只检验同一场景下留出视角的表现，尚未验证跨姿态、跨时刻或完整砧板区域。

## 离线重建 V7

以下命令在项目根目录使用本机现有环境。依赖原始标定、厂商网格、上述实拍，以及 `local/research/experiments/` 下的 `real2sim-column-v5/verification.json`、`real2sim-align-v5/rig.json` 和完整的 `real2sim-geometry-v6/`（含分割图、模型、姿态和尺寸）。仅有 V7 压缩包时可直接查看模型，无法重拟合。脚本写入固定的 V7 目录，重跑会覆盖同名输出。

```bash
(
  set -e
  export MUJOCO_GL=egl
  export PYTHONPATH=local/runtime/real2sim_deps:local/runtime/learning/food_v2_deps
  out=local/research/experiments/real2sim-joint-v7
  .venv/bin/python tools/real2sim_joint_v7.py
  PYTHONPATH=local/runtime/r2s_blender .venv-isaac/bin/python tools/real2sim_look.py "$out"
  .venv/bin/python tools/real2sim_compare_v6.py --joint
  .venv/bin/python tools/real2sim_detail_v7.py
  .venv/bin/python tools/real2sim_orbit_v7.py
)
```

[联合求解](../../../../tools/real2sim_joint_v7.py)复用 [V6 标注](../../../../tools/real2sim_geometry_v6.py)。[外观生成](../../../../tools/real2sim_look.py)调用 [MJCF 导出](../../../../tools/real2sim_export.py)。[比较脚本](../../../../tools/real2sim_compare_v6.py)需要 `--joint` 才会比较 V6 与 V7，并校验五机相对变换和打包。[局部放大](../../../../tools/real2sim_detail_v7.py)读取该步骤的误差数据。[环绕渲染](../../../../tools/real2sim_orbit_v7.py)调用 `local/runtime/bin/ffmpeg` 并回读检查 1170 帧。
