# 右手倒手 Real2Sim 交接单

**2027-01-01 更新**　[无名指三角面复核](agent/simulation/chronicles/2027-01-01-ring-real2sim.md) · [暖黄薄皮与甲盖展示](agent/replay/chronicles/2027-01-01-golden-replay.md) · [带刀感知交接](perception-handoff.md)。本机旧分析包只保留常用展开件，就地全包验证前按[恢复规则](agent/assets/evolution/storage.md#本机副本与恢复)补齐。下文使用 ZIP 的独立目录复算仍适用。

2026-12-31 · M6Lite750 B 臂与 Wuji Hand 2.2 Beta 右手 · 无刀、离线

**先复现现场。** 接手后先核对实测姿态、无名指落点和土豆相对位置，暂缓策略优化。保留 V5-B 操作、旧版网格、V2 台架、V2 实测回放和 V3 策略。新实验写独立目录。本次没有连接真机，没有启动接收端、手柄、相机或硬件控制程序。

[进展总览](agent/simulation/chronicles/2026-12-31-potato-real2sim.md) · [实拍与回放 1×](../local/media/videos/potato_v2_measured/steady/V2-steady-1x.mp4) · [八轮侧视与俯视 1×](../local/media/videos/potato_v2_measured/side_top/V2-side-top-1x.mp4) · [修形对照 1×](../local/research/experiments/potato_mesh_165235_v2/mesh-comparison-1x.mp4)

## 1. 先分清版本和证据

| 版本 | 动作和场景从哪里来 | 适合回答的问题 |
|---|---|---|
| 现场 V5-B | 上位机位置跟随、右手原 MIT、弧形 C+，动作来自操作员逐轮请求 | 关节实际怎么动，手腕退了多少 |
| V2 实测回放，当前主线 | 实测法兰六自由度与 20 个手指角驱动 MuJoCo 正运动学，V6 黑手套显示，土豆位姿固定 | 手指姿态与照片是否吻合，给定几何下指腹离表面多远 |
| 土豆 Mesh V2 | 冻结上行机位、手部反馈和摆放，修改土豆顶点与外观 | 轮廓与间隙对食材几何有多敏感 |
| V2 台架 B | 规定运动的位置台、关节伺服、自由刚体土豆，轨迹由 C+ 步态生成 | 模型中的接触、拖碰、滑移和负载趋势 |
| V3 策略，暂停 | 在台架 B 上加入已知曲面落点和变腕高，选中 slope2 | 仿真中怎样改善支撑，以及要付出哪些代价 |

OMI V3 是更早的腕指算法，V6 指手套外观，V5-C 是尚未实施的探触候选。不要用 V3 的接触率解释真机，也不要把修形前的侧视片当成新网格重放。

**接触判断的起点**　看[原片第 194 帧](../local/research/experiments/potato_mesh_165235_v2/right_check/ring.png)，再看[第 417 帧](../local/research/experiments/potato_mesh_165235_v2/right_check/edge.png)。前一处可能是无名指手套短暂擦到，后一处是食指侧的右下缘仍偏瘦。末三轮缺录像。运动完成、关节退让、可见手套相交、碰撞体距离和实际承重是五种不同证据。

## 2. 交接哪些文件

所有相对路径从项目根解析。代码基线为 `tj-ubuntu/wuji-produce-review-20261231` 的 `66dcae8d5b9a2c45e030bc88a41ef7a9c95e9f1a`。此提交用于还原当时的环境。之后新增的分析材料和复核结果单独登记。换机时准备下面三项。

| 材料 | 用途与注意事项 |
|---|---|
| 对应提交的完整仓库 | 包括 `cooking/`、`tools/`、`manifests/`、`ros2/`。即使只跑台架，仍会导入 `ros2/arm_delta_cmd/arm_delta_cmd/wrist_step.py` 中的计算函数。无须启动 ROS 节点 |
| [原始分析包](../local/transfer/analysis_plus_20261231/wuji_analysis_20261231.zip)与[校验文件](../local/transfer/analysis_plus_20261231/wuji_analysis_20261231.zip.sha256) | 来自外层 analysis_plus_20261231.zip。含现场原片、反馈、V6 场景和两个原始 GLB。包内 snapshot.json 的基础提交为 8ab41ac，禁止将包内旧源码覆盖到项目。含设备标识及现场资料，仅在可信设备间传递 |
| [本轮补充包](../local/transfer/real2sim_review_20261231.zip)与[校验文件](../local/transfer/real2sim_review_20261231.zip.sha256) | 新交接文档、实验脚本、标定、修正版网格、重点视频和结果。保留项目相对路径，含实拍片段。省略原始分析包、逐帧渲染缓存、环境和编译库。只读文档可先打开包内的本页 |

现有机器上的 `local/` 受 Git 忽略。只拉代码会缺少上述材料。单独的[网格包](../local/transfer/potato_video_165235_v2.zip)适合做资产交接，打包时尚未加入最新 right_check。原始 core 层已由 97158291031c 更新到 5a297a30a698，extended 为 9b42f85fef30，teleop 为 7520192788ea。若维护已安装的正式工程，先按[资产增量教程](../tutorials/asset_updates.md)核对版本。下面的隔离复核不改正式资产层。

## 3. 还原离线工作目录

以下命令用于 Linux Bash。先把两个 ZIP 及其同名 .sha256 放到可读位置。第一段默认它们仍在原机位置。异机按实际存放位置修改两个目录变量。在含基线提交的仓库根运行，新建工作目录，保留所有现有文件。渲染脚本会在脚本旁写结果，所有重算都在新副本运行。

```bash
set -euo pipefail
unset COOKING_OMI_HARDWARE
repo=$PWD
original="$repo/local/transfer/analysis_plus_20261231"
supplement="$repo/local/transfer"
rev=66dcae8d5b9a2c45e030bc88a41ef7a9c95e9f1a
work=$(mktemp -d /tmp/wuji-real2sim.XXXXXXXX)
echo "$work"
(cd "$original" && sha256sum -c wuji_analysis_20261231.zip.sha256)
(cd "$supplement" && sha256sum -c real2sim_review_20261231.zip.sha256)
git archive "$rev" | tar -xf - -C "$work"
cd "$work"
unzip -nq "$supplement/real2sim_review_20261231.zip"
sha256sum --quiet -c REAL2SIM_SHA256SUMS
export A=local/transfer/analysis_plus_20261231/wuji_analysis_20261231
mkdir -p "$(dirname "$A")" local/research/experiments/flat_hover_01
unzip -nq "$original/wuji_analysis_20261231.zip" -d "$(dirname "$A")"
python3.12 "$A/tools/produce_review.py" --verify
cp -a "$A/local/essential" local/
cp -a "$A/local/research/experiments/flat_hover_01/simulation" local/research/experiments/flat_hover_01/
```

仅本机已具备上述依赖时，第二段可直接借用原环境。异机用 Python 3.12 的独立环境准备下表中的包，设置 `py` 为解释器绝对路径，并将 `extra` 置空。优先使用已有离线环境或本地 wheel。下面的 `A`、`D`、`O` 等变量在后续各段沿用。

| 功能 | 本机已用依赖 |
|---|---|
| 读回与几何 | Python 3.12.7、NumPy 2.5.5、MuJoCo 3.10.0、SciPy 1.18.1、trimesh 4.12.2 |
| 图像与视频 | OpenCV 4.11.0、Pillow 12.2.0、Noto Sans CJK Regular/Bold、FFmpeg 含 libx264、ffprobe、EGL 软件渲染 |
| 几何距离 | g++、Eigen3 头文件，默认路径 `/usr/include/eigen3` |
| 历史海绵实验 | 独立环境使用 MuJoCo 3.15.0。当前回放用 scene.py 提取 V6 手部子树，绕开原整站 XML 中 3.10 不支持的配置 |

```bash
py="$repo/.venv/bin/python"
extra="$repo/local/research/experiments/produce_review_20261231/deps:$repo/local/runtime/learning/food_v2_deps:$repo/local/runtime/real2sim_deps"
export V=local/media/videos/potato_8_compare_v1
export W=local/media/videos/potato_8_compare_v2
export D=local/media/videos/potato_v2_measured
export O=local/research/experiments/potato_mesh_165235_v2
export K=local/media/videos/potato_support_v3
export OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
export MUJOCO_GL=egl LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=2
export PYTHONPATH="$D:$W:.:$extra:$V"
"$py" -c 'import numpy, scipy, mujoco, cv2, PIL, trimesh; print(numpy.__version__, mujoco.__version__, cv2.__version__)'
"$py" -m tools.produce verify
PYTHONPATH="$extra" "$py" "$A/tools/produce_review.py"
PYTHONPATH="$extra" "$py" "$A/tools/produce_video_review.py"
```

原包 `--verify` 应报 4561 个文件。支撑表 42 行、角度表 45 行均应显示 MATCH。三段视频应分别为 289、181、446 帧。归档的 OpenCV 版本与本机不同，首尾特征位移存在约 0.1 px 的差异。完整输入说明见[原始复算教程](../tutorials/produce_review.md)。

## 4. 现场动作是怎样构造的

系统分工见[右臂控制架构](agent/simulation/evolution/wuji2-teleop.md)和[现场交接](agent/simulation/chronicles/2026-12-31-produce-load.md)。下面仅解释已有代码及日志，不启动任何控制入口。

| 层 | 源码 | 如何读 |
|---|---|---|
| 预摆 | [C+](../cooking/real/poses/cplus.py) · [V5-B](../cooking/real/orange_profile.py) | 先取标准腕姿的竖直方向，分别对食、中、无名指做逆解。高度目标相对 C+ 为 −2、+6、−1.5 mm。固定角度差加到预摆和两段换位轨迹 |
| 步态 | [cplus_gait.py](../cooking/real/cplus_gait.py) · [cplus_position.py](../cooking/sim2real/cplus_position.py) | 固定腕向，分两半轮内插抬指、平移、落指。先食指换位，中指与无名指支撑，再换角色。每半轮腕退 2.5 mm，换位指相对手腕同向补 2.5 mm，支撑指反向补偿。理想情况下换位指相对桌面走 5 mm。整轮手型回到预摆，退距由手腕累积 |
| 操作与时序 | [cplus_control.py](../cooking/real/cplus_control.py) · [cplus_height.py](../cooking/real/cplus_height.py) · [cplus_once.py](../cooking/real/cplus_once.py) | 历史操作为 RB 保持、A 预摆、LB 换速、方向键调高、X 单轮、Y 高位回位。轮内腕高不变，整轮后可再调高，累计最多十轮。松 RB 停发并申请右手失能，不自动抬手 |
| 参数核查 | [orange_trial.py](../cooking/real/orange_trial.py) | 现场采用 4 mm 抬指、1.5 倍动作档、旧 MIT 的 20 轴 Kp 5 与 Kd 0.1。SCALES 只描述模拟相对增益。无在线逐指触觉，不能直接把增益乘角差当作牛顿或压力 |

**日志映射。** 以 [RUNS](../tools/produce_review.py) 为准。输入相对 `$A/local/research/recordings/omi_right/`。文件名含 fruit 不能证明发生接触。16:50 土豆记录为 `control_orange_fruit_x_1798707015843375679.json`，对应原片 `$A/videos/飞书20261231-165235.qt`。A 为 15:58 悬空单轮，B 为 16:38 悬空两轮，O 为 16:06 橘子三轮，P 为 16:50 土豆八轮。

**误差复算。** 按 cycle 和 half 分组。手部角度为弧度，法兰位置为毫米，host_ns 为纳秒。先读反馈再发命令，动态角差用本帧 hand_rad 减上一帧 hand_target_rad，每轮首帧用对应预摆末目标。三指零基切片依次为 4:8、8:12、12:16。按[指腹高度计算](../cooking/real/hand_clearance.py)在同一实测法兰姿态下计算实际角与参考角对应的最低点高度差。取各自计划支撑横移窗口中位数，再减 B 两轮中位数的均值。用 A 检查敏感性。回放时始终用实际角度，参考目标只参与误差核查。

## 5. 实测回放的场景、变换和数据流

1. **输入和骨架**　`$D/scene.py` 从 `local/research/experiments/flat_hover_01/simulation/v6.xml` 抽取 r_mount 子树、V6 蒙皮和指甲盖。按名称核对 20 个关节，mocap 驱动安装座，写入手指实测角后调用 mj_forward。法兰已包含 7 轴运动的结果，不再把 7 轴位移重复加到手上。
2. **坐标系**　SDK 基座 +Y 为竖直。取平掌悬停 01 的法兰局部 −Z 在桌面水平投影的单位向量 back。将 back × up、back、up 作为矩阵 S 的三行，得到回放系的横向、退腕、竖直。安装旋转仅使用一次 [palm_rotation](../cooking/real/wuji_mount.py)。法兰位置和 3D 网格计算以 mm 表达，写入 MuJoCo 时除以 1000，四元数顺序为 wxyz。
3. **腕姿**　场景起始腕位置约为 (−14.712, 120.398, 99.958) mm。令 M 为 S 乘已做安装变换的实测旋转，r 为 (3, 0.25016, −28.5) mm。腕位置为起点加 S 变换后的法兰平移增量、(M−M₀)r 和 16.5 mm 乘法兰局部 Z 方向增量的回放系分量。安装座位置还要减去 Mr。16.5 mm 来自静态外观假设，仅影响旋转引起的位移。
4. **时钟**　`track.py` 提取垫面特征和四指甲盖，`timing.py` 根据前三指二维速度对齐前三轮。日志相对秒约为原片帧号除以 30 再加 0.388。只接受相邻日志间隔小于 30 ms 的帧。有效零基帧为 0～50、87～148、176～237、269～330、356～417。复现用平移和手角线性插值、旋转 Slerp。镜头无硬件同步，禁止跨等待段补动作。
5. **外观与机位**　`cal.py` 和 `refine.py` 用指甲及手套轮廓估机位，`camera.npy` 的顺序为方位角、俯角、滚转角、局部像素尺度、焦距像素、参考投影 u/v、土豆平移三分量和偏航角。当前土豆平移约 (−0.47, +0.18, +0.014) mm，偏航约 15.38°。它以实测回放场景为基准，不能再次叠加台架 B 的平移。稳像只平滑缩放和转角，保持垫面标记位置，不平滑关节反馈。
6. **食材与接触**　`$W/shape.py` 从 core 读原始 GLB，默认取匹配路径中的首个土豆，新增样本前应显式锁定 001。修形版本保存在 `$O`，文件名为 `potato_video_v2.glb`、`potato_geometry.glb`、`potato_video_v2_mm.stl`，分别对应调色、保留原色和毫米几何。碰撞体用末节与指腹外壳的凸包计算三维非负距离。针织层、防滑点和甲盖另做表面竖直差。只有检验外观才使用手套顶点，不能拿画面交叠量代替实测力。

## 6. 接手后的最小验证

先读补充包内冻结的 camera.npy、tracks.npz、times.npz、修形 geometry.npz 和接触明细。在上面的隔离目录继续执行。下面会重建本地距离库、重算关节投影、原网格与修形后间隙、手套外层和三角面复核，无需生成影片。

```bash
side="$D/side_top"
g++ -I/usr/include/eigen3 -O3 -shared -fPIC "$side/gap.cpp" -o "$side/gap.so"
g++ -O3 -shared -fPIC "$side/surface.cpp" -o "$side/surface.so"
"$py" "$D/audit.py"
"$py" "$side/check.py"
"$py" "$O/contact.py"
"$py" "$O/right_check/ring.py"
"$py" "$O/right_check/exact.py"
```

| 验收项 | 预期结果 |
|---|---|
| 原始日志 | P 共 8 轮 1662 个采样，实退 39.982 mm。O 共 3 轮 661 个采样，实退 14.994 mm |
| 指甲投影 | 后两轮 124 帧，无名指、中指、食指平均偏差约 1.23、2.22、3.20 px。该组为 audit.py 原配准基准 |
| 修形网格 | 60741 顶点、121478 面、闭合，底面 z=0。后两轮侧边及底部平均偏差约 1.14 px |
| 无名指 | 累计第 5 轮计划支撑段几何间隙中位数约 0.638 mm，针织层重叠索引 455～482。竖直差最小值约 −0.233 mm。表面高度偏置 −0.25、0、+0.25 mm 时重叠采样数为 0、28、98 |
| 末段 | 修形后土豆第 6～8 轮无名指间隙中位数约 3.35、5.44、7.53 mm。对照[逐轮小表](agent/simulation/chronicles/potato-real2sim/support.csv)和[局部复核表](agent/simulation/chronicles/potato-real2sim/ring.csv) |

**如需从头拟合与重绘。** 在另一个隔离副本依次运行下列命令。保留台架 B 的 cam3.npy 作为初始机位。默认视频按 1× 播放，只保留实拍和反馈都存在的时段。旧脚本的中间产物是慢放，末行将其恢复到每个原片帧只显示一次的速度。

```bash
for s in track timing cal refine kitchen shoot audit; do "$py" "$D/$s.py"; done
"$py" "$D/steady/fix.py"
ffmpeg -v error -n -i "$D/steady/V2-steady.mp4" -i "$D/steady/label-1x.png" \
  -filter_complex "[0:v]select='not(mod(n,2))',setpts=N/(30*TB)[s];[s][1:v]overlay=964:6" \
  -r 30 -c:v libx264 -crf 15 -pix_fmt yuv420p -movflags +faststart -an "$D/steady/rebuild-1x.mp4"
```

- 侧视和俯视沿用原网格。先按最小验证编译库，依次运行 `$D/side_top/` 下的 check、shoot、clocked、skin、movie 脚本。输出 499 帧，30 fps。若更改机位，必须新建缓存目录，已有图像可能被跳过。
- 修形需在稳定版 crop.npz 就绪后，依次执行 `$O/` 下的 data、fit_mesh、asset、contact，随后执行 `"$py" "$O/preview.py" movie` 和 `"$py" "$O/movie.py"`。右缘和三角面图依赖 samples.npz、原版及修正版渲染帧，最后运行 right_check 下的 ring、exact、chart。保留未参与修形的后两轮做同片复核。
- 若仅更换土豆网格，保持 camera.npy、手套和原始角度不动，同时保存新旧轮廓误差和三指间隙。当前侧视脚本读的是原网格。仅替换渲染 OBJ 不会自动更新几何距离计算。

## 7. 动力学和策略构造，独立于复现主线

[orange_roll.py](../tools/real/orange_roll.py) 创建右手 URDF、双滑动关节位置台、水平面和六自由度食材。[cplus_orange_b.py](../tools/real/cplus_orange_b.py) 提供原手型与步态。假设质量 190 g，桌面摩擦 0.5，指果摩擦 0.65，凸包上限 900 顶点，手与位置台采用理想重力补偿。物理步长 0.5 ms，控制周期 5 ms。模拟增益与固件 MIT 未建立换算关系。

- **V2 台架**　`$W/trials.py` 复用 `local/research/experiments/produce_review_20261231/sim.py`。候选 B 将食材相对 V1 向退腕方向移 20 mm、向食指侧移 2.5 mm、偏航 +8°，接近行程从 9 降至 6.8 mm。原网格和场景坐标保持独立于实测配准。B.npz 的 trace 是统计轨迹，qpos 用于重放。
- **V3 候选**　`$K/motion.py` 按三指碰撞体与静置凸包求 0～40 mm 九个落点。预摆无名指横向内收 7 mm。导入 `v3.py` 后，`driver.plan` 由 schedule 接管。对每指接触高度扣除 `graded(.88,1.8)` 给出的目标偏置，均值由腕高承担，余量由指尖雅可比逆解补偿。抬指目标 3.45 mm。依赖已知几何，未用在线接触力闭环。入选参数只对应 slope2。
- **验收**　`run.py` 保存 trace、qpos、ctrl 和 sub。统计接近后的连续八轮，不重置物体。metrics.py 的 no_contact_ms 计算整轮三指同时无接触时长，miss_ms 计算横移时任一指定支撑指缺失时长，drag_ms 计算横移时换位指还在接触的时长。数值接触线为 0.001 N，另记录 0.08 N 对照值，两者都没有实物安全含义。

以下是只读历史策略的离线复算路径。当前复现任务不需要调参。显式区分脚本目录，防止同名的 render.py、check.py 被错误导入。

```bash
g++ -I/usr/include/eigen3 -O3 -shared -fPIC "$K/gap.cpp" -o "$K/gap.so"
PYTHONPATH=".:$extra" "$py" "$K/motion.py"
PYTHONPATH="$K:.:$extra" "$py" -c "from v3 import *; run(('replay',(0,0),.8,'base')); run(('slope2',(0,7),graded(.88,1.8),'all'))"
PYTHONPATH=".:$extra" "$py" "$K/metrics.py" replay ringonly wristonly fixed slope2 fine up05 down05
```

最后一行同时读取交接包中其余六组存档。若要重算这六组，先运行 `"$py" "$K/verify.py"`。本次隔离复验用基线的 cooking、tools、manifests、ros2 和分析包资产，复算 V2 台架与 slope2。V2 轨迹最大绝对差约 1.1×10⁻¹⁶，V3 按 5 ms 窗口无支撑缺失或拖碰，峰值约 0.881 N。完整限制见[阶段记录](agent/simulation/chronicles/2026-12-31-potato-real2sim.md)。

## 8. 继续工作的顺序

1. 先在原片第 194 帧和相邻帧分开显示针织层、防滑点、甲盖、碰撞体及土豆表面。记录无名指最近点所在部件。保持真实关节轨迹不变，不根据期望接触修改动作。
2. 复查第 417 帧右下角。分别改变分割阈值、机位、手套厚度与土豆高度，逐项记录轮廓误差和对接触判定的影响。保留首轮食指退让与模型间隙不一致的反例。
3. 若后续另行授权现场采集，优先补拍完整八轮低角度侧视与俯视，统一时钟，记录物体尺寸与姿态、同腕姿空载、等待段反馈及独立测力。仅凭现有单目资料不能确定亚毫米级压入量。
4. 待复现结论稳定后再讨论 V5-B 改进与 V5-C。继续用中文交接，视频默认 1×，明确标出原片、回放、模拟预测与缺测区间。未经另行授权不连接设备，不下发命令。
