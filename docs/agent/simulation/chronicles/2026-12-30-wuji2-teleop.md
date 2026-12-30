# 2026-12-30 · Wuji 2 右手遥操作仿真

[如何选坐标系、旋转中心和轴](../evolution/wuji2-teleop.md) · [实测起姿](2026-12-30-flat-hover-01.md) · [源码与结果校验清单](wuji2-teleop/SHA256SUMS)

**主要发现**　手腕下倾时，手腕水平系可以保持平移高度。绕中指尖转动可以保留指定点的位置。若还要让手腕等高左右转，转轴应穿过该点并垂直桌面。中指本身可以倾斜。

| 录像 | 观看提示 |
|---|---|
| [六向平移全景，27.24 秒](../../../../local/research/experiments/wrist_frames_01/wrist-frames.mp4) | 开头是下倾准备动作，随后按前、后、左、右、上、下依次演示。平移 2 倍速 |
| [中指尖特写，36.48 秒](../../../../local/research/experiments/wrist_frames_01/wrist-closeup.mp4) | 同一批仿真帧放大，按原速播放。侧视虚线是指尖标记的起始高度 |
| [手腕与指尖两个旋转中心，24 秒](../../../../local/research/experiments/wrist_pivots_01/wrist-vs-tip.mp4) | 0、8、16 秒分别开始俯仰、侧倾、左右转。橙点为手腕，绿点为指尖 |
| [固定中指尖换旋转轴，32 秒](../../../../local/research/experiments/fingertip_axes_01/fingertip-axes.mp4) | 前三段顺序同上。24–32 秒单独比较桌面竖直、手背法向和中指末节方向 |

## 控制变量

- 从 [平掌悬停 01 的 27 个关节角](../../../../cooking/real/poses/flat_hover_01.json)载入 [V6 场景](../../../../local/research/experiments/flat_hover_01/simulation/v6.xml)。右臂为 M6Lite750 B，右手为 Wuji 2。为留出下移空间，绕腕前 100 mm 处的水平左右轴向下转 20°。这是仿真准备姿态，保留原始手型和存档。
- 三组共用准备结束时的姿态。手掌前方的水平投影相对本体向左约 72.5°，手背法向偏离竖直 20.05°，中指末节偏离竖直 16.02°。仿真世界 +Z 向上，对应 B 臂 SDK +Y。
- 合成手柄输入为 10 Hz，七轴逆解和正运动学按 200 Hz 采样。每条测试 4 秒，共 801 个样本，录像在端点另加停留。20 个手指关节固定。检查关节限位、回位和右侧模型活动接触。全程悬空，未连接设备、启动 ROS 节点或修改真机控制。
- 只比较几何路径。位置数值是相对本段起点的变化，升高为正。位移为到起点的三维直线距离。海绵顶面高度按水平面计算，不代表真实接触或间隙测量。

## 一、平移时改变坐标系

右摇杆控制前后左右，十字键上下控制升降。每次以 10 mm/s 走 20 mm 再原路返回。以下各列按本体前、左、上分解，单位为 mm。反向动作取相反数。

| 输入 | 本体固定 | 跟随手腕 | 手腕水平 |
|---|---|---|---|
| 前进 | 20.00，0，0 | 5.65，17.92，−6.86 | 6.01，19.07，0 |
| 向左 | 0，20.00，0 | −19.06，6.05，0.10 | −19.07，6.01，0 |
| 向上 | 0，0，20.00 | 2.16，6.51，18.79 | 0，0，20.00 |

手腕系向上时还产生了 6.86 mm 水平位移。手腕水平系的四个水平动作高度变化均小于 0.001 mm。这里跟踪中指末端传感器坐标原点。纯平移时各点的位移相同。

[前进定格](../../../../local/research/experiments/wrist_frames_01/forward.jpg) · [六向结果](wuji2-teleop/translation.json) · [轨迹](../../../../local/research/experiments/wrist_frames_01/replay.npz)

## 二、固定手腕水平系，改变旋转中心

两组输入和手掌朝向逐帧相同，每段按 0° → +10° → −10° → 0° 变化，角速度 10°/s。指尖点取起始时中指末节与指端传感器碰撞网格的最低顶点，后续始终跟踪该点。腕部取模型的 `r_mount` 原点。

| 转动 | 固定手腕时指尖最大位移 | 固定中指尖时手腕最大位移 |
|---|---:|---:|
| 俯仰 | 32.06 mm | 32.06 mm |
| 侧倾 | 20.91 mm | 20.91 mm |
| 左右转 | 24.37 mm | 24.37 mm |

向下俯仰 10° 时，固定手腕让指尖下降 22.43 mm，手部碰撞网格最低点距海绵顶面所在平面约 2.87 mm。固定指尖则让手腕上升 22.43 mm。32.06 mm 是三维位移，22.43 mm 只是竖直分量。

[俯仰定格](../../../../local/research/experiments/wrist_pivots_01/pitch.jpg) · [中心对照结果](wuji2-teleop/pivots.json) · [轨迹](../../../../local/research/experiments/wrist_pivots_01/pivots.npz)

## 三、固定中指尖，改变转轴

输入角度和节拍沿用第二组。下表是每种输入下手腕离起点的最大距离。俯仰绕各自左轴，侧倾绕前轴，左右转绕上轴。

| 输入 | 基础坐标系 | 手腕坐标系 | 手腕水平坐标系 |
|---|---:|---:|---:|
| 俯仰 | 22.56 mm | 32.06 mm | 32.06 mm |
| 侧倾 | 30.92 mm | 11.34 mm | 20.91 mm |
| 左右转 | 24.37 mm | 30.05 mm | 24.37 mm |

本起姿里手腕左轴几乎水平，所以后两组俯仰接近。基础系和手腕水平系的左右转完全相同。额外对照只更换左右转的轴向，未定义第四套完整坐标系。

| 通过指尖的转轴 | 轴偏离竖直 | 手腕位移峰值 | +10° 时腕部升降 | −10° 时腕部升降 |
|---|---:|---:|---:|---:|
| 桌面法向 | 0° | 24.37 mm | 0 mm | 0 mm |
| 手背法向 | 20.05° | 30.05 mm | −0.58 mm | −1.22 mm |
| 平行于中指末节 | 16.02° | 29.04 mm | +1.39 mm | −2.73 mm |

末节轴由模型中指名义指端指向末端关节中心，经过选定的指尖点作平行线。沿它旋转时，末节方向保持不变。绕桌面法向转时，末节倾角保持不变，水平朝向会转动。全部十条轨迹的固定点漂移均低于 0.001 mm，此数值仅反映逆解的几何一致性。

[转轴定格](../../../../local/research/experiments/fingertip_axes_01/distal.jpg) · [轴向结果](wuji2-teleop/axes.json) · [轨迹](../../../../local/research/experiments/fingertip_axes_01/axes.npz)

## 离线复现与校验

分支 `chop_wok_version_02_branch_tj_ubuntu`，基础提交 `1e8a937`，实验包含未提交文件。[本地源码快照](../../../../local/research/experiments/wuji2_teleop_docs_01/source.tar.gz)保存三组计算、测试和渲染脚本。场景及其 assets、运行环境、轨迹、视频单独保存在本机。仅取 Git 仓库时可以先看本文和三份 JSON。校验清单中的路径相对项目根目录。

从项目根目录执行以下命令。计算使用 Python 3.11.18、NumPy 1.26.4、MuJoCo 3.15.0。保留原件，每次生成新目录。

```bash
set -e
export PYTHONPATH=. OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MUJOCO_GL=egl
P=local/runtime/sponge_v1/bin/python
out=$(mktemp -d /tmp/wuji-teleop.XXXXXX)
echo "$out"
"$P" -m cooking.sim2real.wrist_frames "$out/wrist_frames_01"
"$P" -m cooking.sim2real.wrist_pivots "$out/wrist_pivots_01"
"$P" -m cooking.sim2real.fingertip_axes "$out/fingertip_axes_01"
.venv/bin/python -m pytest -q tests/test_wrist_frames.py tests/test_wrist_pivots.py tests/real/test_wrist_level.py
```

本次在新目录复跑，三份 NPZ 和三份 JSON 与原件逐字节一致，六项测试通过。第三组手腕水平系逐帧复现第二组固定指尖结果。四段视频完整解码，依次为 681、456、600、800 帧。可在原始工作树执行 `sha256sum -c docs/agent/simulation/chronicles/wuji2-teleop/SHA256SUMS` 复核存档。

- [平移实现](../../../../cooking/sim2real/wrist_frames.py)输出 `replay.npz`。数组 `motion` 按坐标系、六个方向、时间、字段排列。每行依次是右臂 7 角（rad）、中指传感器原点和腕部位置（世界系 mm）。
- [旋转中心对照](../../../../cooking/sim2real/wrist_pivots.py)输出 `pivots.npz`。数组 `samples` 按动作、中心、时间、字段排列。每行依次是右臂 7 角（rad）、输入角（°）、腕部位置、指尖点位置、手部和中指最低点相对海绵顶面高度，长度单位 mm。
- [旋转轴对照](../../../../cooking/sim2real/fingertip_axes.py)输出 `axes.npz`。例如 `yaw_distal` 在上述 16 列后增加末节方向三分量和末节倾角（°）。`axis_yaw_distal` 是世界系单位轴，单独的 `tip` 向量以 m 存储。

## 后续验证

固定同一个指尖点仍允许其他指尖和护板移动。下一步可在[海绵接触仿真](2026-12-30-flat-hover-walk-01.md)中单独检查支撑力、切向滑移、腕部行程和[护板](../../cutting/evolution/wuji2-guard.md)扫过的区域。当前结果不能用于推断接触稳定性、刀板间隙或真机跟踪误差。
