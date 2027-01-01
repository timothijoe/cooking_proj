# 动态拓扑回放、固定全景与三视角

## 左刀三视角

本页链接指向 [Version 02 本机重算](../../assets/chronicles/2026-12-28-restore.md)。12 月 27 日原片未随交接包迁入。两次运行的逐帧刚体、切断事件和护具交点记录完全一致。

**Version 02 本机复验主片**　[`local/media/videos/wuji21-symmetric/run-20261228-001101/wuji21.mp4`](../../../../local/media/videos/wuji21-symmetric/run-20261228-001101/wuji21.mp4)。[Isaac 九刀入口](../../fastcut/evolution/natural-tilt.md)用[左 Wuji1 持刀、右 Wuji2.2 倒手](../../cutting/evolution/mixed-hands.md#左刀右扶)。从 6.80 s 看第一片切断，10.67 s 看首次换指，21.56 s 看最后一刀。下表八段视频在同一目录，均为本机文件。

| 文件 | 播放时间与帧数 | 看什么 |
|---|---|---|
| [wuji21.mp4](../../../../local/media/videos/wuji21-symmetric/run-20261228-001101/wuji21.mp4) | 22.92 s · 550 帧 | 1600×1060 原速三视角，底部标尺记录各刀位置 |
| [overview.mp4](../../../../local/media/videos/wuji21-symmetric/run-20261228-001101/overview.mp4) | 22.92 s · 550 帧 | 1600×900 固定全景，观察双臂和刀柄 |
| [overview-compare.mp4](../../../../local/media/videos/wuji21-symmetric/run-20261228-001101/overview-compare.mp4) | 22.92 s · 550 帧 | 左为原 MuJoCo 右刀全景，右为 Isaac 左刀全景 |
| [slices.mp4](../../../../local/media/videos/wuji21-symmetric/run-20261228-001101/slices.mp4) | 22.92 s · 550 帧 | 1280×720 独立斜视，检查释放、倾角与留片 |
| [falling.mp4](../../../../local/media/videos/wuji21-symmetric/run-20261228-001101/falling.mp4) | 12.50 s · 300 帧 | 前三片 0.5× 慢放 |
| [fingers.mp4](../../../../local/media/videos/wuji21-symmetric/run-20261228-001101/fingers.mp4) | 7.44 s · 186 帧 | 第三刀后首次倒手 0.125×，标记指尖相对位移，不能当作离板间隙 |
| [contact.mp4](../../../../local/media/videos/wuji21-symmetric/run-20261228-001101/contact.mp4) | 7.00 s · 168 帧 | 最后一刀附近三视角 0.25× |
| [side-contact.mp4](../../../../local/media/videos/wuji21-symmetric/run-20261228-001101/side-contact.mp4) | 7.00 s · 168 帧 | 同段侧视 800×900，检查刀面、护指器与 A 点 |

`fingers.mp4` 为 25 fps，其余为 24 fps。并排全景与[首刀对照图](../../../../local/research/experiments/wuji21-symmetric/run-20261228-001101/comparison43.jpg)单独制作。[swapped.sh](../../../../cooking/fastcut/swapped.sh) 生成其余七段。并排片左侧从 `local/media/videos/proprio43-video/urdf-friction/three_view.mp4` 裁取 `crop=800:450:800:50` 并转为 24 fps，右侧将 `overview.mp4` 缩至 800×450，按播放时间并排。

### 相机与标记

[three_views.py](../../../../cooking/fastcut/three_views.py) 在案板坐标系内固定三个主机位。关掉投影并补光，用浅蓝色深度轮廓区分黑手套指节。土豆表皮统一颜色，切缝显示片界。

- **左侧正交侧视**　800×900，从右手小指侧沿 +X 看向 −X，朝向拇指。中心 Y=36 mm、Z=82 mm，画幅高 204 mm，仰角 0°。近景优先保留接触区，飞离近景的片可从独立斜视确认。
- **右上透视全景**　沿用 [film750.camera](../../../../cooking/cutting/film750.py) 与[原三视角的中央裁切](../../../../cooking/proprio_three_view.py)，关于 Y=0 对称布置相机，方位 137° → 223°，俯仰 −13°，距离 1.24 m，垂直视场 45°。相机位置约 (0.600635, 0.681003, 0.324939) m，目标 (−0.283, −0.143, 0.046) m。1600×900 渲染后缩为 800×450。手指仍可能局部遮挡护指器。
- **右下正交俯视**　800×450，中心 X=1 mm、Y=60 mm，宽 256 mm，画面向右为 +Y，向下为 +X。

**A 点**取右中指护指器 `Guard/g72` 边与刀面 `Cleaver/g196` 有限区域的交点，选择靠近交区中心的一点。在侧视和俯视用金色空心小圈标 A。分离时 `point_m` 为空，不画圈。此次 199/550 帧有交点，九个切断帧均有。几何相交不能说明接触力大小。见[机位演变](../chronicles/2026-12-27-mirrored-views.md)和[逐帧记录](../../interfaces/data-formats.md#左刀九刀数据)。

## 新机录像

项目根为 `~/chop_wok_ws/cooking_proj/`。下列 MP4 仅保存在新机，Git 检出不包含视频。两段内容展示不同任务。

| 录像路径（相对项目根） | 画面与时长 | 观察位置 |
|---|---|---|
| `local/media/videos/client-replay-118cbcd/isaac/fastcut.mp4` | RTX 固定机位，960×600，24 fps，288 帧，12 s | 2.5 和 6.5 s 同步切割，9 s 松夹 |
| `local/media/videos/client-replay-118cbcd/video/three_view.mp4` | EGL 左侧视、右上全景、右下俯视，1600×1060，25 fps，672 帧，26.88 s | 43 号九刀仿真 22.88 s，片尾附首次倒手慢放 |

在 `local/research/experiments/client-replay-118cbcd/` 下核对以下文件。

- Isaac 的 `isaac/report.json` 给出刀次与网格检查。同目录的 `body_trace.json`、`events.json` 和 `frame_index.json` 对齐刚体、事件与画面。
- MuJoCo 的 `mujoco/report.json` 对应 `mujoco/rollout.npz`。用 `video/video_report.json` 查看源轨迹哈希、机位布局和慢放窗口。核对物理时序时使用仿真时间。

[录制过程与 SHA-256](../chronicles/2026-12-27-videos.md) · [本机环境](../../assets/evolution/storage.md)

## 历史回放基线

`cooking` 使用同一模型的新 `MjData` 回读 qpos、qvel。`cooking.cutting` 用 [run.save](../../../../cooking/cutting/run.py) 另建固定拓扑的显示场景，原始主体的不同版本、每个新片分别保留网格。按 `names` 映射 `poses`，未出现或已退役者的显示位置 Z = −2 m，显示体不参与碰撞。检查“块数”时排除示意刀和隐藏体。

[replay](../../../../cooking/__main__.py) 在 GUI 中按墙钟索引循环，关闭窗口退出。普通视频每四个记录采样一次。750 的普通全景由 [film750.py](../../../../cooking/cutting/film750.py) 按时间戳选帧，25 fps，1280 × 720 画面加上下信息条，文件为 1280 × 840。相机方位角 137°、俯角 13°、距离 1.24 m、注视点 (0.15, 0.143, 0.276) m。机位相对躯干正面偏约 9°，全程同一全景，不插入特写。

19 与 20 的物理记录相同，20 号视频为 946 帧、37.84 s。视频长与 37.83 s 仿真时长受帧采样影响。旧回放重新启动会使用当前机位代码。看当时镜头请看保存的 MP4。`grip_check.json`、`posture_check.json` 属于阶段性离线量测，不由常规 CLI 自动生成。已观察视频，未逐平台验收 Viewer。

22 号沿用同一机位。底栏显示分组、退腕次数和动作阶段，右上角从第二刀起显示土豆中心线切面间距。见[护指跟刀](../../cutting/evolution/guard-guided.md)。

## 23 号三视角回放

用 `--replay DIR --contact-view` 读取护指跟刀记录的 display.xml、rollout.npz 和 report.json，输出同目录下的 contact.mp4，原有 demo.mp4 保留。每 40 ms 选择时间戳不晚于目标时刻的最后一条记录，分割同刻优先显示更新后的网格。三幅画面共用同一个 MuJoCo 状态。

| 画面 | 机位与用途 |
|---|---|
| 左侧 | 从刀尖向刀柄看，方位角 180°、仰角 0°，观察横向接近和撤离。 |
| 右上 | 保留正面微侧全景，观察两臂姿态和倒手节奏。 |
| 右下 | 方位角 180°、仰角 −90°，俯看刀身、护指器和指尖。 |

两幅近景采用正交投影，中心为 (0.434, −0.025, 0.304) m。仅在绘制近景时将护指器高亮为青绿色。回放执行 `mj_forward` 后，对 blade 和 shield 间距离非正的接触点，按世界 YZ 和 YX 坐标分别投影画金圈。回放不重新积分，金圈不能显示力的大小。物理子步的受力统计见[验证记录](../../../verification.md)。

## 28 号换指与退腕的判读

青绿色字幕按 lift_window_steps 标记提刀和退腕同时执行的指令窗口。实际位移查 overlap.npz。三刀后的完整换指另看 rollout.npz 的 phase、qpos 和 loads_n。按模型正向运动学还原指腹标记点，结合三指载荷区分短距离横移和落指后调力。25 fps 视频不足以逐步核验 100 Hz 控制，详见[换指耗时与复测](../../cutting/chronicles/2026-12-24-reseat-review.md)。

## 形成过程

- [整颗土豆实验整理](../chronicles/2026-12-24-reproductions.md)
- [从分散目录到桌面编号](../chronicles/2026-12-24-index.md)
- [增加刀面与护指器同步回放](../chronicles/2026-12-24-contact.md)
- [23 号阶段版本总结](../chronicles/2026-12-24-version-23.md)

[返回当前摘要](../current.md)

## 土豆五刀机位

[感知交接](../../../perception-handoff.md) · [三种成片与复算](../chronicles/2027-01-01-potato-views.md) · [机位定义](../../../../tools/potato_views.py) · [相机参数](../../../../local/media/videos/potato_force_b_v2/views/cameras.json)

当前 B 调力版的两个画面命名为**双手协同全景**和**动作特写**。后者按阶段切换，不能按同一投影做连续跟踪。新增**刀路俯视**和**刀与护板正侧视**。所有画面共用同一仿真状态，橙色指甲标出计划换位组。

| 机位 | 投影及方位角、俯仰角 | 目标点 mm | 用途 |
|---|---|---|---|
| 双手协同全景 | 透视 125°、−24°，距离 555 mm | −55, 2, 105 | 保留当前正面微侧机位，观察左刀与右手节奏 |
| 动作特写 · 表皮近景 | 透视 128°、−12°，距离 168 mm | 0, 0, 39 | approach 观察接近和表皮 |
| 动作特写 · 换指近景 | 透视 104°、−9°，距离 165 mm | 0, −5, 61 | ready、index、pair、hold、align 在此窗隐藏护板，观察三指交接 |
| 动作特写 · 刀板侧视 | 透视 180°、−9°，距离 257 mm | 0, −10, 62 | down、up 观察护板贴刀 |
| 刀路俯视 | 正交 180°、−90°，原图高 180 mm | 0, −14, 65 | 观察进给、护板朝向和片体落点，画面向右为 +Y |
| 刀与护板正侧视 | 正交 180°、0°，原图高 210 mm | 0, −7, 90 | 从刀尖向刀柄方向，观察刃高、刀板间隙和切断 |

**画面位置**　透视垂直视场为 32°。所有相机原图 960×720。下表按像素给出合成版内的左上角 (x, y) 和输出宽高。按中心裁切的机位先取原图裁框，再缩放。原图身份与接触信息在叠字区域不可恢复。

| 版式 | 全景 | 特写或正侧视 | 俯视 |
|---|---|---|---|
| 双视角 | (16,96) 960×720 | 动作特写 (992,96) 592×444 | 无 |
| 动态三视角 | (16,70) 960×720 | 动作特写 (988,70) 596×447 | (988,529) 596×405，原图取 (0,34) 960×652 |
| 固定三视角 | (804,70) 568×426 | 正侧视 (16,70) 776×864，原图取 (156,0) 647×720 | (804,508) 780×426，原图取 (0,98) 960×524 |

固定三视角沿用以前的布局，侧视和俯视都保留护板。俯视单独降低照明，防止砧板和切面过曝。旧版九刀的 A 点几何交点没有迁入本片。三视角底部的黄色点表示当前刀位，青色数字按切断事件出现。

## 无刀实测与带刀仿真的画面选择

- **复核真实手型或接触**　按 [V2 实测交接](../../../real2sim-handoff.md)取原相机、同步片段和手部反馈，按[无名指三角面复核](../../simulation/chronicles/2027-01-01-ring-real2sim.md)检查位置敏感性。末三轮缺同步录像。
- **检查指甲轮廓和材质**　看[暖黄薄皮版](../chronicles/2027-01-01-golden-replay.md)。展示相机和甲盖参数与原 V2 配准分开。跟踪点和显示轮廓不能直接换算压力。
- **检查双手协同与进给**　看[三视角五切](../chronicles/2027-01-01-potato-views.md)。固定版保持可见护板，动态版近景按阶段切换。三种合成片都带标记，感知实验应明确输入图像来自哪个阶段和机位。
