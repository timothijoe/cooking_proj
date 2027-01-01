# 土豆切片仿真与感知交接

**无刀感知更新**　[无名指三角面复核](agent/simulation/chronicles/2027-01-01-ring-real2sim.md)与[甲盖配准、薄皮展示](agent/replay/chronicles/2027-01-01-golden-replay.md)使用同一段实拍。碰撞复核继续使用原 V2 机位和反馈。对比专家策略与五刀调力时，请先看[观测与审计边界](agent/simulation/evolution/potato.md)。

2027-01-01 · 路径以仓库根目录为准 · 分支 `tj-ubuntu/wuji-produce-review-20261231` · 基线 `66dcae8` 后的工作树

**接手先看 [B 方案动态三视角](../local/media/videos/potato_force_b_v2/views/dynamic.mp4)，再看 [固定三视角](../local/media/videos/potato_force_b_v2/views/fixed.mp4)。** 前者看手指交接，后者检查刀与护板的相对运动。两片共用居中严格五刀的同一条轨迹。源码、文档和小清单随仓库交接。换机核对[资产标记](agent/assets/chronicles/2027-01-01-asset-mark.md)和[居中回放的额外依赖](../manifests/asset_sets/potato_force_b_20270101.sha256)。仅拉取 Git 不包含 local 下的模型、轨迹、媒体和实拍资料。

## 1. 当前选用哪一条线

| 目的 | 直接入口 | 适用范围 |
|---|---|---|
| 看 B 调力版的落指、提刀与切断 | [双视角](../local/media/videos/potato_force_b_v2/views/dual.mp4) · [渲染机位](agent/replay/evolution/display.md#土豆五刀机位) · [轨迹目录](../local/research/experiments/potato_force_b_v2/p4/0,0,0/) | MuJoCo，右 Wuji 2.2 扶料，左 Wuji 1 与刀固定握持，G72 随中指移动，腕部用位置台。没有双臂关节真值 |
| 看不同摆放下的动态调力 | [左移、居中、右移同步](../local/media/videos/potato_force_b_v2/force-b.mp4) · [19 组测试](agent/cutting/chronicles/2027-01-01-potato-force-b.md) · [结果 CSV](../local/research/experiments/potato_force_b_v2/results.csv) | 三栏对应三次不同的严格试验。新三视角对应一次试验的多个投影。二者不能混作相机对 |
| 做真机图像与模型对齐 | [实测交接](real2sim-handoff.md) · [无名指与土豆曲面复核](agent/simulation/chronicles/2026-12-31-potato-real2sim.md) | 真机为右手无刀倒手。同步原片仅覆盖前五轮的部分时段，末三轮只有日志。没有这条五刀仿真的同步实拍 |
| 研究仅靠关节反馈估计支撑 | [独立专家方案](design/potato-expert-wrist-hand.md) | 无刀台架。B 调力器直接读模拟接触力，两套输入条件不同 |
| 了解旧版双臂镜头 | [Isaac 左刀九刀](agent/replay/evolution/display.md#左刀三视角) · [23 号 MuJoCo](agent/replay/evolution/display.md#23-号三视角回放) | 历史录像有完整双臂，轨迹、坐标系与本版不同 |

## 2. 目前做到了什么

1. [固定余料五切](agent/cutting/chronicles/2026-12-31-potato-guard.md)引入修形土豆和改型 G72。随后试过一指一刀、随腕护板和两组快退。当前回到中指护板。
2. [提刀重叠](agent/cutting/chronicles/2027-01-01-lift-overlap.md)保留 120 ms 的并行动作。A 先退食指与无名指，再退中指。B 先退食指，再退中指与无名指。旧版快退刀间隔为 1.40 s。
3. [自由土豆](agent/cutting/chronicles/2027-01-01-free-potato.md)加入六自由度余料和切片。七组配对里 B 的水平移动、偏航和材料内刀距最大误差更小，故优先 B。旧自由土豆的完整对照视频带低支撑诊断续跑，不能记成严格通过。
4. [当前调力版](agent/cutting/evolution/guard-guided.md#b-方案逐指调力)用前一控制窗口的三指法向力和手部雅可比调整关节目标，换指卸载，中指在刀板对齐、切下和提起时冻结调力偏置。五刀目标 5 mm，间隔 1.52 s。严格完成从原 B 的 1/19 提到 12/19，开发九组 7 组、追加十组 5 组。物理步长 0.5 → 0.25 ms 后首九组只有 4 组通过。通过标准包含指定支撑指每个物理步至少 0.08 N。仍有早停和接触瞬态敏感问题。
5. 本轮仅调整回放。保留现有正面微侧透视与随动作切换的右上特写，新增正交俯视和正交侧视。三个成片都从原有 NPZ 取值。未更改轨迹、重算动力学、连接设备或训练视觉策略。

## 3. 数据与时间对齐

首选实验目录为 `local/research/experiments/potato_force_b_v2/p4/0,0,0/`。三数依次为横移 mm、纵移 mm、初始偏航增量 °。X 横向，+Y 是退腕进给方向，Z 向上，砧板表面 z=0。控制采样 200 Hz，每次含 10 个 0.5 ms 物理步。下表只适用于该自由土豆格式。

| 数据 | 形状、单位与含义 |
|---|---|
| [trace.npz](../local/research/experiments/potato_force_b_v2/p4/0,0,0/trace.npz) | `qpos[1784,22]` 前两列为位置台 Y、Z 关节位移，单位 m，相对固定台座原点。后 20 列为右手关节角 rad。安装变换与手腕偏移见 [shot 的实现](../tools/potato_cut_video.py) |
| 同文件动作 | `round` 零基刀次，`phase` 动作阶段，`u` 分段进度，换指时 0～100，刀段 0～1。`lift>0` 表示提刀与第一组换指重叠。`knife[:,0:2]` 为刃口 Y、Z，`front` 为护板最前 Y，`gap` 为刀手 Y 投影间距，均为 mm |
| 同文件反馈 | `tips[1784,3,3]` 是食、中、无名指指腹碰撞体中心的世界坐标 mm，不能直接解释为接触点。`force[1784,10,4]` 依次为三指、刀与护板模拟法向力 N。屏显取当前 10 个子步均值。`regulator[:,0:3]` 滤波力，`3:6` 为保存的调力偏置 mm，`6:9` 为积分开关 |
| [slices.npz](../local/research/experiments/potato_force_b_v2/p4/0,0,0/slices.npz) | `poses[1784,6,7]` 前五个槽按切片先后、末槽为余料。每个槽为平移 xyz 米和四元数 wxyz。各块顶点仍以原材料坐标系表达。事件前未切出的槽跟随余料，不能预先标为独立物体。切面材质在达到相应事件时显示 |
| [motion.npz](../local/research/experiments/potato_force_b_v2/p4/0,0,0/motion.npz) | `xy` 为同一个材料原点的水平位移 mm，`yaw`、`tilt` 为相对偏航与倾斜 °。参考是控制采样 99，即 0.50 s。不能直接用不断变化的剩余质心算滑移 |
| [report.json](../local/research/experiments/potato_force_b_v2/p4/0,0,0/report.json) | 严格验收、初始摆放、体积误差、材料内刀距及滑移峰值。切面间距在材料坐标 x=0、z=27 mm 处计算。视频底部位置标尺使用砧板 Y，两者会因食材运动而不同 |

[frames.csv](../local/media/videos/potato_force_b_v2/views/frames.csv) 对应每段 50 fps 录像的零基帧号 j。控制采样 k=4j+3，仿真时刻 (k+1)×0.005 s，视频 PTS=j/50 s。帧号 0 在播放器是 0.00 s，对应仿真 0.02 s。首个切断在仿真 2.48 s。五个事件的 k 为 495、799、1103、1407、1711，对应 j 为 123、199、275、351、427。提刀换指可先看 j=139，此时已完成一刀，画面阶段属于下一刀。

## 4. 感知任务需要先分清的信号

- [cameras.json](../local/media/videos/potato_force_b_v2/views/cameras.json) 保存渲染前的相机配置与四个输入文件的哈希。它描述 MuJoCo 虚拟相机，不能替代实机内外参。原图为 960×720。拼图又做了裁切、缩放和字幕叠加，坐标映射见[回放机位表](agent/replay/evolution/display.md#土豆五刀机位)。
- 成片含当前动作的橙色甲盖、刀次、力条、刀位标尺等可直接泄露标签的提示。动态特写还会按阶段换机位和隐藏护板。做感知基线时建议从 [Camera.shoot](../tools/potato_views.py) 获取固定机位原图，在上色、隐藏部件和文字叠加前保留真实遮挡。光滑表皮只用于显示，可能偏离碰撞网格最多约 1.4 mm。画面交叠不能替代受力证据。
- 区分视觉可见轮廓、碰撞几何、模拟器接触力和真实传感器读数。当前没有与成片配套的独立实机逐指力标签，也没有导出逐像素深度或分割真值。建议先在固定视角核对刀、青色护板、三指、余料和已释放片体的可见范围，明确遮挡、换位和切断前后的实例身份。
- 同一轨迹的三种拼图不能分别用作训练集和验证集。若开展学习实验，可按摆放和独立运行划分，并另列严格中止的样本。动作控制器读取的模拟力、状态字段、初始偏移应单列成评估信号，是否作为输入由具体任务决定。
- [回放复现与验证](agent/replay/chronicles/2027-01-01-potato-views.md)列出脚本和依赖。移动工作区时需额外带上本地轨迹、修形模型、V6 手套、左刀归档和必要 URDF。旧交接包的版本早于调力和机位改动。遵守[项目安全约定](safety.md)，默认离线。
