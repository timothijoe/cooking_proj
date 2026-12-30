# 平掌悬停 01 · 右手在当前海绵上的两轮倒手

[正面和斜侧视频](../../../../local/research/experiments/flat_hover_walk_01/even.mp4) · [四个手型](../../../../local/research/experiments/flat_hover_walk_01/hand_shapes.png) · [原姿态悬空对照](../../../../local/research/experiments/flat_hover_walk_01/air.mp4) · [十组比较](../../../../local/research/experiments/flat_hover_walk_01/comparison.csv) · [独立离线回放包](../../../../local/research/experiments/flat_hover_walk_01/flat_hover_walk_01.zip)

从 [16:55 平掌悬停 01](2026-12-30-flat-hover-01.md) 复现 [OMI V3](2026-12-29-wuji2-handoff.md)。保留 B 臂安装、实测腕部朝向、相机拟合的海绵初始位置、厚垫和左侧姿态。未连接设备，未改变标准参考姿态或控制参数。左侧关节每个子步复位到存档，刀具道具只作外观，局部视图隐藏左侧。无切菜动作。

## 动作与手型

以当次 SDK 法兰旋转和手指角计算三指轨迹，保留安装补偿。沿 B 臂 SDK +Z 后退，在桌面系约为 (0.9874, −0.1584, 0)。每半步腕移 2.5 mm、抬腕 1.625 mm。X 食指抬起后退，Y 中指和无名指一起抬起跟上。每次换位目标抬高 8 mm、后退 5 mm，落下后下探 2 mm 并回位。每轮 6.5 秒，共两轮。悬空时从实测起点直接运行，两轮后三指均后退约 10 mm，未接触海绵。

原姿态中指在边缘附近，无名指在外。接触版单独加入约 3.4 秒准备。保持腕部朝向，模拟向海绵中心横移，调整各指高度后下降。入选方案 [even](../../../../local/research/experiments/flat_hover_walk_01/even.json) 的腕部准备偏移在 SDK 系为 (−39.3, −52.12, 0) mm。以碰撞体最低点计算，准备阶段相对手腕将食指降低约 2.51 mm、中指抬高约 4.27 mm、无名指抬高约 0.80 mm。小指第一关节减少 0.14 rad 留空，拇指保持原角度。偏移只用于模拟，与实测标准姿态分开。

## 接触结果

MuJoCo 3.15.0，V6 外观、Beta2 碰撞体、自由变形海绵。七轴逆解配合 200 Hz 参考和 2 kHz 动力学。沿用前一次 0.08 N 仿真支撑比较线。九组接触中，balanced、even、firm、trim 均满足两轮全段支撑力 5 ms 均值超过比较线、横移时移动指无指端负载、拇指小指无指端负载。even 在这四组中海绵节点均值的水平漂移最小，峰值 1.62 mm。空载对照中海绵也漂移了 0.33 mm，未扣除。

| 半步 | 换位指上升峰值 mm | 留在海绵上的每指最小模拟力 N |
| --- | --- | ---: |
| 第一轮 X | 7.68 | 0.101 |
| 第一轮 Y | 7.79 / 7.80 | 0.112 |
| 第二轮 X | 7.73 | 0.096 |
| 第二轮 Y | 7.75 / 7.81 | 0.162 |

Y 栏按中指、无名指顺序。指尖标记的上升量相对各半步起点，含海绵回弹。支撑指 0.5 ms 原始子步最小值 0.089 N。两轮末食指、中指、无名指分别后退 10.01、9.90、10.02 mm。仅比较两轮。材料、伺服和装配未标定，接触深度与承力对手型很敏感，不能按这些偏移量直接操作真机。

## 本机复核

在工程根目录运行。加 `--check` 复核六个时刻的三指正运动学，加 `--air` 看悬空对照。默认可拖动视角，空格暂停，1 到 4 定格，S 切换四分之一速。场景和轨迹存放在本机 local 目录。

```bash
env -u COOKING_OMI_HARDWARE local/runtime/sponge_v1/bin/python local/research/experiments/flat_hover_walk_01/inspect_walk.py
```
