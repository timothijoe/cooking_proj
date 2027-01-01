# 2027-01-01 · B 方案逐指调力与光滑表皮

[三种摆放同屏](../../../../local/media/videos/potato_force_b_v2/force-b.mp4) · [居中双视角](../../../../local/media/videos/potato_force_b_v2/center/potato-5.mp4) · [19 组验收](../../../../local/media/videos/potato_force_b_v2/placements.png) · [数据表](../../../../local/research/experiments/potato_force_b_v2/results.csv) · [表皮对照](../../../../local/media/videos/potato_force_b_v2/peel.jpg)

[原版](2027-01-01-free-potato.md)源码、输出和文档已做[本地快照](../../../../local/transfer/potato_free_v1_20270101.tar.gz)，内附 SHA256SUMS。需要另备原项目的模型和运行环境。所有工作均为离线仿真。

## 控制与测试边界

沿用自由刚体、B 组食指先走、刀板接触约束及 120 ms 重叠。规划器仍用名义土豆形状和摆放生成腕指参考。实验只改真实模拟体的初始横移、纵移和相对偏航，未把各组偏移输入调力器。模拟三指法向力每 5 ms 反馈一次，采用上一个窗口的均值。指腹调整量有上限。关节实际角与几何雅可比负责把当前下压偏置转换成目标角修正。中指在对齐、下刀和提刀时冻结偏置。换指过程中暂时撤除移动指的正向下压补偿，落指时恢复。录像中的偏置曲线显示控制器保存的校正量，不能直接当作指腹的世界位移或实测力。

- 对照保留逐物理步的 0.08 N 支撑门槛、横移拖碰、刀板卸载和接触检查。**未使用诊断续跑**。通过指连续完成五刀且各检查未触发，刀距误差独立列出。原版在上一轮的五刀对照片使用过诊断续跑，不能按严格通过计。
- 仿真接触力可直接读取。没有训练学习策略，也未解决真实手套的力估计。结果仅对应单颗土豆和约定的切割载荷。试验使用模拟位置台与握刀约束。
- 半轮抬指、平移、等待、落指、稳定分别为 60、65、10、90、55 ms，抬指偏置从 3.65 调到 4.25 mm。半轮从 220 增至 280 ms。单刀间隔 1.40 → 1.52 s，五刀含起落共 8.92 s。单独套用新时序和抬指高度、不调力时首九组 0/9 通过。

## 结果

0.5 ms 步长下，首九组开发对照中原版 1/9，入选调力 7/9。另十组原版 0/10，调力 5/10。合计原版 1/19，调力 12/19。仅为指定摆放的通过计数。中间方案曾调整增益、压入范围、抬指时序和预压。扩大最大下压量与普遍提高目标力都没有改善整组结果。入选方案统一使用同一参数。物理步长减半复算首九组，调力仅 4/9 通过，其中左右各 2 mm、居中、偏航 +2° 都通过。

| 初始横移 | 最大水平滑移 | 最大偏航 | 最大刀距误差 | 初始压稳后食指 / 无名指偏置 |
|---|---:|---:|---:|---:|
| −2 mm | 0.332 mm | 0.264° | 0.223 mm | +2.33 / 0.00 mm |
| 0 | 0.329 mm | 0.412° | 0.176 mm | +1.31 / +0.48 mm |
| +2 mm | 0.266 mm | 0.193° | 0.222 mm | +0.28 / +1.34 mm |

失败中，横移 −3 mm 在起始支撑阶段中止。其余六组在第三或第四刀之后发生低支撑，包括纵移 ±3 mm、纵移 +2 mm。对比旧版居中诊断轨迹，调力后完成了严格五刀，但滑移、偏航和刀距误差没有全面降低。后续应检查切割分块前后的受力瞬态、落指冲击和饱和，避免直接放宽验收门槛。

## 表皮

只改变显示网格。对原模型按材料坐标平滑半径场，改动限于 1.4 mm 内，底部逐渐减弱到零。降低高频色斑与颗粒、柔化反光，保留轻微芽眼。切片仍共享同一纹理坐标，隐藏内部面直到切断。仿真碰撞、质量、惯量及切割几何沿用原模型，画面不可用于判断亚毫米接触。

## 复算

使用[原版环境](2026-12-31-potato-guard.md#复算)，在仓库根目录运行。下方三路输出对应归档 p4。替换横纵坐标及相对偏航可按数据表复算其他组。去掉 --force 回到原时序，用 --retimed 只换时序和抬高量，追加 --fine 使用 0.25 ms。严格失败会中止，并写 stop.json。历史试验另存逐次 run.log。

```bash
name=potato_b_$(date +%Y%m%d_%H%M%S)
exp=local/research/experiments/$name
vid=local/media/videos/$name
for spec in '-2 left' '0 center' '2 right'; do
  read -r x label <<<"$spec"
  src=$exp/$x,0,0
  .venv/bin/python -m tools.potato_free "$src" index --xy "$x" 0 --yaw 0 --force
  .venv/bin/python -m tools.potato_cut_video "$src" "$vid/$label"
done
.venv/bin/python -m tools.potato_force_video "$exp" "$vid"
.venv/bin/python -m tools.potato_peel "$vid/peel.jpg" --smooth
.venv/bin/python -m pytest -q tests/test_potato_force.py tests/test_potato_free.py tests/test_potato_cut.py tests/test_wrist_sync.py
```

[调力代码](../../../../tools/potato_force.py) · [表皮](../../../../tools/potato_peel.py) · [同步对照](../../../../tools/potato_force_video.py)。34 项测试通过，居中重算的 1784 帧与入选轨迹一致。四段视频均已解码检查。
