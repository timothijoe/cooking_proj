# 750 混合双手、虎口与双肘

## Wuji 1 左手握刀参考角

要在仿真里看一组完整握姿，先用[姿态 JSON](../chronicles/wuji1-left-32/Wuji1-left-pose.json) 的 `representative_frame_rad`，对应[第五刀下刀的 14.95 秒](../../../../local/research/experiments/wuji2_left_knife_32/preview-14.95.png)。下表汇总 32 号左手拟合回放中下刀、切开、提刀共 861 个采样，每个关节单独取中位数，单位为度。各列按左手 URDF 的 `joint1` 至 `joint4` 排列。

| 手指 | J1 | J2 | J3 | J4 |
|---|---:|---:|---:|---:|
| 拇指 | 39.4 | 33.1 | 21.7 | 12.9 |
| 食指 | 34.5 | 16.7 | 81.2 | 61.5 |
| 中指 | 57.2 | 14.7 | 76.6 | 58.9 |
| 无名指 | 59.8 | 8.9 | 81.2 | 58.4 |
| 小指 | 65.8 | 7.0 | 79.1 | 82.0 |

**左右手转换**　指序从 `left_finger1`（拇指）到 `left_finger5`（小指）。用右手姿态作初值时，食指至小指的 J2 反号，拇指及其余关节保留原符号，再按原生左手运动链拟合指尖。表内已经完成转换，无需再次反号。这组约定只核对过本项目的 Wuji 1 模型。

**使用范围**　表内是关节位置，不能直接作为真机伺服目标。原右手控制器给食指 J1 的目标是 51°，切片时右手该关节位置中位数约 34.54°。刀具固定在掌上，五指接触刀柄代理盒仍无法证明自由握持稳定。起始 0.19 秒有食指与刀身模型相交。

[原始数据与复算方法](../chronicles/2026-12-30-wuji1-left-knife.md) · [20 轴角度、弧度与范围](../chronicles/wuji1-left-32/Wuji1-left-joints.csv) · [左手回放](../../../../local/research/experiments/wuji2_left_knife_32/Wuji1-left-knife.mp4)

## 左刀右扶

Isaac 九刀场景使用两只各 20 轴的原生手。表中 URDF 相对 `local/essential/core/robots/m6lite750/`，黑色手套相对 `local/essential/core/hands/wuji_four_hands/models/`。

| 手与任务 | 运动链 | 外观 |
|---|---|---|
| 左 Wuji1 持刀，刀相对掌固定 | `wuji1/urdf/left.urdf` | `wuji1_left_glove.glb` |
| 右 Wuji2.2 扶料和倒手，护指器固定在 `r_middle_finger_middle` | `wuji_hand2_2_description/urdf/right_with_glove.urdf` | `wuji2_2_right_glove.glb` |

[retarget.py](../../../../cooking/fastcut/retarget.py)读取 43 号场景和轨迹，关于 Y=0 反射任务目标，用双臂正运动学及原生手的指尖约束拟合关节姿态。模型保留各自的左右手结构。[glove_visuals.py](../../../../cooking/glove_visuals.py)读取手套与 `docs/handedness.json` 的参考姿态，[native_gloves.py](../../../../cooking/fastcut/native_gloves.py)用 UsdSkel 驱动黑色蒙皮。外观不参与接触求解。

从[独立 Isaac 入口](../../fastcut/evolution/natural-tilt.md)运行。保留样本在第 3、6、9 刀后各换指一次，三指每次沿 −Y 移动约 11–12 mm。手和刀按给定轨迹运动，不能据此判定自主抓握或 43 号控制器在换手后通过闭环验收。见[换手经过](../chronicles/2026-12-27-swapped.md)和[手指慢放](../../replay/evolution/display.md#左刀三视角)。

## MuJoCo 750 默认组合

[setup750.py](../../../../cooking/cutting/setup750.py) 装配两台 M6S-Lite CCS 750 DexHand、两只各 20 轴的手和 V1 厨具，共 54 个执行器。`--m6lite750` 直接启用这套装配，`--guard-guided` 和 `--continuous` 也会自动选用它。基座中心约 (−0.153, 0.340, 0.630) m，左右安装点沿肩轴偏移约 ±40 mm，偏航 −34.22°。这些是仿真解。两侧结构内第 5、7 连杆碰撞体在腕内重叠，显式排除这一对。伺服增益经过调整，仍受原关节限力约束。

左手用 `left_with_glove.urdf` 的几何、惯量和运动链，经 MuJoCo 导入保留固定连杆，从配套 MJCF 补位置驱动。中指中节安装[按轴缩放的护指器](../../assets/evolution/utensils.md)。左右手配色有显示调整。右手用一代 `wuji1/mjcf/right.xml`，四指环抱刀柄，拇指对置。

## 把整体姿态与安装角分开

`MOUNT_TWIST_DEG` 是右手相对 TCP 的轴向角，现值 0°。`PALM_RPY_DEG` 为 (−34, −47, 10)°，按 `Rz(10) Rx(−34) Ry(−47)` 与参考掌架相乘。更改安装角时，`TCP = PALM @ MOUNT.T` 联合更新手臂目标。旧版只按腕到指根的长轴判断，无法区分掌心翻转。

虎口在靠刀身的一端，食指根和拇指远端分居两侧。以右腕到食指根、右腕到小指根依次叉乘并归一化，掌面法线 Z 不能大于 −0.35。用右肩到左肩的方向投影，分别计算两侧肘部向外的有符号距离，物理子步均须 ≥40 mm。下刀、分裂和抬刀阶段要求柄部代理至少接触四指，含拇指和食指。测试还检查右肘位于腕后方。

右手掌与刀具固定连接。盒体只近似刀柄，钢体碰撞取 V1 STL 钢制部分凸包，刀具外观来自 GLB。检测深度不足时可额外修正最多 20 步，每次增加 0.05 mm，指令补偿上限 0.75 mm，仍执行原切透判据。

## 最新结果与限制

[20 号验证记录](../../../verification.md)与[姿态演进](../chronicles/2026-12-24-palm.md)。三轮九刀，主块漂移约 0.592 mm，最小 Y 间隙 18.733 mm。左右肘最小外展约 109.92、127.40 mm，握柄接触最少五指。3,792 条轨迹记录无掌心向上样本。下刀与抬刀的掌面法线仰角中位数 −34.08°，前臂相对刀柄水平夹角中位数 27.30°。

真人照片只提供方向和姿态关系，未完成三维标定、人体动作重定向、自由抓刀和防滑实验。固定握持下即使接触成立也不能证明只靠摩擦能持刀。

## 形成过程

- [16 号双手持刀装配](../chronicles/2026-12-24-assembly.md)
- [17 号双肘与 18 号全景](../chronicles/2026-12-24-elbows.md)
- [19 号掌心方向勘误](../chronicles/2026-12-24-palm.md)
- [20 号正面微侧全景](../chronicles/2026-12-24-front.md)

[返回当前摘要](../current.md)
