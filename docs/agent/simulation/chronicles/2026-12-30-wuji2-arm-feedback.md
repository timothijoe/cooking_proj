# 2026-12-30 · M6Lite750 臂姿复核与 Wuji 2 换位规划

[三列对比图](../../../../local/research/experiments/wuji2_pixel_v6_01/arm_check/arm_views/cam2.png) · [实拍叠加轮廓](../../../../local/research/experiments/wuji2_pixel_v6_01/arm_check/arm_views/overlay.png) · [四机位全图](../../../../local/research/experiments/wuji2_pixel_v6_01/arm_check/arm_views/four_views.png) · [23 秒视频](../../../../local/research/experiments/wuji2_pixel_v6_01/arm_check/arm_views/arm_comparison.mp4) · [现行动作定义](../evolution/wuji2-sponge.md#臂手动作如何传递)

## 同一只手可以对应不同的臂姿

沿用 [12 月 29 日断电前采集](2026-12-29-wuji2-real2sim.md)与[同帧对照](2026-12-29-wuji2-pixel.md)的两组解。输入为上海时间 21:51:55 的静态画面和关节反馈。两组使用同一套 M6Lite750、V5 手套、实测 20 个手指角、相机和法兰轴向 16.5 mm 假设。用 V5 避免 V6 针对实测姿态拟合的外观影响对比。此次只在本地运行正运动学、渲染与手指逆解，未接设备、未推进动力学。

左图为实拍。中图用 Cam 1、4 手部轮廓和安装部位标记估计臂角，21:42 的图像估计作先验，不用本次臂反馈。右图固定 B 臂 7 个实测角。两组各自拟合基座平移和朝向。两版的基座原点相差 75.17 mm，朝向差 3.24°。图中只显示相机看得到的部分，基座在画外。对比反映两套重建结果，不能隔离固定基座下仅换臂角的效果。

| 比较位置 | 两版原点三维距离 | Cam 2 原点投影距离 |
| --- | ---: | ---: |
| 肘部 J4，Link4_R | 20.84 mm | 36.23 px |
| 腕部 J5，Link5_R | 8.27 mm | 2.61 px |
| CAD 法兰，right_link7 | 6.47 mm | 2.09 px |
| 手安装面，r_mount | 6.05 mm | 2.01 px |

在共同桌面坐标系下，上臂方向以 Link1_R 至 Link3_R 的连线定义，夹角 9.00°。前臂以 Link4_R 至 Link5_R 定义，夹角 5.02°。手安装面旋转相差 2.01°。以上均为模型之间的差，真实三维误差未知。[各连杆位姿与投影](../../../../local/research/experiments/wuji2_pixel_v6_01/arm_check/arm_views/arm_pose.json)

## 与实拍直接比较

Cam 2 未参与本次拟合。它能看到上臂两侧，Cam 1 的一侧有裁切。取 Cam 2 校正图 1920 × 1080 的第 860 至 1040 行，实拍在 x 为 1450 至 1899 的范围取灰度大于 130 的最左和最右像素，仿真在 x 为 1250 至 1919 的范围取机械臂分割边缘。对 181 行两侧共 362 个对应点算水平绝对差的均值。该局部区域是在查看图像后选取的。

| 相对实拍的同机位误差 | 照片估计臂角 | 锁定实测臂角 |
| --- | ---: | ---: |
| Cam 2 手部轮廓平均距离 | 2.30 px | 2.46 px |
| Cam 2 上臂两侧平均水平偏差 | 111.62 px | 20.67 px |
| Cam 2 上臂偏差，灰度阈值改为 115 或 145 | 109.50–111.80 px | 18.55–20.84 px |

手部和上臂采用不同指标，只宜在同一行内横向比较。上臂边缘显示出明显改善，仍有残差。手部轮廓单独看不出这个问题。[上臂量测](../../../../local/research/experiments/wuji2_pixel_v6_01/arm_check/arm_views/upper_arm.json) · [手部量测](../../../../local/research/experiments/wuji2_pixel_v6_01/arm_check/comparison.json)

## 断电前手型能否走完 X、Y

从实测臂角按 750 模型算出法兰相对基座的方向，使用同一时段的 20 个手指角。调用 OMI V3 三指模式的 `_half_path` 做离线检查。替代步距和抬腕量只在内存中的计算副本里变化，保留关节限位、相对起点变化小于 8°、相邻规划点变化小于 0.01 rad、下探 2 mm 和两段交接检查。X 与 Y 在表中取相同目标抬高。通过的组合另以正运动学复核横移末端的换位和支撑指位移。

| 每半步腕部平移 | 抬腕 | 换位指目标抬高 | 两段手指规划 |
| ---: | ---: | ---: | --- |
| 2.5 mm | 1.625 mm | 8 mm | X、Y 均拒绝 |
| 2.5 mm | 1.625 mm | 3–6 mm 的各测试档 | X 仍拒绝 |
| 2.0 mm | 1.625 mm | 5.3125 或 6 mm | 均通过，最大起点角差 7.948° |
| 1.5 mm | 1.625 mm | 5.3125 或 6 mm | 均通过，最大起点角差 6.603° |
| 1.5、2.0、2.5 mm | 0 mm | 5.3125、6、8 mm | 9 组均未同时通过 X、Y |

原步距下 X 横移到第 70 点，无名指作为支撑指，其 S3 需要变化 9.71°。单独降低食指抬高不能消除支撑指的横移补偿。试验矩阵中协同抬腕有 4/9 组通过。每半步 1.5 mm 时，5.3125 和 6 mm 的最大相邻角差分别为 0.515° 和 0.550°，上限约 0.573°。建议先用前者做接触仿真，以后者作对照。该建议只适用于本次手型及比较范围。未验证七轴全程可达性、跟踪、接触、持续支撑及落点边界，未修改真机参数。

[步距与高度扫描](../../../../local/research/experiments/wuji2_pixel_v6_01/arm_check/arm_views/plan_check.json) · [抬腕与等高对照](../../../../local/research/experiments/wuji2_pixel_v6_01/arm_check/arm_views/wrist_compare.json)

## 本地复核

基础提交 `1e8a937` 加未提交工作树，MuJoCo 3.15.0、EGL 离线渲染，V5 第 0 关键帧。每机位按原方法合成 12 次光源采样。实测组重新渲染的 Cam 2、3 手套分割与前一记录逐像素一致。视频为 24 fps、552 帧的静态图板，未录制任何运动。[源码快照](../../../../local/research/experiments/wuji2_pixel_v6_01/arm_check/arm_views/source.zip) · [校验清单](../../../../local/research/experiments/wuji2_pixel_v6_01/arm_check/arm_views/SHA256SUMS)

实验文件保存在本机，未随 Git 分发。输入为上一级目录 `comparison.json` 和 V5 存档。依次运行 `arm_views.py`、`measure.py`、`boards.py --video` 可复核画面。后两项使用带 OpenCV 的项目环境。另用海绵环境运行 `plan_check.py`、`wrist_compare.py` 可复核手指规划。
