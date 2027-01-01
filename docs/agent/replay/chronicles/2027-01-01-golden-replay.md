# 2027-01-01 · 无刀实测回放的薄皮材质与甲盖配准

[暖黄薄皮与指甲同屏](../../../../local/media/videos/potato_v2_measured/golden_v2/nails-1x.mp4) · [无名指剖面](../../../../local/media/videos/potato_v2_measured/golden_v2/ring-1x.mp4) · [第 312 帧对照](../../../../local/media/videos/potato_v2_measured/golden_v2/compare312.jpg) · [本机复算说明](../../../../local/media/videos/potato_v2_measured/golden_v2/README.md) · [几何复核](../../simulation/chronicles/2027-01-01-ring-real2sim.md)

本页汇总本机 golden 和 golden_v2 的展示结果，保留原 V2 机位和几何证据。两版都沿用 16:50 的腕姿和 20 轴关节反馈，只覆盖实拍与日志重合的 299 帧。两段新版成片复核均为 30 fps、约 9.97 秒。没有新增真机采集。

1. [浅金色版](../../../../local/media/videos/potato_v2_measured/golden/README.md)沿用修形顶点，平滑曲面只用于计算显示法线。带刀仿真的光滑表皮另有 1.4 mm 显示限幅。两种显示方式分开记录。
2. 暖黄版调整光照、表皮、显示机位和三枚指甲的局部外观。三指甲盖分别沿局部方向移动约 0.52、0.91、1.08 mm 并微调尺寸。结果在 solution.npz，原 camera.npy、关节零点、手套针织层和碰撞几何未改动。[显示用 GLB](../../../../local/media/videos/potato_v2_measured/golden_v2/potato-satin.glb) 有 UV 接缝，不用于替换碰撞或修形资产。
3. 第 1、3、5 轮共 175 帧用于拟合，第 2、4 轮共 124 帧用于同片复核。[统计记录](../../../../local/media/videos/potato_v2_measured/golden_v2/verify.log)中，有效甲盖边界的径向平均绝对差从 1.629 降至 0.608 px。无名指、中指和食指投影中心到跟踪点的平均距离分别为 0.939、0.933、0.791 px。全片土豆掩膜内 RGB 平均绝对差从 30.56 降至 15.35，量程 0～255。

同片筛选过候选，结果不代表新视角或新录像上的精度。甲盖是显示观测，针织层局部重叠仍不能确认真实承重。视频、GLB、参数与重绘中间脚本均在受 Git 忽略的本机目录，跨机复绘还需原实测包、修形目录、golden 和无名指复核资料。
