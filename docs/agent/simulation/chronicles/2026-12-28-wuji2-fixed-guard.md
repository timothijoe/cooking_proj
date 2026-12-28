# 2026-12-28 · 固定原护具，通过指尖落点避让

[原落点与新落点对比](../../../../local/media/videos/wuji2_fixed_guard_tj_v1/landing/compare.mp4) · [最近帧](../../../../local/media/videos/wuji2_fixed_guard_tj_v1/landing/closest.png) · [侧视 A 点](../../../../local/media/videos/wuji2_fixed_guard_tj_v1/side/lift.png) · [复现](../evolution/wuji2-sponge.md#固定护具的倒手)

## 更正

实物护具的形状是约束。此前为消除食指穿插，曾将食指侧翼局部向外移动最多约 14 mm，改变了原弧度。[改形对照](2026-12-28-wuji2-guard-fit.md)、[高度消融](2026-12-28-wuji2-lift.md)和[此前的移除海绵复核](2026-12-28-wuji2-readiness.md)只代表该历史模型。旧数据保留，不用于原件验收。

[护具代码](../../../../cooking/sponge/guard.py)移除了改形逻辑。锁定归档右手 Guard/g72 的 1,868 个顶点、3,732 个三角面、指环、中指中节安装变换和 A 点 205。沿用 11 g 质量假设和 28 块碰撞凸包。归档宽 72.6 mm，已含历史装配比例。[V1 重建网格](../../assets/evolution/utensils.md)原宽 60.5 mm，当前没有实物尺寸与装配标定，不能把归档尺寸当成实测值。

## 动作改动

[控制器](../../../../cooking/sponge/transfer.py)保持腕部轨迹目标与换位顺序。食指初始世界 XY 目标从 (−29, 9) 改成 (−41, −1) mm，中指从 (0, 13) 改成 (8, 13) mm，无名指保持 (29, 9) mm。初始高度、每步换位指目标 8 mm、退腕 4 mm、支撑反馈与原验收条件不变。无刀，未连接硬件。

原落点在旧的无碰撞响应记录上逐帧复查，第一轮 464 帧中 353 帧检出护具边与食指网格相交。调整落点后重新运行动力学，启用护具和手指的碰撞响应。两次记录各自计算，不同步的画面按两步起止时刻对齐，右图给出新落点时间。两版 A 点初始位置相距 8.88 mm，曲线相对各自起点绘制。

## MuJoCo 3.15.0 两轮复测

| 指尖目标 mm | 首轮指尖实际抬升 mm | A 点两轮分别抬升 mm | 两轮 A 点总退距 mm | 食指最小间隙 mm | 初始整体高度 +3 / −3 mm 时的间隙 mm |
|---|---|---|---:|---:|---|
| [8.5 / 8.5 / 8.5](../../../../local/research/experiments/wuji2_fixed_guard_tj_v1/endpoint/report.json) | 8.21 / 8.14 / 8.09 | 7.41 / 7.34 | 15.97 | 3.03 | 1.85 / 4.18 |
| [6 / 6.5 / 6](../../../../local/research/experiments/wuji2_fixed_guard_tj_v1/low/report.json) | 5.71 / 6.15 / 5.61 | 5.59 / 5.51 | 15.97 | 2.92 | 1.76 / 4.06 |

两版和各自的 ±3 mm 复测都完成两轮，按 0.5 ms 采样未检出固定 A 点水平回摆。标准初始高度下首轮两步 A 点分别退约 3.31、4.69 mm。按 5 ms 采样，[标准版](../../../../local/research/experiments/wuji2_fixed_guard_tj_v1/endpoint/side.json)和[低抬升版](../../../../local/research/experiments/wuji2_fixed_guard_tj_v1/low/side.json)首轮沿世界 +Y 最前的护具顶点都可能比 A 点突出约 0.50 mm。A 点不能直接代替刀具接触点。食指外展后局部露出护板侧边，未验证刀具覆盖、动态间隙或防切效果。

[移除海绵的对照](../../../../local/research/experiments/wuji2_fixed_guard_tj_v1/verification.json)按各自原指令离线回放。标准版和低抬升版腕部最大三维差为 0.215、0.216 mm，A 点为 1.179、1.191 mm。仅检查仿真接触反力的影响。

TJ 分支基于 8202392，含未提交改动。[源码快照](../../../../local/research/experiments/wuji2_fixed_guard_tj_v1/source.zip)含复核脚本和测试，[校验清单](../../../../local/research/experiments/wuji2_fixed_guard_tj_v1/SHA256SUMS)覆盖快照和仿真记录。[回归测试](../../../../tests/test_sponge_transfer.py)核对场景内护具与归档的全部顶点、三角面和刚性挂载。倒手及贴刀测试共 9 项通过。
