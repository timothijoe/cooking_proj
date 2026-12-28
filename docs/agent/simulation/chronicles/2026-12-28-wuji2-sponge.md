# 2026-12-28 · TJ 右臂和 Wuji 2 在海绵上倒手

在 `chop_wok_version_02_branch_tj_ubuntu` 的 `8202392` 基础上，以 MuJoCo 3.15.0 跑通[两轮腕指交替](../evolution/wuji2-sponge.md)。沿用交接的海绵 V1，自由底面，无外部固定。下表每行链接到对应的逐步报告。关节变化取三根主指相对首次稳定支撑时的最大绝对角差。支撑偏移按每步开始时支撑指的世界水平位置计算，海绵偏移按全程节点均值相对初始位置计算。

| 方案 | 仿真秒 | 最大关节变化 | 最大支撑偏移 mm | 最大海绵水平偏移 mm | 最小支撑力 N |
|---|---:|---:|---:|---:|---:|
| [协同抬腕](../../../../local/research/experiments/wuji2_sponge_tj_v1/nominal/report.json) | 5.130 | 7.31° | 0.335 | 0.524 | 0.261 |
| [等高退腕](../../../../local/research/experiments/wuji2_sponge_tj_v1/level/report.json) | 5.085 | 9.18° | 0.374 | 0.471 | 0.266 |
| [协同起点低 3 mm](../../../../local/research/experiments/wuji2_sponge_tj_v1/low/report.json) | 4.930 | 6.94° | 0.346 | 0.448 | 0.235 |
| [协同起点高 3 mm](../../../../local/research/experiments/wuji2_sponge_tj_v1/high/report.json) | 5.330 | 7.96° | 0.337 | 0.575 | 0.258 |
| [等高大步](../../../../local/research/experiments/wuji2_sponge_tj_v1/long/report.json) | 5.235 | 12.68° | 0.460 | 0.519 | 0.251 |

相同步长对照中，抬腕减少了主指关节行程和支撑指水平偏移，海绵水平偏移稍增。默认协同方案腕部累计后退 16.003 mm，三指分别退 16.014、16.001、16.008 mm。四步中段的换位指接触力均为零，单指法向力全程峰值 0.642 N，最小单元有向体积比 0.933。两版 1600 × 900 双视角视频已完整解码。

[测试](../../../../tests/test_sponge_transfer.py)覆盖换组、失去支撑、腕部滞后、探触超程及漏接触复核。尚未标定海绵、法兰、伺服响应及估力误差，未接硬件，未验证带刀工况。不能直接作为真机指令。
