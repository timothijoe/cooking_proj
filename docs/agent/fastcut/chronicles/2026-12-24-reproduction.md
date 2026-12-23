# 2026-12-24 · Fastcut 在新工程复现

## 目标

将原生多目标优化与 MuJoCo 基线分开。

## 实际实现

建立 `cooking/fastcut` 和独立 SDK 环境。早期 `visual` 试录后，修正中文字幕布局，`demo16` 加入实测就绪时间。

## 验证证据

`local/outputs/fastcut/demo16/report.json`、`latency/summary.json` 和 7 份分组报告。70 次分割就绪测试，20 目标中位数比值 4.76。

## 当时限制

测量针对夹具中的合成刚体。原始运行早于 Isaac 移至共享目录，迁移后只重跑了小规模测试。

## 后续影响

记录两条后端的素材与计时范围，保留原始样本供复核。

[返回时间线](README.md)
