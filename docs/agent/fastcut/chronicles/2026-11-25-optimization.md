# 2026-11-25 · 旧工程增量更新

## 目标

降低同时分裂多个目标的开销。

## 实际实现

旧实验将 MCUT 多上下文、包围盒筛选、USD 批量变更与模板复用结合。

## 验证证据

旧工程 `docs/tutorials/multibody_cutting_performance.md` 与 `scaling_optimized/latency_summary.json` 给出 10、20 目标 P95 138.01、229.15 ms。旧 16 片两次为 142.24、133.88 ms。

## 当时限制

550 块压力实验和 16 片示意刀实验不同，旧项目曾验证，当前尚未复验 550 块场景。

## 后续影响

当前复现沿用 100 体基准，并保留串行对照。

[返回时间线](README.md)
