# 2026-12-27 · 从片间分解展示到逐刀自然倾倒

目标是在[左刀右扶](../../cutting/chronicles/2026-12-27-swapped.md)的原动作中看到每片土豆切断、分开和倾倒，已经切下的片一直保留。以下目录均相对 `local/research/experiments/wuji21-symmetric/`，可查看各目录的 `wuji21.mp4` 和 `report.json`。

| 阶段 | 当时观察和决定 |
|---|---|
| `run-20261227-204341` | 取消切后交替变色，保留独立片体。平底切片大多站立，位移仅约 1.2 mm。片尾分解展示只能说明已分块。 |
| `run-20261227-205559` | 用 [sweep.py](../../../../cooking/fastcut/sweep.py) 在刀路中加入 44 mm 外拨，九片倾倒，录像增至 671 帧。因改变切菜动作，仅保留作对照。 |
| `run-20261227-210356` | 撤去外拨和片尾分解，恢复 550 帧。调整土豆底部曲率、刀刃楔形和接触摩擦，让每片在切断时交给 PhysX。 |
| `run-20261227-212426` | 沿用无外拨方案，定下[三视角](../../replay/chronicles/2026-12-27-mirrored-views.md)。九片与余料保留至第 549 帧（从 0 计）。 |

[报告](../../../../local/research/experiments/wuji21-symmetric/run-20261227-212426/report.json)中 `sweep_mm=0`，末帧九片倾角为 65.36°–90°，均在板内。约 65° 的片仍相互倚靠。可看[前三片半速录像](../../../../local/media/videos/wuji21-symmetric/run-20261227-212426/falling.mp4)并对照[逐帧姿态](../../../../local/research/experiments/wuji21-symmetric/run-20261227-212426/body_trace.json)。本轮据同一个样本选取几何和摩擦参数，尚未验证不同形状、摩擦或刀速下的稳定性。后续复验沿用[倾倒与留片判据](../evolution/natural-tilt.md)。

**2026-12-28 迁移附记**　原机 run-20261227-212426 的录像和输出未随包迁入。Version 02 可查看[本机复验](../../assets/chronicles/2026-12-28-restore.md)和[重新生成的八段视频](../../replay/evolution/display.md#左刀三视角)。
