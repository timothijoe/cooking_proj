# 2026-12-27 · 保留侧视与俯视，按原全景对称布置相机

[换手](../../cutting/chronicles/2026-12-27-swapped.md)后，希望能辨认右手换指、刀面与中指护指器接触及已切下的片。最初手套暗部连成一片，刀影遮住指节，侧视主体偏右。试过从拇指看向小指，最终回到小指侧看向拇指。改用无投影的补光和指缘轮廓，恢复原 MuJoCo 风格的 A 点小圆圈。切片统一外皮色，用切缝区分各片。

以下均在 `local/research/experiments/wuji21-symmetric/` 下，按 `run-20261227-HHMMSS/wuji21.mp4` 查看。

| 时间 | 改动与观察 |
|---|---|
| 21:03:56 | [无外拨倾倒](../../fastcut/chronicles/2026-12-27-natural-tilt.md)已可见，侧视接触区仍偏右。 |
| 21:09:37 → 21:14:43 | 侧视左移并放大，中心定到 Y=36 mm。试加 4 倍局部窗，全景仍难辨中指护指器。 |
| 21:22:46 | 查回 [750 原相机](../../../../cooking/cutting/film750.py)和[原三视角裁切](../../../../cooking/proprio_three_view.py)，改为关于 Y=0 对称的全景，画面边缘露出背景边界。 |
| 21:24:26 | 保持侧视和俯视机位，延展全景背景，去除局部窗。保留此版，见[新旧全景并排](../../../../local/media/videos/wuji21-symmetric/run-20261227-212426/overview-compare.mp4)与[首刀同刻对照](../../../../local/research/experiments/wuji21-symmetric/run-20261227-212426/comparison43.jpg)。 |

与 21:14:43 相比，`body_trace.json` 和 `guard_contact.json` 的内容一致。550 帧中 199 帧算得 A 点，九个切断帧均有交点。抬刀时护指器仍可能被手指遮住，判断接触优先看侧视、俯视和交点记录。[定稿机位与八段录像](../evolution/display.md#左刀三视角)。

**2026-12-28 迁移附记**　原机 run-20261227-212426 的录像和输出未随包迁入。Version 02 可查看[本机复验](../../assets/chronicles/2026-12-28-restore.md)和[重新生成的八段视频](../../replay/evolution/display.md#左刀三视角)。
