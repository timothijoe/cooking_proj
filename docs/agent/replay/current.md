# 记录、回放与实验溯源 · 当前摘要

[灵巧手腕指协同回放](evolution/omi-wrist.md)已核对 11 段 A 方案记录。腕系指尖平均偏差 0.250 mm，峰值 2.090 mm。腕部按轴向位移回放。[逐段结果与视频](chronicles/omi-wrist-2026-12-27.md)

[Isaac 左刀三视角和特写](evolution/display.md#左刀三视角)使用本机复验 `run-20261228-001101`。原机 `run-20261227-212426` 的录像未随交接包迁入。侧视和俯视标 A 点，全景沿用原机位的左右对称构图。[调整经过](chronicles/2026-12-27-mirrored-views.md)

[新机录像](evolution/display.md#新机录像)包括 Isaac 16 目标演示和 MuJoCo 43 号三视角。两段均已完整解码，见[轨迹与录像校验](chronicles/2026-12-27-videos.md)。

[43 号新版三视角](../../design/proprioceptive-calibration43.md#新版三视角视频)已导出两种不同误差条件的样本：URDF 轻摩擦样本全部检查通过，原模型组合 A 完成九刀但护指接触占比未达标。均先原速播放，再附首次倒手 0.25× 慢放；不以单条视频代替整批统计。

查看 [35a 末轮策略](../cutting/chronicles/2026-12-24-coordination.md)时，右上方是当前刀的指令和目标，顶部是已完成切片的实测值。35 号来自训练样本，34 号是调速前的对照。见[播放方法](../../../tutorials/recording_and_replay.md)和[真人动作资料](chronicles/2026-12-24-motion-library.md)。

观察带压退腕看 33 号全程和 33a 原速对照。33a 左侧是 32 号，右侧是 33 号，截取两版第 6.00–11.44 秒。下方两条进度条分别对应第一刀和第二刀之后的退腕。核对第三刀后的换指需看 33 号全程。见[观看时间点](../cutting/chronicles/2026-12-24-version-33.md)。

三视角沿用 23 号布局。金圈标出几何接触，青绿色字幕显示提刀与退腕的重叠指令窗口。判断实际位移和载荷请查[轨迹数据](../interfaces/data-formats.md)。

## 当前能力

- [动态拓扑回放、固定全景与三视角](evolution/display.md)
- [多版本实验与历史边界](evolution/provenance.md)

[变更时间线](chronicles/README.md) · [验证记录](../../verification.md)
