# 记录、回放与实验溯源 · 当前摘要

[43 号新版三视角](../../design/proprioceptive-calibration43.md#新版三视角视频)已导出两种不同误差条件的样本：URDF 轻摩擦样本全部检查通过，原模型组合 A 完成九刀但护指接触占比未达标。均先原速播放，再附首次倒手 0.25× 慢放；不以单条视频代替整批统计。

查看 [35a 末轮策略](../cutting/chronicles/2026-12-24-coordination.md)时，右上方是当前刀的指令和目标，顶部是已完成切片的实测值。35 号来自训练样本，34 号是调速前的对照。见[播放方法](../../../tutorials/recording_and_replay.md)和[真人动作资料](chronicles/2026-12-24-motion-library.md)。

观察带压退腕看 33 号全程和 33a 原速对照。33a 左侧是 32 号，右侧是 33 号，截取两版第 6.00–11.44 秒。下方两条进度条分别对应第一刀和第二刀之后的退腕。核对第三刀后的换指需看 33 号全程。见[观看时间点](../cutting/chronicles/2026-12-24-version-33.md)。

三视角沿用 23 号布局。金圈标出几何接触，青绿色字幕显示提刀与退腕的重叠指令窗口。判断实际位移和载荷请查[轨迹数据](../interfaces/data-formats.md)。

## 当前能力

- [动态拓扑回放、固定全景与三视角](evolution/display.md)
- [多版本实验与历史边界](evolution/provenance.md)

[变更时间线](chronicles/README.md) · [验证记录](../../verification.md)
