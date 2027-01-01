# 记录、回放与实验溯源 · 当前摘要

2027-01-01 [暖黄薄皮与甲盖配准](chronicles/2027-01-01-golden-replay.md)仅更新无刀实测展示。同片 124 帧复核中甲盖边界差降至 0.608 px。[不同任务选片](evolution/display.md#无刀实测与带刀仿真的画面选择)

2027-01-01 无刀 V2 实测展示优先看 [暖黄薄皮与指甲叠图 1×](../../../local/media/videos/potato_v2_measured/golden_v2/nails-1x.mp4) 和 [无名指剖面 1×](../../../local/media/videos/potato_v2_measured/golden_v2/ring-1x.mp4)。[新版复核](../../../local/media/videos/potato_v2_measured/golden_v2/README.md)使用固定展示机位和三枚甲盖的局部外观修正。第 2、4 轮的可辨指甲边缘平均径向偏差由 1.63 降至 0.61 px。原实测关节、土豆几何、接触计算及原相机参数保留。对照见[上一版浅金色薄皮](../../../local/media/videos/potato_v2_measured/golden/README.md)。

2027-01-01 [B 调力五刀的回放](chronicles/2027-01-01-potato-views.md)保留双手协同全景与动作特写，新增刀路俯视和刀与护板正侧视。[投影、光照、裁切与画面位置](evolution/display.md#土豆五刀机位) · [感知交接](../../perception-handoff.md)

2026-12-31 [V2 土豆实测回放](../../real2sim-handoff.md)默认用 1×。同屏版只保留 299 帧有实拍对照的动作段。侧视与俯视用完整八轮关节及腕姿反馈，末三轮只有日志。[各片与网格版本](../simulation/chronicles/2026-12-31-potato-real2sim.md)

[真人倒手视频交接单](evolution/human-regrasp-handoff.md)列出三份原片、77 段帧区间与精选版的对应方式。当前资料库在 `local/research/datasets/cutting_reference_v1/`，跨设备包在 `local/transfer/human-regrasp-v1.zip`。单视角跟踪仅反映画面位移。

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
