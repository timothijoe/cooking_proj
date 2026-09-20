# 2026-09-20：二代手工具状态核查与文档补齐

## 目标

按[文档体系](../../../design/documentation-system.md)补齐功能现状和操作入口。
原[接入记录](2026-09-19-wuji-hand2-commissioning.md)原样保留，本篇追加后续核查事实。

## 实现

- 新建[二代手工具纪传体](../evolution/wuji2-hand-tools.md)和[教程](../../../../tutorials/hardware/wuji2_hand.md)，修正领域状态页。
- 补录弯曲保持脚本、录制文件播放支持及 `view_wuji2_replay.py` 仿真回放入口。
- 明确 dry-run 会连接、passive 会使能发布，以及微动脚本无离线帮助模式。

## 验证证据与限制

依据为当前源码、原接入编年及本地 `local/data/recordings/wuji2_hand/` 文件。
本次未连接、使能、运动或重新验收设备。此前的跟踪误差、网络冲突和固件表现保留
当时语境，不视为今天测量。被动示教结论仅限当时设备/固件组合。

已有仿真回放脚本和视频不能单凭文件存在认定 GUI 已人工验收。
单手轨迹桥接不等于 PPO 硬件后端或带土豆的联合闭环验收。

## 后续影响

后续实机复验应追加编年并更新纪传体。本轮保留硬件源码原状；完整范围与验证见
[整理记录](../../simulation/chronicles/2026-09-20-change-standardization.md)。
