# Wuji Hand 2 接入与录制工具

更新于 2026-09-20。代码在 `scripts/hardware/wuji2_*.py`，依赖 `.venv-hardware` 的
`wuji_sdk`（分发包 `wuji-sdk`）。一代 `wujihandpy` 工具独立保留；根项目 `hardware` extra
不能视为二代 SDK 的完整安装声明。

## 接口与数据流

`SdkManager.scan → connect → joint_states.subscribe` 发现并读取手；运动脚本再设置
限流、MIT 参数、使能并发送 20 轴 `JointCommand`。这些脚本按 A 使用 effort 限制，
不能直接解释成仿真 N 或 N·m。实验见[接入记录](../chronicles/2026-09-19-wuji-hand2-commissioning.md)。

| 工具 | 输入与输出 | 执行语义 |
| --- | --- | --- |
| `wuji2_micro_test.py` | 实测基线 → 小幅偏移与回位 | 无 argparse；直接运行进入设备流程，不能用 `--help` 当离线检查 |
| `wuji2_play_sim_trajectory.py` | `targets(T,27)` 取后 20 列，或 `positions(T,20)` | 缓入、播放、缓回；`--dry-run` 仍连接并读取设备 |
| `wuji2_record_pose.py` | 关节反馈 → NPZ | 默认不主动使能；`--passive` 会使能并发布跟随目标 |
| `wuji2_inspect_recording.py` | NPZ → 摘要、曲线、降采样 | 离线处理 |
| `wuji2_reset_open.py` | 实测姿态 → 张开目标 | 默认实际运动；`--dry-run` 仍连接设备 |
| `wuji2_bend_hold.py` | 相对弯曲或轨迹帧 → 保持 | 默认实际运动，保持至中断，支持有限时长；本次仅核对源码 |

录制含 `positions(T,20)`、`timestamps_s`、`device_ts_us`、`nids`、`joint_names`、`sn`、`rate_hz`、`mode`。
旧文件关节名异常时 inspect 工具回退到规范名。播放器假设二代 SDK nid 升序与仿真
finger-major 顺序一致，尚不是通用名称映射层。录制回放以时间戳差的中位数作统一周期，
并非逐帧恢复非均匀时间间隔。

## 验证与限制

已有接入记录报告微动、张开复位、单手轨迹播放及程序控制同步录制。
这不等于策略在实体土豆上闭环倒手，也不包括 Tianji 与手联合部署。
本次只核对代码、文档和本地文件，见[后续记录](../chronicles/2026-09-20-wuji2-documentation-review.md)。

原设备/固件组合未能从 `joint_states` 读到人手掰动产生的角度变化。
`--passive` 的帮助和提示不能作为被动示教有效性的证明，也不能推及所有固件。
主机与第二只手 IP 冲突、动态滞后和一代单关节故障均为此前待查项，本次未确认解决。

后续需显式关节映射、安装/零位和增益标定、反馈时效检查及统一停止/恢复协议。
`finally` 清理不构成断网或进程被强杀时的硬件保证。操作见[二代手教程](../../../../tutorials/hardware/wuji2_hand.md)。

## 与总章程的差距

上述运动脚本尚未遵守[总章程](../charter.md)要求的统一 `--execute` 显式执行门槛，
微动脚本还缺少离线帮助入口。本次只规范文档，未修改控制代码；这些是后续需要修复的
接口差距，不能据此声称硬件工具已按章程完成标准化。
