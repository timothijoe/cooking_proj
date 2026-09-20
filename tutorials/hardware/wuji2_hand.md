# Wuji Hand 2 录制与轨迹工具

从仓库根目录执行。二代脚本使用 `.venv-hardware` 的 `wuji_sdk`，
已有接入环境记录为分发包 `wuji-sdk` 2026.8.31；一代 `wujihandpy` 不能替代它。
先核对设备序列号、网段与地址不冲突，再进行需要连接的操作。

## 离线帮助与录制检查

以下命令不连接设备：

```bash
.venv-hardware/bin/python scripts/hardware/wuji2_play_sim_trajectory.py --help
.venv-hardware/bin/python scripts/hardware/wuji2_record_pose.py --help
.venv-hardware/bin/python scripts/hardware/wuji2_reset_open.py --help
.venv-hardware/bin/python scripts/hardware/wuji2_bend_hold.py --help

.venv-hardware/bin/python scripts/hardware/wuji2_inspect_recording.py \
  local/data/recordings/wuji2_hand/open_close_demo.npz

.venv-hardware/bin/python scripts/hardware/wuji2_inspect_recording.py \
  local/data/recordings/wuji2_hand/open_close_demo.npz --downsample 50
```

inspect 输出帧数、时长和各关节行程；降采样生成带 `_50hz` 后缀的文件。
`wuji2_micro_test.py` 没有 argparse，直接运行会进入设备流程，不能用 `--help` 检查它。

## 连接读取：不使能的播放预检

将序列号替换为现场确认的目标。`--dry-run` 仍会扫描、连接并读取真实姿态，必须有设备连接授权。

```bash
.venv-hardware/bin/python scripts/hardware/wuji2_play_sim_trajectory.py \
  local/outputs/potato/wuji2_minimal_rl/reference.npz --sn YOUR_HAND2_SN --dry-run
```

预期显示 20 关节在线、轨迹行程、当前姿态与首帧差异，并提示不使能。
脚本默认选第一只发现的二代手，因此实际使用应显式填写 `--sn`。

## 真机执行：录制、播放与复位

下列播放和复位命令会使能并发送目标，仅在设备旁确认净空、急停、映射和运动范围后执行。
录制默认不主动使能，但会连接设备；不要把 `--passive` 当成只读模式，它会使能并发布跟随目标。

```bash
# 连接录制当前反馈，不主动使能
.venv-hardware/bin/python scripts/hardware/wuji2_record_pose.py \
  --sn YOUR_HAND2_SN --seconds 10 --out local/data/recordings/wuji2_hand/session_new.npz

# 实际运动：播放仿真手部目标，不控制机械臂
.venv-hardware/bin/python scripts/hardware/wuji2_play_sim_trajectory.py \
  local/outputs/potato/wuji2_minimal_rl/reference.npz --sn YOUR_HAND2_SN --speed 0.5

# 实际运动：张开并在结束时去使能
.venv-hardware/bin/python scripts/hardware/wuji2_reset_open.py --sn YOUR_HAND2_SN --ramp 2
```

播放含首帧缓入及结束缓回；Ctrl+C 进入脚本清理，现场停止仍依靠物理急停。
弯曲保持工具默认持续保持，可用 `--hold` 指定有限秒数；先阅读其帮助和 dry-run 计划。
原设备/固件实验不支持通过人手掰动获得有效角度流，因此本教程不提供被动示教操作配方。

## 在仿真中查看录制

使用 50 Hz 文件，使周期为二代模型 2 ms 物理步的整数倍：

```bash
.venv/bin/python scripts/simulation/view_wuji2_replay.py \
  local/data/recordings/wuji2_hand/open_close_demo_50hz.npz
```

预期为独立手的 MuJoCo 动力学回放；关闭窗口停止。不要把仿真显示当成真实手的闭环验收。
播放以时间戳间隔中位数推进；非均匀录制时序不会逐帧精确恢复。

## 常见问题

- 发现不到手：核对网卡地址、同网段及 IP 冲突，不能照抄另一台主机的 IP。
- 关节不满 20 或首帧缺失：停止，检查设备与反馈；不要绕过脚本检查。
- 手被掰动但录制不变化：此前固件实验已有此限制，不应仅提高增益尝试解决。
- 高速跟踪滞后：先停止并核对映射与动态标定，不能把仿真增益直接搬到实机。

详细接口和已知限制见[二代工具说明](../../docs/agent/real_robot/evolution/wuji2-hand-tools.md)。
