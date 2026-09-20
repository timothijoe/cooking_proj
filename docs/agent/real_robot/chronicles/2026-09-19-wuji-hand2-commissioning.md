# 2026-09-19：Wuji Hand 2 接入与被动示教可行性调查

## 背景

2026-09-19 桌面接入两只 Wuji Hand 2（网线连接，非 USB）。本日完成：网络接入验证、
仿真轨迹真机播放、程序控制同步录制、一键复位张开工具，并对"人手掰动示教
（passive teaching）"做了系统性可行性调查。结论：**当前固件不支持被动示教**，
`joint_states` 位置流只反映电机受控运动，外力引起的机械偏移不上报。

## 设备与网络

- Wuji Hand 2 通过**以太网**连接（UDP 广播发现，端口 7447），`lsusb` 不可见。
  与 1 代手（USB `/dev/ttyACM0`，wujihandpy）是完全独立的两套链路。
- 桌面两只：`WH2JA01260910001`（`6.6.7.110:7447`）、`WH2KA01260907010`（`6.6.7.111:7447`）。
- 主机有线网卡 `enp129s0` 需配置 `6.6.7.x` 网段地址。注意：2026-09-19 当日主机被配置为
  `6.6.7.111/24`，与第二只手 IP 冲突，仅 `.110` 可连。若需双手机将主机改为空闲地址（如 `6.6.7.100`）。
- SDK：`pip install wuji-sdk`（2026.8.31）装入 `.venv-hardware`。
  同日发现 1 代手 `344D345D3533` 初始化失败：`finger(0).joint(3) not responding`
  （内部关节总线单点故障，19/20 关节应答正常），与 2 代手无关。

## 已验证的 API 流程（wuji-sdk）

```
manager = SdkManager.instance()
devices = manager.scan()               # UDP 发现，返回 sn/address/device_type
hand = manager.connect(sn=..., device_name=...)
sub = hand.joint_states().subscribe()  # 1 kHz；recv() 返回 Optional，首帧前为 None
pub = hand.joint_command().publish()   # 发送 [JointCommand(pos, vel, eff)] * 20

hand.effort_limit().set(1.5)           # A
hand.mit_params().set((3.0, 0.05))     # (kp, kd)
hand.enable()                          # 之后等 joint_diagnostics 全部 ext_state==2 再发指令
```

- 关节顺序：`frame.joints` 按 nid 升序（1-4 拇指、6-9 食指、11-14 中、16-19 无名、21-24 小指），
  与仿真模型 finger-major 顺序一致，可直接按列拷贝。
- `sub.recv()` 无超时参数；建议重试循环等待首帧。
- 每关节 4 自由度命名：拇指 `cmc_flex/cmc_abd/mcp/ip`，四指 `mcp_flex/mcp_abd/pip/dip`。

## 本日完成的工具（scripts/hardware/，均用 .venv-hardware 运行）

| 工具 | 功能 | 验证结果 |
|---|---|---|
| `wuji2_micro_test.py` | 基线相对微动测试（wiggle） | 实测跟踪 90%，回位偏差 0.5° |
| `wuji2_play_sim_trajectory.py` | 仿真 reference.npz（27 列取后 20）真机播放 | 稳态误差 ±0.05 rad，动态滞后 ~0.5 rad（kp=3/1.5A 软增益下） |
| `wuji2_record_pose.py` | 1 kHz 录制 joint_states → NPZ；含 `--passive`（见下） | 程序控制同步录制验证通过 |
| `wuji2_inspect_recording.py` | 录制摘要/曲线图/降采样（50 Hz 供仿真回放） | 通过 |
| `wuji2_reset_open.py` | 任意姿态 → 张开复位（默认 1 s ramp） | 到位精度 max 0.055 rad |

录制 NPZ 格式：`positions (T,20)`、`timestamps_s`、`device_ts_us`、`nids`、`joint_names`、
`sn`、`rate_hz`、`mode`。旧文件 `smoke_test.npz`/`pose_recording.npz` 的 `joint_names`
字段是修 bug 前写入的坏值，inspect 工具会自动回退到规范名。

## 被动示教可行性调查（本日主要结论）

**问题**：能否像主流灵巧手那样，让电机零刚度使能（或去使能），人手掰动手指，
由编码器流记录姿态轨迹？

**结论：不能。当前固件的 `joint_states` 位置/速度流只上报电机受控运动的反馈；
外力引起的机械偏移完全不上报。**

### 实验证据（5 轮，均在 `WH2JA01260910001`）

| # | 场景 | 指令 | 结果 |
|---|---|---|---|
| 1 | 去使能，人手掰 10 s | 无 | travel = 0.000 rad（量化噪声 ±4e-5） |
| 2 | 使能 kp=0/kd=0，人手掰 8 s | 无 | travel = 0.000 rad |
| 3 | 使能 kp=0.05 + 100 Hz 目标跟随实测，人手掰 12 s | 跟随 | travel = 0.000（电机误差恒 0 → 无受控运动） |
| 4 | **金标准**：命令食指 PIP 弯 +0.5 rad | ramp 2 s | 流读到 **+0.375 rad** —— 流本身工作正常 |
| 5 | 掰手时观察 `joint_diagnostics.current` | 无 | 电流有 0.05–0.06 A 波动 —— 反映外力但不是角度 |

排除的替代角度源：`joint_states.velocity`（同样冻结）、IMU（仅姿态）、
指尖触觉流（未推流）、`joint_diagnostics`（无位置字段，仅有电流/温度/电压）。

### 与官方行为的关系

1 代手 SDK（wujihandpy 1.8.0）自带 `example/joint/7.glove_donning.py`：
驱动到手套穿脱位时用**低通滤波 + 100 Hz 位置控制**——那是**主动**运动，
不是被动示教。1 代手文档中也没有"零刚度被动上报"的承诺。因此更准确的说法是：
**"掰着手录姿态"在这款 2 代手（固件 2026.9.x）上不可用**；是否属于官方计划内特性
未知，需要向 Wuji 确认。可行的替代路径：

1. **程序控制 + 同步录制**（本日已验证，`open_close_demo.npz` 行程数据完整）；
2. 请求 Wuji 固件增加"外力上报"或纯阻尼（零 kp + 位置上报）模式；
3. 外部感知方案：相机 + 手部关键点（MediaPipe）→ 官方 RetargetSession
   （`HandModel.WujiHand2`）重定向成 20 关节指令。

## 遗留

- 1 代手 `finger(0).joint(3)` 故障待硬件排查（重新插拔级联线/返修）。
- 主机 IP 与第二只手冲突待调整。
- 仿真→真机的动态跟踪滞后（~0.5 rad @ 50 Hz 软增益）可尝试提高 kp/effort 压缩。
- 真机录制回放进 MuJoCo 对比（`open_close_demo_50hz.npz` 已备好）未做。
