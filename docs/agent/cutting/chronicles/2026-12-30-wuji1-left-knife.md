# 2026-12-30 · Wuji 1 左手持刀，32 号九刀复现

**讨论握姿时，先看第五刀下刀的 14.95 秒。** 这是左手切片阶段最接近各关节中位数的一帧。原版用右手持刀，这次复跑原版，再将同一轨迹拟合到原生 Wuji 1 左手。刀与手掌固定，结果只用于仿真姿态对照。未操作真机。

[左手 20 轴参考表](../evolution/mixed-hands.md#wuji-1-左手握刀参考角) · [左手回放，25.32 秒](../../../../local/research/experiments/wuji2_left_knife_32/Wuji1-left-knife.mp4) · [第五刀截图](../../../../local/research/experiments/wuji2_left_knife_32/preview-14.95.png) · [视频和数据包](../../../../local/research/experiments/wuji2_left_knife_32/Wuji1-left-32.zip)

## 按用途取数

| 用途 | 文件与读法 |
|---|---|
| 查看姿态和活动范围 | [关节表 CSV](wuji1-left-32/Wuji1-left-joints.csv) 给出左手中位数、切片范围、URDF 限位，以及原右手姿态和控制目标。两列右手数据仅供对照。 |
| 在仿真里还原某个姿态 | [姿态 JSON](wuji1-left-32/Wuji1-left-pose.json) 的 `joint_order` 对应 20 个角。用 `representative_frame_rad` 还原 14.95 秒的整手姿态。用 `median_pose_rad` 查看逐关节中位数。两组数值都以弧度表示。 |
| 查某一刀或异常 | [逐采样 CSV](../../../../local/research/experiments/wuji2_left_knife_32/Wuji1-left-trajectory.csv) 含采样编号、时间、阶段、接触标记及 20 轴弧度值。按采样编号排序，保留切开时同一时间的两条记录。视频每秒 25 帧，轨迹约每 10 ms 采样一次。 |

关节表和姿态 JSON 随文档保存。视频、完整轨迹和复算脚本在本机 `local/research/experiments/wuji2_left_knife_32/`。换机查看回放需另带视频和数据包，包内不含运行环境、模型或复算脚本。

## 对照与异常

- **原场景**　按[32 号带压退腕](2026-12-24-loaded-retreat.md)复跑，种子 28019，退腕 540 ms，刀距时间 2.20 s。九刀、三次换指共 25.32 s。新旧轨迹的 2,541 组、每组 54 个关节位置逐项相同。此一致性只针对原右手持刀场景。
- **换成左手**　按 [NativeHand.fit](../../../../cooking/fastcut/retarget.py) 将腕部和五个指尖目标关于场景 Y=0 平面反射。原右手 MJCF 将指尖几何固定在末节，先恢复其局部偏移。用[左手 URDF](../../../../local/essential/core/robots/m6lite750/wuji1/urdf/left.urdf)逐帧限位拟合。切片阶段最大指尖位置误差小于 0.001 mm，全程最大约 0.43 mm，发生在 0.24 s。误差量的是仿真指尖与镜像目标之间的距离。
- **起始异常**　0.01 至 0.19 s 共 19 个采样，食指与刀身钢体凸包相交，最大约 2.48 mm。这段属于接近阶段，未纳入握姿统计。若要研究如何从张手过渡到握刀，优先复查这段食指路径。
- **切片阶段**　筛选下刀、切开和提刀共 861 个采样，用[左手 MJCF](../../../../local/essential/core/robots/m6lite750/wuji1/mjcf/left.xml)与镜像刀具逐帧核对。五指均接触 102 × 26 × 21 mm 的刀柄代理盒，手指与盒体最大几何重叠约 2.08 mm，未检出手指与钢体凸包相交。固定掌刀连接承担了工具约束，尚未验证松开约束后的握持力、防滑及实物装配。

## 如何复核

本次使用分支 `chop_wok_version_02_branch_tj_ubuntu`，基于 `1e8a937` 的工作树。原版动力学使用 MuJoCo 3.10.0，左手拟合与回放使用 MuJoCo 3.15.0、EGL。视频上方是运动视角，下方两个视角相对手掌固定，隐藏了机械臂、食材和另一只手。此处与[43 号 Isaac 左刀右扶](2026-12-27-swapped.md)的轨迹和时序不同。

在本机项目根目录执行以下命令，可以校验文件，并将原版及左手对照复算到新目录。需要本机已有的两套环境、原始存档和脚本。文件版本见[校验清单](wuji1-left-32/SHA256SUMS)。

```bash
set -e
sha256sum -c docs/agent/cutting/chronicles/wuji1-left-32/SHA256SUMS
work=$(mktemp -d)
src=local/research/experiments/wuji2_left_knife_32
export E=local/research/experiments/wuji2_guard_abc_replay_01/run32/evaluation
export PYTHONPATH=. OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl
.venv/bin/python -m cooking.touch --model local/baseline/cutting_v43/learned29/touch.json \
  --timing manifests/tempo30.json --finger-transfer manifests/hand31.json \
  --loaded-retreat-ms 540 --seed 28019 --output "$work/replay"
cp "$src/fit.py" "$src/checkleft.py" "$src/export.py" "$src/movie.py" "$work/"
for script in fit checkleft export movie; do
  local/runtime/sponge_v1/bin/python "$work/$script.py"
done
printf '复算目录 %s\n' "$work"
```

[原版复跑报告](../../../../local/research/experiments/wuji2_left_knife_32/replay/evaluation/report.json) · [左手拟合日志](../../../../local/research/experiments/wuji2_left_knife_32/fit.log) · [返回切割摘要](../current.md)
