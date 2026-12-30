# 真机与遥操作 · 右臂与灵巧手的离线复验

## OMI V3 与海绵接触

[迁移记录、起姿参数和限制](../docs/agent/assets/chronicles/omi-import-2026-12-29.md) · [实时对照](../local/research/experiments/omi_v3_sponge_01/wuji2_sponge.mp4) · [十轮加速](../local/research/experiments/omi_v3_sponge_01/wuji2_ten_rounds.mp4)

在工程根目录，使用带 MuJoCo 3.15.0 的海绵环境。需要 750 和 Wuji 2 右手资产、V1 海绵、V2 的 workspace_snapshot.json 和 wuji_right_v1/pose.json。渲染使用 Pillow、Noto Sans CJK 和 ffmpeg。下面的入口只使用本地数据。每次选一个新目录，防止覆盖上次结果。

```bash
out=local/research/experiments/omi_v3_repeat_01
py=local/runtime/sponge_v1/bin/python
export OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl
"$py" -m cooking.sponge.omi_cycle "$out/air" --air --rounds 1
"$py" -m cooking.sponge.omi_cycle "$out/raw"
"$py" -m cooking.sponge.omi_cycle "$out/level" --prepared
"$py" -m cooking.sponge.omi_video "$out"
"$py" -m cooking.sponge.omi_cycle "$out/long" --prepared --rounds 10
"$py" -m cooking.sponge.omi_video "$out" --long
```

每个工况保存 model.xml、trajectory.npz 和 report.json。主视频比较两轮 A 和 B，第二个视频以四倍速回放 B 的十轮。时间零点在模拟接近和静置之后。每轮累计移动 5 mm，轨迹不会因为支撑不足自动停止。看 steps 中的 support_min_N、moving_clear_max_N、end_load_N 和整体 max_drift_mm，不能按完成帧数判断成功。`--prepared` 是离线假设手型，不写入真实控制链。

接收端与发送端按 2.35 秒主行程配套。接收端有限位移函数现在放在同包 wrist_step.py 内。ROS 源码换版后可用下文的编译命令，离线回放无需运行 ROS。旧 V2 复验会单独恢复旧安装方向。

## OMI V2 离线对照

在项目根使用配套的仿真和遥操作资产。旧包缺少两份基准时，从 V2 源快照按 [targets 映射](../manifests/omi_v2.json)补齐。五份 J 日志可选，只有两份含机械臂轨迹。确认输出的 frames 为 6998 才覆盖本次全部历史反馈。

```bash
bash tools/real/wuji_pair.sh simulate-jog
bash tools/real/wuji_pair.sh distance A
.venv/bin/python -m cooking.real.wrist_level --snapshot local/baseline/omi_v2/workspace_snapshot.json
.venv/bin/python -m cooking.sim2real.omi_v2
.venv/bin/python -m pytest -q tests/real tests/test_omi_snapshot.py tests/test_local_bundle.py tests/test_asset_versions.py
.venv/bin/python -m pytest -q tests/test_sponge*.py tests/test_m6lite750.py
python3 tools/omi_snapshot.py diff omi_v3
```

最后一条需要原上游和外部手模目录。Archived pose rejected 是存档起姿触发无名指限值的预期结果。Offline test fixture 使用另一组姿态，仅供离线比较。详见[实测和模拟的区别](../docs/agent/assets/chronicles/omi-import-2026-12-28.md)。

## V1 回放与通用检查

[11 份日志的 MuJoCo 对照视频、重建方法与复现步骤](../docs/agent/replay/chronicles/omi-wrist-2026-12-27.md)

在项目根使用 Python 3.12 环境与[新版运行包](migrate.md)。下列命令仅读取文件或使用模拟对象，不启动 ROS 节点，不导入硬件 SDK。

```bash
bash tools/real/wuji_pair.sh
.venv/bin/python -m cooking.real.wuji_compare
.venv/bin/python -m pytest -q tests/real tests/test_omi_snapshot.py
```

第一条按已保存的右手基准姿态计算两步目标。食指、中指、无名指的位移按假定的腕部正 Z 轴投影，单位 mm，不能据此判断真实法兰的方向。A 方案每步退腕 10 mm，B 每步 5 mm。第二条重建历史对比页 `local/media/reports/omi_right/comparison.html`，该演示为隔离指尖补偿的影响，两个方案都按每步 5 mm 计算。

有本机历史记录时可运行以下复核。联动汇总写入 `local/research/experiments/omi_right/pair_summary.json`，只统计末帧和跟踪误差，不推断成功或中止原因。

```bash
sha256sum --quiet -c manifests/omi_recordings.sha256
.venv/bin/python -m cooking.real.review
.venv/bin/python -m cooking.real.wuji_shift_review
```

若要复查上游文件映射，还需从研究包内的快照补齐原始对照数据。在项目根执行一次，已有文件时只核对哈希。

```bash
python3 - <<'PY'
from pathlib import Path
import hashlib, json, tarfile
key = 'local/wuji-compare.json'
row = json.loads(Path('manifests/omi_v1.json').read_text())['targets'][key]
dest = Path('local/research/experiments/omi_right/original.json')
if not dest.exists():
    with tarfile.open('local/archive/omi_versions/omi_v1/source.tar.gz') as bundle:
        data = bundle.extractfile(key).read()
    assert hashlib.sha256(data).hexdigest() == row['sha256']
    dest.parent.mkdir(exist_ok=True, parents=True)
    with dest.open('xb') as stream:
        stream.write(data)
assert hashlib.sha256(dest.read_bytes()).hexdigest() == row['sha256']
PY
```

## 依赖边界

- 右手从 `local/essential/teleop/hands/wuji_hand2_beta2/` 读取右手本体、带安装件的 URDF 和网格。上游 Wuji v2026.9.11，提交 c2cd7f8d，保留 LICENSE 和 provenance.json。基准姿态为 `local/baseline/wuji_right_v1/pose.json`，新采集不覆盖。
- Ubuntu 24.04、ROS 2 Jazzy 和 colcon 环境可执行 `bash tools/real/build_ros.sh`。从本项目的两个包构建，产物写到 `local/runtime/ros2/`。只编译不启动。源码在 [ros2](../ros2/)。
- Tianji 0408 原机提供的版本与 readwait 版本在 `vendor/essential/teleop/tianji_v0408/`，后者把一次响应等待从 500 改为 2000 ms，补丁保存在 `vendor/essential/teleop/patches/tianji_v0408/`。原机提供的 original 也含重编库。Wuji SDK 2026.12.21 在 `vendor/essential/teleop/wuji_sdk_v2026_12_21/`，仅适配该 CPython 3.12 Linux x86_64 环境。校验命令为 `sha256sum --quiet -c manifests/omi_sdk.sha256`。本地备份 `local/transfer/dec27_2026/hardware-sdk.tar.gz` 与默认包分离，许可范围尚未确认，不随源码分发。
- 设备入口保留原有确认与限值，并增加默认关闭的硬件开关。上游 check 和 ready 也会尝试访问设备。离线仅使用本页列出的入口。原始快照内的脚本未增加保护，不从参考目录运行。
- 历史负载的惯量主值 0.007492、0.001、0.008881 不满足刚体三角关系。实际负载、TCP、方向和限位需现场重新核实。该联动路径使用 MIT，现有切菜台架适配器使用 MIT_V2，保持分离。未接入带刀、带接触或策略下发。

[快照和下次迁移步骤](../docs/agent/assets/evolution/omi-migration.md)
