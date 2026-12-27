# 换机与精简恢复

旧版全量包如需海绵 V1，另按[海绵升级](sponge.md#旧版换机)更新源码及资产。

## Version 02

已有资产时按[版本与增量教程](asset_updates.md)操作。首次安装在 `local/transfer/version_02_layers/` 中选择主包。旧 `version_02/` 保留了平铺目录的源码和资产，使用新工具恢复旧资产时会映射到新路径。每个包连同同名 `.sha256` 一起复制。只跑切菜仿真选 `simulation_v02`，只做真机与遥操作的离线复验选 `teleop_v02`。两者可合并。扩展模型 `models_v02` 和研究样本 `research_v02` 均搭配仿真包使用。详见[资产清单](../manifests/README.md)与[复验结果](../docs/agent/assets/chronicles/2026-12-28-bundles.md)。只在授权设备上恢复。

从可信的交接目录执行。已有匹配源码时只设置 pack，再进入干净的项目根，从 restore 步骤开始。

```bash
set -e
pack="$PWD"
sha256sum -c source_v02.tar.gz.sha256
dest=$(mktemp -d "$HOME/cooking-v02-XXXXXX")
tar -xzf source_v02.tar.gz -C "$dest"
cd "$dest"
python3 tools/local_bundle.py restore "$pack/simulation_v02.tar.gz"
# 其余按需恢复
# python3 tools/local_bundle.py restore "$pack/teleop_v02.tar.gz"
# python3 tools/local_bundle.py restore "$pack/models_v02.tar.gz"
# python3 tools/local_bundle.py restore "$pack/research_v02.tar.gz"
```

仿真继续按[重建环境与复验](#重建环境与复验)操作。仅使用真机包时，执行 `uv sync --locked --python 3.12` 后按[离线复验](omi_offline.md)操作。上游快照仅保存在原交接包中。新旧包不可叠加。

## dec27 原始交接包

本节仅适用于原始源码。先在独立目录还原平铺布局，再更新源码并执行[一次性升级](asset_updates.md#旧机器一次性升级)。不要混用两套目录清单。

本机的 `local/transfer/dec27_2026/` 是从同名 ZIP 解出的原始交接目录。源码对应 `a7c0a53`。如需 Version 02 的回放兼容改动，请使用本分支配套源码。原始交接包不含补录的旧实验、运行环境和展示视频。只在授权机器上恢复 SDK 和采集数据。

| 文件 | 适用范围 |
|---|---|
| `runtime-minimal.tar.gz` 与同名 `.sha256` | 基础仿真需要的 496 个文件，含 MCUT、双臂与四手、右手姿态、食材、相机标定、43 号、豆腐 V4、左刀重定向输入和 V7 |
| `hardware-sdk.tar.gz` | 天机 0408、补丁与 Wuji SDK。离线回放无需加载设备库 |
| `research-essential.tar.gz` | 灵巧手与腕指协同录制、真机与遥操作模块的上游快照、V5/V6 输入、左刀脚本与动作归档 |
| `assets.sha256` | 完整恢复后核验 1,848 项 |

## 恢复

在 Ubuntu x86_64 和 Python 3.12 上，从可信的完整交接目录执行。以下命令在全新目录恢复参考源码。已有匹配源码时，先在包目录设置 `pack="$PWD"`，再到没有本地资产的项目根，从 verify 步骤开始。查看并确认压缩包校验结果后再解包。

```bash
set -e
pack="$PWD"
sha256sum -c SHA256SUMS
dest=$(mktemp -d)
tar -xzf source.tar.gz -C "$dest"
cd "$dest"
python3 tools/local_bundle.py verify "$pack/runtime-minimal.tar.gz"
python3 tools/local_bundle.py restore "$pack/runtime-minimal.tar.gz"
sha256sum --quiet -c manifests/runtime.sha256
```

仅做仿真可直接重建环境。需要完整恢复时，在同一终端继续。遇到文件已存在或校验失败应停下核查。

```bash
tar -xzkf "$pack/hardware-sdk.tar.gz"
tar -xzkf "$pack/research-essential.tar.gz"
sha256sum --quiet -c manifests/omi_sdk.sha256 manifests/omi_recordings.sha256 "$pack/assets.sha256"
```

重建视频还需本机 FFmpeg 入口。安装 FFmpeg 后可执行 `mkdir -p local/runtime/bin`，在该入口尚不存在时执行 `ln -s "$(command -v ffmpeg)" local/runtime/bin/ffmpeg`。标定只对应原设备，换设备须重新核对。

## 重建环境与复验

按[环境教程](environment_setup.md)准备 uv。依赖和仿真器按机器重装。以下命令从项目根执行，使用全新输出目录。

```bash
uv sync --locked --python 3.12
uv pip install --python .venv/bin/python --no-deps --target local/runtime/learning/food_v2_deps -r requirements-food.txt
(
  unset ROBOTIC_UTILS COOKING_MCUT_LIBRARY COOKING_GLOVE_SOURCE
  export PYTHONPATH="$PWD/local/runtime/learning/food_v2_deps" OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl
  out=local/research/experiments/check_$(date +%Y%m%d_%H%M%S)
  mkdir -p "$out"
  .venv/bin/python -m cooking.proprio_calibrated43 full "$out/cut" --variant urdf --case friction_1mNm --seed 53006
  .venv/bin/python -m cooking.food_v4 --output "$out/tofu"
  .venv/bin/python -m cooking.fastcut.retarget local/baseline/cutting_v43/replay "$out/motion.npz"
  .venv/bin/python -c 'import mujoco as m; x=m.MjModel.from_xml_path("local/baseline/real2sim_v7/station.xml"); assert x.ncam==5 and x.nmesh==55'
)
```

核对两个 `report.json`。43 号应为 9 刀、3 次倒手、8 项检查全过，豆腐应有 3 个事件且 `passed=true`。Isaac 另建环境，执行 [两刀测试](../docs/agent/fastcut/chronicles/2026-12-27-isaac.md)。重新拟合 V7 可补充研究包内的[原始采集与前序实验](../docs/agent/assets/evolution/real2sim-look.md)，还需按具体工具安装额外依赖。

## 再次打包

从具有 Git 元数据的项目根操作。检查未提交的源码，交接时连同实际运行版本一起保存。新增资产按[规范](../PROMPTS/resource_layout.md)审核并更新逐文件清单。打包会拒绝缺失、内容变化或使用链接的输入。

```bash
out=local/transfer/pack_$(date +%Y%m%d_%H%M%S)
for kind in simulation_v02 teleop_v02 models_v02 research_v02; do
  python3 tools/local_bundle.py build "$out" --kind "$kind"
  python3 tools/local_bundle.py verify "$out/$kind.tar.gz"
done
```

在具备原始输入的本机上运行。只需某个包时缩减循环列表。省略 `--kind` 仍生成兼容旧版的 runtime-minimal.tar.gz。资产工具不会自动保存项目源码，未提交的工作需另存配套源码快照。

[资源分层](../docs/agent/assets/evolution/storage.md) · [整理与验收](../docs/agent/assets/chronicles/2026-12-28-bundles.md)
