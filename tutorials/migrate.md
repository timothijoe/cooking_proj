# 换机与精简恢复

当前包在 `local/transfer/omi_v1/`。使用与其匹配的工作树，包含尚未提交的文件。单独检出包内记录的 HEAD 不能复现本次变更。优先使用同目录的 `source.tar.gz` 和校验文件，或使用已经包含这些变更的代码副本。

| 内容 | 必要性 |
|---|---|
| `runtime-minimal.tar.gz` 和同名 `.sha256` | 必需。496 个文件，约 136.3 MB，含 MCUT、双臂与四手、OMI 离线右手模型和姿态、食材网格、相机标定、43 号、豆腐 V4、左刀重定向输入与 V7 静态场景 |
| `videos-optional.tar.gz` 和同名 `.sha256` | 可选，沿用 local/transfer/layout_v1/ 下的包。约 25.1 MB，含 MuJoCo 九刀、Isaac 16 目标和 V7 环绕录像 |
| `*-manifest.json` | 包内清单的外部副本，可核对版本、路径、大小和哈希 |

## 恢复

在 Ubuntu x86_64 和 Python 3.12 上，先把收到的文件放在项目外的同一目录，从该目录执行。使用可信来源的包和独立空目录。已有匹配源码时跳过解压源码步骤，在项目根设置指向包目录的绝对路径变量 `pack`。

```bash
pack="$PWD"
sha256sum -c source.tar.gz.sha256
dest=$(mktemp -d)
tar -xzf source.tar.gz -C "$dest"
cd "$dest"
python3 tools/local_bundle.py verify "$pack/runtime-minimal.tar.gz"
python3 tools/local_bundle.py restore "$pack/runtime-minimal.tar.gz"
sha256sum --quiet -c manifests/runtime.sha256
```

恢复拒绝覆盖已有文件。视频可选，另执行 `python3 tools/local_bundle.py restore "$pack/videos-optional.tar.gz"`。手动复制时保留三个核心目录的相对层级并执行同一校验。标定只对应原设备，换设备须重新核对。

## 重建环境与复验

按[环境教程](environment_setup.md)准备 uv。依赖和仿真器按机器重装。以下命令从项目根执行，使用全新输出目录。

```bash
uv sync --locked --python /usr/bin/python3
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

核对两个 `report.json`。43 号应为 9 刀、3 次倒手、8 项检查全过，豆腐应有 3 个事件且 `passed=true`。Isaac 另建环境，执行 [两刀测试](../docs/agent/fastcut/chronicles/2026-12-27-isaac.md)。重新拟合 V7 还需[原始采集与前序实验](../docs/agent/assets/evolution/real2sim-look.md)，不在默认包内。

## 再次打包

从具有 Git 元数据的项目根操作。检查未提交的源码，交接时连同实际运行版本一起保存。新增资产按[规范](../PROMPTS/resource_layout.md)审核并更新逐文件清单。打包会拒绝缺失、内容变化或使用链接的输入。

```bash
out=local/transfer/layout_$(date +%Y%m%d_%H%M%S)
python3 tools/local_bundle.py plan
python3 tools/local_bundle.py build "$out"
python3 tools/local_bundle.py verify "$out/runtime-minimal.tar.gz"
# 有三段精选录像时可额外运行
python3 tools/local_bundle.py build "$out" --kind videos
```

[资源分层](../docs/agent/assets/evolution/storage.md) · [整理与验收](../docs/agent/assets/chronicles/resource-layout-2026-12-27.md)
