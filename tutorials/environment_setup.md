# 环境安装与重建

在仓库根目录使用 Linux、uv 和 Python 3.12。`uv sync` 会更新项目环境，模型和原生库另行恢复。`python -m` 是模块调用方式。

```bash
uv sync --locked
uv run --locked python -m cooking --help
uv run --locked python -m cooking.cutting --help
uv run --locked python -m cooking.fastcut --help
uv run --locked python - <<'PY'
from cooking.scene import Models
for path in (Models().arm, Models().hand):
    print(path, path.is_file())
PY
```

两行路径都应为 True。若指向意外目录，核对 `ROBOTIC_UTILS`。模型缺失时按[资源清单](../manifests/README.md)准备。安装过程用 Ctrl+C 中止。

## 切割

已有动态库时只执行最后一行。新建环境需 CMake、C++ 工具链和清单中的 MCUT 源码。下面的命令会写入独立构建缓存，保持核心资产 ID 不变。旧机器的 CMake 缓存可能写死原位置，遇到冲突请选新的构建目录，并用 `COOKING_MCUT_LIBRARY` 指定新库路径。

```bash
cmake -S vendor/essential/core/mcut -B local/cache/mcut_native -DCMAKE_BUILD_TYPE=Release -DMCUT_BUILD_AS_SHARED_LIB=ON -DMCUT_BUILD_TESTS=OFF -DMCUT_BUILD_TUTORIALS=OFF -DMCUT_BUILD_WITH_COMPUTE_HELPER_THREADPOOL=OFF
cmake --build local/cache/mcut_native --target mcut -j 4
export COOKING_MCUT_LIBRARY="$PWD/local/cache/mcut_native/bin/libmcut.so"
uv run --locked python -c 'from cooking.cutting.geometry import MCut; print(MCut().path)'
```

## Isaac 专用环境

仅并行实验需要。先安装 Isaac Sim 5.1 及兼容驱动。使用 SDK 的 Python 3.11。已有环境时先检查 `.venv-isaac/pyvenv.cfg`，需要重建请保留旧目录，在独立工作区操作。

```bash
export ISAAC_CUTTING_RUNTIME="$HOME/simulators/isaac-sim-5.1.0"
test -x "$ISAAC_CUTTING_RUNTIME/python.sh"
uv venv --python "$ISAAC_CUTTING_RUNTIME/kit/python/bin/python3" .venv-isaac
uv pip install --python .venv-isaac/bin/python -r cooking/fastcut/requirements.txt
.venv-isaac/bin/python -V
bash cooking/fastcut/launch.sh benchmark --help
```

不要覆盖 SDK 自带的 NumPy 或 Torch。视频需要 FFmpeg、ffprobe，中文信息条使用 `/usr/share/fonts/opentype/noto/` 下 NotoSansCJK-Regular.ttc 和 NotoSansCJK-Bold.ttc。图形桌面用于 Viewer，EGL 用于离屏渲染。见[故障排查](troubleshooting.md)。
