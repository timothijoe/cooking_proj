# 把当前仿真迁移到另一台机器（精简包）

首次交接请直接使用[完整交接单](../docs/handoff.md)，包含所有文件、系统准备、顺序命令、验收和常见问题。本页保留精简包范围与再次制作说明。

代码、参数清单和文档从 GitHub 获取；未入 Git 的运行资产单独恢复。此包按实际模型引用收集文件，不是整个 `local/` 的备份。

## 要拷哪些文件

本机交付目录为 `local/transfer/minimal-v43-food-v4/`。具体文件数、压缩大小和源码提交见同目录 `PACKAGE_INDEX.json`。

| 文件 | 用途 |
|---|---|
| `runtime-minimal.tar.gz` 和同名 `.sha256` | 必需，约 61 MB。模型、权重、标定和运行库 |
| `videos-optional.tar.gz` 和同名 `.sha256` | 可选，约 18 MB。两段 43 号视频、V4 豆腐视频和小型结果摘要 |
| `PACKAGE_INDEX.json`、`README.md` | 对应 Git 提交、恢复步骤和校验入口 |

只运行仿真，拷第一行即可。视频包内的报告放在 `local/migration-reports/`，不伪装成含完整轨迹的已完成实验。

运行包保留：

- 默认 M6-S/Beta 2 与当前 M6Lite 750 双臂、左 Hand 2.2、右 Wuji1 的运行 XML/URDF 及其实际引用网格。
- 菜刀、护具、V5 食材米制网格、当前使用的两只黑色手套 GLB 和绑定姿态元数据。
- 28/29/35a、39–43 号需要的推理权重，43 号的 28 份标定 JSON，以及少量用于固定指令重放/重新采集的参考动作。
- MCUT Linux x86_64 动态库及对应源代码、构建文件和许可证。

不含全量训练集、失败试验、历史输出、原始录像、渲染帧、STEP/CAD、未使用的 USD、独立备菜台工程、厂商硬件 SDK、虚拟环境、PyTorch 二进制包、Isaac Sim 或 Blender。本机原件没有删除。历史文档仍指向原始记录；精简包并不包含所有历史链接的目标。

## 新机器恢复

推荐 Linux x86_64、Python 3.12。先克隆当前分支，在 `PACKAGE_INDEX.json` 给出的 `source_commit` 上检出，再恢复到新工作区。不要把旧机器的 `.venv` 复制过来。

```bash
git clone --branch chop_wok_version_01_branch git@github.com:timothijoe/cooking_proj.git
cd cooking_proj
# 如分支已有后续更新，先 git checkout <PACKAGE_INDEX.json 中的 source_commit>
python3 tools/local_bundle.py verify /path/to/runtime-minimal.tar.gz
python3 tools/local_bundle.py restore /path/to/runtime-minimal.tar.gz --root .
uv sync --locked
```

`.sha256` 要放在压缩包旁。恢复器核验整个压缩包和逐文件 SHA-256，拒绝不安全路径、链接和已存在的目标文件，不会覆盖旧工作区。应使用新克隆的目录；视频包可以随后用相同 `restore` 命令恢复。

不需要重建原机器的 `/home/linux/…` 路径。代码优先使用项目内资产。若环境里曾设置 `ROBOTIC_UTILS`、`COOKING_MCUT_LIBRARY` 或 `COOKING_GLOVE_SOURCE`，先确认它们没有覆盖本包路径。

## 验证与运行

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python -c 'from cooking.robot import Robot; print(Robot().m.nu)'
OPENBLAS_NUM_THREADS=1 .venv/bin/python -c 'from cooking.cutting.setup750 import scene750; from cooking.scene import compile_scene; print(compile_scene(scene750(.052)).nu)'
OPENBLAS_NUM_THREADS=1 .venv/bin/python -c 'from cooking.cutting.geometry import MCut; print(MCut().path)'

# 43 号已通过的一条仿真样本；每次使用新输出目录。
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m cooking.proprio_calibrated43 full local/outputs/new-machine-43 --variant urdf --case friction_1mNm --seed 53006
```

前两个数字应为 27、54。本机异目录复算最后一条命令得到九刀、三次倒手、全部独立检查通过，仿真时间约 22.88 秒。跨 CPU、依赖或原生库版本可能有数值差异，仍需查看本次报告；该样本不能代表其他条件都成功。

### 黑色手套与新视频

手套加载顺序为 `COOKING_GLOVE_SOURCE` 显式指定目录 → `ROOT/wuji_four_hands` → 原工程旁的 `prep_station_v1/isaac_sim/wuji_four_hands`。小包已经提供项目内目录，原工程路径不再必需。旧的大型蒙皮缓存不打包，可从两只 GLB 重建：

```bash
.venv/bin/python -m cooking.glove_visuals local/outputs/new-machine-43 local/outputs/new-machine-43-skin
MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 .venv/bin/python -m cooking.proprio_three_view local/outputs/new-machine-43 local/outputs/new-machine-43-skin/display_skinned.xml local/outputs/new-machine-43-video --label '43版复算'
```

渲染需要本机 EGL/OpenGL、FFmpeg、ffprobe 和 Noto Sans CJK 字体。只播放可选包中的 MP4 不需要 Python、MCUT 或仿真环境。

### 食材 V2–V4 的额外依赖

这些依赖不塞进资产包，避免携带近 1 GB 的平台相关 Python 文件。在锁定基础环境之后，按原布局单独安装：

```bash
uv pip install --python .venv/bin/python --no-deps --target local/learning/food_v2_deps -r requirements-food.txt
PYTHONPATH=local/learning/food_v2_deps OPENBLAS_NUM_THREADS=1 .venv/bin/python -m cooking.food_v4 --output local/outputs/new-machine-tofu4
```

`requirements-food.txt` 记录本机验证过的 SciPy、Shapely、Pillow 版本，NumPy 由基础锁定环境提供。目标平台没有对应 wheel 时需要使用可安装的环境并重新验证。训练网络另需自行安装适合目标机的 PyTorch；已有网络推理不需要 PyTorch。43 号完整训练数据没有打包，可以用所带的小型参考动作重新采集；39/40 等旧训练过程所需的完整历史语料不在本包内。

只装基础环境时，可选训练/食材测试会跳过。小包未含 V4 已保存的 `trial.npz`，其两项历史记录回归也会跳过；这不代表新增运行已通过该检查。

### MCUT 原生库不兼容时

附带的 `.so` 只针对 Linux x86_64。其他架构或系统应重编，使用新目录避免旧 CMake 缓存：

```bash
cmake -S local/vendor/mcut -B local/vendor/mcut/build-host -DCMAKE_BUILD_TYPE=Release -DMCUT_BUILD_AS_SHARED_LIB=ON -DMCUT_BUILD_TESTS=OFF -DMCUT_BUILD_TUTORIALS=OFF -DMCUT_BUILD_DOCUMENTATION=OFF -DMCUT_BUILD_WITH_COMPUTE_HELPER_THREADPOOL=OFF
cmake --build local/vendor/mcut/build-host --target mcut -j 2
export COOKING_MCUT_LIBRARY="$PWD/local/vendor/mcut/build-host/bin/libmcut.so"
```

macOS/Windows 应把最后的文件名改成实际生成的 `.dylib`/`.dll`。本轮只验证 Linux，未验证这些平台或真实硬件。

## 再次制作小包

在具有完整本地原件的工作区运行。构建器不会删除原数据，输出目录必须没有同名压缩包。

```bash
python3 tools/local_bundle.py plan
python3 tools/local_bundle.py build local/transfer/another-release --kind runtime
python3 tools/local_bundle.py build local/transfer/another-release --kind videos
```

每包都附带逐文件清单、SHA-256、对应提交和工作树是否有未提交修改。运行包不含源代码；与 GitHub 的对应提交一起使用。许可证和来源元数据随资产保留，资产包不提交进 Git。

[环境搭建](environment_setup.md) · [43 号结果与限制](../docs/design/proprioceptive-calibration43.md) · [资源接口](../docs/agent/interfaces/local-resources.md)
