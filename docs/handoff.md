# 新机器恢复交接单

**接手自由土豆五刀感知**　先看[感知交接单](perception-handoff.md)，其中列出了本机新增的源码、轨迹、标注索引和渲染依赖。

**接手右手倒手研究**　先读 [Real2Sim 专项交接单](real2sim-handoff.md)。V2 实测回放、网格修正与 V3 对照另有补充包，原始数据取自 12 月 31 日离线分析包。

**原机数据盘**　`/data/home_local/` 按项目分目录，烹饪资料在 `chop_wok_cooking_proj/`。工作区 15 个历史帧目录仍依赖数据盘。[路径与恢复核对](agent/assets/chronicles/2026-12-28-home-local.md)

**海绵 V1**　下方初版交接包需配合新版源码和[海绵增量](../tutorials/sponge.md#旧版换机)。运行台架仅需 3.51 MB 核心增量，另建独立 Python 3.11 环境。

## Version 02 交接

已装资产先用 `python3 tools/asset_versions.py status` 查看各层 ID，按[增量教程](../tutorials/asset_updates.md)只传变化。若另一台机器已有旧版平铺资产，可在更新源码后本地转换，不必重传模型。

首次安装从项目根的 `local/transfer/version_02_layers/` 选包。每个 `.tar.gz` 都要带上同名 `.sha256`，整目录交接时附上 `index.json`、`SHA256SUMS` 和说明文件。当前分支基于 `118cbcd`，该提交早于整合改动。没有匹配工作树时使用 `source_v02.tar.gz`，其中源码和文档以打包时为准。

| 需要做的事 | 要带的资产 | 压缩后合计 |
|---|---|---:|
| 复算右刀、豆腐、左刀轨迹或载入 V7 | `simulation_v02` | 132.50 MB |
| 单独复验真机与遥操作的历史记录 | `teleop_v02` | 21.25 MB |
| 同时开发上面两项 | 两个主包 | 153.75 MB |
| 在仿真基础上编辑备菜台、完整手模或 V5 展示资产 | `simulation_v02` + `models_v02` | 698.48 MB |
| 在仿真基础上复核训练样本或工作站拟合输入 | `simulation_v02` + `research_v02` | 433.15 MB |
| 恢复全部选定输入 | 四个资产包 | 1,020.38 MB |

表中另计源码，实际字节数见 index.json。完整目录含源码、各包、索引和校验文件，约 1.024 GB。SDK、实拍图像和现场记录仅交接至授权设备。

1. 在目标机器上按[换机教程](../tutorials/migrate.md#version-02)校验所选包，在空目录准备源码，逐包运行 `python3 tools/local_bundle.py restore`。旧 dec27 运行包与新包有重叠，分开恢复。
2. 重建 [Python 与仿真环境](../tutorials/environment_setup.md)，清除旧机器的模型路径覆盖。目标机器无需 `old_local/`、`runs`、数据盘帧缓存或旧虚拟环境。Isaac Sim、FFmpeg 和可选训练依赖按需安装。
3. 核对[独立恢复验收项](agent/assets/chronicles/2026-12-28-bundles.md)。仿真验收看九刀与豆腐报告。真机与遥操作按[离线流程](../tutorials/omi_offline.md)复验，设备标定需另行核实。

若机器上已恢复两个分层主包，补齐所有新增 essential 文件只需加 `models_v02`。[资产差异](agent/assets/evolution/migration.md#相比-tj-增加的模型)列出具体型号、格式与大小。视频、原始备份和完整历史实验按需另存。

## 以下为旧版 c472411a 的归档说明

仅在恢复对应旧源码时使用。下表链接指向 Version 02 归档，原机命令和包校验值保留。

这份文档是交接总入口，按顺序执行即可。资产包不内嵌进 Markdown，放在文档旁，通过下表链接访问。下面按 **Ubuntu 22.04/24.04、x86_64、Bash** 编写；已做本机异目录恢复验证，尚未验证其他系统或真机。

## 交接物与版本

代码仓库：<https://github.com/timothijoe/cooking_proj>  
分支：`chop_wok_version_01_branch`  
与本包匹配、已经验证的仿真代码提交：`c472411a6b9309ec6bb0da68332776f7ec70d906`。

原机交接目录：`/home/linux/chop_wok_ws/cooking_proj/local/transfer/minimal-v43-food-v4/`。推荐从这里发送 `交接说明.md`；它与本页内容一致，文件链接已适配交接目录。

| 文件 | 大小/用途 | 是否必需 |
|---|---|---|
| [runtime-minimal.tar.gz](../local/archive/previous/transfer/minimal-v43-food-v4/runtime-minimal.tar.gz) | 60.53 MB；运行模型、权重、标定、少量参考指令、MCUT | 是 |
| [runtime-minimal.tar.gz.sha256](../local/archive/previous/transfer/minimal-v43-food-v4/runtime-minimal.tar.gz.sha256) | 运行包校验值，必须与包同目录 | 是 |
| [videos-optional.tar.gz](../local/archive/previous/transfer/minimal-v43-food-v4/videos-optional.tar.gz) | 18.12 MB；两段 43 号视频和一段豆腐 V4 视频 | 否 |
| [videos-optional.tar.gz.sha256](../local/archive/previous/transfer/minimal-v43-food-v4/videos-optional.tar.gz.sha256) | 视频包校验值 | 拷视频时需要 |
| [PACKAGE_INDEX.json](../local/archive/previous/transfer/minimal-v43-food-v4/PACKAGE_INDEX.json) | 版本、精确字节数和哈希 | 建议一起拷 |
| [verification.json](../local/archive/previous/transfer/minimal-v43-food-v4/verification.json) | 原机的异目录恢复验证记录 | 建议一起拷 |
| [runtime-manifest.json](../local/archive/previous/transfer/minimal-v43-food-v4/runtime-manifest.json)、[videos-manifest.json](../local/archive/previous/transfer/minimal-v43-food-v4/videos-manifest.json) | 逐文件清单 | 按需查看 |

压缩包没有上传 GitHub；上述资产链接在原机文档或交接目录副本中使用。新机器须先收到文件，不能只克隆代码。运行包的 SHA-256 为：

```text
1e166f777e0f20069d48c5bdc5999661eeabed2a26bc48a8b78043f6237c047a
```

视频包的 SHA-256 为：

```text
d7033375b261ba0beaac410e54360b37847b43f3b7e9f856c2fbaed47df33028
```

**精简范围**：包含当前默认 M6-S/Beta 2、750 双臂及两种手模型装配、刀和护具、食材网格、在用的两只黑色手套原件、推理权重和标定。没有训练原始数据、旧试验、备份、渲染帧、硬件 SDK、虚拟环境、Python 安装包、Isaac Sim 或 Blender。Python 依赖需要联网安装或另备离线安装包。

## 0．把交接文件放到新机器

把必需的两个文件和本说明放到新机器的 `~/Downloads/cooking-transfer/`。可用 U 盘、SFTP 或 scp。如果用 scp，在**原机器**执行下面两行，并替换 `新机用户名@新机地址`：

```bash
ssh 新机用户名@新机地址 'mkdir -p ~/Downloads/cooking-transfer'
scp /home/linux/chop_wok_ws/cooking_proj/local/transfer/minimal-v43-food-v4/runtime-minimal.tar.gz /home/linux/chop_wok_ws/cooking_proj/local/transfer/minimal-v43-food-v4/runtime-minimal.tar.gz.sha256 /home/linux/chop_wok_ws/cooking_proj/local/transfer/minimal-v43-food-v4/交接说明.md 新机用户名@新机地址:~/Downloads/cooking-transfer/
```

想看已有视频时，再复制视频包及其 `.sha256`。以下所有命令均在**新机器的同一个 Bash 终端**执行。

## 1．准备基础工具

已有 Git、uv 和 Python 3.12 可以跳过安装。Ubuntu 默认 `python3` 可能是 3.10，而恢复工具需要至少 3.11，因此后续统一用 uv 创建的 Python 3.12 环境运行。

```bash
sudo apt-get update
sudo apt-get install -y git ca-certificates python3 python3-venv libgl1 libegl1 libglfw3

# uv 单独装进工具环境，避免修改系统 Python。
python3 -m venv "$HOME/.venvs/cooking-uv"
"$HOME/.venvs/cooking-uv/bin/python" -m pip install uv
export PATH="$HOME/.venvs/cooking-uv/bin:$PATH"
uv --version
uv python install 3.12
```

若关闭终端后找不到 uv，重新执行上面的 `export PATH=…`。如果仓库需要鉴权，使用有权限的 GitHub 账号；已配置 SSH 的机器也可以把下一步 URL 换成 `git@github.com:timothijoe/cooking_proj.git`。

## 2．拉代码并固定版本

```bash
mkdir -p "$HOME/workspaces"
git clone --branch chop_wok_version_01_branch https://github.com/timothijoe/cooking_proj.git "$HOME/workspaces/cooking_proj"
cd "$HOME/workspaces/cooking_proj"
git checkout --detach c472411a6b9309ec6bb0da68332776f7ec70d906
git rev-parse HEAD

# 先创建只有解释器的环境，用于校验/解包，下一步再安装项目依赖。
uv venv --python 3.12 .venv
bundle_dir="$HOME/Downloads/cooking-transfer"
```

最后输出的提交应与上面完整哈希一致。若目标目录已经存在，换一个新目录克隆，不覆盖旧工程。交接文档可能有后续文字更新；资产对应的仿真代码仍固定在上述提交。本说明的交接目录副本不受 Git checkout 影响。

## 3．校验并解压资产

```bash
.venv/bin/python tools/local_bundle.py verify "$bundle_dir/runtime-minimal.tar.gz"
.venv/bin/python tools/local_bundle.py restore "$bundle_dir/runtime-minimal.tar.gz" --root .
```

预期分别提示校验通过和恢复 **256 个文件**。恢复器会核对包及每个文件的 SHA-256，并解压到仓库的 `local/`；无需另外手动执行 tar。它拒绝覆盖已有文件，不要在旧资产目录上重复恢复。

包中没有需要复建的原机器绝对路径；不要建立 `/home/linux/…` 的兼容链接。使用本包时，在当前终端清除可能覆盖路径的旧配置：

```bash
unset ROBOTIC_UTILS COOKING_MCUT_LIBRARY COOKING_GLOVE_SOURCE
```

## 4．安装锁定的基础依赖

```bash
uv sync --locked --python 3.12
.venv/bin/python --version
.venv/bin/python -c 'import mujoco, numpy; print("MuJoCo", mujoco.__version__, "NumPy", numpy.__version__)'
```

预期 Python 3.12、MuJoCo 3.10.0，NumPy 按 `uv.lock` 安装。运行已有网络不需要 PyTorch，也不需要 Isaac Sim、Blender 或任何硬件 SDK。

## 5．先检查模型和原生库

```bash
OPENBLAS_NUM_THREADS=1 .venv/bin/python - <<'PY'
from cooking.assets import ROOT, VENDOR
from cooking.robot import Robot
from cooking.cutting.setup750 import scene750
from cooking.scene import compile_scene
from cooking.cutting.geometry import MCut
from cooking.glove_visuals import SOURCE
print("模型目录:", ROOT)
print("厂商库目录:", VENDOR)
print("默认模型执行器数:", Robot().m.nu)
for variant in ("legacy", "urdf"):
    print(variant, "执行器数:", compile_scene(scene750(.052, hand_model=variant)).nu)
print("MCUT:", MCut().path)
print("黑色手套:", SOURCE)
PY
```

预期执行器数为 **27、54、54**，所有资源路径都位于新仓库的 `local/`。若模型缺失或 MCUT 无法加载，先处理下面的常见问题，再运行长仿真。

## 6．运行一条已通过的九刀仿真

这条使用 URDF 模型、关节摩擦增加 0.001 N·m、种子 53006。它是通过样本，不代表所有误差条件都通过。

```bash
run_dir="local/outputs/handoff-43-$(date +%Y%m%d-%H%M%S)"
OPENBLAS_NUM_THREADS=1 .venv/bin/python -m cooking.proprio_calibrated43 full "$run_dir" --variant urdf --case friction_1mNm --seed 53006

.venv/bin/python - "$run_dir/report.json" <<'PY'
import json, sys
from pathlib import Path
r = json.loads(Path(sys.argv[1]).read_text())
for key in ("cuts", "regrasps", "duration_s", "controller_finished", "success", "reason"):
    print(key, "=", r[key])
failed = [k for k, passed in r["checks"].items() if not passed]
print("未通过项:", failed)
if r["cuts"] != 9 or r["regrasps"] != 3 or not r["success"]:
    raise SystemExit("本次未通过；保留报告排查，不要只看进程退出码。")
PY
```

本机异目录复算预期：`cuts=9`、`regrasps=3`、`controller_finished=true`、`success=true`，仿真时间约 **22.88 秒**。这个时间不是程序墙钟耗时。跨 CPU/库版本可能有数值差异；进程正常退出也不等于任务成功，以本次 `report.json` 为准。

## 7．可选：生成自己的黑色手套三视角视频

在步骤 6 成功后执行，继续使用同一终端的 `run_dir`。以下安装的是显示/编码依赖，不会启动机器人硬件。

```bash
sudo apt-get install -y ffmpeg fonts-noto-cjk libegl-mesa0 libgl1-mesa-dri
skin_dir="${run_dir}-skin"
video_dir="${run_dir}-video"
.venv/bin/python -m cooking.glove_visuals "$run_dir" "$skin_dir"
MUJOCO_GL=egl LP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=1 .venv/bin/python -m cooking.proprio_three_view "$run_dir" "$skin_dir/display_skinned.xml" "$video_dir" --label '43版异机复算'
```

输出为 `$video_dir/three_view.mp4`，先原速，再附首次倒手 0.25× 慢放。软件渲染可能需要数分钟。无桌面的服务器可以把 MP4 复制回个人电脑播放；有桌面时使用 `ffplay -an "$video_dir/three_view.mp4"`。

## 8．可选：直接观看附带视频

将视频包和校验文件放进 `bundle_dir` 后执行：

```bash
.venv/bin/python tools/local_bundle.py verify "$bundle_dir/videos-optional.tar.gz"
.venv/bin/python tools/local_bundle.py restore "$bundle_dir/videos-optional.tar.gz" --root .
```

| 仓库内视频路径 | 含义 |
|---|---|
| `local/outputs/proprio43-video/urdf-friction/three_view.mp4` | 43 号通过样本，九刀三次倒手，全部检查通过 |
| `local/outputs/proprio43-video/legacy-combined/three_view.mp4` | 原模型组合 A：完成九刀，但护指器真实接触占比不达标 |
| `local/outputs/food_physics_v4/tapered/nominal/films/tofu_guard_v4.mp4` | 独立的豆腐三连切与交替换指实验 |

两段 43 号视频的误差条件不同，不能当作同条件对照。视频包仅带 MP4、小型报告和对比图，不带这些历史仿真的完整轨迹；报告位于 `local/migration-reports/`。

## 9．可选：运行食材 V4 豆腐三连切

这是另一条研究路线，**会读取仿真接触力**，不要与 43 号无真实力输入的土豆任务混为一谈。

```bash
uv pip install --python .venv/bin/python --no-deps --target local/learning/food_v2_deps -r requirements-food.txt
tofu_dir="local/outputs/handoff-tofu4-$(date +%Y%m%d-%H%M%S)"
PYTHONPATH=local/learning/food_v2_deps OPENBLAS_NUM_THREADS=1 .venv/bin/python -m cooking.food_v4 --output "$tofu_dir"
.venv/bin/python - "$tofu_dir/report.json" <<'PY'
import json, sys
from pathlib import Path
r = json.loads(Path(sys.argv[1]).read_text())
print("切刀数:", len(r["events"]), "通过:", r["passed"])
print("检查:", r["checks"])
assert len(r["events"]) == 3 and r["passed"]
PY

# 已装步骤 7 的显示依赖后，可导出豆腐视频。
PYTHONPATH=local/learning/food_v2_deps MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 .venv/bin/python -m cooking.food_v4.film --root "$tofu_dir"
```

额外依赖为本机使用的 SciPy 1.18.1、Shapely 2.2.0、Pillow 12.2.0。目标平台无相应 wheel 时需要另选可安装环境并重新验收，不要无说明地替换版本。训练网络另需 PyTorch；原 112 段训练集不在小包内。

## 常见问题与处理

| 问题 | 处理 |
|---|---|
| `hashlib` 没有 `file_digest` | 用步骤 2 创建的 `.venv/bin/python`，不要用 Ubuntu 自带的 Python 3.10 跑恢复器 |
| `uv: command not found` | 重新执行步骤 1 的 PATH 设置 |
| GitHub 无权限或不能连通 | 确认网络和仓库访问权限；可用已配置密钥的 SSH 地址克隆 |
| `SHA-256 mismatch` | 重新复制对应包和校验文件；不要跳过校验继续解压 |
| `Refusing to overwrite` / `FileExistsError` | 恢复时用新 checkout；运行仿真/渲染时换新输出目录，别覆盖原结果 |
| 模型指向原机或共享目录 | 清除步骤 3 的三个覆盖变量，确认资产已恢复到当前仓库 `local/` |
| `GLIBC`、`libstdc++`、架构不匹配或 MCUT 加载失败 | 按下一节重编 MCUT；不要复制原机器的整个虚拟环境 |
| `EGL` 初始化失败 | 先确认步骤 6 的无窗口仿真通过，再配置目标机的图形驱动/EGL；可暂用附带 MP4 查看结果 |
| `No module named scipy` | 按步骤 9 安装额外依赖，并带上其中的 PYTHONPATH |
| 测试显示 skipped | 基础包不含可选 PyTorch/食材依赖及历史 V4 的 `trial.npz`；跳过不等于这些项通过 |

### 重编 MCUT（需要时）

```bash
sudo apt-get install -y build-essential cmake
cmake -S local/vendor/mcut -B local/vendor/mcut/build-host -DCMAKE_BUILD_TYPE=Release -DMCUT_BUILD_AS_SHARED_LIB=ON -DMCUT_BUILD_TESTS=OFF -DMCUT_BUILD_TUTORIALS=OFF -DMCUT_BUILD_DOCUMENTATION=OFF -DMCUT_BUILD_WITH_COMPUTE_HELPER_THREADPOOL=OFF
cmake --build local/vendor/mcut/build-host --target mcut -j 2
export COOKING_MCUT_LIBRARY="$PWD/local/vendor/mcut/build-host/bin/libmcut.so"
.venv/bin/python -c 'from cooking.cutting.geometry import MCut; print(MCut().path)'
```

重新打开终端后，若还需此库，要重新设置 `COOKING_MCUT_LIBRARY`。非 Linux 的库名/图形配置另行处理，本单不把 Linux 二进制描述为通用跨平台包。

## 交接后的验收和算法状态

验收至少保留新机器的提交号、Python/MuJoCo/NumPy 版本及步骤 6 的完整报告。原机已验证资产恢复、两种 750 加载、九刀样本、黑色手套重建和 MCUT 源码重编；这些验证没有连接真实机器人。

算法本身仍是实验版本：43 号空载误报从 14.33% 降至 0.18%，但 58 次完整流程试验的严格通过数从 8 降至 3。单条九刀样本通过不代表整体更可靠，也不代表可直接部署真机。43 号只用真实力做训练标签与评估；运行观测依赖理想 500 Hz 反馈、已知执行器增益和固定误差标定。

完整研究记录随 Git 代码保存在 `docs/design/proprioceptive-calibration43.md`；迁移工具与范围在 `tutorials/migrate.md`。本说明已包含首次恢复需要的全部操作步骤，无需先翻历史实验文档。
