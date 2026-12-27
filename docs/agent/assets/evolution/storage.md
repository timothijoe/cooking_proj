# 共享运行时与本地数据分层

## 当前精简迁移

换机以[逐文件清单](../../../../manifests/runtime.sha256)为准。核心目录允许增加其他设备的资源，打包只选已审核文件。见[迁移教程](../../../../tutorials/migrate.md)、[本次复验](../chronicles/resource-layout-2026-12-27.md)及[长期要求](../../../../PROMPTS/resource_layout.md)。

| 位置 | 保留范围 | 默认迁移 |
|---|---|---|
| `vendor/essential/` | MCUT 源码、动态库、许可证。厂商 SDK 和补丁按版本登记 | 按清单 |
| `local/essential/` | robots 下保留 750 整套装配的相对引用，含刀具、护指器和配套手。hands 放独立手模与手套，meshes 放食材网格，calibration 放标定原件 | 按清单 |
| `local/baseline/` | cutting_v43 含推理输入和 replay 轨迹，food_v4 含配置与报告，real2sim_v7 含静态 MJCF、网格和拟合参数 | 按清单 |
| `local/research/` | checkpoints、datasets、recordings、experiments。实拍原件须另外备份 | 按需 |
| `local/media/` | videos、images、reports。实验内可保留指向成片的相对链接 | 录像另包 |
| `local/runtime/`、`local/cache/` | 可重装依赖和可重建缓存 | 否 |
| `local/transfer/`、`local/archive/`、`vendor/reference/`、`vendor/archive/` | 交接包、旧版和第三方参考资料 | 否 |

旧记录中的 `local/outputs/` 通常对应 `local/research/experiments/`。例外包括运行权重、网格、采集和展示视频。按当前清单和[路径解析](../../interfaces/local-resources.md)查找。

## 运行路径

[assets.py](../../../../cooking/assets.py) 分别解析模型根和厂商根。两个 Python 环境独立，Isaac 启动脚本通过 `PYTHONEXE` 选 SDK 对应的解释器。Blender 用于历史展示。完整顺序见[资源接口](../../interfaces/local-resources.md)。

## 新机安装目录

新机项目根为 `~/chop_wok_ws/cooking_proj/`，下表未以 `~/` 开头的路径均相对项目根。两个解释器在目标机重建，均不随 Git 或交接包分发。

| 用途 | 位置和版本 |
|---|---|
| MuJoCo | `.venv/bin/python`，Python 3.12.3、MuJoCo 3.10.0、NumPy 2.5.5，使用 `uv.lock` |
| 食材扩展 | `local/runtime/learning/food_v2_deps/`，SciPy 1.18.1、Shapely 2.2.0、Pillow 12.2.0 |
| 资源与原生库 | `local/essential/robots/`、`vendor/essential/mcut/build/bin/libmcut.so`，手部原件在 `local/essential/hands/`，运行权重在 `local/baseline/cutting_v43/` |
| 本地工具 | `local/runtime/bin/uv`、`local/runtime/bin/ffmpeg`，后者链接至 `local/runtime/video_deps/` 下的编码器 |
| Isaac Sim | `~/simulators/isaac-sim-5.1.0/`，桌面入口 `isaac-sim.sh`，脚本入口 `python.sh` |
| Isaac 项目环境 | `.venv-isaac/bin/python`，由 SDK 的 `kit/python/bin/python3` 创建，Python 3.11.13 |
| 交接与结果 | 原始包留在 `local/archive/previous/transfer/`，清单在 `local/archive/handoff/`，新结果在 `local/research/experiments/` |

在项目根执行 `source local/activate.sh` 可加载本机 MuJoCo 环境、工具和食材依赖，设置单线程 OpenBLAS，清除旧资产覆盖变量。此脚本仅存于本机。Isaac 请从干净的 Bash 运行 `bash cooking/fastcut/launch.sh benchmark --help`，避免把 Python 3.12 的食材依赖加入 SDK 的 Python 3.11 搜索路径。自定义安装位置使用 `ISAAC_CUTTING_RUNTIME`。

## 验收与缺口

[新机安装记录](../chronicles/2026-12-27-new-host.md)列出重建命令和包位置。[两套仿真](../../../verification.md#新机双仿真复验)已无界面运行。原机的 `runs` 链接、数据盘帧缓存和快照未随包迁入，历史结果按[恢复教程](../../../../tutorials/restore.md)另行处理。

## 形成过程

- [原分支从最小文件集重新开始](../chronicles/2026-12-23-restart.md)
- [本地化、数据盘与运行时共享](../chronicles/2026-12-24-storage.md)

[返回当前摘要](../current.md)

## 五相机标定

仓库根目录下的 `local/essential/calibration/cameras/calib_261225/` 保存 Cam1–Cam5 的原包、十份原始 TXT、原件校验清单 `SHA256SUMS`、完整参数表 `README.md` 和机器可读的 `parameters.json`。这些文件已列入运行包，跨设备使用前重新核对。见[归档记录](../chronicles/2026-12-27-cameras.md)。

JSON 按 `cameras.Cam1` 至 `cameras.Cam5` 取值。每台相机的 `intrinsics` 保留原字段名，`R` 按行排列，`t` 依次为 t1、t2、t3。Cam1、Cam2 提供 k1–k4，Cam3–Cam5 提供 k1、k2、p1、p2、k3。不要按统一畸变模型解释两组系数。参考系、变换方向、平移单位、原图尺寸及畸变模型均留空，使用前需核实。
