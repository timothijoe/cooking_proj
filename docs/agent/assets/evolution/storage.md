# 共享运行时与本地数据分层

[双机资产标记](../chronicles/2027-01-01-asset-mark.md)将三层 ID 一起记录。每次交换前先比对双方清单，共同基点要由两边实测确认。[双向差异与冲突](../../../../tutorials/asset_updates.md#两台电脑轮流修改时)

2026-12-31 [食材样本库](../../../../manifests/produce/README.md)新增橘子与土豆 GLB，core 358 项，版本前缀 `5a297a30a698`。下方保留旧版数据。

**原机数据盘**　`/data/home_local/` 按项目分目录，烹饪资料在 `chop_wok_cooking_proj/`。工作区 15 个历史帧目录仍依赖数据盘。[路径与恢复核对](../chronicles/2026-12-28-home-local.md)

[12 月 28 日分层备份与空目录复验](../chronicles/essential-backup-2026-12-28.md)包含恢复位置、Git 基点、增量来源及护具所需的额外数据。

加入果蔬样本前，core 为 356 项、ID 前缀 `97158291031c`，extended 为 622 项、ID 前缀 `9b42f85fef30`。teleop 仍为 `7520192788ea`。下方保留初版值，详见[海绵](../../simulation/chronicles/2026-12-28-sponge.md)及[泡沫托增量](../chronicles/2026-12-28-foam-trays.md)。

## 包装泡沫托 V1

矩形分格托用 `foam_grid`，圆槽托用 `foam_round_slots`。以名称替换下列路径中的 `<name>`。原点在底面外包矩形中心。

- `local/essential/core/meshes/<name>_v1/<name>.glb` 含颜色和法线贴图，单位米，Y 向上。
- 同目录 `<name>_m.ply` 单位米，Z 向上。
- `local/essential/extended/meshes/<name>_v1/<name>_mm.stl` 单位毫米，Z 向上。导入以米为单位的 MuJoCo 时每轴缩放 0.001。扩展目录还链接到核心层的两种格式。

模型仅含静态几何。原包假设标记黑框边长为 65 mm，实际尺寸待复核。不能直接套用桌面 AprilTag 的 100 mm，也不能将单个凹槽网格的凸包当作槽内接触面。

## 按层管理资产版本

| 分层 | local/essential 下的实体文件 | vendor/essential 下的实体文件 | 初始版本前缀 |
|---|---|---|---|
| core | 315 项。仿真用机器人、手、网格、标定 | 32 项。MCUT 源码、许可和 Linux 动态库 | `6780cb7ae287` |
| extended | 616 项。编辑格式、备菜台、其他型号和附加资料 | 无 | `18be23a374ad` |
| teleop | 37 项。独立右手模型、安装件及许可 | 116 项。天机、Wuji SDK 和补丁 | `7520192788ea` |

文件写到对应分层下，例如 `local/essential/core/robots/`。顶层 robots 和 hands 是旧 XML 的相对链接。extended 里还会按相对路径补上指向核心文件的链接，便于 USD、URDF 或 MJCF 找到配套网格。链接不参与版本计算。分层前平铺目录曾归档在 `local/archive/flat_*/`。清理后按[恢复说明](#本机副本与恢复)按需展开。

[版本工具](../../../../tools/asset_versions.py)将每层的相对路径、SHA-256、字节数与可执行标记按固定格式排序，再对包含格式版本、层名与清单的 JSON 计算 SHA-256。Git HEAD 和工作树是否有改动作为来源信息记录，不参与 ID 计算。初始清单随源码保存，后续清单位于 `local/transfer/asset_versions/`。已接收的增量包也保存基准与目标清单。版本 ID 标识文件集合，不代表机械接口或控制参数已经验证。

[增量更新](../../../../tutorials/asset_updates.md)只传另一端缺少的内容。接收端检查整层基准、目标文件与内容哈希，先暂存，再把待替换或移除的旧文件移到 `local/archive/asset_updates/`。安装后复核目标版本。各层独立更新，跨层引用有变化时需配套验收。冻结基线、录制和研究样本单独管理。见[验证记录](../chronicles/2026-12-28-layers.md)。

## 当前精简迁移

[Version 02 资产选择与 TJ 增量](migration.md)列出每包的用途、大小及来源。按[分包清单](../../../../manifests/README.md)迁移。两个主包可独立恢复，扩展模型与研究样本按需叠加在仿真包上。真机包包含设备 SDK 和现场记录，研究包包含五相机图像，仅在获授权的设备上使用。见[独立恢复记录](../chronicles/2026-12-28-bundles.md)。

核心目录允许增加其他设备的资源，打包只选已审核文件。见[迁移教程](../../../../tutorials/migrate.md)、[分层沿革](../chronicles/resource-layout-2026-12-27.md)及[长期要求](../../../../PROMPTS/resource_layout.md)。

| 位置 | 保留范围 | 默认迁移 |
|---|---|---|
| `vendor/essential/` | MCUT 源码、动态库、许可证。厂商 SDK 和补丁按版本登记 | 按清单 |
| `local/essential/` | robots 下保留 750 整套装配的相对引用，含刀具、护指器和配套手。hands 放独立手模与手套，meshes 放食材网格，calibration 放标定原件 | 按清单 |
| `local/baseline/` | cutting_v43 含推理输入和 replay 轨迹，food_v4 含配置与报告，real2sim_v7 含静态 MJCF、网格和拟合参数，wuji_right_v1 保存离线右手姿态 | 按清单 |
| `local/research/` | checkpoints、datasets、recordings、experiments。实拍原件须另外备份 | 按需 |
| `local/media/` | videos、images、reports。实验内可保留指向成片的相对链接 | 录像另包 |
| `local/runtime/`、`local/cache/` | 可重装依赖和可重建缓存 | 否 |
| `local/transfer/`、`local/archive/`、`vendor/reference/`、`vendor/archive/` | 交接包、旧版和第三方参考资料 | 否 |

旧记录中的 `local/outputs/` 通常对应 `local/research/experiments/`。例外包括运行权重、网格、采集和展示视频。按当前清单和[路径解析](../../interfaces/local-resources.md)查找。

## Version 02 本机目录

[恢复记录](../chronicles/2026-12-28-restore.md)列出本次检查和仍需原机提供的内容。使用 `local/transfer/dec27_2026/` 中的完整交接包可重建参考版本。下表中只有明确列入清单的文件随 Version 02 分包迁移。保留 `old_local/` 作为原目录快照，运行代码不依赖它。旧目录和新目录均在 Git 忽略范围内。

| 原 local 子目录 | 现在的位置 |
|---|---|
| assets | `local/essential/core/robots/` 与 `local/essential/extended/robots/` 下的模型树及 `local/essential/core/hands/wuji-description/`。750 套件内的手、刀、护具继续使用原相对位置 |
| versions | 四手运行 GLB 在 `local/essential/core/hands/wuji_four_hands/`，展示工程在 `local/essential/extended/hands/wuji_four_hands/`，备菜台在 `local/essential/extended/environments/`，压缩原件在 `local/archive/previous/versions/` |
| inputs、data | `local/research/datasets/` 收纳手势参考与 V5 原始数据，`local/research/recordings/` 保存采集文件 |
| outputs | 实验保留在 `local/research/experiments/`。V5 运行网格在 `local/essential/core/meshes/mesh_assets_v5/`，完整展示目录在 `local/essential/extended/meshes/mesh_assets_v5/`，77 段参考在 `local/research/datasets/cutting_reference_v1/` |
| outputs 中的示范、权重和成片 | 分别存放在 `local/research/datasets/`、`local/research/checkpoints/` 和 `local/media/`。实验目录通过相对链接读取，固定基线单独保留实体副本 |
| vendor | 当前 MCUT 和按版本区分的 SDK 在 `vendor/essential/`。原 MCUT 源码、示例及脚本在 `vendor/reference/mcut_v1/`，旧构建在 `local/cache/mcut_v1/`，旧天机与 Wuji 工具在 `vendor/archive/legacy_v1/` |
| learning、transfer、portable | 本机依赖位于 `local/runtime/learning/`。过往交接包分别在 `local/archive/previous/transfer/` 和 `local/archive/previous/portable/` |

`local/archive/handoff/import_20261228.tsv` 登记每个原文件的 SHA-256、归类路径及实验兼容链接。15 处帧缓存仍指向数据盘。历史 XML 的工作副本采用相对引用，原件与路径对照分别保存在 `local/archive/original_xml/`、`local/archive/handoff/xml_20261228.tsv`。查看旧版实验须按版本解释日志中的主机路径。

## 运行路径

[assets.py](../../../../cooking/assets.py) 分别解析模型根和厂商根。两个 Python 环境独立，Isaac 启动脚本通过 `PYTHONEXE` 选 SDK 对应的解释器。Blender 用于历史展示。完整顺序见[资源接口](../../interfaces/local-resources.md)。

## 参考机安装目录

新机项目根为 `~/chop_wok_ws/cooking_proj/`，下表未以 `~/` 开头的路径均相对项目根。两个解释器在目标机重建，均不随 Git 或交接包分发。

| 用途 | 位置和版本 |
|---|---|
| MuJoCo | `.venv/bin/python`，Python 3.12.3、MuJoCo 3.10.0、NumPy 2.5.5，使用 `uv.lock` |
| 食材扩展 | `local/runtime/learning/food_v2_deps/`，SciPy 1.18.1、Shapely 2.2.0、Pillow 12.2.0 |
| 资源与原生库 | `local/essential/core/robots/`、`vendor/essential/core/mcut/build/bin/libmcut.so`，手部原件在 `local/essential/core/hands/`，运行权重在 `local/baseline/cutting_v43/` |
| 本地工具 | `local/runtime/bin/uv`、`local/runtime/bin/ffmpeg`，后者链接至 `local/runtime/video_deps/` 下的编码器 |
| Isaac Sim | `~/simulators/isaac-sim-5.1.0/`，桌面入口 `isaac-sim.sh`，脚本入口 `python.sh` |
| Isaac 项目环境 | `.venv-isaac/bin/python`，由 SDK 的 `kit/python/bin/python3` 创建，Python 3.11.13 |
| 交接与结果 | 原始包留在 `local/archive/previous/transfer/`，清单在 `local/archive/handoff/`，新结果在 `local/research/experiments/` |

Version 02 沿用当前主机的两个虚拟环境，uv 与 FFmpeg 链接到本机工具。上表所述安装版本以参考机为准。在项目根执行 `source local/activate.sh` 可加载本机 MuJoCo 环境、食材依赖和 CPU 版 PyTorch，设置单线程 OpenBLAS，清除旧资产覆盖变量。此脚本仅存于本机。Isaac 请从干净的 Bash 运行 `bash cooking/fastcut/launch.sh benchmark --help`，避免把 Python 3.12 的食材依赖加入 SDK 的 Python 3.11 搜索路径。自定义安装位置使用 `ISAAC_CUTTING_RUNTIME`。

## 验收与缺口

[新机安装记录](../chronicles/2026-12-27-new-host.md)列出重建命令和包位置。[两套仿真](../../../verification.md#新机双仿真复验)已无界面运行。精简包不含 `runs` 链接、数据盘帧缓存和本机旧目录，历史结果按[恢复教程](../../../../tutorials/restore.md)另行处理。

## 形成过程

- [原分支从最小文件集重新开始](../chronicles/2026-12-23-restart.md)
- [本地化、数据盘与运行时共享](../chronicles/2026-12-24-storage.md)

[返回当前摘要](../current.md)

## 五相机标定

仓库根目录下的 `local/essential/core/calibration/cameras/calib_261225/` 保存 Cam1–Cam5 的原包、十份原始 TXT、原件校验清单 `SHA256SUMS`、完整参数表 `README.md` 和机器可读的 `parameters.json`。这些文件已列入运行包，跨设备使用前重新核对。见[归档记录](../chronicles/2026-12-27-cameras.md)。

JSON 按 `cameras.Cam1` 至 `cameras.Cam5` 取值。每台相机的 `intrinsics` 保留原字段名，`R` 按行排列，`t` 依次为 t1、t2、t3。Cam1、Cam2 提供 k1–k4，Cam3–Cam5 提供 k1、k2、p1、p2、k3。不要按统一畸变模型解释两组系数。参考系、变换方向、平移单位、原图尺寸及畸变模型均留空，使用前需核实。

## 本机副本与恢复

[两轮清理](../chronicles/2027-01-01-cleanup.md)之后，以交接压缩包、资产实体和选定实验结果为准。临时解压目录用于校验与恢复。新实验归档前核对引用与内容，再决定是否保留中间帧。实验视频是有损编码，精确重绘要用原始轨迹、场景和脚本。

- 原始分析包在本机只展开日常复算要读的内容。若需要就地运行包内 produce_review.py 的全包校验，先执行 `python3 local/transfer/cleanup_20270101/restore.py analysis`。异机可按 [Real2Sim 交接单](../../../real2sim-handoff.md)从完整 ZIP 解压到新目录。
- 在原路径复查历史平铺模型用恢复组 flat。查看其他组用 `python3 local/transfer/cleanup_20270101/restore.py list`。工具和成员映射仅保存在这台机器的 [cleanup_20270101](../../../../local/transfer/cleanup_20270101/) 下。它们不包含待还原的文件实体。
- version_02 和 version_02_layers 的 research_v02.tar.gz 在本机共享硬链接。把包视为只读件。若要更新某一版，单独生成新包并重命名，避免原地写入另一版也在使用的文件。
- [两机互传](../../../../tutorials/asset_updates.md#两台电脑轮流修改时)只以双方核对过的集合为共同基点。本机打包清理与三层内容版本彼此独立。回放另按[补充清单](../../../../manifests/asset_sets/potato_force_b_20270101.sha256)检查。
