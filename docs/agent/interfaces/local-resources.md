# 本地资源解析与恢复边界

## 左刀九刀归档

Version 02 本机重算目录为 `local/research/experiments/wuji21-symmetric/run-20261228-001101/`，录像在 `local/media/videos/wuji21-symmetric/run-20261228-001101/`。[换机](../../handoff.md)时从仿真包中的 `local/baseline/cutting_v43/replay/` 重建动作。研究包另提供原机 `motion.npz` 供比对，原始录像和完整旧日志不随包迁移。

原机保留版为 `local/research/experiments/wuji21-symmetric/run-20261227-212426/`，同级 `run-20261227-212426.log` 为 Isaac 日志。基线为 `chop_wok_version_01_branch_tj_ubuntu` 上的 `118cbcd13cdebe2f5633970da804e45bceb7bd52` 加本机新增脚本。仅检出该提交或还原先前迁移包不足以复现此版。

- `local/research/experiments/wuji21-symmetric/archive-20261227-212426/` 保存本次 `motion.npz` 与 `cooking/fastcut/` 下六个脚本的归档时副本。`sweep.py` 只用于历史对照。另机恢复时按相对路径补齐缺失脚本，保留缓存副本供比对。
- 还需[两只原生手、网格和手套](../cutting/evolution/mixed-hands.md#左刀右扶)，手套根目录可用 `COOKING_GLOVE_SOURCE` 指定，需含 `models/` 和 `docs/handedness.json`。两份 GLB 也各有副本与对应 URDF 同目录。运行包中的可迁移源轨迹位于 `local/baseline/cutting_v43/replay/`。原始实验在 `local/research/experiments/client-replay-118cbcd/mujoco/`，原全景对照源在相邻的 `video/`。
- 仅在持有原机完整实验目录时执行 `sha256sum -c manifests/wuji21-20261227-212426.sha256`，核对[快照、主要输入、报告、USD 与视频摘要](../../../manifests/wuji21-20261227-212426.sha256)。清单不含全部依赖网格、SDK 或逐帧图像。`local/` 内容只保存在本机，另机需单独传输。见[重跑入口](../fastcut/evolution/natural-tilt.md)和[八段录像](../replay/evolution/display.md#左刀三视角)。

## 通用资源解析

[assets.py](../../../cooking/assets.py) 从模块所在位置求项目根，不依赖 shell 当前目录。资源环境变量在模块导入时读取，修改后请启动新进程。

| 名称 | 实际顺序 |
|---|---|
| `ROOT` | `ROBOTIC_UTILS` 指向的统一根，否则存在的 `local/essential/core/robots/`，最后 `../robotic_utils/` |
| `HANDS` | 同一覆盖变量，否则存在的 `local/essential/core/hands/`，最后 `../robotic_utils/` |
| `CUTTING` | 固定推理输入与参考轨迹在 `local/baseline/cutting_v43/` |
| `VENDOR` | 同一覆盖变量，否则存在的 `vendor/essential/core/`，最后 `../robotic_utils/` |
| MCUT 库 | 构造参数 library → `COOKING_MCUT_LIBRARY` → `VENDOR/mcut/build/bin/libmcut.so` |
| 输出 | 入口的 `--output`，否则 `local/research/experiments/` 下的新目录。Version 02 本机的 `runs` 指向该目录，新克隆不依赖此链接 |
| 黑色手套原件 | `COOKING_GLOVE_SOURCE` → `HANDS/wuji_four_hands/`（存在时）→ 项目旁 `prep_station_v1/isaac_sim/wuji_four_hands/` |
| Isaac | `ISAAC_CUTTING_RUNTIME` → `~/simulators/isaac-sim-5.1.0` → 旧系统安装 `/data/isaac-sim-5.1.0`。显式给出的路径错误时不回退 |

回退按整个目录判断。空目录会屏蔽共享库。统一覆盖目录必须直接包含所需的 `MarvinCCS`、`wuji-description`、`m6lite750` 或 `mcut` 子树。共享库 `models/` 是按型号分类的候选区，不具备与 `m6lite750/` 相同的布局。仅想切换几何库可单独指定 MCUT。旧工程用的 `COOKING_LOCAL_ROOT` 在本项目三个模块中不参与解析。

[新机安装目录](../assets/evolution/storage.md)使用项目内资产与独立 Isaac 运行时。以下数据盘布局仅适用于原机。

`/data/home_local/` 是本机多项目资料区，现有 `chop_wok_cooking_proj/`、`dec_ws/` 和 `omi_projects/`。烹饪项目的 `chop_wok_cooking_proj/` 下有 `transfer_from_outside/` 原件和 `local/` 快照。项目的 `local/research/experiments/*/…/frames` 或 `native_frames` 有 15 处指向数据盘快照的链接。模型、输入、动态库实体和 MP4 可直接从项目读取。当前 MCUT 库为普通文件，旧构建的库名链接仅保留在缓存目录中。迁移到其他主机可独立还原模型和结果，按需恢复帧目录。正式备份中的链接仍依赖原机帧文件，详见[链接核对与恢复边界](../assets/chronicles/2026-12-28-home-local.md)。

[资源清单](../../../manifests/README.md) · [恢复步骤](../../../tutorials/restore.md)

当前迁移优先使用[精简恢复教程](../../../tutorials/migrate.md)。小包不携带外部帧链接、旧生成 XML 或大型蒙皮缓存；在新机器重新计算和绑定手套，可避免原机器绝对路径依赖。

## 土豆 B 调力、感知与两机互传

以[感知交接单](../../perception-handoff.md)选择当前五刀回放或无刀现场复核。检查三层时用[本机集合清单](../../../manifests/asset_sets/20270101_5fcf39ab3706bf5b.json)。居中五刀的额外输入可在仓库根执行 `sha256sum -c --quiet manifests/asset_sets/potato_force_b_20270101.sha256`。其余摆放、实测资料和衍生视频按项目相对路径另带。重做历史复验前先看[按需恢复](../assets/evolution/storage.md#本机副本与恢复)，避免把已收起的解压副本误判成新机缺少全部资产。
