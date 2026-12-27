# 本地资源解析与恢复边界

[assets.py](../../../cooking/assets.py) 从模块所在位置求项目根，不依赖 shell 当前目录。资源环境变量在模块导入时读取，修改后请启动新进程。

| 名称 | 实际顺序 |
|---|---|
| `ROOT` | `ROBOTIC_UTILS` 指向的统一根，否则存在的 `local/assets/`，最后 `../robotic_utils/` |
| `VENDOR` | 同一覆盖变量，否则存在的 `local/vendor/`，最后 `../robotic_utils/` |
| MCUT 库 | 构造参数 library → `COOKING_MCUT_LIBRARY` → `VENDOR/mcut/build/bin/libmcut.so` |
| 输出 | 入口的 `--output`，否则 `local/outputs/` 下的新目录。`runs` 是本机兼容链接 |
| 黑色手套原件 | `COOKING_GLOVE_SOURCE` → `ROOT/wuji_four_hands/`（存在时）→ 项目旁 `prep_station_v1/isaac_sim/wuji_four_hands/` |
| Isaac | `ISAAC_CUTTING_RUNTIME` → `~/simulators/isaac-sim-5.1.0` → 旧系统安装 `/data/isaac-sim-5.1.0`。显式给出的路径错误时不回退 |

回退按整个目录判断。空目录会屏蔽共享库。统一覆盖目录必须直接包含所需的 `MarvinCCS`、`wuji-description`、`m6lite750` 或 `mcut` 子树。共享库 `models/` 是按型号分类的候选区，不具备与 `m6lite750/` 相同的布局。仅想切换几何库可单独指定 MCUT。旧工程用的 `COOKING_LOCAL_ROOT` 在本项目三个模块中不参与解析。

本机 `/data/home_local/chop_wok_cooking_proj/` 下有 `transfer_from_outside/` 原件和 `local/` 快照。项目的 `local/outputs/*/…/frames` 或 `native_frames` 有 15 处指向数据盘快照的链接。模型、输入、动态库实体和 MP4 可直接从项目读取。`libmcut.so` 的标准库名链接指向同目录的实际库。迁移到其他主机可独立还原模型和结果，按需恢复帧目录。

[资源清单](../../../manifests/README.md) · [恢复步骤](../../../tutorials/restore.md)

当前迁移优先使用[精简恢复教程](../../../tutorials/migrate.md)。小包不携带外部帧链接、旧生成 XML 或大型蒙皮缓存；在新机器重新计算和绑定手套，可避免原机器绝对路径依赖。
