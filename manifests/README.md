# 资源清单与本机恢复

[2027-01-01 本机三层标记](asset_sets/20270101_5fcf39ab3706bf5b.json) · [B 方案居中回放额外依赖](asset_sets/potato_force_b_20270101.sha256) · [双机互传前比对](../tutorials/asset_updates.md#两台电脑轮流修改时)

[实物食材样本库](produce/README.md)按批次、种类和样本编号保存独立 GLB，支持后续追加。

[包装泡沫托 V1](../docs/agent/assets/chronicles/2026-12-28-foam-trays.md)新增 4 个核心 GLB、PLY 和 2 个扩展 STL。未修改海绵动力学模型。

海绵 V1 的[原包摘要与仿真参考值](sponge_v1.json)供回归使用。[实测记录表头](sponge_measurements.csv)与[操作说明](../tutorials/sponge.md)用于后续实测。核心层增加 5 项、扩展层增加 4 项，固定仿真包另收 6 项基线，研究包增加 12 项。旧机器可单独恢复 `sponge_data_v1` 补齐这 18 项。

[三层版本清单](../tutorials/asset_updates.md)位于 `manifests/asset_versions/`，文件名为内容 ID。后续快照保存在本机，分层初版的固定包仍按下表选择。SDK 和现场记录只允许在授权设备间传递。

## Version 02 分包

默认按用途选择。包名传给 `tools/local_bundle.py build` 的 `--kind`。四个清单的目标路径互不重叠，详见[恢复教程](../tutorials/migrate.md)。

| 包名 | 选取依据 |
|---|---|
| simulation_v02 | [运行清单](runtime.sha256)中除独立右手模型和右手基准姿态以外的 473 项 |
| teleop_v02 | 原运行清单的 `local/essential/teleop/hands/wuji_hand2_beta2/`、`local/baseline/wuji_right_v1/` 和 `local/baseline/omi_v2/`，另加 116 项 [SDK](omi_sdk.sha256) 与 20 份[现场记录](omi_recordings.sha256) |
| models_v02 | [扩展模型清单](models_v02.sha256)，从旧机补回的机器人、四手、备菜台、V5 网格与配套资料，排除链接 |
| research_v02 | [研究样本清单](research_v02.sha256)，按复验所需选择的轨迹、训练数据、V5/V6 模型及五相机参考图 |

## 历史备份

原始平铺备份用 `local/transfer/dec27_2026/assets.sha256` 在旧目录结构中检验。旧工作区的逐文件映射和摘要保存在 `local/archive/handoff/import_20261228.tsv`，改写过的场景另见 `xml_20261228.tsv`。参阅[分层说明](../docs/agent/assets/evolution/storage.md)。

[真机与遥操作 V2](omi_v2.json) 和 [V1](omi_v1.json)登记上游与迁入目标哈希。[SDK](omi_sdk.sha256)与[现场记录](omi_recordings.sha256)单列，不随默认运行包迁移。见[快照说明](../docs/agent/assets/evolution/omi-migration.md)。

[runtime.sha256](runtime.sha256) 含原 496 项、海绵新增的 11 项、包装泡沫托新增的 4 项和 OMI V2 的 2 项。按[换机步骤](../tutorials/migrate.md)执行。下方历史清单还含可选资产及旧来源。

[Isaac 左刀九刀保留版 SHA-256](wuji21-20261227-212426.sha256)覆盖本机源码快照、动作缓存、主要模型和输入、仿真记录及八段录像。见[目录与核验方法](../docs/agent/interfaces/local-resources.md#左刀九刀归档)。

[当前精简迁移包](../tutorials/migrate.md)按 XML/URDF 依赖收集运行网格，并带权重、标定和 MCUT。包内逐文件清单是实际交付范围，下面的全量历史资源清单不表示所有项目均在小包中。

[九种食材物理参数](food_physics_v1.json)由独立入口 `cooking.food` 读取。土豆使用原网格生成器，另八件读取 `local/essential/core/meshes/mesh_assets_v5/<名称>/<名称>_m.ply`。参见[物理模型和标定限制](../docs/agent/cutting/evolution/food-physics.md)。

[34 号刀具提速参数](tempo34.json)配合 33 号带压退腕和 31 号换指配置，使用原有网络。

[31 号左手配置](hand31.json)与 30 号时间参数同时使用，不修改厂商模型。

[30 号时间参数](tempo30.json)配合 28 号请求和 29 号调力权重使用。控制步为 10 ms，节拍与重叠时长还会受到 PPO 动作修正。

29 号双输出网络在 `local/baseline/cutting_v43/learned29/touch.json`，SHA-256 为 `442279ade3226be0ed3fc90cc49d91d9f2b90acd327db15aec992c3cc88eca32`。执行还需下方 28 号请求。

28 号的训练权重及种子请求在本机 `local/baseline/cutting_v43/learning28/sample.json`，SHA-256 为 `991d0437244149f1904c7c28c782f2cecc56fb416153b73d70d2affc3a206e4e`。权重、录像、可选 PyTorch 依赖均由 local 忽略规则覆盖。[训练与重建](../tutorials/cutting.md)。

[27 号提速参数](retime27.json)沿用 26 号空间控制参数，仅改变动作时长。

[26 号定节拍策略](cadence26.json)包含克隆参数、节拍及落指补偿，配套 750 模型，见[运行方法](../tutorials/cutting.md)。

[20 号保存点、工件哈希与测量摘要](checkpoint.json) · [01–35 视频来源与校验值](videos.json)

[resources.yaml](resources.yaml) 是声明式清单，不会自动下载或执行。`source` 是来源，`target` 默认相对仓库根，`~` 代表当前用户主目录。`required_for` 列出任务，空列表表示参考或历史用途。`probe` 是目标下的文件，`sha256` 验证对应文件，不能代替全树校验。`additional_checks` 补齐右臂、钢体、左手驱动、策略参考和 20 号展示文件。重编库的字节可能随工具链改变，需重跑功能检查。

| 任务 | 要准备的集合 |
|---|---|
| regrasp | M6-S、Beta 2 和项目环境 |
| slicing | regrasp 所需资源和 MCUT |
| mixed750 | 750 双臂、两只手、刀、护具、MCUT，无需 V1 策略 |
| replay20 | 20 号输出与 mixed750 的网格和外观缓存，读取已有轨迹不调用 MCUT。只播 MP4 可仅复制视频 |
| multicut | MuJoCo 批切需要 MCUT，不加载机器人 |
| fastcut | MCUT、共享 Isaac 和项目专用 SDK 环境 |

## 750 本地布局

将下列目录复制到 `local/essential/core/robots/m6lite750/` 下。保留子树的相对路径和许可证。只在空目标中恢复，已存在的版本先逐项核对。

| 来源 | 目标 |
|---|---|
| `../robotic_utils/models/arms/marvin_m6lite/750/hand_interface` | `arms/`，含左右侧 `mjcf/arm.xml` 和 meshes |
| `../robotic_utils/models/hands/wuji_hand_2_2/2026.12.21/wuji_hand2_2_description` | `wuji_hand2_2_description/`，含 `urdf/left_with_glove.urdf`、同名 MJCF 和 meshes |
| `vendor/archive/legacy_v1/wuji-technology/wuji-description/hand/body` | `wuji1/`，加载 `mjcf/right.xml` |
| `../robotic_utils/models/tools/kitchen/v1/cleaver` | `cleaver/`，含 cleaver.glb 与 cleaver_mm.stl |
| `../robotic_utils/models/tools/kitchen/v1/finger_guard` | `finger_guard/`，含 finger_guard_mm.stl |

首次从原件恢复又要直接回放时，还需从快照复制 `cleaver/mjcf/` 下两张贴图及七份 OBJ。也可以先跑一轮新的 750 仿真生成。`ROBOTIC_UTILS` 会同时改变模型和 MCUT 查找根，详见[解析顺序](../docs/agent/interfaces/local-resources.md)。

## 来源核查

- 数据盘中转区的 `transfer.sha256.json` 记录最初 289 个文件。`mesh_assets.zip` 另行接收，SHA-256 为 `aab8dc63c27cf9f49ba5053841fe523c70bafde534a1acccfefe29f1e32ead5d`。
- 共享库 `models/sources.json` 核对机械臂和手，`models/tools/kitchen/v1/sources.json` 核对厨具。数据盘早期快照不含后来新增的 750 和厨具。
- MCUT 按提交 `047d75ffe6e33ede572cb25217047a4756188401` 构建，保留 LICENSE.txt、COPYING 和 COPYING.LESSER。Wuji 2.2 留存 MIT 许可。未确认分发权的厂商数据不加入 Git。

[环境搭建](../tutorials/environment_setup.md) · [快照恢复](../tutorials/restore.md) · [数据格式](../docs/agent/interfaces/data-formats.md)
