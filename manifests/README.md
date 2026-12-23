# 资源清单与本机恢复

[20 号保存点、工件哈希与测量摘要](checkpoint.json) · [01–20 视频来源与校验值](videos.json)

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

将下列目录复制到 `local/assets/m6lite750/` 下。保留子树的相对路径和许可证。只在空目标中恢复，已存在的版本先逐项核对。

| 来源 | 目标 |
|---|---|
| `../robotic_utils/models/arms/marvin_m6lite/750/hand_interface` | `arms/`，含左右侧 `mjcf/arm.xml` 和 meshes |
| `../robotic_utils/models/hands/wuji_hand_2_2/2026.12.21/wuji_hand2_2_description` | `wuji_hand2_2_description/`，含 `urdf/left_with_glove.urdf`、同名 MJCF 和 meshes |
| `local/vendor/wuji-technology/wuji-description/hand/body` | `wuji1/`，加载 `mjcf/right.xml` |
| `../robotic_utils/models/tools/kitchen/v1/cleaver` | `cleaver/`，含 cleaver.glb 与 cleaver_mm.stl |
| `../robotic_utils/models/tools/kitchen/v1/finger_guard` | `finger_guard/`，含 finger_guard_mm.stl |

首次从原件恢复又要直接回放时，还需从快照复制 `cleaver/mjcf/` 下两张贴图及七份 OBJ。也可以先跑一轮新的 750 仿真生成。`ROBOTIC_UTILS` 会同时改变模型和 MCUT 查找根，详见[解析顺序](../docs/agent/interfaces/local-resources.md)。

## 来源核查

- 数据盘中转区的 `transfer.sha256.json` 记录最初 289 个文件。`mesh_assets.zip` 另行接收，SHA-256 为 `aab8dc63c27cf9f49ba5053841fe523c70bafde534a1acccfefe29f1e32ead5d`。
- 共享库 `models/sources.json` 核对机械臂和手，`models/tools/kitchen/v1/sources.json` 核对厨具。数据盘早期快照不含后来新增的 750 和厨具。
- MCUT 按提交 `047d75ffe6e33ede572cb25217047a4756188401` 构建，保留 LICENSE.txt、COPYING 和 COPYING.LESSER。Wuji 2.2 留存 MIT 许可。未确认分发权的厂商数据不加入 Git。

[环境搭建](../tutorials/environment_setup.md) · [快照恢复](../tutorials/restore.md) · [数据格式](../docs/agent/interfaces/data-formats.md)
