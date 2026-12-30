# 真机与遥操作 · 来源快照与增量迁移

当前基准为 [OMI V3](../../../../manifests/omi_v3.json)。[合并记录、视频和验收](../chronicles/omi-import-2026-12-29.md)覆盖真实安装矩阵、腕指同步、测试和海绵接触。接收端 ZStep 拆至 wrist_step.py，安装参数拆至 cooking/real/wuji_mount.py。后续同步时这两处也要一起比对。

历史基准为 [OMI V2](../../../../manifests/omi_v2.json)。[迁移记录和复验](../chronicles/omi-import-2026-12-28.md)包含未提交代码、分支、源包哈希、数据覆盖和限制。

## V2 的目录与边界

| 模块 | 去向与用途 |
|---|---|
| arm_distance、arm_workspace、arm_reach、distance_jog、wrist_level | cooking/real 下的离线寸动规划、工作空间筛查和调平分析 |
| wuji_jog、wuji_combo、wuji_cycle、xbox_step、xbox_hand_step | cooking/real 下的独立寸动、交替倒手和手柄协同。接收端位于 ros2/arm_delta_cmd |
| 复验 | tests/real 以模拟对象复核。cooking/sim2real/omi_v2.py 离线复算 B 臂参考点和指尖轨迹，不输出控制指令 |
| 两份小型输入 | local/baseline/omi_v2 下的 workspace_snapshot.json 与 walk_readonly.npz，随新版 teleop_v02 清单迁移 |
| 五份 J 记录 | local/research/recordings/omi_right 下的 pair-J 文件，和 A 记录分开解析，列入 omi_recordings.sha256 |

当前无刀倒手按食指、中指和无名指两组换位，每步腕移 2.5 mm、抬腕 1.625 mm，落下后换位指下探 2 mm 再回位。没有接触力闭环。实测起姿在规划阶段被拒绝，独立测试姿态可生成两步轨迹。尚未接管现有海绵或切菜控制器。

## V1 历史基准

本模块源自 `omi_proj`，首次上游快照标识为 `omi_v1`。2026-12-27 21:56:29 上海时间从 `/home/ubuntu/cooking_proj/omi_proj` 读取，分支 `feature/omi-unified-insertion-migration-20261217`，HEAD 为 `33273de68df40fbb74d9670477405e6e836d3181`。同学仍在开发，后续差异按文件内容判断。仅对比 Git 提交会漏掉 4 项已修改、13 项未跟踪文件及本机资源。

## 基准和索引

- [版本索引](../../../../manifests/omi_v1.json)适合随代码保存。包含源路径、分支、HEAD、Git 状态、字节数、可执行标记、源文件哈希和 212 项迁入目标及哈希。
- 本机 `local/archive/omi_versions/omi_v1/` 保存 [逐文件表](../../../../local/archive/omi_versions/omi_v1/files.tsv)、[源快照](../../../../local/archive/omi_versions/omi_v1/source.tar.gz)、[已跟踪文件补丁](../../../../local/archive/omi_versions/omi_v1/tracked.patch)、index.json 和 checksums.sha256。源包 SHA-256 为 `8d791ef9cdbc04dd18fa1f7d004dcfe7f11b536037748191b409562c4a1aa48e`。包含厂商依赖和现场数据，留在授权存储。可查阅的源码树为 `vendor/reference/omi/`。原机早期备份 `local/archive/omi_20261227/` 未随包迁入。
- 对应的切菜工程源码在 `local/transfer/dec27_2026/source.tar.gz`。两份 source.tar.gz 用途不同，前者用于查看上游原文，后者保留本项目适配。跨机器继续增量迁移时另备份快照目录和对应源码。只跑仿真不需要源快照。

## 源目录和去向

数量为快照内普通文件数。完整文件名见逐文件表，目标为空表示仅存档。

| 同学的目录 | 数量 | 内容和本次去向 |
|---|---:|---|
| 根目录文件、.github、PROMPTS | 8 | README、上下文、项目配置、Git 配置、工作流和提示词，保留参考 |
| src/omi_hil_rl | 291 | real 内的手柄、控制坐标、接收预检等迁入 cooking/real。其余包含 training 74、a_insertion 53、hil 52、sim 29、stereo_experiment 19、keypoints 9、policies 5、hardware 4，保留原树 |
| scripts | 125 | 右手、腕指、Xbox 脚本已适配。原策略、采集、训练、标定、可视化入口留作参考 |
| ros2 | 66 | arm_delta_cmd 11 项、live_feedback_interfaces/marvin_msgs 3 项迁入 ros2。omi_sensors 28、marker_detect 21、omi_action_msgs 3 仅归档 |
| tests | 136 | 三份未跟踪测试及相关控制和保护测试迁入 tests/real，另加迁移测试 |
| docs、tutorials | 350 | 原项目设计、历史、运行和迁机说明 |
| attention_insertion | 91 | 插接策略及相关实验，保留参考 |
| configs、manifests、requirements、third_party | 14 | 任务配置、清单、依赖说明、第三方声明 |
| output、tmp | 5 | 原项目 PDF 和中间文件 |
| local/vendor、local/wuji-lib | 117 | 天机 SDK 99 项、无极 SDK 18 项，按版本分开，构建日志只归档 |
| local 根目录 JSON | 17 | 11 份 A 方案联动、4 份单手悬空、基准姿态、离线对照各 1 份 |
| external/parent | 1 | 仓库上一级的 zero_tool_params.py，含双臂工具参数清零功能，仅留档 |
| external/hand | 39 | 另一个工程提供的手模、网格、许可和来源。迁入本项目 37 项，另两份 ROS 变体只归档 |

未复制 Git 数据库、虚拟环境、ROS 构建安装树、缓存和中间目标文件。快照选择 Git 已跟踪与未忽略的新文件、local 下除构建缓存外的文件、上一级 Python 脚本及外部手模右侧相关文件。若同学另设被忽略的目录或外部依赖，需审查选择范围。

## 17 项未提交文件

| 源文件 | 状态 | 当前目标 |
|---|---|---|
| ros2/arm_delta_cmd/arm_delta_cmd/{delta_ctrl_node,sdk04}.py | 修改 2 | ros2 下同路径 |
| scripts/gamepad_test.py | 修改 1 | cooking/real/gamepad.py |
| src/omi_hil_rl/real/receiver_preflight.py | 修改 1 | cooking/real/receiver_preflight.py |
| scripts/{wuji_right,wuji_air,wuji_pair,wuji_kd,wuji_compare,wuji_shift_review}.py 和 wuji_compare.html | 新增 7 | cooking/real/ 对应同名文件 |
| scripts/{wuji_pair,xbox0408}.sh | 新增 2 | tools/real/ |
| src/omi_hil_rl/real/xbox_frames.py | 新增 1 | cooking/real/xbox_frames.py |
| tests/test_{wuji_pair,wuji_right,xbox_frames}.py | 新增 3 | tests/real/ |

## 下次迁移

1. 在切菜项目根执行 `python3 tools/omi_snapshot.py diff omi_v3`。只读输出当前 HEAD、前后 Git 状态及逐文件差异。可用 `--source` 和 `--hand` 指定移动后的仓库和外部手模根目录。缺资源时先确认挂载，不能据此删除本地文件。
2. 查看 added、modified、deleted。unchanged 且 local_changed 为真表示只有我们改过。adapted 表示上次迁入时两边内容已经不同。源端变化且任一标记为真时，取上次源包、最新源文件和我们当前文件逐项合并，保留本地路径、默认离线保护、版本选择与测试。新增文件需要审查目标，删除不自动同步。
3. 在同学暂停改动时另存待审副本，例如 `python3 tools/omi_snapshot.py capture omi_v4_review`。工具检查两次源状态，变化时停止，同名目录拒绝覆盖。保留旧基准。无需切分支、提交或清理同学的工作树。
4. 适配完成后复核同学的文件仍与待审版本一致，按[离线教程](../../../../tutorials/omi_offline.md)回归并更新资产清单。再执行 `python3 tools/omi_snapshot.py capture omi_v4`，将新目录的 index.json 同步到 `manifests/omi_v4.json`，保存配套切菜源码、测试结果并追加编年记录。下一轮从 `diff omi_v4` 开始。若上游已继续变动，只登记实际合并的版本。

[首次迁移记录](../chronicles/omi-import-2026-12-27.md) · [只读对照工具](../../../../tools/omi_snapshot.py)
