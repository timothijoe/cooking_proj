# 项目资源分层与迁移要求

在本项目开发、迁入其他工程或交接机器时，先读 [资源规范](../docs/agent/assets/evolution/storage.md)、[迁移教程](../tutorials/migrate.md) 和 [当前分包清单](../manifests/README.md)。

1. 新建项目目录和文件用小写英文字母开头，优先使用下划线。版本、日期、种子放在语义名称之后，如 `cutting_v43`、`session_20261227`、`seed_53006`。保留厂商原件、历史档案、上游命名和程序约定的帧序号。
2. 保留 `essential` 层。第三方 SDK、原生库、补丁分版本放入 `vendor/essential/`，示例和旧版分别进 `vendor/reference/`、`vendor/archive/`。机器人、手、工具、网格、材质、环境、标定分别归到 `local/essential/` 下。保留模型包内相对引用及许可证，登记来源、版本、适用设备、修改和校验值。
3. 仅将复现选定结果所必需的权重、配置、轨迹与指标提升到 `local/baseline/<任务_版本>/`。训练或重跑不覆盖已验收的基线。新实验输出写 `local/research/experiments/`，其余研究数据按 checkpoints、datasets、recordings 分开。实拍原件独立备份。
4. 发布用视频、图片和报告放入 `local/media/`。环境、缓存、迁移包、旧资料分别进入 `local/runtime/`、`local/cache/`、`local/transfer/`、`local/archive/`。不把本机二进制、大资产或个人数据纳入 Git。
5. 默认迁移只从 `vendor/essential/`、`local/essential/`、`local/baseline/` 选择。审核授权、必要性和完整依赖后，更新 `manifests/runtime.sha256` 与来源说明。不要自动接收未列出的 SDK、链接或整个实验目录。
6. 同步更新路径解析、命令、清单、编年体和纪传体，保留原记录及可核验的恢复方式。执行干净目录恢复、校验及原仿真回归，记录版本、通过项、跳过项和未验证范围。迁移验证仅离线进行。

## essential 增量交接

仿真运行文件归入 local/essential/core 和 vendor/essential/core，编辑模型与旧场景归入 local/essential/extended，真机资源归入 local/essential/teleop 与 vendor/essential/teleop。新增文件写入实体目录。旧 robots、hands 及模型依赖链接仅供兼容。按[版本规则](../tutorials/asset_updates.md)核对接收端 ID，保留变更前后清单，审核差异后只打包对应层的增量。Git 提交单独记录。全量发布时同步审核固定清单及来源。

## 真机与遥操作

本项目统一使用“真机与遥操作”作为模块名，涵盖机械臂控制、手柄遥操作、灵巧手控制与腕指协同。新文档、实验、录制、成片和交接清单按功能命名，例如 `arm_teleop`、`hand_control`、`wrist_finger_coordination`。仅在说明上游来源时使用 `omi_proj`。既有快照、校验清单、接口变量和兼容路径保留原名。

### 上游同步

先查[当前快照及目录映射](../docs/agent/assets/evolution/omi-migration.md)，使用 tools/omi_snapshot.py 对上次合并版本做只读比较。保留未提交和未跟踪文件、SDK 变体、现场日志、外部模型及本地适配。新版本独立归档，不覆盖旧快照，不自动删除本地文件。
