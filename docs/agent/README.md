# 开发知识库

**接手土豆切片感知**　[当前轨迹、机位、时间同步和标签边界](../perception-handoff.md) · [回放复算](replay/chronicles/2027-01-01-potato-views.md)

**原机数据盘**　`/data/home_local/` 按项目分目录，烹饪资料在 `chop_wok_cooking_proj/`。工作区 15 个历史帧目录仍依赖数据盘。[路径与恢复核对](assets/chronicles/2026-12-28-home-local.md)

从[能力表](../capabilities.md)选择领域，依次读章程、当前摘要、涉及能力的纪传体，再读[接口](interfaces/README.md)和相关测试。追溯原因时读[时间线](../timeline.md)与架构决定。实际操作看[教程](../../tutorials/README.md)。

| 领域 | 原则 | 结论 | 现行实现 | 历史 | 取舍 |
|---|---|---|---|---|---|
| [资产与环境](assets/README.md) | [章程](assets/charter.md) | [现状](assets/current.md) | [纪传体](assets/evolution/README.md) | [编年体](assets/chronicles/README.md) | [决定](assets/decisions/README.md) |
| [运动学与单手倒手](simulation/README.md) | [章程](simulation/charter.md) | [现状](simulation/current.md) | [纪传体](simulation/evolution/README.md) | [编年体](simulation/chronicles/README.md) | [决定](simulation/decisions/README.md) |
| [双臂切割与工具装配](cutting/README.md) | [章程](cutting/charter.md) | [现状](cutting/current.md) | [纪传体](cutting/evolution/README.md) | [编年体](cutting/chronicles/README.md) | [决定](cutting/decisions/README.md) |
| [Isaac 并行切割](fastcut/README.md) | [章程](fastcut/charter.md) | [现状](fastcut/current.md) | [纪传体](fastcut/evolution/README.md) | [编年体](fastcut/chronicles/README.md) | [决定](fastcut/decisions/README.md) |
| [记录、回放与实验溯源](replay/README.md) | [章程](replay/charter.md) | [现状](replay/current.md) | [纪传体](replay/evolution/README.md) | [编年体](replay/chronicles/README.md) | [决定](replay/decisions/README.md) |

写入规则见[文档维护约定](../design/documentation-system.md)。调整实现时同步纪传体，验证后追加阶段记录。单次失败只在改变结论或形成可复用经验时入史。保持现有分支和用户文件，未授权不得提交、推送或操作设备。

暂缓自由抓刀、真实触觉标定、双臂自主堆片、软体耦合重建、遥操作、真机在线强化学习及硬件迁移。[安全说明](../safety.md) · [验证与基线](../verification.md)
