# 2026-12-31 · 无刀八轮专家与支撑审计

[设计和复算](../../../design/potato-expert-wrist-hand.md) · [当前算法边界](../evolution/potato.md) · [十组记录](../../../../local/research/experiments/potato_expert_v1/check01/comparison.csv) · [标称三视角](../../../../local/research/experiments/potato_expert_v1/check01/nominal/three_view.mp4)

在自由刚体土豆上，四自由度位置台驱动右腕，Wuji 2.2 使用 20 轴关节伺服。用空载标定与腕指反馈计算受阻线索，先食指换位、再中指和无名指换位。策略不读物体状态和接触力，审计另行取数。每半轮退腕目标 2.5 mm，连续八轮为 40 mm。

- 标称、初始高度 ±1 mm、桌面摩擦 0.3 和 0.7、关节摩擦 0.001 N·m、物理步长减半七组均走完八轮。标称用时 86.07 s，物体最大水平偏移 2.142 mm，单指瞬时峰值 1.087 N。低摩擦组偏移增到 3.685 mm。初始降低 1 mm 的一组有 0.5 ms 的指定支撑缺失。
- 关闭自适应腕高和倾角后，五轮后因逆解误差 1.602 mm 停止。禁用物体碰撞时，探触超时，未完成第一轮。清零审计力后，[记录的状态和命令一致](../../../../local/research/experiments/potato_expert_v1/check01/no_force_input_verification.json)。
- [异常处理核对](../../../../local/research/experiments/potato_expert_v1/check01/controller_fault_fix_verification.json)对 17,214 个采样比较修改前后健康路径，结果一致。七组的策略训练输入另存 policy_only.npz，[字段说明](../../../../local/research/experiments/potato_expert_v1/check01/policy_only_schema.json)列出观测、动作和教师标签。没有训练网络或操作设备。

以上来自已保存的离线试验，整理文档时复查原表与校验记录。带刀 B 方案另用模拟器法向力闭环，验收为严格五刀，两者不合并统计。
