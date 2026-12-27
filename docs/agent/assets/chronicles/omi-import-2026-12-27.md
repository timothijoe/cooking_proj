# 2026-12-27 · OMI 右臂、右手与腕指联动首次迁入

同学工程位于 `/home/ubuntu/cooking_proj/omi_proj`。迁移时没有改变源工作树或连接设备。初始归档包含 1086 个工作树文件，逐项比对通过。迁移中新增一份联动日志，随同 11 份联动记录总集、4 份单手记录、模型和 SDK 写入 [omi_v1 快照](../evolution/omi-migration.md)。合计 1260 个文件，17 项未提交改动均有对应目标。首轮 diff 结果为空。

## 适配内容

- [接收端](../../../../ros2/arm_delta_cmd/arm_delta_cmd/delta_ctrl_node.py)和 marvin_msgs 独立构建。保留 SDK04、阻抗状态核对、接收超时和工作空间检查。手柄选择机器人本体、右臂基座、法兰三种坐标系，保留回中和速度互锁。
- [联动脚本](../../../../cooking/real/wuji_pair.py)的默认入口改为 simulate，右手 SDK 延迟到明确的设备调用才加载。A 方案按参考位移和下一周期速度同步，暂停时保持。B 方案按实际退腕进度同步。历史对比页仍按两个方案各 5 mm 演示，已注明区别。
- [资源入口](../../../../cooking/real/resources.py)读取项目内的右手模型、基准姿态和记录。新采集不改基准。未迁入可执行的清零入口、独立夹爪控制或插接训练流程。原始源码可在本机快照中查阅。

## 离线验收

- ROS 2 Jazzy 下两个包均构建完成，接收端可导入，Jointfeedback 的 positions 长度为 14。未启动接收节点。
- 历史对比结果与同学原始 JSON 逐字节一致。11 份联动日志都属于 A 方案，含提前结束的片段。无从确认每份的停止原因，未据此宣称联动通过。离线处理结果位于 `local/research/experiments/omi_right/`。
- [运行包](../../../../tutorials/migrate.md)共 496 项、136295179 字节。恢复到独立目录，无硬件 SDK 和原始日志也能完成腕指仿真、对照生成及 43 号九刀，九刀报告与基线逐项相同。复跑豆腐 V4 两档后，含快照测试在内的全套测试 290 通过、2 跳过，跳过项需要 PyTorch。未重跑 Isaac 视频或实机控制。
- [SDK 清单](../../../../manifests/omi_sdk.sha256)的 116 项和[记录清单](../../../../manifests/omi_recordings.sha256)的 15 项单独保存。两版天机 SDK 各自的厂商文件哈希核对通过。未调用 SDK 连接函数。

[离线使用](../../../../tutorials/omi_offline.md) · [下一次迁移](../evolution/omi-migration.md#下次迁移)

后续使用本次快照的 11 份 A 方案记录完成了[腕指联动回放与逐段复核](../../replay/chronicles/omi-wrist-2026-12-27.md)。
