# 2026-12-28 · OMI V2 腕指交替倒手增量迁移

## 上游版本

上海时间 18:48:47 保存待审快照，18:53:55 保存正式快照。源目录为 /home/ubuntu/cooking_proj/omi_proj，分支为 `feature/omi-unified-insertion-migration-20261217`，HEAD 仍为 `33273de68df40fbb74d9670477405e6e836d3181`。Git 工作树有 5 项已跟踪修改和 31 项未跟踪文件。两次读取的源文件清单、哈希、分支和 Git 状态一致。上游没有被修改。

相对 [V1](omi-import-2026-12-27.md) 新增 30 项、修改 7 项、删除 0 项。共保存 1,290 项，237 项映射到本项目。[清单](../../../../manifests/omi_v2.json)包含每项源文件的哈希和目标映射。快照按既有规则选择文件，不含 Git 数据库、虚拟环境、ROS 构建目录或缓存。

- `local/archive/omi_versions/omi_v2/` 保存 source.tar.gz、tracked.patch、index.json、files.tsv、checksums.sha256。源包 SHA-256 为 `56d585136f61fcbd6ba2bb547c92d3d1a4b3041b43cbb59b6b11994754878c1f`。源包已经包含工作树改动，不要再叠加补丁。
- `local/archive/omi_versions/omi_v2_review/` 保留合并前的待审版本。上游的五个 baselines 归档及校验文件只随快照保存。V1 原包保留，vendor/reference/omi 下的对应源码更新至 V2。
- 本项目分支为 `chop_wok_version_02_branch_tj_ubuntu`，基于 `8202392` 的工作树，保留迁移前已有的海绵等未提交内容。适配文件另存于 `local/archive/omi_versions/omi_v2_project/`，仅用于复核本次增量，完整恢复还需要本项目基础代码与资产。

## 合并范围

新增 10 个 Python 模块和 8 份上游测试。合并 ROS2 接收端、gamepad、wuji_air、wuji_pair、两个 Shell 入口和手柄测试。保留本地资源位置、默认关闭的硬件入口和 A/B 离线预览。旧 single/live 不再开放。将上游 J 日志空闲键值与旧记录的动作阶段分开解析。未升级 SDK、手模或原切菜与海绵控制器。

新增五份 J 日志共 10,809 个样本，最后两份带 B 臂关节和 XYZ 反馈，共 6,998 帧。前面三份没有完整机械臂反馈。J 为独立寸动，不能作为新循环实机完成的证据。

## 离线结果

- 在 MuJoCo 右臂模型中输入存档关节角。原 TCP 与 SDK 位置差最大 16.500724 mm。按单帧快照估计并取整，在 TCP_Link_R 局部 +Z 方向另取 16.5 mm 的比较点，历史最大差 0.002864 mm。单帧姿态差 0.001002°，该点线速度雅可比最大元素误差 2.69×10⁻⁶ m/rad。历史各关节跨度都小于 1.28°。只表明局部数值模型吻合，无法推断物理精度或安装尺寸。未修改仿真模型和控制器 TCP。
- walk_readonly.npz 中无名指 S3 约 −4.9°。第一步无名指 S4 变化 29.27°，超过 8° 限制，所有抬指档均拒绝。与上游 test_extended_ring 的预期一致。未放宽检查。
- 使用独立的 test_half_steps 基准姿态，X 和 Y 各 131 个轨迹点，目标抬指 8 mm、横移 5 mm。MuJoCo 按目标关节角复算，支撑指最大漂移分别为 0.0200 和 0.0195 mm。未做新循环的接触动力学或实机测试。
- 迁移前后分别运行海绵、护具、贴刀及 750 双臂切割测试，两次各 13 项通过。迁移后遥操作、快照、分包和资产版本测试共 254 项通过。接收端使用模拟 ROS 类型和设备对象。未运行 ROS 节点、SDK 或真机。未重跑完整九刀和 Isaac。
- 清单复核通过，teleop_v02 选出 176 项，simulation_v02 选出 473 项。未重打历史交接包。现场记录在选装遥操作包，历史旧包需另补增量。

[复验步骤](../../../../tutorials/omi_offline.md) · [纪传体和下次迁移](../evolution/omi-migration.md)
