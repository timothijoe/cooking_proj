# 资产与环境 · 当前摘要

[本机恢复规则](evolution/storage.md#本机副本与恢复) · [重复展开件、视频帧和清理记录](chronicles/2027-01-01-cleanup.md)。旧实验全包校验前，先确认分析包是否已完整展开。

2027-01-01 [本机三层集合 5fcf39ab3706bf5b](chronicles/2027-01-01-asset-mark.md) · [两机互传步骤](../../../tutorials/asset_updates.md#两台电脑轮流修改时)。尚未与对端确认。

2026-12-31 [土豆 001 视频修形与右下缘复核](../simulation/chronicles/2026-12-31-potato-real2sim.md)另存于本机实验目录。core 中的原始 GLB 保留。轮廓修订、无名指表面复核与脚本见[交接材料](../../real2sim-handoff.md)。

**原机数据盘**　`/data/home_local/` 按项目分目录，烹饪资料在 `chop_wok_cooking_proj/`。工作区 15 个历史帧目录仍依赖数据盘。[路径与恢复核对](chronicles/2026-12-28-home-local.md)

[OMI V3](chronicles/omi-import-2026-12-29.md) 已迁入。新旧腕指时序不兼容，接收端与发送端需要同步。

[OMI V2 增量迁移](chronicles/omi-import-2026-12-28.md)已完成。交替倒手通过独立姿态离线验证，存档实测起姿触发关节限制。后续增量以 [V3](evolution/omi-migration.md) 为基准。

[两件包装泡沫托](evolution/storage.md#包装泡沫托-v1)已按原尺寸入库，供静态几何使用。实际尺寸和形变参数待测。

[海绵 V1](../simulation/evolution/sponge.md)已纳入核心和扩展层，真机与遥操作层不变。旧机见[增量升级](../../../tutorials/sponge.md#旧版换机)。

`core`、`extended`、`teleop` 已分目录并独立计算版本。用 `python3 tools/asset_versions.py status` 读取本机 ID。[版本规则](evolution/storage.md) · [增量迁移](../../../tutorials/asset_updates.md) · [空目录与回退验证](chronicles/2026-12-28-layers.md)

Version 02 已恢复 dec27_2026 的 1,848 个文件，并合入旧机的实验、训练、录像与备菜台资源。[本机布局](evolution/storage.md#version-02-本机目录)区分运行资产、历史记录和独立备份。[迁移与复验](chronicles/2026-12-28-restore.md)记录验证范围。

[真机与遥操作模块的来源快照](evolution/omi-migration.md)保存上游工作树、未提交改动和依赖。右手与 B 臂已完成[离线迁移验证](chronicles/omi-import-2026-12-27.md)，尚未接入切割控制。

[固定头部工作站 V7](evolution/real2sim-look.md)是当前静态外观基线，已完成五路相机组位姿与几何联合拟合及 360° 环绕展示。[历次结果](chronicles/2026-12-27-real2sim-joint.md)仅覆盖同组存档画面，砧板定位、实机基座标定和头部运动尚未验证。

[机器人头部与相机支架参考](chronicles/2026-12-27-head-reference.md)已保存两段原片和七张建模参考帧，轴向与尺寸待核实。

[实拍稀疏重建](chronicles/2026-12-27-real2sim.md)已将 219 个视觉标记导入 MuJoCo，暂未验证尺度或基座坐标。当前 [USB 接线与帧率](chronicles/2026-12-27-camera-usb.md)保留。

[五相机标定 261225](chronicles/2026-12-27-cameras.md)已归档。完整参数表和 JSON 保存在本机，外参方向、平移单位和相机模型待确认。

[12 月 27 日首次恢复](chronicles/2026-12-27-new-host.md)当时校验了 256 个文件，MuJoCo 和 Isaac Sim 在两个独立 Python 环境中运行通过。见[本机目录与启动方式](evolution/storage.md)。

[Version 02 资产选择与换机](evolution/migration.md)支持独立恢复仿真包或真机与遥操作包。相对 TJ 交接包，新增 616 个普通文件、898.92 MB，全部属于扩展模型包。原有 500 个 essential 文件与 112 个冻结基线文件均保持原字节。[差异证据](chronicles/2026-12-28-essential-diff.md) · [换机步骤](../../../tutorials/migrate.md)

[41 号可动外观适配](../../design/proprioceptive-cutting41.md)已把右 Wuji1 V3、左 Hand 2.2 V2 黑色手套绑定到切菜手指，并保留原物理模型与配套 URDF 导入两版。蒙皮不改变碰撞和质量；下述独立四手源资产仍为固定手势。

2026-12-25 已保存[独立备菜台与 Wuji 四手](evolution/prep-station.md)。一代采用 V3 增厚外观，二代 2.2 采用 V2 实拍参考外观。四只手均为固定手势，切菜版 750 的装配与控制保持独立。[保存点与恢复方法](chronicles/2026-12-25-prep-station.md)

已建立本地实体资源、外部中转区、候选型号库与共享仿真安装。750 已组装并完成仿真。其余候选仅有格式或单体检查。优先复核安装图纸、网格尺度和本地副本一致性。

## 当前能力

- [型号库、入库与替换](evolution/library.md)
- [菜刀与护指器的几何和单位](evolution/utensils.md)
- [共享运行时与本地数据分层](evolution/storage.md)
- [备菜台与 Wuji 两代左右手](evolution/prep-station.md)

[变更时间线](chronicles/README.md) · [验证记录](../../verification.md)
