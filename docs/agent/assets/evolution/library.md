# 型号库、入库与替换

## 从原件到运行版本

1. 中转目录 `transfer_from_outside/` 保存外来原件。`transfer.sha256.json` 覆盖最初搬迁的 289 个文件。后来收到的 `mesh_assets.zip` 另有清单。
2. 共享目录 `../robotic_utils/models/` 维护候选版本。`import_assets.py` 组合已整理的 URDF 和原厂包里的 MJCF，`sources.json` 将 420 个文件映射到来源。`validate.py` 检查资产与 MuJoCo，`check_usd.py` 需在 Isaac 环境中执行。
3. 选定组合后将需要的子树复制到 `local/essential/core/robots/`。当前 750 实体包的相对布局见[清单](../../../../manifests/README.md)。[装配入口](../../../../cooking/cutting/setup750.py)按这些路径读取，无需从临时目录下载文件。

| 资源 | 当前用途和证据 |
|---|---|
| MarvinCCS，M6-S 689 网格 | 默认手臂，双臂 14 轴。与一只 Beta 2 组成 34 轴，单臂任务为 27 轴 |
| M6S-Lite CCS 615、680、750 标准与 750 灵巧手接口 | 4 套左右臂，单臂各 7 轴。只有 750 灵巧手接口组合进入新版任务 |
| Pro-615 | D405GA、SHW5G 及各自 TJgripper 版。无夹爪 14 自由度，有夹爪 18 自由度、16 执行器。保留简化底座网格 |
| Wuji Hand 2.2 Beta | 包版本 2026.12.21，左右手各有裸手、外壳、手套三种。URDF 有普通路径和 ROS 路径。每手 20 个转动关节 |
| Wuji 一代 | 从厂商库 `hand/body` 选右手 MJCF，名称、坐标和关节范围独立于二代 |

## 替换判断

`Models` 能替换与默认拓扑兼容的路径和变换。750 采用独立适配器，不能只给默认加载器改个 XML 路径。检查 TCP、惯量、扭矩、机械限位、器件干涉、各手关节顺序，随后做空载和全程回归。共享目录中的 Beta 2 和 2.2 不是同一套手。单体报告不证明实物接口可直接连接。

## 形成过程

- [原分支从最小文件集重新开始](../chronicles/2026-12-23-restart.md)
- [接收两批机械臂和灵巧手资料](../chronicles/2026-12-24-models.md)

[返回当前摘要](../current.md)
