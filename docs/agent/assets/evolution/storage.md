# 共享运行时与本地数据分层

## 运行路径

[assets.py](../../../../cooking/assets.py) 分别解析模型根和厂商根。两个 Python 环境独立，Isaac 启动脚本通过 `PYTHONEXE` 选 SDK 对应的解释器。Blender 用于历史展示。完整顺序见[资源接口](../../interfaces/local-resources.md)。

模型、SDK、MCUT、策略参考、录制、最终录像、轨迹和报告在项目本地。`runs` 是指向 `local/outputs` 的相对链接，代码直接写 `local/outputs`。已归档的 15 个帧目录通过软链接访问数据盘，后续生成的实验默认留在本机。物理文件迁移时先校验数据盘，再改目录入口，保留原件恢复位置。

## 验收与缺口

本机回放读取、MCUT 动态加载、Isaac 小规模 4 → 8 块检查均通过。外部 SDK、帧目录和旧工程独立存在。数据盘快照早于 750 和新厨具入库，无法单靠该快照恢复 20 号。迁移机器时先查看[恢复教程](../../../../tutorials/restore.md)。不要依靠虚拟环境中的绝对解释器链接跨机器运行。

## 形成过程

- [原分支从最小文件集重新开始](../chronicles/2026-12-23-restart.md)
- [本地化、数据盘与运行时共享](../chronicles/2026-12-24-storage.md)

[返回当前摘要](../current.md)
