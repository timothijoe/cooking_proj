# 多目标筛选、并发分裂与 PhysX 读回

[入口](../../../../cooking/fastcut/__main__.py) 使用当前 Python 处理参数、汇总、编码。`launch.sh` 通过独立 Python 3.11 进程启动 Isaac。`SimulationApp` 创建后加载场景模块。`geometry.py` 与 MuJoCo 共用，资产根位于 [assets.py](../../../../cooking/assets.py)，几何模块无需导入 MuJoCo。

1. [Registry](../../../../cooking/fastcut/registry.py) 按母体位置和旋转投影包围盒，在刀平面法向、有限刃宽及高度三方向筛选。候选仍需真实求交。若平面贴近现有顶点，记录纳米级偏移。
2. 每个目标独立创建 MCUT 上下文。线程池并行生成网格、检查封闭性、计算质量和惯量。拒绝同一批重复目标。主线程按请求顺序提交名称、父子关系和体积误差。半切只能更新外观时不应计为分裂。
3. [Scene](../../../../cooking/fastcut/scene.py) 用临时 USD 层和属性模板准备网格、外皮平滑法线、独立平切面法线、质量、惯量和凸包。`Sdf.ChangeBlock` 内批量移除命中母体并加入新子体。未命中对象保留。夹具继续持有主体。
4. 拓扑改变后重建读回视图。演示用 `Scene.poses`，基准的 [BatchBodyState](../../../../cooking/fastcut/batch_state.py) 同时管理 simulation owner 和刚体视图，拷贝位姿速度并验证路径集合、形状和有限性。

`demo16` 预摆 16 片，约 5 mm 厚、9 mm 间距。2.5 和 6.5 s 在 Y = −10 和 +8 mm 处分裂，9 s 松夹具，12 s 结束。[新机复验](../chronicles/2026-12-27-isaac.md)实测 16 → 32 → 48 块，两次就绪 57.71、50.82 ms，288 帧，记录体积相对误差 3.33e−16。刀片为平面示意，无机械臂、驱动力或自动整理。两次就绪时间仅描述该次演示。见[新机录像](../../replay/evolution/display.md#新机录像)和[运行教程](../../../../tutorials/fastcut.md)。

## 形成过程

- [旧工程增量更新](../chronicles/2026-11-25-optimization.md)
- [Fastcut 在新工程复现](../chronicles/2026-12-24-reproduction.md)

[返回当前摘要](../current.md)
