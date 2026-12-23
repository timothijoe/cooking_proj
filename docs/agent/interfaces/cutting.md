# 切割接口

| 层 | 入口 | 契约 |
|---|---|---|
| [几何桥](../../../cooking/cutting/geometry.py) | `Mesh(vertices, triangles, materials)` | (V,3) 米制顶点、(F,3) 索引、长度 F 的面来源编号。传入原生函数前检查形状、索引上界和有限值 |
| 同上 | `MCut(library=None).cut(mesh, quad, cut_id=1)` | 连续 double 顶点、uint32 面，四边形 (4,3)。返回片段列表和相交、位置、封口与扰动信息。未切透不保证两块 |
| [拓扑](../../../cooking/cutting/stock.py) | `stock_mesh`、`split`、`material_scene`、`transfer` | 真实数据转局部网格，两块验证后追加自由体、编译并转移状态。保持父体在索引前方的假设必须一起测试 |
| [双臂](../../../cooking/cutting/dual.py) | `Slicer.run(cycles)` | 逐样本产出阶段。子类 [Slicer750](../../../cooking/cutting/setup750.py) 重写模型装配、初姿、求解、补偿和握持判据 |
| [任务入口](../../../cooking/cutting/run.py) | `dual(cycles, robot=None)`、`batch(count)` | 返回场景根、网格字典、时序行和报告。750 命令行另附 `metadata()`。`save` 要求目录已创建，`load` 返回显示模型和数组字典 |
| [并行注册表](../../../cooking/fastcut/registry.py) | `query`、`cut_many` | 按世界系筛选候选，经固定线程池并发准备，主线程按请求顺序提交。子块只在完成切割时取代母块 |
| [Isaac 状态](../../../cooking/fastcut/batch_state.py) | `BatchBodyState.read(expected)`、`invalidate()` | 以 prim 路径为键返回拷贝的 7 维位姿与 6 维速度。拓扑变化后失效重建。成员不符或非有限值抛出异常 |

几何库本身不包含力反馈。MuJoCo 阻力在 `before_step` 中每个物理子步添加。Isaac 演示的示意刀与夹持目标不做此计算。`run.save` 产生的显示模型仅用于回放。新任务入口不能依赖渲染结果决定分裂。

[几何证据](../cutting/evolution/topology.md) · [原生批处理](../fastcut/evolution/native.md)
