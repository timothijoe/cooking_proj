# DiSECt 与当前 TLMPM 切割：面向双臂倒手的源码评估

日期：2026-10-28。目标是选择能够支持“手按住材料、机械臂切割、退腕、换落点、继续切割”的
实现路线，而不只比较单次切割视频。

**当前建议：双臂反馈倒手主线暂保留 TLMPM 路线；DiSECt 作为切割力辨识和已知刀路实验的
独立候选。最终取舍需要同一小场景的完整动力学对照，本次没有获得这样的性能或精度比较。**

本评估后用户要求实际尝试 Isaac；已新增[Kit/PhysX 接触实跑记录](../agent/simulation/chronicles/2026-10-28-isaac-physx-probe.md)。
该后续证据使 Isaac 成为值得继续验证的候选，但仍未获得完整切割倒手的同条件比较。

## 下载与实际验证范围

- 仓库：<https://github.com/NVlabs/DiSECt>。
- 固定提交：`ff90165070335bb8033000373d2d20c6aac13edd`，提交时间为 2026-01-18。
- 本地目录：`/home/linux/september_folder/DiSECt`。
- 使用 sparse checkout 下载完整 `cutting/`、`dflex/`、`examples/`、`meshing/` 源码及
  `dataset/forces/`、`dataset/meshes/`，未下载论文演示视频等非必要大文件。
- 原始仓库保持干净。没有修改 NVIDIA 源码，也没有将其代码并入 `cooking_proj`。
- 独立 `.venv-disect-review` 复用系统 PyTorch，安装现代 pybind11 与必要的基础包。
  这不是 README 中旧版本依赖的完整复现环境。
- 原始 C++ `meshcutter` 已编译并运行三个几何探针；完整 dFlex 切割动力学没有跑通。
- 原始记录、探针脚本、构建副本和源哈希在
  `local/outputs/disect_review_20261028/`，主记录为 `review.json`。

## 对目标任务最重要的源码事实

### 1. 切面是预先生成的刀刃扫掠曲面

[`get_trace_cut_surface`](https://github.com/NVlabs/DiSECt/blob/ff90165070335bb8033000373d2d20c6aac13edd/cutting/cutting_sim.py#L289)
沿整个预计刀路采样刀刃，生成三角形曲面。
[`cut`](https://github.com/NVlabs/DiSECt/blob/ff90165070335bb8033000373d2d20c6aac13edd/cutting/cutting_sim.py#L452)
先调用该函数和 `prepare_cut`，再构建运行模型。
`prepare_cut` 复制节点/单元，并在潜在切面两边添加弹簧。

这里的预定切面不必是单一平面，可以是已知运动扫出的曲面；不能把它简化为“只支持直线一刀”。
但给定切面之外的运行时新刀路，没有在主流程中自动建立新拓扑的接口。
如果手指压迫让食物发生位移和变形，或控制器根据接触临时修改刀路，必须进一步验证材料坐标
中的预处理切面是否仍正确，不能直接依赖预演刀路。

当前 TLMPM 则在实际刀刃扫过时写入持久历史，不需要提前完成虚拟切面网格划分。
这与反馈倒手更契合，但当前实现也有固定刀姿态、有限刀数和密集历史分配的限制。

### 2. 公开示例的刀运动是指定速度的运动学驱动

[`setup_free_floating_knife`](https://github.com/NVlabs/DiSECt/blob/ff90165070335bb8033000373d2d20c6aac13edd/cutting/cutting_sim.py#L209)
明确将刀视作运动学物体。
[`FreeFloatingKnifeMotion.update_state`](https://github.com/NVlabs/DiSECt/blob/ff90165070335bb8033000373d2d20c6aac13edd/cutting/motion.py#L31)
在运行时直接设置关节速度。
[`simulation_step`](https://github.com/NVlabs/DiSECt/blob/ff90165070335bb8033000373d2d20c6aac13edd/cutting/cutting_sim.py#L634)
也注明假设刀/机器人运动已给定。

因此，示例可以计算材料对指定刀路的载荷，不能直接证明机械臂会因切割阻力而减速、偏转或饱和。
当前 TLMPM 的导向刀已有有限质量和有界驱动力，材料反冲会影响刀速；它也尚未连接真实机械臂关节动力学。

### 3. 有机器人和接触基础，但不是现成的 Wuji 双臂方案

[`setup_robotic_knife`](https://github.com/NVlabs/DiSECt/blob/ff90165070335bb8033000373d2d20c6aac13edd/cutting/cutting_sim.py#L250)
提供 URDF 接入，函数文档明确标注未充分测试。
`RobotMotion` 和 `RobotMotionFromJSON` 仍是指定关节速度/轨迹的控制方式。

通用材料-刚体接触 `dflex/sim.py:1600` 的显式几何分支包括球、盒、胶囊；没有在该函数里
找到通用三角网格 SDF 分支，且接触 margin 固定为 0.01 m。
刀具有独立的专用 SDF 接触实现。
因此，Wuji 指骨网格不能仅靠加载 URDF 就被认定已获得正确的手-材料接触；需要代理几何或
补充网格接触，并验证毫米尺度按压、摩擦和滑移。

示例还支持把 `static_vertices` 选中的材料点质量设为零，这属于固定边界条件。
手按住材料的任务应移除这些固定边界，通过实际手接触建立支撑。

### 4. 接触和弹簧损伤模型值得借鉴

[`eval_spring_sdf_contacts`](https://github.com/NVlabs/DiSECt/blob/ff90165070335bb8033000373d2d20c6aac13edd/dflex/sim.py#L1177)
在切割边/虚拟节点上查询刀具 SDF，包含穿透、速度和切向摩擦项。
[`eval_cut_springs`](https://github.com/NVlabs/DiSECt/blob/ff90165070335bb8033000373d2d20c6aac13edd/dflex/sim.py#L1494)
只在刀接触时，按弹簧正向拉伸和 softness 逐步减小连接刚度。
这提供了连续的渐进损伤表示，适合通过力曲线反向优化参数。

代码中的刚度递减式没有显式 dt 系数；softness 的解释和时间步收敛需要单独验证，不能把默认值
视为与步长无关的物性。当前 TLMPM 的接触功阈值和几何断开机制也仍是合成模型，需要校准。
两个模型的参数不应直接互相复制；应使用同一份实测数据分别拟合，再在未参与拟合的数据上检验。

### 5. 力曲线统计口径不同

DiSECt 主流程
[`cutting_sim.py:722`](https://github.com/NVlabs/DiSECt/blob/ff90165070335bb8033000373d2d20c6aac13edd/cutting/cutting_sim.py#L722)
使用 `sum(norm(contact_force_i))` 汇总刀载荷。
当前 TLMPM 报告的是接触冲量向量求和后所得合力的模。
两者在相反方向接触力相互抵消时不同。

公平对照应统一为带坐标系和作用点的净力/净力矩，并分别记录板面、刀面、驱动和导向反力。
不能直接将两边现有报告里的“峰值力”排成优劣表。

## 原始 C++ 网格切割的小实验

在构建副本中编译上游 `meshing.cpp`，没有修改算法。输入为同一个四面体
`[(0,0,0),(.02,0,0),(0,.02,0),(0,0,.02)]` 和覆盖它的平面三角片。

| 输入 | 原生输出 |
| --- | --- |
| x=5 mm 的一个切面 | 4→8 节点，1→2 四面体，3 个切割弹簧；交点 x=5 mm |
| 不相交的 x=30 mm 切面 | 节点和四面体不变，0 个弹簧；返回值仍为 true |
| 同一原始四面体同时穿过 x=5、12 mm 两个切面 | 仍只有第一次切割结果：3 个弹簧，交点只有 x=5 mm |

第三项与
[`meshing.cpp:366`](https://github.com/NVlabs/DiSECt/blob/ff90165070335bb8033000373d2d20c6aac13edd/meshing/meshing.cpp#L366)
每条边遇到第一个交点就停止搜索一致。
这只证明该最小例不能通过一次调用完成两处交叉，不证明细化网格或多次预处理后一定不能做多刀。
它要求后续显式验证重复切割、同单元多切面及状态转移，也说明 `cut()` 返回 true 不能替代实际切开验收。
该实验是网格预处理测试，不是材料断裂或机械臂动力学验证。

## 本机运行兼容性

本机 Python 3.12.7、PyTorch 2.5.1+cu121、CUDA Toolkit 12.4、A100。

1. 安装基础 `munch` 后，未修改的 `import cutting` 在
   `from collections import MutableMapping` 处失败。
2. 未修改的 `import dflex` 在 `import imp` 处失败。
3. 后端编译参数指定 `compute_35`；本机 nvcc 的独立编译探针返回
   `Unsupported gpu architecture 'compute_35'`。
4. 上游 requirements 还固定 NumPy 1.19.5、SciPy 1.5.4、VTK 9.0.1 等旧版依赖。
   本次没有在现有机器人环境强装这些版本。

这说明需要隔离旧环境或维护兼容补丁，不代表 FEM 或可微切割算法本身不可用。
C++ 网格组件在现代 pybind11 下已编译通过；完整 GPU 动力学及梯度计算尚未验证。
没有获得运行速度、显存、力误差、稳定性或真实材料精度的同条件比较。

## 路线选择

| 目标 | 当前更值得优先投入的路线 | 理由和剩余工作 |
| --- | --- | --- |
| 视频中的反馈按压、倒手、多轮切割 | 当前 TLMPM 主线 | 在线记录切口更适配反馈后变化的刀路；仍需双向臂/手接触、GPU 化和紧凑历史表示 |
| 已知刀路下拟合材料与刀力 | 独立 DiSECt 实验 | 可微 FEM、接触和损伤参数优化更完整；先处理运行环境并验证净力定义 |
| 任意实时刀路、自由六维工具、多指操作 | 两者都需要开发 | 当前导向刀不够；DiSECt 公开流程的预切面和运动学刀也不够 |

许可证方面，上游 `LICENSE.md` 3.3 明确将使用范围限定为非商业的研究或评估；
这与已移植 DexLab 代码的 Apache-2.0 条款不同。源码继续隔离保存。

推荐的下一次对照应限定为一个明确的小场景：

1. 同一食物形状、刀具几何、重力、板面和实际物理时间；先指定相同刀路，统一净力/净力矩定义。
2. 固定支撑下单刀切割，记录变形、切口深度、组件数、反力、运行成本；做时间步和网格敏感性。
3. 改成有力限幅的实际机械臂，增加一个可移动指尖；检查加载、滑移、卸载和材料是否被隐藏固定。
4. 最后才加入一次倒手、第二刀及改变后的刀路。每一步保留未切/浅切对照。

若 DiSECt 在前两步的校准和接触表现明显更适合需求，再决定移植其材料后端或重构切面准备。
若首要目标仍是根据接触调整的连续倒手，先解决当前 TLMPM 的臂/手双向耦合更直接。
本次没有切换主后端，没有运行训练、没有修改既有物理切割实现，也没有提交或推送。
