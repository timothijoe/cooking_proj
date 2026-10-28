# 2026-10-28：Isaac Sim / PhysX 的实际软体接触探针

用户要求实际尝试 Isaac 路线，判断是否能够省去自行维护机器人/材料耦合的工作。
本次安装隔离环境，运行了无 Kit 的 OVPhysX，以及 Isaac Sim 6.2 发行版中的最小 Kit＋
原生 PhysX GPU 物理探针。没有更换现有 MuJoCo/TLMPM 后端。

## 验证边界

工具为受力驱动的球形指尖代理或刀形刚体，不是 Tianji 机械臂或 Wuji 手。
没有直接赋值运行中的工具位姿，没有固定材料节点，没有添加断裂模型。
Kit 实验使用 GPU Warp tensor frontend 和原生 `apply_forces_and_torques_at_position`。

此次实际验证了刚体与 FEM 材料在同一 PhysX 求解环境中的接触、按压保持与卸载。
没有完成实际机器人导入、完整倒手、食物断裂、真实材料标定、RTX 渲染、网格/步长收敛，
也没有与 TLMPM 做同场景性能比较。

原始日志、失败记录、USD 场景和状态位于 `local/outputs/isaac_probe_20261028/`。
操作方法见[教程](../../../../tutorials/isaac_soft_contact_probe.md)。

## 环境与硬件

- Ubuntu 22.04.4、Python 3.12.7、A100-SXM4-40GB、驱动 550.107.02。
- `.venv-isaac-probe`：Isaac Sim metapackage / app / kernel 6.2.0.0、物理扩展缓存 6.2.0.0、
  Kit 原生 PhysX 插件 110.4.4、Warp 1.17.0，未安装完整 SimulationApp/机器人应用包。
- `.venv-ovphysx-probe`：OVPhysX 0.6.4.72118723、OVStage 0.2.1.385922、Warp 1.17.0、
  usd-core 26.11。该 OVPhysX/OVStage 组合来自 Isaac Lab 3.0 的可选后端依赖约束；
  本次没有安装或运行完整 Isaac Lab。
- 两套运行时分进程运行；现有 `.venv`、`.venv-cutting` 保持原状。

NVIDIA [标准要求页](https://docs.isaacsim.omniverse.nvidia.com/latest/installation/requirements.html)
仍将无 RT Core 的 A100 列为不支持。实际最小无窗口物理探针在本机运行成功，
不意味着标准 GUI、RTX 相机或所有 Isaac Sim 功能已获得硬件兼容性验证。

## 场景和测量

合成软体块尺寸 80×40×40 mm，225 个节点、768 个四面体；E=6 kPa、ν=0.35，
质量 0.14 kg，重力 9.81 m/s²，刚性板面支撑。工具质量 0.08 kg。
时间步 2 ms，每个条件运行 3 秒；每 20 ms 记录一次物理状态。

工具采用 3D 力 PD 和姿态力矩 PD，合力上限 5 N、力矩上限 0.05 N·m。
工况依次为悬空、压入保持/释放、刀形工具压入保持/释放。
工具反作用以 `m*Δv/dt - 驱动力 - 重力` 估计，包含其接触动力学贡献；
它不是原生接触传感器读数，也不能当成真实标定触觉。

主要读取材料中央顶面节点高度、工具横向误差、保持阶段估计反作用、原生单元连通性，
并根据保存节点计算每个四面体相对参考态的有符号体积比。有限值本身不能证明有效物理状态。

## 主结果：Kit 原生接触

`kit_cases_shallow/` 使用相同受限控制器；刀具中心目标最低 Y=40 mm（刀底目标 20 mm），
这是浅压诊断，不是切穿任务。

| 工况 | 中央顶面最低高度 | 保持阶段估计反作用均值 | 工具最大横向误差 | 记录中的翻转单元样本 |
| --- | --- | --- | --- | --- |
| 悬空 | 32.856 mm | 接近 0 N | 0 | 0 |
| 球形指尖按压 | 24.898 mm | 0.468 N | 0.154 mm | 0 |
| 刀形工具浅压 | 23.611 mm | 0.732 N | 0.177 mm | 0 |

指尖按压相对悬空对照增加约 7.957 mm 中央凹陷；释放后中央高度为 32.835 mm，
接近悬空的 32.921 mm。三个条件原生单元连接关系均未改变，材料仍连接。
最小有符号体积比分别约 0.688、0.338、0.273，不能据此外推到更深压入或真实食物。

图像 `kit_cases_shallow/comparison.png` 和视频 `kit_cases_shallow/press_replay.mp4`
由保存的 Kit 原生节点状态离线重建，未通过 RTX 渲染器，显示不反馈物理。

## 必须保留的失败和修正

1. 官方兼容检查器首次缺少 `packaging`；补齐后它在不可访问的 RustDesk FUSE 挂载上
   调用 `df` 失败。没有修改或卸载该挂载。检查器的驱动/GPU 检查打印 supported，
   但没有完成总体检查，不能宣称官方兼容检查通过；原始日志为 `compatibility*.log`。
2. 第一版 OVPhysX 只控制工具 Y 向，工具会横向滑走：指尖最大横向漂移约 203 mm，
   刀形约 385 mm。虽然出现形变，也不能算持续按稳。保留 `press_v1/`、`blade_v1/`，
   随后加入有界横向力和姿态力矩控制；`press_v2/` 横向误差降至约 0.14 mm。
3. 最初 Kit 只读 USD 点，没有得到已推进的 GPU 物理节点，记录为失败；随后显式附加场景，
   并使用正确的 GPU Warp tensor frontend。NumPy frontend 不能用于该 GPU pipeline，
   相应失败日志和脚本版本保留。
4. `kit_cases/` 深刀压入使用中心目标 Y=23 mm。离线检查发现最小有符号体积比 -0.250，
   共有 726 个已记录的单元/时间样本发生翻转。此条件为**无效物理试验**，
   不能拿过程可视或非零反力当成稳定切割。随后单独运行浅压探针，未放宽“体积必须为正”的检查。

深压失败并不能证明 PhysX 无法做切割；该场景根本没有配置断裂或拓扑更新。
它说明当前普通 FEM 配置下不能把“刀继续向下压”当成食物已经断开。

## 本次结论

Isaac 发行版中的 Kit＋原生 PhysX 可以让受力工具与可变形材料共同求解；
这是平台有实际价值的集成能力，值得继续验证真实手和机械臂接触。
但此次没有找到或运行开箱即用的食物自由切割模块。
从本探针到目标任务，仍需选择并验证断裂/连接释放机制，再补齐实际机器人模型、
反力反馈、倒手互锁和多轮状态管理。

安装与复跑脚本分别为 `scripts/setup/create_isaac_probe_envs.sh`、
`probe_ovphysx_soft_contact.py`、`probe_isaac_kit_soft_contact.py` 和 `render_ovphysx_probe.py`。
已运行实际物理探针并保留所有尝试；没有运行训练、修改驱动、连接真机、提交或推送。
