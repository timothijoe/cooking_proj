# Isaac Sim / PhysX 软体接触小实验

本实验检查平台原生 GPU 软体与受力刚体的接触。工具是球形指尖代理或刀形长方体，
尚未使用 Tianji/Wuji 模型，也没有添加断裂模型。完整结论见
[实跑记录](../docs/agent/simulation/chronicles/2026-10-28-isaac-physx-probe.md)。

## 安装隔离环境

```bash
sh scripts/setup/create_isaac_probe_envs.sh
```

生成两个环境：`.venv-isaac-probe` 为 Isaac Sim 6.2 发行版的最小 Kit＋PhysX 环境，
`.venv-ovphysx-probe` 为无 Kit 的 OVPhysX。不要在同一进程中加载两套运行时。
前者包含该实验所需物理扩展，不是完整 Isaac Sim 应用包。
现有 `.venv` 和 `.venv-cutting` 不变。

## 准备场景并运行无 Kit 探针

以下目录必须未使用过；每次运行换一个新目录。原始食物为 80×40×40 mm 软体块，
225 个节点、768 个四面体，无材料固定点。

```bash
probe_root=local/outputs/isaac_soft_contact_new
for probe_case in hover press blade; do
  OMP_NUM_THREADS=1 .venv-ovphysx-probe/bin/python \
    scripts/simulation/probe_ovphysx_soft_contact.py \
    --case "$probe_case" --output "$probe_root/${probe_case}_v1"
done
```

`hover` 是悬空对照，`press` 是按压/保持/释放，`blade` 是刀形压入。
工具位置由有界力控制推进，不直接赋值运行中的位姿。材料和工具均有正常动力学状态。
`states.npz` 记录物理状态，`report.json` 包含运行指标。
`derived_reaction_y` 是从工具质量、速度差分、驱动力和重力估计的反作用，
不是已经标定的传感器输出。

默认深刀压入不是有效切割模型，在 Kit 探针中已出现单元翻转；保留该结果用于诊断。
不要把有限数值或刀具进入物体当成切割成功。

## 在 Kit 内运行相同场景

Kit 运行需要按 NVIDIA 文档接受 Omniverse EULA。下面的 `OMNI_KIT_ACCEPT_EULA=YES`
表示接受该运行许可。

```bash
OMNI_KIT_ACCEPT_EULA=YES \
COOKING_ISAAC_PROBE_ROOT="$probe_root" \
COOKING_ISAAC_ATTEMPT=kit_cases_shallow \
COOKING_ISAAC_BLADE_TARGET_Y=.040 \
timeout 180s .venv-isaac-probe/bin/isaacsim \
  "$PWD/local/configs/isaac_soft_contact.kit" --no-window \
  --exec "$PWD/scripts/simulation/probe_isaac_kit_soft_contact.py" \
  --/app/quitAfter=7200
```

一次运行包含三种工具条件，每种 3 秒物理时间。`COOKING_ISAAC_ATTEMPT` 指定新的输出子目录；
已存在时拒绝覆盖。`.040` 是刀具中心最低目标 Y，刀底目标为 20 mm，用于浅压接触检查。
早期深压试验使用 `.023`，已出现单元翻转，不能作为稳定切割结果。

输出为 `$probe_root/kit_cases_shallow/{hover,press,blade}_v1/`。
检查 `positive_volume`、`inverted_tet_samples`、保持阶段反作用和横向误差，不能只看进程退出码。
未配置断裂时，材料拓扑保持连接；这不是自由切割能力验收。

## 查看保存结果

```bash
.venv-ovphysx-probe/bin/python scripts/simulation/render_ovphysx_probe.py \
  "$probe_root/kit_cases_shallow" --video
```

生成 `comparison.png` 和 `press_replay.mp4`。该显示由保存的原生状态离线重建，
不是 Isaac RTX 渲染，也没有重新计算物理。

本机 A100 已跑通最小 Kit 无窗口物理探针；NVIDIA 的标准 Isaac Sim 要求页仍将 A100
列为不支持的无 RT Core GPU，因此本结果不代表完整 GUI、RTX 相机或标准应用兼容性通过。
