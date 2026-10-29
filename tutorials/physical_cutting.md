# 物理切割土豆与香蕉

该入口会实际推进材料变形和切割，完成后可检查切面及刀面推开的食物。
独立材料入口使用导向刀。下方另有 Tianji＋Wuji2 的两刀切片入口；完整九刀倒手任务仍待联动。

## Tianji＋Wuji2 实际切片

需要本机已有的 Tianji、Wuji2 模型资源，使用同一个 `.venv-cutting` 环境。
机器人由 MuJoCo 推进，食材由 TLMPM 推进，接触阻力双向交换。这是合成软食材的平行切片实验。

```bash
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl .venv-cutting/bin/python \
  scripts/simulation/run_robot_slicing.py --cuts 2 --render \
  --output local/outputs/robot_slicing/my_two_cuts

# 已有结果可单独渲染，不重算物理
MUJOCO_GL=egl .venv-cutting/bin/python scripts/simulation/run_robot_slicing.py \
  --output local/outputs/robot_slicing/my_two_cuts --replay-only --render

# 从原始记录独立重评
.venv-cutting/bin/python scripts/simulation/run_robot_slicing.py \
  --output local/outputs/robot_slicing/my_two_cuts --score-only

# 半切对照：下刀约一半深度，然后抬刀；应保留一个连接体
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 .venv-cutting/bin/python \
  scripts/simulation/run_robot_slicing.py --cuts 1 --mode partial \
  --output local/outputs/robot_slicing/my_partial
```

输出目录必须为空或尚不存在。CPU 物理通常需要数分钟，默认最多 1200 秒墙钟；
失败或中断保留完成前缀及错误，不算成功结果。两刀正常结果应有 `components: 3`、
`progressive_components: [2, 3]`，并通过退刀后接触推动的相对运动检查。
`robot_slicing.mp4` 是带完整机器人小视角的录像，`final.png` 为最终状态。
`--mode hover` 和 `--mode no-fracture` 也可作为负对照，其 `success: false` 是预期结果。

## 环境

从 `cooking_proj` 根目录运行，使用独立环境，保留现有 `.venv`：

```bash
sh scripts/setup/create_cutting_env.sh
```

本任务不需要外部机器人模型。CPU 求解通常需要数分钟；第一次运行还会编译 Numba 核心。
输出目录必须尚不存在，以免覆盖已有证据。

## 切割和视频

```bash
# 默认土豆，两刀切成三块，然后用刀面推开末端块
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 .venv-cutting/bin/python \
  scripts/simulation/run_physical_cutting.py --video \
  --output local/outputs/physical_cutting/potato_demo

# 香蕉；可选择一至三刀
OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 .venv-cutting/bin/python \
  scripts/simulation/run_physical_cutting.py --food banana --cuts 3 --video \
  --output local/outputs/physical_cutting/banana_demo
```

正常切割应报告 `success: true`；连续两刀的 `progressive_components` 应为 `[2, 3]`。
`cutting.mp4` 为保存状态的视频，`initial.png` 和 `final.png` 为首末画面。
材料参数是合成示例，视频不代表真实食物切割力已经标定。

## 查看、暂停和重播

对已有记录进行可视化不需要重算物理：

```bash
.venv-cutting/bin/python scripts/simulation/run_physical_cutting.py \
  --replay local/outputs/physical_cutting/potato_demo --view --start-paused

# 原始材料点视图
.venv-cutting/bin/python scripts/simulation/run_physical_cutting.py \
  --replay local/outputs/physical_cutting/potato_demo --view --particles

# 重新核验原始数据并独立评分
.venv-cutting/bin/python scripts/simulation/run_physical_cutting.py \
  --replay local/outputs/physical_cutting/potato_demo --score-only
```

空格暂停/继续，`1` 为总览，`2` 观察切面，`R` 从头播放，关闭窗口退出。
窗口循环回放同一次计算得到的状态，不重新执行切割。物理计算时可以 Ctrl+C 停止；
未完成的 `manifest.json` 保留 `running` 状态，不算成功结果。

## 对照

```bash
# 刀在上方，不触碰材料
.venv-cutting/bin/python scripts/simulation/run_physical_cutting.py \
  --cuts 1 --mode uncut --output local/outputs/physical_cutting/hover

# 刀可以接触和推动，但禁用切割
.venv-cutting/bin/python scripts/simulation/run_physical_cutting.py \
  --cuts 1 --mode no-fracture --output local/outputs/physical_cutting/no_fracture

# 导向驱动力不足：检查是否仍会凭空出现切块
.venv-cutting/bin/python scripts/simulation/run_physical_cutting.py \
  --cuts 1 --force-limit .001 --output local/outputs/physical_cutting/weak_drive
```

上述对照预期保持一个机械连接体，且不能通过完整切割验收；弱驱动仍使用 `full` 模式，
因此验收失败时命令退出码为 1。输出可用于诊断，不应作为成功切割视频。
