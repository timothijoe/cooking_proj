# 命令行契约

左刀九刀用独立 Bash 入口 `bash cooking/fastcut/swapped.sh [源轨迹目录]`，传入目录会覆盖共享动作缓存。见[输入与产物](../fastcut/evolution/natural-tilt.md)。

从仓库根目录执行。项目没有声明控制台脚本。`uv run --locked python -m` 后接下列模块。环境安装见[教程](../../../tutorials/environment_setup.md)。

| 模块 | 参数组合及默认值 | 成功产物 |
|---|---|---|
| [cooking.food_v4](../../../cooking/food_v4/__main__.py) 与 [cooking.food_v4.film](../../../cooking/food_v4/film.py) | 试验用 `--config FILE --output DIR` 指定参数和新目录。渲染用 `--root DIR` 读取常规结果，`--preview` 仅生成预览。见[复算命令](../cutting/evolution/food-physics-v4.md#复算) | 试验生成 report.json、contacts.csv 和 trial.npz。录像写入 films/tofu_guard_v4.mp4 |
| [cooking.food](../../../cooking/food/__main__.py) | 默认平底土豆。单件用 `--food`，九件用 `--all`，双臂土豆用 `--arm`。独立改动用 `--compare FIELD=VALUE`。完整选项见[教程](../../../tutorials/cutting.md) | 新目录内独立试验表和曲线，双臂输出轨迹和 blade.csv |
| [cooking](../../../cooking/__main__.py) | `--height-mm 52`，`--segments 1` 可换 3，`--dual` 增加静止右臂，`--video`、`--view` 可同时选 | 单手一轮，报告和轨迹，可选 MP4 |
| [cooking.cutting](../../../cooking/cutting/__main__.py) | `--cycles` 取 1、2 或 3 默认 3，`--batch N` 取 1–16，`--replay DIR` 三选一。`--m6lite750`、`--guard-guided` 只用于新建双臂任务。后者自动选用 750，支持 `--stride-mm` 12–15，默认 12.75，每组三次退腕，切完三刀后移指一次 | 新建任务增加 display.xml。回放读取原目录 |
| [cooking.learning](../../../cooking/learning.py) | 默认录制示范、行为克隆、3 轮九刀策略搜索、落指补偿扫描并复测。可选 `--expert FILE` 复用示范或 `--policy FILE` 仅做九刀评估。默认 `--seed 26 --workers 4` | 新目录含训练记录与选择结果，评估模式写 evaluation.result.json |
| [cooking.retime](../../../cooking/retime.py) | 默认从 26 号参数学习时间分配，`--seed 26 --iterations 3 --population 8 --workers 4`，`--wide` 切换到探索范围 | 新建目录，保存基线、试验、训练记录和候选复测 |
| [cooking.ppo](../../../cooking/ppo.py) | 可选 PyTorch 训练入口。默认重新录制 27 号，或用 `--expert FILE` 复用指令。默认四轮、每轮十个样本、六个进程 | 网络、抽样、每轮策略与价值网络，满足筛选条件时输出 sample.json |
| [cooking.coupled](../../../cooking/coupled.py) | 请求 JSON 加 `--output DIR` 新建九刀仿真。用 `--greedy` 选择最大概率动作。无需训练依赖 | episode.json，成功时生成 evaluation 轨迹目录 |
| [cooking.touch](../../../cooking/touch.py) | 默认读取 28 号 sample.json，训练双输出网络再执行九刀。可用 `--model FILE` 跳过训练，`--request FILE` 更换 PPO 请求，`--seed N` 覆盖抽样种子，`--timing FILE` 覆盖动作时长，`--finger-transfer FILE` 单独配置左手换指轨迹，`--loaded-retreat-ms` 压缩组内两次退腕，`--follow-limit-mm-s` 配套调整刀面横向跟随速度上限 | touch.json、episode.json，完成时生成 evaluation 子目录 |
| [cooking.coordination](../../../cooking/coordination.py) | 必填 `--output DIR` 指向新目录。无模型时跑 34 号对照，`--train 5 --workers 10` 训练，`--model FILE` 推理。默认取最大概率，`--seed N` 改为抽样，`--samples K` 连续抽 K 次。仅评估时可用 `--base-seed N` 改底层种子 | [训练与评估产物](data-formats.md)，单次成功写 evaluation |
| [cooking.hand_speed](../../../cooking/hand_speed.py) | 给定回放目录读取三指速度，或用 `--inertia` 重建 30 号首次移指并比较两种模型 | 终端输出，惯量试验需 MCUT |
| [cooking.fastcut](../../../cooking/fastcut/__main__.py) | 不带模式执行 Isaac 16 片，`--benchmark` 执行七组计时，`--finish` 使用指定的已有目录 | 演示核验和 fastcut.mp4，或计时汇总 summary.json |

新建任务加 `--continuous` 自动启用 750 护指跟刀，并在每组三刀之间连续跟随。单用 `--guard-guided` 保留 22 号动作。回放按保存的轨迹播放，不能追加运动参数。

护指跟刀任务或其回放可用 `--contact-view` 输出三视角 contact.mp4，自带视频导出。已有同名文件会被拒绝，普通 `--video` 仍导出 demo.mp4。

通用 `--output DIR` 接收显式路径，相对路径以调用时工作目录为准。未指定时在 `local/research/experiments/` 产生含时间戳的新目录。切割的 `--replay` 禁止同时指定 `--output`，默认打开循环 Viewer，若仅加 `--video` 则在原目录编码并拒绝同名 demo.mp4。`--view --video` 先编码再打开窗口。单手入口没有 `--replay`。

**副作用**　Fastcut 的 `--finish` 不是只读操作。基准会重新写 summary.json，演示在缺少 MP4 时用帧重新编码，已有 MP4 时核对帧数。每次都要检查目录里实际保存的报告。失败时可能只创建了目录或不完整的录像。

[launch.sh](../../../cooking/fastcut/launch.sh) 是 Bash 脚本，接受 `demo` 或 `benchmark`，均需 `--output`。后者另有 `--shape`、`--count`、`--targets`、`--cuts`、`--workers`、`--batched-authoring`、`--template-authoring`。模板依赖批量提交。[series.sh](../../../cooking/fastcut/series.sh) 接收一个新目录，启动七个进程。直接运行这些脚本不会代替外层模块的最终汇总。内部 Python 文件有导入时执行或启动 SDK 的行为，勿作为普通库导入。
