# 命令行契约

从仓库根目录执行。项目没有声明控制台脚本。`uv run --locked python -m` 后接下列模块。环境安装见[教程](../../../tutorials/environment_setup.md)。

| 模块 | 参数组合及默认值 | 成功产物 |
|---|---|---|
| [cooking](../../../cooking/__main__.py) | `--height-mm 52`，`--segments 1` 可换 3，`--dual` 增加静止右臂，`--video`、`--view` 可同时选 | 单手一轮，报告和轨迹，可选 MP4 |
| [cooking.cutting](../../../cooking/cutting/__main__.py) | `--cycles` 取 1、2 或 3 默认 3，`--batch N` 取 1–16，`--replay DIR` 三选一。`--m6lite750` 只能配新建双臂任务 | 新建任务增加 display.xml。回放读取原目录 |
| [cooking.fastcut](../../../cooking/fastcut/__main__.py) | 不带模式执行 Isaac 16 片，`--benchmark` 执行七组计时，`--finish` 使用指定的已有目录 | 演示核验和 fastcut.mp4，或计时汇总 summary.json |

通用 `--output DIR` 接收显式路径，相对路径以调用时工作目录为准。未指定时在 `local/outputs/` 产生含时间戳的新目录。切割的 `--replay` 禁止同时指定 `--output`，默认打开循环 Viewer，若仅加 `--video` 则在原目录编码并拒绝同名 demo.mp4。`--view --video` 先编码再打开窗口。单手入口没有 `--replay`。

**副作用**　Fastcut 的 `--finish` 不是只读操作。基准会重新写 summary.json，演示在缺少 MP4 时用帧重新编码，已有 MP4 时核对帧数。每次都要检查目录里实际保存的报告。失败时可能只创建了目录或不完整的录像。

[launch.sh](../../../cooking/fastcut/launch.sh) 是 Bash 脚本，接受 `demo` 或 `benchmark`，均需 `--output`。后者另有 `--shape`、`--count`、`--targets`、`--cuts`、`--workers`、`--batched-authoring`、`--template-authoring`。模板依赖批量提交。[series.sh](../../../cooking/fastcut/series.sh) 接收一个新目录，启动七个进程。直接运行这些脚本不会代替外层模块的最终汇总。内部 Python 文件有导入时执行或启动 SDK 的行为，勿作为普通库导入。
