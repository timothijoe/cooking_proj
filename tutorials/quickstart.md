# 第一次倒手

先完成[环境检查](environment_setup.md)。无窗口计算只需基础模型和 Python 环境。

```bash
uv run --locked python -m cooking
```

终端打印目录和结果。预期 success 为 true、failed 为空、最后阶段为 HOLD。输出包含 report.json 和 rollout.npz。若想看动作，在有桌面的终端运行下面的命令，会重新计算一轮。

```bash
uv run --locked python -m cooking --view
```

看下降、三指按稳、指尖固定退腕、抬指和重新落稳。计算阶段 Ctrl+C 中止，Viewer 关窗退出。失败时查看[排查表](troubleshooting.md)。

[下一步换高度](simulation.md) · [直接看成片](recording_and_replay.md)
