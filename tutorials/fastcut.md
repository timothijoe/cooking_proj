# 16 片并行演示和计时

需要[独立 Isaac 环境](environment_setup.md)、MCUT 和兼容 GPU。录像会写入数百张图像。计时期间避免同时运行其他仿真。

```bash
uv run --locked python -m cooking.fastcut
uv run --locked python -m cooking.fastcut --benchmark
```

演示生成 `fastcut.mp4`。预期 12 秒，第 2.5、6.5 秒分别达到 32 和 48 块，第 9 秒松开夹具。报告包含两次 `asset_ready_ms`。基准依次运行七组，汇总在 `summary.json`，三组样本数为 30、30、10。播放流畅度不能代替耗时统计。

## 核验已有结果

基准汇总会写文件，下面在副本上运行。演示若有 MP4 会检查帧数，若没有则尝试从 JPEG 编码并写回原实验目录。

```bash
scratch=$(mktemp -d)
cp -a local/research/experiments/fastcut/latency "$scratch/latency"
uv run --locked python -m cooking.fastcut --benchmark --finish --output "$scratch/latency"
uv run --locked python -m cooking.fastcut --finish --output local/research/experiments/fastcut/demo16
```

## 小规模检查

```bash
trial=$(mktemp -d)
bash cooking/fastcut/launch.sh benchmark --output "$trial/check" --count 4 --targets 2 --cuts 2 --workers 2 --batched-authoring --template-authoring
```

报告的 final_bodies 应为 8。中断用 Ctrl+C，核对各子进程和分组日志。目录不完整时不要继续汇总。见[排查表](troubleshooting.md)。
