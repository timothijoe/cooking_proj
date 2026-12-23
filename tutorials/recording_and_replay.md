# 看视频、查刀次、回放三维场景

本机桌面 `~/Desktop/土豆切割视频/` 按文件名排序有 01–20。离线页 `local/outputs/whole_potato/index.html` 收录 14 条。[完整索引](../docs/experiments.md) 注明各自来源。

## 只看成片

```bash
ffplay -an -loop 0 local/outputs/m6lite750_front/demo.mp4
```

空格暂停，F 全屏，Q 关闭。20 号固定正面微侧，19 号动作相同，机位更偏侧面。保留原机位时请选择 MP4。

## 交互查看

```bash
uv run --locked python -m cooking.cutting --replay local/outputs/m6lite750_front
```

需要图形桌面和被引用的网格。左键旋转、右键平移、滚轮缩放，关窗退出。该操作读取已有状态，机位按当前代码初始化。单手模式没有此参数。

## 在新目录重新编码

```bash
work=$(mktemp -d)
cp local/outputs/m6lite750_front/display.xml local/outputs/m6lite750_front/rollout.npz local/outputs/m6lite750_front/report.json "$work/"
MUJOCO_GL=egl uv run --locked python -m cooking.cutting --replay "$work" --video
ffprobe -v error -show_entries stream=width,height,nb_frames,duration "$work/demo.mp4"
```

预期 1280 × 840、946 帧。已有同名视频会被拒绝。临时目录不适合长期保留。编码中止用 Ctrl+C。

## 核对每刀切开的时刻

```bash
uv run --locked python - <<'PY'
import json
from pathlib import Path
p = Path("local/outputs/m6lite750_front")
for event in json.loads((p / "report.json").read_text())["events"]:
    print(round(event["time_s"], 2), event["pieces"])
PY
```

第一列是仿真秒，第二列为切后块数，应从 2 增加到 10。
