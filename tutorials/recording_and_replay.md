# 看视频、查刀次、回放三维场景

本机桌面 `~/Desktop/土豆切割视频/` 按文件名排序有 01–35。离线页 `local/research/experiments/whole_potato/index.html` 收录 14 条。[完整索引](../docs/experiments.md) 注明各自来源。

## 比较逐刀调速和原有节拍

按 Q 退出当前视频后再播放下一段。以下依次为 35a 末轮策略、35 号训练样本、34 号速度对照。

```bash
ffplay -an -loop 0 local/research/experiments/greedy35_5/evaluation/contact.mp4
ffplay -an -loop 0 local/research/experiments/recheck35/evaluation/contact.mp4
ffplay -an -loop 0 local/research/experiments/knife34/evaluation/contact.mp4
```

35a 重点看第三刀到第四刀、第六刀到第七刀。两次换组间隔均为 1.84 秒，组内为 1.82 秒。金圈显示几何接触，护具受力占比另见[复测结果](../docs/agent/cutting/chronicles/2026-12-24-coordination.md)。需要对照真人手势时打开[本地动作资料库](../docs/agent/replay/chronicles/2026-12-24-motion-library.md)。

## 看刀面和护指器的接触

24 号连续跟刀用 `ffplay -an -loop 0 local/research/experiments/m6lite750_flow24/contact.mp4`。重点看第 7–13 秒的两次组内衔接，第三刀后才让位。

播放 23 号用 `ffplay -an -loop 0 local/research/experiments/m6lite750_anchor22_4.25/contact.mp4`。左边沿刀身看，右上保留全景，右下看俯视。青绿色为护指器，金圈标出回放帧的几何接触。第 6–8 秒可观察第一刀。

用 22 号记录重新生成三视角视频时，先复制到新目录，避免同名文件冲突。

```bash
work=$(mktemp -d)
cp local/research/experiments/m6lite750_anchor22_4.25/{report.json,rollout.npz,display.xml} "$work/"
MUJOCO_GL=egl uv run --locked python -m cooking.cutting --replay "$work" --contact-view
```

## 只看成片

22 号三次退腕后移指可用 `ffplay -an -loop 0 local/research/experiments/m6lite750_anchor22_4.25/demo.mp4`。以下以 20 号基线为例。

```bash
ffplay -an -loop 0 local/research/experiments/m6lite750_front/demo.mp4
```

空格暂停，F 全屏，Q 关闭。20 号固定正面微侧，19 号动作相同，机位更偏侧面。保留原机位时请选择 MP4。

## 交互查看

```bash
uv run --locked python -m cooking.cutting --replay local/research/experiments/m6lite750_front
```

需要图形桌面和被引用的网格。左键旋转、右键平移、滚轮缩放，关窗退出。该操作读取已有状态，机位按当前代码初始化。单手模式没有此参数。

## 在新目录重新编码

```bash
work=$(mktemp -d)
cp local/research/experiments/m6lite750_front/display.xml local/research/experiments/m6lite750_front/rollout.npz local/research/experiments/m6lite750_front/report.json "$work/"
MUJOCO_GL=egl uv run --locked python -m cooking.cutting --replay "$work" --video
ffprobe -v error -show_entries stream=width,height,nb_frames,duration "$work/demo.mp4"
```

预期 1280 × 840、946 帧。已有同名视频会被拒绝。临时目录不适合长期保留。编码中止用 Ctrl+C。

## 核对每刀切开的时刻

```bash
uv run --locked python - <<'PY'
import json
from pathlib import Path
p = Path("local/research/experiments/m6lite750_front")
for event in json.loads((p / "report.json").read_text())["events"]:
    print(round(event["time_s"], 2), event["pieces"])
PY
```

第一列是仿真秒，第二列为切后块数，应从 2 增加到 10。
