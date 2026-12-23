# 重做九刀或批量切块

## 20 号固定全景

先准备 [750 资源](../manifests/README.md)、MCUT 和离屏渲染。第一次装配会写入刀具的纹理和 OBJ。先试一轮，再生成三轮视频。

```bash
uv run --locked python -m cooking.cutting --m6lite750 --cycles 1
MUJOCO_GL=egl uv run --locked python -m cooking.cutting --m6lite750 --cycles 3 --video
```

一轮应得三刀四块，三轮九刀十块。检查新目录中 `report.json` 的 success、assembly、cuts、pieces，以及 events 逐次增加的块数。打开 `demo.mp4`，检查两肩到手腕是否完整入画，左手护具是否随中指运动，右手掌心是否斜向下，双肘是否一直向外。这个场景采用固定握持。

## 其他任务

```bash
uv run --locked python -m cooking.cutting --cycles 1
uv run --locked python -m cooking.cutting --batch 16
```

第一条使用 M6-S 和右臂简化刀具，需要基础模型。第二条为预摆夹具，只需 MCUT 和基础 Python 环境，预期 16 → 32 → 48 块。`--batch` 不与 `--cycles` 或 `--m6lite750` 合用。

加入 `--view` 在运算后循环播放，关闭窗口结束。Ctrl+C 可中止计算。若发生支撑丢失、刀手间隙不足或未切透，请保存终端日志，改用新目录。失败可能早于报告写出。
