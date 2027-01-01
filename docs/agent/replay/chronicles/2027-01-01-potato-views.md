# 2027-01-01 · B 调力版的双视角与三视角

[感知交接](../../../perception-handoff.md) · [机位与裁切](../evolution/display.md#土豆五刀机位) · [原始双视角](../../../../local/media/videos/potato_force_b_v2/center/potato-5.mp4) · [历史左刀九刀](../evolution/display.md#左刀三视角)

复用居中、严格模式的 B 方案五刀。保留旧文件与原两个画面的镜头角度。第一版俯拍中砧板和切片过曝，改为仅调整正交俯视的灯光。机位试拍检查换指、第三刀切断及片尾，最终生成下列三个同步回放。

| 文件 | 画幅 | 用途 |
|---|---|---|
| [dual.mp4](../../../../local/media/videos/potato_force_b_v2/views/dual.mp4) | 1600×900 | 命名双视角，保留模拟接触力和调力偏置 |
| [dynamic.mp4](../../../../local/media/videos/potato_force_b_v2/views/dynamic.mp4) | 1600×1060 | 保留两个原画面，增加俯视和刀位标尺 |
| [fixed.mp4](../../../../local/media/videos/potato_force_b_v2/views/fixed.mp4) | 1600×1060 | 正交侧视、双手全景、正交俯视始终固定 |
| [frames.csv](../../../../local/media/videos/potato_force_b_v2/views/frames.csv) · [cameras.json](../../../../local/media/videos/potato_force_b_v2/views/cameras.json) | 446 个视频帧、6 套相机参数 | 播放时刻、控制采样、阶段、特写机位、护板显示开关、换指组及已切刀数。配套记录四个输入文件的 SHA-256 |

## 从本机记录重绘

需要[原版模型与环境](../../cutting/chronicles/2026-12-31-potato-guard.md#复算)、[B 方案记录](../../cutting/chronicles/2027-01-01-potato-force-b.md)和当前工作树。渲染只运行运动学回放，不调用硬件。省略 --view-pack 可走原先单片输出路径。只试拍可在末尾再加 --preview。FFmpeg 使用 -n，复算请用新目录。

```bash
unset COOKING_OMI_HARDWARE
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 MUJOCO_GL=egl
export PYTHONPATH=.:local/research/experiments/produce_review_20261231/deps:local/runtime/learning/food_v2_deps:local/runtime/real2sim_deps
src=local/research/experiments/potato_force_b_v2/p4/0,0,0
out=$(mktemp -d local/media/videos/potato_force_b_v2/views.XXXXXXXX)
.venv/bin/python -m tools.potato_cut_video "$src" "$out" --view-pack
.venv/bin/python -m pytest -q tests/test_potato_views.py tests/test_potato_force.py tests/test_potato_free.py tests/test_potato_cut.py tests/test_wrist_sync.py
```

注意固定视角仍有橙色甲盖和字幕，换指时仅动作特写窗口隐藏护板。frames.csv 的 detail_guard_visible 是显示开关，不能判定真实可见性或有无接触。成片不含深度和分割真值。

## 验收

三段成片均为 50 fps、446 帧、8.92 秒。FFprobe 已逐帧解码。核对全部 446 行的采样、阶段、时间和护板显示字段，五个切断事件对应零基帧 123、199、275、351、427。四个输入文件的哈希与 cameras.json 一致。回放、调力、切割与腕指离线测试共 36 项通过。当前成片为仿真双手全景，历史 Isaac 双臂九刀仍有独立入口。
