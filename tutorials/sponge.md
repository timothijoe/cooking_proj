# 海绵 V1 压缩与回弹

在项目根用 Python 3.11 建独立环境。切菜用的 MuJoCo 3.10 不支持本模型的 discrete 积分器，请保留原来的 .venv。开发机已安装海绵环境，可从第二段开始。

```bash
uv venv --python 3.11 local/runtime/sponge_v1
uv pip install --python local/runtime/sponge_v1/bin/python -r requirements-sponge.txt
```

## 复验

```bash
python3 -m cooking.sponge reproduce --jobs 2
```

入口自动调用 `local/runtime/sponge_v1/bin/python`。四组实验采用 CPU，默认写入 `local/research/experiments/sponge_v1/` 下的新目录。传 `--output` 可指定尚不存在的目录。Ctrl+C 可中止，已写入的部分结果不要用于验收。

- 看到 PASS 后检查 validation.json。每种工况的两个 trace_sha256_matches 依次对应 0.5 ms 和 0.25 ms。数值回归通过但哈希不同时，仍需排查版本与浮点差异。
- 每个子目录包含 model.xml、trace.csv、trajectory.npz、summary.json。均布压力通过脚本逐步施加，单独打开 XML 不会自动加载。
- 重新计算指定载荷或导出并排视频可用下列命令。渲染需 EGL、FFmpeg 和 Noto Sans CJK 字体。

```bash
python3 -m cooking.sponge uniform --levels 0.5 1 1.5 --young 12000
python3 -m cooking.sponge local --levels 0.7 1.4 2.4 --dt 0.00025
# run 为 reproduce 打印的完整路径
python3 -m cooking.sponge render "$run" --output local/media/videos/sponge_v1/replay_01
```

本机[复验视频](../local/media/videos/sponge_v1/reproduction_20261228/pressure.mp4)为 8 倍慢放。左侧均压输入单位 kPa，右侧圆头输入单位 N，右侧画面显示模拟接触力。可另看[交接原片](../local/media/videos/sponge_v1/sponge.mp4)。

## 接入实测记录

按[空表头](../manifests/sponge_measurements.csv)为每次试验单独建 CSV。先记录样品编号、干湿状态、质量、自由尺寸、接触工具几何、传感器零点和时间同步方式。实测原件保存在 `local/research/recordings/sponge_v1/`，保留独立重复试验用于验证。

| 列 | 含义 |
|---|---|
| mode | 整面对应 uniform，半径 25 mm 的圆头对应 local。一次只比较同一工况 |
| s | 从试验开始计的秒数，严格递增，所有通道已同步 |
| phase | rest、hold1、hold2、hold3、recovered，按顺序排列。过渡段可标 load 和 release |
| normal_N | 已扣除非接触偏置的法向净力，压缩方向为正。不能代填电机指令 |
| center_mm | 同时刻海绵中心上下表面的垂直距离，单位毫米。不能代填压头行程 |

```bash
python3 -m cooking.sponge compare "$run/uniform/summary.json" local/research/recordings/sponge_v1/trial_01.csv
```

程序按各阶段末 25 ms 取样本均值，每阶段应覆盖至少 25 ms 且窗口内至少两点。压缩量分别以该次静置厚度归零，误差为仿真减实测。比较前核对加载速度、保压时间及两侧实际力。不同步、不同压头或载荷不匹配会混入系统误差。程序不会自动拟合材料或启动设备。

## 旧版换机

从 `local/transfer/sponge_v1/` 复制所需的增量和同名校验文件，并更新源码。已安装初版 core 的机器使用以下命令。将 pack 设为收到的目录绝对路径。先看预演结果，确认后再执行更新。

```bash
python3 tools/asset_versions.py status
python3 tools/asset_versions.py apply "$pack/core_6780cb7ae287_1aebf818ae80.tar.gz"
python3 tools/asset_versions.py apply "$pack/core_6780cb7ae287_1aebf818ae80.tar.gz" --execute
```

只跑本实验不需要其他包。若已安装初版 extended，可用同样方式应用 `extended_18be23a374ad_67e136213ffd.tar.gz`。单独恢复封存的曲线、报告与轨迹用 `python3 tools/local_bundle.py restore "$pack/sponge_data_v1.tar.gz"`。已从更新后的全量包还原同名文件时跳过。详见[增量规则](asset_updates.md)。
