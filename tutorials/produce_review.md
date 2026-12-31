# 右手倒手 · 2026-12-31 跨机复算

## 换机先选一个包

Git 分支包含代码、文档和汇总表。逐帧记录、原片和模型另存于原机项目的 `local/transfer/`，只需在可信设备间复制下列一个包。

- **继续分析推荐** `analysis_plus_20261231/wuji_analysis_20261231.zip`（2.48 GB）。已合并当天的果蔬复算资料，并补充历史真机记录、手型和抬指实验轨迹、海绵对照及研究基线。解压后先看 `START_HERE.md`，用 `inventory.csv` 查找文件。土豆终端日志包含 17:16:32 的断开告警，断电前版本在 `extra/`。收尾通信事件不计入倒手轮次。
- **只复算当天果蔬试验** 可选 `wuji_produce_review_20261231.zip`（约 104 MiB）。该快照早于断电，包含同一组复算输入。

两个包都可在新目录独立解压。进入解压后的同名目录运行下面的命令，不要覆盖 Git 工作区。包内 `snapshot.json` 记录打包时的基础提交和工作区来源。包内含现场原片、设备标识与网络地址。

精选包 SHA-256 为 `454fe37c2aead4b63aa419dd29b2cb18f43b158cc94addbc35605707ca2c7fa8`。若同时复制了同名校验文件，可在 ZIP 所在目录运行 `sha256sum -c wuji_analysis_20261231.zip.sha256`。

## 只看结论

直接打开以下文件，不需要安装软件环境。

1. [交接与负载核查](docs/agent/simulation/chronicles/2026-12-31-produce-load.md)记录当天过程、异常、限幅检查和待验证事项。
2. [三指对照](docs/agent/simulation/chronicles/2026-12-31-potato-real.md) · [对照图](docs/agent/simulation/chronicles/orange-v5b/real-1650.png) · [逐轮支撑表](docs/agent/simulation/chronicles/orange-v5b/real-1650.csv) · [角度表](docs/agent/simulation/chronicles/orange-v5b/angle-audit-1650.csv)。
3. [橘子原记录](docs/agent/simulation/chronicles/2026-12-31-orange-real.md) · [果蔬样本](manifests/produce/README.md) · [仿真对比](docs/agent/simulation/chronicles/2026-12-31-orange-roll.md)。

## 从原始记录复算

推荐 Python 3.12。终端工作目录为包根目录。第一步只用标准库，环境安装需要能访问 Python 软件源。验证和分析阶段无需网络、ROS、厂家 SDK、相机、手柄或机器人。不要启动硬件入口。

```bash
python3.12 tools/produce_review.py --verify
python3.12 -m venv .venv
.venv/bin/python -m pip install -r requirements-produce-review.txt
.venv/bin/python tools/produce_review.py
.venv/bin/python tools/produce_video_review.py
```

Windows PowerShell 中前两行的 `python3.12` 换成 `py -3.12`，其余行的 `.venv/bin/python` 换成 `.\.venv\Scripts\python.exe`。建议解压到较短的路径。实际验收平台为 Linux x86-64、Python 3.12.3。若无法安装图形库或视频依赖，可先阅读已归档的图表与统计。

- `--verify` 逐文件核对 `SHA256SUMS`。如果不通过，先重新复制原包，勿用缺失数据补零。保留原包不修改，在副本上做新实验。
- 不带参数运行 `tools/produce_review.py` 时，脚本在 `results/` 重算支撑 42 行、关节 45 行，分别与上面的两张归档表核对，成功显示两次 MATCH。数值绝对容差 0.00001，兼容浮点差异。另输出 `overall.csv`、`descent.csv`。土豆八轮 1662 帧，合计退腕 39.982 mm。橘子三轮 661 帧，合计 14.994 mm。
- 视频脚本输出 `results/video.csv`，以首 15 帧中位数为零点，显示末 15 帧相对位移。三段原片分别为 289、181、446 帧。特征坐标固定在本次竖屏画面，换机位或裁剪后需要重新选点。复算时橘子为 (+1.92,+0.01) px，旧版为 (+1.86,+0.11) px。[原像素轨迹](docs/agent/simulation/chronicles/orange-v5b/mandarin-1606-pixels.csv)留作复核。两段土豆约为 (+0.35,+0.68)、(−0.07,+0.45) px。解码和跟踪结果可能存在亚像素差异，画面位移无法换算受力。

## 记录对照表

项目相对路径 `local/research/recordings/omi_right/` 收录当日上海时间修改的 137 个顶层 JSON、JSONL、CSV 与日志文件。下表中序号为文件名末尾时间戳，完整映射见 `tools/produce_review.py` 的 RUNS。原始文件中的绝对路径仅用于追溯，不需要在新机创建同名用户。时间戳 `host_ns` 按纳秒，关节角按弧度，末端位置按毫米。

| 分组 | 含义 | X 记录序号 | 用法 |
|---|---|---|---|
| A | 15:58 悬空第 6 轮 | 1798703888203396465 | 早期基线 |
| B | 16:38 悬空第 1、2 轮 | 1798706297443393910 | 近期基线，虽然文件名含 fruit，现场是悬空 |
| O | 16:06 橘子第 7～9 轮 | 1798704406803388059 | 3 轮 |
| P | 16:50 土豆第 3～10 轮 | 1798707015843375679 | 8 轮，前两轮来自 B |

- 16:21 首次土豆单轮与 16:27 超时中止的记录单独保留，两者均未混入 P。视频在 `videos/`，文件名时间为保存标记。160918 对应 O，162235 对应首次土豆，165235 约覆盖 P 的前五轮。时间轴没有硬件同步。
- A 预摆取配对的实际值和目标值，调高取末次预摆目标，X 逐轮用实测减前一帧下发目标。每轮首帧以同次预摆末目标补齐。指腹高度来自右手 URDF、网格、实测法兰和固定安装变换。高度残差扣除 A 或 B，不能把负值认作离面距离。新试验要更新映射、检查设备与模型版本、重新采空载基线，并单独指定新结果和对照表。
- `diagnostics/` 仅含 16 时段 SDK 与错误事件的日志行。没有连续记录手指电流、温度、压力、接触面积或每个等待时段，无法事后恢复。没有验证指部允许受力或连续承载。
- `local/essential/` 含右手模型和两件 GLB。`local/research/experiments/` 含橘子固定球面与自由滚动主实验，含两种视角视频。控制源码和历史文档用于查阅。本包不包含厂商运行库、完整仿真工作站和其他历史大文件，旧文档可能引用包外资源。复算只需要本页所列命令。
