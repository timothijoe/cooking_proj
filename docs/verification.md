# 基线与证据

## 2027-01-01 · 切片、感知和双机互传

本次收集 1,088 项离线测试。整套单进程运行中途终止，随后分 90 批完整重跑，按文件核对收集数与通过数，1,088 项全部通过。测试环境为项目 .venv、MuJoCo EGL 软件渲染及独立海绵环境，未使能设备。

- [带刀 B 方案](agent/cutting/chronicles/2027-01-01-potato-force-b.md)保留 19 种摆放的中止与通过结果。[无刀专家](agent/simulation/chronicles/2026-12-31-potato-expert.md)另用七组轨迹和空载反例。两者输入与验收口径不同。
- [无名指复核](agent/simulation/chronicles/2027-01-01-ring-real2sim.md)和[甲盖显示配准](agent/replay/chronicles/2027-01-01-golden-replay.md)分别回答接触几何与外观问题。复查本机结果表和两个 299 帧视频。没有实机切菜或真实逐指测力验收。
- [本机标记](agent/assets/chronicles/2027-01-01-asset-mark.md)与三层目录逐一匹配，标记 ZIP 通过 SHA-256 检验。runtime.sha256 中 120 个基线文件和本次居中回放额外 43 项检验通过。两机比较与往返增量通过临时目录验证。对端机器尚未实测。
- [恢复范围](agent/assets/chronicles/2027-01-01-cleanup.md)保留两次副本清理、成片和历史复算的说明。新增文档的文件路径与章节锚点已在本机核对。本机没有的原机 E2、左手握刀录像及部分海绵对照素材已标出。Git 不携带 local、vendor 和环境。

[B 调力五刀三视角验收](agent/replay/chronicles/2027-01-01-potato-views.md#验收)覆盖三段 446 帧录像、帧表、切断事件与输入文件核验。[感知接手与数据限制](perception-handoff.md)

[右手倒手 Real2Sim 离线验收](real2sim-handoff.md)覆盖果蔬日志、时间对齐、指甲投影和手套几何。[八轮实测与模型对照](agent/simulation/chronicles/2026-12-31-potato-real2sim.md)记录不同网格下的间隙和 V3 独立动力学结果，尚无逐指承重实测。

[Wuji 2 右手遥操作离线复核](agent/simulation/chronicles/2026-12-30-wuji2-teleop.md)覆盖 18 条平移、6 条旋转中心对照和 10 条固定指尖换轴轨迹。限悬空运动学。

[海绵 V1 数值回归](agent/simulation/chronicles/2026-12-28-sponge.md)覆盖整面均压与球头局部接触。实测校准和真机联动仍未验收。

[Version 02 本机复验](agent/assets/chronicles/2026-12-28-restore.md)记录双仿真与腕指回放。[空目录复验](agent/assets/chronicles/2026-12-28-bundles.md)核对主包独立运行与四包合并。[TJ 资产对照](agent/assets/chronicles/2026-12-28-essential-diff.md)按相对路径和 SHA-256 检查原始文件、新增模型与重复内容。

[灵巧手腕指协同离线复核](agent/replay/chronicles/omi-wrist-2026-12-27.md)涵盖 13,146 个采样点。[指标定义与适用范围](agent/replay/evolution/omi-wrist.md)区分腕部跟踪、手指动力学和模型推算的指尖偏差。

[核心资源分层后的本地仿真与异目录复验](agent/assets/chronicles/resource-layout-2026-12-27.md)覆盖 43 号、豆腐 V4、Isaac 两刀、左刀重定向与 V7 加载。

## 左刀九刀验收

下表保留 2026-12-27 原机 `run-20261227-212426` 的结果。此节文件链接指向 12 月 28 日同一刀路的复验文件，见[本机报告](../local/research/experiments/wuji21-symmetric/run-20261228-001101/report.json)。[源码及输入归档](agent/interfaces/local-resources.md#左刀九刀归档)记录未提交脚本。此次整理复核已有产物，未重跑 Isaac。

| 核验项 | 保留版结果 |
|---|---|
| 分工与换位 | 左 Wuji1 持刀，右 Wuji2.2 倒手 3 次，每次三指的 ΔY 均 < −5 mm。`sweep_mm=0`。 |
| 切断 | 从 0 计帧，依次为 163、207、250、296、340、384、429、473、517。切面 Y 依次为 54.80、50.12、46.89、41.85、36.92、33.55、28.63、23.32、20.05 mm。 |
| 几何与倾倒 | 9 片加 1 块余料，网格均闭合，相对体积误差 < 10⁻⁶。每片末帧位移 > 5 mm，倾角 ≥ 60° 且在板内。见[判据与局限](agent/fastcut/evolution/natural-tilt.md)。 |
| 护指器 | [交点记录](../local/research/experiments/wuji21-symmetric/run-20261228-001101/guard_contact.json)有 199 个非空主片样本，9 个切断帧全部非空。 |
| 录像 | [八段 MP4](agent/replay/evolution/display.md#左刀三视角)均由 FFmpeg 完整解码至 `progress=end`。全景调整前后对照 `run-20261227-211443`，刚体轨迹与 A 点 JSON 分别逐字节相同。 |

[运行日志](../local/research/experiments/wuji21-symmetric/run-20261228-001101.log)有插值缺相邻样本、删除旧碰撞体使 PhysX 张量视图失效的警告。脚本在切分后重建刀具视图并检查逐帧刚体数和位姿有效性。原机归档时 32 项 SHA-256 一致，九片从生成帧到第 549 帧的位姿记录均连续。证据覆盖单样本仿真和离线回放。没有 GUI 操作、真机运动、握刀力闭环或跨样本成功率验证。

## 20 号保存点

- 上海时间 2026-12-24，分支 `chop_wok_version_01_branch`。基线 `2cc5bdb5c4587692d12b22ea5c01dbd439fa8c70` 只跟踪原三文件。整理时实现尚未提交，随后 20 号基线以 `fc61500` 提交并推送。文档编写前的独立保存点是 `../bak/chop_wok_20_20261224_0216/`。
- `work/` 包含源码、本机模型和实验数据。`source.tar.gz` 覆盖当时 Git 已跟踪和未忽略的新文件，已与源逐项比较。`history.bundle` 仅保存 HEAD 可达历史。`SHA256SUMS` 和 `files.sha256` 分别验证归档及 work 内 5,503 个实体文件。另行保留软链接，未将外部运行时、帧目录目标或虚拟环境打包。
- `verify/` 保存整理期间的独立检查，位于 work 之外。[恢复方法](../tutorials/restore.md) · [带哈希的基线清单](../manifests/checkpoint.json)

## 实际复验

| 检查 | 结果 |
|---|---|
| 快照 | bundle 验证、归档比较、完整 SHA-256 清单通过 |
| 当前工作树 | Python 3.12.7、MuJoCo 3.10.0、NumPy 2.5.5。`uv run --locked pytest -q` 共 13 项通过，40.86 s。`verify/tests.log` |
| 独立模型路径 | 用原项目解释器在快照 work 中取消资源变量覆盖，`python -m cooking.cutting --m6lite750 --cycles 3` 重算到 `verify/nine` |
| 复算对比 | 成功，37.83 s，9 刀 10 块。对 20 号 phase、time_s、qpos、qvel、poses、names、loads_n 用 `numpy.array_equal` 检查，全相等。`verify/compare.json` |
| 19、20 | 对应的 report.json、rollout.npz、display.xml 和 grip_check.json 分别同哈希，视频哈希不同。20 号为 946 帧、25 fps、37.84 s |
| 接口 | 三个模块及 Isaac 两个脚本的 help 可读，Shell 入口语法通过。独立环境为 Python 3.11.13 |
| 视频和性能 | 桌面 20 份文件分别与来源匹配。Isaac 原始 70 事件统计见[性能](agent/fastcut/evolution/latency.md)，本轮只重读报告 |

运动学、单手、分裂、750、批量与缓存检查分别见 [simulation](../tests/test_simulation.py)、[cutting](../tests/test_cutting.py)、[mixed hands](../tests/test_m6lite750.py) 和 [fastcut](../tests/test_fastcut.py)。自动测试中的 750 是一轮三刀，完整九刀有单独的重算证据。当前版本用固定机位观察的最终效果仍需操作者判断。

## 判读规则

文件存在只证明已接收。静态检查和导入不代表运行。自动测试仅覆盖断言。无窗口计算需保留报告和数据。视频解码、桌面窗口可见、人工观察认可分别记录。无显示服务的终端曾触发 GLFW 初始化失败，不能把这次调用记成 Viewer 通过。SDK 只读、dry-run 和真实运动属于不同级别，本项目均未执行。外部旧工程另列[证据](experiments.md)。

整理期间一次示例命令意外执行，日志及额外结果隔离在 `verify/tutorial-run`。复原 CMake 缓存后将工作树 local 与初始快照按内容和链接比较，排除 Python 缓存后无差异。该试跑不计入版本基线。

## 22 号三次退腕后移指

2026-12-24 在同一台机器复算。命令见[教程](../tutorials/cutting.md)。下表使用 `local/research/experiments/m6lite750_anchor22_*` 中的 report.json。目录后缀为换位目标除以三，首刀端头不计入八个相邻切面间距。

| 每组指尖换位目标 | 目录后缀 | 九刀最大指尖漂移 | 土豆中心线间距范围 | 入料下刀阶段刀面受力占比 |
|---|---|---|---|---|
| 12 mm | 4 | 0.959 mm | 2.90–4.85 mm | 97.4% |
| 12.75 mm | 4.25 | 0.554 mm | 3.59–4.30 mm | 96.6% |
| 15 mm | 5 | 0.554 mm | 3.59–6.04 mm | 97.0% |

选择 12.75 mm 用于 22 号。九刀十块，仿真 51.99 s，全景视频 1,300 帧。每组分割时腕部累计后退约 4.6、9.3、14.0 mm。最小刀手 Y 间隙 4.47 mm，已排除护指器。护指器法向力峰值 1.45 N。第一次移指在 17.13 s，随后在 33.16 s 和 49.11 s。间距精度仍有限，尤其换位后第一刀。不能从仿真结果推断真机可用性。

[护指接触与倒手回归](../tests/test_guided.py)覆盖连续三刀、支撑、接触、抬指先后、护指器位置扰动和参数范围。

最终工作树执行 `uv run --locked pytest -q`，15 项通过。用 `uv run --locked python -m cooking.cutting --guard-guided --output runs/anchor22_verify` 独立复算默认九刀，report.json 和 rollout.npz 与 22 号对应文件逐字节一致。复算目录已存在时请改用新目录。

## 23 号三视角展示版本

2026-12-24 复核[阶段版本](agent/replay/chronicles/2026-12-24-version-23.md)。目录为 `local/research/experiments/m6lite750_anchor22_4.25/`。22 号全景与 23 号三视角共用以下三份输入，各自与 `local/research/experiments/anchor22_verify/` 下已有的独立复算文件逐字节相同。

| 输入文件 | SHA-256 |
|---|---|
| display.xml | `d02fae657bf54fd3ab64fc38542984f2befb2263577c0ee3773006e02e7623ab` |
| rollout.npz | `b82a7b3cd673c0ea69639eeaf656f8add67fe794f9ec3b8117212dfdaf12558a` |
| report.json | `19e1791688692142d0c364181d83a4f5a3e3aa5299754999776b7088e3518394` |

- **成片**　contact.mp4 为 1600 × 1020，25 fps，解码得到 1,300 帧，时长 52.00 s。22、23 号分别与[视频清单](../manifests/videos.json)的 SHA-256 及桌面副本一致。
- **回放几何**　按[渲染采样规则](agent/replay/evolution/display.md)逐帧恢复姿态，416 帧有刀面和护指器的几何接触。首刀从 5.96 s 到 7.88 s 之间有 45 帧检测到接触。同一帧的多个点只计一次。
- **仿真受力**　汇总九刀 events 的 contact_samples 和 in_stock_samples。刃口进入截面后的下刀阶段共 3,388 个物理子步，3,272 个测得正向法向力，占 96.6%。这个窗口排除了对齐、提刀和移指，和全片帧数的统计范围不同。
- **源码范围**　记录时 HEAD 为 `fc61500`。下列命令对工作树中 cooking 下所有 Python 源文件的校验清单取 SHA-256，结果为 `c2b270f4789a769d62d9881025ffa2df3655df333b93e75321aacc48524dfdc6`。该值可核对本地源码，恢复实现仍需对应文件。

```bash
find cooking -type f -name '*.py' -print0 | LC_ALL=C sort -z | xargs -0 sha256sum | sha256sum
```

## 24 号连续跟刀

`uv run --locked python -m cooking.cutting --continuous --contact-view` 对应本机 `local/research/experiments/m6lite750_flow24/`。九刀十块。三视角视频 1,048 帧、25 fps、41.92 s，桌面副本与来源一致。用两个版本的 display.xml 与 rollout.npz 逐帧恢复刃口和护指器位置，独立复算六段衔接的最大反向位移和间隙，与 24 号报告吻合。[对比数据与时间窗口](agent/cutting/chronicles/2026-12-24-continuous.md)。

`uv run --locked pytest -q` 共 16 项通过。新增回归检查第一次和第二次提刀后连续跟随、第三刀后高位让刀、三指支撑、刀面重新接触与组内反向位移。未验证其他食材和真机。

## 25 号学习可行性

[学习实验结果](agent/cutting/chronicles/2026-12-24-learning.md)使用 24 号场景，未连接真机。按阶段运行了示范录制、拟合、策略搜索、候选复测和结果汇总。用最终的 `--policy` 入口加载 `local/research/experiments/learning25/selected.json`，重算的 rollout.npz 与 24 号逐字节一致。相同场景上的重复验证不能推断独立工况下的成功率。

`uv run --locked pytest -q` 共 19 项通过。新增测试覆盖独立示例的参数拟合与数据切分、回报对采样分布的影响、速度与误差筛选。25 号视频为最快候选的三视角回放，959 帧、25 fps、38.36 s。候选仿真用时 38.34 s。桌面副本已按内容比对。

## 26 号定节拍复算

按[26 号实验记录](agent/cutting/chronicles/2026-12-24-cadence.md)分阶段汇总。策略搜索保存在 `local/research/experiments/learning26/`，标定原始数据在 `local/research/experiments/learn26pilot/`。通过 `--policy manifests/cadence26.json` 重新运行的 `cadence26/evaluation/rollout.npz` 与标定入选轨迹逐字节一致。未对其余候选全部重复运行。

从记录中分别提取 CUT_DOWN 的首帧和 SPLIT 事件。两者均有九个时刻，各自八个间隔均为 3.75 s。每刀下行 105 个控制步，含底部保持。第一次换指从 15.63 s 开始，重新落指后第 4 刀于 17.33 s 开始下降、18.37 s 切开。三次 RELEASE_MOVE 中刃口最低点距台面约 84 mm。视频为 973 帧、25 fps、38.92 s，仿真时间为 38.90 s。仅同场景复算，无法外推到其他尺寸或真机。

## 27 号动作提速

[时间参数学习记录](agent/cutting/chronicles/2026-12-24-retime.md)使用两批完整九刀搜索。原始记录在 `local/research/experiments/learning27/` 和 `local/research/experiments/retime27/`。按记录的采样种子与真实试验回报复算，策略分布和训练记录一致。首选参数单独重算的九刀指标与训练记录一致，轨迹保存于 `local/research/experiments/fast27a/evaluation/`。原速视频 835 帧、25 fps、33.40 s，桌面副本已逐字节比对。

SPLIT 时刻为 6.85、9.99、13.13、16.27、19.41、22.55、25.69、28.83、31.97 秒。每组第三刀之后移指。最大指尖漂移 0.556 mm，组内最大回撤 0.0224 mm。没有跨食材、跨设备或真机验证。

## 27 号保存点与 28 号实验

27 号[本地快照](agent/replay/chronicles/2026-12-24-checkpoint27.md)约 420 MB。Git bundle 和清单校验通过。work 内共 1,569 个文件，独立加载 54 轴模型、3,346 条轨迹记录与快照的 MCUT 共享库。

28 号[主实验](agent/cutting/chronicles/2026-12-24-residual-ppo.md)在 `local/research/experiments/learning28/`。用 PyTorch 2.14.1+cpu 重算两张模仿网络，并按原始观测、行动和回报重放四轮 PPO 更新，导出的权重逐项一致。独立复算入选样本至 `local/research/experiments/retest28/sample/`，轨迹与 round1/9 相同。十个额外种子为 53000–53009。入选视频为 826 帧、25 fps、33.04 s，与桌面副本一致。

两个独立的辅助试验未用于主实验样本选择。加快升降的 `ppo28b` 三轮共 21 次均触发保护。基础周期改为 3.08 秒的 `ppo28c` 三轮共 24 次，3 次完成，没有更新后样本满足全部筛选条件。主实验和辅助试验均为同一台机器、同一食材。未连接真机。

### 28 号倒手时序复核

按[倒手耗时与复测](agent/cutting/chronicles/2026-12-24-reseat-review.md)重新读取本机记录，未重新训练。种子 28019 的请求与 `learning28/round1/9.json` 一致。原轨迹与 `retest28/sample/evaluation/rollout.npz` 的 SHA-256 均为 `3da55785e787dc121cd2e75e80740a42a753ab094ac14a61a8d9f38161b5df32`。10 份 holdout 请求均使用同一组权重。

对三次换指用 phase 计控制步，读取 loads_n，按 qpos 前向计算三指指腹标记点。第一次从 RELEASE_MOVE 到 HOLD 结束共 113 步，分为 50 步卸载与移指、58 步调整与确认、5 步保持。以 10 ms 控制周期换算为 1.13 秒。末段 20 步的三指载荷都在目标区间内。复核只涉及仿真时间和模型标记点。

## 29 号左手调力和支撑判断

[29 号记录](agent/cutting/chronicles/2026-12-24-learned-touch.md)对应本机 `local/research/experiments/learned29/`，额外十个种子保存在 `local/research/experiments/holdout29/`。16 份轨迹构成 6,162 条单指训练样本，重复训练权重相同。另用保存模型重新执行，`episode.json` 与 `evaluation/rollout.npz` 分别逐字节相同。首次换位结束前，28 号和 29 号前 1,421 帧的关节位置相同。

固定种子三次放行，额外十次试验合计十二次放行，合计 15 次。逐次检查评分、当前载荷及随后 20 帧载荷，均未发现目标区间越界。不能由此估计其他场景的可靠性。第九刀后额外复核至第 20 帧，最终仿真 33.05 秒。三视角视频 827 帧、25 fps、33.08 秒。含可选 PyTorch 环境的 33 项测试通过。

## 30 号快速提刀与换指

[固定样本的各段时间与复测](agent/cutting/chronicles/2026-12-24-fast-lift.md)来自 `local/research/experiments/tempo30b/evaluation/`。独立执行保存的时间参数，rollout.npz 与筛选样本逐字节一致。实测 9 次刃口从切开到台面上方 57 mm 的时间均为 0.25 秒。两次跨组节拍均为 2.20 秒。三次支撑预测后的 20 个实测步均满足三指载荷条件。额外复测在 `local/research/experiments/holdout30/`。视频 635 帧、25 fps、25.40 秒，已核对桌面副本。只验证本机仿真。

## 31 号左手换指

[试算与验证](agent/cutting/chronicles/2026-12-24-finger-transfer.md)使用 `local/research/experiments/hand31/` 与 `holdout31/`。入选配置独立复算后与试算的 rollout.npz 逐字节相同。三视角视频 634 帧、25 fps，原速 25.36 秒，桌面副本和源文件一致。附加惯量对照先复算原模型的 23 个控制步，最大关节位置误差为零，再切换厂商模型的附加惯量参数。39 项测试通过。

## 32 号带压退腕

[两次退腕对照](agent/cutting/chronicles/2026-12-24-loaded-retreat.md)在 `local/research/experiments/pressed32/`。用最终入口复算至 check_pressed32，rollout.npz 逐字节相同。两版的 FEED_GUARD 与 HOLD_GUARD 共 666 帧，32 号其中 324 帧为主动退腕。RELEASE_MOVE 仍为 42 帧。三视角视频 633 帧，32a 为首组 6.00–11.44 s 的原速对照，共 136 帧。两条视频均为 25 fps，桌面副本与源文件一致。

## 33 号带压退腕提速

[33 号](agent/cutting/chronicles/2026-12-24-faster-loaded-retreat.md)位于 `local/research/experiments/pressed33/evaluation/`。正式入口的 rollout.npz 与 `local/research/experiments/pressed33_trials/36_185_0/rollout.npz` 逐字节一致，SHA-256 为 `6d4f29e94f1d01fffb898531c3129cae9754fa826e743fdb04d90fc5859aa56c`。与 32 号对比，FEED_GUARD 从 324 步缩到 216 步，9 次分割时刻相同，抬指换位仍共 42 步。额外种子保存在 holdout33。三视角 634 帧，原速同步对照 136 帧。含可选训练依赖的 46 项测试通过。

[33 号阶段复核](agent/cutting/chronicles/2026-12-24-version-33.md)按已有记录重新计算六次带压退腕的位移、用时和载荷。两版的主动退腕与到位保持均合计 666 个控制步。33 号与 33a 的帧数、桌面副本和[清单哈希](../manifests/videos.json)均已核对。控制时刻按轨迹采样，录像按 25 fps 取帧。

## 34 号刀具升降提速

[刀速对比](agent/cutting/chronicles/2026-12-24-faster-knife.md)使用 `local/research/experiments/knife34/evaluation/`。正式入口和入选试算的 rollout.npz 逐字节一致。主动退腕和抬指换位累计分别为 216 和 42 步，与 33 号相同。到位保持由 450 步降到 342 步。额外种子位于 holdout34，固定目标诊断在 steady34pilot。三视角 562 帧，33、34 号原速对照 420 帧，均为 25 fps。视频与桌面副本一致，48 项测试通过。

## 35 号双手协同 PPO

[实验记录](agent/cutting/chronicles/2026-12-24-coordination.md)的各路径以 `local/research/experiments/` 为起点。control35 与 knife34 的 rollout.npz 中七个数组逐项相等。训练原始回合与五次导出在 ppo35，逐轮最大概率测试为 greedy35_1 至 greedy35_5。recheck35 单独重算了 round2/4，全部 metrics 一致。pre35 和 post35 为调度器抽样的配对试验，holdout34、holdout35、finalhold35 为底层种子的配对试验。

35 和 35a 的三视角录像为 1600 × 1020、25 fps，分别为 555 和 556 帧，完整解码通过。已核对桌面副本和[视频清单](../manifests/videos.json)。含训练依赖的 52 项测试通过，新增[逐刀调速测试](../tests/test_coordination.py)覆盖动作切换、同组锚点时序、奖励、间隔和 PPO 权重更新。

## 2026-12-24 · 35a 阶段归档复核

重新读取本地原始记录。五轮共 50 次仿真、361 次决策、18 次完成全程。额外底层种子 53000–53009 下，34、35、35a 分别完成 9、1、6 次。训练时的随机抽样、末轮最大概率动作和额外种子复测分开统计。再次核对 34 号与 control35 的七个轨迹数组，全部相同。本次归档未重新训练。

重新运行包含 PyTorch 的 52 项测试，全部通过。核对 40 份桌面视频与清单的 SHA-256，并核对其中 39 份项目内来源文件。15 号沿用外部来源。另核对[真人动作资料库](agent/replay/chronicles/2026-12-24-motion-library.md)的 77 条路径和压缩包完整性。本轮未操作实机。

## 2026-12-25 · 备菜台与 Wuji 四手快照

[17:33 保存点](agent/assets/chronicles/2026-12-25-prep-station.md)收录独立工程的 187 个文件及重建资料。五份原有校验清单和快照总清单的 673 项均通过。按文档在空目录恢复后，工程逐文件比较无差异。用快照中的原型与厂商网格复建后，四个 GLB 分别与归档件逐字节相同。

四手 USD 的网格数量、尺寸、材质绑定及引用已核对。Blender 4.5.16 重新打开场景，含 22 个网格对象和 8 张已打包贴图。Isaac Sim 5.1 转台预览为 8 秒、24 fps、192 帧，完整解码通过。以上验证范围限于[视觉资产](agent/assets/evolution/prep-station.md)和文件恢复，不涵盖手指驱动、实物尺寸或切割性能。

## 2026-12-25 · 食材物理 V1

[首轮试验](agent/cutting/chronicles/2026-12-25-food-physics.md)给出九种食材的 27 个切面、随机种子 42、土豆单参数对照、双臂九刀及中断结果。原 750 九刀路径在重构前后的报告、回放 XML、轨迹文件逐字节一致。默认环境全套测试 106 项通过，另两项依赖 Torch 的测试使用 `PYTHONPATH=local/runtime/learning/torch_cpu` 单独复验均通过。新增 [18 项食材测试](../tests/test_food.py)覆盖分层、空隙、切割不可逆、停止条件、滑移与参数复现等。尚无实物标定。

## 41 号弱接触、落指与可动黑色手套

[完整结果和边界](design/proprioceptive-cutting41.md)。同组六个种子，原物理模型和 URDF 导入模型各 3/6 完成九刀三次倒手、2/6 通过全部独立检查；40 号分别为 3/6、0/6。尚不能称为稳定完成。两个模型的 53006 审计接触归零复算均逐值保持动作、输入、估计与目标不变。相关测试 13 项通过。黑色蒙皮加入前后质量、惯量、限位、反射惯量、碰撞掩码和执行器参数逐值一致；未验证实机。

## 42 号冻结网络的动力学误差

[完整结果](design/proprioceptive-robustness42.md)：86 项试验全部完成，58 次有食材闭环与 28 次空载重放。12 个无误差回归与 41 号轨迹及估计逐值一致；真实模型参数变化未进入标称补偿模型，切面重编译后误差参数仍保留。11 项相关测试通过；组合 A 的审计清零复算也保持动作逐值一致。空载误报及受力低估显著，当前权重不具备直接作为可靠实机接触/压力反馈的证据。

## 2026-12-26 · 食材物理 V4

[三刀记录与固定压力对照](agent/cutting/chronicles/2026-12-26-tofu-guard-v4.md)对应 `local/research/experiments/food_physics_v4/tapered/{nominal,fine}/`。两组从首次贴刀起均有 9,577 个正法向力采样，零失联。换指期间至少两指支撑，三次下刀均保持三指支撑。加密网格最大局部压缩从固定压力对照的 12.50% 降到 11.94%，尚无实物损伤标定。验收见 [V4 回归测试](../tests/test_food_v4.py)，命令见[复算说明](agent/cutting/evolution/food-physics-v4.md#复算)。

## 43 号空载标定与含误差训练

[完整结果](design/proprioceptive-calibration43.md)：112 段整动作划分的训练/验证数据；冻结后完成相同 86 项复测。58 次闭环初始物理条件逐值一致，28 次空载实际关节观测和指令逐值一致。空载误报采样比例 14.33%→0.18%；九刀三次倒手完成 14/58→17/58，但全部独立检查通过 8/58→3/58。15 项相关测试通过，带摩擦的审计清零复算保持九刀轨迹与新特征逐值一致。未操作真机。

43 号两段三视角回放均完整解码通过：1600×1060、25 fps、672 帧、26.88 秒，无音轨。视频时长包含首次倒手慢放，不等于仿真用时。分别标注全部检查通过和护指接触占比未达标，来源轨迹哈希见 `local/research/experiments/proprio43-video/*/video_report.json`，[路径和报告](design/proprioceptive-calibration43.md#新版三视角视频)。

## 2026-12-27 · 精简迁移复验

[迁移记录](agent/assets/chronicles/2026-12-27-minimal-migration.md)与[恢复方法](../tutorials/migrate.md)。原目录基础/学习 119 项、食材扩展 12 项、打包恢复 8 项通过；新目录仅用小包资产加载默认模型、两种 750、食材和 MCUT，通过九刀三次倒手样本并重建黑色手套蒙皮。异目录相关测试 36 项通过、2 项因未携带历史轨迹跳过。附带 MCUT 源码重编及分块检查通过。Python 环境仍需在目标机安装，未验证其他平台或真机。

## 新机双仿真复验

2026-12-27 上海时间，[新机安装记录](agent/assets/chronicles/2026-12-27-new-host.md)，代码基线 `118cbcd`。本机重新运行以下项目，原机测试总数另见上节。

| 验证范围 | 本次结果 | 证据 |
|---|---|---|
| MuJoCo 3.10.0 | 43 号同一种子两次均为九刀、三次倒手、22.88 s，8 项通过。豆腐 V4 单独三刀通过 | [参数与报告](agent/cutting/chronicles/2026-12-27-mujoco.md) |
| Isaac Sim 5.1.0 | 无渲染 3 → 5 块，RTX 演示 16 → 32 → 48 块，均通过，保留 PhysX 和 Fabric 警告 | [结果与限制](agent/fastcut/chronicles/2026-12-27-isaac.md) |
| 两段视频 | 完整解码和抽帧检查通过 | [路径](agent/replay/evolution/display.md#新机录像) · [校验值](agent/replay/chronicles/2026-12-27-videos.md) |

仅覆盖上述无界面仿真与录像。未复验整批鲁棒性、完整性能基准、交互式 GUI 或真机。
