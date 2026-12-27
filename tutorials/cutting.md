# 重做九刀或批量切块

## 食材物理 V1

从项目根目录执行。需要原工程的 MuJoCo、NumPy 和 MCUT 动态库。土豆直接复用切菜版平底网格。另八件默认读取 `local/essential/core/meshes/mesh_assets_v5/<名称>/<名称>_m.ply`，可用 `--mesh-root` 指向相同布局的目录。双臂还需要原 750、Wuji 和刀具资产。

```bash
# 每个对照均从同一块标称土豆独立开始
.venv/bin/python -m cooking.food --food potato --fractions .5 \
  --compare young_pa=150000 --compare fracture_j_m2=8 --compare board_mu=.2 \
  --compare knife_mu=.36 --compare skin_factor=3 --compare young_pa=20000
.venv/bin/python -m cooking.food --all
.venv/bin/python -m cooking.food --all --seed 42
.venv/bin/python -m cooking.food --food potato --fractions .5 --limit-n .2
.venv/bin/python -m cooking.food --arm --cycles 3
.venv/bin/python -m cooking.food --arm --cycles 1 --set fracture_j_m2=8
```

每次在 `local/research/experiments/` 新建带时间的目录，也可指定尚不存在的 `--output DIR`。先看生成的 `index.html`。双臂运行用原回放入口 `.venv/bin/python -m cooking.cutting --replay DIR`，图形环境中可再加 `--view`。本机首轮结果在 `local/research/experiments/food_physics_v1/` 下的 `potato/`、`foods/` 和 `arm/`。

- 参数名见[物理参数表](../manifests/food_physics_v1.json)。单件或双臂用可重复的 `--set FIELD=VALUE` 改初值，批量更改用 `--catalog FILE` 指定完整表。单件的每个 `--compare` 只覆盖最终样本的一个字段，多项不会叠加。
- 试验台用 `--fractions .25 .5 .75` 指定包围盒内的相对切位，`--speed-mm-s 50` 指定刀速，`--push-n .55` 指定独立滑移试验的水平力。`--scale X Y Z` 的各轴范围为 0.5 至 1.5。加 `--seed N` 后各轴再浮动 ±4%，摩擦 ±10%，模量 ±20%，泊松比 ±0.01，断裂能 ±15%，质量随体积调整。单件与批量使用相同类别和种子可复现同一参数。
- 两个入口均接受 `--limit-n`，默认 30 N，仅作用于模型刀刃阻力。试验台的力限、压缩极限和几何异常记在每刀的 `state`，不能只看进程退出码。双臂按实测仿真刀速运行，每组 3 刀，支持 1 至 3 组，越限即中止并写 `failure.json` 与受载记录。

[模型与适用范围](../docs/agent/cutting/evolution/food-physics.md) · [对照结果](../docs/agent/cutting/chronicles/2026-12-25-food-physics.md)

## 35 号逐刀调速

先查看 [35 号训练记录](../docs/agent/cutting/chronicles/2026-12-24-coordination.md)。已有本机导出的 actor2.json 时，用以下命令复算录像样本。去掉 `--seed 35024` 会改为每刀选择概率最高的动作。复算 35a 时使用 actor5.json 并省略 `--seed`。另加 `--base-seed 53000` 会改变底层残差策略的抽样。

```bash
work=$(mktemp -d)
uv run --locked python -m cooking.coordination --model local/research/experiments/ppo35/actor2.json --seed 35024 --output "$work/demo"
MUJOCO_GL=egl uv run --locked python -m cooking.cutting --replay "$work/demo/evaluation" --contact-view
```

直接复算 35a 时运行下面两条命令。检查输出目录中 episode.json 的 metrics.success，成功后可用上文的回放命令读取 evaluation。

```bash
work=$(mktemp -d)
uv run --locked python -m cooking.coordination --model local/baseline/cutting_v43/ppo35/actor5.json --output "$work/demo"
```

重训需要 28 号 sample.json、29 号 touch.json、31 和 34 号参数，以及下文所列可选 PyTorch 环境。先运行不带模型的 34 号对照，再训练五轮并用十个相同种子比较初始策略和末轮策略。

```bash
work=$(mktemp -d)
uv run --locked python -m cooking.coordination --output "$work/control"
PYTHONPATH=local/runtime/learning/torch_cpu uv run --locked python -m cooking.coordination --train 5 --workers 10 --output "$work/train"
for model in round0/model actor5; do
  uv run --locked python -m cooking.coordination --model "$work/train/$model.json" --seed 36000 --samples 10 --workers 10 --output "$work/check-$model"
done
```

查看每个 episode.json 的 metrics.success 和 reason。即使切开九次，最后落指失败也计为中止。批量模式只保留决策、指标与日志。单次成功才写入 evaluation，包含逐刀目标、切片间距和实际切开时刻。

## 34 号刀具升降提速

用 `ffplay -an -loop 0 local/research/experiments/knife34/evaluation/comparison.mp4` 查看 33、34 号同步对照。完整三视角为同目录 contact.mp4。按 Q 退出。复算沿用 33 号所需资产和模型。

```bash
work=$(mktemp -d)
uv run --locked python -m cooking.touch --model local/baseline/cutting_v43/learned29/touch.json --timing manifests/tempo34.json --finger-transfer manifests/hand31.json --loaded-retreat-ms 360 --follow-limit-mm-s 18.5 --output "$work/run"
MUJOCO_GL=egl uv run --locked python -m cooking.cutting --replay "$work/run/evaluation" --contact-view
```

检查 episode.json 的 intervals_s、contact 和 mae_mm。固定样本的八个间隔均为 1.86 秒，换种子后容易出现接触不足或保护中止。

## 33 号指尖保持支撑时的两次退腕

用 `ffplay -an -loop 0 local/research/experiments/pressed33/evaluation/comparison.mp4` 对照 32、33 号同一时刻的退腕进度。按 Q 关闭。复算沿用 32 号的模型、网络和刀具节拍。

```bash
work=$(mktemp -d)
uv run --locked python -m cooking.touch --model local/baseline/cutting_v43/learned29/touch.json --timing manifests/tempo30.json --finger-transfer manifests/hand31.json --loaded-retreat-ms 360 --follow-limit-mm-s 18.5 --output "$work/run"
uv run --locked python -m cooking.hand_speed "$work/run/evaluation"
MUJOCO_GL=egl uv run --locked python -m cooking.cutting --replay "$work/run/evaluation" --contact-view
```

两次主动退腕各 360 ms，其余时间继续调力。右刀横向跟随上限只用于带压进给。若出现支撑中止，查看 episode.json 中的失败原因。

## 32 号加快指尖压稳时的两次退腕

先播放本机同步对比。左边是 31 号，右边是 32 号。下方两条进度条显示手腕实际走过的距离占各自该段总位移的比例。按 Q 退出。完整三视角保存在同目录的 contact.mp4。

```bash
ffplay -an -loop 0 local/research/experiments/pressed32/evaluation/comparison.mp4
```

复用 31 号配置并指定主动退腕时长。查看 loaded_retreats 中 wrist 的 central_ms 和最低指腹载荷。原刀次节拍不变。

```bash
work=$(mktemp -d)
uv run --locked python -m cooking.touch --model local/baseline/cutting_v43/learned29/touch.json --timing manifests/tempo30.json --finger-transfer manifests/hand31.json --loaded-retreat-ms 540 --output "$work/run"
uv run --locked python -m cooking.hand_speed "$work/run/evaluation"
MUJOCO_GL=egl uv run --locked python -m cooking.cutting --replay "$work/run/evaluation" --contact-view
```

## 31 号只调整左手

用 `ffplay -an -loop 0 local/research/experiments/hand31/evaluation/contact.mp4` 观察第 11.6 和 18.2 秒。下面的命令复用 30 号的刀具时序和本机 28、29 号网络。省略 `--finger-transfer` 可复算 30 号。

```bash
work=$(mktemp -d)
uv run --locked python -m cooking.touch --model local/baseline/cutting_v43/learned29/touch.json --timing manifests/tempo30.json --finger-transfer manifests/hand31.json --output "$work/run"
uv run --locked python -m cooking.hand_speed "$work/run/evaluation"
MUJOCO_GL=egl uv run --locked python -m cooking.cutting --replay "$work/run/evaluation" --contact-view
```

move_ms 是移指指令时长，total_ms 含重新压稳。central_ms 是指腹 Y 位移的 10%–90% 用时。单独执行 `uv run --locked python -m cooking.hand_speed --inertia` 可比较相同首次换指目标下的两种惯量。仅运行仿真，参数不能直接用于真机。

## 30 号快速提刀与换指

用 `ffplay -an -loop 0 local/research/experiments/tempo30b/evaluation/contact.mp4` 查看已有视频，重点看第 11–14 秒。下列命令需要本机 28 号请求、29 号调力网络和原有切割环境。省略 `--timing` 可使用 29 号时序。

```bash
work=$(mktemp -d)
uv run --locked python -m cooking.touch --model local/baseline/cutting_v43/learned29/touch.json --timing manifests/tempo30.json --output "$work/run"
MUJOCO_GL=egl uv run --locked python -m cooking.cutting --replay "$work/run/evaluation" --contact-view
```

检查 episode.json 中的 intervals_s、mae_mm 和 contact。若保护触发，查看 metrics.reason，此时无法导出完整录像。

## 29 号左手学习调力

本机播放用 `ffplay -an -loop 0 local/research/experiments/learned29/evaluation/contact.mp4`。观察首次换位后的第 14 秒。以下命令复用 28 号请求和已保存的调力网络，用相同模型和 MCUT 重新计算。输出到新目录。

```bash
work=$(mktemp -d)
uv run --locked python -m cooking.touch --model local/baseline/cutting_v43/learned29/touch.json --output "$work/run"
MUJOCO_GL=egl uv run --locked python -m cooking.cutting --replay "$work/run/evaluation" --contact-view
```

检查 episode.json 中的 reseat，每次 ticks 乘以 10 得到调力至放行的毫秒数。future 应有 20 条记录且 miss 为假。更换种子可能中止，当前试验不能保证完整切片。中止时查看 metrics.reason。

如需重训，先准备 28 号的 PyTorch 环境和本机 touch.json 的 sources 所列 16 份轨迹。使用以下命令。Ctrl+C 可终止。

```bash
PYTHONPATH=local/runtime/learning/torch_cpu uv run --locked python -m cooking.touch
```

## 28 号神经网络模仿与残差 PPO

先准备 27 号的 MuJoCo、MCUT 和资产。仅播放或用保存的权重执行无需 PyTorch。样本已保存在本机。以下命令播放 28 号，再用同一组权重和种子从头计算九刀。

```bash
ffplay -an -loop 0 local/research/experiments/retest28/sample/evaluation/contact.mp4
work=$(mktemp -d)
uv run --locked python -m cooking.coupled local/baseline/cutting_v43/learning28/sample.json --output "$work/run"
MUJOCO_GL=egl uv run --locked python -m cooking.cutting --replay "$work/run/evaluation" --contact-view
```

按 Q 退出播放器。初次重建或本机缺少 sample.json 时，需要先训练。本机训练依赖已在 `local/runtime/learning/torch_cpu`。新环境用以下命令安装到独立目录，不更改项目默认环境。版本对应本机 Linux 与 CPython 3.12。

```bash
uv pip install --target local/runtime/learning/torch_cpu --index-url https://download.pytorch.org/whl/cpu --no-deps 'torch==2.14.1+cpu'
uv pip install --target local/runtime/learning/torch_cpu filelock sympy networkx jinja2 setuptools
```

运行训练，在程序打印的新目录里查找 history.json 和 sample.json。可用 `--expert local/research/experiments/learning28/expert.npz` 跳过录制。Ctrl+C 可中断，已完成的轮次保留。

```bash
PYTHONPATH=local/runtime/learning/torch_cpu uv run --locked python -m cooking.ppo --seed 28 --workers 6 --batch 10 --rounds 4
```

没有样本通过筛选时不会生成 sample.json。请求换种子或启用 `--greedy` 可能触发保护，此时检查 episode.json 的 reason，勿绕过检查。仅供仿真。

## 27 号学习提速

先准备与 26 号相同的模型、MCUT 和 EGL。下列命令在新目录复算提速策略并输出三视角视频。观察第 13–17 秒的换指。

```bash
work=$(mktemp -d)
uv run --locked python -m cooking.learning --policy manifests/retime27.json --output "$work/run"
MUJOCO_GL=egl uv run --locked python -m cooking.cutting --replay "$work/run/evaluation" --contact-view
ffplay -an -loop 0 "$work/run/evaluation/contact.mp4"
```

要重新搜索时间参数，可运行下列命令。第一条为较宽的探索范围，第二条为 27 号采用的收窄范围。机器负载高时可以减小 workers。

```bash
uv run --locked python -m cooking.retime --wide --seed 27 --iterations 4 --population 9 --workers 9
uv run --locked python -m cooking.retime --seed 26 --iterations 3 --population 8 --workers 8
```

在 summary.json 看 shortlist。列表为空表示没有通过筛选的提速策略。列表非空时核对复测结果和 reproduced，再与 26 号比较间距误差。Ctrl+C 可停止试验。

## 26 号定节拍九刀

已有视频用 `ffplay -an -loop 0 local/research/experiments/cadence26/evaluation/contact.mp4`。看第 14–19 秒的首次换指。下面的命令用保存的策略重新计算，再导出三视角。需与 24 号相同的模型、MCUT 和 EGL 环境。

```bash
work=$(mktemp -d)
uv run --locked python -m cooking.learning --policy manifests/cadence26.json --output "$work/run"
MUJOCO_GL=egl uv run --locked python -m cooking.cutting --replay "$work/run/evaluation" --contact-view
```

在 `$work/run/evaluation.result.json` 核对 intervals_s 和 mae_mm。若仿真保护触发，请查看 reason 和 evaluation.log。未完成九刀时没有完整回放，勿跳过支撑检查。

## 模仿学习与强化学习

先准备 24 号的仿真环境。第一条命令从头录制示范、训练并复测，第二条单独评估 25 号保留的克隆基线。每次使用独立结果目录。并行进程数可按本机负载下调。

```bash
uv run --locked python -m cooking.learning --workers 6 --iterations 3 --seed 26
uv run --locked python -m cooking.learning --policy local/research/experiments/learning25/selected.json
```

若已有示范，训练时可加 `--expert local/research/experiments/learning25/expert.npz`。普通 rollout.npz 缺少控制指令。查看 summary.json 的 improved，只有同时达标才替换克隆策略。Ctrl+C 可停止训练，未完成的目录不能用作验收。25 号录像供比较最快候选的精度代价。

```bash
ffplay -an -loop 0 local/research/experiments/learning25/validation-7/contact.mp4
```

## 24 号组内连续跟刀

使用与 22 号相同的装配和 MCUT。用下面的命令重算九刀并导出三视角视频。

```bash
MUJOCO_GL=egl uv run --locked python -m cooking.cutting --continuous --contact-view
```

在新建的结果目录打开 contact.mp4。观察每组前两刀提起后刀面如何跟随护指器前移。第三刀后右刀仍会抬高让位，左手才抬指换位。看报告的 `guide.feed_moves` 可核对六次组内衔接的实际回撤量。要对照原来的逐刀撤离动作，用下方 22 号命令。

## 22 号护指跟刀

准备与 20 号相同的模型和 MCUT。以下命令依次测试一组三刀、导出三组九刀全景。

```bash
uv run --locked python -m cooking.cutting --guard-guided --cycles 1
MUJOCO_GL=egl uv run --locked python -m cooking.cutting --guard-guided --cycles 3 --video
```

先看左下角的退腕计数。第一组约第 7、11、16 秒分割，约第 17 秒首次移指。左手三指应持续支撑，右刀每次贴护指器切、抬刀并让开。三刀后才抬指换位。可用 `--stride-mm 12.75` 设置每组结束时的指尖后移目标，取值 12–15 mm。组内刀距取决于护指器运动，换位距离不能精确指定每片厚度。

打开输出目录的 `report.json`，比较 `guide.groups` 的指尖漂移与每刀 `wrist_retreat_mm`。第一刀切端头，从第二刀起看右上角的土豆中心线间距。见[测量与限制](../docs/agent/cutting/evolution/guard-guided.md)。仅限仿真。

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
