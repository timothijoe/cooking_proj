# 2027-01-01 · 提刀末段同步倒手，两种分组对照

[同步慢放](../../../../local/media/videos/potato_lift_overlap_v2/compare.mp4) · [A 原速](../../../../local/media/videos/potato_lift_overlap_v2/outer/potato-5.mp4) · [B 原速](../../../../local/media/videos/potato_lift_overlap_v2/index/potato-5.mp4) · [A 报告](../../../../local/research/experiments/potato_lift_overlap_v2/outer/report.json) · [B 报告](../../../../local/research/experiments/potato_lift_overlap_v2/index/report.json)

保留[旧版 1.52 s 记录](2026-12-31-potato-guard.md#两侧指快退与中指跟进)和[源码与输出快照](../../../../local/transfer/potato_pair_fast_v1_1s52.tar.gz)。快照带 SHA256SUMS 和两段视频，依赖原项目和本地模型。关闭重叠时，A 组重新仿真的原有 trace.npz 各字段逐项一致。

## 如何看这次实验

两组保持 5 mm 目标间距、同一预摆、同一手指与土豆接触参数、中指 G72 护板及相同的刀刃升降曲线。仅改变三指分组及提刀与第一组换指的相对时序。每组都做了不重叠及重叠对照。A 组食指与无名指先退，中指后退。B 组食指先退，中指与无名指后退。橙色指甲代表计划换位组，读数为 5 ms 模拟接触力均值。

上一刀切断后，前 240 ms 提刀，三指保持。到刃高 80.75 mm 时开始换指，与提刀的最后 120 ms 并行。第一组结束于 460 ms，第二组结束于 680 ms，压稳确认至 760 ms。护板对齐至 990 ms，下刀 410 ms。第一刀前与末刀后无重叠。两组都完成五刀、六个闭合块。切断时刻为 2.36、3.76、5.16、6.56、7.96 秒。含起始落指与最后提刀总时长从 8.80 降到 8.32 秒。节拍缩短 7.9%。

| 0.5 ms 物理步长 | A 两侧指先退 | B 食指先退 |
|---|---:|---:|
| 提刀重叠期间最小支撑合力，按法向力标量相加 | 0.228 N | 0.392 N |
| 中指移动时支撑指 | 食指、无名指 | 食指 |
| 每半轮支撑标记三维位移峰值 | 0.935 mm | 1.098 mm |
| 每半轮支撑标记水平位移峰值 | 0.676 mm | 0.667 mm |
| 单指法向力峰值 | 1.546 N | 0.921 N |
| 刀距范围 | 4.910～5.033 mm | 4.909～5.033 mm |
| 片尾倾角达到 60° 的切片 | 4/5 | 5/5 |

两组在两段交接中都保留中指先支撑、后换位的时序，刀距差异很小。A 组在中指带护板换位时有两侧支撑，B 组在提刀末段有两指支撑。水平漂移接近，三维标记差包含竖向运动及转动。未检验自由余料抗翻转能力，不能用落片数量判定分组优劣。A 的末片仍直立。

## 失败条件和复验

只允许第一组与提刀重叠。开始前检查上一个刃高至少 70 mm、连续 10 ms 刀板力不超过 0.001 N。重叠期间要求刃高递增、刀板无加载。保持支撑下限 0.08 N、拖碰与刀手间距检查，以及第二组抬起前连续 15 ms 三指支撑检查。145 ms 在 0.5 ms 步长下、140 ms 在 0.25 ms 步长下均于第五刀前触发刀板卸载检查。最终选 120 ms，在 0.5 和 0.25 ms 步长均未触发中止。

细步长单独复核腕指与刀路，A/B 三维位移峰值约 0.950/1.052 mm，单指峰值约 1.710/1.082 N，刀板峰值均约 1.87 N，常规步长约 0.66 N。力对步长敏感。余料固定，腕部为规定运动台，刀固定握持，分块和切片动力学独立回放，未连接真机。实验目录中的 fine.npz、sequential.npz 和 rejected140.log 分别记录细步长、无重叠和较长重叠的中止情况。

## 复算

按[旧版环境](2026-12-31-potato-guard.md#复算)配置，在仓库根目录执行。改用 0 ms 可对照原时序。未传重叠参数时默认不重叠。

```bash
name=potato_overlap_$(date +%Y%m%d_%H%M%S)
exp=local/research/experiments/$name
vid=local/media/videos/$name
for g in outer index; do
  .venv/bin/python -m tools.potato_cut "$exp/$g" --fast-pair --first-group "$g" --overlap-ms 120
  .venv/bin/python -m tools.potato_cut_video "$exp/$g" "$vid/$g"
done
.venv/bin/python -m tools.potato_cut_compare "$exp" "$vid"
.venv/bin/python -m pytest -q tests/test_potato_cut.py tests/test_wrist_sync.py
```

同屏程序只面向本组 120 ms 数据，使用第二、三刀前的两个间隔。两段原速片各 416 帧、50 fps，慢放 280 帧、25 fps，均已解码检查。离线测试 27 项通过。
