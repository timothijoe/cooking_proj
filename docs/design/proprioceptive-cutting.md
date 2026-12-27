# 40 号 · 关节信号估计接入完整九刀

将 39 号的接触估计接入 35a 完整切菜流程，比较同一底层种子 28019。原版读取真实接触力，新版以关节信号估计三指载荷和刀面—护指器载荷。基准新版完成九刀、三次倒手，22.25 秒；原版 22.21 秒。但新版首次换位落指出现 3.17 N 瞬时峰值，未通过本轮独立的 3 N 瞬时载荷检查。不能只根据切开九刀宣称全部验收通过。

## 接入边界

[实现](../../cooking/proprio_cutting.py)保留 35a 的模仿网络、底层残差策略、逐刀调度器、几何装配、刀路、MCUT 切分和合成切割阻力。替换的是所有策略及接触放行所用的力反馈。

| 运行期通道 | 原版 | 新版 |
|---|---|---|
| 三指调压、支撑确认、倒手卸载、支撑丢失判断 | 真实三指接触力 | 学习负载代理 |
| 原 Touch 落指网络的历史输入与确认 | 真实载荷历史 | 估计载荷历史 |
| 两层 PPO 的载荷输入 | 真实载荷 | 估计载荷 |
| 贴护指器确认、下刀接触占比、护指器过载判断 | 真实护指器力 | 学习护指器力代理 |
| 右手固定握刀接触检查 | 仿真接触对在线判断 | 移至独立事后评估 |
| 独立检查的真实力与碰撞 | 原版控制和评估均可用 | 只记录、事后检查，不驱动学生 |

学生 `forces()` 直接抛错，防止调用旧真值反馈路径。三指网络输入与 39 号相同，为每指 q、v、名义/实际发送目标差值的 0/10/40 ms 历史及手指编号（51 维）。新增护指器网络输入为右臂七关节与左中指四关节的 q、v、目标差值历史（132 维）。两者均不读取真实接触力、接触点、接触对或约束力。

护指器输出小于 0.04 N 时作为未检测到接触；这只是估计输出的判定阈值，不是硬件标定值。原护指器 3 N 上限和下刀前确认要求保留，输入换成估计。学生的下刀接触采样随估计器在 100 Hz 更新，原版物理力采样为 500 Hz，不能将两者的估计接触占比直接当成同一种传感器测量。

本次没有消除所有几何特权信息：原流程仍使用食材网格进行切透判定、刃口净空和切面间距计算，PPO 的切片误差仍沿用原定义。机器人自身几何与 FK 也保留。这里验证的是“不用真实接触力反馈”，不是完整 sim-to-real 验收。

## 直接接入与补充训练

第一次保持 39 号三指网络不变，仅补充护指器估计，完成 3 刀和第一次倒手后，在支撑确认中停止：`Predicted support left the load band during confirmation`。工件为 `local/research/experiments/proprio40-direct39/`。单独倒手的数据没有充分覆盖快速换指和刀面侧推，保留该失败记录。

随后保持三指输入架构不变，混合 39 号示范与完整切菜示范重新训练三指代理；快速移指、重新落指、保持样本在训练损失中加权，但阶段不作为网络输入。训练标签仍可使用真实接触，部署输入不使用。原 35a 调度和动作策略没有重新训练，也没有放宽其支撑或过载条件。

完整切菜教师训练种子为 28019、53000、53001、53002；验证种子为 53003、53004。护指器网络选中第 800 步，验证集 MAE 约 0.0394 N；混合三指模型选中第 1000 步，验证集全样本 MAE 约 0.00712 N。模型在额外五个种子测试前冻结。

基准种子 28019 本身参与补充训练，所以它是闭环演示，不是独立泛化结果。额外五个种子才用于本轮配对复测。

## 基准对照结果

| 指标 | 原 35a | 接入版 |
|---|---:|---:|
| 切开次数 | 9 | 9 |
| 完整倒手次数（含末刀后收尾） | 3 | 3 |
| 总仿真时间 | 22.21 s | 22.25 s |
| 指腹实际瞬时峰值（2 ms） | 2.861 N | 3.167 N |
| 指腹实际控制周期平均峰值（10 ms） | 2.626 N | 2.556 N |
| 护指器实际瞬时峰值 | 2.751 N | 2.654 N |
| 本轮独立检查全部通过 | 是 | 否：瞬时指腹载荷 |

接入版 3.167 N 峰值发生在约 10.768 秒、第三刀之后的 `RELEASE_MOVE`，食指重新接触时。原指腹保护按 10 ms 周期平均载荷判断；本轮独立评估额外检查 2 ms 瞬时峰值，所以该失败不等于原平均力保护被绕过。护指器、持续支撑、刀手接触、握柄接触与最终真实载荷区间等独立检查在基准接入版中通过。

学生完整执行时的三指估计 MAE 约 0.0090 N，护指器约 0.0344 N；均为同一理想仿真域内的误差，不能推断实机精度。

## 五个额外种子的配对复测

| 底层种子 | 原版结果 | 新版结果 |
|---|---|---|
| 53005 | 九刀、三次倒手完成 | 九刀、三次倒手完成 |
| 53006 | 5 刀后指尖漂移停止 | 8 刀后接触确认停止 |
| 53007 | 7 刀后指尖漂移停止 | 九刀、三次倒手完成 |
| 53008 | 九刀、三次倒手完成 | 2 刀后接触确认停止 |
| 53009 | 已切 9 刀，但末次倒手前姿态检查失败 | 2 刀后接触确认停止 |

按“九刀且三次完整倒手”计，两版均为 2/5。两版这五组均未全部通过本轮更严格的独立瞬时载荷/支撑检查。样本量小，不能据此宣称稳定性提升。

新版三个接触确认失败窗口中，实际护指器力末 15 个控制样本均为正，大约处于 0.018–0.138 N；估计为正的样本分别只有 4、0、0 个，未达到原先至少 5 个的确认要求。说明弱侧向接触的漏判仍是主要问题之一，不能简单用成功演示代替这一结果。

原版 53005 有一次计算长期未返回，保留空目录和日志为 `original-53005-interrupted1`，随后同种子单独重跑完成。配对入口支持已完成结果复用及每次 120 秒超时后的有限重试，重跑不额外计入统计。

## 隔离验证与测试

把基准学生的审计接触读数全部改成零再跑整段：仍为九刀、三次倒手、22.25 秒。关节位置、速度、阶段、切片位姿、策略输入、估计负载和目标指令与正常审计逐值相同。只有事后评估报告改变。工件为 `local/research/experiments/proprio40-zero-audit/`。

原版基准去掉新记录器增加的一帧 READY 后，与原存档 `greedy35_5/evaluation/rollout.npz` 的时间、qpos、qvel、物体位姿和载荷逐项相同。

[新增测试](../../tests/test_proprio_cutting.py)覆盖输入白名单、审计标签隔离、护指器代理和禁止旧真值 helper；相关基础环境运行 10 项通过，另用本机可选 PyTorch 运行原先跳过的 PPO 更新测试也通过，共 11 项。

## 复算、数据和对比视频

```bash
OPENBLAS_NUM_THREADS=1 uv run --locked python -m cooking.proprio_cutting collect local/research/experiments/proprio40-teacher-new --workers 3
PYTHONPATH=local/runtime/learning/torch_cpu OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 uv run --locked python -m cooking.proprio_cutting train-guard local/research/experiments/proprio40-teacher-new/guard.json --data local/research/experiments/proprio40-teacher-new
PYTHONPATH=local/runtime/learning/torch_cpu OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 uv run --locked python -m cooking.proprio_cutting train-hand local/research/experiments/proprio40-teacher-new/hand.json --data local/research/experiments/proprio40-teacher-new
OPENBLAS_NUM_THREADS=1 uv run --locked python -m cooking.proprio_cutting student local/research/experiments/proprio40-new --hand-model local/research/experiments/proprio40-teacher-new/hand.json --guard-model local/research/experiments/proprio40-teacher-new/guard.json
MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 uv run --locked python -m cooking.proprio_cutting_film local/research/experiments/proprio40-teacher-new/28019 local/research/experiments/proprio40-new local/research/experiments/proprio40-comparison-new
```

补充训练还读取已有的 `local/research/experiments/proprio39-data/`。单次与采集需要新目录；配对入口 `paired` 可以复用协议和模型哈希相同的已完成记录。

本机工件：

- `local/research/experiments/proprio40-teacher/`：原版示范、数据划分、三指与护指器模型及训练记录。
- `local/research/experiments/proprio40-direct39/`：未补充三指训练的首次失败尝试。
- `local/research/experiments/proprio40-main/`：九刀三次倒手的基准学生运行。
- `local/research/experiments/proprio40-paired/`：五个留出种子的成对复测。
- `local/research/experiments/proprio40-comparison/nine_cut_comparison.mp4`：左侧原 35a，右侧接入版，按同一仿真时间原速播放，末尾短暂停留结果。

视频来自保存的物理轨迹，未做动作时间拉伸，显示的真实力属于评估。控制方式保留原固定握刀、刚体食材和未标定合成切割阻力等限制；未验证真实食材和真实机器人。

[39 号单独倒手](proprioceptive-regrasp.md) · [原 35a](../agent/cutting/chronicles/2026-12-24-coordination.md)
