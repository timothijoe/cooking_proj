# 数据格式与时间基准

## 2027-01-01 · 自由土豆 B 调力五刀

[感知交接与数组字典](../../perception-handoff.md#3-数据与时间对齐)记录 trace、slices、motion、report 以及 50 fps 回放与 200 Hz 控制采样的对应关系。五刀位姿四元数为 wxyz。下节为另一套 Isaac 九刀格式。

## 左刀九刀数据

[保留版](../replay/evolution/display.md#左刀三视角)按 `report.json` 的 `cuts[].frame` 取从 0 开始的主片帧号，`time_s` 表示源轨迹秒数。`planes_y_mm` 按刀序列出实际切面。`events.json` 记录切分事件，`initial.usdc`、`replay.usdc` 与 `meshes/` 保存场景和几何。

- `body_trace.json` 逐帧记录 `time_s`、以物体路径为键的 `poses`（xyz 米、xyzw 四元数）和 `tilt_deg`。按 `retained_from_frame` 查各片首次出现帧，再对照 `landing` 检查末帧。见[判据](../fastcut/evolution/natural-tilt.md)。
- `guard_contact.json` 主片使用 `times_s` 与 `point_m`（三维米坐标或 `null`）。首次倒手特写另用 `detail_times_s` 与 `detail_point_m`，含 93 个 100 Hz 样本。慢放输出帧号不能直接索引主片数据。

## MuJoCo 轨迹

路径以单次运行目录为基准。沿用 20 号快照结构，21、22 号增加护指跟刀字段，当前没有统一的 schema 版本字段。读取 NPZ 使用 `allow_pickle=False`，先检查字段和形状，再选择解码器。不得把外部历史文件直接套用新格式。

## 单手记录

`report.json` 保存 success、failed、phases、duration_s、毫米误差、力范围和角度检查点。失败可能只有错误和最后阶段。`rollout.npz` 首维 T 包含初始帧，默认记录间隔 0.01 s。

| 字段 | 每帧形式和单位 |
|---|---|
| phase、time_s | 阶段字符串、仿真秒 |
| joint_position、joint_velocity | 左手各 20 维，rad 和 rad/s |
| wrist_position_world、wrist_quaternion_wxyz | 左腕三维米制位置和标量在前的四元数 |
| fingertip_position_world、fingertip_tactile_n | 食、中、无名指 (3,3) 标记坐标和 (3,) 法向力 N |
| table_height_m、retreat_direction_world | 台面标量及单位向量 |
| food_world、profile_deg | 评估读出的食材原点和 (3,2) 指骨侧视角。两者都不作为食材高度输入 |
| qpos、qvel | 完整物理广义坐标。左臂场景 34/33，双臂停放场景 41/40 |

## MuJoCo 分裂记录

`report.json` 有 mode、pieces、cuts、events、duration_s 和 success。双臂增加 cycles、min_knife_hand_y_mm、peak_stock_drift_mm，750 另有 assembly。事件的 edge 和 bottom_m 使用 m，peak_drag_n 使用 N，volume_error 是相对误差。`display.xml` 中 `@ASSETS@/` 指向机器人根，`@HANDS@/` 指向独立手模根。旧版 `@ASSETS@/wuji-description/` 仍按独立手模解析。

| `rollout.npz` | 形状与语义 |
|---|---|
| phase、time_s | (T,)，SPLIT 可能与前一帧同刻，勿用时间除以 dt 直接索引 |
| qpos、qvel | (T,A)，这里仅保留机器人轴。A 为 34、54 或 0，不能续算完整物理状态 |
| names、poses | (M,) 名称及 (T,M,7) 世界系 xyz 米 + wxyz。回放按 names 顺序写入 mocap，退役体隐藏到 Z = −2 |
| loads_n | 双臂 (T,3) 左手法向力，夹具批切 (T,0) |

21、22 号在 report.json 增加 `guide`。其中 `guard_steps_mm`、`edge_steps_mm`、`material_steps_mm` 依次为护指器、刃口、土豆中心线的相邻切面间距，长度均为刀数减一。`contact_fraction` 为下刀进入截面后正向受力子步占比。各刀 events 保留计数、投影间隙范围和下刀横向位移范围。22 号另有 `guide.groups` 记录每组三指的最大三维漂移与重新落指的实际 Y 位移，events 中的 `wrist_retreat_mm` 和 `pad_y_mm` 是分割时腕部累计退距和三指的 Y 位置。22 号 `pitch_mm` 为换位目标的三分之一。此模式的 `min_knife_hand_y_mm` 排除允许贴靠的护指器，详见[测量口径](../cutting/evolution/guard-guided.md)。

24 号连续模式增加 `guide.feed_moves`。每项覆盖一次组内衔接，从上次提刀末帧到下一刀对齐末帧，记录前一刀编号 after_cut、净前进量 advance_mm、最大反向位移 reverse_mm、最大正向投影间隙 max_gap_mm 和用时 duration_s。反向位移按刃口世界 Y 的历史最大值减去当前值再取最大值。第三刀后移指让位单独看 LIFT_CLEAR 阶段。

22、23 号共用一套记录，T=5208、A=54、M=19。23 号额外生成 contact.mp4，金圈由回放几何计算。loads_n 记录左手三指载荷，刀面与护指器的接触统计见 report.json。

20 号 T=3792、A=54、M=19。19 个槽位表示 10 代主体网格加 9 个新片，最终只显示 10 块。16 片批量版 M=81，含 guide。按 time_s 搜索最近先前帧，重复时间取最后一条。桌面视频帧数与控制样本数不同。

## 切片学习实验

expert.npz 由学习入口录制。feed 每行依次为已切刀数、时间（秒）、刀面间隙、实测刃口 Y 减目标 Y、下一目标增量（后三列用米）。cut 为从 0 开始的刀次，phase 区分退腕与升降，command_m 对应腕部累计退距或刃口目标高度。

bc.json 和 selected.json 保存横向回归系数 feed（偏置单位为微米）、归一化曲线系数 curve、控制步数 down / hold / up 和第二段额外退距比例 extra。training.json 记录每轮的采样、回报与策略更新。summary.json 包含基准 baseline、九刀复测 validation、双目标改善标志 improved 及最终选择 selected。中止时记录完成刀数和原因。

26 号策略新增 period_steps（控制步，每步 10 ms）和 landing_mm（换位补偿，毫米）。不含 period_steps 的旧策略继续使用原时序。训练记录把策略梯度 iterations 与补偿标定 calibration 分开。评估结果中 intervals_s 为相邻分割的时间差，interval_range_s 为极差，max_beat_error_s 为相对目标的最大偏差，transfer_mae_mm 单列换指后两片平均绝对误差。无固定节拍的基线以自身平均间隔作时间参照。

## 28 号神经网络样本

sample.json 含输入策略 policy 和抽样种子 seed。curve_net、feed_net、actor 按层保存线性权重与偏置，隐层用 tanh。policy.period_steps 是 PPO 决策前的基础值。执行结果 episode.json 中的 period_steps 和回放报告体现实际选择。steps 中每项包含决策前 obs、行动编号 action（减二得到有符号残差）、旧策略 logp、已分割次数 cuts 和累计 reward。

overlap.npz 中 trace 的列依次为仿真时间、前一刀编号、刃口 Z、高度检查下限、护指器 Y、刃口 Y。时间单位为秒，长度为米。只记录组内衔接和接触确认。用对应 events 的 lift_window_steps 划分重叠窗口。

## 29 号左手调力

touch.json 保存权重、训练来源、随机种子、修正步数与评分阈值。episode.json 的 reseat 每次记录开始时刻 step_s（秒）、入口三指载荷 entry_n（牛）、判断步数 ticks 和时刻 ready_time（秒）。force 每行依次是三指载荷（牛）、该步施加的三指 Z 增量（毫米）和三指支撑评分。future 为放行后 20 次真实仿真载荷，miss 表示复核是否越界。失败时可能只有部分记录。支撑评分不等于标定过的概率。

## 32–33 号带压退腕

report.json 的 loaded_retreat_steps 记录主动退腕控制步数。33 号的 follow_limit_mm_s 是刀面横向跟随上限，单位 mm/s。两者均为指令参数。FEED_GUARD 与 HOLD_GUARD 分别记录主动退腕和到位支撑。RELEASE_MOVE 表示卸载后的抬指换位。不要把这三段合并为指尖移动时间。

`cooking.hand_speed` 输出的 loaded_retreats 按刀次排列，九刀对应六段。每段 motion_ms 是指令时长，wrist.central_ms 按实测腕部 Y 位移的 10%–90% 插值，min_pad_load_n 为该段三指最小载荷。max_pad_travel_mm 相对该段开始计算，guide.peak_tip_drift_mm 则相对整组锚点计算。[33 号结果](../cutting/chronicles/2026-12-24-version-33.md)

## Isaac 记录

`demo16/report.json` 保存两次就绪毫秒数和几何验收。`events.json` 记 TARGET_SPLIT、SLICE_RELEASE 和夹具释放，`body_trace.json` 按 prim 路径保存每帧原生位姿，`frame_index.json` 对应摄像机帧。Isaac 张量四元数为 xyzw，与 MuJoCo 顺序不同。`frames/` 供编码，`meshes/` 保存各代网格。

基准每组有 `report.json` 和 `raw_times.json`，前者 rows 为逐刀事件，后者为额外的批量读、标量读及物理步样本。`summary.json` 汇总 7 组。历史 `whole_potato` 下的 `states.npz`、`native_steps.npz` 等由独立工程解释，详见[版本索引](../../experiments.md)。

## 34 号对照与 35 号逐刀调速

[时序控制器](../../../cooking/coordination.py)以 10 ms 为一个控制步。34 号配置中的基础周期为 176 步，固定种子 28019 的底层策略增加 10 步。35 号新增调度器后，逐刀目标以 `coordination[].target_s` 为准。首刀尚无前一切面，九刀只测八个间隔。

| 文件或字段 | 解释 |
|---|---|
| `round0/model.json`、`actor1.json` 至 `actor5.json` | 更新前的均匀随机策略和各轮更新后的策略。包含底层配置、调力网络、动作表与调度器权重。运行时仍需本地仿真资产与 MCUT |
| `roundN/update.json` | 决策数、价值损失、裁剪比例、每次切开数与全程完成数。round2 使用 actor2，更新后导出 actor3 |
| `episode.json` | seed 是上层抽样种子，空值表示取最大概率。底层种子在 model.json。steps 逐刀记录观测、动作编号、对数概率、回报、退腕步数与换指配置。提前停止见 metrics.reason |
| `evaluation/report.json` | scheduler 标明 control 或 ppo。decisions 为底层决策，coordination 为上层决策，action 从零索引 timing_actions。wrist 和 transfer 记录本组实际采用的左手指令 |
| `metrics` | max_beat_error_s 比较各次实际间隔与各自目标。interval_range_s 比较实际间隔的最大值与最小值。前者为零时仍可能不匀速。contact 为入料下刀采样中护具受力的比例 |

只有全程结束且通过收尾检查才记为 success。批量评估仅保存决策和指标，不导出逐帧轨迹。[复算与训练](../../../tutorials/cutting.md)

## 食材物理 V1

[独立入口](../../../cooking/food/__main__.py)的试验台报告 `report.json` 使用 schema 1。每个 `results` 样本记录生效的材料、缩放、网格摘要、压入和滑移结果。`cuts` 中每刀独立，`trace` 依次为深度 mm、模型阻力 N、已切面积比例。峰值包含触发停止的采样点。`complete` 表示闭合分割成功，另看 `two_parts` 判断是否恰为两块。失败状态包括 `compression_limit`、`force_limit`、`incomplete` 和 `geometry_error`。无法加载或滑移试验失败时样本有 `error`。另存 `index.html`、`summary.csv` 和适用时的 `potato_m.ply`。

双臂保留原回放格式。`report.json` 新增 `physics` 和各刀的 `cut_fraction`、`max_ligament_mm`。`blade.csv` 只记下降受载步，列为仿真时间 s、刀序号、深度 m、刀速 m/s、阻力 N、截面已切比例。失败时查看 `failure.json`。

## 食材物理 V4

[豆腐三连切](../cutting/chronicles/2026-12-26-tofu-guard-v4.md)每组保存 2,310 个控制帧和 11,550 个物理步。`trial.npz` 的 `phase`、`qpos` 每 10 ms 一帧，`records`、`tool`、`strain` 每 2 ms 一行。控制帧从零编号，第 i 帧对应物理步切片 `[5*i:5*i+5]`。报告中分离事件的 `tick` 为已完成的控制帧数。

`contacts.csv` 中 `guard_n` 是刀面与护具的法向接触力，`middle_n` 是中指指腹对豆腐的载荷，单位均为 N。只在 `guard_n > 0` 时读取 `contact_x/y/z`，无载时的零坐标为占位值。`contact_y`、`middle_y`、`wrist_y` 和 `edge_y` 均为世界坐标，单位为 m。`compression` 是局部竖向压缩比例。`report.json` 的 `continuous` 从首次贴刀起统计，`events[].descent` 只覆盖单刀下行阶段。
