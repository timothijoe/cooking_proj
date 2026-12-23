# 数据格式与时间基准

路径以单次运行目录为基准。下述格式以 20 号快照代码为准，当前没有统一的 schema 版本字段。读取 NPZ 使用 `allow_pickle=False`，先检查字段和形状，再选择解码器。不得把外部历史文件直接套用新格式。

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

`report.json` 有 mode、pieces、cuts、events、duration_s 和 success。双臂增加 cycles、min_knife_hand_y_mm、peak_stock_drift_mm，750 另有 assembly。事件的 edge 和 bottom_m 使用 m，peak_drag_n 使用 N，volume_error 是相对误差。`display.xml` 中 `@ASSETS@/` 由加载器替换为实际模型根。

| `rollout.npz` | 形状与语义 |
|---|---|
| phase、time_s | (T,)，SPLIT 可能与前一帧同刻，勿用时间除以 dt 直接索引 |
| qpos、qvel | (T,A)，这里仅保留机器人轴。A 为 34、54 或 0，不能续算完整物理状态 |
| names、poses | (M,) 名称及 (T,M,7) 世界系 xyz 米 + wxyz。回放按 names 顺序写入 mocap，退役体隐藏到 Z = −2 |
| loads_n | 双臂 (T,3) 左手法向力，夹具批切 (T,0) |

20 号 T=3792、A=54、M=19。19 个槽位表示 10 代主体网格加 9 个新片，最终只显示 10 块。16 片批量版 M=81，含 guide。按 time_s 搜索最近先前帧，重复时间取最后一条。桌面视频帧数与控制样本数不同。

## Isaac 记录

`demo16/report.json` 保存两次就绪毫秒数和几何验收。`events.json` 记 TARGET_SPLIT、SLICE_RELEASE 和夹具释放，`body_trace.json` 按 prim 路径保存每帧原生位姿，`frame_index.json` 对应摄像机帧。Isaac 张量四元数为 xyzw，与 MuJoCo 顺序不同。`frames/` 供编码，`meshes/` 保存各代网格。

基准每组有 `report.json` 和 `raw_times.json`，前者 rows 为逐刀事件，后者为额外的批量读、标量读及物理步样本。`summary.json` 汇总 7 组。历史 `whole_potato` 下的 `states.npz`、`native_steps.npz` 等由独立工程解释，详见[版本索引](../../experiments.md)。
