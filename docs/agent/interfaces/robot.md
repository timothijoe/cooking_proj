# Python 运动接口

[场景](../../../cooking/scene.py) → [机器人](../../../cooking/robot.py) → [任务](../../../cooking/regrasp.py) → [记录](../../../cooking/metrics.py)。坐标使用世界系，右手旋转，位置 m、关节角 rad、速度 rad/s、载荷 N、时间 s。

| 调用 | 数据与约束 |
|---|---|
| `Robot(models=None, height=0.052, dual=False)` | 生成基础模型，`height` 为米。命令行才用毫米。`Models` 传臂、手路径及安装变换 |
| `reset(arm, hand)` | 复位物理状态，设置左臂 7 轴、左手 20 轴。新任务初始化也会复位 |
| `fk(q, side="left")` | 7 个关节角进，世界位置 (3,) 与旋转 (3,3) 出，参考体名为 `left_link7` 或 `right_link7`，750 对应重命名的 TCP |
| `ik(pos, rot, seed, side="left")` | 由相同参考体和 7 轴种子求关节解，输入旋转必须正交且保持朝向。模型需含指定侧 |
| `fingers(arm, seed, tips, dip)` | 左臂解、20 维左手种子、(3,3) 标记点、(3,) 末节关节目标，返回 20 维左手解 |
| `command(left=…, right=…, hand=…)` | 各项可选，组合输入先全检再更新。right 指右臂，hand 指左手。750 右手由专门的握持控制设置 |
| `step(steps=5)` | 正整数个物理步，返回食指、中指、无名指的均值载荷。`forces()` 只统计映射到主体的末节和传感器接触 |
| `Regrasp(robot, home=…, retreat=0.014, stride=0.010, segments=1)` | retreat 和 stride 都在 (0,0.02] m，segments 为 1 或 3。`run()` 是惰性生成器，需迭代至结束 |
| `observe()`、`record(task, folder)` | 前者返回当前观测，后者创建新目录并返回 trace 和 report。单手任务捕获部分运动错误后记录 FAULT，其他错误可直接抛出 |

左手顺序为拇指四轴及食、中、无名、小指各四轴。拇指为 CMC 屈伸、外展、MCP、IP，其余均为 MCP 屈伸、外展、PIP、DIP。手部索引通过名字解析。不要把 MuJoCo 的 qpos 数组直接发送给设备。

维护中注意 `task.phase` 和外层 `Slicer.run` 产出的刀具阶段不同。切割使用 `approach` 和 `move`，不会自动触发单手 `run` 的所有异常包装。切割失败需保留异常和残留目录。
