# 39 号 · 无特权接触输入的学习估计倒手

在当前 750 + Hand 2.2 场景中，将三指真实接触反馈替换为学习得到的负载代理，完整执行接近、建立支撑、带压退腕、卸载移指、重新落指和保持。右臂与刀具停放，没有执行切割。不是整套切菜 PPO 的重训，也不是端到端关节动作策略。

## 策略输入和真值边界

网络逐指读取四个关节的以下数据：实际角度 q、速度 v、名义目标减实际角度、实际送入伺服的目标减实际角度。每项四维，共 16 维；拼接当前、10 ms 前、40 ms 前的数据，加三维手指编号，共 51 维。训练与运行使用相同的因果特征函数，不读取未来帧。

不输入接触力、接触点、接触数量、物体位置、物体高度、物体几何或任务时间。阶段标签也不输入估计网络。名义目标来自倒手规划；实际发送目标包含原低层控制器的模型偏置补偿，是已知控制量。

| 使用位置 | 是否允许真实接触力 |
|---|---|
| 参考控制器生成示范 | 允许，属于训练数据来源 |
| 网络训练输入 | 不允许，只用上述关节信号 |
| 监督标签 | 允许，训练网络预测三指法向载荷代理 |
| 学生执行中的调压、接触确认、阶段切换 | 不允许，全部使用网络估计 |
| 独立评估与可视化 | 允许，但不能影响本次控制动作或提前终止 |

网络输出逐指负载估计，原有规则控制器据此产生 Z 调整量、判断支撑稳定和卸载。`task.loads` 在学生运行中始终是网络输出，覆盖初次触碰、压稳、退腕、卸载检查、重新落指、支撑丢失和过载判断。原 `robot.forces()` 被替换为抛错函数，避免遗留调用。

评估器仍记录真实接触，但与学生返回通道分开。没有额外的真实接触保护替学生中止。真实过载、失去支撑或未恢复载荷会在事后报告失败，不能因为估计器认为成功就通过验收。

FK/IK、已知台面高度和机器人模型仍保留；关节标记点是机器人运动学量。低层沿用当前位置 PD 加模型偏置补偿的仿真伺服，没有把 38 号单指台架的全部参数搬入倒手。这不代表消除了所有理想建模条件，尤其尚未模拟传感噪声、模型误差和实际通信。

## 学习和数据划分

[实现](../../cooking/proprio_regrasp.py)使用 51→32→16→1 的 tanh 网络，三指共享权重并通过编号区分。输出裁剪到 0–4 N；该数值是同一仿真域内的代理，未做真机力值标定。

训练数据为 9 次完整示范及各自的无食材指令重放：食材高度 40/46/52/58/64 mm；52 mm 场景另采集 0.45/0.65 N 的参考调压目标，以及关节库仑摩擦 0.0005/0.001 N·m。无食材重放保持原指令，但移走土豆并关闭其碰撞，标签为零，用于减少仅凭姿态识别阶段的捷径。

验证数据为高度 43/55/61 mm 的独立示范及无食材重放。按整次运行划分，配对重放不能跨分组。训练集 24,372 个逐指样本，验证集 15,960 个；训练前先按原始 100 Hz 记录构造历史，再对训练样本取半。训练 601 个更新步，按验证误差选择第 600 步，测试前冻结模型。

验证集全样本 MAE 约 0.00256 N，P95 约 0.0117 N。这个离线误差包括无接触样本，不能代替真实闭环评估，也不能推断真机精度。

## 闭环倒手结果

以下为新模型自行驱动的完整物理运行，未逐帧回放教师动作：

| 场景 | 完整倒手及独立评估 | 最大指尖漂移 | 全程负载估计 MAE |
|---|---|---:|---:|
| 49 mm，高度未用于训练 | 通过 | 0.461 mm | 0.00342 N |
| 52 mm，标称场景对照 | 通过 | 0.447 mm | 0.00371 N |
| 57 mm，高度未用于训练 | 通过 | 0.443 mm | 0.00421 N |
| 66 mm，超出训练高度上界 | 通过 | 0.511 mm | 0.00542 N |
| 52 mm，摩擦 0.00075 N·m | 通过 | 0.444 mm | 0.00714 N |
| 52 mm，摩擦 0.0015 N·m（高于训练上界） | 通过 | 0.413 mm | 0.01382 N |
| 52 mm，换位距离 8 mm | 通过 | 0.447 mm | 0.00393 N |
| 52 mm，换位距离 12 mm | 通过 | 0.447 mm | 0.00370 N |

八组均完成约 14 mm 带压退腕、抬指换位和重新支撑。支撑退腕段的真实载荷总体范围约 0.323–0.647 N，最大指尖漂移 0.511 mm。最后 20 个控制样本三指真实载荷均处于 (0.38,0.75) N，换位中段实际卸载通过，整段真实峰值载荷均小于 3 N。

评估同时使用原有指尖漂移、食材位移、腕部行程、落点误差和指节展开指标。标称场景与变换位距离运行共享部分前段动作，八组不是八次独立随机泛化试验。当前仅有同一种平底食材形状，不能推广到任意食材或切刀扰动。

## 特权信息隔离验证

1. 学生使用真实估计模型，重新运行 52 mm 标称场景，但把**评估通道**的接触读数替换成全零。整段 qpos、qvel、目标指令、网络输入、估计输出和阶段序列，与正常记录逐值相同。学生仍完成动作，只有评估报告因虚假的零载荷而失败。
2. 真正移走食材再运行学生，6.50 秒后因估计不到接触而报告 `No food detected`，没有假装完成支撑。参考力始终为零，估计平均误差约 0.00034 N。
3. 单元测试把评估读数换成 999 N，指令、状态和网络输入仍不受影响；测试了未来帧不能改变过去特征、训练与在线历史构造一致。

新测试及相关回归共 14 项通过。评估器能访问仿真接触是为了验证；它的输出不是学生输入。

## 复算与工件

```bash
# 生成参考示范与无食材对照。
OPENBLAS_NUM_THREADS=1 uv run --locked python -m cooking.proprio_regrasp collect local/research/experiments/proprio39-data-new --workers 3

# 本机已有可选 PyTorch；基础执行环境无需安装 PyTorch。
PYTHONPATH=local/runtime/learning/torch_cpu OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 uv run --locked python -m cooking.proprio_regrasp train local/research/experiments/proprio39-data-new/model.json --data local/research/experiments/proprio39-data-new

# 冻结模型，运行八组闭环测试。
OPENBLAS_NUM_THREADS=1 uv run --locked python -m cooking.proprio_regrasp test local/research/experiments/proprio39-evaluation-new --model local/research/experiments/proprio39-data-new/model.json

# 只读轨迹制作原速演示。
MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1 uv run --locked python -m cooking.proprio_regrasp_film local/research/experiments/proprio39-evaluation-new/student-0
```

采集、模型和执行输出均需新目录；视频渲染会写入所选学生记录目录。默认单次 `student` 为 52 mm，可用 `--spec` 提供环境参数 JSON。

本机已完成的工件：

- `local/research/experiments/proprio39-data/`：示范、无食材对照、模型 `model.json`、训练曲线和数据来源。
- `local/research/experiments/proprio39-evaluation/`：八组学生运行、`summary.json` 和 `verification.json`。
- `student-0/proprio_regrasp.mp4`：49 mm 场景原速倒手；蓝条为参与控制的估计载荷，橙条为仅作评估的参考载荷。
- `local/research/experiments/proprio39-zero-audit/`：篡改评估读数后的整段隔离复核。
- `local/research/experiments/proprio39-empty/`：真正移走食材后的闭环负对照。

[输入与隔离测试](../../tests/test_proprio_regrasp.py) · [原倒手阶段](../agent/simulation/evolution/regrasp.md)
