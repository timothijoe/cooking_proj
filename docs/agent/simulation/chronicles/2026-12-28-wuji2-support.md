# 2026-12-28 · 支撑指补偿与移除海绵的对照

在[五组倒手试验](2026-12-28-wuji2-sponge.md)后，继续核对两个问题。支撑指在腕部移动时如何维持落点？失去食材反力后，机械臂还能否走出相同轨迹？本次只复核离线数据，未连接真机。

## 第一步的支撑指动作

取[协同抬腕轨迹](../../../../local/research/experiments/wuji2_sponge_tj_v1/nominal/trajectory.npz)第 120 行和第 211 行，行号从零开始。以首次稳定支撑的 0.605 s 为基准，1.060 s 时腕部已退 1.70 mm、上抬 2.58 mm。下表角度和位移取两帧之差，接触力为后一帧所在控制周期内十个物理子步的平均法向力。

| 指标 | 食指 | 中指 | 无名指 |
|---|---:|---:|---:|
| MCP 屈伸变化 ° | −6.04 | +3.63 | +3.62 |
| MCP 侧摆变化 ° | −1.00 | +0.61 | +0.42 |
| PIP 变化 ° | +5.48 | −4.29 | −4.20 |
| DIP 变化 ° | +5.18 | −3.49 | −3.65 |
| 指尖相对桌面后退 mm | 3.36 | 0.30 | 0.29 |
| 指尖高度变化 mm | +8.09 | −0.23 | −0.16 |
| 接触力 N | 0.00 | 0.32 | 0.31 |

中指和无名指的近端及远端指间关节同时展开。腕部上抬期间，两指仍轻压海绵。第一步结束时，腕部退约 4 mm，食指退 8.07 mm，中指和无名指沿退腕方向的净位移均小于 0.01 mm。

## 移除海绵，重放相同的控制指令

从原场景移除自由海绵，保持重力、桌面、机械臂和手部模型。用相同的初始逆解和原先记录的 27 路伺服指令推进 1,026 个控制周期，不再运行找接触和换组逻辑。每个控制周期末按相同时间戳比较腕部安装座 `r_mount` 的世界位置。

| 差值统计 | 最大值 mm |
|---|---:|
| X 轴绝对差 | 0.023 |
| Y 轴绝对差 | 0.072 |
| Z 轴绝对差 | 0.206 |
| 逐帧三维距离 | 0.219 |

在这个模型和这组指令下，移除指尖反力后腕部仍能完成相近的轨迹。该对照只检验已记录指令对接触的依赖程度。正常闭环运行时，缺少海绵会触发探触失败。试验没有测量真机承载能力，也没有验证控制器在接触突然丢失时的硬件响应。

## 离线复核方法

在仓库根目录执行以下命令，输出三轴最大绝对差和最大三维距离，单位为毫米。

```bash
local/runtime/sponge_v1/bin/python - <<'PY'
import xml.etree.ElementTree as ET
from pathlib import Path
import mujoco as mj
import numpy as np
from cooking.sponge.transfer import LAND, START, Planner

base = Path("local/research/experiments/wuji2_sponge_tj_v1/nominal")
root = ET.parse(base / "model.xml").getroot()
world = root.find("worldbody")
world.remove(world.find("flexcomp"))
m = mj.MjModel.from_xml_string(ET.tostring(root, encoding="unicode"))
d = mj.MjData(m)
d.qpos[:] = Planner(m).solve(START, LAND)
mj.mj_forward(m, d)
with np.load(base / "trajectory.npz") as trace:
    delta = []
    for ctrl, wrist in zip(trace["ctrl"], trace["wrist"], strict=True):
        d.ctrl[:] = ctrl
        mj.mj_step(m, d, nstep=10)
        mj.mj_forward(m, d)
        assert d.ncon == 0
        delta.append(d.body("r_mount").xpos - wrist)
mm = np.asarray(delta) * 1000
print(np.abs(mm).max(axis=0), np.linalg.norm(mm, axis=1).max())
PY
```

## 讨论结论

明确由机械臂承担自身和手部重量，手指负责轻压食材。后续拟以[一个倒手意图](../evolution/wuji2-sponge.md)共同规划腕部与各指的运动，提前补偿腕部位移，再由反馈修正。是否主动抬腕、抬多少仍待讨论。
