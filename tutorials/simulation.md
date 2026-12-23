# 单手适应不同高度

需要基础模型。在项目根目录新建两次实验。

```bash
uv run --locked python -m cooking --height-mm 40 --segments 3
uv run --locked python -m cooking --height-mm 66 --dual
```

第一条将同一次退腕分三段，只移指一次。第二条加入停放的右臂。比较 `peak_tip_drift_mm`、`wrist_retreat_mm`、`peak_food_drift_mm` 和 `landing_xy_error_mm`。腕退目标 14 mm，移指目标 10 mm，落点误差应小于 3 mm。

同一进程内连续执行两次可以用下面的示例，只打印结果。

```bash
uv run --locked python - <<'PY'
from cooking.robot import Robot
from cooking.regrasp import Regrasp
task = Regrasp(Robot())
for turn in (1, 2):
    for phase in task.run():
        pass
    print(turn, task.phase, task.observe()["fingertip_tactile_n"])
PY
```

预期两次 HOLD。Ctrl+C 停止。出现 FAULT 后先检查模型和初姿，再新建任务。不要取消接触保护。需要持刀时使用[切割任务](cutting.md)。
