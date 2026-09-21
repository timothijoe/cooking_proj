# 单手自适应倒手

从仓库根目录运行：

```bash
# 无窗口运行一轮，输出 report.json 和 rollout.npz
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_single_hand_adaptive.py

# 实时 MuJoCo Viewer；空格暂停，关闭窗口退出
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_single_hand_adaptive.py --view

# 让指尖保持接触，连续观察三段后退
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_single_hand_adaptive.py --view --retreat-repeats 3
```

动作顺序是：手从初始化腕位垂直下降并建立三指接触，指尖保持时腕部向后移动，随后手指
抬起并换到下一个落点。默认向后方向是世界 +Y，桌面高度是下降边界；土豆高度不会作为
观测提供。

观测和报告中的三枚触觉值对应食指、中指、无名指。当前 MuJoCo 使用末节/指甲邻近接触
网格作为触觉代理，不能当作真实硬件读数。输出目录默认位于
`local/outputs/potato/single_hand_adaptive/`，已存在的目录不会覆盖。

这是参考仿真动作，土豆是固定标称刚体，不产生切片，也不连接真实机器人。
