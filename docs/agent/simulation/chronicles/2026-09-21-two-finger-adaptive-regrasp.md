# 2026-09-21：独立二指倒手版本

用户要求保留三指版本，新增食指、中指工作的二指版本。本阶段新增独立控制器、
脚本和专用测试，复用共享状态机但未修改三指控制器、运行脚本或父类。
工作区已有的三指循环播放改动属于此前请求，本阶段保留。

无名指初始化时收起，在线不参与 IK 或载荷调节，保留碰撞并计入辅助指接触监测。
反馈为两路末节外壳与传感垫的法向力代理。物体旋转作为新增诊断，尚无真机接口。

本机 Python 3.12.7、MuJoCo 3.10.0、NumPy 2.5.3，Hand 2 模型提交
`c2cd7f8d1ef8b6dc8cb907c17daa5a88b4442d95`。无窗口证据目录：

- `local/outputs/potato/two_finger_adaptive/20260921_173353/`：一段退腕，
  `HOLD / succeeded / completed=1`，最大物体漂移 1.989 mm、旋转 0.371°。
- `local/outputs/potato/two_finger_adaptive/20260921_173345/`：三段退腕，
  `HOLD / succeeded / completed=1 / wrist_retreats=3`，最大漂移 3.108 mm、旋转 0.786°。

两种模式辅助指与物体接触峰值、手部自碰撞载荷均为零。
`test_two_finger_adaptive.py`、`test_single_hand_adaptive.py`、`test_wuji2_regrasp.py`
合计 `10 passed in 85.03 s`。二指 Viewer 已以 `--view --loop --retreat-repeats 3` 启动。

二指漂移大于三指，不能据此认定二指更稳定；本次仅验收标称土豆上的单轮及分段退腕，
未验证苹果或形状泛化。循环窗口回放同一次仿真轨迹，不代表连续倒手或真机验收。
当前能力和启动方式见[二指功能文档](../evolution/two-finger-adaptive-regrasp.md)。
