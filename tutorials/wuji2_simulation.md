# Wuji 二代手仿真

当前新入口默认使用 **Wuji Hand 2 Beta 2 左手**；Beta 1、右手和带安装座模型均可选择。
使用官方 MuJoCo 模型的质量、关节轴、限位、执行器力限制和碰撞网格。
目前提供独立手部关节运动、指尖接触读数，以及安装到 Tianji 左臂上的参考倒手任务。
需要同时由右臂持刀时，使用新增的[独立双臂切菜入口](wuji2_chopping.md)，本页无刀入口保留。

最小三维残差 PPO 的训练、策略包导出与独立回放见 [Wuji2 最小 RL 链路](wuji2_minimal_rl.md)。

## 运行

仓库根目录，使用已有 `.venv`：

```bash
# 无窗口：四秒开合演示，默认不会打开窗口
.venv/bin/python scripts/simulation/run_wuji2.py

# 实时三维窗口，可旋转/缩放；关闭窗口退出
.venv/bin/python scripts/simulation/run_wuji2.py --view

# 右手、带安装座；--revision beta1 可以切换旧的二代修订版
.venv/bin/python scripts/simulation/run_wuji2.py --side right --with-mount --view

# 悬空固定手腕，保持张开姿态；仍然执行真实物理积分
.venv/bin/python scripts/simulation/run_wuji2.py --hold --view

# 一秒运动后的图片与运行报告（需要 EGL 和 Pillow）
MUJOCO_GL=egl .venv/bin/python scripts/simulation/run_wuji2.py \
  --duration-s 1 --snapshot local/outputs/wuji2/left_beta2.png \
  --report local/outputs/wuji2/left_beta2.json
```

画面为银色手体、浅蓝色指尖触觉垫。程序使用有限力位置执行器推进 `mj_step`。
窗口隐藏碰撞网格的半透明叠加，实际碰撞继续启用。
当前相机按官方腕坐标显示，手指向下。开合是小幅关节演示，不加载 PPO。

Beta 2 的五个指尖载荷是 MuJoCo 接触法向力的总和，单位 N；空中无接触为零。
它不产生真实传感器的 3×5 压力阵列，也未建模传感器噪声、延迟或材料形变。
Beta 1 没有安装触觉垫碰撞体，载荷接口明确报告不可用。

## 模型位置与恢复

官方来源：[wuji-technology/wuji-description](https://github.com/wuji-technology/wuji-description)。
本项目固定版本 `v2026.9.11`，提交 `c2cd7f8d1ef8b6dc8cb907c17daa5a88b4442d95`，MIT 许可。

```text
local/assets/wuji-description/hand2/
  hand2_beta1/body/{urdf,mjcf,meshes}/
  hand2_beta2/body/{urdf,mjcf,meshes}/
```

每版包含左右手及 `_with_mount` 模型。URDF 同时提供相对网格路径与 `-ros.urdf` 版本。
当前下载只包含仿真必需目录，未下载 USD 或 STEP CAD。
资源在 Git 忽略的 `local/` 中，约 45 MB（含稀疏仓库），可通过 `COOKING_LOCAL_ROOT` 重定位。

新机器恢复（目标目录应不存在，已有目录不覆盖）：

```bash
git clone --filter=blob:none --sparse https://github.com/wuji-technology/wuji-description.git local/assets/wuji-description
git -C local/assets/wuji-description checkout --detach c2cd7f8d1ef8b6dc8cb907c17daa5a88b4442d95
git -C local/assets/wuji-description sparse-checkout set \
  hand2/hand2_beta1/body/urdf hand2/hand2_beta1/body/mjcf hand2/hand2_beta1/body/meshes \
  hand2/hand2_beta2/body/urdf hand2/hand2_beta2/body/mjcf hand2/hand2_beta2/body/meshes
```

设置了 `COOKING_LOCAL_ROOT` 时，将上述下载目标替换为该资源根下的 `assets/wuji-description`。

## 机械臂安装与连续倒手

```bash
# 无窗口验证：默认每轮三段退腕，连续三轮，共九段退腕/三次移指
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_regrasp_microskill.py --hand-model wuji2

# 实时三维演示：自动完成三轮后保持；鼠标旋转/缩放，X 重置再演示
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_regrasp_microskill.py --hand-model wuji2 --view --auto

# 手动请求：R 倒手一次，H 中止/保持，X 重置
.venv/bin/python scripts/simulation/run_regrasp_microskill.py --hand-model wuji2 --view

# 视频和逐步指标
MUJOCO_GL=egl OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_regrasp_microskill.py \
  --hand-model wuji2 --video --output local/outputs/potato/wuji2_regrasp/demo
```

默认输出 `local/outputs/potato/wuji2_regrasp/report.json`，包括每轮实际后移、落点误差、
土豆位移、触觉垫载荷与末节总载荷。`--randomize-shape --seed 100` 可测试随机形状。
在原一代运行器中显式选 `--hand-model wuji2`；不加此参数仍运行一代，保留已有实验。

当前姿态的标称回合完成九段退腕、三次移指，土豆最大位移约 2.158 mm，
最大落点误差约 1.781 mm。可观看已生成的视频
`local/outputs/reproduction_20260921/wuji2_parked_video/reference.mp4`。

当前为确定性参考控制，没有加载或重训 PPO。安装变换是仿真坐标适配，尚未实测机械接口。
参考演示中的拇指、小指保持弯曲避让，不参与土豆支撑。
历史 PPO 包仍按其冻结参考恢复旧零位初态，不能自动套用新的姿态；新生成参考采用新姿态。
实现和验证详情见[二代倒手说明](../docs/agent/simulation/evolution/wuji2-regrasp.md)。
二代末节外壳也参与接触，控制使用“末节外壳 + 触觉垫”的理想总载荷避免漏判受力；
报告中 `sensor_pad_loads_n` 独立保留蓝色垫的真实仿真载荷。某些阶段中指、无名指主要
由外壳承力，触觉垫读数可能为零，不能将该控制器称为只靠实际指尖触觉完成倒手。

## 后续策略适配

二代指序仍是拇指、食指、中指、无名指、小指，各四个关节，但应使用二代的名称、
坐标与限位。旧的一代 20 维录制、初始手形和 PPO 权重不能直接作为二代输入。

已完成仿真安装变换、三指可达初始姿态、基于新指尖几何的 IK/接触目标和参考倒手。
单次二代策略已有[独立训练入口](wuji2_minimal_rl.md)；本三轮参考入口不加载策略。
下一层工作是让接触区域更集中到传感垫、建立三轮二代训练配置，
然后核对真机安装与反馈。当前入口不改变旧版倒手模型和已有回放结果。
官方说明二代驱动增益仍有沿用前代标定的部分；应在实机辨识后评估其接触准确性。
