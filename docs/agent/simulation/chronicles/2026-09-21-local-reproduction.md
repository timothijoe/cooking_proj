# 2026-09-21 本机配置与复现

工作区 `/home/linux/sep_project/cooking_proj`，Linux、Python 3.12、RTX 4090。
使用项目 `.venv`，未连接真机。官方 Wuji2 资源提交核对为
`c2cd7f8d1ef8b6dc8cb907c17daa5a88b4442d95`。

## 已核对资源

- 一代机器人资产、Tianji 模型和切菜初始 NPZ 已存在。
- 二代最小 PPO 的 `policy.zip`、`reference.npz`、`manifest.json` 已存在。
- 当前工作区中未找到一代切菜 `dynamic_regrasp_angle_gate/policy.zip`。
  一代切菜用零残差参考控制运行，不代表恢复历史 PPO。
- 二代现有参考倒手模型无右臂与刀；二代完整双臂切菜尚未实现。
- V1 证据清单中初始录制和 39 项模型资源的 SHA-256 全部匹配。

## 本机验证

- `twin-sim hand-demo --headless` 正常退出。
- `twin-sim guarded-chop --headless --final-hold 0`：`success=True`，
  5 刀、4 次退手、总后移 80 mm、最小距离 57 mm。
- 一代独立倒手（`--support-repeats 3`）：三次移指、九段退腕，
  `HOLD / succeeded`，土豆最大位移 4.529 mm。
- 二代独立倒手：三次移指、九段退腕，`HOLD / succeeded`，
  土豆最大位移 2.098 mm、最大落点误差 1.775 mm。
- 二代独立手一秒开合：最大跟踪误差 0.046937 rad，MuJoCo 警告全零。
- `test_wuji2.py` 与 `test_wuji2_regrasp.py`：15 passed，含随机形状和末尾保持。
- EGL 离屏渲染初始化成功。
- 一代切土豆参考控制完成三轮；`termination_reason=complete`，但
  `is_success=false`：最大土豆位移 8.375410 mm 超过 5 mm 门槛。
  此数值与 V1 归档的 reference 结果完全一致。刀手接触力为零，
  最小刀手距离 2.759 mm。不可将流程完成写成稳定性验收通过。
- 二代已有 PPO 复制到独立目录后校验并加载：`success=true`、
  `reference_complete=true`、`fault=""`，位移 3.920 mm、落点误差 1.467 mm。
- `test_dynamic_regrasp.py`、`test_hand_first_knife.py`、
  `test_wuji2_minimal_rl.py`：21 passed；两组测试合计 36 passed。
- `pip check` 无依赖冲突。最终核心版本：MuJoCo 3.10.0、NumPy 2.5.2、
  Gymnasium 1.3.0、PyTorch 2.14.0+cpu、Stable-Baselines3 2.9.0；
  视频依赖 ImageIO 2.37.4、imageio-ffmpeg 0.6.0、Pillow 12.3.0。
  前一组二代测试在 NumPy 2.5.3 下执行，随后为匹配已有策略降至 2.5.2；
  最终版本下二代三轮视频与 PPO 回放均成功。

## 视频与报告

以下路径均相对于 `local/outputs/reproduction_20260921/`：

| 任务 | 视频 | 报告 |
| --- | --- | --- |
| 一代参考切土豆 | `wuji1_cut/dynamic_regrasp.mp4`（23.60 秒） | `wuji1_cut/evaluation.json` |
| 二代三轮参考倒手 | `wuji2_video/reference.mp4`（17.88 秒） | `wuji2_video/report.json` |
| 二代单次 PPO 倒手 | `wuji2_ppo/replay.mp4`（14.56 秒） | `wuji2_ppo/replay.json` |

视频均为 H.264、800×608、25 fps，已检查视频元数据及一代/二代预览画面。
交互 Viewer 尚未人工验收；没有重新训练或恢复一代历史权重。

## 后续：二代拇指、小指避让姿态修正

用户在 Viewer 中发现两指姿态与一代不同。核查确认：一代保留录制中的弯曲姿态，
二代初始化只配置三根工作手指，拇指、小指目标均为零，并非关节索引串位。
二代现显式使用按官方关节名称配置的避让角度（单位度）：
拇指 CMC flex/abd、MCP、IP 为 `[0, -15, 55, 25]`；
小指 MCP flex/abd、PIP、DIP 为 `[10, 10, 65, 35]`。
目标全程保持，使用原有有限力执行器和碰撞模型。

标称三轮、九段退腕成功，最大土豆位移 2.158 mm、最大落点误差 1.781 mm；
手部自接触和辅助指接触土豆的峰值载荷均为零。
`test_wuji2_regrasp.py` 与 `test_wuji2_minimal_rl.py` 合计 16 passed，
覆盖标称和 100/101/102 随机形状、新参考生成与回放、策略包导出加载。
既有 PPO 包按冻结参考识别并保留原零位初态，另行加载验证仍为 `success=true`。

新视频：`local/outputs/reproduction_20260921/wuji2_parked_video/reference.mp4`；
同目录 `report.json` 包含姿态配置与结果。已检查视频预览，并重新打开修改后的二代 Viewer。

输出保存在 `local/outputs/reproduction_20260921/`，与原历史结果分开。
安装和交互启动方法见 [本机教程](../../../../tutorials/potato_demo_local.md)。

## 阶段收尾：Viewer 观察与文档归档

本阶段基于 `4d6a275` 加未提交工作区。上文“交互 Viewer 尚未人工验收”描述的是
首次离屏复现阶段；之后实际打开了一代切土豆和二代倒手窗口，用户观察后指出二代
辅助两指姿态差异。修正后重启二代窗口，用户给出正面反馈。
这补充了人工外观观察证据，不代表所有按键、故障工况和长时间运行已完成系统验收。

实现结果：新增 `scripts/setup/create_potato_env.sh` 和
`scripts/simulation/run_potato_demo.sh`；修改二代参考初始化、冻结参考的初态兼容选择，
并补充全程辅助指目标不变的回归断言。原一代控制器、官方模型资源和既有策略权重未改写。
两代模型与录制资源、虚拟环境、视频和报告仍留在被 Git 忽略的本地目录。

本次共两组不同阶段的测试证据：手形修正前 15 + 21 项通过；修正后相关 16 项通过。
不能把它们相加称作当前版本的全量测试。旧策略在修正后另作实际加载/回放，成功；
没有重新训练策略，也未连接真机。缺失的一代历史切菜权重仍是原 V1 完整复现的阻碍。

按文档体系归档：本篇永久保留阶段过程；当前功能事实分别维护在
[二代参考倒手](../evolution/wuji2-regrasp.md)、
[二代最小 PPO](../evolution/wuji2-minimal-rl.md)、
[土豆能力边界](../evolution/potato-regrasp.md)和
[一代参考微技能](../evolution/regrasp-microskill.md)。
同步更新领域索引、当前状态、仿真接口、能力清单及操作者教程。
本轮只是文档整理，不重复运行昂贵仿真；依据已有输出和测试结果核对事实，
检查文档本地链接、引用文件、Shell 语法和 diff。未创建本地提交，未执行 push。
