# 本机 Wuji / Wuji2 土豆演示

所有命令从 `cooking_proj` 根目录运行，仅使用 MuJoCo 仿真。

## 环境

```bash
./scripts/setup/create_potato_env.sh
```

创建项目独立 `.venv`，安装基础包、土豆任务、CPU PyTorch 与视频依赖。
MuJoCo、NumPy、Gymnasium、PyTorch、Stable-Baselines3 版本与已有二代策略清单匹配。
模型和录制数据仍需按 `manifests/local-assets.yaml` 恢复，安装脚本不下载它们。

## 一代：双臂切土豆参考演示

```bash
# 无窗口计算轨迹并保存报告
./scripts/simulation/run_potato_demo.sh wuji1

# 交互三维回放：空格暂停；1/2/3 切换视角；关闭窗口退出
./scripts/simulation/run_potato_demo.sh wuji1 --view

# EGL 导出视频 dynamic_regrasp.mp4
./scripts/simulation/run_potato_demo.sh wuji1 --export
```

采用 `potato_tactile.md` 的三轮、每轮三次支撑、左手落稳后刀跟进参数。
默认执行零残差参考控制，没有加载 PPO。历史
`dynamic_regrasp_angle_gate/policy.zip` 不在当前工作区，故这不等于复现原 V1 PPO。
恢复匹配权重后可追加 `--policy /absolute/path/to/policy.zip`。
土豆是刚体，刀具动作不会产生真实切片。
本机三轮参考演示动作完成，但最大位移 8.38 mm，超过 5 mm 验收线，
`evaluation.json` 中 `is_success=false`；与归档 reference 结果一致。

## 二代：土豆三轮倒手参考演示

```bash
./scripts/simulation/run_potato_demo.sh wuji2
./scripts/simulation/run_potato_demo.sh wuji2 --view
./scripts/simulation/run_potato_demo.sh wuji2 --video
```

官方 Beta 2 左手，自动完成九段退腕、三次移指。窗口内 R 请求、H 保持、X 重置。
二代现有场景没有右臂和刀；此入口演示支撑/倒手，不能称作二代双臂切菜。
视频为 `reference.mp4`，状态与逐步指标为 `report.json`。

以上包装脚本每次建立独立时间戳目录并打印原运行器结果；输出位于
`local/outputs/potato/demos/`，也可追加 `--output /absolute/path` 指定目录。
设置 `COOKING_LOCAL_ROOT` 可重定位资源与默认输出根目录。

## 二代双臂切菜

需要二代右臂持刀协同，可运行 `./scripts/simulation/run_potato_demo.sh wuji2-chop --view`，
详见[双臂切菜教程](wuji2_chopping.md)；原 `wuji2` 无刀入口保留。

## 二代已有 PPO

策略、冻结参考和接口清单在 `local/outputs/potato/wuji2_minimal_rl/`。
按 [二代最小 RL 教程](wuji2_minimal_rl.md) 运行独立 replay。
该策略仅支持固定场景单次倒手，不包含切刀或三轮控制。

## 复现证据

2026-09-21 本机执行输出保存在 `local/outputs/reproduction_20260921/`。
一代视频为 `wuji1_cut/dynamic_regrasp.mp4`，二代当前弯曲避让姿态的视频为
`wuji2_parked_video/reference.mp4`，二代历史 PPO 视频为 `wuji2_ppo/replay.mp4`。
`wuji2_video/reference.mp4` 保留的是修改前的零位姿态，比较手形时注意区分。
详细结果见 [本机复现记录](../docs/agent/simulation/chronicles/2026-09-21-local-reproduction.md)。
