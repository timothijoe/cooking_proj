# 运行独立倒手仿真

以下命令从仓库根目录执行，使用 `.venv`，不会连接实体设备。
需要 `local/assets/robot_assets`、`local/assets/MarvinCCS` 和
`local/data/recordings/recorded_hand_guarded_chop_200hz_latest.npz`。
环境安装见[环境教程](environment_setup.md)，训练还需要根项目 `potato` 可选依赖。

## 先运行参考控制

```bash
# 无窗口，自动执行三次移指，输出到独立目录
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_regrasp_microskill.py \
  --output local/outputs/potato/regrasp_manual_check

# 交互窗口：R 请求一次，H 中止/保持，X 重置
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_regrasp_microskill.py --view

# 三段退腕后移指，连续三轮；完成后保持
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_regrasp_microskill.py \
  --support-repeats 3 --view --auto
```

预期手从悬空下降、三指建立支撑、退腕并同步换落点。九段退腕对应三次移指。
报告包含完成次数、阶段与物体位移；失败退出码非零。窗口关闭退出；命令行可 Ctrl+C 停止。
`H` 是仿真保持，物理积分仍继续，不是切断实体电源。

## 一代 PPO 训练与执行

```bash
# 新目录训练，避免覆盖已有实验
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/train_regrasp_rl.py \
  --steps 16384 --output local/outputs/potato/regrasp_rl_new

# 使用上一步生成的策略；此命令只执行策略
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_regrasp_rl.py \
  --policy local/outputs/potato/regrasp_rl_new/policy.zip --view
```

训练会生成策略、日志及评估结果。当前本机未恢复历史 `regrasp_rl_v1/policy.zip` 和
`regrasp_nine/seed_*.json`；新训练不能视为恢复同一份历史权重。
九段演示的脚本使用历史文件路径，缺少这些资源时先恢复配套数据，避免打开空的演示入口。

二代模型请使用[二代仿真教程](wuji2_simulation.md)，二代策略训练使用
[独立最小 RL 入口](wuji2_minimal_rl.md)，不要把一代权重传入二代。

## 常见问题

- 缺模型、录制或策略：先恢复对应本地资源；只安装 Python 包不能补齐这些文件。
- 无图形显示：省略 `--view`；导出视频需可用 EGL、ImageIO 和 FFmpeg。
- 手完成动作但报告失败：查看落点、物体位移、载荷与 fault，阶段计数不等于成功。
- 需要核对控制含义：见[功能说明](../docs/agent/simulation/evolution/potato-regrasp.md)。
