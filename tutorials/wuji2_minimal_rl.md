# Wuji2 最小 RL 仿真链路

目标为打通训练、导出、独立加载和动力学回放。固定土豆、单次倒手、无刀，
机械臂跟随固定轨迹，PPO 只调整三根主指。尚未实现或验证真机后端。

## 运行

仓库根目录，已有官方模型与机械臂初始姿态数据；环境需安装根项目 `potato` 可选依赖。
CPU-only PyTorch 可从官方 CPU wheel 源单独安装，再安装 Stable-Baselines3。

```bash
# 仅生成参考，并验证零残差回放（不训练）
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/wuji2_minimal_rl.py reference \
  --bundle local/outputs/potato/wuji2_reference_check

# 真实 PPO 训练、导出与重新加载评估；已有权重的目录拒绝覆盖
OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/wuji2_minimal_rl.py train \
  --steps 8192 --bundle local/outputs/potato/wuji2_minimal_rl

# 独立进程重新加载，同步生成视频与逐步日志
MUJOCO_GL=egl OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/wuji2_minimal_rl.py replay \
  --bundle local/outputs/potato/wuji2_minimal_rl --video
```

目录内容：`policy.zip` 权重、`reference.npz` 冻结参考、`manifest.json` 接口配置与校验值、
`training.monitor.csv` 训练记录、`reference_report.json` 零残差报告、
`evaluation.json` 导出后评估、`replay.json` 独立回放报告、`replay.mp4` 视频。

## 预期结果与停止

成功报告中 `success` 为 `true`、`reference_complete` 为 `true`、`fault` 为空。
训练完成后自动退出；运行中用 Ctrl+C 停止。视频为离线播放，不连接设备。

## 常见问题

- 缺少模型或初始录制：先按[二代仿真教程](wuji2_simulation.md)恢复模型，按[资源说明](../docs/agent/interfaces/local-resources.md)补齐机械臂资产和录制。
- 已有策略包拒绝覆盖：改用新的 `--bundle` 输出目录。
- EGL 渲染不可用：先省略 `--video` 完成 headless 回放，确认本机渲染依赖后再导出。
- 轨迹完成但 `success=false`：查阅 `fault`、物体位移和落点误差；完成参考播放并不保证任务成功。

接口契约、验收条件与已有实验结果见[功能说明](../docs/agent/simulation/evolution/wuji2-minimal-rl.md)。
