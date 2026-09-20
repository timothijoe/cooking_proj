# 土豆切菜倒手 V1 复现

这是双臂、一代手与刚体土豆的切菜动作演示。独立无刀倒手请用[微技能教程](regrasp_microskill.md)。
所有命令从仓库根目录执行；环境见[安装教程](environment_setup.md)，需安装根项目 `potato` 可选依赖。

## 准备资源

需要 `local/assets/robot_assets`、`local/assets/MarvinCCS`、录制首帧
`local/data/recordings/recorded_hand_guarded_chop_200hz_latest.npz`，以及
`local/outputs/potato/dynamic_regrasp_angle_gate/policy.zip`。
当前本机未恢复这份历史策略；先恢复匹配权重，不能用一代独立微技能或二代策略替换。
历史资源身份可对照[证据清单](../docs/agent/simulation/evidence/potato-regrasp-v1.json)。

## 运行配方

```bash
# 无窗口导出；需先准备好上述历史策略和 EGL 渲染环境
MUJOCO_GL=egl OMP_NUM_THREADS=1 .venv/bin/python scripts/simulation/run_dynamic_regrasp.py \
  --policy local/outputs/potato/dynamic_regrasp_angle_gate/policy.zip \
  --wrist-retreat-mm 4 --smooth-regrasp --angle-threshold-deg 80 --curl-release \
  --landing-wrist-retreat-mm 4 --early-pip-curl --support-repeats 3 --regrasp-speed 1.6 \
  --knife-gap-mm 7 --cut-depth-mm 24 --continuous-knife --no-knife-reverse \
  --hand-first-knife --output local/outputs/potato/dynamic_regrasp_v1_recheck --export
```

需要交互回放时，在有图形显示的环境加 `--view`。关闭窗口或 Ctrl+C 停止。
预期每个接触位置三次支撑下刀，三指换落点期间刀等待，落稳后刀跟进，连续三轮。
刀不切开刚体土豆；看完轨迹不等于稳定性验收通过。

## 常见问题

- 找不到策略：恢复匹配的历史策略；Git 不包含忽略的 `local/` 权重。
- 找不到模型/录制：按[本地资源](../docs/agent/interfaces/local-resources.md)恢复，而非只重装 Python。
- 结果与原演示不同：检查配置、资产及权重身份，不能只比较文件名。
- 需要了解设计与证据：见[当前能力](../docs/agent/simulation/evolution/potato-regrasp.md)与[原 V1 阶段](../docs/agent/simulation/chronicles/2026-09-18-potato-regrasp-v1.md)。
