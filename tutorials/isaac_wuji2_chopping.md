# Isaac / PhysX 双臂 Wuji2 切菜与倒手

使用原项目的 Tianji 双臂、官方 Wuji Hand 2 Beta 2 左手和刀具，执行九次浅下刀、三次倒手
以及左手落稳后跟刀。食物仍为刚体，本入口不产生切片。

## 准备

先按[资源清单](../manifests/local-assets.yaml)恢复原 MuJoCo 机器人资源和录制首帧种子，
然后从 `cooking_proj` 根目录运行：

```bash
sh scripts/setup/create_isaac_robot_envs.sh
```

独立资产环境负责 MJCF→USD，最小 Kit 环境负责原生 PhysX 动力学，
原仿真环境用于导出和离线显示。不会连接实体机器人。
Kit 运行按 NVIDIA 文档接受 Omniverse EULA；下方环境变量表示接受该运行许可。

## 一条命令生成并运行

```bash
OMNI_KIT_ACCEPT_EULA=YES OMP_NUM_THREADS=1 \
  sh scripts/simulation/run_isaac_wuji2_chopping.sh
```

默认创建新时间戳目录。也可提供尚不存在的输出根目录：

```bash
OMNI_KIT_ACCEPT_EULA=YES OMP_NUM_THREADS=1 \
  sh scripts/simulation/run_isaac_wuji2_chopping.sh local/outputs/isaac_robot/my_run
```

程序依次导出原模型、使用官方资产工具转换、明确配置原生场景，再运行物理控制。
已有目录拒绝覆盖；失败尝试保留。Native 阶段显示 `NATIVE_CHOP_PROGRESS`，
完整成功应为 `COMPLETE`、`success=true`、9 刀、3 次倒手、3 次跟刀。
这里的成功只覆盖动作、支撑、落点和互锁，不包含食物切开；当前刀路与土豆保持间隙。
本机无窗口计算可能需要数分钟，不能从 GPU/CPU 占用判断是否成功。

## 独立检查与视频

假设本次输出根目录为 `local/outputs/isaac_robot/my_run`：

```bash
.venv-cutting/bin/python scripts/simulation/check_isaac_wuji2_chopping.py \
  local/outputs/isaac_robot/my_run/reference

.venv-cutting/bin/python scripts/simulation/render_isaac_wuji2_chopping.py \
  local/outputs/isaac_robot/my_run/reference

# 观察完整双臂布置
.venv-cutting/bin/python scripts/simulation/render_isaac_wuji2_chopping.py \
  local/outputs/isaac_robot/my_run/reference --overview
```

生成 `chopping.mp4`／`overview.mp4` 和首末截图。画面来自原生 PhysX 的实际刚体状态，
离线用 MuJoCo 作为显示器；这不是重新运行 MuJoCo 控制，也不是 Isaac RTX 渲染。

## 复用已生成模型

使用新的尝试名重新运行，不必重复转换：

```bash
OMNI_KIT_ACCEPT_EULA=YES \
COOKING_ISAAC_ROBOT_ROOT="$PWD/local/outputs/isaac_robot/my_run" \
COOKING_ISAAC_ROBOT_ATTEMPT=retry_02 \
timeout 930s .venv-isaac-probe/bin/isaacsim \
  "$PWD/local/configs/isaac_soft_contact.kit" --no-window \
  --/physics/disableContactProcessing=false \
  --exec "$PWD/scripts/simulation/run_isaac_wuji2_chopping.py" \
  --/app/quitAfter=72000
```

运行时保留原支撑、漂移、落点和刀手间隙门槛；失败时查看 `fault`、`hand.reason` 和日志。
如需检查停刀保护，可在上面的命令增加 `COOKING_ISAAC_DROP_FEEDBACK_AT=10`，
在 10 秒物理时间后屏蔽控制器的中指反馈；原始物理接触数据仍保存。
这种故障注入预期返回失败，并可用检查器的 `--expect-fault` 独立验证。

当前只对标称刚体食物验证参考流程，更多扰动、几何、传感器和真实切割仍需后续开发。
