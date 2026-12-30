# Real2Worlds2Real 在双臂工作台的复用评估

本机源码版本 `70fce55`，对应 2026-12-30 16:08 工作台。仅使用归档文件和离线 MuJoCo 3.15.0。未连接设备，未修改控制器、模型或第三方仓库。以下记录补充[原计划](real2worlds2real-plan.md)。

## 先解决左手握刀时的几何重叠

[截面图](../../local/research/experiments/r2w2r_review_01/sections.png) · [逐部件结果](../../local/research/experiments/r2w2r_review_01/knife.json) · [适配脚本](../../local/research/experiments/r2w2r_review_01/knife.py)

工作台把刀固定到掌部，七个刀具几何的碰撞掩码均为零。先前没有初始刀具接触记录，并不能排除重叠。对原微弯版和手套加厚版取第 0 个关键帧，从 MuJoCo 提取左手 21 个碰撞网格和各自的刚体变换，用上游 `assets.hand_collision.Penetration.check` 检查七块刀具三角网格。把每张三角面最长边细分到 1 mm、0.5 mm 两档，结果在报告精度内相同。按刀具局部坐标重新建凸包复算两处峰值，差异小于 0.001 mm。

| 刀具表面 | 指节 | 样点进入凸包的最大深度 |
| --- | --- | ---: |
| 木柄 part3 靠刀身端 | 拇指 left_finger1_link3 | 5.09 mm |
| 木柄 part3 靠柄尾侧 | 小指 left_finger5_link2 | 2.18 mm |
| part0、part2 | 拇指 left_finger1_link3 | 0.32 mm |

深度为采样点到包含它的凸包最近面的距离。受网格、凸包近似、刀具尺寸、腕部装配和手指估计姿态影响，不能直接当作纠偏距离、手套压缩量或实物穿透量。只检查单向表面采样，未测连续碰撞、握力、稳定性。两版碰撞网格不变，加厚手套无法改善这个指标。

下一轮建议先核对柄截面、左腕转接及各轴，再联合约束刀身孔位、腕壳、指节重投影和几何重叠。保留一组未参与调参的照片。几何通过后再建立独立刀具碰撞与自由度，分开检验握持和滑移。固定刀模型只用于视觉。

## 海绵阻尼对照

[轨迹试验脚本](../../local/research/experiments/r2w2r_review_01/check.py) · [完整结果](../../local/research/experiments/r2w2r_review_01/summary.json) · [既有末段指标](../../cooking/sponge/compare.py)

直接调用上游 `physics_inference.run_trial` 和 `compare`，将本项目 `cooking.sponge.dynamics.run` 作为回调。均压和圆头各做三次。参考为 V1 存档的半步长仿真，阻尼 1.5 ms、步长 0.25 ms。候选步长 0.5 ms。每次从新模型启动，读取生成的 MJCF 编译后的 flex_damping，核对时钟和量纲。按共同的 1900 个时刻比较中心厚度和法向力。未使用真实载荷。表中两列误差定义不同，只比较同列内的候选排序。

| 阻尼参数 | 均压保压末段压缩 MAE (mm) | 均压全程厚度 RMSE (mm) | 圆头全程厚度 RMSE (mm) |
| --- | ---: | ---: | ---: |
| 0.75 ms | 0.00100 | 0.00889 | 0.00895 |
| 1.50 ms | 0.00156 | 0.00490 | 0.00583 |
| 3.00 ms | 0.00269 | 0.03178 | 0.03469 |

均压只按末段排序偏向 0.75 ms。全程指标在两种加载中均选回 1.5 ms。3 ms 时的最大厚度差出现在 0.704 和 0.736 秒，位于卸载阶段。变化很小，受积分步长影响。这里验证的是比较接口和观测窗口选择，不能据此推出实物阻尼可识别，更不能估算真机成功率。真实辨识需要同步净力、厚度和实际加载边界，保留独立的压头或载荷档。侧滑摩擦另需切向激励。

## 手部投影复核

对 16:08 Cam 3 去畸变图使用原项目 [ROI 和最大轮廓方法](../../local/research/experiments/wuji2_vendor_750_01/score_now.py)，比较实拍与 fitted3。上游 `metrics.silhouette_metrics` 使用二值掩码。阈值 75 时右手局部 IoU 92.08%，仿真减实拍的轮廓质心差为 (−1.04, −2.09) px。阈值 65、75、85 时 IoU 范围 91.83% 至 92.08%。沿用同范围裁剪，右边界截断。原项目已能测 IoU 和边界距离，上游模块主要便于统一批量报告。该结果仅为单帧局部复核，不能证明手指高度、左手握持或独立泛化。

## 源码与接入顺序

下列路径相对本机 `/home/ubuntu/obelisk/real2worlds2real`。H 指 `real2sim/src/real2sim_harness`，S 指 `real2sim/src/calibrated_scene_reconstruction`。

| 顺序 | 源码位置 | 用法及限制 |
| --- | --- | --- |
| 1 | S/assets/hand_collision.py 的 Penetration | 本次已用。自写 MJCF 网格读取，跳过专用 USD colliders。用于筛查刀与手、护具与手的初始干涉。 |
| 2 | H/metrics.py、H/landmark_fit.py 的 score_landmarks | 已用轮廓。下一步给腕壳、法兰、刀孔、指尖分别报告像素残差。关键点需要人工或检测器给出对应关系及可信度。统一投影约定，避免靠改变手套掩盖腕姿误差。 |
| 3 | H/physics_inference.py 的 compare、run_trial、search | 前两项已用。接入倒手时分别记录指尖相对起点高度、对变形表面的间隙、支撑力和卸载事件。缺帧按缺失处理。事件时间误差单列，默认不进入轨迹总分。真实支撑力不可用仿真接触力代填。 |
| 4 | S/physics/replay/loss.py、optim.py，real2sim/apps/physics/replay.py | 借鉴参数敏感性扫描、CEM/CMA-ES 与重复扰动。先区分空载跟踪误差和受载误差。自带回放以 Isaac 驱动为主，默认对象质心、滑移事件需要换成三指任务定义。 |
| 5 | S/scene/cousins/randomization.py 的 sample_config，policy_development/src/astra_station/campaign.py | 复用指定种子、支撑边界和留出评测思路。以同一批起点与材料扰动比较动作方案。默认抓放配置、目标物摩擦范围和场景格式需重定。 |

右手 Beta2 的 `body/mjcf/right_with_mount.xml` 两边 SHA-256 相同，前缀 9bce131e7cf7147b。此核对仅涉及一个文件。S/robots/spec.py 可表达法兰、TCP、驱动、手和相机，但 real2sim/configs/robots 未见 M6Lite750 双臂配 Wuji 1/2 的完整配置。S/physics/replay/params.py 的 drive.damping_scale 是驱动参数，不能代替海绵阻尼。保留现有 MuJoCo 模型，暂不搬运整套 Isaac 场景。

右手下一步先在现有 OMI 回放检查首轮 X 段中指卸载，按既有定义统计支撑低于阈值的持续时间、移动指离面距离和海绵漂移。把历史臂手实测起姿与本次图像估计分开。候选轨迹用同一批有效场景，先改一个因素再组合扰动，记录无效场景。8 mm 目标尚未由本次试验验证。

## 离线复现

在 cooking_proj 根目录运行。脚本读取本地存档，结果在 local/research/experiments/r2w2r_review_01。仅脚本的依赖路径引用第三方仓库。

```bash
D=local/research/experiments/r2w2r_review_01
P=local/runtime/sponge_v1/bin/python
export OPENBLAS_NUM_THREADS=1
export PYTHONPATH="$PWD:$PWD/local/runtime/real2sim_deps:$HOME/obelisk/real2worlds2real/real2sim/src:$PWD/local/research/experiments/wuji2_e2_step_01/.cad/lib/python3.11/site-packages"
"$P" -B "$D/check.py"
"$P" -B "$D/knife.py"
"$P" -B "$D/sections.py"
```
