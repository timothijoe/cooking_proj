# Wuji 2 右手在自由海绵上交替倒手

**果蔬阶段**　从海绵转入右手土豆实测复现后，按[专项交接单](../../../real2sim-handoff.md)选择 V5-B 现场动作、V2 运动学回放或独立动力学台架。下文 OMI V3、海绵控制器和后来的土豆 V3 使用不同的输入及判据。

## 腕指双向协同仿真

[腕指控制器](../../../../tools/real/wrist_sync_sim.py)同时使用计划运动前馈、腕部平移和旋转反馈、指腹位置反馈。腕部落后或支撑指偏移时降低推进速度，腕部到位并复核后落指，落指后检查三指载荷和位置再换组。与早期悬空方案相比，新增了可变形海绵接触和指腹相对材料的[偏移复核](../../../../tools/real/wrist_sync_review.py)。详见[故障注入、视频及复现](../chronicles/2026-12-31-wrist-sync.md)。该控制器仅用于离线仿真。

## 两条倒手路径

[阶段交接与视频](../chronicles/2026-12-29-wuji2-handoff.md) · [离线复现](../../../../tutorials/omi_offline.md)

- 复现当前真机倒手算法时用 `cooking.sponge.omi_cycle`。V3 采用 Rx(180°) @ Rz(+90°)，换位目标抬高 8 mm、横移 5 mm。仿真接触力仅用于评价。存档与调平起姿都存在支撑不足。
- 研究带护具的接触闭环时用 `cooking.sponge.transfer`。保留原台架安装与求解方式，以下各节记录这条独立路线。

[切菜保护套 E2 支线](../../cutting/chronicles/2026-12-30-wuji2-e2.md)另用早期 11 g 协同抬腕的两轮存档比较护板几何。三款在食指侧均有干涉。该固定轨迹结果仅适用于当时的手型和安装，尚未在当前海绵闭环中复验。

## 如何核对 Real2Sim 的臂手姿态

2026-12-30 [Isaac Sim 工作台环境细化](../chronicles/2026-12-30-workcell.md#isaac-sim-工作台环境细化)。保留臂手和刀具，重建桌面物件、腕线与桌下设备。六个选区的灰度平均绝对差降低 16.9%，仅作画面对照。

2026-12-30 [Isaac Sim 双臂工作台分屏](../chronicles/2026-12-30-workcell.md#isaac-sim-双臂工作台分屏)。四个固定机位与手机掌心侧慢放，复用左手握刀估计。USD 用于视觉和运动学回放，未验证接触力。

[刀柄相对左掌的六自由度估计](../chronicles/2026-12-30-workcell.md#左掌到刀柄的六自由度与五指联合估计)。手机近景按刀具对齐，另用固定的两台工作台相机约束刀具整体投影。只替换关节角可改善中指，但侧面食指与刀背间距误差增至 9.93 px，联合调整后为 1.37 px。仍有多解，保留上一版场景。

[左手掌心侧四指复核](../chronicles/2026-12-30-workcell.md#掌心侧四指握姿复核)。用刀具和腕部特征估计手持视角，将上一版、仅改关节与局部修正手套后的轮廓分别计分。食指间距复测保持 1.54 px。中指 J2、J3 到达上限后刀柄中间的铆钉依然可见，后续应独立核实握刀位置与手柄几何。

[一代左手握刀关节估计](../chronicles/2026-12-30-workcell.md#wuji-一代左手握刀关节角反推)。在手套和刀具位置固定时，单独改变拇指与食指的 8 个模型角。侧面用刀背和食指内缘的投影间距复核。关节回放只用前 34 个反馈角，左手从各版仿真关键帧载入，避免旧估计覆盖新值。

[Wuji 一代左手握刀外观](../chronicles/2026-12-30-workcell.md#wuji-一代左手掌根与手指外观)在配准后单独调整针织层、防滑点、织带和圆扣。关节与手腕不动，按同一视角比较手套轮廓。侧面指尖与刀背的偏差还受拍摄角度、遮挡和左手估计握姿影响。

[12 月 30 日现场双臂模型](../chronicles/2026-12-30-workcell.md)用于核对当前摆放和轮廓。右手三指在模型中悬空约 34–41 mm。图像估计的 54 关节与昨晚实测的右侧 27 关节分开存放，后续接触对照需区分悬空与压住两种起姿。

[断电前测量](../chronicles/2026-12-29-wuji2-real2sim.md) · [V6 外观复核](../chronicles/2026-12-29-wuji2-pixel.md) · [实拍与两组臂姿对照](../chronicles/2026-12-30-wuji2-arm-feedback.md)

在同一时间窗口保存 B 臂 7 个关节反馈、Wuji 2 右手 20 个关节反馈及各机位取帧时间。角度转换后按关节名写入静态场景，用正运动学回读法兰与手指位置。M6Lite750 基座相对桌面的位姿仍需标定。静态模型中沿法兰局部 Z 增加 16.5 mm 是历史 TCP 对照假设，未写入真机，也未用于 OMI V3 海绵动力学基准。动态回放需要按时间对齐反馈，不能把静态窗口中位数当作动态轨迹。

先固定实测骨架，再调整手套外观。V6 修改了手套、防滑点、材质和照明，保留碰撞几何。用 Cam 1、4 拟合，Cam 2、3 检验同姿态的其他视角。还要用未参与拟合的手势验证蒙皮。手套轮廓相近时，上臂和肘仍可能明显偏离。整臂建模需单独复核上臂两侧、肘部、腕部与手安装面，保留实测臂角，避免用基座或手套形变吸收骨架误差。

## 臂手动作如何传递

OMI V3 使用同一套腕部位移和指尖目标生成运动参考。离线仿真与真机分别执行这套计算。V6 图像、静态关键帧和仿真的控制器输出都不直接下发。

1. **起点与坐标。** 真机路径从反馈手型和法兰朝向重新规划。用[安装矩阵](../../../../cooking/real/wuji_mount.py)把 SDK 基座方向与手坐标关联，安装补偿只乘一次。SDK 基座 +Y 朝上，+Z 是换位方向。旧动力学基准用存档手型和另一份法兰方向样本，不能代替当前同步测量。
2. **动作定义。** [手指规划](../../../../cooking/real/wuji_cycle.py)中 X 为食指换位、中指与无名指支撑，Y 为两指换位、食指支撑。每半步依次抬起、平移、放下，再下探 2 mm 并回位。腕部先抬 1.625 mm，再平移 2.5 mm 并落回原高。换位指相对腕部同向补 2.5 mm，支撑指反向补 2.5 mm，故理想换位指在基座下走 5 mm，支撑指不动。两段结束腕部共走 5 mm，每根主指只换位一次。指尖抬高优先 8 mm，已包含腕部贡献。两组分别按 8、5.3125、4、3.5、3 mm 试算，任一组无可行解则整轮不启动。
3. **仿真执行。** [参考生成](../../../../cooking/sim2real/omi_v3.py)使用同一状态机、手指逆解、插值与[腕部有限步进](../../../../ros2/arm_delta_cmd/arm_delta_cmd/wrist_step.py)。[海绵执行](../../../../cooking/sponge/omi_cycle.py)把腕位姿转成 7 轴逆解，与手指目标合并，经仿真伺服驱动。200 Hz 理想反馈，每半步主行程 2.35 秒，下探、回位和稳定各 0.30 秒。接触力仅记分。
4. **真机执行。** [发送端](../../../../cooking/real/xbox_hand_step.py)和[同步逻辑](../../../../cooking/real/wuji_combo.py)按腕部进度插值手指角，经 Wuji SDK 发目标，默认只使能食指、中指和无名指的 12 个关节。[天机接收端](../../../../ros2/arm_delta_cmd/arm_delta_cmd/delta_ctrl_node.py)将每次有限腕部位移分段求逆解，再发七轴关节目标。腕部参考进度、动作完成标识和手指角度跟踪用于协调，不能单独证明指尖已经承力。

## 当前优先验证的倒手

在断电前这组起姿下，优先测试保持掌向、腕指协同、食指与中指加无名指两组交替的小步方案。拟在换组前确认落指和持续支撑。原台架 [transfer](../../../../cooking/sponge/transfer.py) 有基于伺服误差的支撑估计与切换逻辑，可作仿真对照。它的估力尚未在本机标定，OMI V3 也没有按接触调整换组。

当前候选为每半步腕移 1.5 mm、抬腕 1.625 mm、指尖总抬高 5.3125 mm，另以 6 mm 对照。候选只通过这组手型的[离线手指规划](../chronicles/2026-12-30-wuji2-arm-feedback.md)，仍需验证臂逆解、换位净间隙、支撑、海绵漂移和连续落点余量。尚未比较全部手指分组。现行接收端的倒手步长固定为 2.5 mm。更改步距需要同时更新发送端、接收端步进与包络、手指补偿和仿真测试，不能单改手指目标。真机参数未改。

## 橘子实物倒手与土豆对照

[16:06 现场三轮](../chronicles/2026-12-31-orange-real.md)采用[原 MIT 阻抗与弧形预摆](../chronicles/2026-12-31-orange-trial.md)，保留 V4 接收端。食指下降时相对原手型上移约 0.824 mm，三轮支撑段相对悬空多上移约 0.590、1.025、1.048 mm。中指 S1 动态峰值在悬空也出现。以额外退让作为观察量，不能据此测定分指力。此处沿用 15:58 旧悬空基线。

[16:50 土豆八轮对照](../chronicles/2026-12-31-potato-real.md)改取 16:38 两轮悬空作共同基线。土豆食指额外上移峰值约 0.43 mm，第 7 轮起减弱，无名指全程缺少明显额外退让。末三轮三指都接近悬空。调高不再要求每轮先 Y，按斜方向会暂停调高。见[手指负载核查与测量计划](../chronicles/2026-12-31-produce-load.md)。V5-C 尚未接入。

## 重建橘子上的自由滚动

[三组同屏五轮](../chronicles/2026-12-31-orange-roll.md)使用 GLB 与自由刚体。基准桌面下弧形预摆的最大倾角和位移较小，低摩擦时位移排名变化。仍需测量实物质量和摩擦，验证接触与卸载。

## 固定球面上的被动阻抗

早期仿真先比较橘子曲面。原 C+ 在凸面上可能先压住中指，降低刚度能减小载荷，却不能保证两侧支撑和换位指抬离。[V5-B 仿真与问题记录](../chronicles/2026-12-31-orange-v5b.md)将固定弧形预摆与降低刚度分开对照。直径 80 mm 的标称工况改善，改变高度 1 mm 会明显改变结果。下一步仍评估被动阻抗的可用范围。V5-C 的自动受阻判断和卸载另立实验。该阶段真机使用 [V4](../chronicles/2026-12-31-right-arm-cplus-v4.md)。

## 从海绵到土豆的无刀倒手计划

**阶段范围。** 本轮只讨论 Wuji 2 右手无刀换位。已有的平底土豆仿真、双臂切割和护具回放不计入这组实物试验。橘子与土豆已做无刀实物换位。以下保留分项对照计划，接触力与跨试件通用性尚待验证。

| 顺序 | 对象与待办 | 关注点 |
| --- | --- | --- |
| 1 | 用[断电前基准](../chronicles/2026-12-30-wuji2-review.md)做海绵离线对照，每半步腕移 1.5 mm、抬腕 1.625 mm，指尖总抬高对比 5.3125 和 6 mm | 先看七轴逆解与限位，再检查 X 段中指是否卸载、Y 段食指能否持续支撑、落指与边缘余量 |
| 2 | 复电后以新反馈核对起姿，记录支撑条件。单独验证无刀海绵换位 | 分清反馈变化、手指松动和海绵回弹。旧快照仅供对照，不能直接回写真机 |
| 3 | 平整土豆厚片 | 尽量保持接触面平整，先比较较硬表面上的落指、滑移及重新支撑 |
| 4 | 平底、自然曲面朝上的半个土豆，再换尺寸和形状 | 按指记录局部表面高度、抬离间隙、滚动或滑移，检查连续换位后剩余空间 |

备料建议为 4～5 个表面较平整的长椭圆大土豆。白萝卜 1 根和胡萝卜 2 根可留作较长行程与不同曲率的后续对照。

食材 Real2Sim 先记录尺寸、外形、表皮干湿及相对桌面的初始位姿，再在仿真里复原同一试件。每次保留相机时间戳、7+20 个关节反馈、目标轨迹和 X/Y 换组时刻。用相同起姿与动作定义比较仿真和实拍，分别报告换位指相对局部表面的净间隙、支撑指相对食材的滑移、食材相对桌面的位移与转角。接触力若无独立测量，标为未知。旧海绵实验的 0.08 N 判据不能直接作为土豆的实物判据。

## 原台架方案

协同抬腕回放（本机缺少历史文件 `media/videos/wuji2_sponge_tj_v1/transfer.mp4`） · 等高退腕对照（本机缺少历史文件 `media/videos/wuji2_sponge_tj_v1/level.mp4`） · [试验结果与限制](../chronicles/2026-12-28-wuji2-sponge.md)

参考 `local/media/from_outside/review.mp4` 开头的手腕后撤和错开落指。按任务指定的顺序先移食指，再同时移中指和无名指。每轮分两步，连续两轮。拇指和小指小幅屈伸跟随，不承担支撑。距离与时长为仿真设计值。基础倒手与带护具的高度消融场景没有刀具。贴刀试验单独记录。

## 正姿收拢

[正姿复测](../chronicles/2026-12-28-wuji2-upright.md) · 两轮对照视频（本机缺少历史文件 `media/videos/wuji2_upright_tj_v1/low/compare.mp4`） · A 点侧视（本机缺少历史文件 `media/videos/wuji2_upright_tj_v1/low/side.png`）

当前优先使用 `--upright` 和 6/6.5/6 mm 低抬升。保持台架原始掌姿，腕部平移，利用指关节屈伸和落点避开原护具。食指与中指横向间距约 20 mm，A 点连续后退。指尖前后间距和食指末节屈曲增大，标称工况食指与护具间隙降到 2.34 mm。下面的 `--compact` 仅作侧倾对照，两者互斥。

```bash
py=local/runtime/sponge_v1/bin/python
out=local/research/experiments/upright_repeat
export MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1
"$py" -m cooking.sponge.transfer "$out/tilted" --guard --profile endpoint --lift-mm 6 6.5 6 --compact
"$py" -m cooking.sponge.transfer "$out/upright" --guard --profile endpoint --lift-mm 6 6.5 6 --upright
"$py" -m cooking.sponge.compact_video "$out/tilted" "$out/upright" local/media/videos/upright_repeat
```

## 收拢食指与腕部侧倾

[比较记录](../chronicles/2026-12-28-wuji2-compact.md) · 同机位两轮回放（本机缺少历史文件 `media/videos/wuji2_compact_tj_v1/low/compare.mp4`） · 世界坐标侧视（本机缺少历史文件 `media/videos/wuji2_compact_tj_v1/low/side.png`）

在固定护具和 `endpoint` 协同上加 `--compact`，同时调整腕部位姿、三指找触起点、食指与中指落点、食指逆解初值和小指跟随。护具安装不动。推荐先看 6/6.5/6 mm 版。食指与中指初始横向间距降至 20.03 mm，A 点和护板最前缘均未检出回摆。腕部侧倾使 A 点的起始位置变化，接入刀具前需重新验证。未传入该选项时沿用下节原姿态。

从仓库根目录运行，选择新的输出目录。标准高度去掉两条仿真命令的 `--lift-mm` 参数及数值。初始高度复测用 `--offset-mm 3` 或 `--offset-mm -3`。

```bash
py=local/runtime/sponge_v1/bin/python
out=local/research/experiments/compact_repeat
export MUJOCO_GL=egl OPENBLAS_NUM_THREADS=1
"$py" -m cooking.sponge.transfer "$out/before" --guard --profile endpoint --lift-mm 6 6.5 6
"$py" -m cooking.sponge.transfer "$out/after" --guard --profile endpoint --lift-mm 6 6.5 6 --compact
"$py" -m cooking.sponge.compact_video "$out/before" "$out/after" local/media/videos/compact_repeat
```

## 固定护具的倒手

[调整落点与复测记录](../chronicles/2026-12-28-wuji2-fixed-guard.md) · 原护具对比视频（本机缺少历史文件 `media/videos/wuji2_fixed_guard_tj_v1/landing/compare.mp4`）

护具按现有物件处理。保留归档右手 Guard/g72 的完整几何、安装变换和顶点 205，开启碰撞。归档的尺寸与质量仍需实物标定。单独使用 `--guard` 只改变食指、中指的初始落点，腕轨迹目标不变。每步退腕 4 mm，食指换位时抬腕 1.2 mm，中指和无名指换位时抬腕 3.2 mm。首轮 A 点两步净退约 3.31 和 4.69 mm。

三指目标 8.5 mm 时食指最小间隙 3.03 mm，6/6.5/6 mm 时为 2.92 mm。两轮 A 点均未检出水平回摆。食指外展，需另查刀面是否越过护板碰到手指。无刀仿真尚未验证防切覆盖。沿用[真机准备条件](../chronicles/2026-12-28-wuji2-readiness.md#真机验证范围)，不直接回放到硬件。

从项目根目录复现，选择新目录。旧落点只用于重现干涉。无护具配置的原落点不变。

```bash
py=local/runtime/sponge_v1/bin/python
out=local/research/experiments/fixed_guard_repeat
media=local/media/videos/fixed_guard_repeat
"$py" -m cooking.sponge.transfer "$out/reference" --profile endpoint --legacy-guard
"$py" -m cooking.sponge.transfer "$out/endpoint" --profile endpoint --guard
"$py" -m cooking.sponge.transfer "$out/low" --profile endpoint --guard --lift-mm 6 6.5 6
"$py" -m cooking.sponge.transfer "$out/coupled" --profile coupled --guard
"$py" -m cooking.sponge.guard_compare "$out/reference" "$out/endpoint" "$media/landing"
"$py" -m cooking.sponge.guard_side "$out" "$media/side" --still
```

## 臂和手怎样分工

[模型与逆解](../../../../cooking/sponge/right_hand.py)使用 M6Lite-750 右臂、Wuji Hand 2 Beta2 的 `right_with_mount.urdf` 和右手记录姿态作为初值。调整小指避让，用三指逆解建立落点。基座位置、法兰装配方向和手腕初始位置均为仿真假设。手部碰撞使用 URDF 网格，检查指间碰撞，未覆盖同指和指掌自碰撞。复用[海绵 V1](sponge.md)自由网格，保持原材料、重力和台面摩擦。

[控制器](../../../../cooking/sponge/transfer.py)借用[腕指方案 B](../../../../cooking/real/wuji_pair.py)的水平位移分配。默认配置 `coupled` 每步腕部沿世界 −Y 退 4 mm，同时上抬 2.6 mm 再落回。换位指对桌面退 8 mm，抬升目标 8.5 mm。换位指的水平进度跟随腕部实际退距。支撑指保持世界水平目标，根据当前腕姿换算到掌坐标系，补偿后退和上抬。逆解独立求解，初始化后仅通过 27 个关节的位置伺服推进，步长 0.5 ms，控制周期 5 ms。

- 分指下探。用伺服目标、关节位置和差分速度、动力学偏置及指尖雅可比估算竖向载荷。各指独立调高，目标 0.31 N，每周期最多修正 0.08 mm。三指估计值连续 180 ms 在 (0.20, 0.42) N 内才换组。
- 每步移指 0.9 s，前后留出卸载和落指时间，落稳后开始下一步。换位中支撑估计低于 0.06 N，腕部未走完 96%，估计超载、探触超程、超时或指令越界均停止。估计基于准静态近似，快速运动时会失真。以上判据只用于仿真。
- 独立核验每个物理子步的接触力。支撑最小值和落稳末 100 ms 的三指最小值须大于 0.08 N，中段 400 ms 换位指峰值须小于 0.01 N。另核对落点、腕位移、抬指高度、支撑水平漂移、海绵节点均值漂移和单元有向体积。接触力及网格数据不参与计算控制目标。

## 支撑指怎样补偿退腕和抬腕

机械臂应能独立托住自身和手部负载。这里的“支撑”指指腹轻压食材来稳定食材。接触会产生反力，但腕部轨迹不能依赖指尖顶住桌面或海绵才能完成。

以第一步为例，忽略腕部转动、跟踪误差和调力修正，水平方向的目标位移如下。第二步交换两组手指的职责。

| 对象 | 相对桌面 | 相对手掌 |
|---|---|---|
| 手腕 | 后退 4 mm | 固定 |
| 食指 | 后退 8 mm | 后退 4 mm |
| 中指、无名指 | 保持原落点 | 前伸 4 mm |

竖直方向的补偿随腕高连续变化。在默认配置中，手腕升至最高点时，支撑指相对手掌向下伸约 2.6 mm。手腕下降时，支撑指收回这部分伸展量。此时水平后退仍在进行，不能把最大抬腕量和最终退距当作同一时刻的位移。

当前控制器每 5 ms 将支撑指在桌面坐标系中的目标点减去实际腕部位置，再用实际腕部旋转的逆变换转到掌坐标系，求解各指四个关节。水平目标保持不变，竖直目标允许按估计载荷小幅修正。[分指关节变化与无接触回放](../chronicles/2026-12-28-wuji2-support.md)记录了这一机制在第一步的表现。

## 一个倒手意图如何同时驱动臂和手

**原台架闭环仿真**（`cooking.sponge.transfer`）在同一控制周期写入 7 个臂关节和 20 个手关节的目标。腕部轨迹和抬指曲线按阶段时间推进，换位指水平进度取自腕部实际退距，支撑指依据当前腕姿补偿。因此，腕部落后时，抬指曲线仍可能继续推进。

**拟议的真机方案**由一个倒手意图指定换位组、支撑组和目标退距。臂手共享同一运动进度和预期执行时刻。用规划腕姿提前算出支撑指补偿，与换位指轨迹一起下发，再用实测腕姿、关节跟踪误差及轻压反馈修正。臂或手跟不上时共同减速或暂停，三指重新落稳后才换组。该方案尚未实现。

[早期悬空单轴回撤入口](../../../../cooking/real/wuji_pair.py)对应[11 份 A 方案悬空记录](../../replay/evolution/omi-wrist.md)，腕部轴向跟踪误差最大 0.849 mm。这个数值不能预测带接触倒手的误差。[OMI V3 联动路径](#臂手动作如何传递)已共享腕部进度和手指规划，按实际支撑换组的闭环仍待验证。实际装配、两套控制器的时延、接触估力和负载响应都需验证。等高退腕与主动抬腕尚未在本机做实物对照。

## 离线复现

从仓库根运行，需要 core、teleop 层、`local/baseline/wuji_right_v1/pose.json` 和海绵专用环境。每次使用新的输出目录。

```bash
py=local/runtime/sponge_v1/bin/python
out=local/research/experiments/wuji2_sponge_repeat
"$py" -m cooking.sponge.transfer "$out"
"$py" -m cooking.sponge.transfer_video "$out" local/media/videos/wuji2_sponge_repeat.mp4
```

`--profile level` 仅去掉主动抬腕。`--profile long` 改为等高退腕 5 mm、指尖退 10 mm、抬 12 mm。`--offset-mm` 在 ±3 mm 内同时改变起始腕高和指尖目标高度，海绵不变。

输出含 `model.xml`、`trajectory.npz` 和 `report.json`。模型使用本机绝对网格路径。轨迹每行保存时间、阶段、步号、关节和网格状态、控制目标、腕和三指位置、估计载荷、十个物理子步各指法向力之和、节点均值位移和最小单元体积比。三指顺序为食指、中指、无名指。轨迹使用 SI 单位。[回放](../../../../cooking/sponge/transfer_video.py)以每控制周期平均法向力超过 0.05 N 标记接触，半速播放，末帧停留 1 秒。

## 水平贴刀试验

[六组试验与局限](../chronicles/2026-12-28-wuji2-knife-follow.md) · [仿真](../../../../cooking/sponge/knife_follow.py) · [回放与剖面图](../../../../cooking/sponge/knife_follow_video.py)

带刀分支只运行第一步。V1 菜刀使用 STL 钢件顶点的凸包和刀柄盒碰撞，质量合计 0.30 kg。刀具只有水平滑轨自由度，接近时另加阻尼，起步时仅保留滑轨自身阻尼和水平预载。手指或腕部位姿均不写入刀的运动目标。未模拟第二条手臂。没有护指器和下切自由度。

从仓库根目录运行，输出使用新目录。回放需要 EGL 和本地 ffmpeg。

```bash
py=local/runtime/sponge_v1/bin/python
out=local/research/experiments/knife_repeat
for c in oblique39 oblique40 vertical39 vertical53 vertical58 release39
do
    "$py" -m cooking.sponge.knife_follow "$out/$c" --case "$c"
done
"$py" -m cooking.sponge.knife_follow_video "$out" local/media/videos/knife_repeat
```

各组 `trajectory.npz` 中 `qpos` 前 27 列为臂手，第 28 列为刀的滑轨，随后是海绵。每行记录该 5 ms 周期结束时的状态。`subs` 按 `columns` 给出周期内十个 0.5 ms 物理步的接触和间隙，计时从各步开始算。法向力大于零计入接触。位于当地刃口上方超过 9.2 mm 且法向与刀面法向夹角余弦绝对值大于 0.97 才计为平刀面。严格跟随要求中指每步平刀面载荷超过 0.01 N 且没有其他部位承载，其他手指间隙为正，刀净后退。`lip_gap` 用沿曲刃布置的 104 段薄盒在独立测量模型中估算食、中、无名指到窄刃口的间隙，首行为起步前一帧。视频彩条高度表示每 5 ms 内有接触的物理步占比，圆圈取该周期内力最大时的加权接触中心。

## 护具末端连续后退

[对比数据和局限](../chronicles/2026-12-28-wuji2-endpoint.md) · [中指逆解与回摆检查](../../../../cooking/sponge/endpoint.py) · [双画面回放](../../../../cooking/sponge/endpoint_video.py)

在原 `transfer` 控制器中新增 `--profile endpoint`，原版 `coupled` 保留为默认值。两步仍各退腕 4 mm，换位指目标各退 8 mm，水平换位进度由实测腕位移决定。

- 每步退腕从原摆动期的 20%–80% 延展到 5%–95%。第一步抬腕目标降低至 1.2 mm，第二步增至 3.2 mm。
- 中指的四个关节共同满足指尖 XYZ 和虚拟 A 点的 Y 目标。先照原方法按实际腕姿补偿，再将指尖位置雅可比与 A 点沿 Y 的雅可比组合成四行，同时修正中指关节角。A 的目标在逆解中计算，实际位置由动力学仿真独立测量。
- 在初始支撑稳定计数的最后四个控制周期引入低速后退分量，换步等待期间也维持低速后退。第二步预留 0.60 mm 给最后 21% 的落指阶段，补偿中指重新受力时的前摆。
- 轨迹的 `a_y` 记录每个 5 ms 周期内十个物理步开始时的世界 Y，`a_end_y` 为周期末值，单位 m。新动作同时检查原有支撑、离地、落稳、泡沫变形等项目。若评估窗口内任意物理步 A 向前移动，新动作验收失败。

从仓库根目录复现，用新的输出路径。

```bash
py=local/runtime/sponge_v1/bin/python
out=local/research/experiments/endpoint_repeat
"$py" -m cooking.sponge.transfer "$out/coupled"
"$py" -m cooking.sponge.transfer "$out/endpoint" --profile endpoint
"$py" -m cooking.sponge.transfer "$out/high" --profile endpoint --offset-mm 3
"$py" -m cooking.sponge.transfer "$out/low" --profile endpoint --offset-mm -3
"$py" -m cooking.sponge.endpoint_video "$out" local/media/videos/endpoint_repeat
```

## 安装护具后的 A 点侧视

侧视和局部放大（本机缺少历史文件 `media/videos/wuji2_guard_side_tj_v1/side.mp4`） · 原动作与优化后对比（本机缺少历史文件 `media/videos/wuji2_guard_side_tj_v1/compare.mp4`） · [侧视试验记录](../chronicles/2026-12-28-wuji2-guard-side.md)

`--legacy-guard` 读取 [右手护具安装数据](../../../../cooking/sponge/guard.py)，需要本机 `local/research/experiments/wuji21-symmetric/archive-20261227-212426/motion.npz`。保留 V1 护具原网格、安装位姿和 11 g 质量。护具与手指存在几何干涉，只能观察运动，未启用两者间的碰撞响应。[侧视脚本](../../../../cooking/sponge/guard_side.py)以第一轮的两个动作生成固定正交投影。输出目录请用新路径。

```bash
py=local/runtime/sponge_v1/bin/python
out=local/research/experiments/guard_side_repeat
"$py" -m cooking.sponge.transfer "$out/coupled" --profile coupled --legacy-guard
"$py" -m cooking.sponge.transfer "$out/endpoint" --profile endpoint --legacy-guard
"$py" -m cooking.sponge.guard_side "$out" local/media/videos/guard_side_repeat
```

## 食指侧翼让位与碰撞复测（历史）

以下改形方案已撤回。旧命令仅供核对历史快照，当前代码使用原护具和新落点。

新旧护具对比（本机缺少历史文件 `media/videos/wuji2_guard_fit_tj_v1/compare.mp4`） · 开启碰撞后的侧视（本机缺少历史文件 `media/videos/wuji2_guard_fit_tj_v1/motion/side.mp4`） · [试验结果](../chronicles/2026-12-28-wuji2-guard-fit.md)

当前 `--guard` 使用[改形护具](../../../../cooking/sponge/guard.py)并开启碰撞响应。复现此前的原网格、关闭护具与手指间响应的对照需要 `--legacy-guard`。两者互斥，均从旧版安装存档读取网格，源资产不变。不带选项时不装护具。

保留指环、72.6 mm 宽度、11 g 质量、固定安装变换和 A 点。对中指中节局部 +X 方向的食指侧翼，沿局部 Y 改变曲率和倾斜，10–25 mm 区间平滑过渡，最大顶点改变量约 14 mm。按板面宽度和指环方位将所有三角面分给 28 个凸包，避免用单个凸包填满指环。质量只算一次。手指与护具的碰撞在物理仿真中启用，安装所在的中指中节与护具是焊接整体。出现意外接触会中止试验。

```bash
py=local/runtime/sponge_v1/bin/python
out=local/research/experiments/guard_fit_repeat
media=local/media/videos/guard_fit_repeat
"$py" -m cooking.sponge.transfer "$out/reference" --profile endpoint --legacy-guard
"$py" -m cooking.sponge.transfer "$out/endpoint" --profile endpoint --guard
"$py" -m cooking.sponge.transfer "$out/coupled" --profile coupled --guard
"$py" -m cooking.sponge.transfer "$out/high" --profile endpoint --guard --offset-mm 3
"$py" -m cooking.sponge.transfer "$out/low" --profile endpoint --guard --offset-mm -3
"$py" -m cooking.sponge.guard_compare "$out/reference" "$out/endpoint" "$media"
"$py" -m cooking.sponge.guard_side "$out" "$media/motion"
```

`guard_compare` 固定使用优化动作，对比原护具与新护具。旧护具回放时用同样的凸包划分进行碰撞检查，不积分穿插姿态。`guard_side` 固定使用同一护具，对比原腕指动作与优化动作。新轨迹 `index_gap` 给出每个物理步食指与护具的最短距离，`tip_z` 给出食指、中指、无名指的指尖世界高度，单位均为米。

## 三指独立抬升

此前 88 组使用改形护具。现行代码以固定护具和新落点运行，数据分开记录。

[消融结果](../chronicles/2026-12-28-wuji2-lift.md) · [批量运行](../../../../cooking/sponge/lift_sweep.py) · [度量](../../../../cooking/sponge/lift_report.py) · [同步回放](../../../../cooking/sponge/lift_video.py)

`transfer --lift-mm` 按食指、中指、无名指顺序接受三个正数，默认沿用所选 profile 的原抬升。直接运行低档时，如果未通过原验收，程序保存报告后返回失败。批量工具保留测量记录和原报告的 passed 字段，遇到未完成的轨迹则报告运行错误。以下命令在仓库根目录执行，要求使用新输出路径。

```bash
py=local/runtime/sponge_v1/bin/python
out=local/research/experiments/lift_repeat
media=local/media/videos/lift_repeat
"$py" -m cooking.sponge.lift_sweep "$out/grid"
"$py" -m cooking.sponge.lift_sweep "$out/a_target" --case 6 4.68 6 --case 6 5.836 6 --case 6 6.951 6 --case 6 8.034 6
"$py" -m cooking.sponge.lift_sweep "$out/tip_target" --case 4.392 4.333 4.374 --case 5.395 5.343 5.385 --case 6.397 6.351 6.393 --case 7.399 7.358 7.399
"$py" -m cooking.sponge.lift_sweep "$out/fine" --case 6 6.25 6 --case 6 6.5 6 --case 6 6.75 6
for dir in low high
do
    offset=3
    if [ "$dir" = low ]; then offset=-3; fi
    "$py" -m cooking.sponge.lift_sweep "$out/$dir" --offset-mm "$offset" --case 6 7 6 --case 6 6.5 6 --case 6 6.25 6 --case 6 6.951 6 --case 6.397 6.351 6.393 --case 7 7 7
done
"$py" -m cooking.sponge.lift_report "$out"/{grid,a_target,tip_target,fine,high,low}
"$py" -m cooking.sponge.lift_summary "$out" "$media"
for mode in grid mixed a_target tip_target
do
    "$py" -m cooking.sponge.lift_video "$out" "$media" "$mode"
done
```
