# 备菜台与 Wuji 两代左右手

**看四只手**，打开 `local/essential/extended/hands/wuji_four_hands/preview/FourHands.mp4`。从左到右是一代左手、一代右手、二代左手、二代右手。第 0 秒看手背，第 2 秒看侧面，第 4 秒看掌面，第 6 秒看拇指侧。

**恢复整个工程**，见 [2026-12-25 17:33 保存点](../chronicles/2026-12-25-prep-station.md)。Version 02 另已在项目内恢复模型和录像。

换机时，运行切菜所需的四个手套 GLB 已含在仿真包中。若要编辑独立四手或备菜台场景，另加[扩展模型包](migration.md)。本机的 MP4 预览链接和历史 ZIP 不随模型包迁移。

## 选哪个文件

四手展示工程相对 `local/essential/extended/hands/`，场景路径相对 `local/essential/extended/environments/`，原始 ZIP 位于 `local/archive/previous/versions/`。

| 用途 | 文件或目录 | 使用方式 |
|---|---|---|
| 只拷四只手 | `Wuji-Four-Hands-GLB.zip` | 约 41 MB，四个 GLB 均已内嵌贴图 |
| 拷走四手场景和预览 | `Wuji-Four-Hands-Full.zip` | 约 149 MB，完整解压并保留目录结构 |
| 在 Isaac Sim 5.1 查看 | `wuji_four_hands/FourHands.usda` | 选择 `/World/Camera`，播放第 0–191 帧。单件 USDC 与材质 PNG 一起保留在 `models/` |
| 在 Blender 4.5 编辑 | `wuji_four_hands/FourHands.blend` | 四只手分属四个集合，根对象控制整体旋转，时间线为第 1–192 帧 |
| 查看一代右手增厚前后 | `prep_station_isaac_v3/hands/Wuji1-V2-V3.mp4` | 左右两边都是一代右手，左侧 V2，右侧 V3 |

### 四手模型的来源

单件位于 `wuji_four_hands/models/`。表中文件名加 `.glb` 或 `.usdc` 即可定位。长度单位为米，GLB 采用 Y 朝上，USD 采用 Z 朝上。一代以对应侧的 `palm_link` 为局部基准，二代以 `wrist` 为基准。

| 文件名前缀 | 外观版本 | 建模依据 |
|---|---|---|
| `wuji1_left_glove` | 一代 V3 左手 | 从一代右手包覆层推定，按左手 URDF 关节中心修正，使用厂商左掌网格 |
| `wuji1_right_glove` | 一代 V3 右手 | 参考两张握刀照片，保留增厚指身、关节褶皱、虎口和方格防滑凸点 |
| `wuji2_2_left_glove` | 二代 2.2 V2 左手 | 参考实拍视频，保留连续黑色织物、细点掌面和银色甲片 |
| `wuji2_2_right_glove` | 二代 2.2 V2 右手 | 从二代左手包覆层推定，使用厂商右手安装座和五片右手甲片 |

一代左手和二代右手没有独立实拍标定。镜像转换时调整了三角面绕序与法线。展示关节角、左右对应关系和硬件来源见四手目录下的 `docs/handedness.json`，各件的三角面数及包围盒见 `docs/geometry.json`。

## 备菜台版本与切菜仿真的边界

独立工程根目录 `prep_station_v1/` 保留 11 件 V5 厨具与食材、木台和浅盘。基础摆台见 `scene/prep_station.blend`、`scene/prep_station.glb` 和 `scene/prep_station.xml`。MuJoCo 场景仅供检查静态布局。调整摆设使用该工程的 `layout.json`，不改切菜任务的默认装配。

三个 Isaac Sim 备菜台版本使用相同的 23 秒相机轨迹。各目录的场景入口为 `PrepStation.usda`，相机为 `/World/Orbit`，视频为 `orbit.mp4`。第 14–17 秒可对比手部外观。

| 目录 | 机器人左手 | 机器人右手 |
|---|---|---|
| `prep_station_isaac/` | Wuji 2.2 手套版 URDF 原色 | Wuji 1 标准版 URDF 原色 |
| `prep_station_isaac_ref/` | 二代实拍参考 V2 | 一代实拍参考 V2 |
| `prep_station_isaac_v3/` | 沿用二代 V2 | 一代增厚试样 V3 |

一代右手四根长指的近节和中节共八个截面，织物横宽从 V2 的 17.41–17.63 mm 增至 V3 的 20.53–20.61 mm。该值取自模型，不含防滑凸点。虎口厚度仍待实测，详见 `prep_station_isaac_v3/hands/sections_mm.csv`。

**四只手均为固定手势的视觉资产。** 转台演示只改变整体朝向。若要改变指节姿势，需要重新拟合包覆层或蒙皮。可动手指、碰撞、载荷和握刀判定仍以[切菜版 750 装配](../../cutting/evolution/mixed-hands.md)及其独立验收为准。

[资产与环境](../current.md) · [验证记录](../../../verification.md)
