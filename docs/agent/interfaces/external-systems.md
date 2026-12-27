# 外部系统与边界

| 外部依赖 | 使用位置 | 作用和约束 |
|---|---|---|
| MuJoCo 3.10.0、NumPy | [项目依赖](../../../pyproject.toml) | CPU 动力学、几何查询和回放。EGL 用于离屏，Viewer 需要桌面 |
| MCUT v1.3.0 | [几何桥](../../../cooking/cutting/geometry.py) | 动态加载本地原生库，外部覆盖需可信。上游标签和库文件中的 1.2.0 版本号可不同，按来源提交和编译参数判定 |
| Isaac Sim 5.1、USD、PhysX、RTX | [启动脚本](../../../cooking/fastcut/launch.sh) | SDK Python 3.11。仿真应用启动后再导入扩展。执行脚本时解除 CONDA_PREFIX，将 OMP 与 OpenBLAS 线程数设为 1 |
| FFmpeg、ffprobe、Noto CJK | [750 渲染](../../../cooking/cutting/film750.py)、[Isaac 演示](../../../cooking/fastcut/demo.py) | 视频、中文信息条和解码校验。ffplay 是可选的本机播放器 |
| Blender 4.5.16、OptiX | 旧软体轨迹展示 | 20 号流程没有调用 Blender。共享入口本机指向数据盘已有安装 |
| 天机 SDK、Wuji 工具集 | 厂商资料副本；[37 号注入式适配](../../../cooking/mit_contact_sdk.py) | 默认模块只读模型；MIT_V2 适配器需外部显式提供已连接设备，已做假设备测试，未做实机发送/现场时钟同步验收，无自动连接入口 |

`vendor/essential` 中可能有独立设备脚本。不能依据当前 Python 包的默认行为推断厂商脚本安全。禁止用“试运行”验证未知设备程序。具体范围见[安全说明](../../safety.md)。
