# Wuji Hand 接口

安装入口：`tianji-robot = tianji_robotics.cli:main`。仿真域提供 `wuji-replay`、
`wuji-table-retreat`、`wuji-angle-bar`；硬件域当前可靠的公开安全入口是
`hardware wuji-sdk preflight`。

规范轨迹包含递增 `time_s` 与 `(N, 20)` 关节弧度。SDK 依赖从 `local/vendor` 注入；
录制从 `local/data/recordings*` 注入。实体发送工具是实验接口，不得由仿真模块导入。

## 二代手边界

上述 preflight 与一代工具不等同二代 `wuji_sdk`。二代目前采用 `scripts/hardware/wuji2_*.py`
实验入口；命令、录制字段、扫描/使能语义见[二代工具](../real_robot/evolution/wuji2-hand-tools.md)。
`--dry-run` 仍连接设备，`--passive` 会使能发布目标，不能当作离线校验。
二代轨迹桥接只发送手部 20 列，不控制机械臂，也不加载 PPO 在线决策。
