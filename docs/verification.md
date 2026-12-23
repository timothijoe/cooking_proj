# 基线与证据

## 20 号保存点

- 上海时间 2026-12-24，分支 `chop_wok_version_01_branch`。基线 `2cc5bdb5c4587692d12b22ea5c01dbd439fa8c70` 只跟踪原三文件。当前实现存在于未提交工作树。文档编写前的独立保存点是 `../bak/chop_wok_20_20261224_0216/`。
- `work/` 包含源码、本机模型和实验数据。`source.tar.gz` 覆盖当时 Git 已跟踪和未忽略的新文件，已与源逐项比较。`history.bundle` 仅保存 HEAD 可达历史。`SHA256SUMS` 和 `files.sha256` 分别验证归档及 work 内 5,503 个实体文件。另行保留软链接，未将外部运行时、帧目录目标或虚拟环境打包。
- `verify/` 保存整理期间的独立检查，位于 work 之外。[恢复方法](../tutorials/restore.md) · [带哈希的基线清单](../manifests/checkpoint.json)

## 实际复验

| 检查 | 结果 |
|---|---|
| 快照 | bundle 验证、归档比较、完整 SHA-256 清单通过 |
| 当前工作树 | Python 3.12.7、MuJoCo 3.10.0、NumPy 2.5.5。`uv run --locked pytest -q` 共 13 项通过，40.86 s。`verify/tests.log` |
| 独立模型路径 | 用原项目解释器在快照 work 中取消资源变量覆盖，`python -m cooking.cutting --m6lite750 --cycles 3` 重算到 `verify/nine` |
| 复算对比 | 成功，37.83 s，9 刀 10 块。对 20 号 phase、time_s、qpos、qvel、poses、names、loads_n 用 `numpy.array_equal` 检查，全相等。`verify/compare.json` |
| 19、20 | 对应的 report.json、rollout.npz、display.xml 和 grip_check.json 分别同哈希，视频哈希不同。20 号为 946 帧、25 fps、37.84 s |
| 接口 | 三个模块及 Isaac 两个脚本的 help 可读，Shell 入口语法通过。独立环境为 Python 3.11.13 |
| 视频和性能 | 桌面 20 份文件分别与来源匹配。Isaac 原始 70 事件统计见[性能](agent/fastcut/evolution/latency.md)，本轮只重读报告 |

运动学、单手、分裂、750、批量与缓存检查分别见 [simulation](../tests/test_simulation.py)、[cutting](../tests/test_cutting.py)、[mixed hands](../tests/test_m6lite750.py) 和 [fastcut](../tests/test_fastcut.py)。自动测试中的 750 是一轮三刀，完整九刀有单独的重算证据。当前版本用固定机位观察的最终效果仍需操作者判断。

## 判读规则

文件存在只证明已接收。静态检查和导入不代表运行。自动测试仅覆盖断言。无窗口计算需保留报告和数据。视频解码、桌面窗口可见、人工观察认可分别记录。无显示服务的终端曾触发 GLFW 初始化失败，不能把这次调用记成 Viewer 通过。SDK 只读、dry-run 和真实运动属于不同级别，本项目均未执行。外部旧工程另列[证据](experiments.md)。

整理期间一次示例命令意外执行，日志及额外结果隔离在 `verify/tutorial-run`。复原 CMake 缓存后将工作树 local 与初始快照按内容和链接比较，排除 Python 缓存后无差异。该试跑不计入版本基线。
