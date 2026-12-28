# 2026-12-28 · 分层备份与空目录复验

上海时间 19:31，基于 chop_wok_version_02_branch_tj_ubuntu 的 a103a7b5b328b24f795b55218f2841bc676ba53a 工作树，在 `/home/ubuntu/chop_wok_ws/important_bak/valuable_local/dec28_2026/essential_a103a7b/` 新建备份。保留同级既有 local 副本和前一天的备份。目录中 README.md 和 SHA256SUMS 用于恢复。源码包的 469 份文件含当时未提交的海绵等修改，未包括本条事后记录。

simulation_v02、teleop_v02、models_v02 分别有 473、176、622 项，覆盖 local/essential、vendor/essential、local/baseline 全部 1,251 份普通文件及 20 份记录。guard_sponge 另存护具依赖的 motion.npz 与海绵数据。archives 保存 OMI V2 源快照、适配快照、旧对照输入和泡沫托原包。未备份虚拟环境、全部实验或视频。

三包在空目录恢复后，三层 ID、运行清单、SDK、记录、扩展模型和两组快照校验均通过，无断链。复用本机已有 Python 与海绵运行环境，执行 `python -m pytest -q tests/test_sponge*.py tests/test_m6lite750.py tests/real/test_omi_v2.py`，20 项通过。未连接硬件，未验证全新环境安装。另在临时目录从初版 core 6780cb7ae287 与 extended 18be23a374ad 应用两个增量，结果分别匹配 97158291031c 与 9b42f85fef30。teleop 仍为 7520192788ea。增量不适用于旧平铺布局。

[资产分层](../evolution/storage.md)
