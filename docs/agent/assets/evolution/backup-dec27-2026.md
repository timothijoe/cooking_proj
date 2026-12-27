# dec27_2026 · 切菜工程与重要资产备份

本版将分支 `chop_wok_version_01_branch_tj_ubuntu` 的源码、完整 docs 和重要本机资产备份到 `/home/ubuntu/chop_wok_ws/important_bak/valuable_local/dec27_2026/`。目标目录的 README.md 和 VERSION.txt 记载完整提交 ID。分支后续会移动，恢复时以该 ID 为准。也可在本分支执行以下命令查本页首次加入的版本。

```bash
git log --diff-filter=A --format=%H -- docs/agent/assets/evolution/backup-dec27-2026.md
```

| 文件 | 可恢复的内容 |
|---|---|
| source.tar.gz | 对应提交的项目文件，含文档、清单、测试与腕指回放代码 |
| runtime-minimal.tar.gz | local/essential、local/baseline 和 vendor/essential/mcut，含五路标定、V7、切菜 V43 和豆腐 V4 |
| hardware-sdk.tar.gz | 天机 0408、无极 2026.12.21 和补丁，仅限授权环境 |
| research-essential.tar.gz | 原始录制、OMI 版本快照与参考代码、V5 参数、完整 V6 重拟合输入和左刀归档脚本及轨迹 |

按备份目录 README.md 在空目录恢复。用 SHA256SUMS 验证归档，再用 assets.sha256 核对解包后的资产。研究包含上游原件和实拍，仅留授权存储。运行环境、缓存、一般实验输出与展示视频不在本版范围内。换设备时重新核对标定。

[运行环境](../../../../tutorials/environment_setup.md) · [V7](real2sim-look.md) · [OMI 增量迁移](omi-migration.md) · [腕指回放](../../replay/evolution/omi-wrist.md)
