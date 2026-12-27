# 只迁移发生变化的 essential 资产

在项目根用 Python 3.12 执行。发送和接收都使用带 `tools/asset_versions.py` 的同版工具。首次安装按[换机教程](migrate.md)选全量包。已有 Version 02 平铺目录的机器可按下文原地升级，无须重新传模型。

## 看当前版本

```bash
python3 tools/asset_versions.py status
```

目标机器只需提供想更新的那一行。每层合并计算两棵目录下同名分层的普通文件。可用完整 ID，或至少 12 位且唯一的前缀。

| 层 | 初始 ID 前缀 | 写入位置 |
|---|---|---|
| core | `6780cb7ae287` | `local/essential/core/` 运行模型与标定，`vendor/essential/core/` 的 MCUT |
| extended | `18be23a374ad` | `local/essential/extended/` 备菜台、额外模型、编辑资料 |
| teleop | `7520192788ea` | `local/essential/teleop/` 右手模型，`vendor/essential/teleop/` 的 SDK 与补丁 |

`not installed` 表示缺少此层。按[分包说明](../docs/agent/assets/evolution/migration.md)先补齐对应主包或模型包。扩展目录中指向 core 的链接用于保持模型相对引用，编辑前用 `readlink -f` 确认实体位置。不要把本机编译、录像或凭据放入版本目录。

## 发送端

下面假设接收机仍使用第一版 core，发送机已修改模型。每次用接收机的实际 ID 替换 base。新版本要保留快照，多个旧版本可直接跳到最新版本。

```bash
set -e
base=6780cb7ae287
python3 tools/asset_versions.py snapshot core
target=$(python3 tools/asset_versions.py status | awk '$1=="core"{print $3}')
python3 tools/asset_versions.py diff "$base" "$target"
```

检查新增、修改和移除列表，确认只包含允许迁移的文件。没有差异时不需要发送任何文件。确认后在同一个终端执行。

```bash
python3 tools/asset_versions.py pack "$base" "$target"
```

复制命令输出的 `.tar.gz` 和同名 `.sha256`。增量中包含前后两份清单，新内容按 SHA-256 仅传一次，已有内容改名时复用接收端原文件。打包前后会检查发送端实际状态，已存在的同名包不会被覆盖。

初始快照在 `manifests/asset_versions/`，后续快照在 `local/transfer/asset_versions/`。如果发送端不认识旧 ID，请从接收端取得对应的完整 ID 命名的 JSON，放在发送端的后续快照目录。接收端可先运行 `snapshot core` 记录当前状态。若接收端有未合并的修改，请先保留并核对这些修改，勿直接将其当作发布基线。

## 接收端

暂停使用这一层的进程。在项目根执行，把路径换成实际收到的包。只接收可信来源的文件，校验值用于发现传输损坏。

```bash
patch="$HOME/Downloads/update.tar.gz"
python3 tools/asset_versions.py apply "$patch"
```

默认只校验和预演，显示版本和变动路径。确认后在同一终端执行。

```bash
python3 tools/asset_versions.py apply "$patch" --execute
python3 tools/asset_versions.py status
```

遇到基准不符、文件被本地改动、链接异常或校验失败时停止。已是目标版本则跳过。替换和移除的文件移入 `local/archive/asset_updates/`，每次独立保存，并写入 base.json。常规安装异常会尝试还原。若断电或进程被强制终止，请先核对备份和当前 ID。清单不含历史文件实体，单独保存清单无法重建旧文件。

## 旧机器一次性升级

已安装原版 Version 02 且仍使用 `local/essential/robots/` 等平铺目录时，先更新项目源码和清单，保留已有资产。在平铺的工程根执行。已分层的机器跳过此节。

```bash
python3 tools/asset_layout.py
python3 tools/asset_layout.py --apply
python3 tools/asset_versions.py status
```

第一条预检，发现未知或改动过的文件就停止。第二条在本地生成新目录，原目录保存在 `local/archive/flat_*/`，需预留约一份资产的可用空间。若只有旧压缩包，直接使用新源码的 `tools/local_bundle.py restore`，工具自动转换旧 Version 02 包的成员路径。旧 dec27 整套备份按原版说明在独立目录恢复后再升级。

本工具只处理 essential。Git 源码、冻结基线、研究数据、录制、成片及环境按各自流程交接。快照会记录可用的 Git HEAD 和工作树状态，同一提交下的资产仍可独立变化。只有初始包使用原始固定清单做全量校验，增量更新后请按目标 ID 验收。
