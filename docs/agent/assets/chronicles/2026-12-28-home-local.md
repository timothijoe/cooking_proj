# 2026-12-28 · 数据盘上的项目资料与帧目录

## 目录约定

开发机保留 `/data/home_local/<项目名>/` 作为多个项目共用的本地资料区。当前只有 `chop_wok_cooking_proj/`。今后其他项目可使用同级子目录。此次只补充说明，项目目录和链接都未移动。

| 位置 | 用途 |
|---|---|
| `~/chop_wok_ws/cooking_proj/` | 系统盘上的开发工作区。`runs` 指向项目内的 `local/research/experiments/` |
| `/data/home_local/chop_wok_cooking_proj/local/` | 12 月 24 日的资产、厂商库、输入和输出快照。部分历史实验帧仍从 `outputs/` 读取 |
| `/data/home_local/chop_wok_cooking_proj/transfer_from_outside/` | 机械臂、灵巧手和网格原件。共享工具可从这里重新导入模型 |

## 验证与备份边界

工作区当前实验中有 15 个 `frames` 或 `native_frames` 链接指向数据盘，`whole_potato` 有 13 个，`fastcut` 有 2 个。合计 12,455 个文件路径，按文件系统设备号和 inode 去重为 11,240 个文件。与[12 月 24 日记录](2026-12-24-storage.md)的路径数一致。

`old_local`、工作区下的旧备份以及 `~/timothy_project/formal_bak_timothy/cooking_proj/dec_27/` 中各有 15 条链接指向这同一批目录。仅复制这些链接无法独立恢复帧内容。第 07 批仍暂缓，未新增云端数据副本。需要在其他机器查看旧帧时，单独恢复对应帧文件并核对链接。常规模型解析见[本地资源](../../interfaces/local-resources.md)。

在原机复核当前工作区的 15 个链接可运行以下只读命令。每一行都应有有效目标，且位于上表的 `local/outputs/` 下。

```bash
cd ~/chop_wok_ws/cooking_proj
find local/research/experiments -type l -lname '/data/home_local/chop_wok_cooking_proj/local/outputs/*' -exec realpath -e {} \;
```
