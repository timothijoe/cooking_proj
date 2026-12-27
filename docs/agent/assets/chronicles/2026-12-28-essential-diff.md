# 2026-12-28 · Version 02 对照 TJ 交接包核查资产增量

## 比较对象

在[旧机合并](2026-12-28-restore.md)和[四包复验](2026-12-28-bundles.md)之后，复核扩展模型的来源及其对运行包的影响。TJ 源码目录没有附带 `local/` 和 `vendor/`，采用 `dec27_2026.zip` 中的 `assets.sha256` 作基准。已确认其内容与本地解包副本逐字节相同，VERSION.txt 对应参考提交 `a7c0a5359f6a32c364f388cc7f151a930f0bbfcd`。比较范围限于交接包实际提供的内容，无法据此推断 TJ 原机还有哪些未导出文件。

## 文件与容量

按项目相对路径和 SHA-256 比较普通文件，单位为十进制 MB。九个预览视频链接不计入，未跟随链接读取目标。基线单列核对。

| 目录 | TJ 文件 | Version 02 文件 | TJ MB | Version 02 MB | 增加 MB |
|---|---:|---:|---:|---:|---:|
| `local/essential/` | 352 | 968 | 189.42 | 1,088.34 | 898.92 |
| `vendor/essential/` | 148 | 148 | 53.06 | 53.06 | 0 |
| 两个 essential 目录合计 | 500 | 1,116 | 242.47 | 1,141.39 | 898.92 |
| `local/baseline/` | 112 | 112 | 113.05 | 113.05 | 0 |

原有 500 项与 112 项基线均无缺失、无同路径改动。新增文件共 898,919,963 字节，全部匹配 [models_v02 清单](../../../../manifests/models_v02.sha256)及本机 `local/archive/handoff/import_20261228.tsv` 的源文件哈希。两份同名 CMakeLists.txt 仍使用 TJ 的精简配置，旧版单独归档。

- 616 条新路径中，101 条的内容已在 TJ 的两个 essential 目录出现，占 67.76 MB。
- 剩余路径按哈希每种只计一次，得到 408 种新内容、682.03 MB。另有 107 条为新增内容在不同目录的副本，占 149.13 MB。保留相对位置，未删除或合并文件。
- 两主包 458 和 169 项都能在 TJ 原始 1,848 项总表中按路径和哈希找到。研究包 320 项中有 74 项匹配，其余 246 项在 `local/research/`，不计入本次 essential 增量。各类文件和用途见[纪传体](../evolution/migration.md#相比-tj-增加的模型)。

## 复核方法

在保留 TJ 解包副本及完整 Version 02 资产的项目根执行。预期依次输出原有路径、新增路径、新增字节、去重后的新内容数及字节数。

```bash
python3 - <<'PY'
from pathlib import Path
import hashlib

roots = ('local/essential/', 'vendor/essential/')

def read_lock(path):
    return {name: sha for sha, name in
            (row.split('  ', 1) for row in Path(path).read_text().splitlines())}

tj = read_lock('local/transfer/dec27_2026/assets.sha256')
old = {name: sha for name, sha in tj.items() if name.startswith(roots)}
now = {}
for root in roots:
    for path in Path(root).rglob('*'):
        if not path.is_symlink() and path.is_file():
            with path.open('rb') as stream:
                now[str(path)] = hashlib.file_digest(stream, 'sha256').hexdigest()
assert old.items() <= now.items()
added = {name: sha for name, sha in now.items() if name not in old}
assert added == read_lock('manifests/models_v02.sha256')
known = set(old.values())
sizes = {sha: Path(name).stat().st_size for name, sha in added.items() if sha not in known}
print(len(old), len(added), sum(Path(p).stat().st_size for p in added),
      len(sizes), sum(sizes.values()))
PY
```

本次结果为 `500 616 898919963 408 682034742`。本轮重新核对 Version 02 整目录校验表及五份逐文件清单，分包工具的 14 项测试通过。仿真结果采用既有复验证据，本轮未操作真机。

[换机交接单](../../../handoff.md) · [资产编年索引](README.md)
