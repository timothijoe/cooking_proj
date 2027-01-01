# 2027-01-01 · 双机资产交换前的本机标记

[资产集合清单](../../../../manifests/asset_sets/20270101_5fcf39ab3706bf5b.json) · [可交换的清单 ZIP](../../../../local/transfer/asset_marks/essential_5fcf39ab3706bf5b.zip) · [校验文件](../../../../local/transfer/asset_marks/essential_5fcf39ab3706bf5b.zip.sha256) · [互传步骤](../../../../tutorials/asset_updates.md#两台电脑轮流修改时)

在 `tj-ubuntu/wuji-produce-review-20261231` 的 `66dcae8d5b9a2c45e030bc88a41ef7a9c95e9f1a` 工作树记录。标记生成时工作树有未提交改动，清单中的 Git 基点记录生成时状态。三层组合 ID 前缀为 `5fcf39ab3706bf5b`。此次只记录本机，尚未知另一台的状态。双方核对相同后才可作为共同基点。

| 层 | ID 前缀 | 普通文件数 | 字节 |
|---|---|---:|---:|
| core | `5a297a30a698` | 358 | 196,294,799 |
| extended | `9b42f85fef30` | 622 | 908,567,468 |
| teleop | `7520192788ea` | 153 | 58,990,698 |
| 合计 | | 1,133 | 1,163,852,965 |

相对旧 core `97158291031c` 增加橘子和土豆原始 GLB，两件共 6,251,388 字节。未动现有的 local 或 vendor 资产实体。旧 ID 对应的清单可能记有首次创建它的旧 Git 基点，新集合记录本次观察时的 Git 状态。

- 现有 [runtime.sha256](../../../../manifests/runtime.sha256) 中 120 个 local/baseline 文件共 113,066,296 字节，单独校验。
- [B 调力居中回放补充清单](../../../../manifests/asset_sets/potato_force_b_20270101.sha256) 另列 43 个文件，共 59,722,976 字节。包含修形土豆、V6 XML 和引用的右手模型及皮肤、左刀与护具归档、居中轨迹四件。仅为该回放明确依赖，不覆盖 19 组实验、所有感知数据或实拍资料。已有文件按校验值复用。
- 标记 ZIP 仅含各层逐文件元数据及 mark.json，校验文件放在包旁。未发送任何文件。两台临时目录已演练比对、冲突、预演、正向更新及反向更新。
