# 2026-12-25 · 备菜台与 Wuji 四手独立保存点

上海时间 17:33，已将备菜台及两代左右手保存到 `/home/linux/chop_wok_ws/bak/prep_station_v1_20261225_1733/`，约 1.7 GB。工作目录是 `/home/linux/chop_wok_ws/prep_station_v1/`。[模型、压缩包与视频选用说明](../evolution/prep-station.md)列出各版本入口。

## 保存范围

| 快照内目录 | 内容 |
|---|---|
| `prep_station_v1/` | 基础摆台、两版 Blender 环绕展示、Isaac Sim 原色及实拍参考 V2/V3、四手合集、预览和压缩包 |
| `inputs/m6lite750/` | 两代手的厂商 URDF、网格和许可 |
| `sources/` | 各阶段脚本、中间数据及四手预览帧，部分历史脚本含原机路径 |
| `rebuild/` | 从快照内的 V3 一代右手、V2 二代左手和厂商资料生成四个 GLB 的脚本 |
| `checks/` | `result.txt`、`usd.log` 和 `blender.log` |

切菜控制工程、硬件环境、原始实拍素材、系统运行时与虚拟环境未收入快照。切菜版本需要单独恢复。这里记录的备菜台和手套版本号独立于切菜实验编号。

## 校验并恢复到新目录

从 `cooking_proj` 根目录运行。先核对清单本身和清单列出的 673 项文件，再把完整工程复制到一个新目录。只查看场景时做到这一步即可。

```bash
(
  set -eu
  snapshot="$(realpath ../bak/prep_station_v1_20261225_1733)"
  cd "$snapshot"
  echo '0416a5febf8934b130697e3be79abb344c5d81ca45e88547ea2c5773be4edbef  SHA256SUMS' | sha256sum -c -
  sha256sum -c --quiet SHA256SUMS
  dest="$(mktemp -d "$HOME/chop_wok_ws/prep_station_restore_XXXXXX")"
  cp -a prep_station_v1 "$dest/"
  diff -qr prep_station_v1 "$dest/prep_station_v1"
  echo "$dest/prep_station_v1/isaac_sim/wuji_four_hands/"
)
```

## 重新生成四个 GLB（可选）

原机使用 Python 3.12.7、SciPy 1.13.1、NumPy 1.26.4。从 `cooking_proj` 根目录运行，输出留在新的临时目录。脚本会复制两只已有原型并生成对应侧的两只手。不同依赖版本可能影响文件字节。

```bash
(
  set -eu
  snapshot="$(realpath ../bak/prep_station_v1_20261225_1733)"
  dest="$(mktemp -d)"
  cd "$dest"
  mkdir -p regenerated/models regenerated/docs
  PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 python3 "$snapshot/rebuild/create.py"
  for file in "$snapshot"/prep_station_v1/isaac_sim/wuji_four_hands/models/*.glb; do
    cmp "$file" "regenerated/models/$(basename "$file")"
  done
  echo "$dest/regenerated/models/"
)
```

归档时四个 GLB 均与保存件逐字节一致。USD 依赖、Blender 贴图和录像解码的检查范围见[验证记录](../../../verification.md)。

[返回资产时间线](README.md) · [项目编年总索引](../../../timeline.md)
