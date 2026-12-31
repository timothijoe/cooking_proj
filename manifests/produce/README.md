# 实物食材样本库

每个实物单独编号。实物用完、变质或被切开后保留旧样本和原始 GLB。同种食材下次新建样本，便于用同一批模型重复实验。原有土豆网格生成器和食材物理参数库不变。

| 样本 | 外包尺寸 XYZ（mm） | 网格体积（cm³） | 记录 | 模型 |
|---|---|---:|---|---|
| 橘子 001，果蒂朝上 | 75.35 × 77.13 × 63.44 | 212.2 | [mandarin-feishu_20261231-001](mandarin-feishu_20261231-001.json) | [GLB](../../local/essential/core/meshes/produce/feishu_20261231/mandarin/001/mandarin.glb) |
| 土豆 001，切面朝下 | 69.97 × 83.24 × 58.16 | 180.6 | [potato-feishu_20261231-001](potato-feishu_20261231-001.json) | [GLB](../../local/essential/core/meshes/produce/feishu_20261231/potato/001/potato.glb) |

首批来源为 `~/zt_folder/light_shape_forge/mesh_assets/feishu_20261231/`。重建采用 65 mm 标记假设，未用量具核对。果皮细节、芽眼、底部形状及部分颜色由建模补足。GLB 单位米，局部 +Z 朝上，底面外包盒中心为原点。两件都有顶点色，原件按字节保存。质量、摩擦、压缩特性未测，体积不能替代称重。

## 追加样本

[入库工具](../../tools/produce.py)按文件名、批次和正整数样本号建立 JSON 记录与原件。每个批次内同类第 2 件使用 `--number 2`，新批次可从 1 开始。相同编号已有不同内容时拒绝覆盖。当前导入约定为单件封闭、米制、+Z 向上的 GLB，文件名使用小写英文、数字和下划线。导入前先核对坐标方向和比例。每次运行 verify 会遍历本目录全部样本，不依赖手工表格。

```bash
cd ~/chop_wok_ws/cooking_proj
export PYTHONPATH=local/runtime/orange_render:local/runtime/learning/food_v2_deps
.venv/bin/python -m tools.produce verify
# 示例，替换下一件食材的路径和编号后使用
# .venv/bin/python -m tools.produce add /path/to/mandarin.glb --batch feishu_20261231 --number 2 --label 橘子
# .venv/bin/python tools/asset_versions.py snapshot core
```

新环境可使用 [可选依赖](../../requirements-orange.txt)。本批 core 从 `97158291031c` 更新至 `5a297a30a698`，只新增两个 GLB。原件在本机 core 层，Git 中的 JSON 只含索引和校验值。换机按[资产增量说明](../../tutorials/asset_updates.md)同步[两件食材增量包](../../local/transfer/produce_20261231_core.tar.gz)。[首批橘子自由滚动试验](../../docs/agent/simulation/chronicles/2026-12-31-orange-roll.md)
