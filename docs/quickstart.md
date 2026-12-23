# 开发者快速检查

在项目根目录先读[安全说明](safety.md)，核对[资源](../manifests/README.md)。已有环境使用以下命令。初次准备见[安装教程](../tutorials/environment_setup.md)。

```bash
git status --short --branch
uv lock --check
uv run --locked python -m cooking --help
uv run --locked python -m cooking.cutting --help
uv run --locked python -m cooking.fastcut --help
uv run --locked pytest -q
```

测试需要本机基础和 750 模型、MCUT。测试成功后，可在全新目录用 [750 教程](../tutorials/cutting.md)进行完整九刀回归，按[基线](verification.md)核查。只读回放不必重跑动力学。Isaac GPU 环境要通过[小规模实验](../tutorials/fastcut.md)单独验收。
