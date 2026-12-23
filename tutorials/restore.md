# 在新目录恢复 20 号

从原工作区根目录执行。先检查完整性。校验失败时停止，不要在当前工作树解压或覆盖。

```bash
snapshot=../bak/chop_wok_20_20261224_0216
(cd "$snapshot" && sha256sum -c --quiet SHA256SUMS)
(cd "$snapshot/work" && sha256sum -c --quiet ../files.sha256)
restored=$(mktemp -d)
cp -a "$snapshot/work/." "$restored/"
printf '%s\n' "$restored"
```

工作副本含整理前的源码、模型、实验结果及 `runs` 兼容链接。`source.tar.gz` 只含源码侧，`history.bundle` 保留基线历史，`tracked.patch` 不含未跟踪实现。外部帧链接指向原挂载点。虚拟环境、桌面文件、共享库和系统安装需单独处理。

用原项目的解释器在副本中计算，或先在副本内[重建环境](environment_setup.md)。请保留上一步终端变量。

```bash
python_bin="$PWD/.venv/bin/python"
(cd "$restored" && "$python_bin" -m cooking.cutting --m6lite750 --cycles 3 --output local/outputs/restored-check)
```

预期 9 刀 10 块，约 37.83 s。跨平台比较判据即可。Ctrl+C 可中止，未完成目录不能当成成功。需要帧时核对 `../bak/cooking-render-frames-wwtiydlm/locations.json`，先恢复到新目录，避免更改链接指向的原件。
