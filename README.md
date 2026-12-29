# fanuc-ls2tp

`fanuc-ls2tp` 读取 ROBOGUIDE `.rgx` 工作单元配置，将 FANUC `.LS` 程序离线编译为二进制 `.TP` 文件。

## 快速开始

```sh
uv sync
uv run fanuc-ls2tp --rgx path/to/cell.rgx input.ls -o out_tp
```

需要：Python 3.11+、`uv`。编译结果写入 `out_tp/<PROG_NAME>.TP`。

> [公开 API 入口](./src/fanuc_ls2tp/__init__.py) — 供 `fanuc-ls-converter` 与其他 Python 项目直接导入
> 
> [打包脚本](./scripts/build_exe.ps1) — 构建独立 `dist/fanuc-ls2tp.exe` 与 `dist/fanuc_ls2tp-*.whl`
