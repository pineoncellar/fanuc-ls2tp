# fanuc-ls2tp

一个读取 ROBOGUIDE `.rgx` 工作单元配置，自动将 FANUC `.LS` 程序离线编译为二进制 `.TP` 程序的简单程序，不依赖 ROBOGUIDE / WinOLPC，可作为 Python 库接入其它项目，也可独立打包为 `.exe`。

```mermaid
flowchart LR
    RGX[".rgx 配置"] --> TOOL["fanuc-ls2tp"]
    LS["离线 .LS"] --> TOOL
    TOOL --> TP["二进制 .TP"]
```
