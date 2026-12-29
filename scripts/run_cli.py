# -*- coding: utf-8 -*-
"""
@File     :   run_cli.py
@Desc     :   PyInstaller 单文件 exe 启动入口, 代理调用 cli.main
@Note     :   frozen exe 拖入 .ls 且未显式指定 --pause 时, 报错信息需清晰落盘到 stderr
"""
from __future__ import annotations

import sys

from fanuc_ls2tp.cli import main


def _is_dragged_ls() -> bool:
    argv = list(sys.argv[1:])
    return any(str(item).lower().endswith(".ls") for item in argv)


if __name__ == "__main__":
    if getattr(sys, "frozen", False) and _is_dragged_ls() and "--pause" not in sys.argv:
        try:
            raise SystemExit(main())
        except SystemExit:
            raise
        except Exception as exc:
            print(f"错误: {exc}", file=sys.stderr)
            sys.stderr.flush()
            raise SystemExit(1)  # 状态：拖放场景保证错误信息落到 stderr
    raise SystemExit(main())
