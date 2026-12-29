# -*- coding: utf-8 -*-
"""
@File     :   cli.py
@Desc     :   命令行入口, 批量或单个编译 .LS 为 .TP
@Note     :   对应 pyproject 的 [project.scripts] 入口 fanuc-ls2tp = "fanuc_ls2tp.cli:main"
"""
from __future__ import annotations

import argparse
import sys
import zipfile
from pathlib import Path
from typing import Sequence

from .compiler import compile_ls_file, verify_with_printtp
from .rgx import RgxProfile, load_rgx_profile


# ------- 命令行参数 -------
def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(prog="fanuc-ls2tp", description="将 FANUC .LS 程序离线编译为二进制 .TP 程序")
    parser.add_argument("inputs", nargs="*", help="待编译的 .ls 文件或目录")
    parser.add_argument("-o", "--output", default=None, help="输出文件或目录, 多文件/目录输入时视作输出目录")
    parser.add_argument("--rgx", default=None, help="ROBOGUIDE .rgx 工作单元配置路径")
    parser.add_argument("--info-rgx", action="store_true", help="仅打印 --rgx 解析出的配置摘要后退出")
    parser.add_argument("--strict", action="store_true", help="严格模式, 告警升级为错误")
    parser.add_argument("--verify", action="store_true", help="编译后调用本机 printtp.exe 回读核验")
    parser.add_argument("--robot-ini", default=None, help="配合 --verify 使用的 robot.ini 路径")
    parser.add_argument("--printtp", default=None, help="配合 --verify 使用的 printtp.exe 路径")
    parser.add_argument("--pause", action="store_true", help="结束后等待回车再退出")
    return parser


# ------- 输入收集 -------
def _collect_inputs(raw_inputs: Sequence[str]) -> tuple[list[Path], bool]:
    files: list[Path] = []
    seen: set[str] = set()
    has_dir = False
    for item in raw_inputs:
        path = Path(item)
        if path.is_dir():
            has_dir = True
            directory_files = sorted(
                (entry for entry in path.iterdir() if entry.is_file() and entry.suffix.lower() == ".ls"),
                key=lambda entry: entry.name.lower(),
            )
            for entry in directory_files:
                key = str(entry.resolve()).lower()
                if key in seen:
                    continue  # 状态：同名重复输入按解析路径去重
                seen.add(key)
                files.append(entry)
            continue
        key = str(path.resolve()).lower()
        if key in seen:
            continue
        seen.add(key)
        files.append(path)
    return files, has_dir


# ------- rgx 摘要 -------
def _print_rgx_summary(profile: RgxProfile) -> None:
    limits = profile.gp3_limits
    limit_text = f"{limits[0]} ~ {limits[1]}" if limits is not None else "无"
    orders = ", ".join(profile.order_codes) if profile.order_codes else "无"
    print(f"工作单元: {profile.cell_name}")
    print(f"VRC 版本: {profile.vrc_version}")
    print(f"备份版本: {profile.backup_version}")
    print(f"工艺工具: {profile.app_tool} ({profile.app_tool_order})")
    print(f"DEFAULT_GROUP: {profile.default_group_str} (0x{profile.default_group_mask:02X})")
    print(f"GP3 限位: {limit_text}")
    print(f"订购项: {orders}")


# ------- 编译执行 -------
def _execute(parser: argparse.ArgumentParser, args: argparse.Namespace) -> int:
    if args.info_rgx:
        if not args.rgx:
            print("错误: --info-rgx 需要同时指定 --rgx", file=sys.stderr)
            return 2
        try:
            profile = load_rgx_profile(args.rgx)
        except (OSError, ValueError, KeyError, zipfile.BadZipFile) as exc:
            print(f"读取 rgx 失败: {exc}", file=sys.stderr)
            return 1
        _print_rgx_summary(profile)
        return 0  # 状态：仅打印摘要后直接退出
    if not args.inputs:
        parser.print_help()
        return 2
    try:
        profile = load_rgx_profile(args.rgx) if args.rgx else None
    except (OSError, ValueError, KeyError, zipfile.BadZipFile) as exc:
        print(f"读取 rgx 失败: {exc}", file=sys.stderr)
        return 1
    inputs, has_dir = _collect_inputs(args.inputs)
    if not inputs:
        print("编译失败: 未找到可编译的 .ls 文件", file=sys.stderr)
        return 1
    batch_mode = len(inputs) > 1 or has_dir
    output_dir: Path | None = None
    single_output: str | None = None
    if batch_mode and args.output:
        output_dir = Path(args.output)
        try:
            output_dir.mkdir(parents=True, exist_ok=True)
        except OSError as exc:
            print(f"创建输出目录失败: {exc}", file=sys.stderr)
            return 1
    if not batch_mode:
        single_output = args.output
    reports = []
    verify_failed = False
    try:
        for source in inputs:
            target = output_dir if batch_mode else single_output
            report = compile_ls_file(source, target, profile=profile, strict=args.strict)
            reports.append(report)
            for message in report.warnings:
                print(f"告警: {message}")
            if args.verify:
                source_text = source.read_text(encoding="utf-8", errors="replace")
                result = verify_with_printtp(
                    report.output_path,
                    source_text,
                    printtp_exe=args.printtp,
                    robot_ini=args.robot_ini,
                )
                ok = bool(result["ok"])
                if not ok:
                    verify_failed = True
                print(
                    f"核验 {report.prog_name}: {'通过' if ok else '失败'}, "
                    f"最大坐标误差={result['max_diff']}, mn_match={result['mn_match']}, "
                    f"config_match={result['config_match']}"
                )
                if not ok:
                    print(f"核验详情: {result}", file=sys.stderr)
    except (OSError, ValueError, KeyError, zipfile.BadZipFile) as exc:
        print(f"编译失败: {exc}", file=sys.stderr)
        return 1
    for report in reports:
        print(f"{report.prog_name}: {report.point_count} 点, {report.line_count} 行 -> {report.output_path}")
    return 1 if verify_failed else 0


# ------- 入口 -------
def main(argv: Sequence[str] | None = None) -> int:
    parser = _build_parser()
    args = parser.parse_args(argv)
    code = _execute(parser, args)
    if args.pause:
        try:
            input("按回车键退出...")
        except EOFError:
            pass  # 状态：非交互环境不阻塞退出
    return code


if __name__ == "__main__":
    raise SystemExit(main())
