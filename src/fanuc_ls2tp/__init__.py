# -*- coding: utf-8 -*-
"""
@File     :   __init__.py
@Desc     :   fanuc-ls2tp 包入口, 导出离线 .LS 编译 .TP 的全部公开接口
@Note     :   零第三方运行依赖, 仅使用 Python 3.11+ 标准库
"""
from __future__ import annotations

from .compiler import (
    CompileReport,
    compile_batch,
    compile_ls_file,
    compile_ls_to_tp,
    parse_tp_sections,
    verify_with_printtp,
)
from .lzss import compress_lzss, decompress_lzss
from .mn_encoder import CompileError, encode_int, encode_mn_line, extract_referenced_points
from .pos_encoder import PointRecord, encode_config, parse_and_encode_pos_section
from .rgx import GroupSpec, RgxProfile, default_site_profile, load_rgx_profile

__version__ = "0.1.0"

__all__ = [
    "__version__",
    "compress_lzss",
    "decompress_lzss",
    "GroupSpec",
    "RgxProfile",
    "load_rgx_profile",
    "default_site_profile",
    "CompileError",
    "encode_int",
    "encode_mn_line",
    "extract_referenced_points",
    "PointRecord",
    "encode_config",
    "parse_and_encode_pos_section",
    "CompileReport",
    "parse_tp_sections",
    "compile_ls_to_tp",
    "compile_ls_file",
    "compile_batch",
    "verify_with_printtp",
]
