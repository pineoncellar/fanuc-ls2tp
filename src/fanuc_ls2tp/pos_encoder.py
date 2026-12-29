# -*- coding: utf-8 -*-
"""
@File     :   pos_encoder.py
@Desc     :   将 .LS 的 /POS 点位文本段编码为 TP 二进制点位记录
@Note     :   记录头 4 字节 (pid, gmask, cmnt_off), 载荷含 GP1 笛卡尔或关节块与 GP3 直线轴块; 纯标准库实现
"""
from __future__ import annotations

import math
import re
import struct
from dataclasses import dataclass

from .mn_encoder import CompileError

# ------- 协议常数 -------
DEFAULT_CONFIG = "N U T, 0, -1, 0"
FLAG_BITS = {"F": 0x80, "L": 0x40, "U": 0x20, "T": 0x10}
CART_UF0_UT1_HEAD = bytes([0x20, 0x12, 0x00, 0x01])
CART_HEAD = bytes([0x20, 0x02, 0x01])
JOINT_HEAD = bytes([0x1C, 0x19, 0x30])
GP3_HEAD = bytes([0x08, 0x39, 0x08])
RECORD_HEAD_FMT = ">HBB"
POS_FLOAT_FMT = ">6f"
CONFIG_FMT = ">bbbB"
BYTE_MAX = 127
BYTE_MIN = -128

# ------- 正则定义 -------
POINT_RE = re.compile(r"P\s*\[\s*(\d+)\s*(?::\s*\"(?P<cmnt>[^\"]*)\")?\s*\]\s*\{(?P<block>.*?)\}\s*;", re.DOTALL)
GROUP_RE = re.compile(r"GP\s*(?P<num>\d+)\s*:")
UF_RE = re.compile(r"(?<![A-Za-z0-9_])UF\s*:\s*(-?\d+)")
UT_RE = re.compile(r"(?<![A-Za-z0-9_])UT\s*:\s*(-?\d+)")
CONFIG_RE = re.compile(r"CONFIG\s*:\s*(?:'([^']+)'|([^,\r\n]+(?:,[^,\r\n]+){0,3}))", re.IGNORECASE)


# ------- 数据结构 -------
@dataclass
class PointRecord:
    pid: int
    group_mask: int
    raw_bytes: bytes
    gp3_j1: float | None = None


# ------- 辅助解析 -------
def _clamp_byte(val: int) -> int:
    return max(BYTE_MIN, min(BYTE_MAX, val))


def _find_int(text: str, pattern: re.Pattern[str], default: int) -> int:
    match = pattern.search(text)
    if not match:
        return default
    return int(match.group(1))


def _find_coord(text: str, name: str) -> float | None:
    # 状态：兼容 .000 / -.000 / 科学计数法等数值写法
    match = re.search(rf"(?<![A-Za-z0-9_]){name}\s*=\s*([+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[Ee][+-]?\d+)?)", text)
    if not match:
        return None
    return float(match.group(1))


def encode_config(cfg_str: str) -> bytes:
    """编码 Config 字符串, 如 'N U T, 0, -1, 0' -> 4 字节。"""
    parts = [part.strip() for part in (cfg_str or DEFAULT_CONFIG).split(",")]
    head = parts[0] if parts else ""
    nums: list[int] = []
    for raw in parts[1:4]:
        try:
            nums.append(_clamp_byte(int(raw)))
        except ValueError:
            nums.append(0)
    while len(nums) < 3:
        nums.append(0)
    flags = 0
    for token in re.split(r"[\s/]+", head):
        if not token:
            continue
        flags |= FLAG_BITS.get(token.upper(), 0)
    return struct.pack(CONFIG_FMT, nums[0], nums[1], nums[2], flags)


def _split_groups(block: str) -> dict[int, str]:
    markers = list(GROUP_RE.finditer(block))
    if not markers:
        return {1: block}  # 状态：无 GPx 标记时默认按 GP1 处理
    groups: dict[int, str] = {}
    for idx, marker in enumerate(markers):
        start = marker.end()
        end = markers[idx + 1].start() if idx + 1 < len(markers) else len(block)
        groups[int(marker.group("num"))] = block[start:end]
    return groups


def _encode_gp1(pid: int, segment: str) -> bytes:
    uf = _find_int(segment, UF_RE, 0)
    ut = _find_int(segment, UT_RE, 0)
    cart = {axis: _find_coord(segment, axis) for axis in ("X", "Y", "Z", "W", "P", "R")}
    if cart["X"] is not None:
        cfg_match = CONFIG_RE.search(segment)
        cfg_str = (cfg_match.group(1) or cfg_match.group(2)).strip() if cfg_match else DEFAULT_CONFIG  # 状态：去掉单引号与尾部逗号
        payload = bytearray()
        if uf == 0 and ut == 1:
            payload += CART_UF0_UT1_HEAD  # 状态：UF0/UT1 使用专用笛卡尔头
        else:
            payload += CART_HEAD + bytes([((uf & 0x0F) << 4) | (ut & 0x0F)])
        payload += struct.pack(
            POS_FLOAT_FMT,
            cart["X"],
            cart["Y"] or 0.0,
            cart["Z"] or 0.0,
            cart["W"] or 0.0,
            cart["P"] or 0.0,
            cart["R"] or 0.0,
        )
        payload += encode_config(cfg_str)
        return bytes(payload)
    joints = [_find_coord(segment, f"J{idx}") for idx in range(1, 7)]
    if any(value is not None for value in joints):
        return JOINT_HEAD + bytes([ut & 0xFF]) + struct.pack(
            POS_FLOAT_FMT, *(math.radians(value or 0.0) for value in joints)
        )
    raise CompileError(f"点位 P[{pid}] 的 GP1 块缺少笛卡尔或关节数据")


def _encode_gp3(pid: int, segment: str, fallback_ut: int) -> tuple[bytes, float]:
    j1 = _find_coord(segment, "J1")
    if j1 is None:
        raise CompileError(f"点位 P[{pid}] 的 GP3 块缺少 J1 数据")
    ut3 = _find_int(segment, UT_RE, fallback_ut)
    return GP3_HEAD + bytes([ut3 & 0xFF]) + struct.pack(">f", j1), j1


# ------- 段解析 -------
def parse_and_encode_pos_section(pos_text: str, default_group_mask: int) -> list[PointRecord]:
    """解析 /POS 文本并编码为点位记录列表。"""
    records: list[PointRecord] = []
    for match in POINT_RE.finditer(pos_text):
        pid = int(match.group(1))
        cmnt = match.group("cmnt") or ""
        groups = _split_groups(match.group("block"))
        gmask = 0
        for group_num in groups:
            if group_num >= 1:
                gmask |= 1 << (group_num - 1)  # 状态：按实际出现的组累计位掩码
        if gmask == 0:
            gmask = default_group_mask  # 状态：无组信息时回退默认掩码
        payload = bytearray()
        gp3_j1: float | None = None
        gp1_text = groups.get(1)
        fallback_ut = 0
        if gp1_text is not None:
            fallback_ut = _find_int(gp1_text, UT_RE, 0)
            payload += _encode_gp1(pid, gp1_text)
        gp3_text = groups.get(3)
        if gp3_text is not None:
            gp3_bytes, gp3_j1 = _encode_gp3(pid, gp3_text, fallback_ut)
            payload += gp3_bytes
        payload_bytes = bytes(payload)
        if cmnt:
            cmnt_bytes = cmnt.encode("latin1") + b"\x00"
            if len(cmnt_bytes) % 2:
                cmnt_bytes += b"\x00"  # 状态：注释块按偶数字节对齐
            cmnt_off = len(payload_bytes) + 1
        else:
            cmnt_bytes = b""
            cmnt_off = 0
        record = struct.pack(RECORD_HEAD_FMT, pid, gmask & 0xFF, cmnt_off) + payload_bytes + cmnt_bytes
        records.append(PointRecord(pid=pid, group_mask=gmask, raw_bytes=record, gp3_j1=gp3_j1))
    return records
