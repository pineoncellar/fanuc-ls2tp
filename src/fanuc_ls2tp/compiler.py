# -*- coding: utf-8 -*-
"""
@File     :   compiler.py
@Desc     :   将 FANUC .LS 程序文本离线编译为二进制 .TP 文件
@Note     :   TP 结构 = 44 字节头 + 4 个段标记段(ATTR 76 字节 / MN / POS / APPL), 整体经 LZSS 压缩; 纯标准库实现
"""
from __future__ import annotations

import os
import re
import shutil
import struct
import subprocess
import tempfile
from dataclasses import dataclass, replace
from datetime import datetime
from pathlib import Path
from typing import Iterable, Sequence

from .lzss import compress_lzss, decompress_lzss
from .mn_encoder import (
    CompileError,
    LINE_NO_RE,
    decode_encode_int,
    encode_mn_line,
    extract_referenced_points,
)
from .pos_encoder import (
    CONFIG_RE,
    GROUP_RE,
    POINT_RE,
    PointRecord,
    _find_coord,
    parse_and_encode_pos_section,
)
from .rgx import RgxProfile, load_rgx_profile

# ------- 协议常数 -------
TP_MAGIC = b"\x00\x00\x03\x00"
TP_MAGIC_HEADS = (b"\x00\x00\x01\x00", b"\x00\x00\x01\x03", b"\x00\x00\x03\x00", b"\x00\x00\x03\x03")
TP_NAME_LEN = 38
TP_TAIL = b"\xff\xff"
ATTR_SIZE = 76
ATTR_TAG = b"\x01\x00\x4c"
ATTR_OWNER_LEN = 10
ATTR_COMMENT_OFFSET = 10
ATTR_COMMENT_LEN = 16
ATTR_MARK_INDEX = 72
ATTR_MARK_VALUE = 0x01
ATTR_BASE_SIZE = 132
ATTR_MEMORY_EXTRA = 368
POS_RECORD_EXTRA = 20
SECTION_ATTR = 0x01
SECTION_MN = 0x02
SECTION_POS = 0x03
SECTION_APPL = 0x04
PROG_NAME_MAX = 8
DEFAULT_OWNER = "MNEDITOR"
DEFAULT_PROTECT = 1
CHUNK_SIZES = {0x20: 32, 0x1C: 28, 0x08: 8}
PROTECT_MAP = {"READ_WRITE": 1, "READ": 2, "READ_ONLY": 2}
TCD_KEYS = (
    "STACK_SIZE",
    "TASK_PRIORITY",
    "TIME_SLICE",
    "BUSY_LAMP_OFF",
    "ABORT_REQUEST",
    "PAUSE_REQUEST",
)
TCD_DEFAULTS = {
    "STACK_SIZE": 0,
    "TASK_PRIORITY": 50,
    "TIME_SLICE": 0,
    "BUSY_LAMP_OFF": 0,
    "ABORT_REQUEST": 0,
    "PAUSE_REQUEST": 0,
}
POINT_AXES = ("X", "Y", "Z", "W", "P", "R", "J1", "J2", "J3", "J4", "J5", "J6")
PRINTPP_CANDIDATES = (
    ("FANUC", "WinOLPC", "bin", "printtp.exe"),
)
PRINTPP_FIXED_PATHS = (
    r"D:\FANUC\WinOLPC\bin\printtp.exe",
    r"C:\FANUC\WinOLPC\bin\printtp.exe",
    r"C:\Program Files (x86)\FANUC\WinOLPC\bin\printtp.exe",
)


# ------- 正则定义 -------
SECTION_HEAD_RE = re.compile(r"^\s*/(PROG|ATTR|APPL|MN|POS|END)\b\s*(.*)$", re.IGNORECASE)
STAMP_RE = re.compile(
    r"DATE\s+(\d{2,4})-(\d{1,2})-(\d{1,2})\s+TIME\s+(\d{1,2}):(\d{1,2}):(\d{1,2})",
    re.IGNORECASE,
)
TCD_ITEM_RE = re.compile(r"(\w+)\s*=\s*(-?\d+)")
CONTROL_CODE_RE = re.compile(r"([0-9A-Fa-f]{1,8})\s+([0-9A-Fa-f]{1,8})")
SPOT_TRUE_RE = re.compile(r"SPOT\s*:\s*TRUE", re.IGNORECASE)
EQUIP_NUM_RE = re.compile(r"Equipment\s+Number\s*:\s*(\d+)", re.IGNORECASE)
PROG_NAME_RE = re.compile(r"^[A-Z0-9_\-]+$")


# ------- 数据结构 -------
@dataclass
class CompileReport:
    prog_name: str
    input_path: str | None
    output_path: str | None
    line_count: int
    point_count: int
    uncompressed_size: int
    compressed_size: int
    group_mask: int
    warnings: list[str]


# ------- LS 分段 -------
def _split_ls(ls_text: str) -> dict[str, object]:
    buckets: dict[str, list[str]] = {"PROG": [], "ATTR": [], "APPL": [], "MN": [], "POS": [], "END": []}
    prog_name = ""
    section = "NONE"
    for raw in ls_text.splitlines():
        line = raw.rstrip()
        match = SECTION_HEAD_RE.match(line)
        if match:
            section = match.group(1).upper()
            rest = match.group(2).strip()
            if section == "PROG" and rest:
                prog_name = rest.split()[0]
            continue  # 状态：切换分段, 段头行不入段内容
        if section in buckets:
            buckets[section].append(line)
    result: dict[str, object] = {"prog_name": prog_name}
    result.update(buckets)
    return result


# ------- ATTR 解析 -------
def _grab_attr(text: str, key: str) -> str:
    match = re.search(rf"^\s*{key}\s*=\s*([^;]*);", text, re.MULTILINE | re.IGNORECASE)
    return match.group(1).strip() if match else ""


def _mask_from_group_str(value: str) -> int:
    tokens = [tok.strip() for tok in value.split(",") if tok.strip()]
    mask = 0
    for idx, token in enumerate(tokens):
        if token == "1":
            mask |= 1 << idx  # 状态：第 idx 个槽位对应 GP(idx+1)
    return mask


def _dos_stamp(moment: datetime) -> tuple[int, int]:
    date_word = (((max(1980, moment.year) - 1980) & 0x7F) << 9) | ((moment.month & 0x0F) << 5) | (moment.day & 0x1F)
    time_word = ((moment.hour & 0x1F) << 11) | ((moment.minute & 0x3F) << 5) | ((moment.second // 2) & 0x1F)
    return date_word & 0xFFFF, time_word & 0xFFFF  # 状态：按 date 在前 time 在后返回


def _parse_stamp(value: str) -> tuple[int, int] | None:
    match = STAMP_RE.search(value)
    if not match:
        return None
    year = int(match.group(1))
    if year < 100:
        year += 2000 if year < 80 else 1900  # 状态：2 位年份低于 80 视为 20xx
    try:
        moment = datetime(year, int(match.group(2)), int(match.group(3)), int(match.group(4)), int(match.group(5)), int(match.group(6)))
    except ValueError:
        return None
    return _dos_stamp(moment)


def _parse_attr(attr_lines: Sequence[str]) -> dict[str, object]:
    text = "\n".join(attr_lines)
    owner = _grab_attr(text, "OWNER").strip().strip('"') or DEFAULT_OWNER
    comment = _grab_attr(text, "COMMENT").strip().strip('"')
    version_text = _grab_attr(text, "VERSION")
    version = int(version_text) if version_text.isdigit() else 0
    prog_size_text = _grab_attr(text, "PROG_SIZE")
    prog_size = int(prog_size_text) if prog_size_text.isdigit() else 0
    memory_text = _grab_attr(text, "MEMORY_SIZE")
    memory_size = int(memory_text) if memory_text.isdigit() else 0
    protect = PROTECT_MAP.get(_grab_attr(text, "PROTECT").upper(), DEFAULT_PROTECT)
    code_text = _grab_attr(text, "CONTROL_CODE")
    code_match = CONTROL_CODE_RE.search(code_text)
    if code_match:
        control_code = struct.pack(
            ">II",
            int(code_match.group(1), 16) & 0xFFFFFFFF,
            int(code_match.group(2), 16) & 0xFFFFFFFF,
        )  # 状态：两个 32 位十六进制依次写入 [68:76]
    else:
        control_code = bytes(8)
    group_text = _grab_attr(text, "DEFAULT_GROUP")
    group_mask = _mask_from_group_str(group_text) if group_text else 0
    file_name = _grab_attr(text, "FILE_NAME").strip().strip('"')
    tcd_values: dict[str, int] = dict(TCD_DEFAULTS)
    tcd_block = re.search(r"TCD\s*:(.*?);", text, re.DOTALL | re.IGNORECASE)
    if tcd_block:
        for key, value in TCD_ITEM_RE.findall(tcd_block.group(1)):
            if key.upper() in tcd_values:
                tcd_values[key.upper()] = int(value)
    tcd = [tcd_values.get(key, 0) for key in TCD_KEYS]
    now_stamp = _dos_stamp(datetime.now())
    return {
        "owner": owner,
        "comment": comment,
        "version": version,
        "prog_size": prog_size,
        "memory_size": memory_size,
        "protect": protect,
        "control_code": control_code,
        "group_mask": group_mask,
        "file_name": file_name,
        "tcd": tcd,
        "create_dos": _parse_stamp(_grab_attr(text, "CREATE")) or now_stamp,
        "modify_dos": _parse_stamp(_grab_attr(text, "MODIFIED")) or now_stamp,
    }


def _build_attr_section(
    meta: dict[str, object],
    prog_size: int,
    line_count: int,
    group_mask: int,
) -> bytes:
    sec = bytearray(ATTR_SIZE)
    owner = str(meta["owner"] or DEFAULT_OWNER).encode("ascii", errors="replace")[:ATTR_OWNER_LEN]
    sec[0:len(owner)] = owner  # 状态：OWNER 定长 10 字节零填充
    comment_bytes = str(meta["comment"]).encode("latin1", errors="replace")[:ATTR_COMMENT_LEN]
    sec[ATTR_COMMENT_OFFSET:ATTR_COMMENT_OFFSET + len(comment_bytes)] = comment_bytes
    struct.pack_into(">I", sec, 28, prog_size & 0xFFFFFFFF)
    create_date, create_time = meta["create_dos"]  # type: ignore[misc]
    modify_date, modify_time = meta["modify_dos"]  # type: ignore[misc]
    struct.pack_into(">HH", sec, 32, create_date, create_time)  # 状态：DOS 时间戳 date 在前 time 在后
    struct.pack_into(">HH", sec, 36, modify_date, modify_time)
    struct.pack_into(">H", sec, 40, int(meta["version"]) & 0xFFFF)
    struct.pack_into(">H", sec, 46, line_count & 0xFFFF)
    memory_size = int(meta["memory_size"]) or (prog_size + ATTR_MEMORY_EXTRA)
    struct.pack_into(">I", sec, 48, memory_size & 0xFFFFFFFF)
    struct.pack_into(">H", sec, 52, int(meta["protect"]) & 0xFFFF)
    for idx, value in enumerate(list(meta["tcd"])[:6]):  # type: ignore[arg-type]
        struct.pack_into(">H", sec, 54 + idx * 2, int(value) & 0xFFFF)
    sec[67] = group_mask & 0xFF  # 状态：DEFAULT_GROUP 位掩码单字节
    control_code = meta["control_code"]
    if isinstance(control_code, (bytes, bytearray)) and len(control_code) == 8:
        sec[68:76] = control_code
    if not any(sec[68:76]):
        sec[ATTR_MARK_INDEX] = ATTR_MARK_VALUE  # 状态：CONTROL_CODE 全 0 时保留位 72 置 0x01
    return bytes(sec)


# ------- APPL 组装 -------
def _parse_appl_text(appl_text: str) -> dict[str, object]:
    spot_true = bool(SPOT_TRUE_RE.search(appl_text))
    equip_match = EQUIP_NUM_RE.search(appl_text)
    equip_num = int(equip_match.group(1)) if equip_match else 1
    return {"has_spot": "SPOT" in appl_text.upper(), "spot_true": spot_true, "equip_num": equip_num}


def _build_appl_section(
    appl_info: dict[str, object],
    profile: RgxProfile | None,
    group_mask: int,
    file_name: str,
) -> bytes:
    has_spot = bool(appl_info["has_spot"])
    spot_true = bool(appl_info["spot_true"])
    equip_num = int(appl_info["equip_num"])
    body = bytearray()
    need_spot = has_spot or (profile is not None and profile.has_spot_tool and group_mask != 0)
    if need_spot:
        body += bytes.fromhex("00 02 00 00 08") + b"SPOT" + bytes([equip_num & 0xFF, 0, 0, 0])
        body += bytes.fromhex("00 01 00 00 0c") + b"MUAP" + bytes([0, 0, 0, 2 if spot_true else 0, 0, 0, 0, 0])
    if file_name:
        fn_b = file_name.encode("ascii", errors="replace") + b"\x00"
        if len(fn_b) % 2 == 1:
            fn_b += b"\x00"  # 状态：LANG 载荷偶数字节对齐
        body += struct.pack(">HHB", 0, 0, 4 + len(fn_b)) + b"LANG" + fn_b
    return bytes([SECTION_APPL]) + bytes(body) + TP_TAIL


# ------- TP 组装 -------
def _build_header(prog_name: str) -> bytes:
    name_bytes = prog_name.upper().encode("ascii", errors="replace")[:TP_NAME_LEN].ljust(TP_NAME_LEN, b"\x00")
    return TP_MAGIC + name_bytes + TP_TAIL


# ------- MN 解码 -------
def _decode_mn_one(data: bytes, pos: int) -> tuple[str, int]:
    total = len(data)
    if pos >= total:
        raise ValueError("MN 字节流越界")
    op = data[pos]
    if op == 0xFF:
        return "", pos + 1  # 状态：空行记录
    if op == 0x1E:
        end = data.find(b"\x00", pos + 1)
        if end < 0:
            raise ValueError("注释记录缺少结束符")
        return "!" + data[pos + 1:end].decode("latin1"), end + 1
    if op == 0x48:
        inner, next_pos = _decode_mn_one(data, pos + 1)
        return "//" + inner, next_pos
    if op == 0xFE:
        if pos + 10 > total:
            raise ValueError("运动记录被截断")
        _, mtype, ptype, pid, spd, unit, term_hi, term_lo = struct.unpack_from(">BBBHHBBB", data, pos)
        pos += 10
        kind = {0x01: "J", 0x02: "L"}.get(mtype, "J")
        point = {0x00: "P", 0x01: "PR"}.get(ptype, "P")
        unit_text = {0: "%", 1: "mm/sec", 2: "cm/min", 5: "sec", 6: "msec"}.get(unit, "%")
        speed_val = spd / 10 if unit == 5 else spd
        speed_text = f"{_fmt_number(speed_val)}{unit_text}"
        term_text = "FINE" if term_hi == 0 else f"CNT{term_lo}"
        text = f"{kind} {point}[{pid}] {speed_text} {term_text}"
        while pos < total and data[pos] in (0xD3, 0xC8):
            if data[pos] == 0xD3:
                acc = struct.unpack_from(">H", data, pos + 1)[0]
                text += f" ACC{acc}"
                pos += 3
            else:
                text += " WJNT"
                pos += 1
        return text, pos
    if op == 0x81:
        if pos + 2 > total or data[pos + 1] != 0x82:
            raise ValueError("CALL 记录头非法")
        end = data.find(b"\x00", pos + 2)
        if end < 0:
            raise ValueError("CALL 名称缺少结束符")
        name = data[pos + 2:end].decode("ascii", errors="replace")
        pos = end + 1
        if pos < total and data[pos] == 0x3D:
            count = data[pos + 1]
            pos += 2
            args: list[str] = []
            for _ in range(count):
                if pos < total and data[pos] == 0x3E:
                    arg_id = struct.unpack_from(">H", data, pos + 2)[0]
                    args.append(f"AR[{arg_id}]")
                    pos += 4
                else:
                    arg_val, pos = decode_encode_int(data, pos)
                    args.append(str(arg_val))
            if pos >= total or data[pos] != 0x40:
                raise ValueError("CALL 参数缺少结束标记")
            pos += 1
            return f"CALL {name}({', '.join(args)})", pos
        return f"CALL {name}", pos
    if op == 0x0F or op == 0x10:
        _, _, idx, _, sub, value = struct.unpack_from(">BBHBBB", data, pos)
        pos += 7
        prefix = "DO" if op == 0x0F else "RO"
        if op == 0x0F and sub == 0x33:
            return f"{prefix}[{idx}]=PULSE,{_fmt_number(value / 10)}sec", pos
        return f"{prefix}[{idx}]={'ON' if value else 'OFF'}", pos
    if op == 0x17:
        idx = struct.unpack_from(">H", data, pos + 2)[0]
        value, pos = decode_encode_int(data, pos + 5)
        return f"GO[{idx}]={value}", pos
    if op == 0x7C:
        _, kind, _, idx, _, _, value = struct.unpack_from(">BBBHBBB", data, pos)
        pos += 8
        prefix = "DI" if kind == 0x0A else "RI"
        return f"WAIT {prefix}[{idx}]={'ON' if value else 'OFF'}", pos
    if op == 0x7B:
        centi = struct.unpack_from(">H", data, pos + 2)[0]
        return f"WAIT {_fmt_number(centi / 100)}(sec)", pos + 4
    if op == 0x20 or op == 0x22:
        value, pos = decode_encode_int(data, pos + 2)
        key = "UFRAME_NUM" if op == 0x20 else "UTOOL_NUM"
        return f"{key}={value}", pos
    if op == 0x80:
        num = struct.unpack_from(">H", data, pos + 2)[0]
        end = data.find(b"\x00", pos + 4)
        if end < 0:
            raise ValueError("LBL 记录缺少结束符")
        cmnt = data[pos + 4:end].decode("latin1")
        text = f"LBL[{num}:{cmnt}]" if cmnt else f"LBL[{num}]"
        return text, end + 1
    if op == 0x7E:
        num = struct.unpack_from(">H", data, pos + 3)[0]
        return f"JMP LBL[{num}]", pos + 5
    if op == 0x03:
        lhs = struct.unpack_from(">H", data, pos + 2)[0]
        pos += 5
        if pos < total and data[pos] == 0x01:
            value, pos = decode_encode_int(data, pos)
            return f"R[{lhs}]={value}", pos
        if pos < total and data[pos] == 0x03:
            src = struct.unpack_from(">H", data, pos + 2)[0]
            pos += 4
            if pos < total and data[pos] in (0x65, 0x66):
                op_code = "+" if data[pos] == 0x65 else "-"
                value, pos = decode_encode_int(data, pos + 1)
                return f"R[{lhs}]=R[{src}]{op_code}{value}", pos
            return f"R[{lhs}]=R[{src}]", pos
        raise ValueError("R 赋值记录非法")
    if op == 0x78:
        cond, pos = _decode_cond(data, pos + 1)
        action, pos = _decode_mn_one(data, pos)
        return f"IF {cond},{action}", pos
    raise ValueError(f"未知的 MN 操作码: 0x{op:02X}")


def _fmt_number(value: float) -> str:
    if float(value).is_integer():
        return str(int(value))
    return f"{value:g}"


def _decode_cond(data: bytes, pos: int) -> tuple[str, int]:
    op = data[pos]
    if op == 0x16:
        idx = struct.unpack_from(">H", data, pos + 2)[0]
        value, pos = decode_encode_int(data, pos + 5)
        return f"GI[{idx}]={value}", pos
    if op in (0x0A, 0x0B):
        idx = struct.unpack_from(">H", data, pos + 2)[0]
        bit = data[pos + 6]
        prefix = "DI" if op == 0x0A else "RI"
        return f"{prefix}[{idx}]={'ON' if bit else 'OFF'}", pos + 7
    if op == 0x03:
        idx = struct.unpack_from(">H", data, pos + 2)[0]
        value, pos = decode_encode_int(data, pos + 5)
        return f"R[{idx}]={value}", pos
    raise ValueError(f"未知的 IF 条件操作码: 0x{op:02X}")


def _decode_mn_stream(data: bytes) -> list[str]:
    lines: list[str] = []
    pos = 0
    total = len(data)
    while pos < total:
        line, pos = _decode_mn_one(data, pos)
        lines.append(line)
    return lines


# ------- POS 解码 -------
def _iter_pos_chunks(payload: bytes) -> list[tuple[int, bytes]]:
    chunks: list[tuple[int, bytes]] = []
    pos = 0
    while pos < len(payload):
        size = CHUNK_SIZES.get(payload[pos])
        if size is None:
            raise ValueError(f"未知的 POS 块类型: 0x{payload[pos]:02X}")
        chunks.append((pos, payload[pos:pos + size]))
        pos += size
    return chunks


def _scan_payload_end(data: bytes, start: int) -> int:
    pos = start
    while pos < len(data):
        size = CHUNK_SIZES.get(data[pos])
        if size is None:
            break  # 状态：遇到下一条记录头或未知块, 结束当前载荷
        pos += size
    return pos


def _parse_pos_records(data: bytes) -> list[PointRecord]:
    records: list[PointRecord] = []
    pos = 0
    total = len(data)
    while pos + 4 <= total:
        pid, gmask, cmnt_off = struct.unpack_from(">HBB", data, pos)
        payload_start = pos + 4
        if cmnt_off:
            payload_end = payload_start + cmnt_off - 1
        else:
            payload_end = _scan_payload_end(data, payload_start)
        if payload_end > total:
            raise ValueError(f"P[{pid}] 载荷越界")
        payload = data[payload_start:payload_end]
        end = payload_end
        if cmnt_off:
            zero = data.find(b"\x00", payload_end)
            if zero < 0:
                raise ValueError(f"P[{pid}] 注释缺少结束符")
            block = (zero - payload_end) + 1
            if block % 2:
                block += 1
            end = payload_end + block
        gp3_j1: float | None = None
        for _, chunk in _iter_pos_chunks(payload):
            if chunk[0] == 0x08 and len(chunk) >= 8:
                gp3_j1 = struct.unpack_from(">f", chunk, 4)[0]
        records.append(PointRecord(pid=pid, group_mask=gmask, raw_bytes=data[pos:end], gp3_j1=gp3_j1))
        pos = end
    return records


def _read_lp_list(raw: bytes, offset: int, label: str) -> tuple[list[bytes], int]:
    """循环读 >H 长度前缀记录, 遇到 0xFFFF 结束标记为止。"""
    items: list[bytes] = []
    while True:
        if offset + 2 > len(raw):
            raise ValueError(f"{label} 段缺少 FF FF 结束标记")
        size = struct.unpack_from(">H", raw, offset)[0]
        offset += 2
        if size == 0xFFFF:
            break  # 状态：FF FF 标记当前段结束
        if offset + size > len(raw):
            raise ValueError(f"{label} 段记录越界")
        items.append(raw[offset:offset + size])
        offset += size
    return items, offset


def parse_tp_sections(tp_bytes: bytes) -> dict[str, object]:
    """解压 .TP 并按段标记拆解为程序名、ATTR、MN、POS、APPL 各部分。"""
    raw = decompress_lzss(tp_bytes)
    if len(raw) < 4 or raw[:4] not in TP_MAGIC_HEADS:
        raise ValueError("非法的 TP 头部魔数")
    name_end = raw.find(TP_TAIL, 4)
    if name_end < 0:
        raise ValueError("TP 头部缺少 FF FF 结束标记")
    prog_name = raw[4:name_end].split(b"\x00", 1)[0].decode("ascii", errors="replace")
    offset = name_end + len(TP_TAIL)
    if offset >= len(raw) or raw[offset] != SECTION_ATTR:
        raise ValueError("TP 缺少 ATTR 段标记")
    offset += 1
    if offset + 2 > len(raw):
        raise ValueError("ATTR 段长度字段不完整")
    attr_size = struct.unpack_from(">H", raw, offset)[0]
    offset += 2
    if offset + attr_size + len(TP_TAIL) > len(raw):
        raise ValueError("ATTR 段长度越界")
    attr_bytes = raw[offset:offset + attr_size]
    offset += attr_size
    if raw[offset:offset + len(TP_TAIL)] != TP_TAIL:
        raise ValueError("ATTR 段缺少 FF FF 结束标记")
    offset += len(TP_TAIL)
    if offset >= len(raw) or raw[offset] != SECTION_MN:
        raise ValueError("TP 缺少 MN 段标记")
    mn_raw_lines, offset = _read_lp_list(raw, offset + 1, "MN")
    if offset >= len(raw) or raw[offset] != SECTION_POS:
        raise ValueError("TP 缺少 POS 段标记")
    pos_raw_records, offset = _read_lp_list(raw, offset + 1, "POS")
    if offset >= len(raw) or raw[offset] != SECTION_APPL:
        raise ValueError("TP 缺少 APPL 段标记")
    appl_end = len(raw)
    if raw[appl_end - len(TP_TAIL):appl_end] == TP_TAIL:
        appl_end -= len(TP_TAIL)  # 状态：APPL 段由 FF FF 收尾
    appl_bytes = raw[offset + 1:appl_end]
    mn_lines: list[str] = []
    for raw_line in mn_raw_lines:
        mn_lines.append(_decode_mn_one(raw_line, 0)[0] if raw_line else "")
    return {
        "prog_name": prog_name,
        "attr_bytes": attr_bytes,
        "mn_raw_lines": mn_raw_lines,
        "mn_lines": mn_lines,
        "pos_records": _parse_pos_records(b"".join(pos_raw_records)),
        "appl_bytes": appl_bytes,
    }


# ------- 预检 -------
def _check_prog_name(prog_name: str, strict: bool, warnings: list[str]) -> None:
    if len(prog_name) > PROG_NAME_MAX:
        message = f"程序名 {prog_name} 超过 {PROG_NAME_MAX} 个字符"
        if strict:
            raise CompileError(message)
        warnings.append(message)  # 状态：非严格模式仅记录告警
    if not PROG_NAME_RE.match(prog_name):
        message = f"程序名 {prog_name} 含非法字符, 仅允许大写字母/数字/下划线/连字符"
        if strict:
            raise CompileError(message)
        warnings.append(message)


# ------- 编译入口 -------
def compile_ls_to_tp(
    ls_text: str,
    profile: RgxProfile | None = None,
    *,
    strict: bool = False,
) -> tuple[bytes, CompileReport]:
    """将 .LS 文本编译为 .TP 字节流并返回编译报告。"""
    parts = _split_ls(ls_text)
    prog_name = str(parts["prog_name"]).strip()
    if not prog_name:
        raise CompileError("缺少 /PROG 程序名")
    warnings: list[str] = []
    _check_prog_name(prog_name, strict, warnings)
    attr_meta = _parse_attr(parts["ATTR"])  # type: ignore[arg-type]
    mn_lines = [line for line in parts["MN"] if LINE_NO_RE.match(line)]  # type: ignore[union-attr]
    pos_text = "\n".join(parts["POS"])  # type: ignore[arg-type]
    file_group_mask = int(attr_meta["group_mask"])
    fallback_mask = profile.default_group_mask if profile is not None else (file_group_mask or 0x01)
    records = parse_and_encode_pos_section(pos_text, fallback_mask)
    group_mask = file_group_mask or (profile.default_group_mask if profile is not None else 0) or 0
    if group_mask == 0:
        for record in records:
            group_mask |= record.group_mask  # 状态：ATTR 未声明时由点位组掩码合成
    if group_mask == 0:
        group_mask = 0x01
    # ------- 点位与参数预检 -------
    referenced = extract_referenced_points(mn_lines)
    available = {record.pid for record in records}
    missing = sorted(referenced - available)
    if missing:
        raise CompileError(f"程序 {prog_name} 的运动语句引用了 /POS 中不存在的点位: {missing}")
    if profile is not None and file_group_mask and file_group_mask != profile.default_group_mask:
        warnings.append(
            f"/ATTR DEFAULT_GROUP 掩码 0x{file_group_mask:02X} 与 rgx 配置 0x{profile.default_group_mask:02X} 不一致"
        )
    limits = profile.gp3_limits if profile is not None else None
    if limits is not None:
        lower, upper = limits
        for record in records:
            if record.gp3_j1 is None:
                continue
            if record.gp3_j1 < lower or record.gp3_j1 > upper:
                message = f"点位 P[{record.pid}] 的 GP3 J1={record.gp3_j1} 超出允许范围 {lower}~{upper}"
                if strict:
                    raise CompileError(message)
                warnings.append(message)
    # ------- 分段编码 -------
    mn_raw_lines = [encode_mn_line(line, idx + 1) for idx, line in enumerate(mn_lines)]
    mn_body = b"".join(struct.pack(">H", len(raw)) + raw for raw in mn_raw_lines)
    mn_section = bytes([SECTION_MN]) + mn_body + TP_TAIL
    pos_body = b"".join(struct.pack(">H", len(record.raw_bytes)) + record.raw_bytes for record in records)
    pos_section = bytes([SECTION_POS]) + pos_body + TP_TAIL
    appl_info = _parse_appl_text("\n".join(parts["APPL"]))  # type: ignore[arg-type]
    appl_section = _build_appl_section(appl_info, profile, group_mask, str(attr_meta["file_name"]))
    prog_size = int(attr_meta["prog_size"]) or (
        ATTR_BASE_SIZE + len(mn_section) + len(pos_section) + len(appl_section) + len(records) * POS_RECORD_EXTRA
    )  # 状态：/ATTR 未声明 PROG_SIZE 时按各段长度推算
    attr_bytes = _build_attr_section(attr_meta, prog_size, len(mn_raw_lines), group_mask)
    attr_section = ATTR_TAG + attr_bytes + TP_TAIL
    raw_tp = _build_header(prog_name) + attr_section + mn_section + pos_section + appl_section
    tp_bytes = compress_lzss(raw_tp)
    report = CompileReport(
        prog_name=prog_name,
        input_path=None,
        output_path=None,
        line_count=len(mn_raw_lines),
        point_count=len(records),
        uncompressed_size=len(raw_tp),
        compressed_size=len(tp_bytes),
        group_mask=group_mask,
        warnings=warnings,
    )
    return tp_bytes, report


def compile_ls_file(
    ls_path: str | Path,
    output_path: str | Path | None = None,
    *,
    profile: RgxProfile | None = None,
    rgx_path: str | Path | None = None,
    strict: bool = False,
) -> CompileReport:
    """编译单个 .LS 文件到 .TP 文件。"""
    source = Path(ls_path)
    ls_text = source.read_text(encoding="utf-8", errors="replace")
    if profile is None and rgx_path is not None:
        profile = load_rgx_profile(rgx_path)
    tp_bytes, report = compile_ls_to_tp(ls_text, profile, strict=strict)
    if output_path is None:
        target = source.with_suffix(".tp")
    else:
        target = Path(output_path)
        if target.is_dir() or not target.suffix:
            target = target / f"{report.prog_name}.TP"  # 状态：输出为目录时以程序名命名
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_bytes(tp_bytes)
    return replace(report, input_path=str(source), output_path=str(target))


def compile_batch(
    inputs: Iterable[str | Path],
    output_dir: str | Path | None = None,
    *,
    profile: RgxProfile | None = None,
    rgx_path: str | Path | None = None,
    strict: bool = False,
) -> list[CompileReport]:
    """批量编译多个 .LS 文件。"""
    if profile is None and rgx_path is not None:
        profile = load_rgx_profile(rgx_path)
    reports: list[CompileReport] = []
    for item in inputs:
        target = Path(output_dir) if output_dir is not None else None
        reports.append(compile_ls_file(item, target, profile=profile, strict=strict))
    return reports


# ------- printtp 校验 -------
def _find_printtp(printtp_exe: str | Path | None) -> Path:
    if printtp_exe is not None:
        candidate = Path(printtp_exe)
        if candidate.is_file():
            return candidate
        raise FileNotFoundError(f"指定的 printtp 可执行文件不存在: {candidate}")
    for env_key in ("PRINTTP", "PRINTTP_EXE"):
        env_value = os.environ.get(env_key)
        if env_value and Path(env_value).is_file():
            return Path(env_value)
    which = shutil.which("printtp") or shutil.which("printtp.exe")
    if which:
        return Path(which)
    candidates = [Path(text) for text in PRINTPP_FIXED_PATHS]
    bases = [
        os.environ.get("ProgramFiles(x86)"),
        os.environ.get("ProgramFiles"),
        "C:/Program Files (x86)",
        "C:/Program Files",
    ]
    for base in bases:
        if not base:
            continue
        for parts in PRINTPP_CANDIDATES:
            candidates.append(Path(base).joinpath(*parts))
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    raise FileNotFoundError("未找到本机 WinOLPC printtp.exe, 请安装 WinOLPC 或通过 printtp_exe 参数指定路径")


def _normalize_mn_lines(lines: Sequence[str]) -> list[str]:
    result: list[str] = []
    for raw in lines:
        text = raw.strip()
        if not text:
            continue
        text = LINE_NO_RE.sub("", text, count=1).strip()
        if text.endswith(";"):
            text = text[:-1].strip()
        result.append(" ".join(text.split()))
    return result


def _split_point_groups(block: str) -> dict[int, str]:
    markers = list(GROUP_RE.finditer(block))
    if not markers:
        return {1: block}  # 状态：无 GPx 标记时默认按 GP1 处理
    groups: dict[int, str] = {}
    for idx, marker in enumerate(markers):
        start = marker.end()
        end = markers[idx + 1].start() if idx + 1 < len(markers) else len(block)
        groups[int(marker.group("num"))] = block[start:end]
    return groups


def _extract_text_points(text: str) -> dict[int, dict[str, float]]:
    points: dict[int, dict[str, float]] = {}
    for match in POINT_RE.finditer(text):
        pid = int(match.group(1))
        values: dict[str, float] = {}
        for group_num, segment in _split_point_groups(match.group("block")).items():
            for axis in POINT_AXES:
                value = _find_coord(segment, axis)
                if value is not None:
                    values[f"GP{group_num}.{axis}"] = value  # 状态：按组归集坐标以同时比对 GP1 与 GP3
        points[pid] = values
    return points


def _extract_text_configs(text: str) -> dict[int, str]:
    configs: dict[int, str] = {}
    for match in POINT_RE.finditer(text):
        pid = int(match.group(1))
        cfg = CONFIG_RE.search(match.group("block"))
        configs[pid] = " ".join((cfg.group(1) if cfg else "").split()).upper()
    return configs


def verify_with_printtp(
    tp_path: str | Path,
    source_ls_text: str | None = None,
    *,
    printtp_exe: str | Path | None = None,
    robot_ini: str | Path | None = None,
) -> dict[str, object]:
    """调用本机 WinOLPC printtp.exe 反编译 .TP 并比对坐标、/MN 与 /CONFIG。"""
    exe = _find_printtp(printtp_exe)
    tp = Path(tp_path)
    if not tp.is_file():
        raise FileNotFoundError(f"待校验的 TP 文件不存在: {tp}")
    with tempfile.TemporaryDirectory(prefix="ls2tp_verify_") as tmp:
        work = Path(tmp)
        local_tp = work / tp.name
        shutil.copy2(tp, local_tp)
        cmd = [str(exe), local_tp.name]
        if robot_ini is not None and Path(robot_ini).is_file():
            shutil.copy2(Path(robot_ini), work / "robot.ini")
            cmd += ["/config", r".\robot.ini"]  # 状态：将 robot.ini 拷入临时目录并显式指定
        proc = subprocess.run(
            cmd,
            cwd=str(work),
            capture_output=True,
            timeout=120,
        )
        decompiled = proc.stdout.decode("gbk", errors="replace")  # 状态：printtp 输出按 GBK 解码
        produced = sorted(work.glob("*.LS")) + sorted(work.glob("*.ls"))
        if produced:
            decompiled = produced[0].read_text(encoding="latin1", errors="replace")  # 状态：优先读取落盘反编译文件
    out_points = _extract_text_points(decompiled)
    out_configs = _extract_text_configs(decompiled)
    result: dict[str, object] = {
        "ok": proc.returncode == 0,
        "returncode": proc.returncode,
        "printtp": str(exe),
        "tp": str(tp),
        "max_diff": None,
        "mn_match": None,
        "config_match": None,
        "missing_points": [],
        "extra_points": [],
    }
    if source_ls_text is None:
        return result
    src_points = _extract_text_points(source_ls_text)
    src_configs = _extract_text_configs(source_ls_text)
    missing = sorted(set(src_points) - set(out_points))
    extra = sorted(set(out_points) - set(src_points))
    diffs: list[float] = []
    for pid in sorted(set(src_points) & set(out_points)):
        for key in sorted(set(src_points[pid]) & set(out_points[pid])):
            diffs.append(abs(src_points[pid][key] - out_points[pid][key]))
    max_diff = max(diffs) if diffs else 0.0
    src_mn = _normalize_mn_lines(_split_ls(source_ls_text)["MN"])  # type: ignore[arg-type]
    out_mn = _normalize_mn_lines(_split_ls(decompiled)["MN"])  # type: ignore[arg-type]
    config_keys = set(src_configs) | set(out_configs)
    config_match = all(src_configs.get(pid, "") == out_configs.get(pid, "") for pid in config_keys)
    mn_match = src_mn == out_mn
    result.update(
        {
            "ok": proc.returncode == 0 and not missing and not extra and max_diff < 1e-3 and mn_match and config_match,
            "max_diff": max_diff,
            "mn_match": mn_match,
            "config_match": config_match,
            "missing_points": missing,
            "extra_points": extra,
        }
    )
    return result
