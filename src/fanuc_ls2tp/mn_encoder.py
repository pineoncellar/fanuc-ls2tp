# -*- coding: utf-8 -*-
"""
@File     :   mn_encoder.py
@Desc     :   将 FANUC .LS 的 /MN 语句编码为 .TP 的 MN 字节码
@Note     :   运动指令 10 字节基座 0xFE 开头, 修饰符 0xD3/0xC8 追加; 整数常量 0x01 0x01/0x02 编码; 纯标准库实现
"""
from __future__ import annotations

import re
import struct
from typing import Sequence

# ------- 协议常数 -------
MN_EMPTY = b"\xff"
MN_MASK = b"\x48"
MN_COMMENT = b"\x1e"
MN_MOTION = 0xFE
MN_MOTION_FMT = ">BBBHHBBB"
MOTION_TYPE = {"J": 0x01, "L": 0x02}
POINT_TYPE = {"P": 0x00, "PR": 0x01}
SPEED_UNIT = {"%": 0, "mm/sec": 1, "cm/min": 2, "sec": 5, "msec": 6}
TERM_FINE = (0x00, 0x00)
TERM_CNT_HI = 0x80
ACC_CODE = b"\xd3"
WJNT_CODE = b"\xc8"
CALL_HEAD = b"\x81\x82"
CALL_ARGS_OPEN = b"\x3d"
CALL_ARGS_CLOSE = b"\x40"
AR_CODE = b"\x3e\x02"
IF_CODE = b"\x78"
INT_SMALL = 0x01
INT_LARGE = 0x02

# ------- 正则定义 -------
LINE_NO_RE = re.compile(r"^\s*\d+\s*:")
MOTION_RE = re.compile(
    r"^(?P<kind>[JL])\s+(?P<ptype>P|PR)\s*\[\s*(?P<pid>\d+)\s*(?::\s*(?P<pcmnt>[^\]]*))?\]\s+"
    r"(?P<val>\d+(?:\.\d+)?)\s*(?P<unit>mm/sec|cm/min|msec|sec|%)\s+"
    r"(?P<term>FINE|CNT\s*\d+)(?P<rest>.*)$",
    re.IGNORECASE,
)
CALL_RE = re.compile(r"^CALL\s+(?P<name>[A-Za-z0-9_\-]+)\s*(?:\((?P<args>.*)\))?$", re.IGNORECASE)
AR_RE = re.compile(r"^AR\s*\[\s*(\d+)\s*\]$", re.IGNORECASE)
DO_RE = re.compile(r"^DO\s*\[\s*(?P<idx>[^\]]*)\s*\]\s*=\s*(?P<rhs>.+)$", re.IGNORECASE)
RO_RE = re.compile(r"^RO\s*\[\s*(?P<idx>[^\]]*)\s*\]\s*=\s*(?P<rhs>ON|OFF)$", re.IGNORECASE)
GO_RE = re.compile(r"^GO\s*\[\s*(?P<idx>[^\]]*)\s*\]\s*=\s*(?P<val>-?\d+)$", re.IGNORECASE)
PULSE_RE = re.compile(r"^PULSE\s*,\s*(?P<sec>\d+(?:\.\d+)?)\s*sec$", re.IGNORECASE)
WAIT_DI_RE = re.compile(r"^WAIT\s+DI\s*\[\s*(?P<idx>[^\]]*)\s*\]\s*=\s*(?P<state>ON|OFF)$", re.IGNORECASE)
WAIT_RI_RE = re.compile(r"^WAIT\s+RI\s*\[\s*(?P<idx>[^\]]*)\s*\]\s*=\s*(?P<state>ON|OFF)$", re.IGNORECASE)
WAIT_TIME_RE = re.compile(r"^WAIT\s+(?P<sec>\d+(?:\.\d+)?)\s*\(?\s*sec\s*\)?$", re.IGNORECASE)
UFRAME_RE = re.compile(r"^UFRAME_NUM\s*=\s*(?P<val>-?\d+)$", re.IGNORECASE)
UTOOL_RE = re.compile(r"^UTOOL_NUM\s*=\s*(?P<val>-?\d+)$", re.IGNORECASE)
LBL_RE = re.compile(r"^LBL\s*\[\s*(?P<num>\d+)\s*(?::\s*(?P<cmnt>[^\]]*))?\]$", re.IGNORECASE)
JMP_RE = re.compile(r"^JMP\s+LBL\s*\[\s*(?P<num>\d+)\s*\]$", re.IGNORECASE)
R_ASSIGN_RE = re.compile(r"^R\s*\[\s*(?P<idx>\d+)\s*\]\s*=\s*(?P<rhs>.+)$", re.IGNORECASE)
R_RHS_RE = re.compile(r"^R\s*\[\s*(?P<idx>\d+)\s*\]\s*(?:(?P<op>[+-])\s*(?P<val>-?\d+))?$", re.IGNORECASE)
IF_RE = re.compile(r"^IF\s+(?P<cond>.+?)\s*,\s*(?P<action>.+)$", re.IGNORECASE)
COND_GI_RE = re.compile(r"^GI\s*\[\s*(?P<idx>\d+)\s*\]\s*=\s*(?P<val>-?\d+)$", re.IGNORECASE)
COND_DI_RE = re.compile(r"^DI\s*\[\s*(?P<idx>[^\]]*)\s*\]\s*=\s*(?P<state>ON|OFF)$", re.IGNORECASE)
COND_RI_RE = re.compile(r"^RI\s*\[\s*(?P<idx>[^\]]*)\s*\]\s*=\s*(?P<state>ON|OFF)$", re.IGNORECASE)
COND_R_RE = re.compile(r"^R\s*\[\s*(?P<idx>\d+)\s*\]\s*=\s*(?P<val>-?\d+)$", re.IGNORECASE)
SIGNAL_POINT_RE = re.compile(r"(?<![A-Za-z])P\s*\[\s*(\d+)", re.IGNORECASE)
MOTION_HEAD_RE = re.compile(r"^[JLC]\s+", re.IGNORECASE)


# ------- 异常 -------
class CompileError(ValueError):
    """编译期错误, 携带出错行号。"""

    def __init__(self, message: str, line_no: int | None = None) -> None:
        self.line_no = line_no
        self.message = message
        prefix = f"第 {line_no} 行: " if line_no is not None else ""
        super().__init__(prefix + message)


# ------- 基础编码 -------
def encode_int(val: int) -> bytes:
    """编码整数常量: 0..255 用 01 01 <u8>, 其余用 01 02 <i32>。"""
    if 0 <= val <= 255:
        return bytes([INT_SMALL, INT_SMALL, val])  # 状态：小整数走单字节
    return bytes([INT_SMALL, INT_LARGE]) + struct.pack(">i", val)


def decode_encode_int(data: bytes, pos: int) -> tuple[int, int]:
    """解析 encode_int 写入的整数常量, 返回 (值, 新偏移)。"""
    if pos + 3 > len(data) or data[pos] != INT_SMALL:
        raise ValueError("非法整数常量编码")
    kind = data[pos + 1]
    if kind == INT_SMALL:
        return data[pos + 2], pos + 3
    if kind == INT_LARGE:
        if pos + 6 > len(data):
            raise ValueError("整数常量被截断")
        return struct.unpack_from(">i", data, pos + 2)[0], pos + 6
    raise ValueError(f"未知整数常量类型: 0x{kind:02X}")


def _parse_idx(raw: str) -> int:
    text = raw.strip()
    if text.isdigit():
        return int(text)
    return 0  # 状态：形如 DO[...] 的占位索引统一映射为 0


def _state_bit(text: str) -> int:
    return 1 if text.strip().upper() == "ON" else 0


# ------- 分组编码器 -------
def _encode_motion(match: re.Match[str], line_no: int | None) -> bytes:
    kind = match.group("kind").upper()
    ptype = match.group("ptype").upper()
    pid = int(match.group("pid"))
    unit_text = match.group("unit").lower()
    value = float(match.group("val"))
    unit = SPEED_UNIT[unit_text]
    if unit_text == "sec":
        spd_val = int(round(value * 10))  # 状态：秒制速度换算为 0.1 秒刻度
    else:
        spd_val = int(round(value))
    term_text = match.group("term").upper().replace(" ", "")
    if term_text == "FINE":
        term_hi, term_lo = TERM_FINE
    else:
        term_hi = TERM_CNT_HI
        term_lo = int(re.sub(r"\D", "", term_text)) & 0xFF
    mods = bytearray()
    for token in match.group("rest").split():
        upper = token.upper()
        if upper.startswith("ACC"):
            digits = upper[3:]
            if not digits.isdigit():
                raise CompileError(f"ACC 修饰符缺少数值: {token}", line_no)
            mods += ACC_CODE + struct.pack(">H", int(digits) & 0xFFFF)
        elif upper == "WJNT":
            mods += WJNT_CODE
        else:
            raise CompileError(f"不支持的运动修饰符: {token}", line_no)
    base = struct.pack(
        MN_MOTION_FMT,
        MN_MOTION,
        MOTION_TYPE[kind],
        POINT_TYPE[ptype],
        pid & 0xFFFF,
        spd_val & 0xFFFF,
        unit,
        term_hi,
        term_lo,
    )
    return base + bytes(mods)


def _encode_arg(token: str, line_no: int | None) -> bytes:
    text = token.strip()
    match = AR_RE.match(text)
    if match:
        return AR_CODE + struct.pack(">H", int(match.group(1)) & 0xFFFF)
    if re.fullmatch(r"-?\d+", text):
        return encode_int(int(text))
    raise CompileError(f"不支持的 CALL 参数: {token}", line_no)


def _encode_call(match: re.Match[str], line_no: int | None) -> bytes:
    name = match.group("name").upper()
    out = bytearray(CALL_HEAD + name.encode("ascii") + b"\x00")
    args_text = match.group("args")
    if args_text is not None and args_text.strip():
        args = [token for token in args_text.split(",") if token.strip()]
        encoded = b"".join(_encode_arg(token, line_no) for token in args)
        out += CALL_ARGS_OPEN + bytes([len(args)]) + encoded + CALL_ARGS_CLOSE
    return bytes(out)


def _encode_cond(cond: str, line_no: int | None) -> bytes:
    match = COND_GI_RE.match(cond)
    if match:
        return b"\x16\x02" + struct.pack(">H", int(match.group("idx")) & 0xFFFF) + b"\x6b" + encode_int(int(match.group("val")))
    match = COND_DI_RE.match(cond)
    if match:
        raw = _parse_idx(match.group("idx"))
        return b"\x0a\x02" + struct.pack(">H", raw & 0xFFFF) + b"\x6b\x32" + bytes([_state_bit(match.group("state"))])
    match = COND_RI_RE.match(cond)
    if match:
        raw = _parse_idx(match.group("idx"))
        return b"\x0b\x02" + struct.pack(">H", raw & 0xFFFF) + b"\x6b\x32" + bytes([_state_bit(match.group("state"))])
    match = COND_R_RE.match(cond)
    if match:
        return b"\x03\x02" + struct.pack(">H", int(match.group("idx")) & 0xFFFF) + b"\x6b" + encode_int(int(match.group("val")))
    raise CompileError(f"不支持的 IF 条件: {cond}", line_no)


# ------- 语句编码入口 -------
def encode_mn_line(line: str, line_no: int | None = None) -> bytes:
    """编码单行 /MN 语句为 TP 字节码。"""
    text = line.rstrip("\r\n").strip()
    if not text:
        return MN_EMPTY
    text = LINE_NO_RE.sub("", text, count=1).lstrip()
    if text.startswith("//"):
        return MN_MASK + encode_mn_line(text[2:], line_no)  # 状态：屏蔽行递归编码剩余内容
    if text.startswith("!"):
        body = text.rstrip()
        if body.endswith(";"):
            body = body[:-1].rstrip()
        return MN_COMMENT + body[1:].encode("latin1") + b"\x00"  # 状态：注释保留 "!" 后的原始字符
    body = text.rstrip()
    if body.endswith(";"):
        body = body[:-1].strip()
    if not body:
        return MN_EMPTY

    match = MOTION_RE.match(body)
    if match:
        return _encode_motion(match, line_no)
    match = CALL_RE.match(body)
    if match:
        return _encode_call(match, line_no)
    match = DO_RE.match(body)
    if match:
        idx = _parse_idx(match.group("idx"))
        rhs = match.group("rhs").strip()
        pulse = PULSE_RE.match(rhs)
        if pulse:
            ticks = int(round(float(pulse.group("sec")) * 10)) & 0xFF
            return struct.pack(">BBHBBB", 0x0F, 0x02, idx & 0xFFFF, 0x64, 0x33, ticks)
        upper = rhs.upper()
        if upper in ("ON", "OFF"):
            return struct.pack(">BBHBBB", 0x0F, 0x02, idx & 0xFFFF, 0x64, 0x32, 1 if upper == "ON" else 0)
        raise CompileError(f"不支持的 DO 赋值: {body}", line_no)
    match = RO_RE.match(body)
    if match:
        idx = _parse_idx(match.group("idx"))
        return struct.pack(">BBHBBB", 0x10, 0x02, idx & 0xFFFF, 0x64, 0x32, _state_bit(match.group("rhs")))
    match = GO_RE.match(body)
    if match:
        idx = _parse_idx(match.group("idx"))
        return struct.pack(">BBHB", 0x17, 0x02, idx & 0xFFFF, 0x64) + encode_int(int(match.group("val")))
    match = WAIT_DI_RE.match(body)
    if match:
        idx = _parse_idx(match.group("idx"))
        return struct.pack(">BBBHBBB", 0x7C, 0x0A, 0x02, idx & 0xFFFF, 0x6B, 0x32, _state_bit(match.group("state")))
    match = WAIT_RI_RE.match(body)
    if match:
        idx = _parse_idx(match.group("idx"))
        return struct.pack(">BBBHBBB", 0x7C, 0x0B, 0x02, idx & 0xFFFF, 0x6B, 0x32, _state_bit(match.group("state")))
    match = WAIT_TIME_RE.match(body)
    if match:
        centi = int(round(float(match.group("sec")) * 100)) & 0xFFFF
        return struct.pack(">BBH", 0x7B, 0x02, centi)
    match = UFRAME_RE.match(body)
    if match:
        return b"\x20\x64" + encode_int(int(match.group("val")))
    match = UTOOL_RE.match(body)
    if match:
        return b"\x22\x64" + encode_int(int(match.group("val")))
    match = LBL_RE.match(body)
    if match:
        num = int(match.group("num"))
        cmnt = match.group("cmnt") or ""
        return struct.pack(">BBH", 0x80, 0x02, num & 0xFFFF) + cmnt.encode("latin1") + b"\x00"
    match = JMP_RE.match(body)
    if match:
        num = int(match.group("num"))
        return struct.pack(">BBBH", 0x7E, 0x7F, 0x02, num & 0xFFFF)
    match = R_ASSIGN_RE.match(body)
    if match:
        lhs = int(match.group("idx"))
        rhs = match.group("rhs").strip()
        head = struct.pack(">BBHB", 0x03, 0x02, lhs & 0xFFFF, 0x64)
        if re.fullmatch(r"-?\d+", rhs):
            return head + encode_int(int(rhs))
        rhs_match = R_RHS_RE.match(rhs)
        if rhs_match:
            src = int(rhs_match.group("idx"))
            out = head + b"\x03\x02" + struct.pack(">H", src & 0xFFFF)
            op = rhs_match.group("op")
            if op is None:
                return out
            tail = encode_int(int(rhs_match.group("val")))
            return out + (b"\x65" if op == "+" else b"\x66") + tail  # 状态：加减运算区分 0x65 / 0x66
        raise CompileError(f"不支持的 R 赋值右侧表达式: {body}", line_no)
    match = IF_RE.match(body)
    if match:
        cond = _encode_cond(match.group("cond").strip(), line_no)
        action = encode_mn_line(match.group("action").strip(), line_no)
        return IF_CODE + cond + action
    raise CompileError(f"不支持的语句: {body}", line_no)


# ------- 引用提取 -------
def extract_referenced_points(mn_lines: Sequence[str]) -> set[int]:
    """提取所有非屏蔽运动行引用的 P[n] 编号。"""
    points: set[int] = set()
    for raw in mn_lines:
        text = raw.rstrip("\r\n").strip()
        if not text:
            continue
        text = LINE_NO_RE.sub("", text, count=1).lstrip()
        if text.startswith("//") or text.startswith("!"):
            continue  # 状态：屏蔽行与注释不参与点位统计
        body = text.rstrip()
        if body.endswith(";"):
            body = body[:-1].strip()
        if not MOTION_HEAD_RE.match(body):
            continue
        for match in SIGNAL_POINT_RE.finditer(body):
            points.add(int(match.group(1)))
    return points
