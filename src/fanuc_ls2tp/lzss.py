# -*- coding: utf-8 -*-
"""
@File     :   lzss.py
@Desc     :   FANUC FE EF 00 01 封包的 Okumura LZSS 压缩与解压
@Note     :   魔数 b"\\xfe\\xef\\x00\\x01" + 4 字节大端解压长度; 窗口 N=4096, 最大匹配 F=18, 阈值 THRESHOLD=2, 初始写指针 4078, 纯标准库实现
"""
from __future__ import annotations

import struct

# ------- 协议常数 -------
MAGIC = b"\xfe\xef\x00\x01"
N = 4096
F = 18
THRESHOLD = 2
RING_MASK = N - 1
RING_INIT = 4078
HEADER_SIZE = 8
FLAG_BITS = 8
MIN_MATCH = THRESHOLD + 1
CMNT_PAIR = 2


# ------- 压缩 -------
def compress_lzss(raw: bytes) -> bytes:
    """将原始字节流压缩为 FANUC LZSS 封包。"""
    n = len(raw)
    ring = bytearray(N)
    r = RING_INIT
    buckets: dict[bytes, list[tuple[int, int]]] = {}
    out = bytearray(MAGIC)
    out += struct.pack(">I", n)
    i = 0
    while i < n:
        flag_pos = len(out)
        out.append(0)
        flags = 0
        for bit in range(FLAG_BITS):
            if i >= n:
                break  # 状态：输入耗尽, 结束当前 flag 组
            max_len = min(F, n - i)
            best_len = 0
            best_pos = 0
            if max_len >= MIN_MATCH and i + MIN_MATCH <= n:
                cands = buckets.get(raw[i:i + MIN_MATCH])
                if cands:
                    # 状态：倒序扫描最近 32 个候选, 越近优先
                    for pos_in_raw, ring_pos in reversed(cands[-32:]):
                        if i - pos_in_raw >= N - F:
                            break  # 状态：候选已滑出窗口, 更早的候选同样无效
                        dist = (r - ring_pos) & RING_MASK
                        if dist == 0:
                            continue  # 状态：候选位置即当前写指针, 不可用
                        # 状态：可用匹配长度受限于到写指针的距离, 避免环自覆盖歧义
                        lim = min(max_len, dist)
                        if lim <= best_len:
                            continue
                        l = 1
                        while l < lim and ring[(ring_pos + l) & RING_MASK] == raw[i + l]:
                            l += 1
                        if l > best_len:
                            best_len = l
                            best_pos = ring_pos
                            if l == max_len:
                                break  # 状态：已达到当前剩余长度的最优匹配
            if best_len >= MIN_MATCH:
                pos = best_pos
                out.append(pos & 0xFF)
                out.append(((pos >> 4) & 0xF0) | (best_len - 3))
                for k in range(best_len):
                    ring_pos_k = (r + k) & RING_MASK
                    ring[ring_pos_k] = raw[i + k]
                    if i + k + MIN_MATCH <= n:
                        bucket = buckets.setdefault(raw[i + k:i + k + MIN_MATCH], [])
                        bucket.append((i + k, ring_pos_k))
                        if len(bucket) > 64:
                            del bucket[:len(bucket) - 32]
                r = (r + best_len) & RING_MASK
                i += best_len
            else:
                flags |= 1 << bit  # 状态：bit=1 表示字面量
                out.append(raw[i])
                ring[r] = raw[i]
                if i + MIN_MATCH <= n:
                    bucket = buckets.setdefault(raw[i:i + MIN_MATCH], [])
                    bucket.append((i, r))
                    if len(bucket) > 64:
                        del bucket[:len(bucket) - 32]
                r = (r + 1) & RING_MASK
                i += 1
        out[flag_pos] = flags
    return bytes(out)


# ------- 解压 -------
def decompress_lzss(data: bytes) -> bytes:
    """将 FANUC LZSS 封包还原为原始字节流。"""
    if len(data) < HEADER_SIZE or data[:4] != MAGIC:
        raise ValueError("非法的 LZSS 封包头: 需要 FE EF 00 01 + 4 字节长度")
    size = struct.unpack(">I", data[4:HEADER_SIZE])[0]
    ring = bytearray(N)
    r = RING_INIT
    out = bytearray()
    p = HEADER_SIZE
    while len(out) < size:
        if p >= len(data):
            raise ValueError("LZSS 数据被截断: 缺少 flag 字节")
        flags = data[p]
        p += 1
        for bit in range(FLAG_BITS):
            if len(out) >= size:
                break  # 状态：达到目标解压长度, 忽略尾部填充位
            if flags & (1 << bit):
                if p >= len(data):
                    raise ValueError("LZSS 数据被截断: 缺少字面量字节")
                b = data[p]
                p += 1
                out.append(b)
                ring[r] = b
                r = (r + 1) & RING_MASK
            else:
                if p + CMNT_PAIR > len(data):
                    raise ValueError("LZSS 数据被截断: 缺少匹配字节对")
                b1 = data[p]
                b2 = data[p + 1]
                p += CMNT_PAIR
                pos = b1 | ((b2 & 0xF0) << 4)
                length = (b2 & 0x0F) + 3
                for k in range(length):
                    b = ring[(pos + k) & RING_MASK]
                    out.append(b)
                    ring[r] = b
                    r = (r + 1) & RING_MASK
    return bytes(out)
