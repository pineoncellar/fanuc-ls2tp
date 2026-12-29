# -*- coding: utf-8 -*-
"""
@File     :   test_ls2tp.py
@Desc     :   fanuc-ls2tp 离线编译链路完整测试套件
@Note     :   覆盖 LZSS、rgx 解析、MN 逐字节编码、POS 编码、端到端回环、CLI 与现场真实数据回归
"""
from __future__ import annotations

import math
import random
import struct
import zipfile
from pathlib import Path

import pytest

from fanuc_ls2tp import (
    CompileError,
    compress_lzss,
    decompress_lzss,
    default_site_profile,
    encode_config,
    encode_mn_line,
    load_rgx_profile,
    parse_and_encode_pos_section,
    parse_tp_sections,
)
from fanuc_ls2tp.cli import main
from fanuc_ls2tp.compiler import compile_ls_to_tp

# ------- 真实现场路径 -------
REAL_BACKUP_DIR = Path(r"D:\ling_cy\PS_Workspace\1229-LS-TP-backup")
REAL_RGX_CANDIDATES = (
    Path(r"D:\ling_cy\PS_Workspace\07_ROBOGUIDE_LS转TP\HandlingPRO7.rgx"),
    REAL_BACKUP_DIR / "HandlingPRO7.rgx",
    Path(r"D:\ling_cy\PS_Workspace\HandlingPRO7.rgx"),
)
REAL_RGX = next((item for item in REAL_RGX_CANDIDATES if item.is_file()), None)
REAL_READY = REAL_BACKUP_DIR.is_dir() and REAL_RGX is not None


# ------- 合成数据辅助 -------
def _build_synthetic_rgx(path: Path) -> Path:
    frw = """<?xml version="1.0" encoding="utf-8"?>
<WorkCell Name="HandlingPRO7">
  <RobotController Name="C:1">
    <VRCVersion>V9.40</VRCVersion>
    <BackupVersion>V8.30P/55/</BackupVersion>
    <AppToolOrderNumber>H590</AppToolOrderNumber>
    <AppToolTitle>SpotTool+ </AppToolTitle>
  </RobotController>
  <RobotGroup GroupNum="1" Name="GP1" FeatureCode="H722" ModelName="R-2000iC/125L" AxisDT1="rotary 1"/>
  <RobotGroup GroupNum="2" Name="GP2" FeatureCode="H869" ModelName="Spot Gun"/>
  <RobotGroup GroupNum="3" Name="GP3" FeatureCode="H895" ModelName="Independent Axes" AxisDT1="rotary 1 independent axes H895 upper 5.00000E+03 lower -5.00000E+02"/>
</WorkCell>
"""
    orderfil = "A05B-2500-H590\nA05B-2600-H895\nA05B-2500-H722\n"
    with zipfile.ZipFile(path, "w") as zf:
        zf.writestr("HandlingPRO7.frw", frw)
        zf.writestr("ORDERFIL.DAT", orderfil)
    return path


def _pos_block(pid: int, body: str, comment: str | None = None) -> str:
    head = f'P[{pid}:"{comment}"]' if comment else f"P[{pid}]"
    return head + "{\n" + body + "\n};\n"


def _cart_body(
    uf: int,
    ut: int,
    config: str = "'N U T, 0, -1, 0'",
    coords: tuple[float, float, float, float, float, float] = (100.0, 200.0, 300.0, 10.0, 20.0, 30.0),
) -> str:
    return (
        "   GP1:\n"
        f"   UF : {uf}, UT : {ut},\n"
        f"   X = {coords[0]:.3f}, Y = {coords[1]:.3f}, Z = {coords[2]:.3f},\n"
        f"   W = {coords[3]:.3f}, P = {coords[4]:.3f}, R = {coords[5]:.3f},\n"
        f"   CONFIG : {config};\n"
    )


def _gp3_body(j1: float, ut: int | None = None) -> str:
    extra = f"   UT : {ut},\n" if ut is not None else ""
    return f"   GP3:\n{extra}   J1 = {j1:.3f};\n"


def _joint_body(j2_deg: float = 90.0, ut: int = 1) -> str:
    return (
        "   GP1:\n"
        f"   UT : {ut},\n"
        "   J1 = 0.000, J2 = "
        f"{j2_deg:.3f}, J3 = 0.000,\n"
        "   J4 = 0.000, J5 = 0.000, J6 = 0.000;\n"
    )


def _make_ls(
    prog_name: str,
    mn_lines: list[str],
    pos_text: str,
    *,
    attr_lines: list[str] | None = None,
    appl_lines: list[str] | None = None,
) -> str:
    attr = "\n".join(attr_lines or [])
    appl = "\n".join(appl_lines or [])
    mn = "\n".join(mn_lines)
    return (
        f"/PROG  {prog_name}\n"
        "/ATTR\n"
        f"{attr}\n"
        "/APPL\n"
        f"{appl}\n"
        "/MN\n"
        f"{mn}\n"
        "/POS\n"
        f"{pos_text}\n"
        "/END\n"
    )


def _decode_pos_record(record: object) -> dict[str, object]:
    raw = record.raw_bytes  # type: ignore[attr-defined]
    pid, gmask, cmnt_off = struct.unpack_from(">HBB", raw, 0)
    payload_end = 4 + cmnt_off - 1 if cmnt_off else len(raw)
    payload = raw[4:payload_end]
    gp1 = None
    gp3 = None
    pos = 0
    sizes = {0x20: 32, 0x1C: 28, 0x08: 8}
    while pos < len(payload):
        tag = payload[pos]
        size = sizes.get(tag)
        if size is None or pos + size > len(payload):
            raise AssertionError(f"未知 POS 块: 0x{tag:02X}")
        chunk = payload[pos:pos + size]
        if tag in (0x20, 0x1C):
            gp1 = struct.unpack_from(">6f", chunk, 4)
        elif tag == 0x08:
            gp3 = struct.unpack_from(">f", chunk, 4)[0]
        pos += size
    return {"pid": pid, "gmask": gmask, "gp1": gp1, "gp3": gp3}


def _normalize_mn_lines(lines: list[str]) -> list[str]:
    result: list[str] = []
    for raw in lines:
        text = " ".join(raw.strip().split())
        if text:
            result.append(text)
    return result


def _mn_raw_compatible(ours: bytes, ref: bytes) -> bool:
    if ours == ref:
        return True
    if len(ours) != len(ref) or not ours or ours[0] != 0xFE or ref[0] != 0xFE:
        return False
    if len(ours) < 10:
        return False
    # 状态：示教器把 CNT 改 FINE 后 term_hi==0 而残留无效 term_lo 字节
    if ours[8] != 0 or ref[8] != 0:
        return False
    return ours[:9] == ref[:9] and ours[10:] == ref[10:]


# ------- LZSS 测试 -------
@pytest.mark.parametrize(
    "payload",
    [
        b"",
        b"A",
        b"short string",
        b"AB" * 3000,
        bytes(random.Random(20241229).randbytes(8192)),
    ],
    ids=["empty", "single", "short", "repeat", "random8k"],
)
def test_lzss_roundtrip(payload: bytes) -> None:
    packed = compress_lzss(payload)
    assert packed[:4] == b"\xfe\xef\x00\x01"
    assert decompress_lzss(packed) == payload


# ------- RGX 解析测试 -------
def test_rgx_parse_synthetic(tmp_path: Path) -> None:
    rgx_path = _build_synthetic_rgx(tmp_path / "HandlingPRO7.rgx")
    profile = load_rgx_profile(rgx_path)
    assert profile.cell_name == "HandlingPRO7"
    assert profile.vrc_version == "V9.40"
    assert profile.backup_version == "V8.30P/55/"
    assert profile.app_tool == "SpotTool+"
    assert profile.app_tool_order == "H590"
    assert profile.default_group_mask == 0x05
    assert profile.default_group_str == "1,*,1,*,*"
    assert profile.has_spot_tool is True
    assert profile.gp3_limits == (-500.0, 5000.0)
    assert "H590" in profile.order_codes
    assert "H895" in profile.order_codes


def test_default_site_profile() -> None:
    profile = default_site_profile()
    assert profile.cell_name == "HandlingPRO7"
    assert profile.default_group_mask == 0x05
    assert profile.default_group_str == "1,*,1,*,*"
    assert profile.has_spot_tool is True
    assert profile.gp3_limits == (-500.0, 5000.0)
    assert "H590" in profile.order_codes


# ------- MN 指令逐字节黄金测试 -------
@pytest.mark.parametrize(
    ("line", "expected_hex"),
    [
        ("1: J P[1] 100% FINE ;", "fe010000010064000000"),
        ("1: J PR[1] 100% FINE ;", "fe010100010064000000"),
        ("1: L P[6] 2000mm/sec CNT100 ;", "fe0200000607d0018064"),
        ("1: L P[1:pt1] 500mm/sec FINE Wjnt ;", "fe0200000101f4010000c8"),
        ("1: L P[1:pt1] 200mm/sec FINE ACC50 Wjnt ;", "fe0200000100c8010000d30032c8"),
        ("1: L P[1] 2.5sec FINE ;", "fe020000010019050000"),
        ("1: CALL HOME ;", "8182484f4d4500"),
        ("1: DO[35]=ON ;", "0f020023643201"),
        ("1: DO[1]=PULSE,0.5sec ;", "0f020001643305"),
        ("1: RO[1]=OFF ;", "10020001643200"),
        ("1: GO[1]=1 ;", "1702000164010101"),
        ("1: GO[1]=1060 ;", "1702000164010200000424"),
        ("1: WAIT DI[35]=ON ;", "7c0a0200236b3201"),
        ("1: WAIT RI[1]=ON ;", "7c0b0200016b3201"),
        ("1: WAIT 7.00(sec) ;", "7b0202bc"),
        ("1: UFRAME_NUM=0 ;", "2064010100"),
        ("1: UTOOL_NUM=1 ;", "2264010101"),
        ("1: LBL[10:loop] ;", "8002000a6c6f6f7000"),
        ("1: JMP LBL[1] ;", "7e7f020001"),
        ("1: R[1]=R[1]+1 ;", "03020001640302000165010101"),
        ("1: IF GI[1]=1,CALL LHS0001 ;", "78160200016b01010181824c48533030303100"),
        ("1: //CALL CLOSE ;", "488182434c4f534500"),
        ("1: ! HELLO ;", "1e2048454c4c4f00"),
        ("1: ;", "ff"),
    ],
)
def test_mn_golden_encoding(line: str, expected_hex: str) -> None:
    assert encode_mn_line(line, 1).hex() == expected_hex


def test_mn_unknown_instruction_raises_with_line_no() -> None:
    with pytest.raises(CompileError) as exc_info:
        encode_mn_line("1: FOO BAR ;", 7)
    assert exc_info.value.line_no == 7


# ------- POS 编码测试 -------
def test_pos_cartesian_uf0_ut1_with_gp3() -> None:
    text = _pos_block(1, _cart_body(0, 1) + _gp3_body(10.0))
    records = parse_and_encode_pos_section(text, 0x05)
    assert len(records) == 1
    record = records[0]
    assert record.pid == 1
    assert record.group_mask == 0x05
    assert record.gp3_j1 == pytest.approx(10.0)
    raw = record.raw_bytes
    assert raw[:4] == struct.pack(">HBB", 1, 0x05, 0)
    payload = raw[4:]
    assert payload[:4] == bytes([0x20, 0x12, 0x00, 0x01])
    assert struct.unpack_from(">6f", payload, 4) == pytest.approx((100.0, 200.0, 300.0, 10.0, 20.0, 30.0))
    assert payload[28:32] == bytes([0x00, 0xFF, 0x00, 0x30])
    assert payload[32:] == bytes([0x08, 0x39, 0x08, 0x01]) + struct.pack(">f", 10.0)


def test_pos_cartesian_uf2_ut3_header() -> None:
    records = parse_and_encode_pos_section(_pos_block(1, _cart_body(2, 3)), 0x01)
    payload = records[0].raw_bytes[4:]
    assert payload[:4] == bytes([0x20, 0x02, 0x01, 0x23])


def test_pos_no_leading_zero_decimals() -> None:
    body = (
        "   GP1:\n"
        "   UF : 0, UT : 1,\n"
        "   X = .500, Y = -.000, Z = .000,\n"
        "   W = .000, P = .000, R = .000;\n"
    )
    record = parse_and_encode_pos_section(_pos_block(1, body), 0x01)[0]
    payload = record.raw_bytes[4:]
    assert payload[:4] == bytes([0x20, 0x12, 0x00, 0x01])
    assert struct.unpack_from(">f", payload, 4)[0] == pytest.approx(0.5)
    assert struct.unpack_from(">f", payload, 8)[0] == pytest.approx(0.0)
    assert struct.unpack_from(">f", payload, 12)[0] == 0.0


@pytest.mark.parametrize(
    ("cfg", "expected_hex"),
    [
        ("N U T", "00000030"),
        ("F U T", "000000b0"),
        ("N D T", "00000010"),
        ("N U B", "00000020"),
        ("F D B, 1, -1, 1", "01ff0180"),
    ],
)
def test_encode_config_variants(cfg: str, expected_hex: str) -> None:
    assert encode_config(cfg).hex() == expected_hex


def test_pos_joint_radians_and_comment() -> None:
    body = _joint_body(90.0) + _gp3_body(10.0)
    records = parse_and_encode_pos_section(_pos_block(1, body, comment="JNT"), 0x05)
    raw = records[0].raw_bytes
    assert raw[:4] == struct.pack(">HBB", 1, 0x05, 0x25)
    payload = raw[4:4 + 0x25 - 1]
    assert payload[:4] == bytes([0x1C, 0x19, 0x30, 0x01])
    angles = struct.unpack_from(">6f", payload, 4)
    assert angles[0] == pytest.approx(0.0)
    assert angles[1] == pytest.approx(math.pi / 2, abs=1e-6)
    assert raw[-4:] == b"JNT\x00"


def test_pos_comment_alignment() -> None:
    body = _cart_body(0, 1) + _gp3_body(10.0)
    single = parse_and_encode_pos_section(_pos_block(1, body, comment="A"), 0x05)[0].raw_bytes
    assert single[3] == 0x29
    assert single[-2:] == b"A\x00"
    even = parse_and_encode_pos_section(_pos_block(2, body, comment="ABCDEF"), 0x05)[0].raw_bytes
    assert even[3] == 0x29
    assert even[-8:] == b"ABCDEF\x00\x00"


def test_pos_gp3_linear_axis() -> None:
    text = _pos_block(3, _cart_body(0, 1) + _gp3_body(1234.5))
    record = parse_and_encode_pos_section(text, 0x05)[0]
    assert record.gp3_j1 == pytest.approx(1234.5)
    payload = record.raw_bytes[4:]
    assert payload[32:] == bytes([0x08, 0x39, 0x08, 0x01]) + struct.pack(">f", 1234.5)


# ------- 端到端与预检测试 -------
def test_e2e_cartesian_roundtrip() -> None:
    pos_text = _pos_block(
        1,
        _cart_body(0, 1, coords=(100.0, 200.0, 300.0, 10.0, 20.0, 30.0)) + _gp3_body(10.0),
    ) + _pos_block(
        2,
        _cart_body(2, 3, coords=(1.5, 2.5, 3.5, 0.0, 0.0, 90.0)) + _gp3_body(20.0),
    )
    ls_text = _make_ls(
        "DEMO1",
        [
            "   1:  J P[1] 100% FINE ;",
            "   2:  L P[2] 500mm/sec CNT50 ;",
        ],
        pos_text,
        attr_lines=["DEFAULT_GROUP = 1,*,1,*,*;"],
    )
    tp_bytes, report = compile_ls_to_tp(ls_text, default_site_profile())
    assert tp_bytes[:4] == b"\xfe\xef\x00\x01"
    assert report.prog_name == "DEMO1"
    assert report.point_count == 2
    assert report.line_count == 2
    assert report.group_mask == 0x05
    sections = parse_tp_sections(tp_bytes)
    assert sections["prog_name"] == "DEMO1"
    assert sections["mn_lines"] == ["J P[1] 100% FINE", "L P[2] 500mm/sec CNT50"]
    attr_bytes = sections["attr_bytes"]
    assert len(attr_bytes) == 76
    assert attr_bytes[67] == 0x05
    assert struct.unpack_from(">H", attr_bytes, 46)[0] == 2
    records = sections["pos_records"]
    assert [record.pid for record in records] == [1, 2]
    first = _decode_pos_record(records[0])
    assert first["gp1"] == pytest.approx((100.0, 200.0, 300.0, 10.0, 20.0, 30.0))
    assert first["gp3"] == pytest.approx(10.0)


def test_e2e_joint_and_empty_mn() -> None:
    pos_text = _pos_block(1, _joint_body(90.0) + _gp3_body(5.0))
    ls_text = _make_ls("JOINT1", [], pos_text)
    tp_bytes, report = compile_ls_to_tp(ls_text, default_site_profile())
    assert report.line_count == 0
    sections = parse_tp_sections(tp_bytes)
    assert sections["mn_lines"] == []
    records = sections["pos_records"]
    assert len(records) == 1
    decoded = _decode_pos_record(records[0])
    assert decoded["gp1"][0] == pytest.approx(0.0)
    assert decoded["gp1"][1] == pytest.approx(math.pi / 2, abs=1e-6)
    assert decoded["gp3"] == pytest.approx(5.0)


def test_e2e_wjnt_and_file_name() -> None:
    ls_text = _make_ls(
        "WJNT1",
        ["   1:  L P[1] 500mm/sec FINE Wjnt ;"],
        _pos_block(1, _cart_body(0, 1)),
        attr_lines=['FILE_NAME = "TESTFILE.DG";', "DEFAULT_GROUP = 1,*,1,*,*;"],
    )
    tp_bytes, _ = compile_ls_to_tp(ls_text, default_site_profile())
    sections = parse_tp_sections(tp_bytes)
    assert sections["mn_lines"] == ["L P[1] 500mm/sec FINE WJNT"]
    assert b"LANG" in sections["appl_bytes"]
    assert b"TESTFILE.DG\x00" in sections["appl_bytes"]


def test_strict_prog_name_warning_and_error() -> None:
    ls_text = _make_ls("LONGNAME99", [], "", attr_lines=["DEFAULT_GROUP = 1,*,1,*,*;"])
    _, report = compile_ls_to_tp(ls_text, default_site_profile(), strict=False)
    assert any("超过" in message for message in report.warnings)
    with pytest.raises(CompileError):
        compile_ls_to_tp(ls_text, default_site_profile(), strict=True)


def test_strict_gp3_limit_warning_and_error() -> None:
    pos_text = _pos_block(1, _cart_body(0, 1) + _gp3_body(6000.0))
    ls_text = _make_ls(
        "LIMIT1",
        ["   1:  J P[1] 100% FINE ;"],
        pos_text,
        attr_lines=["DEFAULT_GROUP = 1,*,1,*,*;"],
    )
    _, report = compile_ls_to_tp(ls_text, default_site_profile(), strict=False)
    assert any("GP3 J1" in message and "超出" in message for message in report.warnings)
    with pytest.raises(CompileError) as exc_info:
        compile_ls_to_tp(ls_text, default_site_profile(), strict=True)
    assert "超出" in str(exc_info.value)


def test_missing_referenced_point_raises() -> None:
    ls_text = _make_ls(
        "MISS1",
        ["   1:  J P[1] 100% FINE ;"],
        _pos_block(2, _cart_body(0, 1)),
    )
    with pytest.raises(CompileError) as exc_info:
        compile_ls_to_tp(ls_text, default_site_profile())
    assert "不存在" in str(exc_info.value)


# ------- CLI 测试 -------
def test_cli_info_rgx(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    rgx_path = _build_synthetic_rgx(tmp_path / "HandlingPRO7.rgx")
    code = main(["--rgx", str(rgx_path), "--info-rgx"])
    out = capsys.readouterr().out
    assert code == 0
    assert "HandlingPRO7" in out
    assert "V9.40" in out
    assert "V8.30P/55/" in out
    assert "H590" in out
    assert "1,*,1,*,*" in out
    assert "-500.0 ~ 5000.0" in out


def test_cli_single_file_with_output_dir(tmp_path: Path) -> None:
    ls_path = tmp_path / "single.ls"
    ls_path.write_text(
        _make_ls("SINGLE", ["   1:  J P[1] 100% FINE ;"], _pos_block(1, _cart_body(0, 1))),
        encoding="utf-8",
    )
    out_dir = tmp_path / "out"
    code = main([str(ls_path), "-o", str(out_dir)])
    assert code == 0
    assert (out_dir / "SINGLE.TP").is_file()


def test_cli_single_file_default_output(tmp_path: Path) -> None:
    ls_path = tmp_path / "direct.ls"
    ls_path.write_text(
        _make_ls("DIRECT", ["   1:  J P[1] 100% FINE ;"], _pos_block(1, _cart_body(0, 1))),
        encoding="utf-8",
    )
    code = main([str(ls_path)])
    assert code == 0
    assert ls_path.with_suffix(".tp").is_file()


def test_cli_directory_batch(tmp_path: Path) -> None:
    src_dir = tmp_path / "src"
    src_dir.mkdir()
    entries = [("b.ls", "PROGB"), ("a.LS", "PROGA"), ("c.ls", "PROGC")]
    for name, prog in entries:
        (src_dir / name).write_text(
            _make_ls(prog, ["   1:  J P[1] 100% FINE ;"], _pos_block(1, _cart_body(0, 1))),
            encoding="utf-8",
        )
    code = main([str(src_dir), str(src_dir / "a.LS")])
    assert code == 0
    for stem in ("a", "b", "c"):
        assert (src_dir / f"{stem}.tp").is_file()
    out_dir = tmp_path / "batch_out"
    code = main([str(src_dir), "-o", str(out_dir)])
    assert code == 0
    for _, prog in entries:
        assert (out_dir / f"{prog}.TP").is_file()


def test_cli_no_args_returns_2(capsys: pytest.CaptureFixture[str]) -> None:
    assert main([]) == 2
    captured = capsys.readouterr()
    assert "usage" in (captured.out + captured.err).lower()


def test_cli_strict_error_returns_1(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    ls_path = tmp_path / "long.ls"
    ls_path.write_text(
        _make_ls("LONGNAME99", [], "", attr_lines=["DEFAULT_GROUP = 1,*,1,*,*;"]),
        encoding="utf-8",
    )
    code = main([str(ls_path), "--strict"])
    assert code == 1
    assert "编译失败" in capsys.readouterr().err


# ------- 现场真实回归测试 -------
@pytest.mark.skipif(not REAL_READY, reason="真实 HandlingPRO7.rgx 或 1229-LS-TP-backup 不存在")
def test_real_rgx_profile() -> None:
    assert REAL_RGX is not None
    profile = load_rgx_profile(REAL_RGX)
    assert profile.cell_name
    assert profile.vrc_version
    assert profile.backup_version
    assert profile.has_spot_tool is True
    assert profile.default_group_mask == 0x05
    assert profile.default_group_str == "1,*,1,*,*"
    assert profile.gp3_limits == (-500.0, 5000.0)
    assert "H590" in profile.order_codes


@pytest.mark.skipif(not REAL_READY, reason="真实 HandlingPRO7.rgx 或 1229-LS-TP-backup 不存在")
def test_real_ls_batch_regression() -> None:
    assert REAL_RGX is not None
    profile = load_rgx_profile(REAL_RGX)
    sources = sorted(
        item
        for item in REAL_BACKUP_DIR.iterdir()
        if item.is_file() and item.suffix.lower() == ".ls" and item.name.lower().startswith(("rhs", "lhs"))
    )
    assert sources
    for source in sources:
        tp_path = source.with_suffix(".tp")
        assert tp_path.is_file(), f"缺少参考 TP: {tp_path}"
        ls_text = source.read_text(encoding="utf-8", errors="replace")
        tp_bytes, _ = compile_ls_to_tp(ls_text, profile)
        ours = parse_tp_sections(tp_bytes)
        ref = parse_tp_sections(tp_path.read_bytes())
        assert _normalize_mn_lines(ours["mn_lines"]) == _normalize_mn_lines(ref["mn_lines"]), (
            f"{source.name} /MN 解码不一致"
        )
        our_raw = [item for item in ours["mn_raw_lines"] if item]
        ref_raw = [item for item in ref["mn_raw_lines"] if item]
        assert len(our_raw) == len(ref_raw), f"{source.name} /MN 行数不一致"
        for idx, (our_line, ref_line) in enumerate(zip(our_raw, ref_raw)):
            assert _mn_raw_compatible(our_line, ref_line), (
                f"{source.name} 第 {idx + 1} 条 MN 原始字节不一致: "
                f"{our_line.hex()} vs {ref_line.hex()}"
            )
        our_points = {record.pid: _decode_pos_record(record) for record in ours["pos_records"]}
        ref_points = {record.pid: _decode_pos_record(record) for record in ref["pos_records"]}
        assert set(our_points) == set(ref_points), f"{source.name} /POS 点位集合不一致"
        for pid, ref_point in ref_points.items():
            our_point = our_points[pid]
            assert our_point["gmask"] == ref_point["gmask"], f"{source.name} P[{pid}] 组掩码不一致"
            if ref_point["gp1"] is not None:
                assert our_point["gp1"] is not None, f"{source.name} P[{pid}] 缺少 GP1"
                for ours_coord, ref_coord in zip(our_point["gp1"], ref_point["gp1"]):
                    assert abs(ours_coord - ref_coord) < 0.002, f"{source.name} P[{pid}] 坐标误差超限"
            if ref_point["gp3"] is not None:
                assert our_point["gp3"] is not None, f"{source.name} P[{pid}] 缺少 GP3"
                assert abs(our_point["gp3"] - ref_point["gp3"]) < 0.002, (
                    f"{source.name} P[{pid}] GP3 坐标误差超限"
                )
