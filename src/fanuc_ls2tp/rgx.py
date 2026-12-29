# -*- coding: utf-8 -*-
"""
@File     :   rgx.py
@Desc     :   读取 ROBOGUIDE .rgx 工作单元配置, 提取机器人组与工艺工具参数
@Note     :   .rgx 为 zip 容器, 内部顶层 *.frw 为 XML 描述; 纯标准库 zipfile + ElementTree 实现
"""
from __future__ import annotations

import re
import zipfile
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

# ------- 协议常数 -------
SPOT_ORDER_CODE = "H590"
LINEAR_MARKER = "H895"
IGNORE_DIR = "savepoints/"
LIMIT_UPPER_RE = re.compile(r"upper\s+([+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[Ee][+-]?\d+)?)", re.IGNORECASE)
LIMIT_LOWER_RE = re.compile(r"lower\s+([+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[Ee][+-]?\d+)?)", re.IGNORECASE)
ROTARY1_RE = re.compile(r"rotary\s+1", re.IGNORECASE)
TOKEN_SPLIT_RE = re.compile(r"[\s,;]+")
ORDER_CODE_RE = re.compile(r"\b[A-Z0-9]{4,5}-[A-Z0-9]{4}-([A-Z0-9]{3,5})\b")


# ------- 数据结构 -------
@dataclass
class GroupSpec:
    group_num: int
    name: str
    model_name: str
    feature_code: str
    is_linear: bool = False
    lower_limit: float | None = None
    upper_limit: float | None = None
    has_axes: bool = True


@dataclass
class RgxProfile:
    cell_name: str
    vrc_version: str
    backup_version: str
    app_tool: str
    app_tool_order: str
    groups: tuple[GroupSpec, ...]
    default_group_mask: int
    order_codes: tuple[str, ...] = ()
    source_path: str | None = None

    @property
    def default_group_str(self) -> str:
        """按 DEFAULT_GROUP 风格渲染组掩码, 如 "1,*,1,*,*"。"""
        width = 5
        for num in range(16, 0, -1):
            if self.default_group_mask & (1 << (num - 1)):
                width = max(width, num)
                break
        return ",".join("1" if self.default_group_mask & (1 << i) else "*" for i in range(width))

    @property
    def has_spot_tool(self) -> bool:
        """是否携带 SpotTool 工艺配置。"""
        if self.app_tool_order.upper() == SPOT_ORDER_CODE:
            return True
        return "spot" in self.app_tool.lower()

    @property
    def gp3_limits(self) -> tuple[float, float] | None:
        """返回 GP3 的 (下限, 上限), 缺失时返回 None。"""
        for group in self.groups:
            if group.group_num != 3:
                continue
            if group.lower_limit is None or group.upper_limit is None:
                return None
            return (group.lower_limit, group.upper_limit)
        return None


# ------- XML 辅助 -------
def _local(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]


def _child_text(parent: ET.Element, name: str) -> str:
    for child in list(parent):
        if _local(child.tag) == name:
            return (child.text or "").strip()
    for elem in parent.iter():
        if _local(elem.tag) == name:
            return (elem.text or "").strip()
    return ""


def _attr_or_child(elem: ET.Element | None, name: str) -> str:
    """优先取元素属性, 为空时回退子节点文本。"""
    if elem is None:
        return ""
    value = (elem.get(name) or "").strip()
    return value or _child_text(elem, name)


def _element_blob(elem: ET.Element | None) -> str:
    if elem is None:
        return ""
    parts: list[str] = []
    for node in elem.iter():
        parts.append(_local(node.tag))
        if node.text:
            parts.append(node.text.strip())
        for key, value in node.attrib.items():
            parts.append(f"{_local(key)} {value}")
    return " ".join(parts)


def _find_first(root: ET.Element, name: str) -> ET.Element | None:
    for elem in root.iter():
        if _local(elem.tag) == name:
            return elem
    return None


def _find_children(root: ET.Element, name: str) -> list[ET.Element]:
    return [elem for elem in root.iter() if _local(elem.tag) == name]


# ------- 定位 frw -------
def _pick_frw(names: list[str]) -> str:
    candidates: list[tuple[int, int, str]] = []
    for name in names:
        lower = name.lower()
        if not lower.endswith(".frw"):
            continue
        if IGNORE_DIR in lower:
            continue  # 状态：跳过 SavePoints 备份目录内的 frw
        candidates.append((name.count("/"), len(name), name))
    if not candidates:
        raise ValueError("rgx 内未找到顶层 *.frw 描述文件")
    candidates.sort()
    return candidates[0][2]


def _parse_groups(root: ET.Element) -> tuple[GroupSpec, ...]:
    groups: list[GroupSpec] = []
    for elem in _find_children(root, "RobotGroup"):
        name = _attr_or_child(elem, "Name")
        model_name = _attr_or_child(elem, "ModelName")
        feature_code = _attr_or_child(elem, "FeatureCode")
        num_text = _attr_or_child(elem, "GroupNum")
        group_num = int(num_text) if num_text.isdigit() else 1  # 状态：缺省按 GP1 处理
        axis_dt1 = _attr_or_child(elem, "AxisDT1")
        has_axes = not (feature_code.upper() == "H869" and not axis_dt1)  # 状态：H869 空伺服焊枪占位组不计入轴组掩码
        axis_blob = axis_dt1 or _element_blob(elem)
        is_linear = bool(ROTARY1_RE.search(axis_blob)) and (
            "independent axes" in axis_blob.lower() or LINEAR_MARKER in axis_blob.upper()
        )
        upper_match = LIMIT_UPPER_RE.search(axis_blob)
        lower_match = LIMIT_LOWER_RE.search(axis_blob)
        upper = float(upper_match.group(1)) if upper_match else None
        lower = float(lower_match.group(1)) if lower_match else None
        groups.append(
            GroupSpec(
                group_num=group_num,
                name=name,
                model_name=model_name,
                feature_code=feature_code,
                is_linear=is_linear,
                lower_limit=lower,
                upper_limit=upper,
                has_axes=has_axes,
            )
        )
    return tuple(groups)


def _group_mask(groups: tuple[GroupSpec, ...]) -> int:
    mask = 0
    for group in groups:
        if group.group_num >= 1 and group.has_axes:
            mask |= 1 << (group.group_num - 1)  # 状态：每个含轴 RobotGroup 占一位
    return mask


def _parse_order_codes(orderfil: str) -> tuple[str, ...]:
    """用正则直接提取 ORDERFIL 内全部订购项短码, 大写去重保序。"""
    codes: list[str] = []
    seen: set[str] = set()
    for code in ORDER_CODE_RE.findall(orderfil.upper()):  # 状态：整文匹配短码, 不受换行折叠影响
        if code not in seen:
            seen.add(code)
            codes.append(code)
    return tuple(codes)


# ------- 对外入口 -------
def load_rgx_profile(rgx_path: str | Path) -> RgxProfile:
    """解析 .rgx 得到工作单元配置摘要。"""
    path = Path(rgx_path)
    with zipfile.ZipFile(path) as zf:
        names = zf.namelist()
        frw_name = _pick_frw(names)
        xml_text = zf.read(frw_name).decode("utf-8", errors="replace")
        root = ET.fromstring(xml_text)
        work_cell = _find_first(root, "WorkCell")
        controller = _find_first(root, "RobotController")
        cell_name = ""
        if work_cell is not None:
            cell_name = work_cell.get("Name") or _child_text(work_cell, "Name")
        if not cell_name:
            cell_name = Path(frw_name).stem
        vrc_version = _attr_or_child(controller, "VRCVersion")
        backup_version = _attr_or_child(controller, "BackupVersion")
        app_tool = _attr_or_child(controller, "AppToolTitle")
        app_tool_order = _attr_or_child(controller, "AppToolOrderNumber")
        orderfil = ""
        for name in names:
            if name.rsplit("/", 1)[-1].upper() == "ORDERFIL.DAT":
                orderfil = zf.read(name).decode("latin1", errors="replace")
                break  # 状态：优先读取同包 ORDERFIL.DAT, 保留真实换行
        if not orderfil:
            orderfil = _attr_or_child(controller, "OrderfilDAT")  # 状态：同包无该文件时回退读取 XML 属性
    groups = _parse_groups(root)
    order_codes = _parse_order_codes(orderfil)
    return RgxProfile(
        cell_name=cell_name,
        vrc_version=vrc_version,
        backup_version=backup_version,
        app_tool=app_tool,
        app_tool_order=app_tool_order,
        groups=groups,
        default_group_mask=_group_mask(groups),
        order_codes=order_codes,
        source_path=str(path),
    )


def default_site_profile() -> RgxProfile:
    """返回当前测量站默认配置: R-2000iC/125L + GP3 独立轴 + SpotTool+ H590。"""
    groups = (
        GroupSpec(
            group_num=1,
            name="GP1",
            model_name="R-2000iC/125L",
            feature_code="H722",
            is_linear=False,
        ),
        GroupSpec(
            group_num=3,
            name="GP3 Independent Axes",
            model_name="Independent Axes",
            feature_code=LINEAR_MARKER,
            is_linear=True,
            lower_limit=-500.0,
            upper_limit=5000.0,
        ),
    )
    return RgxProfile(
        cell_name="HandlingPRO7",
        vrc_version="V9.40",
        backup_version="V8.30P/55/",
        app_tool="SpotTool+",
        app_tool_order=SPOT_ORDER_CODE,
        groups=groups,
        default_group_mask=0x05,
        order_codes=(SPOT_ORDER_CODE, LINEAR_MARKER),
        source_path=None,
    )
