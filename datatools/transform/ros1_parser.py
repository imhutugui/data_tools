"""
datatools.transform.ros1_parser — 基于 ros1msg 定义的通用 ROS1 消息解析器。

MCAP 中 ROS1 topic 的 schema（``schema.encoding == "ros1msg"``）携带完整的
消息定义文本：主消息定义在前，随后用 ``=====``（80 个 ``=``）分隔、以
``MSG: pkg/Type`` 标注的各依赖消息定义。本模块据此外加 ROS1 的序列化规则
直接把字节反序列化为嵌套 dict，**无需为每种消息类型手写解析器**。

ROS1 序列化规则（与 ROS2 CDR 的本质区别）：
  * 小端、**紧凑无对齐**（无 4/8 字节 padding）
  * ``string``    = uint32 长度 + UTF-8 字节
  * 变长数组 ``T[]`` / 有界 ``T[<=N]`` = uint32 计数 + 元素
  * 定长数组 ``T[N]`` = N 个元素（无计数前缀）
  * 嵌套消息 = 内联展开（无长度前缀）
  * ``time`` / ``duration`` = uint32 secs + uint32 nsecs
  * 常量（``TYPE NAME=value``）不参与序列化，解析时常量直接回填

用法::

    from datatools.transform.ros1_parser import Ros1Schema

    # definition = MCAP schema.data（ros1msg 文本），root_type = schema.name
    schema = Ros1Schema(definition, root_type="livox_ros_driver2/CustomMsg")
    msg = schema.deserialize(data)          # -> dict

    # 或一次性函数
    from datatools.transform.ros1_parser import deserialize_ros1
    msg = deserialize_ros1(definition, data, root_type="sensor_msgs/Imu")

说明：本解析器是**通用兜底**，覆盖任意消息类型；对高频热路径（如逐帧点云）
仍建议走已优化的专用转换器。解析结果中 ``time``/``duration`` 为
``{"secs": int, "nsecs": int}``。
"""

from __future__ import annotations

import re
import struct
from dataclasses import dataclass, field as _dc_field
from typing import Any, Dict, List, Optional, Tuple


# ── 基础类型 → (struct 格式符, 字节数) ──
_PRIMITIVES: Dict[str, Tuple[str, int]] = {
    "bool": ("?", 1),
    "byte": ("b", 1),    # ROS1: byte == int8
    "char": ("B", 1),    # ROS1: char == uint8
    "int8": ("b", 1),
    "uint8": ("B", 1),
    "int16": ("h", 2),
    "uint16": ("H", 2),
    "int32": ("i", 4),
    "uint32": ("I", 4),
    "int64": ("q", 8),
    "uint64": ("Q", 8),
    "float32": ("f", 4),
    "float64": ("d", 8),
}
_TIME_TYPES = {"time", "duration"}
_SCALARS = set(_PRIMITIVES) | _TIME_TYPES | {"string"}

_SEP_RE = re.compile(r"^=+\s*$")
_MSG_RE = re.compile(r"^MSG:\s*(\S+)\s*$")


@dataclass
class Ros1Field:
    """一个字段（或常量）的类型描述。"""

    name: str
    base_type: str                 # 基础类型、time/duration、或消息类型名
    array: bool = False
    array_len: Optional[int] = None  # 定长数组长度；None 表示变长/有界
    is_constant: bool = False
    constant: str = ""


# ═══════════════════════════════════════════════════════════
# 定义文本解析
# ═══════════════════════════════════════════════════════════
def _parse_type(type_str: str) -> Tuple[str, bool, Optional[int]]:
    """``float64[9]`` → ('float64', True, 9)；``CustomPoint[]`` → ('CustomPoint', True, None)。"""
    if "[" not in type_str:
        return type_str.strip(), False, None
    base, _, tail = type_str.partition("[")
    base = base.strip()
    inside = tail.rstrip("]").strip()
    if inside == "" or inside.startswith("<="):
        return base, True, None  # 变长 / 有界变长
    try:
        return base, True, int(inside)
    except ValueError:
        return base, True, None


def _parse_fields(lines: List[str]) -> List[Ros1Field]:
    fields: List[Ros1Field] = []
    for raw in lines:
        # 去掉 '#' 注释
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        parts = line.split(None, 1)
        if len(parts) < 2:
            continue
        type_str, rest = parts[0], parts[1].strip()
        if "=" in rest:  # 常量: TYPE NAME=value
            name, _, value = rest.partition("=")
            base, arr, alen = _parse_type(type_str)
            fields.append(Ros1Field(
                name=name.strip(), base_type=base, array=arr, array_len=alen,
                is_constant=True, constant=value.strip(),
            ))
            continue
        base, arr, alen = _parse_type(type_str)
        fields.append(Ros1Field(name=rest, base_type=base, array=arr, array_len=alen))
    return fields


def parse_message_definitions(
    text: str, root_type: Optional[str] = None
) -> Tuple[Dict[str, List[Ros1Field]], Optional[List[Ros1Field]]]:
    """
    解析拼接的 ros1msg 定义文本。

    Returns:
        (defs, root_fields)
        - defs: {full_type_name: [Ros1Field, ...]}（含 MSG: 标注的各依赖）
        - root_fields: 首个（主）消息的字段列表
    """
    defs: Dict[str, List[Ros1Field]] = {}
    root_fields: Optional[List[Ros1Field]] = None

    cur_name = root_type          # 首个 section 的归属（主消息）
    cur_lines: List[str] = []

    for raw in text.splitlines():
        stripped = raw.strip()
        if _SEP_RE.match(stripped):
            if root_fields is None:
                root_fields = _parse_fields(cur_lines)
            elif cur_name:
                defs[cur_name] = _parse_fields(cur_lines)
            cur_name, cur_lines = None, []
            continue
        m = _MSG_RE.match(stripped)
        if m:
            cur_name, cur_lines = m.group(1), []
            continue
        cur_lines.append(raw)

    # 收尾最后一段
    if root_fields is None:
        root_fields = _parse_fields(cur_lines)
    elif cur_name:
        defs[cur_name] = _parse_fields(cur_lines)

    if root_type and root_fields is not None:
        defs[root_type] = root_fields
    return defs, root_fields


# ═══════════════════════════════════════════════════════════
# 反序列化
# ═══════════════════════════════════════════════════════════
class _Cursor:
    __slots__ = ("data", "off")

    def __init__(self, data: bytes) -> None:
        self.data = data
        self.off = 0

    def need(self, n: int) -> None:
        if self.off + n > len(self.data):
            raise ValueError(
                f"ROS1 数据不足: 需要 {n} 字节 @off={self.off}, 总长 {len(self.data)}"
            )


def _coerce_constant(f: Ros1Field) -> Any:
    v = f.constant
    if f.base_type == "bool":
        return v.lower() in ("1", "true")
    if f.base_type == "string":
        return v
    try:
        if f.base_type in ("float32", "float64"):
            return float(v)
        return int(v, 0)
    except ValueError:
        return v


class Ros1Schema:
    """某 ROS1 消息类型定义的解析器（可复用以解析多条消息）。"""

    def __init__(self, definition: str, root_type: Optional[str] = None):
        self.definition = definition
        self.root_type = root_type or "__root__"
        self.defs, root_fields = parse_message_definitions(definition, root_type)
        if root_fields is not None:
            self.defs.setdefault(self.root_type, root_fields)
        self._root_fields = self.defs.get(self.root_type)
        if self._root_fields is None:
            raise ValueError(f"定义文本中找不到根消息类型 '{self.root_type}'")

    # -- 类型名解析 --
    def _resolve(self, base: str, pkg: str) -> str:
        if base in _SCALARS:
            return base
        if base == "Header":
            return "std_msgs/Header"
        if "/" in base:
            return base
        cand = f"{pkg}/{base}" if pkg else base
        if cand in self.defs:
            return cand
        if base in self.defs:
            return base
        return cand

    def deserialize(self, data: bytes, type_name: Optional[str] = None) -> Dict[str, Any]:
        """将数据反序列化为嵌套 dict。"""
        t = type_name or self.root_type
        if t not in self.defs:
            raise ValueError(f"未知消息类型 '{t}'（定义中未提供）")
        return self._read_message(t, _Cursor(data))

    # -- 内部 --
    def _read_message(self, type_name: str, cur: _Cursor) -> Dict[str, Any]:
        fields = self.defs[type_name]
        pkg = type_name.split("/")[0] if "/" in type_name else ""
        out: Dict[str, Any] = {}
        for f in fields:
            if f.is_constant:
                out[f.name] = _coerce_constant(f)
                continue
            base = self._resolve(f.base_type, pkg)
            if f.array:
                n = f.array_len
                if n is None:  # 变长/有界：uint32 计数前缀
                    cur.need(4)
                    n = struct.unpack_from("<I", cur.data, cur.off)[0]
                    cur.off += 4
                out[f.name] = self._read_array(base, n, cur)
            else:
                out[f.name] = self._read_single(base, cur)
        return out

    def _read_array(self, base: str, n: int, cur: _Cursor) -> List[Any]:
        if base in _PRIMITIVES:
            fmt, size = _PRIMITIVES[base]
            cur.need(n * size)
            vals = struct.unpack_from(f"<{n}{fmt}", cur.data, cur.off)
            cur.off += n * size
            return list(vals)
        if base in _TIME_TYPES or base == "string":
            return [self._read_single(base, cur) for _ in range(n)]
        return [self._read_message(base, cur) for _ in range(n)]

    def _read_single(self, base: str, cur: _Cursor) -> Any:
        if base in _PRIMITIVES:
            fmt, size = _PRIMITIVES[base]
            cur.need(size)
            v = struct.unpack_from("<" + fmt, cur.data, cur.off)[0]
            cur.off += size
            return v
        if base == "string":
            cur.need(4)
            n = struct.unpack_from("<I", cur.data, cur.off)[0]
            cur.off += 4
            cur.need(n)
            s = cur.data[cur.off:cur.off + n].decode("utf-8", errors="replace")
            cur.off += n
            return s
        if base in _TIME_TYPES:
            cur.need(8)
            secs, nsecs = struct.unpack_from("<II", cur.data, cur.off)
            cur.off += 8
            return {"secs": secs, "nsecs": nsecs}
        return self._read_message(base, cur)


def deserialize_ros1(
    definition: str,
    data: bytes,
    root_type: Optional[str] = None,
    type_name: Optional[str] = None,
) -> Dict[str, Any]:
    """一次性便捷函数：解析定义并反序列化一条消息。"""
    return Ros1Schema(definition, root_type).deserialize(data, type_name)
