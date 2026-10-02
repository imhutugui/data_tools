"""
datatools.transform.rosmsg_defs — ROS msg 定义解析（ros2msg / ros1msg）+ 本地定义索引。

为什么需要这个模块
------------------
播放链路要做"任意 ROS 类型 → protobuf"的通用转换，前提是拿到任意类型的
**字段定义**。定义来源分三种，本模块统一整合：

1. **MCAP / ROS2**（``schema_encoding == "ros2msg"``）
   ``schema.data`` 携带主消息的 ros2msg 文本。嵌套类型以 ``pkg/Type`` 或
   ``pkg/msg/Type`` 形式引用，**依赖定义不一定内联** → 需到本地索引补。
2. **ROS1 bag**（``schema_encoding == "ros1msg"``）
   ``message_definition`` 是标准拼接格式：主消息在前，随后 ``=====`` 分隔、
   以 ``MSG: pkg/Type`` 标注的各依赖段（与 :mod:`ros1_parser` 处理的一致）。
3. **rosbag2 SQLite（.db3）**
   ⚠️ **不含定义文本**——``Rosbag2Source`` 里 ``schema_definition`` 恒为 ``b""``，
   只有 ``type`` 名。这条路只能靠 :class:`MsgFileIndex` 到本地 .msg 目录查。

字段布局差异（决定读法，务必分清）
---------------------------------
- ROS2（CDR）：有对齐 padding（4/8 字节），由 ``mcap_ros2._cdr.CdrReader``
  内部 ``_align`` 处理，**不要自己算偏移**。
- ROS1：**紧凑无对齐**，变长数组/string 前是 uint32 计数。
- ROS2 的 ``std_msgs/Header`` = ``Time{int32 sec, uint32 nanosec} + string frame_id``，
  **没有长度前缀**；ROS1 的 Header 多一个前导 ``uint32 seq``。

用法::

    from datatools.transform.rosmsg_defs import resolve_type

    tree = resolve_type("nav_msgs/msg/Odometry",
                        inline_definition=schema_text_or_None)
    if tree is not None:
        fields = tree.defs["nav_msgs/msg/Odometry"]
"""

from __future__ import annotations

import os
import re
from dataclasses import dataclass, field as _dc_field
from typing import Dict, Iterator, List, Optional, Tuple

# ROS2 基本类型 → 字节数（CDR 对齐用得上，同时也是"这是标量"的判据）
_PRIMITIVE_SIZES: Dict[str, int] = {
    "bool": 1,
    "byte": 1,    # ROS2 IDL: byte == octet == uint8（ROS1 里 byte 是 int8，语义不同）
    "char": 1,    # ROS2 IDL: char == uint8
    "int8": 1, "uint8": 1,
    "int16": 2, "uint16": 2,
    "int32": 4, "uint32": 4,
    "int64": 8, "uint64": 8,
    "float32": 4, "float64": 8,
}
_SCALARS = set(_PRIMITIVE_SIZES) | {"string"}
_TIME_TYPES = {"time", "duration"}

# 常量声明: ``TYPE NAME = value``（等号两侧可带空格）。
# ⚠️ 不能图省事用 ``"=" in line`` —— 有界数组 ``uint8[<=3] bounded_nums`` 里
#    就有等号，那样会把整个字段当成常量丢掉（丢一个字段 = 后续全部错位）。
_CONST_RE = re.compile(r"^\s*(\S+)\s+([A-Za-z_]\w*)\s*=\s*(.*?)\s*$")

BuiltinTime = "builtin_interfaces/msg/Time"
BuiltinDuration = "builtin_interfaces/msg/Duration"

_SEP_RE = re.compile(r"^=+\s*$")
_MSG_RE = re.compile(r"^MSG:\s*(\S+)\s*$")

# datatools/transform/rosmsg_defs.py → 仓库根 = 上溯三级
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
_PROJECT_ROOT = os.path.dirname(os.path.dirname(_THIS_DIR))
DEFAULT_MSG_ROOT = os.path.join(
    _PROJECT_ROOT, "proto", "interfaces", "msg_from_ros2"
)


@dataclass(frozen=True)
class RosMsgField:
    """一个字段（或常量）的类型描述。"""

    name: str
    base: str                              # 标量原名，或规范化后的消息类型名
    pkg: str = ""                          # 该字段所属消息的包名（供裸名解析）
    is_array: bool = False
    array_len: Optional[int] = None        # 定长数组长度；None = 变长/有界
    is_constant: bool = False
    constant: str = ""

    @property
    def is_message(self) -> bool:
        return not self.is_constant and self.base not in _SCALARS and self.base not in _TIME_TYPES

    @property
    def is_time(self) -> bool:
        return self.base in _TIME_TYPES or self.base in (BuiltinTime, BuiltinDuration)


# ROS2 仓库里 builtin_interfaces 常常不在本地 .msg 仓库中，但它又是几乎所有
# 消息的公共依赖（Header.stamp 就是它）。缺了它整棵类型树都会解不出来，
# 所以这里把它们作为**内置事实**写死。
#   ROS2 IDL: builtin_interfaces/Time     = int32 sec + uint32 nanosec
#             builtin_interfaces/Duration = int32 sec + uint32 nanosec
# 注意与 ROS1 的 time/duration 不同：ROS1 是 uint32 secs + uint32 nsecs，
# 且字段名是 secs/nsecs（走 Ros1Schema 那条路，与本常量无关）。
_BUILTIN_DEFS: Dict[str, List[RosMsgField]] = {
    BuiltinTime: [
        RosMsgField("sec", "int32", "builtin_interfaces"),
        RosMsgField("nanosec", "uint32", "builtin_interfaces"),
    ],
    BuiltinDuration: [
        RosMsgField("sec", "int32", "builtin_interfaces"),
        RosMsgField("nanosec", "uint32", "builtin_interfaces"),
    ],
}


# ═══════════════════════════════════════════════════════════
# 定义文本解析
# ═══════════════════════════════════════════════════════════
def _split_type(type_str: str) -> Tuple[str, bool, Optional[int]]:
    """``float64[9]`` → ('float64', True, 9)；``Pose[]`` → ('Pose', True, None)。"""
    if "[" not in type_str:
        return type_str.strip(), False, None
    base, _, tail = type_str.partition("[")
    inside = tail.rstrip("]").strip()
    if inside == "" or inside.startswith("<="):
        return base.strip(), True, None     # 变长 / 有界变长
    try:
        return base.strip(), True, int(inside)
    except ValueError:
        return base.strip(), True, None


def _parse_lines(lines: List[str], pkg: str = "") -> List[RosMsgField]:
    """
    把一段定义文本解析成字段列表（跳过注释与空行）。

    两处 ⚠️ 都是踩过的坑：

    1. **默认值语法**：``float64 x 0``（geometry_msgs/Quaternion.msg 就是这种写法）。
       默认值是空格分隔的第三列，**不是字段名的一部分**——把它算进字段名会
       得到 ``"x 0"``，proto 里查不到该字段，值被静默丢弃。
    2. **常量不能用 ``"=" in line`` 判断**：有界数组 ``uint8[<=3] bounded_nums``
       里就有 ``=``，会被误判成常量而整行丢掉。必须用正则保证 ``=`` 是紧跟在
       标识符后面的赋值。
    """
    out: List[RosMsgField] = []
    for raw in lines:
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue

        m = _CONST_RE.match(line)
        if m:                                        # 常量: TYPE NAME=value
            b, arr, alen = _split_type(m.group(1))
            out.append(RosMsgField(m.group(2), b, pkg, arr, alen,
                                   True, m.group(3).strip()))
            continue

        parts = line.split()
        if len(parts) < 2:
            continue
        b, arr, alen = _split_type(parts[0])
        # 有界字符串 `string<=10 name`：ROS 里等价普通 string
        if b.startswith("string<"):
            b = "string"
        # parts[2:] 是默认值，忽略
        out.append(RosMsgField(parts[1], b, pkg, arr, alen))
    return out


def split_definition_sections(text: str) -> List[Tuple[Optional[str], List[str]]]:
    """
    按 ``=====`` / ``MSG: xxx`` 切分 ROS1 拼接格式的定义文本。

    ROS2 的 ros2msg（无分隔符）会退化为单段 ``(None, lines)``。

    Returns:
        [(type_name_or_None, lines), ...]，第一段是主消息。
    """
    sections: List[Tuple[Optional[str], List[str]]] = []
    cur_name: Optional[str] = None
    cur_lines: List[str] = []

    for raw in text.splitlines():
        stripped = raw.strip()
        if _SEP_RE.match(stripped):
            sections.append((cur_name, cur_lines))
            cur_name, cur_lines = None, []
            continue
        m = _MSG_RE.match(stripped)
        if m:
            sections.append((cur_name, cur_lines))
            cur_name, cur_lines = m.group(1), []
            continue
        cur_lines.append(raw)

    sections.append((cur_name, cur_lines))
    return [(n, ls) for n, ls in sections if ls]


# ═══════════════════════════════════════════════════════════
# 类型名规范化
# ═══════════════════════════════════════════════════════════
def normalize_ref(base: str, cur_pkg: str = "") -> str:
    """
    把定义里写的类型引用规范化成 ``<pkg>/msg/<Type>``。

    ``Header``                → ``std_msgs/msg/Header``（ROS 惯例：裸 Header 即 std_msgs）
    ``std_msgs/Header``       → ``std_msgs/msg/Header``
    ``sensor_msgs/msg/Imu``   → 原样
    ``builtin_interfaces/Time``→ ``builtin_interfaces/msg/Time``
    标量 / time / duration 原样返回。
    """
    if base in _SCALARS or base in _TIME_TYPES:
        return base
    if base == "Header":
        return "std_msgs/msg/Header"
    if base in ("Time", "Duration"):
        return f"builtin_interfaces/msg/{base}"
    if base.startswith("builtin_interfaces/") and "/msg/" not in base:
        tail = base.partition("/")[2]
        return f"builtin_interfaces/msg/{tail}"
    if "/msg/" in base:
        return base
    if "/" in base:
        pkg, _, typ = base.partition("/")
        return f"{pkg}/msg/{typ}"
    if cur_pkg:
        return f"{cur_pkg}/msg/{base}"
    return base


def type_to_pkg(type_name: str) -> str:
    """``nav_msgs/msg/Odometry`` → ``nav_msgs``。"""
    return type_name.split("/")[0] if "/" in type_name else ""


# ═══════════════════════════════════════════════════════════
# 本地 .msg 索引（db3 / 定义缺失时的兜底来源）
# ═══════════════════════════════════════════════════════════
class MsgFileIndex:
    """
    扫描本地 .msg 仓库，建立 ``{<pkg>/msg/<Type>: List[RosMsgField]}`` 索引。

    目录形如 ``msg_from_ros2/common_interfaces/nav_msgs/msg/Odometry.msg``：
    中间层的 ``common_interfaces`` 不是包名，**取路径末三段**才是规范类型名。
    """

    def __init__(self, root: str = DEFAULT_MSG_ROOT):
        self.root = root
        self._defs: Dict[str, List[RosMsgField]] = {}
        self._loaded = False

    # -- 加载 --
    def load(self) -> "MsgFileIndex":
        if self._loaded:
            return self
        self._loaded = True
        if not os.path.isdir(self.root):
            # 目录不存在也要注入内置定义：.msg 语料是外部克隆物，新克隆的
            # 仓库里没有它，但 builtin_interfaces 是**内置事实**，缺了它
            # 整棵依赖 Header/Time 的类型树都解不出来。
            self._inject_builtins()
            return self

        for dirpath, _dirnames, filenames in os.walk(self.root):
            if not dirpath.replace("\\", "/").endswith("/msg"):
                continue
            pkg = os.path.basename(os.path.dirname(dirpath))
            for fn in filenames:
                if not fn.endswith(".msg"):
                    continue
                typ = fn[:-4]
                full = f"{pkg}/msg/{typ}"
                if full in self._defs:
                    continue
                try:
                    with open(os.path.join(dirpath, fn), "r", encoding="utf-8",
                              errors="replace") as f:
                        lines = f.read().splitlines()
                except OSError:
                    continue
                self._defs[full] = _parse_lines(lines, pkg)
        # 兜底注入：builtin_interfaces 通常是 .msg 仓库里缺的那一块
        self._inject_builtins()
        return self

    def _inject_builtins(self) -> None:
        """注入内置类型定义（不覆盖已有的）。"""
        for full, fields in _BUILTIN_DEFS.items():
            self._defs.setdefault(full, list(fields))

    # -- 查询 --
    def get(self, type_name: str) -> Optional[List[RosMsgField]]:
        self.load()
        return self._defs.get(type_name)

    def has(self, type_name: str) -> bool:
        return self.get(type_name) is not None

    def known_types(self) -> List[str]:
        self.load()
        return sorted(self._defs)

    @property
    def size(self) -> int:
        self.load()
        return len(self._defs)


_default_index: Optional[MsgFileIndex] = None


def get_default_index() -> MsgFileIndex:
    """进程级共享的本地索引（懒加载一次）。"""
    global _default_index
    if _default_index is None:
        _default_index = MsgFileIndex()
    return _default_index.load()


# ═══════════════════════════════════════════════════════════
# 完整类型树
# ═══════════════════════════════════════════════════════════
@dataclass
class TypeTree:
    """一个根类型及其全部依赖的定义集合（拓扑序已排好）。"""

    root: str                                       # 规范化的根类型名
    defs: Dict[str, List[RosMsgField]] = _dc_field(default_factory=dict)
    order: List[str] = _dc_field(default_factory=list)   # 拓扑序：依赖在前

    def fields(self, type_name: Optional[str] = None) -> List[RosMsgField]:
        return self.defs.get(type_name or self.root, [])


def _parse_inline(text: str, root_type: str) -> Dict[str, List[RosMsgField]]:
    """把一段拼接/扁平定义文本解析成 {规范类型名: fields}。"""
    defs: Dict[str, List[RosMsgField]] = {}
    sections = split_definition_sections(text)
    if not sections:
        return defs

    for i, (name, lines) in enumerate(sections):
        if name is None:
            canonical = root_type if i == 0 else None
        else:
            canonical = normalize_ref(name)
        if canonical is None:
            continue
        defs[canonical] = _parse_lines(lines, type_to_pkg(canonical))

    if root_type not in defs:
        # ROS2 扁平格式：文本全是主消息，没有 MSG: 段
        first_name, first_lines = sections[0]
        if first_name is None:
            defs[root_type] = _parse_lines(first_lines, type_to_pkg(root_type))
    return defs


def resolve_type(
    root_type: str,
    inline_definition: Optional[str] = None,
    index: Optional[MsgFileIndex] = None,
) -> Optional[TypeTree]:
    """
    解析根类型，并递归拉取全部依赖定义。

    Args:
        root_type:          规范类型名，如 ``nav_msgs/msg/Odometry``。
        inline_definition:  容器内嵌定义文本（MCAP schema.data / ROS1
                            message_definition）。没有（db3）时传 None。
        index:              本地 .msg 索引，缺省用 :func:`get_default_index`。

    Returns:
        TypeTree，或 None（根类型连本地索引里都找不到 → 调用方应跳过该 topic）。
    """
    canonical = normalize_ref(root_type)
    idx = index or get_default_index()

    defs: Dict[str, List[RosMsgField]] = {}
    if inline_definition:
        defs.update(_parse_inline(inline_definition, canonical))

    if canonical not in defs:
        # PARTIAL: 依赖本地 .msg 仓库
        local = idx.get(canonical)
        if local is None:
            return None
        defs[canonical] = local

    # BFS 依赖闭包。深度上限防御自引用（ROS msg 不允许递归，但坏数据要挡住）
    order: List[str] = []
    seen = {canonical}
    queue = [canonical]
    guard = 0
    while queue and guard < 512:
        guard += 1
        cur = queue.pop(0)
        cur_pkg = type_to_pkg(cur)
        for f in defs.get(cur, []):
            if f.is_constant or not f.is_message:
                continue
            dep = normalize_ref(f.base, cur_pkg)
            f_base_type = _SCALARS
            if dep in seen:
                continue
            seen.add(dep)
            subs = None
            if inline_definition and dep in defs:
                subs = defs[dep]
            if subs is None:
                subs = idx.get(dep)
            if subs is None:
                continue                      # 依赖缺失 → 放弃整棵树（宁可不转也不错
                                              # 位：后续字段的偏移量会全错）
            defs[dep] = subs
            queue.append(dep)
            order.append(dep)
            del f_base_type

    order.append(canonical)
    return TypeTree(root=canonical, defs=defs, order=order)


def iter_scalar_names() -> Iterator[str]:
    """遍历所有标量与内置类型名（供上层做类型分派）。"""
    yield from sorted(_SCALARS)
    yield from sorted(_TIME_TYPES)
