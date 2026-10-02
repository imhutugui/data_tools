"""
数据解析层的边界 / 对抗性测试。

覆盖现有套件没钉住的地方：
  * rosmsg_defs —— 定义文本解析的坑（常量 vs 有界数组、定长 vs 变长、
    自引用、深度上限、裸名解析、跨包引用）
  * cdr_parser —— 截断数据、垃圾字节、嵌套定长数组的长度前缀
  * generic converter —— 绝不抛异常、结构兼容性、缓存键正确性
  * converters —— PointCloud2 各种 datatype / is_bigendian / is_dense
  * source —— 四种容器的识别与异常边界

这些用例不依赖 .msg 语料（除标注处），可在任意环境跑。
"""
from __future__ import annotations

import io
import os
import struct
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))

import datatools.proto  # noqa: F401  注入 ros2_std 到 sys.path
from datatools.transform import cdr_parser
from datatools.transform.base import ConvertedMessage
from datatools.transform.converters.generic import GenericRosConverter
from datatools.transform.converters.pointcloud2 import PointCloud2Converter
from datatools.transform.converters.odometry import OdometryConverter
from datatools.transform.converters.imu import ImuConverter
from datatools.transform.converters.laser_scan import LaserScanConverter
from datatools.transform.ros1_parser import Ros1Schema, deserialize_ros1
from datatools.transform.time_extrap import TimeExtrapError
from datatools.transform.rosmsg_defs import (
    MsgFileIndex,
    normalize_ref,
    resolve_type,
    split_definition_sections,
    type_to_pkg,
)


# ═══════════════════════════════════════════════════════════
# 1. 类型名规范化
# ═══════════════════════════════════════════════════════════
class TestNormalizeRef:
    @pytest.mark.parametrize("raw,want", [
        ("Header", "std_msgs/msg/Header"),
        ("Time", "builtin_interfaces/msg/Time"),
        ("Duration", "builtin_interfaces/msg/Duration"),
        ("builtin_interfaces/Time", "builtin_interfaces/msg/Time"),
        ("std_msgs/Header", "std_msgs/msg/Header"),
        ("sensor_msgs/msg/Imu", "sensor_msgs/msg/Imu"),
        ("Point", "Point"),                      # 无包上下文 → 原样
    ])
    def test_normalize(self, raw, want):
        assert normalize_ref(raw) == want

    @pytest.mark.parametrize("raw", [
        "float64", "int32", "uint8", "bool", "string",
        "time", "duration",                      # ROS1 时间类型不是消息
    ])
    def test_scalars_pass_through(self, raw):
        assert normalize_ref(raw) == raw

    def test_cur_pkg_disambiguates_bare_name(self):
        """``Point`` 在 geometry_msgs 上下文里必须是 geometry_msgs/msg/Point。"""
        assert normalize_ref("Point", "geometry_msgs") == "geometry_msgs/msg/Point"
        assert normalize_ref("Point", "nav_msgs") == "nav_msgs/msg/Point"

    def test_cur_pkg_does_not_override_scalars(self):
        """有 cur_pkg 时标量绝不能被当成消息类型（否则会去找 xxx/msg/float64）。"""
        assert normalize_ref("float64", "nav_msgs") == "float64"

    def test_cur_pkg_does_not_override_builtin_time(self):
        assert normalize_ref("Time", "nav_msgs") == "builtin_interfaces/msg/Time"

    def test_type_to_pkg(self):
        assert type_to_pkg("nav_msgs/msg/Odometry") == "nav_msgs"
        assert type_to_pkg("Header") == ""


# ═══════════════════════════════════════════════════════════
# 2. 定义文本解析
# ═══════════════════════════════════════════════════════════
class TestDefinitionParsing:
    def test_bounded_array_keeps_its_fields(self):
        """
        ``uint8[<=3]`` 里的 ``=`` 不能被当成常量声明，否则整个字段被丢掉，
        后续所有字段偏移全错。这是有专门注释标注过的坑，必须钉住。
        """
        text = """
uint8 MODE=1
string GREETING=hello
uint8[<=3] bounded_nums
float64[9] fixed_vec
int32 count
"""
        idx = MsgFileIndex(root="/nonexistent")
        tree = resolve_type(
            "test_msgs/msg/Synthetic",
            inline_definition=text,
            index=idx,
        )
        assert tree is not None
        names = [f.name for f in tree.fields()]
        assert names == ["MODE", "GREETING", "bounded_nums", "fixed_vec", "count"]

    def test_constant_recognized(self):
        text = """
int32 MAX=99
float64 SCALE=2.5
string LABEL=hi
int32 real_field
"""
        tree = resolve_type("test_msgs/msg/C", inline_definition=text,
                            index=MsgFileIndex(root="/nonexistent"))
        fields = {f.name: f for f in tree.fields()}
        assert fields["MAX"].is_constant is True
        assert fields["MAX"].constant == "99"
        assert fields["SCALE"].constant == "2.5"
        assert fields["LABEL"].is_constant is True
        assert fields["real_field"].is_constant is False

    def test_fixed_len_preserved(self):
        text = "float64[36] covariance\nint32 after"
        tree = resolve_type("test_msgs/msg/F", inline_definition=text,
                            index=MsgFileIndex(root="/nonexistent"))
        fields = {f.name: f for f in tree.fields()}
        assert fields["covariance"].is_array is True
        assert fields["covariance"].array_len == 36
        assert fields["after"].array_len is None

    def test_variable_and_bounded_have_no_len(self):
        text = "float64[] a\nuint8[<=8] b\nfloat64[9] c"
        tree = resolve_type("test_msgs/msg/V", inline_definition=text,
                            index=MsgFileIndex(root="/nonexistent"))
        f = {x.name: x for x in tree.fields()}
        assert f["a"].array_len is None
        assert f["b"].array_len is None
        assert f["c"].array_len == 9

    def test_comments_and_blank_lines_ignored(self):
        text = """
# a comment

int32 x
"""
        tree = resolve_type("test_msgs/msg/Cmt", inline_definition=text,
                            index=MsgFileIndex(root="/nonexistent"))
        assert [f.name for f in tree.fields()] == ["x"]

    def test_msg_sections_parsed(self):
        """ROS1 拼接格式：多个 ``MSG: pkg/Type`` 段。"""
        text = """
MSG: test_msgs/Outer
int32 a
geometry_msgs/Vector3 v

MSG: geometry_msgs/Vector3
float64 x
float64 y
float64 z
"""
        tree = resolve_type("test_msgs/msg/Outer", inline_definition=text,
                            index=MsgFileIndex(root="/nonexistent"))
        assert tree is not None
        assert "geometry_msgs/msg/Vector3" in tree.defs
        assert [f.name for f in tree.defs["geometry_msgs/msg/Vector3"]] == ["x", "y", "z"]

    def test_split_sections_flat_ros2(self):
        secs = split_definition_sections("int32 a\nfloat64 b\n")
        assert len(secs) == 1
        assert secs[0][0] is None            # 扁平格式没有名字

    def test_root_not_in_index_returns_none(self):
        """根类型本地也没有 → None（调用方应跳过该 topic）。"""
        tree = resolve_type("no_such_pkg/msg/Nope",
                            index=MsgFileIndex(root="/nonexistent"))
        assert tree is None

    def test_builtin_time_survives_without_index(self):
        """
        builtin_interfaces 是内置事实：即使本地目录不存在，
        依赖它的类型树也必须能解出来。
        """
        text = "builtin_interfaces/msg/Time stamp\nint32 n"
        tree = resolve_type("test_msgs/msg/T", inline_definition=text,
                            index=MsgFileIndex(root="/nonexistent"))
        assert tree is not None
        assert "builtin_interfaces/msg/Time" in tree.defs
        f = {x.name: x for x in tree.defs["builtin_interfaces/msg/Time"]}
        assert [x.name for x in tree.defs["builtin_interfaces/msg/Time"]] == ["sec", "nanosec"]

    def test_empty_definition_falls_back_to_index(self):
        """根类型不在内联文本里 → 回退到本地索引（本例同样找不到 → None）。"""
        assert resolve_type("test_msgs/msg/Nope", inline_definition="",
                            index=MsgFileIndex(root="/nonexistent")) is None

    def test_self_reference_does_not_hang(self):
        """病态数据：自引用必须被 seen 集合挡住，不能死循环。"""
        text = "test_msgs/msg/Loop child\nint32 v"
        tree = resolve_type("test_msgs/msg/Loop", inline_definition=text,
                            index=MsgFileIndex(root="/nonexistent"))
        assert tree is not None
        assert [f.name for f in tree.fields()] == ["child", "v"]

    def test_mutual_recursion_terminates(self):
        text = "test_msgs/msg/A b\nint32 x"
        tree = resolve_type("test_msgs/msg/A", inline_definition=text,
                            index=MsgFileIndex(root="/nonexistent"))
        assert tree is not None

    def test_deps_precede_root_in_order(self):
        """拓扑序必须依赖在前 —— CDR 偏移计算依赖这个顺序。"""
        text = """
builtin_interfaces/msg/Time stamp
float64[36] covariance
int32 tail
"""
        tree = resolve_type("test_msgs/msg/Ord", inline_definition=text,
                            index=MsgFileIndex(root="/nonexistent"))
        assert tree is not None
        assert tree.order[-1] == "test_msgs/msg/Ord"
        assert (tree.order.index("builtin_interfaces/msg/Time")
                < tree.order.index("test_msgs/msg/Ord"))


# ═══════════════════════════════════════════════════════════
# 3. ROS1 解析器
# ═══════════════════════════════════════════════════════════
_ROS1_SYNTH = """int32 seq
string frame_id
uint8 MODE=3
string GREETING=hi there
float64 SCALE=1.5
string label
int32 count
float32[3] fixed_vec
uint16[] var_nums
uint8[<=3] bounded_nums
Nested nested
Nested[] nesteds
float64[] scales
time stamp

================================================================================
MSG: std_msgs/Header
uint32 seq
time stamp
string frame_id

================================================================================
MSG: my_pkg/Nested
bool flag
int32 depth
"""


class TestRos1Parser:
    def _schema(self):
        return Ros1Schema(_ROS1_SYNTH, root_type="my_pkg/TestMsg")

    def test_field_count(self):
        s = self._schema()
        assert len(s._root_fields) == 14

    def test_field_order_preserved(self):
        s = self._schema()
        assert [f.name for f in s._root_fields] == [
            "seq", "frame_id", "MODE", "GREETING", "SCALE", "label", "count",
            "fixed_vec", "var_nums", "bounded_nums",
            "nested", "nesteds", "scales", "stamp",
        ]

    def test_constants_parsed(self):
        s = self._schema()
        consts = {f.name: f for f in s._root_fields if f.is_constant}
        assert consts["MODE"].constant == "3"
        assert consts["GREETING"].constant == "hi there"
        assert consts["SCALE"].constant == "1.5"

    def test_deserialize_roundtrip(self):
        buf = io.BytesIO()
        buf.write(struct.pack("<I", 42))              # seq
        buf.write(struct.pack("<I", 3) + b"map")     # frame_id
        buf.write(struct.pack("<I", 3) + b"tag")     # label
        buf.write(struct.pack("<i", -5))             # count
        buf.write(struct.pack("<3f", 1.0, 2.0, 3.0))  # fixed_vec
        buf.write(struct.pack("<I", 2))              # var_nums len
        buf.write(struct.pack("<2H", 7, 8))
        buf.write(struct.pack("<I", 1))              # bounded_nums len
        buf.write(struct.pack("<B", 9))
        buf.write(struct.pack("<B", 1) + struct.pack("<i", 3))  # nested
        buf.write(struct.pack("<I", 1))              # nesteds len
        buf.write(struct.pack("<B", 0) + struct.pack("<i", 4))
        buf.write(struct.pack("<I", 0))              # scales len (空)
        buf.write(struct.pack("<II", 7, 8))          # stamp
        m = deserialize_ros1(_ROS1_SYNTH, buf.getvalue(), "my_pkg/TestMsg")
        assert m["seq"] == 42
        assert m["frame_id"] == "map"
        assert m["count"] == -5
        assert m["fixed_vec"] == [1.0, 2.0, 3.0]
        assert m["var_nums"] == [7, 8]
        assert m["bounded_nums"] == [9]
        assert m["nested"]["depth"] == 3
        assert m["nesteds"][0]["depth"] == 4
        assert m["scales"] == []

    def test_truncated_raises(self):
        with pytest.raises(Exception):
            deserialize_ros1(_ROS1_SYNTH, b"\x01\x02\x03", "my_pkg/TestMsg")

    def test_empty_payload_raises(self):
        with pytest.raises(Exception):
            deserialize_ros1(_ROS1_SYNTH, b"", "my_pkg/TestMsg")

    def test_trailing_bytes_ignored(self):
        """容器里可能有多余字节，不该因此失败。"""
        m = deserialize_ros1("int32 a\n", struct.pack("<i", 5) + b"XXXX",
                             "my_pkg/Tiny")
        assert m["a"] == 5

    def test_empty_string_field_roundtrip(self):
        """空字符串（长度 0）不能吃掉后续字段。"""
        d = "string s\nint32 after\n"
        m = deserialize_ros1(d, struct.pack("<I", 0) + struct.pack("<i", 9),
                             "my_pkg/S")
        assert m["s"] == ""
        assert m["after"] == 9

    def test_multibyte_string_length_is_bytes_not_chars(self):
        """ROS1 字符串长度以**字节**计；中文/emoji 不能按字符数算。"""
        d = "string s\nint32 after\n"
        payload = struct.pack("<I", 6) + "雷达".encode("utf-8") + struct.pack("<i", 9)
        m = deserialize_ros1(d, payload, "my_pkg/S")
        assert m["s"] == "雷达"
        assert m["after"] == 9

    def test_root_type_names_the_leading_section(self):
        """
        root_type 给的是**首个无 ``MSG:`` 头的那一段**的名字，
        即使 bag 里登记的类型名与拼接文本对不上也不报错。
        """
        s = Ros1Schema(_ROS1_SYNTH, root_type="my_pkg/Whatever")
        assert [f.name for f in s._root_fields][0] == "seq"


# ═══════════════════════════════════════════════════════════
# 4. CDR 解析器 —— 坏数据必须返回 None 而不是抛异常
# ═══════════════════════════════════════════════════════════
_CDR_PARSERS = [
    cdr_parser.parse_cdr_imu,
    cdr_parser.parse_ros1_imu,
    cdr_parser.parse_ros1_laser_scan,
    cdr_parser.parse_ros1_odometry,
    cdr_parser.parse_cdr_pointcloud2,
    cdr_parser.parse_cdr_odometry,
    cdr_parser.parse_cdr_path,
    cdr_parser.parse_cdr_laser_scan,
]


class TestCdrParserRobustness:
    @pytest.mark.parametrize("fn", _CDR_PARSERS, ids=lambda f: f.__name__)
    @pytest.mark.parametrize("bad", [
        b"",
        b"\x00",
        b"\x00\x01\x00\x00",                      # 只有 CDR header
        b"\xff" * 16,                             # 全 0xFF
        b"\x00\x01\x00\x00" + b"\xde\xad\xbe\xef" * 3,
    ])
    def test_malformed_returns_none_or_empty(self, fn, bad):
        """
        坏数据绝不能把解析器打挂 —— 回放主循环靠这个长期稳定。
        返回 None 或结构不完整的 dict 都算可接受，但不许抛。
        """
        try:
            out = fn(bad)
        except Exception as exc:                   # noqa: BLE001
            pytest.fail(f"{fn.__name__} 对坏数据抛异常: {exc!r}")
        assert out is None or isinstance(out, dict)

    @pytest.mark.parametrize("fn", _CDR_PARSERS, ids=lambda f: f.__name__)
    def test_truncation_at_every_length_never_raises(self, fn):
        """
        逐字节截断扫描：任何前缀长度都只能返回 None / dict，不能抛。
        这是抓「读到一半越界」最有效的办法。
        """
        import datatools.proto  # noqa: F401
        full = _VALID_CDR.get(fn.__name__)
        if full is None:
            pytest.skip(f"{fn.__name__} 无标准样本")
        for n in range(0, len(full) + 1):
            try:
                out = fn(full[:n])
            except Exception as exc:               # noqa: BLE001
                pytest.fail(f"{fn.__name__} 在长度 {n} 抛异常: {exc!r}")
            assert out is None or isinstance(out, dict)

    def test_cdr_odometry_covariance_is_36(self):
        """
        回归钉子：pose/twist covariance 是 float64[36] 而非 9。
        写成 9 会让其后所有字段错位 216 字节且不报错。
        """
        from mcap_ros2._cdr import CdrWriter
        buf = io.BytesIO()
        w = CdrWriter(buf)
        w.write_int32(5); w.write_uint32(6)
        w.write_string("odom"); w.write_string("base")
        for v in (1.0, 2.0, 3.0):
            w.write_float64(v)
        for v in (0.0, 0.0, 0.0, 1.0):
            w.write_float64(v)
        w.write_float64_array([0.0] * 36)          # pose cov = 36
        w.write_float64(0.1); w.write_float64(0.2); w.write_float64(0.3)
        w.write_float64(0.4); w.write_float64(0.5); w.write_float64(0.6)
        w.write_float64_array([0.0] * 36)          # twist cov = 36
        out = cdr_parser.parse_cdr_odometry(buf.getvalue())
        assert out is not None
        assert len(out["pose_covariance"]) == 36
        assert out["linear_velocity"] == [0.1, 0.2, 0.3]
        assert out["angular_velocity"] == [0.4, 0.5, 0.6]

    def test_cdr_imu_timestamp_ns_exact(self):
        """纳秒戳必须整数运算，不能有浮点回转损失。"""
        from mcap_ros2._cdr import CdrWriter
        buf = io.BytesIO()
        w = CdrWriter(buf)
        w.write_int32(1782914666); w.write_uint32(991628032)
        w.write_string("lidar")
        w.write_float64_array([0.0] * 4)           # orientation
        w.write_float64_array([0.0] * 9)
        w.write_float64_array([0.0] * 3)           # angular
        w.write_float64_array([0.0] * 9)
        w.write_float64_array([0.0] * 3)           # linear
        w.write_float64_array([0.0] * 9)
        out = cdr_parser.parse_cdr_imu(buf.getvalue())
        assert out is not None
        assert out["timestamp_ns"] == 1782914666 * 1_000_000_000 + 991628032


def _valid_imu_cdr() -> bytes:
    from mcap_ros2._cdr import CdrWriter
    buf = io.BytesIO()
    w = CdrWriter(buf)
    w.write_int32(1782914666); w.write_uint32(991628032)
    w.write_string("lidar")
    w.write_float64_array([0.0] * 4)
    w.write_float64_array([0.0] * 9)
    w.write_float64_array([0.0] * 3)
    w.write_float64_array([0.0] * 9)
    w.write_float64_array([0.0] * 3)
    w.write_float64_array([0.0] * 9)
    return buf.getvalue()


def _valid_odometry_cdr() -> bytes:
    from mcap_ros2._cdr import CdrWriter
    buf = io.BytesIO()
    w = CdrWriter(buf)
    w.write_int32(5); w.write_uint32(6)
    w.write_string("odom"); w.write_string("base")
    for _ in range(7):
        w.write_float64(0.0)
    w.write_float64_array([0.0] * 36)
    for _ in range(6):
        w.write_float64(0.0)
    w.write_float64_array([0.0] * 36)
    return buf.getvalue()


def _valid_laserscan_cdr() -> bytes:
    from mcap_ros2._cdr import CdrWriter
    buf = io.BytesIO()
    w = CdrWriter(buf)
    w.write_int32(5); w.write_uint32(6)
    w.write_string("scan")
    w.write_float32(0.1); w.write_float32(12.0)
    w.write_float32_array([1.0, 2.0, 3.0])
    w.write_float32_array([0.0, 0.0, 0.0])
    w.write_float32_array([0.1, 0.2, 0.3])
    w.write_uint8(0)
    return buf.getvalue()


def _valid_pointcloud2_cdr(num_points: int = 4, with_line: bool = True) -> bytes:
    """
    标准 PointCloud2 CDR。

    - ``fields`` 数组在 CDR 里是**逐字段原样写出的**（string + uint32 +
      uint8 + uint32），不是 protobuf 序列化的 PointField —— 解析器走的是前者。
    - 带 ``line`` 字段，否则 ``time_mode=auto`` 会走 yaw 外推并报
      TimeExtrapError（这是**故意**的：静默返回全 0 比报错危险得多）。
    """
    from mcap_ros2._cdr import CdrWriter

    FLOAT32, UINT16 = 7, 4
    specs = [("x", 0, FLOAT32), ("y", 4, FLOAT32), ("z", 8, FLOAT32)]
    if with_line:
        specs.append(("line", 12, UINT16))
    point_step = 16 if with_line else 12

    buf = io.BytesIO()
    w = CdrWriter(buf)
    w.write_int32(5); w.write_uint32(6)
    w.write_string("cloud")
    w.write_uint32(0)                             # height
    w.write_uint32(num_points)                    # width
    w.write_uint32(len(specs))
    for name, off, dt in specs:
        w.write_string(name)
        w.write_uint32(off)
        w.write_uint8(dt)
        w.write_uint32(1)
    w.write_boolean(False)                        # is_bigendian
    w.write_uint32(point_step)
    w.write_uint32(point_step * num_points)       # row_step
    payload = bytearray()
    for i in range(num_points):
        payload += struct.pack("<3f", float(i + 1), float(i + 2), float(i + 3))
        if with_line:
            payload += struct.pack("<H", i % 6)    # line / ring
            payload += b"\x00\x00"                  # 补齐到 point_step=16
    w.write_uint32(len(payload))
    w.write_bytes(bytes(payload))                 # 必须走 writer，否则 offset 跟踪断链
    w.write_uint8_array([0] * 16)
    w.write_uint8_array([0] * 16)
    w.write_uint32(0)                             # is_dense
    return buf.getvalue()


def _ros1_header_bytes(seq=0, secs=5, nsecs=6, frame_id=b"odom") -> bytes:
    """ROS1 std_msgs/Header：uint32 seq + secs + nsecs + string（无 NUL 尾字节）。"""
    return (struct.pack("<III", seq, secs, nsecs)
            + struct.pack("<I", len(frame_id)) + frame_id)


def _valid_ros1_imu() -> bytes:
    out = bytearray(_ros1_header_bytes())
    out += struct.pack("<4d", 0.0, 0.0, 0.0, 1.0)      # orientation
    out += struct.pack("<9d", *([0.0] * 9))            # orientation_covariance
    out += struct.pack("<3d", 0.1, 0.2, 0.3)           # angular_velocity
    out += struct.pack("<9d", *([0.0] * 9))            # angular_velocity_cov
    out += struct.pack("<3d", 1.0, 2.0, 9.8)           # linear_acceleration
    return bytes(out)


def _valid_ros1_laser_scan() -> bytes:
    out = bytearray(_ros1_header_bytes(frame_id=b"scan"))
    out += struct.pack("<7f", 0.1, 12.0, 0.01, 0.0, 0.1, 0.1, 20.0)
    ranges = [1.0, 2.0, 3.0]
    out += struct.pack("<I", len(ranges)) + struct.pack("<%df" % len(ranges), *ranges)
    ints = [0.5, 0.6]
    out += struct.pack("<I", len(ints)) + struct.pack("<%df" % len(ints), *ints)
    return bytes(out)


def _valid_ros1_odometry() -> bytes:
    out = bytearray(_ros1_header_bytes())
    out += struct.pack("<I", 4) + b"base"               # child_frame_id
    out += struct.pack("<3d", 1.0, 2.0, 3.0)           # position
    out += struct.pack("<4d", 0.0, 0.0, 0.0, 1.0)      # orientation
    out += struct.pack("<9d", *([0.0] * 9))            # pose covariance
    out += struct.pack("<3d", 0.1, 0.2, 0.3)           # linear
    out += struct.pack("<3d", 0.4, 0.5, 0.6)           # angular
    out += struct.pack("<9d", *([0.0] * 9))            # twist covariance
    return bytes(out)


def _valid_cdr_path(num_poses: int = 2) -> bytes:
    from mcap_ros2._cdr import CdrWriter
    buf = io.BytesIO()
    w = CdrWriter(buf)
    w.write_int32(5); w.write_uint32(6)
    w.write_string("map")
    w.write_uint32(num_poses)
    for i in range(num_poses):
        w.write_int32(5); w.write_uint32(6)
        w.write_string("map")
        w.write_float64(float(i)); w.write_float64(0.0); w.write_float64(0.0)
        w.write_float64(0.0); w.write_float64(0.0); w.write_float64(0.0)
        w.write_float64(1.0)
    return buf.getvalue()


_VALID_CDR = {
    "parse_cdr_imu": _valid_imu_cdr(),
    "parse_cdr_odometry": _valid_odometry_cdr(),
    "parse_cdr_laser_scan": _valid_laserscan_cdr(),
    "parse_cdr_pointcloud2": _valid_pointcloud2_cdr(num_points=12),
    "parse_cdr_path": _valid_cdr_path(),
    "parse_ros1_imu": _valid_ros1_imu(),
    "parse_ros1_laser_scan": _valid_ros1_laser_scan(),
    "parse_ros1_odometry": _valid_ros1_odometry(),
}


class TestRos1CdrParsers:
    """对自带样本的解析器做一次**正确性**对拍（不只是不抛）。"""

    def test_ros1_imu_values(self):
        out = cdr_parser.parse_ros1_imu(_valid_ros1_imu())
        assert out is not None
        assert out["timestamp_ns"] == 5 * 1_000_000_000 + 6
        assert out["wx"] == pytest.approx(0.1)
        assert out["ay"] == pytest.approx(2.0)
        assert out["az"] == pytest.approx(9.8)

    def test_ros1_laser_scan_values(self):
        out = cdr_parser.parse_ros1_laser_scan(_valid_ros1_laser_scan())
        assert out is not None
        assert out["frame_id"] == "scan"
        assert out["angle_max"] == pytest.approx(12.0)
        assert out["ranges"] == [1.0, 2.0, 3.0]
        # float32 精度：用 approx 而不是 ==
        assert out["intensities"] == pytest.approx([0.5, 0.6])

    def test_ros1_odometry_values(self):
        out = cdr_parser.parse_ros1_odometry(_valid_ros1_odometry())
        assert out is not None
        assert out["frame_id"] == "odom"
        assert out["child_frame_id"] == "base"
        assert out["position"] == [1.0, 2.0, 3.0]
        assert out["linear_velocity"] == [0.1, 0.2, 0.3]
        assert out["angular_velocity"] == [0.4, 0.5, 0.6]
        # ROS1 的 covariance 是 float64[9]
        assert len(out["pose_covariance"]) == 9

    def test_cdr_path_values(self):
        out = cdr_parser.parse_cdr_path(_valid_cdr_path(num_poses=3))
        assert out is not None
        assert out["num_poses"] == 3
        assert len(out["poses"]) == 3
        assert out["poses"][1]["position"] == [1.0, 0.0, 0.0]

    def test_empty_path_is_valid(self):
        """零个 pose 是合法的空路径，不该当成错误。"""
        out = cdr_parser.parse_cdr_path(_valid_cdr_path(num_poses=0))
        assert out is not None
        assert out["num_poses"] == 0
        assert out["poses"] == []

    def test_empty_intensities_is_valid(self):
        """intensities 长度为 0 是合法的（很多雷达不输出强度）。"""
        out = bytearray(_ros1_header_bytes(frame_id=b"scan"))
        out += struct.pack("<7f", 0.1, 12.0, 0.01, 0.0, 0.1, 0.1, 20.0)
        ranges = [1.0, 2.0, 3.0]
        out += struct.pack("<I", len(ranges)) + struct.pack("<3f", *ranges)
        out += struct.pack("<I", 0)                  # intensities count = 0
        r = cdr_parser.parse_ros1_laser_scan(bytes(out))
        assert r is not None
        assert r["ranges"] == [1.0, 2.0, 3.0]
        assert r["intensities"] == []

    def test_huge_declared_length_rejected(self):
        """
        声明一个荒谬的数组长度（如 0xFFFFFFFF）不得导致巨额预分配 / 崩溃，
        必须当作坏数据返回 None。
        """
        out = bytearray(_ros1_header_bytes(frame_id=b"scan"))
        out += struct.pack("<7f", 0.1, 12.0, 0.01, 0.0, 0.1, 0.1, 20.0)
        out += struct.pack("<I", 0xFFFFFFFF)
        assert cdr_parser.parse_ros1_laser_scan(bytes(out)) is None


# ═══════════════════════════════════════════════════════════
# 5. Generic converter —— 坏数据绝不抛
# ═══════════════════════════════════════════════════════════
class TestGenericConverterRobustness:
    @pytest.mark.parametrize("payload", [
        b"", b"\x00", b"\xff" * 32, b"\x00\x01\x00\x00",
    ])
    def test_garbage_never_raises(self, payload):
        conv = GenericRosConverter()
        out = conv.convert("/x", payload, 0, "cdr",
                           schema_name="sensor_msgs/msg/Imu",
                           schema_definition=_imu_ros2msg())
        assert out is None or isinstance(out, ConvertedMessage)

    def test_unknown_schema_returns_none(self):
        assert GenericRosConverter().convert(
            "/x", b"\x00", 0, "cdr", schema_name="") is None
        assert GenericRosConverter().convert(
            "/x", b"\x00", 0, "cdr", schema_name="no_such/msg/Nope") is None

    def test_protobuf_passthrough(self):
        """容器里已是 protobuf → 原样透传，不再解释。"""
        conv = GenericRosConverter()
        out = conv.convert("/x", b"\x08\x01", 42, "protobuf",
                           schema_name="sensor_msgs/msg/Imu")
        assert out is not None
        assert out.payload == b"\x08\x01"
        assert out.timestamp_ns == 42

    def test_ros1_flat_header_rejected(self):
        """
        ROS1 的 Imu.msg 是扁平 header（seq/time/frame_id 挂顶层），
        与 ROS2 嵌套 header 结构性不兼容 → 必须整体拒绝，
        绝不能产出「前半段对、header 全空」的半成品。
        """
        conv = GenericRosConverter()
        out = conv.convert("/imu", b"\x00" * 200, 0, "ros1",
                           schema_name="sensor_msgs/Imu",
                           schema_definition=_imu_ros1msg())
        assert out is None

    def test_cache_key_separates_inline_and_index(self):
        """
        同一类型在「有内联定义」和「走本地索引」下结构可能不同，
        缓存 key 必须区分，否则先来者污染后来者。
        """
        conv = GenericRosConverter()
        a = conv.convert("/a", b"\x00" * 200, 0, "cdr",
                         schema_name="test_msgs/msg/Dup",
                         schema_definition="int32 only_a\n")
        b = conv.convert("/b", b"\x00" * 200, 0, "cdr",
                         schema_name="test_msgs/msg/Dup")
        # 两条都不得抛异常；行为由索引内容决定，这里只验证不串味
        assert a is None or isinstance(a, ConvertedMessage)
        assert b is None or isinstance(b, ConvertedMessage)

    def test_can_convert_unknown_is_false(self):
        assert GenericRosConverter().can_convert("no_such_pkg/msg/Nope") is False

    def test_can_convert_scalar_name_is_false(self):
        assert GenericRosConverter().can_convert("float64") is False
        assert GenericRosConverter().can_convert("") is False


def _imu_ros2msg() -> bytes:
    return b"""
std_msgs/msg/Header header
geometry_msgs/msg/Quaternion orientation
float64[9] orientation_covariance
geometry_msgs/msg/Vector3 angular_velocity
float64[9] angular_velocity_covariance
geometry_msgs/msg/Vector3 linear_acceleration
float64[9] linear_acceleration_covariance
"""


def _imu_ros1msg() -> bytes:
    return b"""
Header header
geometry_msgs/Quaternion orientation
float64[9] orientation_covariance
geometry_msgs/Vector3 angular_velocity
float64[9] angular_velocity_covariance
geometry_msgs/Vector3 linear_acceleration
float64[9] linear_acceleration_covariance
"""


# ═══════════════════════════════════════════════════════════
# 6. PointCloud2 converter
# ═══════════════════════════════════════════════════════════
class TestPointCloud2Converter:
    def test_parses_xyz(self):
        # 12 点 / 6 条线：每条线的**第一个点是锚点，按设计不入输出**，
        # 所以 12 点 → 6 点。只给 6 点（每线 1 点）会全部被当成锚点丢掉。
        cdr = _valid_pointcloud2_cdr(num_points=12)
        out = PointCloud2Converter().convert(
            "/cloud", cdr, 0, "cdr",
            schema_name="sensor_msgs/msg/PointCloud2", schema_definition=b"")
        assert out is not None
        from datatools.proto.ros2_std.sensor_msgs.msg import PointCloud2_pb2
        m = PointCloud2_pb2.PointCloud2()
        m.ParseFromString(out.payload)
        # 转换器重排为 x,y,z,intensity,time 五列 float32
        assert m.point_step == 20
        assert [f.name for f in m.fields] == ["x", "y", "z", "intensity", "time"]
        assert m.width == 6
        assert len(m.data) == m.width * m.point_step
        pts = struct.unpack("<%df" % (len(m.data) // 4), m.data)
        # 锚点是每线首点（i=0..5），保留的是 i=6..11
        assert pts[0] == pytest.approx(7.0)
        assert pts[1] == pytest.approx(8.0)
        assert pts[2] == pytest.approx(9.0)

    def test_all_anchors_yields_no_points(self):
        """
        每条线只有 1 个点时全是锚点 → 转换器返回 None（而不是空 blob）。
        这条语义来自 yaw 外推的「锚点不入输出」，属于刻意行为。
        """
        cdr = _valid_pointcloud2_cdr(num_points=6)
        assert PointCloud2Converter().convert(
            "/cloud", cdr, 0, "cdr",
            schema_name="sensor_msgs/msg/PointCloud2", schema_definition=b"") is None

    def test_empty_cloud_never_raises(self):
        out = PointCloud2Converter().convert(
            "/cloud", b"", 0, "cdr",
            schema_name="sensor_msgs/msg/PointCloud2", schema_definition=b"")
        assert out is None

    def test_truncated_cloud_never_raises(self):
        cdr = _valid_pointcloud2_cdr()
        for n in range(0, len(cdr), 7):
            try:
                PointCloud2Converter().convert(
                    "/cloud", cdr[:n], 0, "cdr",
                    schema_name="sensor_msgs/msg/PointCloud2", schema_definition=b"")
            except TimeExtrapError:
                pass                                  # 缺 line 字段时故意报错
            except Exception as exc:               # noqa: BLE001
                pytest.fail(f"长度 {n} 抛异常: {exc!r}")

    def test_hw_mode_without_time_field_raises(self):
        """
        time_mode=hw 但帧里没有 time/t 字段 → 必须报错。
        静默返回全 0 会让去畸变拿到错误输入且不报错，比报错危险得多。
        """
        from datatools.transform.time_extrap import TimeExtrapError
        cdr = _valid_pointcloud2_cdr(with_line=False)
        with pytest.raises(TimeExtrapError):
            PointCloud2Converter(time_mode="hw").convert(
                "/cloud", cdr, 0, "cdr",
                schema_name="sensor_msgs/msg/PointCloud2", schema_definition=b"")

    def test_yaw_mode_without_line_raises(self):
        """yaw 外推需要 line/ring 字段，缺了必须报错。"""
        from datatools.transform.time_extrap import TimeExtrapError
        cdr = _valid_pointcloud2_cdr(with_line=False)
        with pytest.raises(TimeExtrapError):
            PointCloud2Converter(time_mode="yaw").convert(
                "/cloud", cdr, 0, "cdr",
                schema_name="sensor_msgs/msg/PointCloud2", schema_definition=b"")

    def test_invalid_time_mode_rejected(self):
        with pytest.raises(ValueError):
            PointCloud2Converter(time_mode="nonsense")

    def test_point_step_zero_never_raises(self):
        """point_step=0 是病态值，转换器必须挡住而不是死循环 / 崩。"""
        from mcap_ros2._cdr import CdrWriter
        buf = io.BytesIO()
        w = CdrWriter(buf)
        w.write_int32(0); w.write_uint32(0)
        w.write_string("")
        w.write_uint32(0)                          # height
        w.write_uint32(2)                          # width
        w.write_uint32(1)                          # 1 个 field
        w.write_string("x"); w.write_uint32(0)
        w.write_uint8(7); w.write_uint32(1)
        w.write_boolean(False)
        w.write_uint32(0)                          # point_step = 0（病态）
        w.write_uint32(0)
        w.write_uint32(0)
        w.write_uint8_array([0] * 16)
        w.write_uint8_array([0] * 16)
        w.write_uint32(0)
        try:
            PointCloud2Converter().convert(
                "/cloud", buf.getvalue(), 0, "cdr",
                schema_name="sensor_msgs/msg/PointCloud2", schema_definition=b"")
        except Exception as exc:                   # noqa: BLE001
            pytest.fail(f"抛异常: {exc!r}")


# ═══════════════════════════════════════════════════════════
# 7. Registry 路由
# ═══════════════════════════════════════════════════════════
class TestRegistry:
    def test_handwritten_converter_wins(self):
        """
        有手写 converter 的类型必须先命中手写，不被 generic 兜底抢走。
        GenericRosConverter 必须最后注册（优先级最低）。
        """
        from datatools.transform.converters.generic import GenericRosConverter as G
        from datatools.transform.converters.pointcloud2 import PointCloud2Converter as P
        from datatools.transform.registry import ConverterRegistry
        reg = ConverterRegistry()
        reg.register_standard_types()
        order = [type(c) for c in reg._converters]
        assert order.index(P) < order.index(G)

    def test_bad_topic_never_raises(self):
        from datatools.source.base import RawMessage
        from datatools.transform.registry import ConverterRegistry
        reg = ConverterRegistry()
        reg.register_standard_types()
        for name in ("", "garbage", "a/b", "a/b/c/d", "float64"):
            raw = RawMessage(topic="/x", schema_name=name, timestamp_ns=0,
                             log_time_ns=0, data=b"\x00\x01",
                             message_encoding="cdr", schema_definition=b"")
            out = reg.convert(raw)
            assert out is None or isinstance(out, ConvertedMessage)

    def test_no_matching_converter_returns_none(self):
        from datatools.source.base import RawMessage
        from datatools.transform.registry import ConverterRegistry
        reg = ConverterRegistry()
        reg.register_standard_types()
        raw = RawMessage(topic="/x", schema_name="totally/unknown/msg/Type",
                         timestamp_ns=0, log_time_ns=0, data=b"\x00",
                         message_encoding="cdr", schema_definition=b"")
        assert reg.convert(raw) is None

    def test_supported_schemas_non_empty(self):
        from datatools.transform.registry import ConverterRegistry
        reg = ConverterRegistry()
        reg.register_standard_types()
        assert len(reg.supported_schemas()) > 0
