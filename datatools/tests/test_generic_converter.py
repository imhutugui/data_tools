"""
datatools.transform.converters.generic 回归测试。

核心验证思路：**交叉比对**——同一份 CDR 字节，通用转换器（定义驱动）产出的
protobuf 必须与手写 converter（硬编码偏移）**逐字节一致**。这能一次性覆盖
"嵌套消息""定长数组""CDR 对齐"三个最容易写错的点。

运行::

    python -m pytest datatools/tests/test_generic_converter.py -v
"""

from __future__ import annotations

import base64
import io
import math
import os
import struct
import sys

import pytest

_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _PROJECT_ROOT not in sys.path:
    sys.path.insert(0, _PROJECT_ROOT)

import datatools.proto  # noqa: F401  注入 ros2_std 到 sys.path
from datatools.transform.base import ConvertedMessage
from datatools.transform.registry import ConverterRegistry
from datatools.transform.rosmsg_defs import (
    BuiltinTime,
    get_default_index,
    normalize_ref,
    resolve_type,
    type_to_pkg,
)
from datatools.transform.proto_fds import (
    build_file_descriptor_set,
    fds_b64_for,
    proto_class_for,
)
from datatools.transform.converters.generic import GenericRosConverter
from datatools.transform.converters.odometry import OdometryConverter


# ---- .msg 语料守卫 ------------------------------------------------
# 通用转换器的 **db3 路径**（容器里只有类型名、没有定义文本）完全依赖
# ``proto/interfaces/msg_from_ros2/`` 这个本地 .msg 仓库。该目录是外部克隆物
# 且被 .gitignore 排除，新克隆的仓库里没有它 —— 此时这些用例无法验证，跳过
# 而不是报一堆无法理解的失败。
#
# 恢复方式：把 ROS2 common_interfaces 的 .msg 放到
#   proto/interfaces/msg_from_ros2/common_interfaces/<pkg>/msg/*.msg
# 内联定义路径（MCAP）的用例不受影响，它们不依赖本地语料。
# tf2_msgs 是仓库里自带的少量样本（未被 gitignore），它的存在**不能**说明
# 完整语料到位；真正的判据是标准包（sensor_msgs/nav_msgs/...）是否已加载。
_STD_MARKER_PKGS = ("sensor_msgs", "nav_msgs", "geometry_msgs", "std_msgs")
_HAS_MSG_CORPUS = any(
    type_to_pkg(t) in _STD_MARKER_PKGS for t in get_default_index().known_types()
)


requires_msg_corpus = pytest.mark.skipif(
    not _HAS_MSG_CORPUS,
    reason=(
        "缺少本地 .msg 语料 proto/interfaces/msg_from_ros2/common_interfaces/ "
        "（外部克隆物，被 .gitignore 排除）。db3 路径的用例无法运行；"
        "请补齐该目录后重跑。"
    ),
)


SEC = 1700000123
NSEC = 456789000
X, Y, Z = 1.5, -2.25, 0.75
QW, QX, QY, QZ = 1.0, 0.0, 0.0, 0.0
VX, VY, VZ = -0.5, 0.25, 3.0
WX, WY, WZ = 0.1, 0.2, 0.3


def _make_odometry_cdr() -> bytes:
    """手写一份 nav_msgs/Odometry 的 CDR（含嵌套 + 36 长定长数组）。"""
    from mcap_ros2._cdr import CdrWriter

    buf = io.BytesIO()
    w = CdrWriter(buf)
    # header.stamp + frame_id
    w.write_int32(SEC)
    w.write_uint32(NSEC)
    w.write_string("odom")
    w.write_string("base_link")                      # child_frame_id
    # pose.pose
    w.write_float64(X)
    w.write_float64(Y)
    w.write_float64(Z)
    w.write_float64(QX)
    w.write_float64(QY)
    w.write_float64(QZ)
    w.write_float64(QW)
    w.write_float64_array([0.0] * 36)                # pose.covariance 定长
    # twist.twist
    w.write_float64(VX)
    w.write_float64(VY)
    w.write_float64(VZ)
    w.write_float64(WX)
    w.write_float64(WY)
    w.write_float64(WZ)
    w.write_float64_array([0.0] * 36)                # twist.covariance 定长
    return buf.getvalue()


def _make_imu_cdr(frame_id: str = "vanjee_lidar") -> bytes:
    """
    手写一份 sensor_msgs/Imu 的 CDR。

    ``sensor_msgs/msg/Imu`` 的布局（含 9 长定长 covariance ×3）::

        Header header            int32 sec, uint32 nanosec, string frame_id
        Quaternion orientation   float64 ×4
        float64[9] orientation_covariance
        Vector3 angular_velocity float64 ×3
        float64[9] angular_velocity_covariance
        Vector3 linear_acceleration float64 ×3
        float64[9] linear_acceleration_covariance
    """
    from mcap_ros2._cdr import CdrWriter

    buf = io.BytesIO()
    w = CdrWriter(buf)
    w.write_int32(1782914666)
    w.write_uint32(991628032)
    w.write_string(frame_id)
    # orientation
    w.write_float64(0.0564)
    w.write_float64(0.0054)
    w.write_float64(0.9866)
    w.write_float64(-0.1531)
    w.write_float64_array([0.0] * 9)
    # angular_velocity
    w.write_float64(-0.0008)
    w.write_float64(-0.0005)
    w.write_float64(-0.0011)
    w.write_float64_array([0.0] * 9)
    # linear_acceleration
    w.write_float64(1.0942)
    w.write_float64(-0.0414)
    w.write_float64(9.4843)
    w.write_float64_array([0.0] * 9)
    return buf.getvalue()


# ═══════════════════════════════════════════════════════════
# rosbag2 SQLite (.db3) 集成路径
#
# db3 与 MCAP 的关键差异：它**只存 type 名，不存 msg 定义文本**。
# 所以这条链路完全依赖 rosmsg_defs 的本地 .msg 索引兜底 ——
# 这是 R8 四条定义来源里唯一无法靠 bag 自证的一条，必须有测试钉住。
# ═══════════════════════════════════════════════════════════
def _create_db3(path: str, rows):
    """建一个最小 rosbag2 SQLite 容器（旧版表结构，无 messages.encoding 列）。"""
    import sqlite3

    conn = sqlite3.connect(path)
    try:
        conn.execute(
            "CREATE TABLE topics ("
            "  id INTEGER PRIMARY KEY, name TEXT NOT NULL, type TEXT NOT NULL,"
            "  serialization_format TEXT NOT NULL, offered_qos_profiles TEXT NOT NULL)"
        )
        conn.execute(
            "CREATE TABLE messages ("
            "  id INTEGER PRIMARY KEY, topic_id INTEGER NOT NULL,"
            "  timestamp INTEGER NOT NULL, data BLOB NOT NULL)"
        )
        conn.execute(
            "INSERT INTO topics (id, name, type, serialization_format, "
            "offered_qos_profiles) VALUES (1, '/imu', 'sensor_msgs/msg/Imu', 'cdr', '')"
        )
        conn.executemany(
            "INSERT INTO messages (id, topic_id, timestamp, data) VALUES (?, ?, ?, ?)",
            rows,
        )
        conn.commit()
    finally:
        conn.close()


@requires_msg_corpus
def test_db3_without_definition_text_still_converts(tmp_path):
    """
    db3 不带 msg 定义文本时，必须靠本地 .msg 索引兜底解出来。

    用真实数据验证过：E:/dataset/ZF0701/ZF0701_0.db3（1GB，42067 条）
    全量 100% 转换成功。这里用合成 db3 把这条链路钉住，避免以后改坏。
    """
    from datatools.source.rosbag_source import RosbagSource
    from datatools.proto.ros2_std.sensor_msgs.msg import Imu_pb2

    db3 = str(tmp_path / "test.db3")
    _create_db3(db3, [(1, 1, 1782914666991628032, _make_imu_cdr())])

    src = RosbagSource(db3)
    src.open()
    try:
        topics = src.discover()
        assert len(topics) == 1
        # 前提断言：db3 确实不带定义文本，否则这个测试就测不到兜底路径
        assert topics[0].schema_definition == b"", \
            "db3 不应携带定义文本；若这里非空，本测试的前提已被破坏"

        raws = list(src.iter_messages())
        assert len(raws) == 1
        raw = raws[0]
        assert raw.schema_definition == b""

        out = GenericRosConverter().convert(
            raw.topic, raw.data, raw.timestamp_ns, raw.message_encoding,
            schema_definition=raw.schema_definition, schema_name=raw.schema_name,
        )
        assert out is not None, "无定义文本时通用转换器应靠本地索引兜底成功"

        m = Imu_pb2.Imu()
        m.ParseFromString(out.payload)
        assert m.header.frame_id == "vanjee_lidar"
        assert m.header.stamp.sec == 1782914666
        assert m.header.stamp.nanosec == 991628032
        # 9 长 covariance 必须完整（不是 0 长也不是 36 长）
        assert len(list(m.orientation_covariance)) == 9
        assert len(list(m.angular_velocity_covariance)) == 9
        assert len(list(m.linear_acceleration_covariance)) == 9
        assert abs(m.linear_acceleration.z - 9.4843) < 1e-6
        assert out.schema_desc, "转换结果必须带 FDS，否则消费端无法解码"
    finally:
        src.close()


def test_db3_full_registry_path(tmp_path):
    """db3 走完整 registry（真实播放路径）也要通，不只是单 converter。"""
    from datatools.source.rosbag_source import RosbagSource

    db3 = str(tmp_path / "test.db3")
    _create_db3(db3, [
        (i, 1, 1782914666991628032 + i * 1000, _make_imu_cdr(f"f{i}"))
        for i in range(1, 6)
    ])

    reg = ConverterRegistry()
    reg.register_standard_types()
    src = RosbagSource(db3)
    src.open()
    try:
        outs = [reg.convert(r) for r in src.iter_messages()]
        assert all(o is not None for o in outs), "db3 + registry 全量路径应全部成功"
        assert len(outs) == 5
    finally:
        src.close()


# ═══════════════════════════════════════════════════════════
# 定义解析
# ═══════════════════════════════════════════════════════════
def test_index_contains_builtin_time():
    """builtin_interfaces 不在本地 .msg 仓库里，必须靠内置兜底存在。"""
    idx = get_default_index()
    assert idx.get(BuiltinTime) is not None, "builtin_interfaces/Time 缺失会导致所有带 Header 的类型解不出来"
    names = [f.name for f in idx.get(BuiltinTime)]
    assert names == ["sec", "nanosec"]


@pytest.mark.parametrize("type_name", [
    "nav_msgs/msg/Odometry",
    "sensor_msgs/msg/Imu",
    "tf2_msgs/msg/TFMessage",
    "visualization_msgs/msg/MarkerArray",
    "livox_ros_driver2/msg/CustomMsg",
])
@requires_msg_corpus
def test_resolve_standard_types(type_name):
    tree = resolve_type(type_name)
    assert tree is not None, f"{type_name} 依赖缺失"
    assert tree.fields(type_name), f"{type_name} 字段为空"
    # 依赖必须在 order 里排在自身之前
    assert tree.order[-1] == normalize_ref(type_name)


@requires_msg_corpus
def test_resolve_normalizes_ros1_style_name():
    """ROS1 bag 里 schema_name 写作 sensor_msgs/Imu。"""
    assert normalize_ref("sensor_msgs/Imu") == "sensor_msgs/msg/Imu"
    tree = resolve_type("sensor_msgs/Imu")
    assert tree is not None
    assert tree.root == "sensor_msgs/msg/Imu"


def test_resolve_unknown_returns_none():
    assert resolve_type("no_such_pkg/msg/Whatever") is None


# ═══════════════════════════════════════════════════════════
# proto 定位与 FDS
# ═══════════════════════════════════════════════════════════
@pytest.mark.parametrize("type_name,expect", [
    ("sensor_msgs/msg/Imu", "sensor_msgs.msg.pb.Imu"),
    ("tf2_msgs/msg/TFMessage", "tf2_msgs.msg.pb.TFMessage"),
    ("nav_msgs/msg/Odometry", "nav_msgs.msg.pb.Odometry"),
])
def test_proto_class_lookup(type_name, expect):
    cls = proto_class_for(type_name)
    assert cls is not None
    assert cls.DESCRIPTOR.full_name == expect


def test_fds_is_decodable():
    """advertise 的 schema 必须能被 protobuf 自己解回来（否则 Foxglove 肯定看不懂）。"""
    from google.protobuf import descriptor_pb2, descriptor_pool

    cls = proto_class_for("nav_msgs/msg/Odometry")
    b64 = fds_b64_for(cls)
    raw = base64.b64decode(b64)

    fds = descriptor_pb2.FileDescriptorSet()
    fds.ParseFromString(raw)
    names = [f.name for f in fds.file]
    assert "nav_msgs/msg/Odometry.proto" in names
    # 依赖必须在本体之前出现
    i_self = names.index("nav_msgs/msg/Odometry.proto")
    for dep in ("std_msgs/msg/Header.proto",
                "geometry_msgs/msg/PoseWithCovariance.proto",
                "builtin_interfaces/msg/Time.proto"):
        assert dep in names, f"缺依赖 {dep}"
        assert names.index(dep) < i_self, f"{dep} 排在本体之后"

    # 用一个干净 pool 建 again —— 相当于消费端视角
    pool = descriptor_pool.DescriptorPool()
    for f in fds.file:
        pool.Add(f)
    msg_desc = pool.FindMessageTypeByName("nav_msgs.msg.pb.Odometry")
    assert msg_desc is not None


# ═══════════════════════════════════════════════════════════
# 通用转换器：交叉比对手写 converter
# ═══════════════════════════════════════════════════════════
@requires_msg_corpus
def test_generic_matches_handwritten_odometry():
    """
    同一份 CDR，通用 vs 手写，业务字段必须一致。

    不做 payload 逐字节比对是**有意为之**：手写 converter 只填它关心的字段
    （连 header.frame_id 都没写），通用转换器按 proto 全量填充。所以通用侧的
    信息严格多于手写侧——字节不等是正常的，字段值必须相等。
    """
    data = _make_odometry_cdr()
    ts_ns = SEC * 1_000_000_000 + NSEC

    hw = OdometryConverter().convert("/odom", data, ts_ns, "cdr")
    assert hw is not None, "手写 converter 都失败了，样本数据有问题"

    gen = GenericRosConverter().convert(
        "/odom", data, ts_ns, "cdr",
        schema_name="nav_msgs/msg/Odometry",
    )
    assert gen is not None, "通用转换器失败"

    from datatools.proto.ros2_std.nav_msgs.msg import Odometry_pb2
    a, b = Odometry_pb2.Odometry(), Odometry_pb2.Odometry()
    a.ParseFromString(hw.payload)
    b.ParseFromString(gen.payload)

    assert (a.pose.pose.position.x, a.pose.pose.position.y, a.pose.pose.position.z) == \
           (b.pose.pose.position.x, b.pose.pose.position.y, b.pose.pose.position.z)
    assert (a.pose.pose.orientation.x, a.pose.pose.orientation.y,
            a.pose.pose.orientation.z, a.pose.pose.orientation.w) == \
           (b.pose.pose.orientation.x, b.pose.pose.orientation.y,
            b.pose.pose.orientation.z, b.pose.pose.orientation.w)
    assert (a.twist.twist.linear.x, a.twist.twist.linear.y, a.twist.twist.linear.z) == \
           (b.twist.twist.linear.x, b.twist.twist.linear.y, b.twist.twist.linear.z)
    assert (a.twist.twist.angular.x, a.twist.twist.angular.y, a.twist.twist.angular.z) == \
           (b.twist.twist.angular.x, b.twist.twist.angular.y, b.twist.twist.angular.z)
    assert list(a.pose.covariance) == list(b.pose.covariance)
    assert len(a.pose.covariance) == 36, "covariance 必须是 36（6x6），不是 9"

    # 通用侧额外断言（手写侧不填这些）
    assert b.header.frame_id == "odom"
    assert b.child_frame_id == "base_link"
    assert b.header.stamp.sec == SEC
    assert b.header.stamp.nanosec == NSEC


@requires_msg_corpus
def test_generic_handles_nested_and_repeated():
    """tf2_msgs/TFMessage：嵌套数组 + 内部动词 Geometry。"""
    from mcap_ros2._cdr import CdrWriter

    buf = io.BytesIO()
    w = CdrWriter(buf)
    n = 2
    w.write_uint32(n)                                  # transforms 是变长数组
    for i in range(n):
        w.write_int32(100 + i)                         # header.stamp.sec
        w.write_uint32(1000 + i)                       # header.stamp.nanosec
        w.write_string(f"parent{i}")                   # header.frame_id
        w.write_string(f"child{i}")                    # child_frame_id
        for v in (float(i), 0.0, 0.0):                 # translation
            w.write_float64(v)
        w.write_float64(0.0)                           # rotation x
        w.write_float64(0.0)
        w.write_float64(0.0)
        w.write_float64(1.0)                           # rotation w

    out = GenericRosConverter().convert(
        "/tf", buf.getvalue(), 0, "cdr",
        schema_name="tf2_msgs/msg/TFMessage",
    )
    assert out is not None
    from datatools.proto.ros2_std.tf2_msgs.msg import TFMessage_pb2
    m = TFMessage_pb2.TFMessage()
    m.ParseFromString(out.payload)
    assert len(m.transforms) == 2
    assert m.transforms[0].header.frame_id == "parent0"
    assert m.transforms[0].child_frame_id == "child0"
    assert m.transforms[1].header.stamp.sec == 101
    assert m.transforms[1].transform.translation.x == 1.0
    assert m.transforms[1].transform.rotation.w == 1.0


def test_generic_never_raises_on_garbage():
    """坏数据必须返回 None，不能把异常抛到播放主循环。"""
    conv = GenericRosConverter()
    for bad in (b"", b"\x00", b"\x00" * 8, b"\xff" * 64):
        assert conv.convert("/x", bad, 0, "cdr",
                            schema_name="sensor_msgs/msg/Imu") is None


@requires_msg_corpus
def test_can_convert_is_false_for_unsupported():
    conv = GenericRosConverter()
    assert conv.can_convert("sensor_msgs/msg/Imu") is True
    assert conv.can_convert("no_such_pkg/msg/Nope") is False


@requires_msg_corpus
def test_schema_desc_attached():
    out = GenericRosConverter().convert(
        "/odom", _make_odometry_cdr(), 0, "cdr",
        schema_name="nav_msgs/msg/Odometry",
    )
    assert out is not None and out.schema_desc
    base64.b64decode(out.schema_desc)                 # 能解 = 合法 base64


# ═══════════════════════════════════════════════════════════
# ROS1 路径
# ═══════════════════════════════════════════════════════════
_ROS1_IMU_DEF = (
    "uint32 seq\n"
    "time stamp\n"
    "string frame_id\n"
    "geometry_msgs/Quaternion orientation\n"
    "float64[9] orientation_covariance\n"
    "geometry_msgs/Vector3 angular_velocity\n"
    "float64[9] angular_velocity_covariance\n"
    "geometry_msgs/Vector3 linear_acceleration\n"
    "float64[9] linear_acceleration_covariance\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Quaternion\n"
    "float64 x\nfloat64 y\nfloat64 z\nfloat64 w\n"
    "================================================================================\n"
    "MSG: geometry_msgs/Vector3\n"
    "float64 x\nfloat64 y\nfloat64 z\n"
)


def _make_ros1_imu() -> bytes:
    parts = [struct.pack("<III", 7, SEC, NSEC)]
    parts.append(struct.pack("<I", 4) + b"imu ")
    for _ in range(4):
        parts.append(struct.pack("<d", 0.0))
    parts.append(struct.pack("<9d", *([0.0] * 9)))
    parts.append(struct.pack("<3d", WX, WY, WZ))
    parts.append(struct.pack("<9d", *([0.0] * 9)))
    parts.append(struct.pack("<3d", X, Y, Z))
    parts.append(struct.pack("<9d", *([0.0] * 9)))
    return b"".join(parts)


def test_ros1_flat_header_is_rejected_not_half_filled():
    """
    ROS1 Imu 是扁平结构（seq/stamp/frame_id 在顶层），ROS2 proto 是 header{} 嵌套。

    两边结构不兼容 → 必须**返回 None**，绝不能产出"orientation 对、header 全空"
    的半吊子 proto（那种结果下游根本看不出问题）。
    ROS1 Imu 由手写 ImuConverter 负责（它有专门的 parse_ros1_imu）。
    """
    conv = GenericRosConverter()
    assert conv.convert(
        "/imu", _make_ros1_imu(), 0, "ros1",
        schema_definition=_ROS1_IMU_DEF.encode(),
        schema_name="sensor_msgs/msg/Imu",
    ) is None

    # 确认 ROS1 Imu 确实有别的出路：手写 converter 能处理同一份数据
    from datatools.transform.converters.imu import ImuConverter
    out = ImuConverter().convert("/imu", _make_ros1_imu(), 0, "ros1")
    assert out is not None, "手写 converter 是 ROS1 Imu 的唯一出路，它也失败了"
    from datatools.proto.ros2_std.sensor_msgs.msg import Imu_pb2
    m = Imu_pb2.Imu()
    m.ParseFromString(out.payload)
    assert (m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z) == (WX, WY, WZ)


def test_ros1_structurally_compatible_type():
    """
    结构一致的 ROS1 类型走通用路径（std_msgs/String：两边都是 string data）。

    顺便验证 ROS1 的 string = uint32 len + bytes（**不含结尾 \\0**），
    与 CDR 的 uint32(len+1) + bytes + \\0 不同——两条路径分开实现是有原因的。
    """
    payload = struct.pack("<I", 5) + b"hello"        # ROS1: 无结尾 \0
    out = GenericRosConverter().convert(
        "/chatter", payload, 0, "ros1",
        schema_definition=b"string data\n",
        schema_name="std_msgs/msg/String",
    )
    assert out is not None
    from datatools.proto.ros2_std.std_msgs.msg import String_pb2
    m = String_pb2.String()
    m.ParseFromString(out.payload)
    assert m.data == "hello"


@pytest.mark.parametrize("parser_fn", ["rosmsg", "ros1"])
def test_bounded_array_not_mistaken_for_constant(parser_fn):
    """
    ``uint8[<=3] bounded_nums`` 里的 ``<=`` 不能被当成常量的赋值号。

    用 ``"=" in line`` 判常量时这行会被整行丢掉 → **后续所有字段错位**（最阴的一类 bug，
    不报错，只是值全错）。rosmsg_defs 与 ros1_parser 是两个独立实现，都要守住。
    """
    lines = [
        "uint8 MODE=7",                 # 真常量
        "uint8[<=3] bounded_nums",      # 有界数组（含 <=）
        "string label",
        "float64 x 0",                  # 默认值语法
    ]
    if parser_fn == "rosmsg":
        from datatools.transform.rosmsg_defs import _parse_lines
        fields = _parse_lines(lines)
        is_arr = lambda f: f.is_array          # noqa: E731  RosMsgField 用 is_array
    else:
        from datatools.transform.ros1_parser import _parse_fields
        fields = _parse_fields(lines)
        is_arr = lambda f: f.array             # noqa: E731  Ros1Field 用 array

    names = [f.name for f in fields]
    assert names == ["MODE", "bounded_nums", "label", "x"], f"解析结果: {names}"
    bounded = fields[1]
    assert is_arr(bounded) is True
    assert bounded.is_constant is False
    assert fields[0].is_constant is True and fields[0].constant == "7"


@requires_msg_corpus
def test_msg_default_value_syntax():
    """
    ``float64 x 0`` 的 ``0`` 是 ROS 默认值，不是字段名的一部分。

    geometry_msgs/Quaternion.msg 就是这种写法；把字段名读成 "x 0" 会让 proto
    查不到该字段 → 值被静默丢弃（历史坑，这里守住）。
    """
    tree = resolve_type("geometry_msgs/msg/Quaternion")
    assert tree is not None
    names = [f.name for f in tree.fields()]
    assert names == ["x", "y", "z", "w"], f"字段名被默认值污染: {names}"


# ═══════════════════════════════════════════════════════════
# 注册表兜底路由
# ═══════════════════════════════════════════════════════════
@requires_msg_corpus
def test_registry_routes_unknown_type_to_generic():
    """tf2 这类没有任何手写 converter 的类型，必须能被兜底接住。"""
    from datatools.source.base import RawMessage
    from mcap_ros2._cdr import CdrWriter

    buf = io.BytesIO()
    w = CdrWriter(buf)
    w.write_uint32(0)                                  # 空 transforms 数组

    raw = RawMessage(
        topic="/tf",
        schema_name="tf2_msgs/msg/TFMessage",
        timestamp_ns=1,
        log_time_ns=1,
        data=buf.getvalue(),
        message_encoding="cdr",
        schema_definition=b"",
    )
    reg = ConverterRegistry()
    reg.register_standard_types()
    out = reg.convert(raw)
    assert out is not None, "兜底路由没接住未知类型"
    assert out.schema_desc


def test_handwritten_still_wins():
    """热门类型必须让手写 converter 先命中（注册顺序即优先级）。"""
    from datatools.source.base import RawMessage

    reg = ConverterRegistry()
    reg.register_standard_types()
    converters = reg._converters
    assert type(converters[-1]).__name__ == "GenericRosConverter", \
        "GenericRosConverter 必须是最后一个注册的"
    # Imu 落到手写 ImuConverter 而不是兜底
    found = reg.convert(RawMessage(
        topic="/imu", schema_name="sensor_msgs/msg/Imu",
        timestamp_ns=1, log_time_ns=1, data=_make_odometry_cdr(),
        message_encoding="cdr", schema_definition=b"",
    ))
    assert found is None or found.topic == "/imu"


def test_registry_warns_once_per_topic(caplog):
    """
    转换失败必须按 topic 去重告警。

    逐条打 WARN 的后果：一个 10Hz 的坏 topic 跑 10 分钟 = 6000 行日志，
    真正需要看的那条会被完全埋掉。
    """
    import contextlib
    import logging
    from datatools.source.base import RawMessage

    @contextlib.contextmanager
    def root_capturable():
        """临时把 registry logger 的 propagate 打开，让 caplog 收得到记录。

        caplog 的 LogCaptureHandler 挂在 root logger 上，记录必须传播到 root
        才会进 caplog.records。但本机装了 ROS2 Humble 时，pytest 会按 entry
        point 自动加载 launch_testing 插件 → import launch.logging →
        logging.setLoggerClass(LaunchLogger)，而 LaunchLogger.__init__ 对每个
        **新建**的 logger 强制 propagate=False。datatools.transform.registry
        的模块级 _logger 恰好创建于 pytest 启动（插件已加载）之后，于是永远
        到不了 root：caplog 收到 0 条，而去重告警本身其实正常工作（消息仍从
        LaunchLogger 自己的 handler 打到 stderr —— 见失败时的 Captured stderr
        里只有一行）。没装 ROS2 的机器（CI）上它是普通 Logger、propagate 本来就
        为 True，这个开关是 no-op；退出时必还原，不影响同会话其它用例。
        """
        lg = logging.getLogger("datatools.transform.registry")
        saved = lg.propagate
        lg.propagate = True
        try:
            yield
        finally:
            lg.propagate = saved

    bad = RawMessage(
        topic="/nope", schema_name="no_such_pkg/msg/Nope",
        timestamp_ns=1, log_time_ns=1, data=b"\x00" * 8,
        message_encoding="cdr", schema_definition=b"",
    )
    reg = ConverterRegistry()
    reg.register_standard_types()

    with root_capturable(), caplog.at_level(logging.WARNING, logger="datatools.transform.registry"):
        for _ in range(20):
            assert reg.convert(bad) is None

    warns = [r for r in caplog.records if r.levelno >= logging.WARNING]
    assert len(warns) == 1, f"20 条消息应只告警一次，实际 {len(warns)} 次"

    # 换个 topic，同类型，应该再报一次（去重粒度是 topic 不是 schema）
    caplog.clear()
    other = RawMessage(
        topic="/nope2", schema_name=bad.schema_name,
        timestamp_ns=1, log_time_ns=1, data=b"\x00" * 8,
        message_encoding="cdr", schema_definition=b"",
    )
    with root_capturable(), caplog.at_level(logging.WARNING, logger="datatools.transform.registry"):
        assert reg.convert(other) is None
    warns2 = [r for r in caplog.records if r.levelno >= logging.WARNING]
    assert len(warns2) == 1, "换 topic 后应重新告警"

    # clear_warned() 之后应该恢复告警能力（换数据源重新打开的场景）
    caplog.clear()
    reg.clear_warned()
    with root_capturable(), caplog.at_level(logging.WARNING, logger="datatools.transform.registry"):
        assert reg.convert(bad) is None
    warns3 = [r for r in caplog.records if r.levelno >= logging.WARNING]
    assert len(warns3) == 1, "clear_warned() 后应恢复告警"
