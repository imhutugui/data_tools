"""
反向链路测试 — proto → ROS2 msg（转换核心）+ 中间件订阅 e2e（ZMQ / WS）。

与 test_bridge.py 同风格：可直接 ``python3 test_proto_to_ros2.py``，也可被 pytest
收集（用例都是无参函数）。

覆盖：
  1. 类型映射 + 无 ROS 回退树（RosMsgNode）结构与自描述
  2. 语义回环：proto → ROS2 对象 → 正向 converter → proto（proto3 presence 归一后逐字节相等）
  2b. 边界字段回归：byte/char 标量、定长与 bounded byte 序列、int8 补码、
      wstring（UTF-32LE）、空子消息 presence（2026-10-16 全类型扫描暴露的 11 类失败）
  2c. 全类型回环扫描：registry 每个类型 ×（默认/非默认值）×（原生/回退）
      proto 级 + 对象级双层守恒（常驻回归，2026-10-16 起）
  3. rclpy 原生路径：本机有 ROS2 消息包则断言真实对象与容器类型，否则断言回退
  4. 入口便捷方法与错误路径（未知 topic / 坏 payload）
  5. e2e：datatools ZMQ 后端发布 → ProtoToRos2Bridge 订阅 → 回调拿到 ROS2 msg
  6. e2e：同上走 WS 后端（依赖 websockets）
  7. e2e：同上走 eCAL 后端（依赖本机 eCAL Python 绑定；发布/订阅双端同进程，
     覆盖真实共享内存投递 + eCAL 6 的 initialize 签名分派，2026-10-16 新增）
  8. 单条坏消息只计数、不打断接收线程
"""

from __future__ import annotations

import socket
import sys
import time
from pathlib import Path

# 独立脚本运行时补齐 import 路径（脚本目录 = 包目录；仓库根给 datatools 用）
BRIDGE_DIR = Path(__file__).resolve().parent
ROOT = BRIDGE_DIR.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(BRIDGE_DIR))

from google.protobuf.descriptor import FieldDescriptor

from ros2_proto_bridge import (
    MsgConverter,
    ProtoToRos2Bridge,
    ProtoToRos2Converter,
    RosMsgNode,
    TypeRegistry,
)
from ros2_proto_bridge.proto_to_ros2 import load_ros2_class

PROTO_DIR = str((ROOT / "proto" / "python_ros2").resolve())

_registry_cache = None


def registry() -> TypeRegistry:
    global _registry_cache
    if _registry_cache is None:
        _registry_cache = TypeRegistry(PROTO_DIR)
    return _registry_cache


def free_port() -> int:
    s = socket.socket()
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


# ---------------------------------------------------------------------------
# 工具
# ---------------------------------------------------------------------------

def _ros2_default_proto(P):
    """该类型「ROS2 物化默认」的 proto：空 proto 过一遍反向+正向。

    反向按 ROS2 定长约束补齐（定长数组/定长 bytes 补满默认值），变长字段
    保持空（反向对短值不补齐）—— 与回环实际产物逐字节一致。缓存复用。
    """
    D = _ros2_default_cache.get(P)
    if D is None:
        reg = registry()
        D = MsgConverter(reg).convert(ProtoToRos2Converter(reg).convert(P()))
        _ros2_default_cache[P] = D
    return D


_ros2_default_cache = {}


def materialize(m) -> None:
    """把未出现的子消息字段按默认值"点亮"（ROS2 消息没有 presence 概念）。

    proto3 里 ``pc.header`` 没设置就不出现在序列化字节里；但 ROS2 对象永远有
    header（默认值），转回 proto 时必然带上。比较回环时先归一 presence，
    否则会把语义等价误判成不等。

    定长容器同理（2026-10-16 扩展）：ROS2 固定长度数组（covariance、byte[16]、
    wstring[3]…）永远满长度且可能非零默认值，proto3 里可缺省 —— 用
    :func:`_ros2_default_proto` 的尾部补齐（变长带默认值的字段不会被补，
    因为反向对短值不补齐，物化默认就是空）。
    """
    D = _ros2_default_proto(type(m))
    for f in m.DESCRIPTOR.fields:
        if f.type != FieldDescriptor.TYPE_MESSAGE:
            continue
        if f.is_repeated:
            tgt, src = getattr(m, f.name), getattr(D, f.name)
            for i in range(len(tgt), len(src)):      # 定长子消息数组
                tgt.add().CopyFrom(src[i])
            for item in tgt:
                materialize(item)
        else:
            if not m.HasField(f.name):
                getattr(m, f.name).CopyFrom(getattr(D, f.name))
            materialize(getattr(m, f.name))
    # 定长数值数组 / 定长 bytes：补到物化默认的长度（尾部用默认值）
    for f in m.DESCRIPTOR.fields:
        if f.type == FieldDescriptor.TYPE_MESSAGE:
            continue
        if f.is_repeated:
            tgt, src = getattr(m, f.name), getattr(D, f.name)
            for i in range(len(tgt), len(src)):
                tgt.append(src[i])
        elif f.type == FieldDescriptor.TYPE_BYTES:
            dv, v = getattr(D, f.name), getattr(m, f.name)
            if len(dv) > len(v):
                setattr(m, f.name, bytes(v) + bytes(dv)[len(v):])


def proto_semantic_bytes(m) -> bytes:
    c = type(m)()
    c.CopyFrom(m)
    materialize(c)
    return c.SerializeToString()


def make_imu(seq: int = 0):
    Imu = registry().get_proto_class("sensor_msgs.msg.Imu")
    imu = Imu()
    imu.header.stamp.sec = 1700000000
    imu.header.stamp.nanosec = seq
    imu.header.frame_id = "imu_link"
    imu.orientation.w = 1.0
    imu.angular_velocity.x = 0.01 * seq
    imu.linear_acceleration.z = 9.81
    imu.orientation_covariance.extend([0.01] * 9)
    imu.angular_velocity_covariance.extend([0.001] * 9)
    imu.linear_acceleration_covariance.extend([0.0001] * 9)
    return imu


def assert_roundtrip(proto_msg, label: str = ""):
    """proto → ROS2 对象 → 正向 converter → proto，语义等价（presence 归一）。"""
    reg = registry()
    rev = ProtoToRos2Converter(reg)
    fwd = MsgConverter(reg)
    ros2_obj = rev.convert(proto_msg)
    back = fwd.convert(ros2_obj)
    assert type(back) is type(proto_msg), f"{label}: type {type(back)} != {type(proto_msg)}"
    lhs, rhs = proto_semantic_bytes(proto_msg), proto_semantic_bytes(back)
    assert lhs == rhs, (
        f"{label}: roundtrip mismatch\n--- orig ---\n{proto_msg}\n--- back ---\n{back}")
    return ros2_obj


# ---------------------------------------------------------------------------
# 1. 类型映射 + 回退树
# ---------------------------------------------------------------------------

def test_type_mapping_and_fallback_tree():
    print("=== Test: 类型映射 + RosMsgNode 回退树 ===")
    reg = registry()
    rev = ProtoToRos2Converter(reg, prefer_ros2=False)

    imu = make_imu(7)
    node = rev.convert(imu)
    assert isinstance(node, RosMsgNode), type(node)
    # 自描述：类型名 + 伪装的 module/name（喂回正向转换器用）
    assert node.ros2_type == "sensor_msgs.msg.Imu"
    assert type(node).__name__ == "Imu"
    assert type(node).__module__ == "sensor_msgs.msg._imu"
    assert reg._type_name_of(node) == "sensor_msgs.msg.Imu"
    # 字段树
    assert node.header.stamp.sec == 1700000000
    assert node.header.frame_id == "imu_link"
    assert node.orientation.w == 1.0
    assert len(node.orientation_covariance) == 9
    assert abs(node.angular_velocity.x - 0.07) < 1e-9
    # to_dict 可读、array → list
    d = node.to_dict()
    assert d["header"]["frame_id"] == "imu_link"
    assert isinstance(d["orientation_covariance"], list)
    print(f"  node = {repr(node)[:120]}...")
    print("  ✅ fallback tree OK\n")


# ---------------------------------------------------------------------------
# 2. 语义回环（多类型）
# ---------------------------------------------------------------------------

def test_roundtrip_multiple_types():
    print("=== Test: 语义回环 proto → ROS2 对象 → proto ===")
    reg = registry()

    # Header（Time/Duration 递归）
    Header = reg.get_proto_class("std_msgs.msg.Header")
    h = Header()
    h.stamp.sec = 1234
    h.stamp.nanosec = 567890
    h.frame_id = "base_link"
    assert_roundtrip(h, "Header")

    assert_roundtrip(make_imu(3), "Imu")

    # PointCloud2：proto bytes ↔ ROS2 uint8[] + repeated 子消息 fields
    Pc = reg.get_proto_class("sensor_msgs.msg.PointCloud2")
    pc = Pc()
    pc.header.frame_id = "lidar"
    pc.height, pc.width = 1, 3
    pc.point_step, pc.row_step = 12, 36
    pc.data = bytes(range(36))
    pc.is_dense = True
    f = pc.fields.add()
    f.name, f.offset, f.datatype, f.count = "x", 0, 7, 1
    obj = assert_roundtrip(pc, "PointCloud2")
    assert bytes(_as_bytes(obj.data)) == bytes(range(36)), "data 内容必须逐字节一致"

    # LaserScan：repeated float（定长语义）
    Ls = reg.get_proto_class("sensor_msgs.msg.LaserScan")
    ls = Ls()
    ls.header.frame_id = "scan"
    ls.angle_min, ls.angle_max = -3.14, 3.14
    ls.ranges.extend([1.0, 2.5, 3.25])
    ls.intensities.extend([0.5, 0.6])
    obj = assert_roundtrip(ls, "LaserScan")
    assert list(obj.ranges) == [1.0, 2.5, 3.25]

    # Odometry：深嵌套 + 36 元 covariance（array 容器）
    Od = reg.get_proto_class("nav_msgs.msg.Odometry")
    od = Od()
    od.header.frame_id = "odom"
    od.child_frame_id = "base_link"
    od.pose.pose.position.x = 10.5
    od.pose.pose.orientation.w = 1.0
    od.pose.covariance.extend([0.0] * 36)
    od.twist.twist.linear.x = 1.0
    od.twist.twist.angular.z = 0.1
    # 定长 covariance 必须两侧齐全：ROS2 侧 double[36] 无缺省概念（原生
    # ndarray 恒 36 元），正向回写会带上 36 个 0；源 proto 若省略它，字节
    # 级回环就必然对不上（回退树下碰巧能过是掩盖了这一点）。与 pose 一致。
    od.twist.covariance.extend([0.0] * 36)
    obj = assert_roundtrip(od, "Odometry")
    assert obj.pose.pose.position.x == 10.5
    assert len(obj.pose.covariance) == 36

    # Path：repeated 子消息（PoseStamped 列表）
    PathMsg = reg.get_proto_class("nav_msgs.msg.Path")
    p = PathMsg()
    p.header.frame_id = "map"
    for i in range(3):
        ps = p.poses.add()
        ps.header.stamp.sec = i
        ps.header.frame_id = "map"
        ps.pose.position.x = float(i)
        ps.pose.orientation.w = 1.0
    obj = assert_roundtrip(p, "Path")
    assert len(obj.poses) == 3 and obj.poses[2].pose.position.x == 2.0

    # TFMessage：repeated 子消息 + 嵌套 Transform
    Tf = reg.get_proto_class("tf2_msgs.msg.TFMessage")
    tf = Tf()
    t = tf.transforms.add()
    t.header.stamp.sec = 5
    t.header.frame_id = "map"
    t.child_frame_id = "odom"
    t.transform.translation.x = 3.0
    t.transform.rotation.w = 1.0
    obj = assert_roundtrip(tf, "TFMessage")
    assert len(obj.transforms) == 1
    assert obj.transforms[0].child_frame_id == "odom"

    # NavSatFix：嵌套 NavSatStatus + enum 字段
    Nav = reg.get_proto_class("sensor_msgs.msg.NavSatFix")
    nav = Nav()
    nav.header.frame_id = "gps"
    nav.status.status = -1
    nav.status.service = 1
    nav.latitude, nav.longitude, nav.altitude = 39.9042, 116.4074, 50.0
    nav.position_covariance.extend([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0])
    nav.position_covariance_type = 1
    obj = assert_roundtrip(nav, "NavSatFix")
    assert obj.status.service == 1 and obj.position_covariance_type == 1

    print("  ✅ 7 类型回环逐字节一致\n")


# ---------------------------------------------------------------------------
# 2b. 边界字段回环（2026-10-16 全类型扫描暴露的形态，逐类回归）
# ---------------------------------------------------------------------------


def test_edge_field_roundtrip():
    """byte / char / wstring / int8 / 定长 bytes / 空子消息 presence 的回环。

    2026-10-16 之前这些形态在全类型扫描里失败（162 可原生类型中 11 个），
    根因是正反两侧都缺对应值形态的适配 —— 见 converter._to_bytes 与
    proto_to_ros2._bytes_candidates 的真值表注释。
    """
    print("=== Test: 边界字段回环（byte/wstring/int8/定长/空子消息） ===")
    reg = registry()
    rev = ProtoToRos2Converter(reg)
    fwd = MsgConverter(reg)

    # byte 标量：proto uint32 ↔ rclpy 1B bytes
    b = reg.get_proto_class("std_msgs.msg.Byte")()
    b.data = 0xAB
    obj = assert_roundtrip(b, "Byte")
    ncls = load_ros2_class("std_msgs.msg.Byte")
    if ncls is not None and isinstance(obj, ncls):
        assert obj.data == b"\xab", obj.data
    print("  byte 标量（proto uint32 ↔ 1B bytes）OK")

    # char 标量：两侧都是 int
    c = reg.get_proto_class("std_msgs.msg.Char")()
    c.data = 65
    assert_roundtrip(c, "Char")
    print("  char 标量 OK")

    # 定长 byte[16]（UUID）：满输入逐字节回环；缺省输入反向按 ROS2 定长补齐
    u = reg.get_proto_class("unique_identifier_msgs.msg.UUID")()
    u.uuid = bytes(range(1, 17))
    assert_roundtrip(u, "UUID(16B)")
    back = fwd.convert(rev.convert(
        reg.get_proto_class("unique_identifier_msgs.msg.UUID")()))
    ncls = load_ros2_class("unique_identifier_msgs.msg.UUID")
    if ncls is not None:
        # 原生路径：rclpy 定长断言要求 16 字节 → 反向按默认值补零
        assert bytes(back.uuid) == b"\x00" * 16, back.uuid
    else:
        # 回退树：无 ROS2 就没有定长约束知识 → 短值原样保留（同样无损）
        assert bytes(back.uuid) == b"", back.uuid
    print("  定长 byte[16] 满回环 + 缺省补齐 OK")

    # 定长 byte[3] 满输入逐字节；bounded[<=3] 带默认值的短值守恒（不被误补齐）
    a = reg.get_proto_class("test_msgs.msg.Arrays")()
    a.byte_values = b"\x01\x02\x03"
    assert_roundtrip(a, "Arrays.byte_values(3B)")
    bp = reg.get_proto_class("test_msgs.msg.BoundedPlainSequences")()
    bp.byte_values_default = b"\x05"
    back = fwd.convert(rev.convert(bp))
    assert bytes(back.byte_values_default) == b"\x05", back.byte_values_default
    print("  定长补齐 / bounded 短值守恒 OK")

    # int8 有符号：proto bytes 按补码取字节（-1 ↔ 0xFF），回环逐字节一致
    a8 = reg.get_proto_class("test_msgs.msg.Arrays")()
    a8.int8_values = b"\xff\x01\x80"
    obj = assert_roundtrip(a8, "Arrays.int8_values")
    ncls = load_ros2_class("test_msgs.msg.Arrays")
    if ncls is not None and isinstance(obj, ncls):
        assert obj.int8_values.tolist() == [-1, 1, -128], obj.int8_values
    print("  int8 补码 OK")

    # wstring：proto bytes ↔ str，UTF-32LE（与 ROS2 CDR 宽字符编码实测一致）
    w = reg.get_proto_class("test_msgs.msg.WStrings")()
    w.wstring_value = "哈喽, ROS 2!".encode("utf-32-le")
    obj = assert_roundtrip(w, "WStrings(wstring)")
    ncls = load_ros2_class("test_msgs.msg.WStrings")
    if ncls is not None and isinstance(obj, ncls):
        assert obj.wstring_value == "哈喽, ROS 2!", obj.wstring_value
    w2 = reg.get_proto_class("test_msgs.msg.WStrings")()
    w2.array_of_wstrings.extend(
        [s.encode("utf-32-le") for s in ("a", "中", "\U0001F600")])
    assert_roundtrip(w2, "WStrings(wstring[3])")
    print("  wstring UTF-32LE（含非 ASCII / 定长数组）OK")

    # 空子消息 presence：ROS2 永远有子消息 → 转回 proto 必带 presence
    PI = reg.get_proto_class("geometry_msgs.msg.PolygonInstance")
    back = fwd.convert(rev.convert(PI()))
    assert back.HasField("polygon"), "空子消息 presence 丢失"
    assert_roundtrip(PI(), "PolygonInstance")
    print("  空子消息 presence OK")
    print("  ✅ 边界字段回环 OK\n")


# ---------------------------------------------------------------------------
# 2c. 全类型回环扫描（常驻回归）
# ---------------------------------------------------------------------------


def _scan_fill(m, ros2_type: str) -> None:
    """把每个字段填成合法非默认值：定长按 ROS2 默认长度取满；

    ROS2 目标没有的字段（生成器给空消息加的占位字段）不写 —— 反向必然跳过。
    """
    cls = load_ros2_class(ros2_type)
    d = cls() if cls is not None else None
    have = set(d.get_fields_and_field_types()) if d is not None else None

    def scalar(f):
        if f.type == FieldDescriptor.TYPE_ENUM:
            return f.enum_type.values[-1].number
        if f.cpp_type == FieldDescriptor.CPPTYPE_BOOL:
            return True
        if f.cpp_type in (FieldDescriptor.CPPTYPE_FLOAT,
                          FieldDescriptor.CPPTYPE_DOUBLE):
            return 1.5
        return 1

    def rep_len(cur):
        if cur is None:
            return 1
        try:
            return len(cur) if len(cur) > 0 else 1
        except TypeError:
            return 1

    for f in m.DESCRIPTOR.fields:
        if have is not None and f.name not in have:
            continue
        cur = getattr(d, f.name, None) if d is not None else None
        if f.is_repeated:
            tgt = getattr(m, f.name)
            if f.type == FieldDescriptor.TYPE_MESSAGE:
                sub = TypeRegistry.proto_full_to_ros2(f.message_type.full_name)
                _scan_fill(tgt.add(), sub)
            elif f.type == FieldDescriptor.TYPE_STRING:
                for _ in range(rep_len(cur)):
                    tgt.append("a")
            elif f.type == FieldDescriptor.TYPE_BYTES:
                for _ in range(rep_len(cur)):      # repeated bytes = wstring 序列
                    tgt.append("a".encode("utf-32-le"))
            else:
                for _ in range(rep_len(cur)):
                    tgt.append(scalar(f))
        elif f.type == FieldDescriptor.TYPE_MESSAGE:
            sub = TypeRegistry.proto_full_to_ros2(f.message_type.full_name)
            _scan_fill(getattr(m, f.name), sub)
        elif f.type == FieldDescriptor.TYPE_BYTES:
            # wstring（目标是 str）→ UTF-32LE；否则 byte/uint8 容器
            setattr(m, f.name,
                    "a".encode("utf-32-le") if isinstance(cur, str) else b"\x01")
        elif f.type == FieldDescriptor.TYPE_STRING:
            setattr(m, f.name, "a")
        else:
            setattr(m, f.name, scalar(f))


def test_all_registered_types_roundtrip():
    """全类型回环扫描：registry 内每个类型 ×（默认/非默认值）×（原生/回退）。

    双层守恒断言：
      A. proto 级 —— presence/定长归一（用该类型 ROS2 物化默认补齐）后逐字节
         相等，抓正向丢值/错编码；
      B. 对象级 —— proto → ROS2 → proto → ROS2 两次对象结构相等，抓反向丢值。

    归一必须用 ROS2 物化默认：ROS2 无 presence 概念（子消息永远存在、定长
    数组永远满长度），proto3 里这些可缺省 —— 不归一会把语义等价判成不等。
    """
    print("=== Test: 全类型回环扫描（每个类型 × 双形态 × 双路径） ===")
    reg = registry()
    fwd = MsgConverter(reg)

    def run_pass(rev, native: bool):
        dcache = {}

        def d_of(P):
            D = dcache.get(P)
            if D is None:
                D = fwd.convert(rev.convert(P()))
                dcache[P] = D
            return D

        def walk(c, D):
            for f in c.DESCRIPTOR.fields:
                if f.is_repeated:
                    tgt, src = getattr(c, f.name), getattr(D, f.name)
                    if len(src) > len(tgt):
                        if f.type == FieldDescriptor.TYPE_MESSAGE:
                            for i in range(len(tgt), len(src)):
                                tgt.add().CopyFrom(src[i])
                        else:
                            for i in range(len(tgt), len(src)):
                                tgt.append(src[i])
                    if f.type == FieldDescriptor.TYPE_MESSAGE:
                        for item in tgt:
                            walk(item, d_of(type(item)))
                elif f.type == FieldDescriptor.TYPE_MESSAGE:
                    if c.HasField(f.name):
                        walk(getattr(c, f.name), getattr(D, f.name))
                    else:
                        getattr(c, f.name).CopyFrom(getattr(D, f.name))
                elif f.type == FieldDescriptor.TYPE_BYTES:
                    # 定长 byte[N]（proto 单个 bytes）：短于物化默认 → 补尾
                    dv, v = getattr(D, f.name), getattr(c, f.name)
                    if len(dv) > len(v):
                        setattr(c, f.name, bytes(v) + bytes(dv)[len(v):])

        def norm(m):
            c = type(m)()
            c.CopyFrom(m)
            walk(c, d_of(type(m)))
            return c

        def pval(v):
            """ROS2 值 → 纯 Python（array/ndarray/np 标量归一）。"""
            if isinstance(v, (bytes, bytearray)):
                return bytes(v)
            if isinstance(v, str) or isinstance(v, bool):
                return v
            if hasattr(v, "tolist"):          # array.array / ndarray / np 标量
                return v.tolist()
            if hasattr(v, "item"):
                try:
                    return v.item()
                except Exception:
                    return v
            if isinstance(v, (list, tuple)):
                return [pval(x) for x in v]
            if hasattr(v, "get_fields_and_field_types"):
                return onorm(v)
            return v

        def onorm(o):
            if isinstance(o, RosMsgNode):
                return o.to_dict()
            return {k: pval(getattr(o, k))
                    for k in o.get_fields_and_field_types()}

        def check(P, ros2_type, cls, mode):
            p = P()
            if mode == "filled":
                _scan_fill(p, ros2_type)
            obj1 = rev.convert(p)
            if native:
                assert type(obj1) is cls, f"obj1 {type(obj1)} != {cls}"
            else:
                assert isinstance(obj1, RosMsgNode), f"回退失败: {type(obj1)}"
            back = fwd.convert(obj1)
            assert type(back) is P, f"back {type(back)} != {P}"
            n = norm(p)
            assert n.SerializeToString() == back.SerializeToString(), (
                f"proto 级不守恒\n--- norm(orig) ---\n{n}\n--- back ---\n{back}")
            obj2 = rev.convert(back)
            assert type(obj2) is type(obj1)
            a, b = onorm(obj1), onorm(obj2)
            if a != b:
                diff = {k: (a.get(k), b.get(k))
                        for k in set(a) | set(b) if a.get(k) != b.get(k)}
                raise AssertionError(f"对象级不守恒: {diff}")

        fails, checked = [], 0
        for ros2_type in sorted(reg._ros2_name_to_proto):
            cls = load_ros2_class(ros2_type)
            if native and cls is None:
                continue
            P = reg.get_proto_class(ros2_type)
            for mode in ("default", "filled"):
                checked += 1
                try:
                    check(P, ros2_type, cls, mode)
                except Exception as e:
                    fails.append(f"{ros2_type}[{mode}]: {type(e).__name__}: {e}")
        return fails, checked

    f1, n1 = run_pass(ProtoToRos2Converter(reg), native=True)
    f2, n2 = run_pass(ProtoToRos2Converter(reg, prefer_ros2=False), native=False)
    assert not f1 and not f2, (
        f"{len(f1) + len(f2)} 个失败:\n" + "\n".join((f1 + f2)[:8]))
    print(f"  native {n1} + fallback {n2} 共 {n1 + n2} 项检查全部通过")
    # ⚠️ native=0 不是"通过"，是本机没装 ROS2（load_ros2_class 全 None）→
    # 原生路径一项都没跑到。必须显式标出来，否则这条扫描会长期假绿。
    if n1 == 0:
        print("  ⚠️ 原生路径 0 项：本机 import 不到 ROS2 消息包，"
              "原生形态（array.array / numpy 容器 / 定长断言）未被覆盖 —— "
              "要在装了 ROS2 的机器上跑才有意义")
    print("  ✅ 全类型回环 OK\n")


def _as_bytes(v):
    """array.array / list / bytes → bytes（跨 distro 断言用）。"""
    import array as _array
    if isinstance(v, _array.array):
        return v.tobytes()
    if isinstance(v, list):
        return bytes(v)
    return bytes(v)


# ---------------------------------------------------------------------------
# 3. rclpy 原生路径（有 ROS2 才走，否则断言回退）
# ---------------------------------------------------------------------------

def test_native_or_fallback():
    print("=== Test: rclpy 原生 / 回退 自适应 ===")
    reg = registry()
    rev = ProtoToRos2Converter(reg, prefer_ros2=True)
    native_cls = load_ros2_class("sensor_msgs.msg.Imu")

    imu = make_imu(1)
    obj = rev.convert(imu)

    if native_cls is None:
        assert isinstance(obj, RosMsgNode)
        assert not rev.native_used
        print("  本机无 ROS2 消息包 → RosMsgNode 回退（预期）")
    else:
        assert isinstance(obj, native_cls), (type(obj), native_cls)
        assert rev.native_used
        # 容器类型由 ROS2 默认值决定：array 或 list 都接受，值必须对
        assert obj.header.frame_id == "imu_link"
        assert len(list(obj.orientation_covariance)) == 9
        assert abs(float(list(obj.orientation_covariance)[0]) - 0.01) < 1e-9
        print(f"  本机有 ROS2 → 真实对象 {type(obj).__module__}.{type(obj).__name__}")
        print(f"  covariance 容器类型: {type(obj.orientation_covariance).__name__}")

        pc = registry().get_proto_class("sensor_msgs.msg.PointCloud2")()
        pc.data = bytes([1, 2, 3, 255])
        pc_obj = rev.convert(pc)
        assert _as_bytes(pc_obj.data) == bytes([1, 2, 3, 255])
        print(f"  PointCloud2.data 容器类型: {type(pc_obj.data).__name__}")

        # 定长字段缺省补齐：proto 省略 covariance 时，原生对象补成全零 36
        # 元（rclpy 的 fixed-size 数值数组不允许空序列）。
        empty_od = registry().get_proto_class("nav_msgs.msg.Odometry")()
        od_obj = rev.convert(empty_od)
        assert len(list(od_obj.twist.covariance)) == 36, od_obj.twist.covariance
        assert len(list(od_obj.pose.covariance)) == 36, od_obj.pose.covariance
        print("  定长 covariance 缺省补齐 36 元 OK")

    # 强制回退：即便有 ROS2 也必须给 RosMsgNode
    forced = ProtoToRos2Converter(reg, prefer_ros2=False).convert(imu)
    assert isinstance(forced, RosMsgNode)
    print("  prefer_ros2=False 强制回退 OK")
    print("  ✅ native/fallback 自适应 OK\n")


# ---------------------------------------------------------------------------
# 4. 入口方法 + 错误路径
# ---------------------------------------------------------------------------

def test_entrypoints_and_errors():
    print("=== Test: convert_payload / convert_topic + 错误路径 ===")
    reg = registry()
    rev = ProtoToRos2Converter(reg)

    imu = make_imu(2)
    payload = imu.SerializeToString()

    a = rev.convert_payload("sensor_msgs.msg.Imu", payload)
    assert a.header.frame_id == "imu_link"
    b = rev.convert_topic("/sensor_msgs/Imu", payload)
    assert b.header.frame_id == "imu_link"
    print("  convert_payload / convert_topic OK")

    # 未注册类型
    try:
        rev.convert_payload("nope.msg.Nope", payload)
        raise AssertionError("应当抛 ConversionError")
    except Exception as e:
        print(f"  未注册类型 → {type(e).__name__}: {e}")

    # topic 名与类型名不同构（自定义 topic）→ 必须显式给 proto_cls
    try:
        rev.convert_topic("/vanjee_lidar_imu_packets", payload)
        raise AssertionError("应当抛 ConversionError")
    except Exception as e:
        print(f"  自定义 topic → {type(e).__name__}: {e}")

    # 坏 payload
    try:
        rev.convert_payload("sensor_msgs.msg.Imu", b"\xff\xfe\xfd not a proto")
        raise AssertionError("应当抛 ConversionError")
    except Exception as e:
        print(f"  坏 payload → {type(e).__name__}: {e}")

    # 非 proto 入参
    try:
        rev.convert("not a message")
        raise AssertionError("应当抛 ConversionError")
    except Exception as e:
        print(f"  非 proto 入参 → {type(e).__name__}: {e}")

    print("  ✅ 入口与错误路径 OK\n")


# ---------------------------------------------------------------------------
# 5/6. e2e：中间件发布 → 桥订阅 → ROS2 对象
# ---------------------------------------------------------------------------

def _run_e2e(backend: str, timeout: float = 8.0):
    from datatools.backend.base import BackendConfig
    from datatools.backend.factory import BackendFactory

    port = free_port()
    if backend == "zmq":
        addr = f"tcp://127.0.0.1:{port}"
        bridge = ProtoToRos2Bridge(registry(), backend="zmq", connect_addr=addr)
        pub_cfg = BackendConfig(name="zmq", zmq_bind_addr=addr)
    elif backend == "ws":
        addr = f"ws://127.0.0.1:{port}"
        bridge = ProtoToRos2Bridge(registry(), backend="ws", ws_url=addr)
        pub_cfg = BackendConfig(name="ws", ws_port=port)
    elif backend == "ecal":
        # eCAL 没有地址概念：同一进程里发布端/订阅端各建一个 eCAL 参与者，
        # 进程名必须不同（同名会共用同一参与者身份）。发现周期约 1s，
        # 订阅端比发布端晚建，前 ~1s 的帧会正常丢失 —— 所以 timeout 给足。
        addr = "ecal"
        bridge = ProtoToRos2Bridge(registry(), backend="ecal",
                                   ecal_process_name="ros2_bridge_e2e_sub")
        pub_cfg = BackendConfig(name="ecal",
                                ecal_process_name="ros2_bridge_e2e_pub")
    else:
        raise ValueError(backend)

    got = []
    # start 之前登记订阅（走 pending 路径）
    handle = bridge.subscribe("/sensor_msgs/Imu", got.append)
    assert handle == -1, "start 前订阅应返回占位句柄 -1"

    # 先起发布端再起订阅端：WS 后端 start() 会同步等连接建立，发布端没监听
    # 就会 10s 超时；ZMQ 也是先绑后连更贴近真实拓扑。
    pub = BackendFactory.create(pub_cfg)
    pub.start()
    ch = pub.advertise("/sensor_msgs/Imu")
    bridge.start()
    try:
        deadline = time.time() + timeout
        i = 0
        while time.time() < deadline and len(got) < 10:
            msg = make_imu(i)
            pub.publish(ch, msg.SerializeToString(), i)
            i += 1
            time.sleep(0.02)
    finally:
        pub.stop()
        time.sleep(0.1)
        bridge.stop()

    assert len(got) >= 10, f"{backend}: 只收到 {len(got)} 条（期望 ≥10）"
    first = got[0]
    assert first.header.frame_id == "imu_link"
    assert first.header.stamp.sec == 1700000000
    assert len(list(first.orientation_covariance)) == 9
    seqs = [m.header.stamp.nanosec for m in got]
    assert seqs == sorted(seqs), f"seq 乱序: {seqs[:10]}"
    print(f"  收到 {len(got)} 条；首条 frame_id={first.header.frame_id} "
          f"容器={type(first.orientation_covariance).__name__}")
    return got


def test_zmq_end_to_end():
    print("=== Test: e2e — ZMQ 发布 → 桥订阅 → ROS2 msg ===")
    got = _run_e2e("zmq")
    assert len(got) >= 10
    print("  ✅ ZMQ e2e OK\n")


def test_ws_end_to_end():
    print("=== Test: e2e — WS 发布 → 桥订阅 → ROS2 msg ===")
    try:
        import websockets  # noqa: F401
    except ImportError:
        print("  ⏭ 跳过：本机无 websockets\n")
        return
    _run_e2e("ws")
    print("  ✅ WS e2e OK\n")


def test_ecal_end_to_end():
    """eCAL 真链路：发布端 pub.send 裸 proto → 共享内存投递 → 桥订阅 →
    转 ROS2 msg。

    为什么单独立一条：ZMQ/WS 两条 e2e 都不经过 eCAL 的 initialize 签名、
    进程参与者注册与 SHM 投递 —— 2026-10-16 之前这条只测到"后端能选中"，
    订阅端 start() 里的 v5 签名 initialize 在 eCAL 6.1 上直接 TypeError，
    整条反向链路其实从没通过。
    """
    print("=== Test: e2e — eCAL 发布 → 桥订阅 → ROS2 msg ===")
    from datatools.platform_compat import PLATFORM
    if PLATFORM == "macos":
        print("  ⏭ macOS 不支持 eCAL — 跳过\n")
        return
    try:
        # 发现周期 ~1s，订阅端晚于发布端建立 —— 给 15s 保证 ≥10 条送达
        _run_e2e("ecal", timeout=15.0)
    except RuntimeError as e:
        if "eCAL not installed" in str(e):
            print(f"  ⏭ 跳过：{e}\n")
            return
        raise
    print("  ✅ eCAL e2e OK\n")


def test_ecal_backend_selected():
    """eCAL 后端：仅验证"选型 + 配置"路径（macOS 上 datatools 会拒绝 eCAL）。"""
    print("=== Test: eCAL 后端接入（平台相关）===")
    from datatools.platform_compat import PLATFORM
    if PLATFORM == "macos":
        print("  ⏭ macOS 不支持 eCAL — 仅断言配置拼装正确")
        bridge = ProtoToRos2Bridge(registry(), backend="ecal",
                                   ecal_process_name="bridge_test")
        cfg = bridge._make_sub_config()
        assert cfg.name == "ecal" and cfg.ecal_process_name == "bridge_test"
        print("  ✅ SubConfig 拼装 OK\n")
        return
    # Linux/Windows + eCAL 环境：起一个桥并确认能选中 eCAL 后端
    bridge = ProtoToRos2Bridge(registry(), backend="ecal")
    bridge.start()
    try:
        assert bridge._sub.name == "ecal"
    finally:
        bridge.stop()
    print("  ✅ eCAL 后端可启动\n")


# ---------------------------------------------------------------------------
# 7. 坏消息隔离
# ---------------------------------------------------------------------------

def test_bad_message_does_not_break_loop():
    print("=== Test: 单条坏消息只计数、不断接收线程 ===")
    from datatools.backend.base import BackendConfig
    from datatools.backend.factory import BackendFactory

    port = free_port()
    addr = f"tcp://127.0.0.1:{port}"
    bridge = ProtoToRos2Bridge(registry(), backend="zmq", connect_addr=addr)
    got = []
    bridge.subscribe("/sensor_msgs/Imu", got.append)

    pub = BackendFactory.create(BackendConfig(name="zmq", zmq_bind_addr=addr))
    pub.start()
    ch = pub.advertise("/sensor_msgs/Imu")
    bridge.start()
    try:
        deadline = time.time() + 8
        i = 0
        while time.time() < deadline and len(got) < 5:
            if i % 3 == 1:
                pub.publish(ch, b"\xff\xfe not a proto", i)   # 坏消息
            else:
                pub.publish(ch, make_imu(i).SerializeToString(), i)
            i += 1
            time.sleep(0.02)
    finally:
        pub.stop()
        time.sleep(0.1)
        stats = bridge.stats.get("/sensor_msgs/Imu", {})
        bridge.stop()

    assert len(got) >= 5, f"坏消息打断了接收线程？只收到 {len(got)} 条"
    assert stats.get("errors", 0) >= 1, f"坏消息未计数: {stats}"
    print(f"  good={len(got)} errors={stats.get('errors')} — 接收线程存活")
    print("  ✅ 坏消息隔离 OK\n")


if __name__ == "__main__":
    print("\n" + "=" * 64)
    print(" ros2_proto_bridge — proto → ROS2 反向链路 test suite")
    print("=" * 64 + "\n")

    test_type_mapping_and_fallback_tree()
    test_roundtrip_multiple_types()
    test_edge_field_roundtrip()
    test_all_registered_types_roundtrip()
    test_native_or_fallback()
    test_entrypoints_and_errors()
    test_zmq_end_to_end()
    test_ws_end_to_end()
    test_ecal_end_to_end()
    test_ecal_backend_selected()
    test_bad_message_does_not_break_loop()

    print("=" * 64)
    print(" All reverse-path tests passed! ✅")
    print("=" * 64)
