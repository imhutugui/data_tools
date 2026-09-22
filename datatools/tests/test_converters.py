#!/usr/bin/env python3
"""
datatools 转换器单元测试 —— 覆盖 ROS1 (ros1msg) 与 ROS2 (cdr) 两种编码的
livox_ros_driver2/CustomMsg 与 sensor_msgs/Imu 解析。

用法::

    python -m datatools.tests.test_converters
    python datatools/tests/test_converters.py

退出码 0 = 全部通过，1 = 有失败。

设计要点：
- ROS2 消息用 ``mcap_ros2._cdr.CdrWriter`` 构造（自动处理 4 字节封装头与类型对齐）。
- ROS1 消息用 ``struct`` 手工拼装：紧凑、无对齐、Header 含 ``seq``。
- 不依赖 ROS 环境，也不依赖 MCAP 文件，纯合成字节。
"""

from __future__ import annotations

import io
import os
import struct
import sys
from typing import List, Tuple

_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _PROJECT_ROOT not in sys.path:
    sys.path.insert(0, _PROJECT_ROOT)

import datatools.proto  # noqa: F401  (注入 ros2_std sys.path)
from datatools.proto.ros2_std.sensor_msgs.msg import Imu_pb2, PointCloud2_pb2
from datatools.source.base import RawMessage
from datatools.transform.registry import ConverterRegistry


# ═══════════════════════════════════════════════════════════
# 合成消息构造
# ═══════════════════════════════════════════════════════════
_LIVOX_POINTS: List[Tuple[int, float, float, float, int]] = [
    # offset_time_ns, x, y, z, reflectivity
    (0, 1.0, 2.0, 3.0, 10),
    (1000, -4.5, 5.25, 6.0, 20),
    (2000, 0.0, 0.0, 0.0, 30),  # 0 点，转换器应过滤
]
_EXPECTED_POINTS = _LIVOX_POINTS[:2]  # 0 点被丢弃


def _make_ros2_custommsg(
    sec: int = 1734946615, nanosec: int = 318510771, frame_id: str = "livox_frame",
) -> bytes:
    """ROS2 CDR 版 livox_ros_driver2/CustomMsg。"""
    from mcap_ros2._cdr import CdrWriter

    w = CdrWriter(io.BytesIO())
    w.write_int32(sec)
    w.write_uint32(nanosec)
    w.write_string(frame_id)
    w.write_uint64(sec * 1_000_000_000 + nanosec)   # timebase
    w.write_uint32(len(_LIVOX_POINTS))               # point_num
    w.write_uint8(0)                                 # lidar_id
    w.write_uint8_array([0, 0, 0])                   # rsvd[3] 固定数组，无长度前缀
    w.write_uint32(len(_LIVOX_POINTS))               # points 序列长度前缀
    for off, x, y, z, refl in _LIVOX_POINTS:
        w.write_uint32(off)
        w.write_float32(x)
        w.write_float32(y)
        w.write_float32(z)
        w.write_uint8(refl)
        w.write_uint8(0)                             # tag
        w.write_uint8(0)                             # line
    return w.output.getvalue()


def _make_ros1_custommsg(
    seq: int = 19, sec: int = 1734946615, nanosec: int = 318510771,
    frame_id: bytes = b"livox_frame",
) -> bytes:
    """ROS1 (ros1msg) 版 CustomMsg：紧凑、无对齐、Header 含 seq。"""
    out = bytearray()
    out += struct.pack("<III", seq, sec, nanosec)       # Header: seq, secs, nsecs
    out += struct.pack("<I", len(frame_id)) + frame_id  # frame_id
    out += struct.pack("<Q", sec * 1_000_000_000 + nanosec)  # timebase
    out += struct.pack("<I", len(_LIVOX_POINTS))        # point_num
    out += struct.pack("<B", 0)                         # lidar_id
    out += b"\x00\x00\x00"                              # rsvd[3]
    out += struct.pack("<I", len(_LIVOX_POINTS))        # points 序列长度前缀
    for off, x, y, z, refl in _LIVOX_POINTS:
        # 每点 19 字节：uint32 + 3×float32 + 3×uint8，无 padding
        out += struct.pack("<IfffBBB", off, x, y, z, refl, 0, 0)
    return bytes(out)


def _make_ros2_imu(
    sec: int = 1734946615, nanosec: int = 334758547, frame_id: str = "livox_frame",
    ax: float = 0.1, ay: float = 0.2, az: float = 9.81,
    wx: float = 0.01, wy: float = 0.02, wz: float = 0.03,
) -> bytes:
    """ROS2 CDR 版 sensor_msgs/Imu。"""
    from mcap_ros2._cdr import CdrWriter

    w = CdrWriter(io.BytesIO())
    w.write_int32(sec)
    w.write_uint32(nanosec)
    w.write_string(frame_id)
    w.write_float64_array([0.0, 0.0, 0.0, 1.0])   # orientation
    w.write_float64_array([0.0] * 9)              # orientation_covariance
    w.write_float64_array([wx, wy, wz])           # angular_velocity
    w.write_float64_array([0.0] * 9)              # angular_velocity_covariance
    w.write_float64_array([ax, ay, az])           # linear_acceleration
    w.write_float64_array([0.0] * 9)              # linear_acceleration_covariance
    return w.output.getvalue()


def _make_ros1_imu(
    seq: int = 643, sec: int = 1734946615, nanosec: int = 334758547,
    frame_id: bytes = b"livox_frame",
    ax: float = 0.1, ay: float = 0.2, az: float = 9.81,
    wx: float = 0.01, wy: float = 0.02, wz: float = 0.03,
) -> bytes:
    """ROS1 (ros1msg) 版 Imu：紧凑、无对齐、Header 含 seq。"""
    out = bytearray()
    out += struct.pack("<III", seq, sec, nanosec)
    out += struct.pack("<I", len(frame_id)) + frame_id
    out += struct.pack("<4d", 0.0, 0.0, 0.0, 1.0)     # orientation
    out += struct.pack("<9d", *([0.0] * 9))           # orientation_covariance
    out += struct.pack("<3d", wx, wy, wz)             # angular_velocity
    out += struct.pack("<9d", *([0.0] * 9))           # angular_velocity_covariance
    out += struct.pack("<3d", ax, ay, az)             # linear_acceleration
    out += struct.pack("<9d", *([0.0] * 9))           # linear_acceleration_covariance
    return bytes(out)


# ═══════════════════════════════════════════════════════════
# 测试用例
# ═══════════════════════════════════════════════════════════
class _Checker:
    def __init__(self) -> None:
        self.failures: List[str] = []

    def check(self, name: str, cond: bool, detail: str = "") -> None:
        if cond:
            print(f"    OK   {name}")
        else:
            msg = f"    FAIL {name}" + (f"  ({detail})" if detail else "")
            print(msg)
            self.failures.append(msg)

    def approx(self, name: str, got: float, want: float, eps: float = 1e-6) -> None:
        self.check(name, abs(got - want) <= eps, f"got={got!r} want={want!r}")


def _decode_cloud(check: _Checker, out, tag: str) -> None:
    p = PointCloud2_pb2.PointCloud2()
    p.ParseFromString(out.payload)
    check.check(f"{tag}: width==2 (0 点被过滤)", p.width == 2, f"width={p.width}")
    check.check(f"{tag}: point_step==20", p.point_step == 20)
    check.check(f"{tag}: fields==x,y,z,intensity,time",
                [f.name for f in p.fields] == ["x", "y", "z", "intensity", "time"],
                str([f.name for f in p.fields]))
    check.check(f"{tag}: header.stamp==1734946615.318510771",
                p.header.stamp.sec == 1734946615 and p.header.stamp.nanosec == 318510771,
                f"{p.header.stamp.sec}.{p.header.stamp.nanosec}")

    for i, (off, x, y, z, refl) in enumerate(_EXPECTED_POINTS):
        gx, gy, gz, gi, gt = struct.unpack_from("<5f", p.data, i * 20)
        check.approx(f"{tag}: pt{i}.x", gx, x)
        check.approx(f"{tag}: pt{i}.y", gy, y)
        check.approx(f"{tag}: pt{i}.z", gz, z)
        check.approx(f"{tag}: pt{i}.intensity", gi, float(refl))
        check.approx(f"{tag}: pt{i}.time(sec)", gt, off * 1e-9)


def _decode_imu(check: _Checker, out, tag: str, sec: int, nanosec: int) -> None:
    m = Imu_pb2.Imu()
    m.ParseFromString(out.payload)
    check.check(f"{tag}: header.stamp",
                m.header.stamp.sec == sec and m.header.stamp.nanosec == nanosec,
                f"{m.header.stamp.sec}.{m.header.stamp.nanosec}")
    check.approx(f"{tag}: lin_acc.x", m.linear_acceleration.x, 0.1)
    check.approx(f"{tag}: lin_acc.y", m.linear_acceleration.y, 0.2)
    check.approx(f"{tag}: lin_acc.z", m.linear_acceleration.z, 9.81)
    check.approx(f"{tag}: ang_vel.x", m.angular_velocity.x, 0.01)
    check.approx(f"{tag}: ang_vel.y", m.angular_velocity.y, 0.02)
    check.approx(f"{tag}: ang_vel.z", m.angular_velocity.z, 0.03)


def _convert(reg: ConverterRegistry, schema: str, data: bytes, encoding: str):
    raw = RawMessage(
        topic="/t", schema_name=schema, timestamp_ns=0, log_time_ns=0,
        data=data, message_encoding=encoding,
    )
    return reg.convert(raw)


def test_custommsg_ros2(check: _Checker) -> None:
    print("  [CustomMsg / ROS2 cdr]")
    reg = ConverterRegistry()
    reg.register_standard_types()
    out = _convert(reg, "livox_ros_driver2/msg/CustomMsg",
                   _make_ros2_custommsg(), "cdr")
    check.check("ROS2 CustomMsg: converted", out is not None)
    if out is not None:
        _decode_cloud(check, out, "ROS2 CustomMsg")


def test_custommsg_ros1(check: _Checker) -> None:
    print("  [CustomMsg / ROS1 ros1msg]")
    reg = ConverterRegistry()
    reg.register_standard_types()
    out = _convert(reg, "livox_ros_driver2/CustomMsg",
                   _make_ros1_custommsg(), "ros1")
    check.check("ROS1 CustomMsg: converted", out is not None)
    if out is not None:
        _decode_cloud(check, out, "ROS1 CustomMsg")


def test_imu_ros2(check: _Checker) -> None:
    print("  [Imu / ROS2 cdr]")
    reg = ConverterRegistry()
    reg.register_standard_types()
    out = _convert(reg, "sensor_msgs/msg/Imu", _make_ros2_imu(), "cdr")
    check.check("ROS2 Imu: converted", out is not None)
    if out is not None:
        _decode_imu(check, out, "ROS2 Imu", 1734946615, 334758547)


def test_imu_ros1(check: _Checker) -> None:
    print("  [Imu / ROS1 ros1msg]")
    reg = ConverterRegistry()
    reg.register_standard_types()
    out = _convert(reg, "sensor_msgs/Imu", _make_ros1_imu(), "ros1")
    check.check("ROS1 Imu: converted", out is not None)
    if out is not None:
        _decode_imu(check, out, "ROS1 Imu", 1734946615, 334758547)


def test_ros1_ros2_differ(check: _Checker) -> None:
    """同一逻辑数据，ROS1/ROS2 编码字节不同；各自按对应编码解析结果一致。"""
    print("  [编码互不串扰]")
    reg = ConverterRegistry()
    reg.register_standard_types()
    ros1_bytes = _make_ros1_custommsg()
    ros2_bytes = _make_ros2_custommsg()
    check.check("ROS1/ROS2 CustomMsg 字节不同", ros1_bytes != ros2_bytes)

    # 用 ROS2 解析器解析 ROS1 字节会得到错误结果或 None（不应静默匹配预期点数）
    wrong = _convert(reg, "livox_ros_driver2/CustomMsg", ros1_bytes, "cdr")
    wrong_ok = False
    if wrong is not None:
        p = PointCloud2_pb2.PointCloud2()
        p.ParseFromString(wrong.payload)
        wrong_ok = p.width == 2 and p.point_step == 20
    check.check("ROS1 字节用 ROS2 解析不会误判为正确结果", not wrong_ok,
                "如通过说明编码路由失效")


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    print("=" * 64)
    print("  datatools converters unit test (ROS1 ros1msg / ROS2 cdr)")
    print("=" * 64)
    check = _Checker()
    for fn in (test_custommsg_ros2, test_custommsg_ros1,
               test_imu_ros2, test_imu_ros1, test_ros1_ros2_differ):
        fn(check)

    print("-" * 64)
    if check.failures:
        print(f"❌ FAILED: {len(check.failures)} check(s)")
        return 1
    print("✅ ALL CONVERTER TESTS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
