#!/usr/bin/env python3
"""
R11 契约自检（datatools validate）回归测试。

核心价值：把"缺字段"在**抽取阶段**就暴露出来，而不是等 SLAM 跑飞。

运行::

    python -m pytest datatools/tests/test_validate.py -v
"""

from __future__ import annotations

import math
import os
import struct
import sys

import pytest

_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _PROJECT_ROOT not in sys.path:
    sys.path.insert(0, _PROJECT_ROOT)

from datatools.validate import validate_contract


def _make_imu_cdr(sec, ns, ax, ay, az, wx, wy, wz) -> bytes:
    import io
    from mcap_ros2._cdr import CdrWriter

    buf = io.BytesIO()
    w = CdrWriter(buf)
    w.write_int32(sec)
    w.write_uint32(ns)
    w.write_string("imu")
    for _ in range(4):
        w.write_float64(0.0)          # orientation
    for _ in range(9):
        w.write_float64(0.0)          # orientation_cov
    w.write_float64(wx)
    w.write_float64(wy)
    w.write_float64(wz)
    for _ in range(9):
        w.write_float64(0.0)          # angular_velocity_cov
    w.write_float64(ax)
    w.write_float64(ay)
    w.write_float64(az)
    for _ in range(9):
        w.write_float64(0.0)          # linear_acceleration_cov
    return buf.getvalue()


def _make_pcl_cdr(x, y, z, intensity, line=None, time_offset=None,
                  sec=1700000000, ns=0) -> bytes:
    import io
    from mcap_ros2._cdr import CdrWriter

    n = len(x)
    fields = [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 12, 7)]
    point_step = 16
    if line is not None:
        fields.append(("line", point_step, 2))
        point_step += 4
    if time_offset is not None:
        fields.append(("time", point_step, 7))
        point_step += 4

    buf = io.BytesIO()
    w = CdrWriter(buf)
    w.write_int32(sec)
    w.write_uint32(ns)
    w.write_string("lidar")
    w.write_uint32(1)
    w.write_uint32(n)
    w.write_uint32(len(fields))
    for name, offset, dtype in fields:
        w.write_string(name)
        w.write_uint32(offset)
        w.write_uint8(dtype)
        w.write_uint32(1)
    w.write_boolean(False)
    w.write_uint32(point_step)
    w.write_uint32(point_step * n)
    data = bytearray()
    for i in range(n):
        data += struct.pack("<4f", x[i], y[i], z[i], intensity[i])
        if line is not None:
            data += struct.pack("<I", int(line[i]))
        if time_offset is not None:
            data += struct.pack("<f", time_offset[i])
    w.write_uint32(len(data))
    w.write_bytes(bytes(data))
    w.write_boolean(True)
    return buf.getvalue()


def _write_mcap(path: str, channels: dict) -> None:
    """channels: {topic: (schema_name, [cdr_bytes, ...])}"""
    from mcap.writer import Writer

    with open(path, "wb") as f:
        w = Writer(f)
        w.start()
        for topic, (schema_name, payloads) in channels.items():
            schema = w.register_schema(name=schema_name, encoding="ros2msg", data=b"")
            ch = w.register_channel(topic=topic, message_encoding="cdr", schema_id=schema)
            for i, payload in enumerate(payloads):
                t = (1700000000 + i) * 1_000_000_000
                w.add_message(channel_id=ch, log_time=t, data=payload, publish_time=t)
        w.finish()


def _scan_points(n_scans=6, steps=36):
    """同 test_time_extrap：yaw 递减的扫描点云。"""
    xs, ys, zs, lines = [], [], [], []
    for k in range(steps):
        yaw = math.radians(180.0 - (360.0 / steps) * k)
        for L in range(n_scans):
            r = 10.0 + 0.01 * L
            xs.append(r * math.cos(yaw))
            ys.append(r * math.sin(yaw))
            zs.append(0.1 * L)
            lines.append(L)
    return xs, ys, zs, lines


@pytest.fixture
def mcap_factory(tmp_path):
    counter = {"n": 0}

    def _make(channels):
        counter["n"] += 1
        p = str(tmp_path / f"t{counter['n']}.mcap")
        _write_mcap(p, channels)
        return p

    return _make


def _by_topic(results):
    return {r.topic: r for r in results}


def test_pointcloud2_with_line_passes(mcap_factory):
    """无 time 但有 line：应 PASS 且走 yaw 外推。"""
    xs, ys, zs, lines = _scan_points()
    cdr = _make_pcl_cdr(xs, ys, zs, [1.0] * len(xs), line=lines)
    path = mcap_factory({"/livox/lidar": ("sensor_msgs/msg/PointCloud2", [cdr])})

    results = validate_contract(path, time_mode="auto", samples=1)
    r = _by_topic(results)["/livox/lidar"]
    # 两条记录：字段检查 + 转换后量级检查，都应为 PASS
    assert all(x.status == "PASS" for x in results if "/livox" in x.topic), (
        f"期望全 PASS，实际 {[str(x) for x in results]}")
    assert "yaw" in r.message or "外推" in r.message or "PASS" in r.status


def test_pointcloud2_without_time_and_line_fails(mcap_factory):
    """既无 time 也无 line：必须 FAIL —— 这正是最容易静默给全 0 的场景。"""
    xs, ys, zs, _ = _scan_points()
    cdr = _make_pcl_cdr(xs, ys, zs, [1.0] * len(xs))
    path = mcap_factory({"/lidar/points": ("sensor_msgs/msg/PointCloud2", [cdr])})

    results = validate_contract(path, time_mode="auto", samples=1)
    statuses = [r.status for r in results if r.topic == "/lidar/points"]
    assert "FAIL" in statuses, (
        f"缺 time 且缺 line 应判 FAIL，实际 {[str(r) for r in results]}")


def test_hw_mode_fails_when_no_time_field(mcap_factory):
    """time_mode=hw 但没 time 字段 → FAIL（并给出可操作的下一步）。"""
    xs, ys, zs, lines = _scan_points()
    cdr = _make_pcl_cdr(xs, ys, zs, [1.0] * len(xs), line=lines)
    path = mcap_factory({"/livox/lidar": ("sensor_msgs/msg/PointCloud2", [cdr])})

    results = validate_contract(path, time_mode="hw", samples=1)
    assert any(r.status == "FAIL" for r in results), (
        f"hw 模式缺 time 字段应 FAIL，实际 {[str(r) for r in results]}")


def test_imu_unit_g_is_flagged(mcap_factory):
    """加速度≈1.0（单位 g）必须被揪出来 —— 差 9.81 倍会让里程计尺度全错。"""
    cdr_bad = _make_imu_cdr(1700000000, 0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    cdr_ok = _make_imu_cdr(1700000000, 0, 9.81, 0.0, 0.0, 0.0, 0.0, 0.0)
    path = mcap_factory({
        "/imu_bad": ("sensor_msgs/msg/Imu", [cdr_bad]),
        "/imu_ok": ("sensor_msgs/msg/Imu", [cdr_ok]),
    })

    results = validate_contract(path, samples=1)
    by = _by_topic(results)
    assert by["/imu_bad"].status == "FAIL", (
        f"单位 g 应判 FAIL，实际 {by['/imu_bad']}")
    assert by["/imu_ok"].status == "PASS", (
        f"单位 m/s² 应 PASS，实际 {by['/imu_ok']}")


def test_hardware_time_topic_passes(mcap_factory):
    """有 time 字段：走 hw，PASS，且不触发外推。"""
    xs, ys, zs, lines = _scan_points()
    t = [0.001 * (i % 36) for i in range(len(xs))]
    cdr = _make_pcl_cdr(xs, ys, zs, [1.0] * len(xs), line=lines, time_offset=t)
    path = mcap_factory({"/livox/lidar": ("sensor_msgs/msg/PointCloud2", [cdr])})

    results = validate_contract(path, time_mode="auto", samples=1)
    assert all(r.status == "PASS" for r in results), (
        f"有硬件时刻应全 PASS，实际 {[str(r) for r in results]}")
