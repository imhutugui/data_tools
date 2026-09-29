#!/usr/bin/env python3
"""
R6.2 逐点时刻外推（yaw 模式）回归测试。

背景
----
``run_slam_test_v2.py`` 里原先有一份 ``extrap_yaw``，它是**死代码**（零调用点），
而且单位是错的：按 yaw 极差归一化到 ``[0,1]``，而 slam_common 的 ``lidar.bin``
第 5 列要的是**秒** —— 把 0.1 s 的扫描当成 1 s，去畸变尺度错 10 倍，轨迹必崩。

现在外推下沉到 ``datatools/transform/time_extrap.py``，与基准
``slam_common/tools/bag_extract.py::yaw_time_offsets`` 逐行对齐。

本文件最关键的一条断言（§2.6 的验收判据，防止"值非 0 就算过"蒙混过关）：

    **若 ``max(t_off) ≈ 1.0``，就是又写成了归一化值。**

运行::

    python -m pytest datatools/tests/test_time_extrap.py -v
"""

from __future__ import annotations

import importlib.util
import math
import os
import struct
import sys

import numpy as np
import pytest

_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _PROJECT_ROOT not in sys.path:
    sys.path.insert(0, _PROJECT_ROOT)

from datatools.transform.time_extrap import (
    TimeExtrapError,
    yaw_time_offsets,
)

# 基准实现所在路径（slam_common 侧）
_BASELINE = r"E:/source/projects/slam_common/tools/bag_extract.py"


def _load_baseline():
    """按文件路径加载基准 bag_extract 模块（不把它当包导入）。"""
    if not os.path.exists(_BASELINE):
        return None
    spec = importlib.util.spec_from_file_location("_slam_common_bag_extract", _BASELINE)
    if spec is None or spec.loader is None:
        return None
    mod = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(mod)
    except Exception:  # noqa: BLE001 - 基准脚本有 CLI 依赖，加载失败就跳过对比
        return None
    return getattr(mod, "yaw_time_offsets", None)


BASELINE_FN = _load_baseline()


# ═══════════════════════════════════════════════════════════════════
# 合成数据：模拟一台 10 Hz、6 线的旋转式雷达
#
# 时间模型（与基准一致）：雷达**顺时针**扫描，yaw 随消息序**递减**
# 从 +180° 到 -180°，因此 cur = (yaw_fp - yaw) / omega 单调递增。
# 若把方向搞反（yaw 递增），单调修正会每步 +360/omega，时间直接炸到秒级。
# ═══════════════════════════════════════════════════════════════════

def make_scan_points(n_scans: int = 6, steps: int = 36,
                     extra_bad_layer: bool = False):
    """生成一帧点云：每层 steps 个点，yaw 从 180° 递减。

    Returns:
        (xyzi float32 (N,4), line uint8 (N,))
    """
    rows = []
    lines = []
    for k in range(steps):                    # 时间序：k 越大越晚
        yaw_deg = 180.0 - (360.0 / steps) * k
        yaw = math.radians(yaw_deg)
        for L in range(n_scans):
            r = 10.0 + 0.01 * L
            rows.append((r * math.cos(yaw), r * math.sin(yaw), 0.1 * L, float(L)))
            lines.append(L)
    if extra_bad_layer:
        # 越界 layer：应被丢弃（基准 :370-371）
        rows.append((1.0, 0.0, 9.9, 99.0))
        lines.append(n_scans + 3)
    xyzi = np.asarray(rows, dtype=np.float32)
    return xyzi, np.asarray(lines, dtype=np.uint8)


# ═══════════════════════════════════════════════════════════════════
# 1. 与基准逐点比对
# ═══════════════════════════════════════════════════════════════════

@pytest.mark.skipif(BASELINE_FN is None,
                    reason=f"未找到基准实现 {_BASELINE}，跳过逐点比对")
def test_matches_baseline_elementwise():
    """与 slam_common/tools/bag_extract.py::yaw_time_offsets 逐点相等。

    这是 §2.6 的核心验收方式：两条路分别算，结果必须**逐点相等**。
    """
    xyzi, line = make_scan_points()
    mine = yaw_time_offsets(xyzi, line, n_scans=6, scan_rate=10.0)
    base = BASELINE_FN(xyzi, line, 6, 10.0)

    assert mine.shape == base.shape, (
        f"形状不一致：本实现 {mine.shape}，基准 {base.shape}。"
        "差一层锚点或越界 layer 的丢弃逻辑就会整体错位")
    np.testing.assert_array_equal(mine, base)


@pytest.mark.skipif(BASELINE_FN is None,
                    reason=f"未找到基准实现 {_BASELINE}，跳过逐点比对")
def test_matches_baseline_with_out_of_range_layer():
    """layer >= n_scans 的点被丢弃 —— 与基准一致。"""
    xyzi, line = make_scan_points(extra_bad_layer=True)
    mine = yaw_time_offsets(xyzi, line, n_scans=6, scan_rate=10.0)
    base = BASELINE_FN(xyzi, line, 6, 10.0)
    np.testing.assert_array_equal(mine, base)
    # 越界点确实被丢掉了
    assert mine.shape[0] < xyzi.shape[0]


# ═══════════════════════════════════════════════════════════════════
# 2. 单位验收：秒，不是归一化比例
# ═══════════════════════════════════════════════════════════════════

def test_time_offset_unit_is_seconds():
    """10 Hz 雷达满扫一圈，max(t_off) 必须在 0.1 s 量级。

    这条就是防止上次那个错误的判据：**max(t_off) ≈ 1.0 = 又写成归一化值**。
    写进 assert，不靠人眼看。
    """
    xyzi, line = make_scan_points(n_scans=6, steps=36)
    out = yaw_time_offsets(xyzi, line, n_scans=6, scan_rate=10.0)
    t = out[:, 4]

    omega = 0.361 * 10.0                 # deg/ms
    # 36 步覆盖 350°，理论最大 = 350 / 3.61 ms ≈ 0.0969 s
    expected_max = (360.0 / 36) * 35 / omega * 1e-3

    assert t.min() >= 0.0, f"出现负时刻：min={t.min()}"
    assert 0.05 < t.max() < 0.15, (
        f"max(t_off)={t.max():.4f}s 不在 0.1 s 量级（理论 {expected_max:.4f}s）。"
        "10 Hz 雷达一帧就是 0.1 s，差一个数量级说明单位又写错了")
    assert abs(t.max() - expected_max) < 1e-3, (
        f"max(t_off)={t.max():.6f} 与理论值 {expected_max:.6f} 不符")
    # 显式堵死"归一化到 [0,1]"这个历史错误形态
    assert not (0.9 < t.max() < 1.1), (
        f"max(t_off)≈1.0（实际 {t.max():.4f}）—— 这是把时间又写成了归一化比例，"
        "去畸变尺度会错 10 倍")


def test_scan_rate_scales_time_correctly():
    """scan_rate 翻倍 → 扫描周期减半 → t_off 减半（ω 是固定角速度模型的推论）。"""
    xyzi, line = make_scan_points()
    t10 = yaw_time_offsets(xyzi, line, n_scans=6, scan_rate=10.0)[:, 4].max()
    t20 = yaw_time_offsets(xyzi, line, n_scans=6, scan_rate=20.0)[:, 4].max()
    assert abs(t10 / t20 - 2.0) < 1e-3, (
        f"scan_rate 翻倍后 t_off 应减半，实际 {t10:.5f} vs {t20:.5f}")


# ═══════════════════════════════════════════════════════════════════
# 3. 四条关键语义
# ═══════════════════════════════════════════════════════════════════

def test_anchor_points_dropped():
    """每条 line 的首点作锚点且被丢弃 —— 输出比输入短。"""
    xyzi, line = make_scan_points(n_scans=6, steps=36)
    out, mask = yaw_time_offsets(xyzi, line, 6, 10.0, with_mask=True)
    n_in = xyzi.shape[0]
    # 每层丢 1 个锚点
    assert out.shape[0] == n_in - 6, (
        f"应丢弃 6 个锚点（每层 1 个），输入 {n_in} 输出 {out.shape[0]}")
    assert mask.sum() == out.shape[0], "keep_mask 与输出行数必须一致"


def test_out_of_range_layer_dropped():
    """layer >= n_scans 的点不参与外推。"""
    xyzi, line = make_scan_points(extra_bad_layer=True)
    out, mask = yaw_time_offsets(xyzi, line, n_scans=6, scan_rate=10.0,
                                 with_mask=True)
    assert int(line[-1]) >= 6
    assert mask[-1] is np.False_ or mask[-1] == False  # noqa: E712
    assert out.shape[0] == 6 * 35, (
        f"越界层不该参与：期望 210 点，实际 {out.shape[0]}")


def test_missing_line_raises_instead_of_silent_zero():
    """line/ring 字段缺失时显式报错 —— 绝不静默返回全 0。

    静默全 0 会让 SLAM 拿到"所有点都在同一时刻"的错误输入：不报错、极难定位。
    """
    xyzi, _line = make_scan_points()
    with pytest.raises(TimeExtrapError) as ei:
        yaw_time_offsets(xyzi, None, 6, 10.0)
    assert "line" in str(ei.value).lower() or "ring" in str(ei.value).lower()


def test_line_length_mismatch_raises():
    xyzi, line = make_scan_points()
    with pytest.raises(TimeExtrapError):
        yaw_time_offsets(xyzi, line[:10], 6, 10.0)


# ═══════════════════════════════════════════════════════════════════
# 4. converter 层集成：正式链路也能拿到外推能力
# ═══════════════════════════════════════════════════════════════════

def _make_pcl_cdr(x, y, z, intensity, line=None, time_offset=None,
                  sec=1, ns=0):
    """构造 sensor_msgs/PointCloud2 的 CDR 字节。"""
    import io
    from mcap_ros2._cdr import CdrWriter

    n = len(x)
    fields = [("x", 0, 7), ("y", 4, 7), ("z", 8, 7), ("intensity", 12, 7)]
    point_step = 16
    if line is not None:
        fields.append(("line", point_step, 2))       # uint8
        point_step += 4                               # 对齐到 4 字节步长
    if time_offset is not None:
        fields.append(("time", point_step, 7))
        point_step += 4

    buf = io.BytesIO()
    w = CdrWriter(buf)
    w.write_int32(sec)
    w.write_uint32(ns)
    w.write_string("")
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
            data += struct.pack("<I", int(line[i]))   # uint8 值按 uint32 对齐写入
        if time_offset is not None:
            data += struct.pack("<f", time_offset[i])
    w.write_uint32(len(data))
    w.write_bytes(bytes(data))
    w.write_boolean(True)
    return buf.getvalue()


def _read_blob(pcl):
    """把转换器输出的 PointCloud2 proto blob 读成 (N,5) 数组。"""
    names = [f.name for f in pcl.fields]
    off = {nm: f.offset for nm, f in zip(names, pcl.fields)}
    n = pcl.width
    step = pcl.point_step
    arr = np.zeros((n, 5), dtype=np.float32)
    for i in range(n):
        base = i * step
        for c, nm in enumerate(("x", "y", "z", "intensity", "time")):
            if nm in off:
                arr[i, c] = struct.unpack_from("<f", pcl.data, base + off[nm])[0]
    return arr, names


def test_converter_yaw_mode_produces_seconds():
    """converter 层 time_mode=yaw：无 time 字段也能产出秒级 t_off。"""
    from datatools.transform.converters.pointcloud2 import PointCloud2Converter
    from datatools.proto.ros2_std.sensor_msgs.msg import PointCloud2_pb2

    xyzi, line = make_scan_points(n_scans=6, steps=36)
    cdr = _make_pcl_cdr(xyzi[:, 0].tolist(), xyzi[:, 1].tolist(),
                        xyzi[:, 2].tolist(), xyzi[:, 3].tolist(),
                        line=line)

    conv = PointCloud2Converter(time_mode="yaw", n_scans=6, scan_rate=10.0)
    msg = conv.convert("/livox/lidar", cdr, 1_000_000_000)
    assert msg is not None, "converter 应产出消息"

    pcl = PointCloud2_pb2.PointCloud2()
    pcl.ParseFromString(msg.payload)
    arr, names = _read_blob(pcl)

    assert "time" in names, (
        f"输出的 PointCloud2 必须带 time 字段，实际 {names}。"
        "没有 time 列，slam_common 的 lidar.bin 第 5 列就是 0")
    t = arr[:, 4]
    assert t.max() > 0.0, "外推结果不应全 0"
    assert 0.05 < t.max() < 0.15, (
        f"converter 输出的 max(t_off)={t.max():.4f}s 不在 0.1 s 量级")
    # 锚点被丢弃 → 输出点数少于输入
    assert pcl.width == 6 * 35, f"期望 210 点（每层丢 1 个锚点），实际 {pcl.width}"


def test_converter_hw_mode_raises_when_no_time_field():
    """time_mode=hw 且源数据无 time 字段 → 报错，不静默给 0。"""
    from datatools.transform.converters.pointcloud2 import PointCloud2Converter

    xyzi, line = make_scan_points()
    cdr = _make_pcl_cdr(xyzi[:, 0].tolist(), xyzi[:, 1].tolist(),
                        xyzi[:, 2].tolist(), xyzi[:, 3].tolist(),
                        line=line)
    conv = PointCloud2Converter(time_mode="hw")
    with pytest.raises(TimeExtrapError) as ei:
        conv.convert("/livox/lidar", cdr, 1_000_000_000)
    assert "time" in str(ei.value).lower()


def test_converter_auto_uses_hw_time_when_present():
    """auto 模式：有硬件时刻就直接用，不做外推（点数不变）。"""
    from datatools.transform.converters.pointcloud2 import PointCloud2Converter
    from datatools.proto.ros2_std.sensor_msgs.msg import PointCloud2_pb2

    xyzi, line = make_scan_points()
    n = xyzi.shape[0]
    t_hw = np.linspace(0.0, 0.099, n).astype(np.float32)
    cdr = _make_pcl_cdr(xyzi[:, 0].tolist(), xyzi[:, 1].tolist(),
                        xyzi[:, 2].tolist(), xyzi[:, 3].tolist(),
                        line=line, time_offset=t_hw.tolist())
    conv = PointCloud2Converter(time_mode="auto")
    msg = conv.convert("/livox/lidar", cdr, 1_000_000_000)
    pcl = PointCloud2_pb2.PointCloud2()
    pcl.ParseFromString(msg.payload)

    assert conv.last_time_mode == "hw", "有硬件时刻时 auto 应走 hw"
    assert pcl.width == n, (
        f"hw 模式不应丢点：输入 {n}，输出 {pcl.width}")
    arr, _ = _read_blob(pcl)
    np.testing.assert_allclose(arr[:, 4], t_hw, atol=1e-6)
