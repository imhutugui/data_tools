"""
datatools.transform.cdr_parser — 通用 CDR 解析器。

从 MCAP 中的 CDR 字节直接提取字段值，无需 ROS 依赖。
参照 mcap2ws.py 中已有的 PointCloud2/Imu 解析逻辑。
"""

from __future__ import annotations

import struct
from typing import Any, Dict, List, Optional, Tuple

from mcap_ros2._cdr import CdrReader

# numpy 只用于 PointCloud2 逐点解析的向量化快路径；缺失时自动回退到纯 Python
# 循环（行为完全一致，只是慢）。不作为硬性依赖。
try:
    import numpy as _np

    _HAS_NUMPY = True
except ImportError:  # pragma: no cover - 环境无 numpy
    _np = None
    _HAS_NUMPY = False

# sensor_msgs/PointField.datatype → numpy dtype 字符串（小端，与 struct "<" 对应）
_PF_NP_TYPE = {
    1: "i1",   # INT8
    2: "u1",   # UINT8
    3: "i2",   # INT16
    4: "u2",   # UINT16
    5: "i4",   # INT32
    6: "u4",   # UINT32
    7: "f4",   # FLOAT32
    8: "f8",   # FLOAT64
}


def parse_cdr_imu(data: bytes) -> Optional[Dict[str, Any]]:
    """
    解析 ROS2 sensor_msgs/Imu 的 CDR 字节。

    Layout:
      header.stamp:    int32 sec + uint32 nanosec
      header.frame_id: string
      orientation:     4 x float64
      orientation_covariance: 9 x float64
      angular_velocity: 3 x float64
      angular_velocity_covariance: 9 x float64
      linear_acceleration: 3 x float64
      linear_acceleration_covariance: 9 x float64
    """
    try:
        r = CdrReader(data)

        # header.stamp
        sec = r.int32()
        nanosec = r.uint32()
        # 精确纳秒戳（整数运算），避免 sec + ns*1e-9 的浮点回转精度损失
        timestamp_ns = sec * 1_000_000_000 + nanosec
        timestamp = sec + nanosec * 1e-9

        # header.frame_id (skip)
        _frame_id = r.string()

        # orientation (skip 4 float64)
        for _ in range(4):
            r.float64()

        # orientation_covariance (skip 9 float64)
        for _ in range(9):
            r.float64()

        # angular_velocity
        wx = r.float64()
        wy = r.float64()
        wz = r.float64()

        # angular_velocity_covariance (skip 9)
        for _ in range(9):
            r.float64()

        # linear_acceleration
        ax = r.float64()
        ay = r.float64()
        az = r.float64()

        return {
            "timestamp": timestamp,
            "timestamp_ns": timestamp_ns,
            "ax": ax,
            "ay": ay,
            "az": az,
            "wx": wx,
            "wy": wy,
            "wz": wz,
        }
    except Exception:
        return None


def parse_ros1_imu(data: bytes) -> Optional[Dict[str, Any]]:
    """
    解析 ROS1 sensor_msgs/Imu 的序列化字节（ros1msg，紧凑、无对齐）。

    Layout:
      Header: uint32 seq + uint32 secs + uint32 nsecs + string frame_id
      orientation:                     4 x float64
      orientation_covariance:          9 x float64
      angular_velocity:                3 x float64
      angular_velocity_covariance:     9 x float64
      linear_acceleration:             3 x float64
      linear_acceleration_covariance:  9 x float64
    """
    try:
        off = 0
        _seq, secs, nsecs = struct.unpack_from("<III", data, off)
        off += 12
        # 精确纳秒戳（整数运算）
        timestamp_ns = secs * 1_000_000_000 + nsecs
        timestamp = secs + nsecs * 1e-9

        flen = struct.unpack_from("<I", data, off)[0]
        off += 4
        if off + flen > len(data):
            return None
        off += flen  # frame_id 丢弃

        off += 4 * 8     # orientation (4 x float64)
        off += 9 * 8     # orientation_covariance
        wx, wy, wz = struct.unpack_from("<ddd", data, off); off += 24
        off += 9 * 8     # angular_velocity_covariance
        ax, ay, az = struct.unpack_from("<ddd", data, off)

        return {
            "timestamp": timestamp,
            "timestamp_ns": timestamp_ns,
            "ax": ax, "ay": ay, "az": az,
            "wx": wx, "wy": wy, "wz": wz,
        }
    except Exception:
        return None


def _ros1_header(data: bytes, off: int) -> tuple:
    """ROS1 std_msgs/Header: uint32 seq + uint32 secs + uint32 nsecs + string frame_id。"""
    _seq, secs, nsecs = struct.unpack_from("<III", data, off)
    off += 12
    flen = struct.unpack_from("<I", data, off)[0]
    off += 4
    if off + flen > len(data):
        raise ValueError("frame_id 越界")
    frame_id = data[off:off + flen].decode("utf-8", "replace")
    off += flen
    return secs * 1_000_000_000 + nsecs, frame_id, off


def parse_ros1_laser_scan(data: bytes) -> Optional[Dict[str, Any]]:
    """
    解析 ROS1 sensor_msgs/LaserScan 的序列化字节（ros1msg，紧凑、无对齐）。

    Layout:
      Header
      float32 angle_min, angle_max, angle_increment
      float32 time_increment, scan_time, range_min, range_max
      float32[] ranges
      float32[] intensities
    """
    try:
        timestamp_ns, frame_id, off = _ros1_header(data, 0)
        (angle_min, angle_max, angle_increment, time_increment, scan_time,
         range_min, range_max) = struct.unpack_from("<7f", data, off)
        off += 28

        nr = struct.unpack_from("<I", data, off)[0]
        off += 4
        ranges = list(struct.unpack_from(f"<{nr}f", data, off)) if nr else []
        off += 4 * nr

        ni = struct.unpack_from("<I", data, off)[0]
        off += 4
        intensities = list(struct.unpack_from(f"<{ni}f", data, off)) if ni else []

        return {
            "timestamp": timestamp_ns * 1e-9,
            "timestamp_ns": timestamp_ns,
            "frame_id": frame_id,
            "angle_min": angle_min,
            "angle_max": angle_max,
            "angle_increment": angle_increment,
            "time_increment": time_increment,
            "scan_time": scan_time,
            "range_min": range_min,
            "range_max": range_max,
            "ranges": ranges,
            "intensities": intensities,
        }
    except Exception:
        return None


def parse_ros1_odometry(data: bytes) -> Optional[Dict[str, Any]]:
    """
    解析 ROS1 nav_msgs/Odometry 的序列化字节。

    Layout:
      Header
      string child_frame_id
      pose.pose: position(3 x f64) + orientation(4 x f64)
      pose.covariance: 9 x f64
      twist.twist: linear(3 x f64) + angular(3 x f64)
      twist.covariance: 9 x f64
    """
    try:
        timestamp_ns, frame_id, off = _ros1_header(data, 0)

        clen = struct.unpack_from("<I", data, off)[0]
        off += 4
        if off + clen > len(data):
            return None
        child_frame_id = data[off:off + clen].decode("utf-8", "replace")
        off += clen

        px, py, pz = struct.unpack_from("<3d", data, off); off += 24
        qx, qy, qz, qw = struct.unpack_from("<4d", data, off); off += 32
        cov = list(struct.unpack_from("<9d", data, off)); off += 72

        vx, vy, vz = struct.unpack_from("<3d", data, off); off += 24
        wx, wy, wz = struct.unpack_from("<3d", data, off); off += 24
        cov_t = list(struct.unpack_from("<9d", data, off))

        return {
            "timestamp": timestamp_ns * 1e-9,
            "timestamp_ns": timestamp_ns,
            "frame_id": frame_id,
            "child_frame_id": child_frame_id,
            "position": [px, py, pz],
            "orientation": [qx, qy, qz, qw],
            "pose_covariance": cov,
            "linear_velocity": [vx, vy, vz],
            "angular_velocity": [wx, wy, wz],
            "twist_covariance": cov_t,
        }
    except Exception:
        return None


def parse_cdr_pointcloud2(data: bytes) -> Optional[Dict[str, Any]]:
    """
    解析 ROS2 sensor_msgs/PointCloud2 的 CDR 字节。

    支持任意 PointField 布局，提取 x/y/z/intensity/time。
    """
    try:
        r = CdrReader(data)

        # header.stamp
        sec = r.int32()
        nanosec = r.uint32()
        timestamp = sec + nanosec * 1e-9

        # header.frame_id (skip)
        _frame_id = r.string()

        # height, width
        height = r.uint32()
        width = r.uint32()

        # fields array
        num_fields = r.uint32()
        fields = []
        for _ in range(num_fields):
            f = {}
            f["name"] = r.string()
            f["offset"] = r.uint32()
            f["datatype"] = r.uint8()
            f["count"] = r.uint32()
            fields.append(f)

        field_map: Dict[str, Dict] = {f["name"]: f for f in fields}

        # is_bigendian
        _is_be = r.boolean()

        # point_step, row_step
        point_step = r.uint32()
        _row_step = r.uint32()

        # data array
        data_len = r.uint32()
        point_data = r.data[r.offset : r.offset + data_len]
        r.seek(data_len)

        # is_dense (skip)
        _dense = r.boolean()

        num_points = data_len // point_step if point_step > 0 else 0
        if num_points == 0:
            return {"timestamp": timestamp, "num_points": 0, "x": [], "y": [], "z": [], "intensity": []}

        def _read_value(raw: bytes, byte_off: int, dtype: int) -> float:
            if dtype == 1:
                return float(struct.unpack_from("<b", raw, byte_off)[0])
            elif dtype == 2:
                return float(raw[byte_off])
            elif dtype == 3:
                return float(struct.unpack_from("<h", raw, byte_off)[0])
            elif dtype == 4:
                return float(struct.unpack_from("<H", raw, byte_off)[0])
            elif dtype == 5:
                return float(struct.unpack_from("<i", raw, byte_off)[0])
            elif dtype == 6:
                return float(struct.unpack_from("<I", raw, byte_off)[0])
            elif dtype == 7:
                return struct.unpack_from("<f", raw, byte_off)[0]
            elif dtype == 8:
                return struct.unpack_from("<d", raw, byte_off)[0]
            return 0.0

        has_x = "x" in field_map
        has_y = "y" in field_map
        has_z = "z" in field_map
        has_intensity = "intensity" in field_map
        has_time = any(k in field_map for k in ("time", "t", "timestamp"))

        time_key = None
        if has_time:
            for k in ("time", "t", "timestamp"):
                if k in field_map:
                    time_key = k
                    break

        # R6.2 前置：layer/ring 号。缺失时 yaw 时间外推无法进行
        # （time_extrap.yaw_time_offsets 会显式报错，不静默返回全 0）。
        # 三种常见命名：Livox 用 line，Ouster/Velodyne 用 ring，部分驱动用 channel。
        has_line = any(k in field_map for k in ("line", "ring", "channel"))
        line_key = None
        if has_line:
            for k in ("line", "ring", "channel"):
                if k in field_map:
                    line_key = k
                    break

        x_vals: List[float] = [0.0] * num_points
        y_vals: List[float] = [0.0] * num_points
        z_vals: List[float] = [0.0] * num_points
        intensity_vals: List[float] = [0.0] * num_points
        time_vals: List[float] = [0.0] * num_points
        line_vals: List[int] = [0] * num_points

        # ── 快路径：numpy 结构化 dtype 一次性解出全部点 ──
        # 逐点 Python 循环是解析瓶颈：40 帧 × 19200 点 × 6 字段 ≈ 460 万次
        # struct.unpack_from。向量化后逐值偏差 0（见 bench_pcl_snapshot.py）。
        # 任何异常（dtype 不规整 / 字段越界 / 未知 datatype）都回退慢路径，
        # 保证与旧行为逐值一致。
        done = False
        if _HAS_NUMPY:
            try:
                names: List[str] = []
                formats: List[str] = []
                offsets: List[int] = []
                for _key in ("x", "y", "z", "intensity"):
                    if _key in field_map:
                        _t = _PF_NP_TYPE.get(field_map[_key]["datatype"])
                        if _t is None:
                            raise ValueError(f"未知 datatype: {_key}")
                        names.append(_key)
                        formats.append(_t)
                        offsets.append(field_map[_key]["offset"])
                if has_time and time_key is not None:
                    _t = _PF_NP_TYPE.get(field_map[time_key]["datatype"])
                    if _t is None:
                        raise ValueError("未知 datatype: time")
                    names.append(time_key)
                    formats.append(_t)
                    offsets.append(field_map[time_key]["offset"])
                if has_line and line_key is not None:
                    _t = _PF_NP_TYPE.get(field_map[line_key]["datatype"])
                    if _t is None:
                        raise ValueError("未知 datatype: line")
                    names.append(line_key)
                    formats.append(_t)
                    offsets.append(field_map[line_key]["offset"])

                if names:
                    _dt = _np.dtype({
                        "names": names,
                        "formats": formats,
                        "offsets": offsets,
                        "itemsize": point_step,
                    })
                    arr = _np.frombuffer(
                        point_data, dtype=_dt, count=num_points)
                    if "x" in names:
                        x_vals = arr["x"].astype(_np.float64).tolist()
                    if "y" in names:
                        y_vals = arr["y"].astype(_np.float64).tolist()
                    if "z" in names:
                        z_vals = arr["z"].astype(_np.float64).tolist()
                    if "intensity" in names:
                        intensity_vals = (
                            arr["intensity"].astype(_np.float64).tolist())
                    if has_time and time_key is not None:
                        time_vals = (
                            arr[time_key].astype(_np.float64).tolist())
                    if has_line and line_key is not None:
                        line_vals = arr[line_key].astype(_np.int64).tolist()
                    done = True
            except Exception:
                done = False  # 回退慢路径，保持旧行为

        if done:
            return {
                "timestamp": timestamp,
                "num_points": num_points,
                "is_dense": _dense,   # R6: 透传源头的 is_dense（NaN 保留语义）
                "x": x_vals,
                "y": y_vals,
                "z": z_vals,
                "intensity": intensity_vals,
                "time_offset": time_vals,
                # R6.2：必须能区分"有 time 字段"和"没 time 字段"。
                # 见慢路径同名注释 —— 光看 len() 永远为真。
                "has_time_field": has_time,
                # R6.2：无 time field 时靠 layer 号做 yaw 外推；无该字段时为 None
                "line": line_vals if has_line else None,
            }

        for i in range(num_points):
            po = i * point_step
            if has_x:
                x_vals[i] = _read_value(point_data, po + field_map["x"]["offset"], field_map["x"]["datatype"])
            if has_y:
                y_vals[i] = _read_value(point_data, po + field_map["y"]["offset"], field_map["y"]["datatype"])
            if has_z:
                z_vals[i] = _read_value(point_data, po + field_map["z"]["offset"], field_map["z"]["datatype"])
            if has_intensity:
                intensity_vals[i] = _read_value(point_data, po + field_map["intensity"]["offset"], field_map["intensity"]["datatype"])
            if has_time and time_key is not None:
                time_vals[i] = _read_value(point_data, po + field_map[time_key]["offset"], field_map[time_key]["datatype"])
            if has_line and line_key is not None:
                line_vals[i] = int(_read_value(point_data, po + field_map[line_key]["offset"], field_map[line_key]["datatype"]))

        return {
            "timestamp": timestamp,
            "num_points": num_points,
            "is_dense": _dense,   # R6: 透传源头的 is_dense（NaN 保留语义）
            "x": x_vals,
            "y": y_vals,
            "z": z_vals,
            "intensity": intensity_vals,
            "time_offset": time_vals,
            # R6.2：必须能区分"有 time 字段"和"没 time 字段"。
            # time_vals 无论有无字段都是长度 N 的列表（没字段时全 0），
            # 光看 len() 永远为真 —— 曾经就是这么判的，导致 hw 模式永不报错。
            "has_time_field": has_time,
            # R6.2：无 time field 时靠 layer 号做 yaw 外推；无该字段时为 None
            "line": line_vals if has_line else None,
        }
    except Exception:
        return None


def parse_cdr_odometry(data: bytes) -> Optional[Dict[str, Any]]:
    """
    解析 ROS2 nav_msgs/Odometry 的 CDR 字节。

    Layout:
      header.stamp:    int32 sec + uint32 nanosec
      header.frame_id: string
      child_frame_id:  string
      pose.pose.position: 3 x float64
      pose.pose.orientation: 4 x float64
      pose.covariance: 36 x float64   (6x6 矩阵，不是 9！)
      twist.twist.linear: 3 x float64
      twist.twist.angular: 3 x float64
      twist.covariance: 36 x float64  (同上)

    ⚠️ covariance 是 **float64[36]**（6x6 行主序），不是 9。历史上这里写成 9，
    导致其后所有字段整体错位 27*8=216 字节，linear/angular 读到的是协方差里的
    垃圾值且不报错——极难定位。这个值由 geometry_msgs/PoseWithCovariance.msg
    决定，改这里前先去看 .msg 定义。
    """
    try:
        r = CdrReader(data)

        sec = r.int32()
        nanosec = r.uint32()
        timestamp = sec + nanosec * 1e-9

        _frame_id = r.string()
        child_frame_id = r.string()

        # pose.pose.position
        px, py, pz = r.float64(), r.float64(), r.float64()
        # pose.pose.orientation
        qx, qy, qz, qw = r.float64(), r.float64(), r.float64(), r.float64()
        # pose.covariance (36)
        cov = [r.float64() for _ in range(36)]

        # twist.twist.linear
        vx, vy, vz = r.float64(), r.float64(), r.float64()
        # twist.twist.angular
        wx, wy, wz = r.float64(), r.float64(), r.float64()
        # twist.covariance (36)
        cov_t = [r.float64() for _ in range(36)]

        return {
            "timestamp": timestamp,
            "timestamp_ns": sec * 1_000_000_000 + nanosec,
            "child_frame_id": child_frame_id,
            "position": [px, py, pz],
            "orientation": [qx, qy, qz, qw],
            "pose_covariance": cov,
            "linear_velocity": [vx, vy, vz],
            "angular_velocity": [wx, wy, wz],
            "twist_covariance": cov_t,
        }
    except Exception:
        return None


def parse_cdr_path(data: bytes) -> Optional[Dict[str, Any]]:
    """
    解析 ROS2 nav_msgs/Path 的 CDR 字节。

    Layout:
      header.stamp + frame_id
      repeated PoseStamped:
        header.stamp + frame_id
        pose.position: 3 x float64
        pose.orientation: 4 x float64
    """
    try:
        r = CdrReader(data)

        sec = r.int32()
        nanosec = r.uint32()
        timestamp = sec + nanosec * 1e-9
        _frame_id = r.string()

        num_poses = r.uint32()
        poses = []
        for _ in range(num_poses):
            p_sec = r.int32()
            p_nanosec = r.uint32()
            p_frame = r.string()
            px, py, pz = r.float64(), r.float64(), r.float64()
            qx, qy, qz, qw = r.float64(), r.float64(), r.float64(), r.float64()
            poses.append({
                "position": [px, py, pz],
                "orientation": [qx, qy, qz, qw],
                "frame_id": p_frame,
            })

        return {
            "timestamp": timestamp,
            "num_poses": num_poses,
            "poses": poses,
        }
    except Exception:
        return None


def parse_cdr_laser_scan(data: bytes) -> Optional[Dict[str, Any]]:
    """
    解析 ROS2 sensor_msgs/LaserScan 的 CDR 字节。

    Layout (全部标量都是 **float32**, 不是 float64 —— 之前按 float64 读且漏了
    time_increment, 读到第 4 个字段就已经错位, ROS2 扫描的 ranges 整段是垃圾值):
      stamp: int32 sec + uint32 nanosec
      frame_id: string
      angle_min, angle_max, angle_increment: float32
      time_increment, scan_time: float32
      range_min, range_max: float32
      ranges: repeated float32
      intensities: repeated float32
    """
    try:
        r = CdrReader(data)

        sec = r.int32()
        nanosec = r.uint32()
        timestamp = sec + nanosec * 1e-9

        frame_id = r.string()

        angle_min = r.float32()
        angle_max = r.float32()
        angle_increment = r.float32()
        time_increment = r.float32()
        scan_time = r.float32()
        range_min = r.float32()
        range_max = r.float32()

        num_ranges = r.uint32()
        ranges = []
        for _ in range(num_ranges):
            ranges.append(r.float32())

        num_intensities = r.uint32()
        intensities = []
        for _ in range(num_intensities):
            intensities.append(r.float32())

        return {
            "timestamp": timestamp,
            "timestamp_ns": sec * 1_000_000_000 + nanosec,
            "frame_id": frame_id,
            "angle_min": angle_min,
            "angle_max": angle_max,
            "angle_increment": angle_increment,
            "time_increment": time_increment,
            "scan_time": scan_time,
            "range_min": range_min,
            "range_max": range_max,
            "ranges": ranges,
            "intensities": intensities,
        }
    except Exception:
        return None
