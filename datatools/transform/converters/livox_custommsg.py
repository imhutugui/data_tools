"""
datatools.transform.converters.livox_custommsg — livox_ros_driver2/CustomMsg →
sensor_msgs.msg.pb.PointCloud2 protobuf（标准 ROS2 定义）。

支持两种容器内编码：

ROS2 / CDR（message_encoding="cdr"）：
  4 字节封装头 + 按类型对齐
  Header header        — int32 sec, uint32 nanosec, string frame_id
  uint64 timebase      — 首点时间（ns）
  uint32 point_num
  uint8  lidar_id
  uint8[3] rsvd
  CustomPoint[] points — uint32 count + 每点:
      uint32 offset_time, float32 x/y/z, uint8 reflectivity/tag/line

ROS1 / ros1msg（message_encoding="ros1"，紧凑、无对齐、无封装头）：
  Header header        — uint32 seq, uint32 secs, uint32 nsecs, string frame_id
  uint64 timebase
  uint32 point_num
  uint8  lidar_id
  uint8[3] rsvd
  CustomPoint[] points — uint32 count + count × (19 字节，无 padding)

输出的 PointCloud2 blob 布局与 pointcloud2.py 一致：
  x, y, z, intensity(=reflectivity), time(=offset_time 换算成秒)
"""

from __future__ import annotations

import struct
from typing import List, Optional, Tuple

from datatools.transform.base import ConvertedMessage, TopicConverter

try:
    from mcap_ros2._cdr import CdrReader
    from datatools.proto.ros2_std.sensor_msgs.msg import PointCloud2_pb2

    # 必须用 PointCloud2 描述符里登记的那个 PointField 具体类：
    # 生成代码内部以顶层模块名 ``sensor_msgs.msg.PointField_pb2`` 引用它，
    # 若此处改用 ``datatools.proto.ros2_std...`` 包路径 import，会重复加载出
    # 第二个同名类，``pcl.fields.extend()`` 会因 "same class" 校验失败。
    _PointField = (
        PointCloud2_pb2.PointCloud2.DESCRIPTOR
        .fields_by_name["fields"].message_type._concrete_class
    )
    _PROTO_AVAILABLE = True
except (ImportError, AttributeError):
    _PROTO_AVAILABLE = False


# parsed = (stamp_ns, xs, ys, zs, refls, times)
_Parsed = Tuple[int, List[float], List[float], List[float], List[float], List[float]]


class LivoxCustomMsgConverter(TopicConverter):
    """将 livox_ros_driver2/CustomMsg 转换为标准 PointCloud2 protobuf。"""

    def can_convert(self, schema_name: str) -> bool:
        return "CustomMsg" in schema_name

    def convert(
        self,
        topic: str,
        data: bytes,
        timestamp_ns: int,
        message_encoding: str = "cdr",
    ) -> Optional[ConvertedMessage]:
        if not _PROTO_AVAILABLE:
            return None

        if message_encoding == "ros1":
            parsed = self._parse_ros1(data)
        else:
            parsed = self._parse_ros2(data)
        if parsed is None:
            return None

        stamp_ns, xs, ys, zs, refls, times = parsed

        # --- 打包 blob: x,y,z,intensity,time（每点 20B）---
        m = len(xs)
        blob = bytearray(m * 20)
        for i in range(m):
            struct.pack_into("<fffff", blob, i * 20,
                             xs[i], ys[i], zs[i], refls[i], times[i])

        # --- 构建 PointField 描述 ---
        def _field(name: str, offset: int) -> "object":
            pf = _PointField()
            pf.name = name
            pf.offset = offset
            pf.datatype = 7  # FLOAT32
            pf.count = 1
            return pf

        fields = [_field("x", 0), _field("y", 4), _field("z", 8),
                  _field("intensity", 12), _field("time", 16)]
        point_step = 20

        pcl = PointCloud2_pb2.PointCloud2()
        pcl.header.stamp.sec = stamp_ns // 1_000_000_000
        pcl.header.stamp.nanosec = stamp_ns % 1_000_000_000
        pcl.height = 1
        pcl.width = m
        pcl.is_bigendian = False
        pcl.point_step = point_step
        pcl.row_step = point_step * m
        pcl.data = bytes(blob)
        pcl.is_dense = True
        pcl.fields.extend(fields)

        return ConvertedMessage(
            topic=topic,
            payload=pcl.SerializeToString(),
            timestamp_ns=timestamp_ns,
        )

    # ------------------------------------------------------------------
    # ROS2 / CDR (aligned, 4-byte encapsulation header)
    # ------------------------------------------------------------------
    @staticmethod
    def _parse_ros2(data: bytes) -> Optional[_Parsed]:
        try:
            r = CdrReader(data)

            # --- std_msgs/Header ---
            sec = r.int32()
            nanosec = r.uint32()
            stamp_ns = sec * 1_000_000_000 + nanosec
            # frame_id 读 length，若 length 与剩余数据不符则丢弃该消息
            remaining = r.byte_length() - r.offset
            _fid_len = r.uint32()
            if _fid_len > remaining - 4:
                return None
            _ = r.uint8_array(_fid_len)  # 读完即弃，不 decode

            # --- CustomMsg 专有字段 ---
            _timebase = r.uint64()
            point_num = r.uint32()
            _lidar_id = r.uint8()
            _rsvd = r.uint8_array(3)

            count = r.uint32()
            n = min(point_num, count) if point_num else count

            xs: List[float] = []
            ys: List[float] = []
            zs: List[float] = []
            refls: List[float] = []
            times: List[float] = []

            for _ in range(n):
                offset_time_ns = r.uint32()
                x = r.float32()
                y = r.float32()
                z = r.float32()
                reflectivity = r.uint8()
                _tag = r.uint8()
                _line = r.uint8()
                if not _accept_point(x, y, z):
                    continue
                xs.append(x); ys.append(y); zs.append(z)
                refls.append(float(reflectivity))
                times.append(offset_time_ns * 1e-9)
        except Exception:
            return None

        if not xs:
            return None
        return stamp_ns, xs, ys, zs, refls, times

    # ------------------------------------------------------------------
    # ROS1 / ros1msg (packed, no alignment, no encapsulation header)
    # ------------------------------------------------------------------
    @staticmethod
    def _parse_ros1(data: bytes) -> Optional[_Parsed]:
        try:
            off = 0
            # Header: seq, secs, nsecs
            _seq, secs, nsecs = struct.unpack_from("<III", data, off)
            off += 12
            stamp_ns = secs * 1_000_000_000 + nsecs

            flen = struct.unpack_from("<I", data, off)[0]
            off += 4
            if off + flen > len(data):
                return None
            off += flen  # frame_id 丢弃

            # --- CustomMsg 专有字段（紧凑，无对齐）---
            _timebase = struct.unpack_from("<Q", data, off)[0]; off += 8
            point_num = struct.unpack_from("<I", data, off)[0]; off += 4
            _lidar_id = data[off]; off += 1
            off += 3  # rsvd[3]

            count = struct.unpack_from("<I", data, off)[0]; off += 4
            n = min(point_num, count) if point_num else count

            # 每点 19 字节：uint32 + 3×float32 + 3×uint8
            stride = 19
            if off + n * stride > len(data):
                n = (len(data) - off) // stride

            xs: List[float] = []
            ys: List[float] = []
            zs: List[float] = []
            refls: List[float] = []
            times: List[float] = []

            for i in range(n):
                o = off + i * stride
                offset_time_ns, x, y, z = struct.unpack_from("<Ifff", data, o)
                reflectivity = data[o + 16]
                if not _accept_point(x, y, z):
                    continue
                xs.append(x); ys.append(y); zs.append(z)
                refls.append(float(reflectivity))
                times.append(offset_time_ns * 1e-9)
        except Exception:
            return None

        if not xs:
            return None
        return stamp_ns, xs, ys, zs, refls, times


def _accept_point(x: float, y: float, z: float) -> bool:
    """是否保留该点。

    ⚠️ R6 契约（DATATOOLS_REQUIREMENTS.md）：**NaN/inf 原样保留，不做清洗**。
    slam_common 抽取时原样保留（apps/slam_runner/main.cpp 注释明确），proto3
    float 能表示 NaN/inf —— 过滤会让逐点索引错位、t_offset 对不上点。
    只过滤 (0,0,0) 假点（Mid-360 空扫描常见，无信息量且会污染地图）。
    """
    if x == 0.0 and y == 0.0 and z == 0.0:
        return False
    return True
