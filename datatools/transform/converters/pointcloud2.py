"""
datatools.transform.converters.pointcloud2 — sensor_msgs/PointCloud2 →
sensor_msgs.msg.pb.PointCloud2 protobuf（标准 ROS2 定义）。

保留原始的 PointField + 二进制 data blob，不做解析转换，
消费端通过 PointField 描述自行解包。
"""

from __future__ import annotations

import struct
from typing import Optional

from datatools.transform.base import ConvertedMessage, TopicConverter
from datatools.transform.cdr_parser import parse_cdr_pointcloud2

try:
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


def _pack_point_blob(
    x: list[float], y: list[float], z: list[float],
    intensity: list[float], time_offset: list[float],
) -> bytes:
    """
    将解析后的 x/y/z/intensity/time_offset 打包为 PointField 兼容的二进制 blob。

    字段布局 (每 point 20 bytes, little-endian):
      x: float32  @ 0
      y: float32  @ 4
      z: float32  @ 8
      intensity:  float32 @ 12
      time_offset: float32 @ 16
    """
    n = len(x)
    blob = bytearray(n * 20)
    for i in range(n):
        struct.pack_into("<fffff",
                         blob, i * 20,
                         x[i], y[i], z[i],
                         intensity[i] if i < len(intensity) else 0.0,
                         time_offset[i] if i < len(time_offset) else 0.0)
    return bytes(blob)


class PointCloud2Converter(TopicConverter):
    """将 CDR 编码的 sensor_msgs/PointCloud2 转换为标准 PointCloud2 protobuf。"""

    def can_convert(self, schema_name: str) -> bool:
        return "PointCloud2" in schema_name

    def convert(
        self,
        topic: str,
        data: bytes,
        timestamp_ns: int,
        message_encoding: str = "cdr",
    ) -> Optional[ConvertedMessage]:
        if not _PROTO_AVAILABLE:
            return None

        parsed = parse_cdr_pointcloud2(data)
        if parsed is None or parsed.get("num_points", 0) == 0:
            return None

        num_points = parsed["num_points"]
        has_intensity = len(parsed.get("intensity", [])) > 0
        has_time = len(parsed.get("time_offset", [])) > 0

        # 二进制 blob: x,y,z[,intensity[,time]]
        blob = _pack_point_blob(
            parsed["x"], parsed["y"], parsed["z"],
            parsed.get("intensity", []),
            parsed.get("time_offset", []),
        )

        # 构建 PointField 描述
        point_fields = []
        offset = 0
        for name, dt in (("x", 7), ("y", 7), ("z", 7)):
            # datatype: 7 = float32, count=1, offset 字节
            pf = _PointField()
            pf.name     = name
            pf.offset   = offset
            pf.datatype = 7   # FLOAT32
            pf.count    = 1
            point_fields.append(pf)
            offset += 4
        if has_intensity:
            pf = _PointField()
            pf.name     = "intensity"
            pf.offset   = offset
            pf.datatype = 7
            pf.count    = 1
            point_fields.append(pf)
            offset += 4
        if has_time:
            pf = _PointField()
            pf.name     = "time"
            pf.offset   = offset
            pf.datatype = 7
            pf.count    = 1
            point_fields.append(pf)

        point_step = 4 * (3 + (1 if has_intensity else 0) + (1 if has_time else 0))

        pcl = PointCloud2_pb2.PointCloud2()
        # header.stamp 优先用 CDR 内的传感器时间戳；publish_time 与传感器时钟
        # 存在系统性偏差（本数据集 ~134ms），会破坏与 IMU 的时序对齐。
        sensor_t = parsed.get("timestamp")
        stamp_ns = int(sensor_t * 1_000_000_000) if sensor_t else timestamp_ns
        pcl.header.stamp.sec     = stamp_ns // 1_000_000_000
        pcl.header.stamp.nanosec = stamp_ns % 1_000_000_000
        pcl.height                = 1
        pcl.width                 = num_points
        pcl.is_bigendian          = False
        pcl.point_step            = point_step
        pcl.row_step              = point_step * num_points
        pcl.data                  = blob
        # R6: 数据源本身可能含 NaN/inf（原样保留，不做清洗），
        # is_dense 只在源头声明 dense 时才为 True。
        pcl.is_dense              = parsed.get("is_dense", False)

        # 注：protobuf 3.6.1 的 C++ 扩展 RepeatedCompositeContainer 无 append()，
        # 需用 extend()/add()（path.py 等已用 add()）。
        pcl.fields.extend(point_fields)

        return ConvertedMessage(
            topic=topic,
            payload=pcl.SerializeToString(),
            timestamp_ns=timestamp_ns,
        )
