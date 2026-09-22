"""
datatools.transform.converters.laser_scan — sensor_msgs/LaserScan →
sensor_msgs.msg.pb.LaserScan protobuf（标准 ROS2 定义）。
"""

from __future__ import annotations

from typing import Optional

from datatools.transform.base import ConvertedMessage, TopicConverter
from datatools.transform.cdr_parser import parse_cdr_laser_scan

try:
    import datatools.proto
    from datatools.proto.ros2_std.sensor_msgs.msg import LaserScan_pb2
    _PROTO_AVAILABLE = True
except ImportError:
    _PROTO_AVAILABLE = False


class LaserScanConverter(TopicConverter):
    """将 CDR 编码的 sensor_msgs/LaserScan 转换为标准 LaserScan protobuf。"""

    def can_convert(self, schema_name: str) -> bool:
        return "LaserScan" in schema_name

    def convert(
        self,
        topic: str,
        data: bytes,
        timestamp_ns: int,
        message_encoding: str = "cdr",
    ) -> Optional[ConvertedMessage]:
        if not _PROTO_AVAILABLE:
            return None

        parsed = parse_cdr_laser_scan(data)
        if parsed is None:
            return None

        msg = LaserScan_pb2.LaserScan()
        msg.header.stamp.sec     = timestamp_ns // 1_000_000_000
        msg.header.stamp.nanosec = timestamp_ns % 1_000_000_000
        msg.header.frame_id      = parsed.get("frame_id", "")

        msg.angle_min       = parsed["angle_min"]
        msg.angle_max       = parsed["angle_max"]
        msg.angle_increment = parsed["angle_increment"]
        msg.scan_time       = parsed["scan_time"]
        msg.range_min       = parsed["range_min"]
        msg.range_max       = parsed["range_max"]
        msg.ranges.extend(parsed["ranges"])
        msg.intensities.extend(parsed.get("intensities", []))

        return ConvertedMessage(
            topic=topic,
            payload=msg.SerializeToString(),
            timestamp_ns=timestamp_ns,
        )
