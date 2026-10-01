"""
datatools.transform.converters.laser_scan — sensor_msgs/LaserScan →
sensor_msgs.msg.pb.LaserScan protobuf（标准 ROS2 定义）。
"""

from __future__ import annotations

from typing import Optional

from datatools.transform.base import ConvertedMessage, TopicConverter
from datatools.transform.cdr_parser import parse_cdr_laser_scan, parse_ros1_laser_scan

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
        schema_definition: bytes = b"",
        schema_name: str = "",
    ) -> Optional[ConvertedMessage]:
        if not _PROTO_AVAILABLE:
            return None

        # ROS1 bag 的载荷是 ros1msg（紧凑无对齐），直接按 CDR 解会读出垃圾
        # —— 之前这里无条件走 CDR，ROS1 .bag 的 /scan 全部 convert 失败。
        if message_encoding == "ros1":
            parsed = parse_ros1_laser_scan(data)
        else:
            parsed = parse_cdr_laser_scan(data)
        if parsed is None:
            return None

        # 优先用消息内的 header.stamp（传感器时钟），与 ImuConverter 一致：
        # 记录时间含驱动/录制侧延迟，且 ChouYeiChing 这类 bag 两者差 15 天。
        stamp_ns = parsed.get("timestamp_ns") or timestamp_ns

        msg = LaserScan_pb2.LaserScan()
        msg.header.stamp.sec     = int(stamp_ns) // 1_000_000_000
        msg.header.stamp.nanosec = int(stamp_ns) % 1_000_000_000
        msg.header.frame_id      = parsed.get("frame_id", "")

        msg.angle_min       = parsed["angle_min"]
        msg.angle_max       = parsed["angle_max"]
        msg.angle_increment = parsed["angle_increment"]
        msg.time_increment  = parsed["time_increment"]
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
