"""
datatools.transform.converters.path — nav_msgs/Path →
nav_msgs.msg.pb.Path protobuf（标准 ROS2 定义）。
"""

from __future__ import annotations

from typing import Optional

from datatools.transform.base import ConvertedMessage, TopicConverter
from datatools.transform.cdr_parser import parse_cdr_path

try:
    import datatools.proto
    from datatools.proto.ros2_std.nav_msgs.msg import Path_pb2
    _PROTO_AVAILABLE = True
except ImportError:
    _PROTO_AVAILABLE = False


class PathConverter(TopicConverter):
    """将 CDR 编码的 nav_msgs/Path 转换为标准 Path protobuf。"""

    def can_convert(self, schema_name: str) -> bool:
        return "Path" in schema_name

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

        parsed = parse_cdr_path(data)
        if parsed is None:
            return None

        msg = Path_pb2.Path()
        msg.header.stamp.sec     = timestamp_ns // 1_000_000_000
        msg.header.stamp.nanosec = timestamp_ns % 1_000_000_000

        for pose in parsed["poses"]:
            ps = msg.poses.add()
            ps.header.stamp.sec     = timestamp_ns // 1_000_000_000
            ps.header.stamp.nanosec = timestamp_ns % 1_000_000_000
            ps.header.frame_id = pose.get("frame_id", "")
            pos = pose["position"]
            ps.pose.position.x = pos[0]
            ps.pose.position.y = pos[1]
            ps.pose.position.z = pos[2]
            ori = pose["orientation"]
            ps.pose.orientation.x = ori[0]
            ps.pose.orientation.y = ori[1]
            ps.pose.orientation.z = ori[2]
            ps.pose.orientation.w = ori[3]

        return ConvertedMessage(
            topic=topic,
            payload=msg.SerializeToString(),
            timestamp_ns=timestamp_ns,
        )
