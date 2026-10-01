"""
datatools.transform.converters.odometry — nav_msgs/Odometry →
nav_msgs.msg.pb.Odometry protobuf（标准 ROS2 定义）。
"""

from __future__ import annotations

from typing import Optional

from datatools.transform.base import ConvertedMessage, TopicConverter
from datatools.transform.cdr_parser import parse_cdr_odometry, parse_ros1_odometry

try:
    import datatools.proto  # 触发 sys.path 注入
    from datatools.proto.ros2_std.nav_msgs.msg import Odometry_pb2
    _PROTO_AVAILABLE = True
except ImportError:
    _PROTO_AVAILABLE = False


class OdometryConverter(TopicConverter):
    """将 CDR 编码的 nav_msgs/Odometry 转换为标准 Odometry protobuf。"""

    def can_convert(self, schema_name: str) -> bool:
        return "Odometry" in schema_name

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

        # ROS1 bag 的载荷是 ros1msg，按 CDR 解会读出垃圾 —— 之前无条件走 CDR，
        # ROS1 .bag 的 /odom 全部 convert 失败。
        if message_encoding == "ros1":
            parsed = parse_ros1_odometry(data)
        else:
            parsed = parse_cdr_odometry(data)
        if parsed is None:
            return None

        # 优先用消息内的 header.stamp（传感器时钟），与 ImuConverter 一致：
        # 记录时间含驱动/录制侧延迟，ChouYeiChing 这类 bag 两者相差 15 天。
        stamp_ns = parsed.get("timestamp_ns") or timestamp_ns

        msg = Odometry_pb2.Odometry()
        msg.header.stamp.sec     = int(stamp_ns) // 1_000_000_000
        msg.header.stamp.nanosec = int(stamp_ns) % 1_000_000_000
        msg.child_frame_id = parsed.get("child_frame_id", "")

        pos = parsed["position"]
        msg.pose.pose.position.x = pos[0]
        msg.pose.pose.position.y = pos[1]
        msg.pose.pose.position.z = pos[2]

        ori = parsed["orientation"]
        msg.pose.pose.orientation.x = ori[0]
        msg.pose.pose.orientation.y = ori[1]
        msg.pose.pose.orientation.z = ori[2]
        msg.pose.pose.orientation.w = ori[3]

        msg.pose.covariance.extend(parsed["pose_covariance"])

        lin = parsed["linear_velocity"]
        msg.twist.twist.linear.x = lin[0]
        msg.twist.twist.linear.y = lin[1]
        msg.twist.twist.linear.z = lin[2]

        ang = parsed["angular_velocity"]
        msg.twist.twist.angular.x = ang[0]
        msg.twist.twist.angular.y = ang[1]
        msg.twist.twist.angular.z = ang[2]

        msg.twist.covariance.extend(parsed["twist_covariance"])

        return ConvertedMessage(
            topic=topic,
            payload=msg.SerializeToString(),
            timestamp_ns=timestamp_ns,
        )
