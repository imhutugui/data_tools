"""
datatools.transform.converters.imu — sensor_msgs/Imu → sensor_msgs.msg.pb.Imu protobuf。
"""

from __future__ import annotations

from typing import Optional

from datatools.transform.base import ConvertedMessage, TopicConverter
from datatools.transform.cdr_parser import parse_cdr_imu, parse_ros1_imu

try:
    from datatools.proto.ros2_std.sensor_msgs.msg import Imu_pb2
    _PROTO_AVAILABLE = True
except ImportError:
    _PROTO_AVAILABLE = False


def _ns_to_time(ns: float) -> int:
    """将秒级 timestamp 转为 int64 纳秒（供 header.stamp 使用）。"""
    return int(ns * 1_000_000_000)


class ImuConverter(TopicConverter):
    """将 CDR 编码的 sensor_msgs/Imu 转换为标准 sensor_msgs.msg.pb.Imu protobuf。"""

    def can_convert(self, schema_name: str) -> bool:
        return "Imu" in schema_name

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

        if message_encoding == "ros1":
            parsed = parse_ros1_imu(data)
        else:
            parsed = parse_cdr_imu(data)
        if parsed is None:
            return None

        # header.stamp 优先用载荷内的传感器时间戳（header.stamp），
        # publish_time 含驱动/录制侧延迟且与各传感器不一致——LIO 等
        # 消费端依赖 LiDAR/IMU 同一时钟，混用会导致时序错配。
        # 优先取解析器给出的精确纳秒戳，避免浮点回转损失精度。
        stamp_ns = parsed.get("timestamp_ns")
        if not stamp_ns:
            sensor_t = parsed.get("timestamp")
            stamp_ns = _ns_to_time(sensor_t) if sensor_t else timestamp_ns

        imu_msg = Imu_pb2.Imu()
        imu_msg.header.stamp.sec     = int(stamp_ns) // 1_000_000_000
        imu_msg.header.stamp.nanosec = int(stamp_ns) % 1_000_000_000

        imu_msg.angular_velocity.x   = parsed["wx"]
        imu_msg.angular_velocity.y   = parsed["wy"]
        imu_msg.angular_velocity.z   = parsed["wz"]

        imu_msg.linear_acceleration.x = parsed["ax"]
        imu_msg.linear_acceleration.y = parsed["ay"]
        imu_msg.linear_acceleration.z = parsed["az"]

        return ConvertedMessage(
            topic=topic,
            payload=imu_msg.SerializeToString(),
            timestamp_ns=timestamp_ns,
        )
