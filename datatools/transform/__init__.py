"""
datatools.transform — 转换层。

将数据源输出的 CDR 二进制消息转换为 Protobuf 二进制消息。
每个 ROS2 消息类型对应一个 TopicConverter 实现。
"""

from datatools.transform.base import TopicConverter, ConvertedMessage
from datatools.transform.registry import ConverterRegistry
from datatools.transform.cdr_parser import (
    parse_cdr_imu,
    parse_cdr_laser_scan,
    parse_cdr_odometry,
    parse_cdr_path,
    parse_cdr_pointcloud2,
    parse_ros1_imu,
)
from datatools.transform.ros1_parser import (
    Ros1Schema,
    deserialize_ros1,
    parse_message_definitions,
)

__all__ = [
    "TopicConverter",
    "ConvertedMessage",
    "ConverterRegistry",
    "parse_cdr_imu",
    "parse_cdr_pointcloud2",
    "parse_cdr_odometry",
    "parse_cdr_path",
    "parse_cdr_laser_scan",
    "parse_ros1_imu",
    # 通用 ROS1 (ros1msg) 解析器
    "Ros1Schema",
    "deserialize_ros1",
    "parse_message_definitions",
]
