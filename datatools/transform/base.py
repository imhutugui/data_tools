"""
datatools.transform.base — 转换层抽象基类。
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from typing import NamedTuple, Optional


class ConvertedMessage(NamedTuple):
    """
    转换完成的消息。

    消费端按 topic 路由后，直接 ParseFromString(payload) 即可。
    """

    topic: str
    payload: bytes                       # protobuf 二进制
    timestamp_ns: int                    # 原始时间戳 (纳秒，不变)
    schema_desc: Optional[str] = None    # base64 FileDescriptorSet (可选，供 Foxglove 等)


class TopicConverter(ABC):
    """
    消息类型转换器。

    每个 ROS2 消息类型 (如 sensor_msgs/Imu) 实现一个 converter。
    通过 ConverterRegistry 按 schema_name 路由。
    """

    @abstractmethod
    def can_convert(self, schema_name: str) -> bool:
        """判断本 converter 是否处理该 schema。"""
        ...

    @abstractmethod
    def convert(
        self,
        topic: str,
        data: bytes,
        timestamp_ns: int,
        message_encoding: str = "cdr",
        schema_definition: bytes = b"",
        schema_name: str = "",
    ) -> Optional[ConvertedMessage]:
        """
        将序列化二进制转为 protobuf 二进制。

        Args:
            topic:            消息 topic 名称
            data:             序列化字节 (ROS2 CDR / ROS1 / protobuf)
            timestamp_ns:     原始时间戳 (纳秒)
            message_encoding: 容器内消息编码:
                              "cdr" (ROS2, 默认) / "ros1" / "protobuf"
            schema_definition: 容器内嵌的消息定义文本 (ros2msg / ros1msg)。
                              MCAP 与 ROS1 bag 都自带；**rosbag2 SQLite (.db3) 恒为空**，
                              通用转换器会退到本地 .msg 仓库按类型名查。
            schema_name:      容器声明的 ROS 类型名（如 ``sensor_msgs/msg/Imu``）。
                              手写 converter 通常不需要（can_convert 已用分类号判断过），
                              通用转换器靠它定位 proto message 类。

        后两个参数带默认值是刻意的：Python ABC 不校验签名，已有的 6 个手写
        converter **一行都不用改**。

        Returns:
            ConvertedMessage, 或 None 表示无法转换 (跳过)
        """
        ...
