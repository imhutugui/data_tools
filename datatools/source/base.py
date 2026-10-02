"""
datatools.source.base — 数据源抽象基类和核心数据类型。
"""

from __future__ import annotations

from abc import ABC, abstractmethod
from dataclasses import dataclass, field
from typing import Iterator, List, NamedTuple, Optional, Set, Tuple


class RawMessage(NamedTuple):
    """
    从数据源读取的原始消息。

    不做任何解析，payload 保持容器中的原始二进制格式
    (MCAP 中通常是 CDR 序列化)。
    """

    topic: str          # 消息 topic 名称, 如 "/vanjee_lidar_imu_packets"
    schema_name: str    # 消息 schema 名称, 如 "sensor_msgs/msg/Imu"
    timestamp_ns: int   # 消息时间戳 (纳秒)
    log_time_ns: int    # 日志记录时间戳 (纳秒)
    data: bytes         # 原始 CDR/protobuf 二进制
    message_encoding: str = "cdr"  # 容器内消息编码: "cdr" (ROS2) / "ros1" / "protobuf"
    schema_definition: bytes = b""  # 消息定义文本 (ros1msg/ros2msg)，供通用解析器使用


class TopicInfo(NamedTuple):
    """topic 元信息。"""

    name: str              # "/sensor_msgs/Imu"
    schema_name: str       # "sensor_msgs/msg/Imu"
    schema_encoding: str   # "ros2msg" / "ros1msg" / "protobuf" / "cdr"
    message_count: int
    schema_definition: bytes = b""  # 消息定义文本 (ros1msg/ros2msg)


@dataclass
class SourceConfig:
    """数据源配置。"""

    path: str                                          # 文件路径
    topic_filter: Optional[Set[str]] = None            # 可选 topic 白名单
    start_time_ns: Optional[int] = None                # 可选起始时间 (ns)
    end_time_ns: Optional[int] = None                 # 可选结束时间 (ns)
    max_frames: int = -1                               # 最大消息数 (-1 = 全部)


class DataSource(ABC):
    """
    数据源抽象基类。

    生命周期:
        open() → discover() → iter_messages() → close()
    """

    @abstractmethod
    def open(self) -> None:
        """打开数据源，加载索引。"""
        ...

    @abstractmethod
    def discover(self) -> List[TopicInfo]:
        """发现所有 topic 及其 schema 信息。"""
        ...

    @abstractmethod
    def iter_messages(
        self,
        topic_filter: Optional[Set[str]] = None,
        start_time_ns: Optional[int] = None,
        end_time_ns: Optional[int] = None,
        max_frames: int = -1,
    ) -> Iterator[RawMessage]:
        """
        迭代读取消息。

        Args:
            topic_filter:  可选 topic 名称集合，None 表示全部
            start_time_ns: 可选起始时间 (纳秒)
            end_time_ns:   可选结束时间 (纳秒)
            max_frames:    最大消息数 (-1 = 全部)

        Yields:
            RawMessage
        """
        ...

    @abstractmethod
    def close(self) -> None:
        """释放资源。"""
        ...

    # ------------------------------------------------------------------
    # 真 seek（R8，可选能力）：按时间戳定位，避免从头回放。
    # 基类默认不支持（返回 False），各数据源按容器能力覆写。
    # ------------------------------------------------------------------

    def seek_to(self, timestamp_ns: int) -> bool:
        """
        定位到 timestamp_ns 的下一条消息（含），后续 iter_messages() 从这里继续。

        Returns:
            是否支持并成功定位；默认 False（数据源不支持随机访问）。
        """
        return False

    def supports_seek(self) -> bool:
        """是否支持 seek_to()。"""
        return False

    # ------------------------------------------------------------------
    # 时间范围（D-1：`list --json` 的 duration_ns 字段）
    # 只读容器索引/统计，不解码任何消息载荷。
    # ------------------------------------------------------------------

    def time_range_ns(self) -> Optional[Tuple[int, int]]:
        """
        文件首末消息时间 (纳秒)。

        Returns:
            ``(首时间, 末时间)``；容器无索引且未做任何遍历时返回 None（不臆造）。
        """
        return None
