"""
datatools.source — 数据源抽象层。

每个 DataSource 实现将不同的数据容器 (MCAP, rosbag2 等) 统一为
RawMessage 迭代器，供下游转换层消费。
"""

from datatools.source.base import DataSource, RawMessage, TopicInfo, SourceConfig
from datatools.source.mcap_source import McapSource
from datatools.source.rosbag1_source import Ros1BagSource, is_rosbag1
from datatools.source.rosbag_source import RosbagSource

__all__ = [
    "DataSource",
    "RawMessage",
    "TopicInfo",
    "SourceConfig",
    "McapSource",
    "Ros1BagSource",
    "RosbagSource",
    "is_rosbag1",
]
