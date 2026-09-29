"""
datatools.transform.registry — 转换器路由注册表。

按 schema_name 自动匹配对应的 TopicConverter。
"""

from __future__ import annotations

from datatools.lpp_log import get_logger
from typing import List, Optional

from datatools.source.base import RawMessage
from datatools.transform.base import ConvertedMessage, TopicConverter
from datatools.transform.converters import (
    ImuConverter,
    LaserScanConverter,
    LivoxCustomMsgConverter,
    OdometryConverter,
    PathConverter,
    PointCloud2Converter,
)

_logger = get_logger(__name__)


class ConverterRegistry:
    """
    按 schema_name 路由到对应的 TopicConverter。

    用法::

        registry = ConverterRegistry()
        msg = registry.convert(raw_message)
    """

    def __init__(self):
        self._converters: List[TopicConverter] = []

    def register(self, converter: TopicConverter) -> None:
        self._converters.append(converter)
        _logger.debug("[registry] Registered converter: %s", type(converter).__name__)

    def register_standard_types(
        self,
        time_mode: str = "auto",
        n_scans: int = 6,
        scan_rate: float = 10.0,
    ) -> None:
        """注册内置的标准类型转换器。

        Args:
            time_mode: R6.2 逐点时刻策略，透传给 PointCloud2Converter
                       （hw=只用硬件时刻 / yaw=强制外推 / auto=有则用、无则外推）
            n_scans:   雷达线数（yaw 外推用，MID360=6）
            scan_rate: 扫描频率 Hz（yaw 外推用）
        """
        self.register(PointCloud2Converter(
            time_mode=time_mode, n_scans=n_scans, scan_rate=scan_rate))
        self.register(LivoxCustomMsgConverter())
        self.register(ImuConverter())
        self.register(OdometryConverter())
        self.register(PathConverter())
        self.register(LaserScanConverter())

    def convert(self, raw: RawMessage) -> Optional[ConvertedMessage]:
        """
        将 RawMessage 转换为 ConvertedMessage (protobuf 二进制)。

        如果找不到合适的 converter，返回 None (该消息被丢弃)。
        """
        for converter in self._converters:
            if converter.can_convert(raw.schema_name):
                return converter.convert(
                    raw.topic,
                    raw.data,
                    raw.timestamp_ns,
                    getattr(raw, "message_encoding", "cdr"),
                )
        _logger.warning("[registry] No converter for schema '%s' (topic '%s')", raw.schema_name, raw.topic)
        return None

    def supported_schemas(self) -> List[str]:
        """列出所有已注册 converter 支持的 schema 关键词。"""
        result = []
        for c in self._converters:
            result.append(type(c).__name__)
        return result
