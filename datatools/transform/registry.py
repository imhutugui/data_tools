"""
datatools.transform.registry — 转换器路由注册表。

按 schema_name 自动匹配对应的 TopicConverter。
"""

from __future__ import annotations

from datatools.lpp_log import get_logger
from typing import List, Optional, Set

from datatools.source.base import RawMessage
from datatools.transform.base import ConvertedMessage, TopicConverter
from datatools.transform.converters import (
    GenericRosConverter,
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
        # 已经告警过的 schema，避免逐条刷屏：
        # 一个 10Hz 的 topic 跑 10 分钟就是 6000 条同样的 WARN，真要看的那条会被埋掉。
        self._warned: Set[str] = set()

    def clear_warned(self) -> None:
        """清掉去重记录（换数据源 / 重新打开 bag 时调用，否则第二条 bag 不再告警）。"""
        self._warned.clear()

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

        注册顺序 = 优先级。**GenericRosConverter 必须最后注册**：它是定义驱动的
        兜底实现，通用但没有逐类型优化；PointCloud2/Imu 这类热点类型要让手写
        converter 先命中（子串匹配比较糙，例如 "Path" 也会命中 nav_msgs/Path
        以外的名字，所以顺序很重要）。
        """
        self.register(PointCloud2Converter(
            time_mode=time_mode, n_scans=n_scans, scan_rate=scan_rate))
        self.register(LivoxCustomMsgConverter())
        self.register(ImuConverter())
        self.register(OdometryConverter())
        self.register(PathConverter())
        self.register(LaserScanConverter())
        # 兜底：其余所有能解析出定义 + 找得到 proto 的类型
        self.register(GenericRosConverter())

    def convert(self, raw: RawMessage) -> Optional[ConvertedMessage]:
        """
        将 RawMessage 转换为 ConvertedMessage (protobuf 二进制)。

        ⚠️ **命中不等于成功**：某个 converter 的 can_convert() 返回 True 只是说明
        它"认这个类型"，实际转换仍可能失败（典型：手写 PointCloud2Converter 只认
        CDR，遇到 ROS1 bag 里同名的 PointCloud2 会返回 None）。以前的写法是命中即
        return，结果**兜底 converter 永远没有机会**，这类 topic 全部静默丢弃。
        所以这里改成"命中且成功才返回，失败则继续找下一个"。

        Returns:
            ConvertedMessage，或 None（所有 converter 都失败/不匹配）。
        """
        matched = False
        for converter in self._converters:
            if not converter.can_convert(raw.schema_name):
                continue
            matched = True
            out = converter.convert(
                raw.topic,
                raw.data,
                raw.timestamp_ns,
                getattr(raw, "message_encoding", "cdr"),
                schema_definition=getattr(raw, "schema_definition", b""),
                schema_name=getattr(raw, "schema_name", ""),
            )
            if out is not None:
                return out
            # 逐条失败只走 DEBUG（用于定位具体哪一条数据坏了）；
            # 给运维看的 WARN 在下面按 schema 去重后只打一次。
            _logger.debug(
                "[registry] %s 认领 '%s' 但转换失败，继续尝试下一个",
                type(converter).__name__, raw.schema_name)

        # 去重粒度 = topic：同一个类型挂在多个 topic 上时每个都该报一次，
        # 但同一个 topic 的成千上万条消息只报一次。
        key = f"{raw.schema_name}|{raw.topic}"
        if matched:
            self._warn_once(
                key,
                "[registry] schema '%s' (topic '%s') 所有匹配的 converter 都失败，该 topic 全部丢弃",
                raw.schema_name, raw.topic)
        else:
            self._warn_once(
                key,
                "[registry] No converter for schema '%s' (topic '%s')", raw.schema_name, raw.topic)
        return None

    def _warn_once(self, key: str, fmt: str, *args) -> None:
        """同一个 topic 只告警一次，避免逐条刷屏把日志淹掉。"""
        if key in self._warned:
            return
        self._warned.add(key)
        _logger.warning(fmt, *args)

    def supported_schemas(self) -> List[str]:
        """列出所有已注册 converter 支持的 schema 关键词。"""
        result = []
        for c in self._converters:
            result.append(type(c).__name__)
        return result
