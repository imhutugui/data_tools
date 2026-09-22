"""
datatools.source.mcap_source — MCAP 文件数据源。

使用 mcap 库读取 MCAP 容器格式（ROS2 bag 默认使用 MCAP 容器），
支持 topic 过滤和时间窗口。
"""

from __future__ import annotations

from typing import Iterator, List, Optional, Set

from mcap.reader import make_reader

from datatools.source.base import DataSource, RawMessage, TopicInfo


class McapSource(DataSource):
    """
    MCAP 文件数据源。

    用法::

        source = McapSource("/path/to/data.mcap")
        source.open()
        for msg in source.iter_messages(topic_filter={"/imu"}):
            process(msg)
        source.close()
    """

    def __init__(self, path: str):
        self._path = path
        self._file_handle = None
        self._topics: List[TopicInfo] = []
        self._opened = False

    def open(self) -> None:
        """打开 MCAP 文件。"""
        if self._opened:
            return
        self._file_handle = open(self._path, "rb")
        self._opened = True

    def discover(self) -> List[TopicInfo]:
        """第一遍扫描：收集所有 topic 和 schema 信息。"""
        if not self._opened:
            self.open()

        # 重新 seek 到文件头
        self._file_handle.seek(0)
        reader = make_reader(self._file_handle)

        topic_map: dict[str, dict] = {}
        for schema, channel, message in reader.iter_messages():
            tname = channel.topic
            if tname not in topic_map:
                topic_map[tname] = {
                    "schema_name": schema.name if schema else "",
                    "encoding": channel.message_encoding if channel else "",
                    "definition": schema.data if schema else b"",
                    "count": 0,
                }
            topic_map[tname]["count"] += 1

        self._topics = [
            TopicInfo(
                name=t,
                schema_name=info["schema_name"],
                schema_encoding=info["encoding"],
                message_count=info["count"],
                schema_definition=info["definition"],
            )
            for t, info in topic_map.items()
        ]
        return self._topics

    def iter_messages(
        self,
        topic_filter: Optional[Set[str]] = None,
        start_time_ns: Optional[int] = None,
        end_time_ns: Optional[int] = None,
        max_frames: int = -1,
    ) -> Iterator[RawMessage]:
        """第二遍读取：按过滤条件 yield RawMessage。"""
        if not self._opened:
            self.open()

        # 重新 seek 到文件头
        self._file_handle.seek(0)
        reader = make_reader(self._file_handle)

        count = 0
        for schema, channel, message in reader.iter_messages():
            topic = channel.topic

            # topic 过滤
            if topic_filter and topic not in topic_filter:
                continue

            # 时间戳 (mcap Message.log_time / publish_time 是纳秒)
            ts_ns = message.publish_time if hasattr(message, "publish_time") else message.log_time
            if start_time_ns is not None and ts_ns < start_time_ns:
                continue
            if end_time_ns is not None and ts_ns > end_time_ns:
                continue

            # 最大帧数限制
            if max_frames > 0 and count >= max_frames:
                break

            yield RawMessage(
                topic=topic,
                schema_name=schema.name if schema else "",
                timestamp_ns=message.publish_time,
                log_time_ns=message.log_time,
                data=message.data,
                message_encoding=channel.message_encoding if channel else "cdr",
                schema_definition=schema.data if schema else b"",
            )
            count += 1

    def close(self) -> None:
        if self._file_handle:
            self._file_handle.close()
            self._file_handle = None
            self._opened = False

    @property
    def path(self) -> str:
        return self._path
