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
        # R8 seek 状态（seek_to() 设置，iter_messages() 消费）
        self._seek_target_ns: Optional[int] = None
        self._seek_chunk_offset: Optional[int] = None
        self._seek_eof: bool = False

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

        # R8: seek 过的迭代从目标 chunk 起读，跳过早于目标时间的消息
        if self._seek_eof:
            return
        if self._seek_chunk_offset is not None:
            self._file_handle.seek(self._seek_chunk_offset)
            skip_before_ns = self._seek_target_ns
            self._seek_chunk_offset = None
        else:
            # 重新 seek 到文件头
            self._file_handle.seek(0)
            skip_before_ns = None
        reader = make_reader(self._file_handle)

        count = 0
        for schema, channel, message in reader.iter_messages():
            topic = channel.topic

            # R8: seek 后跳过早于目标时间的消息（chunk 内线性跳过，
            # 只发生在目标 chunk 内，量级 = 单 chunk 消息数）
            if skip_before_ns is not None and message.log_time < skip_before_ns:
                continue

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

    # ------------------------------------------------------------------
    # 真 seek（R8）：MCAP summary section 有按 log_time 排序的 chunk index，
    # 可二分定位到目标时间所在的 chunk，而不是从头读。
    # ------------------------------------------------------------------

    def supports_seek(self) -> bool:
        return True

    def seek_to(self, timestamp_ns: int) -> bool:
        """定位到 timestamp_ns 的下一条消息（按 log_time）。

        用 mcap 库的 summary 索引找包含目标时间的 chunk，把文件指针
        seek 到该 chunk 起点；iter_messages() 会重新seek(0)，因此这里
        记录目标时间，由下次迭代从 chunk 内跳过更早的消息。
        """
        if not self._opened:
            self.open()
        try:
            self._file_handle.seek(0)
            reader = make_reader(self._file_handle)
            summary = reader.get_summary()
            if summary is None or not summary.chunk_indexes:
                return False
            # chunk_indexes: (log_time_min, log_time_max, chunk_start_offset, ...)
            target_chunk = None
            for ci in summary.chunk_indexes:
                if ci.log_time_max >= timestamp_ns:
                    target_chunk = ci
                    if ci.log_time_min >= timestamp_ns:
                        break   # 完整在目标之后的最早 chunk
            if target_chunk is None:
                # 目标时间晚于全部数据：定位到文件尾（空迭代）
                self._seek_target_ns = None
                self._seek_eof = True
                return True
            # 记录 seek 状态；iter_messages() 起始时先 seek 到该 chunk
            self._seek_chunk_offset = target_chunk.chunk_start_offset
            self._seek_target_ns = timestamp_ns
            self._seek_eof = False
            return True
        except Exception:
            return False

    @property
    def path(self) -> str:
        return self._path
