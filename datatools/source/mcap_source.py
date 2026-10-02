"""
datatools.source.mcap_source — MCAP 文件数据源。

使用 mcap 库读取 MCAP 容器格式（ROS2 bag 默认使用 MCAP 容器），
支持 topic 过滤和时间窗口。
"""

from __future__ import annotations

from typing import Iterator, List, Optional, Set, Tuple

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
        # D-1: discover() 顺带记录的首末 log_time（summary 缺失时的兜底）
        self._time_range_ns: Optional[Tuple[int, int]] = None
        # R8 seek 状态（seek_to() 设置，iter_messages() 消费）
        self._seek_target_ns: Optional[int] = None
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
        first_ns: Optional[int] = None
        last_ns: Optional[int] = None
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
            # D-1 兜底：无 summary 的 MCAP 靠这一遍遍历拿到首末 log_time
            log_time = int(message.log_time)
            if first_ns is None or log_time < first_ns:
                first_ns = log_time
            if last_ns is None or log_time > last_ns:
                last_ns = log_time
        if first_ns is not None and last_ns is not None:
            self._time_range_ns = (first_ns, last_ns)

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

        # R8: seek_to() 记录的目标时间 → 交给 mcap 库的 iter_messages(start_time)
        # 做 summary 索引二分定位（实测 1GB 文件 ~8ms 定位到 300s 处）。
        # 一次迭代消费后即失效。目标越界时为空迭代。
        if self._seek_eof:
            return
        if self._seek_target_ns is not None:
            reader_start = self._seek_target_ns
            self._seek_target_ns = None
            if start_time_ns is None or reader_start > start_time_ns:
                start_time_ns = reader_start
        self._file_handle.seek(0)
        reader = make_reader(self._file_handle)

        count = 0
        for schema, channel, message in reader.iter_messages(
                start_time=start_time_ns, end_time=end_time_ns):
            topic = channel.topic

            # topic 过滤
            if topic_filter and topic not in topic_filter:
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

    # ------------------------------------------------------------------
    # D-1: 首末消息时间（duration_ns 的来源）——优先读 summary 的
    # Statistics 记录（毫秒级），无 summary 时用 discover() 遍历时记下的值。
    # ------------------------------------------------------------------

    def time_range_ns(self) -> Optional[Tuple[int, int]]:
        if self._time_range_ns is not None:
            return self._time_range_ns
        if not self._opened:
            self.open()
        try:
            self._file_handle.seek(0)
            summary = make_reader(self._file_handle).get_summary()
        except Exception:  # noqa: BLE001 - 读不出统计就没有 duration，不报错
            return None
        stats = summary.statistics if summary is not None else None
        if stats is None or not stats.message_count:
            return None
        start_ns = int(stats.message_start_time)
        end_ns = int(stats.message_end_time)
        if start_ns <= 0 or end_ns <= start_ns:
            return None
        self._time_range_ns = (start_ns, end_ns)
        return self._time_range_ns

    def seek_to(self, timestamp_ns: int) -> bool:
        """定位到 timestamp_ns 的下一条消息（按 log_time）。

        实现说明：定位本体交给 mcap 库的 iter_messages(start_time=...)——
        它内部用 summary 的 chunk index 做二分（O(log n) chunk + O(1) 定位），
        且正确处理 chunk_start_offset 的记录布局（手工偏移计算在
        chunk_start_offset 指向 ChunkIndex 记录的写入器上会错位，实测踩过）。
        这里只校验 summary 索引存在并记录目标时间；一次迭代消费后失效。
        """
        if not self._opened:
            self.open()
        try:
            self._file_handle.seek(0)
            summary = make_reader(self._file_handle).get_summary()
            if summary is None or not summary.chunk_indexes:
                return False  # 无索引的 MCAP：退化为线性（start_time 过滤仍正确）
        except Exception:
            return False
        self._seek_target_ns = int(timestamp_ns)
        self._seek_eof = False
        return True

    @property
    def path(self) -> str:
        return self._path
