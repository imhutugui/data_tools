"""
datatools.source.rosbag_source — rosbag 文件数据源（按容器格式分派）。

``datatools`` 支持两类 "rosbag" 文件，本数据源通过嗅探文件头自动分派：

- **ROS1 bag (rosbag v2.0)**，``.bag`` → :class:`Ros1BagSource`
- **rosbag2 / MCAP 容器** → :class:`McapSource`
- **rosbag2 旧版 SQLite**，``.db3`` → :class:`Ros2BagSource`

用法::

    from datatools.source import RosbagSource

    src = RosbagSource("data.bag")     # 或 "data.mcap"
    src.open()
    topics = src.discover()
    for raw in src.iter_messages():
        ...
    src.close()
"""

from __future__ import annotations

from typing import Iterator, List, Optional, Set, Tuple

from datatools.source.base import DataSource, RawMessage, TopicInfo
from datatools.source.mcap_source import McapSource
from datatools.source.rosbag1_source import BAG_MAGIC, Ros1BagSource
from datatools.source.rosbag2_source import Ros2BagSource

# MCAP 文件魔术: b"\x89MCAP0\r\n"
_MCAP_MAGIC = b"\x89MCAP0"
_SQLITE_MAGIC = b"SQLite format 3\x00"
_HEADER_PROBE = 16  # 足以区分上述三种容器


def _detect_container_format(path: str) -> str:
    """嗅探文件头，返回 'mcap' / 'rosbag1' / 'sqlite' / 'unknown'。"""
    try:
        with open(path, "rb") as f:
            header = f.read(_HEADER_PROBE)
    except OSError:
        return "unknown"

    if header.startswith(BAG_MAGIC):
        return "rosbag1"
    if header.startswith(_MCAP_MAGIC) or b"MCAP0" in header:
        return "mcap"
    if header.startswith(_SQLITE_MAGIC):
        return "sqlite"
    return "unknown"


class RosbagSource(DataSource):
    """
    rosbag 文件数据源。

    自动识别容器格式并委托给对应的底层读取器：
    ROS1 bag (v2.0) → Ros1BagSource；其余 → McapSource（rosbag2 默认容器）。
    """

    def __init__(self, path: str):
        self._path = path
        self._format = _detect_container_format(path)
        if self._format == "rosbag1":
            self._impl: DataSource = Ros1BagSource(path)
        elif self._format == "sqlite":
            self._impl = Ros2BagSource(path)
        else:
            # 回退：按 MCAP 处理（rosbag2 默认容器）；格式不符时 open() 会报错
            self._impl = McapSource(path)
            self._format = "mcap"

    @property
    def format(self) -> str:
        """实际使用的容器格式：``"mcap"`` / ``"rosbag1"`` / ``"sqlite"``。"""
        return self._format

    def open(self) -> None:
        self._impl.open()

    def discover(self) -> List[TopicInfo]:
        return self._impl.discover()

    def iter_messages(
        self,
        topic_filter: Optional[Set[str]] = None,
        start_time_ns: Optional[int] = None,
        end_time_ns: Optional[int] = None,
        max_frames: int = -1,
    ) -> Iterator[RawMessage]:
        yield from self._impl.iter_messages(
            topic_filter=topic_filter,
            start_time_ns=start_time_ns,
            end_time_ns=end_time_ns,
            max_frames=max_frames,
        )

    def close(self) -> None:
        self._impl.close()

    def time_range_ns(self) -> Optional[Tuple[int, int]]:
        """首末消息时间 (纳秒)；底层容器不支持或读不到时返回 None。"""
        range_fn = getattr(self._impl, "time_range_ns", None)
        if not callable(range_fn):
            return None
        return range_fn()
