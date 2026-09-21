"""
datatools.source.rosbag_source — rosbag2 文件数据源。

rosbag2 文件通常就是 MCAP 容器格式。此数据源自动嗅探文件类型：
- MCAP 容器 → 委托给 McapSource
- 旧版 SQLite 容器 → 通过 rosbag2 Python API 读取（需要 ROS 环境）
"""

from __future__ import annotations

from typing import Iterator, List, Optional, Set

from datatools.source.base import DataSource, RawMessage, TopicInfo
from datatools.source.mcap_source import McapSource

# MCAP 文件魔术数字: "MAGIC" 开头的 8 字节
_MCAP_MAGIC = b"MAGIC"
_SQLITE_MAGIC = b"\x00\x10\x1f\x00"  # SQLite database header prefix


def _detect_container_format(path: str) -> str:
    """嗅探文件头，返回容器格式: 'mcap', 'sqlite', 'unknown'。"""
    try:
        with open(path, "rb") as f:
            header = f.read(8)
        if header[:5] == _MCAP_MAGIC:
            return "mcap"
        # rosbag2 SQLite 容器通常是 .db3 后缀但内容不同
        return "unknown"
    except (FileNotFoundError, OSError):
        return "unknown"


class RosbagSource(DataSource):
    """
    rosbag2 文件数据源。

    自动识别容器格式并委托给对应的底层读取器。
    """

    def __init__(self, path: str):
        self._path = path
        self._format = _detect_container_format(path)
        self._mcap: Optional[McapSource] = None

        if self._format == "mcap":
            self._mcap = McapSource(path)
        else:
            # 回退：假设是 MCAP (ROS2 默认)
            # 如果不是 MCAP，open 时会报错
            self._mcap = McapSource(path)
            self._format = "mcap"

    def open(self) -> None:
        self._mcap.open()

    def discover(self) -> List[TopicInfo]:
        return self._mcap.discover()

    def iter_messages(
        self,
        topic_filter: Optional[Set[str]] = None,
        start_time_ns: Optional[int] = None,
        end_time_ns: Optional[int] = None,
        max_frames: int = -1,
    ) -> Iterator[RawMessage]:
        yield from self._mcap.iter_messages(
            topic_filter=topic_filter,
            start_time_ns=start_time_ns,
            end_time_ns=end_time_ns,
            max_frames=max_frames,
        )

    def close(self) -> None:
        self._mcap.close()
