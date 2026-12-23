"""
datatools.context — 解析入口。

管理 DataSource + ConverterRegistry 的生命周期，供 CLI 的 list/topic/decode
命令使用。播放（publish）由 C++ 侧 datatools_cpp_play 承担。

用法::

    ctx = Context.from_config(Config(source_path="data.mcap"))
    topics = ctx.discover_topics()
    ctx.stop()
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import List, Optional, Set

from datatools.lpp_log import get_logger
from datatools.source.base import DataSource
from datatools.source.mcap_source import McapSource
from datatools.source.rosbag_source import RosbagSource
from datatools.transform.registry import ConverterRegistry

_logger = get_logger(__name__)


@dataclass
class Config:
    """解析配置。"""

    source_path: str = ""
    source_type: str = "auto"           # "auto" / "mcap" / "rosbag"
    topic_filter: Optional[Set[str]] = None
    start_time_ns: Optional[int] = None
    end_time_ns: Optional[int] = None
    max_frames: int = -1

    # R6.2 逐点时刻：hw=只用硬件时刻 / yaw=强制 yaw 外推 / auto=有则用、无则外推
    time_mode: str = "auto"
    n_scans: int = 6                    # 雷达线数（yaw 外推，MID360=6）
    scan_rate: float = 10.0             # 扫描频率 Hz（yaw 外推）


class Context:
    """数据源 + 通用转换器容器（只读解析，不建立任何传输后端）。"""

    def __init__(self, config: Config):
        self._config = config
        self._source: Optional[DataSource] = None
        self._source_opened = False
        self._registry: Optional[ConverterRegistry] = None

    @classmethod
    def from_config(cls, config: Config) -> "Context":
        ctx = cls(config)
        ctx._init_components()
        return ctx

    def _init_components(self) -> None:
        if self._config.source_type == "mcap":
            self._source = McapSource(self._config.source_path)
        else:  # "auto" / "rosbag"
            self._source = RosbagSource(self._config.source_path)

        self._registry = ConverterRegistry()
        self._registry.register_standard_types(
            time_mode=self._config.time_mode,
            n_scans=self._config.n_scans,
            scan_rate=self._config.scan_rate,
        )

    def _ensure_source_open(self) -> None:
        """幂等地确保数据源已打开。"""
        if self._source is None:
            self._init_components()
        if not self._source_opened:
            self._source.open()
            self._source_opened = True

    def discover_topics(self) -> List:
        self._ensure_source_open()
        return self._source.discover()

    def stop(self) -> None:
        if self._source:
            self._source.close()
        self._source_opened = False

    @property
    def source(self) -> Optional[DataSource]:
        return self._source

    @property
    def registry(self) -> Optional[ConverterRegistry]:
        return self._registry
