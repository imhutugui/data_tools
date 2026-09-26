"""
datatools.backend.ecal_backend — eCAL 5 发布端。

使用 eCAL 共享内存传输 (本机跨进程零拷贝)。
仅限 Linux/Windows，macOS 不推荐。
"""

from __future__ import annotations

from datatools.lpp_log import get_logger
import sys
from typing import Dict, Optional

from datatools.backend.base import Backend, BackendConfig, ChannelId
from datatools.backend import frame_format as ff
from datatools.platform_compat import describe_platform, require_platform

_logger = get_logger(__name__)


def _import_ecal_core():
    """导入 eCAL Python 核心 API，兼容新旧两种包结构。

    新版 pip ecal5（>=5.12）把 initialize/publisher/subscriber 等放在
    ecal.core.core 子模块；旧版直接放在 ecal.core 命名空间。这里统一
    返回可用的模块对象，调用方无需感知差异。
    """
    import ecal.core as ecal
    if hasattr(ecal, "initialize"):
        return ecal
    from ecal.core import core as core_mod
    return core_mod


class EcalBackend(Backend):
    """eCAL 5 发布端。"""

    def __init__(self, config: BackendConfig):
        self._config = config
        self._ecal = None
        self._publishers: Dict[ChannelId, object] = {}
        self._topics: Dict[ChannelId, str] = {}
        self._counters: Dict[ChannelId, int] = {}
        self._counter: int = 0
        self._started: bool = False

    @property
    def name(self) -> str:
        return "ecal"

    def start(self) -> None:
        # macOS 无 eCAL 官方构建（共享内存 IPC 不可用）—— 显式拒绝，
        # 不要退化成 "pip install ecal5" 这种在 macOS 上无解的提示。
        require_platform(
            "eCAL 发布端",
            blocked=("macos",),
            hint="请改用 zmq 或 ws 后端",
        )
        try:
            self._ecal = _import_ecal_core()
        except ImportError:
            raise RuntimeError(
                "eCAL not installed. Install with: pip install ecal5"
            )
        ecal = self._ecal
        ecal.initialize(sys.argv, self._config.ecal_process_name)
        ecal.mon_initialize()
        self._started = True
        # 版本 + 平台写进日志：Windows/Linux 的 eCAL 版本可能不一致，
        # 且 eCAL 与它自带的 protobuf 运行时强绑定，出符号错时靠这条日志定位。
        _logger.info(
            "[ecal] eCAL backend started (process=%s, %s)",
            self._config.ecal_process_name,
            describe_platform(),
        )

    def stop(self) -> None:
        for pub in self._publishers.values():
            try:
                pub.destroy()
            except Exception:
                pass
        self._publishers.clear()
        if self._ecal is not None:
            try:
                self._ecal.mon_finalize()
                self._ecal.finalize()
            except Exception:
                pass
        self._started = False
        self._ecal = None
        _logger.info("[ecal] eCAL backend stopped")

    def advertise(self, topic: str, schema_desc: str = "") -> ChannelId:
        if self._ecal is None:
            raise RuntimeError("eCAL not started")
        ecal_topic = f"proto:{topic.lstrip('/')}"
        pub = self._ecal.publisher(ecal_topic, "proto")
        self._counter += 1
        self._publishers[self._counter] = pub
        self._topics[self._counter] = topic
        _logger.debug("[ecal] Advertised eCAL topic %s", ecal_topic)
        return ChannelId(self._counter)

    def publish(self, channel_id: ChannelId, payload: bytes, timestamp_ns: int) -> None:
        pub = self._publishers.get(channel_id)
        if pub is None:
            raise RuntimeError(f"Unknown eCAL channel {channel_id}")
        # R3 统一帧格式: [8B BE ts][1B schema_ver][payload]
        pub.send(ff.pack_frame(payload, timestamp_ns))
        self._counters[channel_id] = self._counters.get(channel_id, 0) + 1

    def publish_eof(self, timestamp_ns: int) -> None:
        """R4: 数据源读完后发流结束控制帧。

        ⚠️ 消费端必须同时实现超时兜底——发布端可能异常退出而永远不发 EOF。
        """
        if not self._started:
            return
        ecal_topic = f"proto:{ff.EOF_TOPIC.lstrip('/')}"
        pub = self._ecal.publisher(ecal_topic, "proto")
        pub.send(ff.pack_eof_frame(timestamp_ns))
        _logger.info("[ecal] EOF frame published to %s (ts=%d)", ecal_topic, timestamp_ns)

    def is_healthy(self) -> bool:
        return self._started and self._ecal is not None

    def stats(self) -> dict:
        """返回每个 channel 的发布计数。"""
        return dict(self._counters)
