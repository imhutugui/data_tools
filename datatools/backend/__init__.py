"""
datatools.backend — 中间件发布层。

可插拔的发布后端：ZMQ (默认) / eCAL (高性能) / WebSocket (可视化)。
"""

from datatools.backend.base import Backend, ChannelId, BackendConfig
from datatools.backend.factory import BackendFactory
from datatools.backend.zmq_backend import ZmqBackend

__all__ = [
    "Backend",
    "ChannelId",
    "BackendConfig",
    "BackendFactory",
    "ZmqBackend",
]
