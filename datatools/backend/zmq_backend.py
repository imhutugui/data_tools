"""
datatools.backend.zmq_backend — ZMQ PUB/SUB 发布端。

默认跨平台后端。支持 TCP 和 IPC (共享内存) 传输。

线上格式 (多帧消息)：
  Frame 0: topic_name (UTF-8, 如 "/sensor_msgs/Imu")
  Frame 1: [1B schema_version] + [protobuf payload]
"""

from __future__ import annotations

from datatools.lpp_log import get_logger
from typing import Dict, Optional

import zmq

from datatools.backend.base import Backend, BackendConfig, ChannelId

_logger = get_logger(__name__)

_SCHEMA_VERSION = 0x01  # 1 字节 schema 版本前缀


class ZmqBackend(Backend):
    """
    ZMQ PUB 发布端。

    用法::

        cfg = BackendConfig(name="zmq", zmq_bind_addr="tcp://*:5555")
        backend = ZmqBackend(cfg)
        backend.start()
        ch = backend.advertise("/imu")
        backend.publish(ch, proto_bytes, timestamp_ns)
        backend.stop()
    """

    def __init__(self, config: BackendConfig):
        self._config = config
        self._ctx: Optional[zmq.Context] = None
        self._pub: Optional[zmq.Socket] = None
        self._channels: Dict[ChannelId, str] = {}
        self._counter: int = 0
        self._started = False

    @property
    def name(self) -> str:
        return "zmq"

    def start(self) -> None:
        if self._started:
            return
        self._ctx = zmq.Context()
        self._pub = self._ctx.socket(zmq.PUB)
        self._pub.set_hwm(self._config.zmq_hwm)

        # 选择传输方式
        if self._config.zmq_ipc:
            bind_addr = "ipc:///tmp/datatools_pub.ipc"
            _logger.info("[zmq] backend bound to %s (IPC)", bind_addr)
        else:
            bind_addr = self._config.zmq_bind_addr
            _logger.info("[zmq] backend bound to %s (TCP)", bind_addr)

        self._pub.bind(bind_addr)
        self._started = True

    def stop(self) -> None:
        if self._pub is not None:
            self._pub.close()
            self._pub = None
        if self._ctx is not None:
            self._ctx.term()
            self._ctx = None
        self._started = False
        _logger.info("[zmq] backend stopped")

    def advertise(self, topic: str, schema_desc: str = "") -> ChannelId:
        self._counter += 1
        self._channels[self._counter] = topic
        _logger.debug("[zmq] Advertised topic %s → channel %d", topic, self._counter)
        return ChannelId(self._counter)

    def publish(self, channel_id: ChannelId, payload: bytes, timestamp_ns: int) -> None:
        if not self._started or self._pub is None:
            raise RuntimeError("ZMQ backend not started")

        topic = self._channels.get(channel_id, "")
        if not topic:
            _logger.warning("[zmq] Publish to unknown channel %d", channel_id)
            return

        # 多帧: [topic, version+payload]
        frame1 = bytes([_SCHEMA_VERSION]) + payload
        self._pub.send_multipart([topic.encode("utf-8"), frame1])

    def is_healthy(self) -> bool:
        return self._started and self._pub is not None

    # ------------------------------------------------------------------
    # 测试辅助：创建 SUB socket 连接本 backend
    # ------------------------------------------------------------------

    def create_subscriber(self, topics: Optional[list[str]] = None) -> zmq.Socket:
        """
        创建 ZMQ SUB socket 连接本发布端（用于测试/本地消费）。

        Args:
            topics: 订阅的 topic 列表，None = 全部

        Returns:
            zmq.SUB socket
        """
        ctx = zmq.Context()
        sub = ctx.socket(zmq.SUB)

        if self._config.zmq_ipc:
            connect_addr = "ipc:///tmp/datatools_pub.ipc"
        else:
            # 将 bind 地址转为 connect 地址
            connect_addr = self._config.zmq_bind_addr.replace("*", "localhost")

        sub.connect(connect_addr)
        if topics:
            for t in topics:
                sub.setsockopt_string(zmq.SUBSCRIBE, t)
        else:
            sub.setsockopt_string(zmq.SUBSCRIBE, "")  # 订阅所有
        return sub
