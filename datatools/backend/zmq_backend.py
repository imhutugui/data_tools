"""
datatools.backend.zmq_backend — ZMQ PUB/SUB 发布端。

默认跨平台后端。支持 TCP 和 IPC (共享内存) 传输。

线上格式 (多帧消息，R3 统一后)：
  Frame 0: topic_name (UTF-8, 如 "/sensor_msgs/Imu")
  Frame 1: [8B BE timestamp_ns] + [1B schema_ver] + [protobuf payload]
           （schema_ver=0x01 数据帧 / 0x00 EOF 控制帧，见 backend/frame_format.py）

背压（R5，可选）：config.zmq_max_inflight > 0 时额外 bind DEALER ack 通道
（地址 = 数据端口 + 1，或 config.zmq_ack_bind_addr），协作型消费端每处理完
一条消息回发 [8B BE seq]；在途未确认数超限时阻塞发布。消费端必须先订阅数据
端口 +1 的 ack 通道并逐条回 ack，否则发布端会在 max_inflight 条后永久阻塞
——非协作消费端请勿启用。
"""

from __future__ import annotations

from datatools.lpp_log import get_logger
from typing import Dict, Optional

import threading
import time
import zmq

from datatools.backend.base import Backend, BackendConfig, ChannelId
from datatools.backend import frame_format as ff

_logger = get_logger(__name__)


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

        # R5 背压状态
        self._max_inflight: int = getattr(config, "zmq_max_inflight", 0)
        self._ack_bind_addr: str = getattr(config, "zmq_ack_bind_addr", "") or ""
        self._ack_sock: Optional[zmq.Socket] = None
        self._inflight: int = 0
        self._publish_seq: int = 0
        self._ack_seen: bool = False
        self._ack_lock = threading.Lock()

    @property
    def name(self) -> str:
        return "zmq"

    def _ack_addr(self) -> str:
        if self._ack_bind_addr:
            return self._ack_bind_addr
        # 默认：数据端口 + 1（tcp://*:5555 → tcp://*:5556）
        addr = self._config.zmq_bind_addr
        if addr.startswith("tcp://*:"):
            try:
                return f"tcp://*:{int(addr.rsplit(':', 1)[1]) + 1}"
            except ValueError:
                pass
        return ""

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

        # R5: 背压 ack 通道（DEALER bind，消费端 connect）
        if self._max_inflight > 0:
            ack_addr = self._ack_addr()
            if not ack_addr:
                _logger.warning(
                    "[zmq] max_inflight=%d but cannot derive ack address from %s; "
                    "backpressure disabled", self._max_inflight, self._config.zmq_bind_addr)
                self._max_inflight = 0
            else:
                self._ack_sock = self._ctx.socket(zmq.DEALER)
                self._ack_sock.bind(ack_addr)
                self._ack_sock.setsockopt(zmq.RCVHWM, self._max_inflight)
                _logger.info("[zmq] ack channel bound to %s (max_inflight=%d, "
                             "consumers must send 8B BE seq after processing)",
                             ack_addr, self._max_inflight)

    def _drain_acks(self) -> None:
        """收取全部 pending ack，更新在途计数。"""
        if self._ack_sock is None:
            return
        while True:
            try:
                frame = self._ack_sock.recv(zmq.NOBLOCK)
                seq = ff.parse_ack(frame)
                if seq is None:
                    continue
                with self._ack_lock:
                    if not self._ack_seen:
                        # 首个 ack：慢加入期被 PUB 丢弃的帧永远不会被确认，
                        # 以首个 ack 为基准把在途数归零，避免永久死锁。
                        self._ack_seen = True
                        self._inflight = 0
                        _logger.info("[zmq] first ack received (seq=%d); "
                                     "inflight reset to 0", seq)
                    self._inflight = max(0, self._inflight - 1)
            except zmq.Again:
                break
            except Exception as e:
                _logger.debug("[zmq] ack recv error: %s", e)
                break

    def stop(self) -> None:
        if self._pub is not None:
            self._pub.close()
            self._pub = None
        if self._ack_sock is not None:
            self._ack_sock.close(linger=0)
            self._ack_sock = None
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

        # R5: 背压——在途未确认数超限时阻塞（阻塞而非丢弃：丢 IMU 会破坏去畸变）
        if self._max_inflight > 0:
            while True:
                self._drain_acks()
                with self._ack_lock:
                    if self._inflight < self._max_inflight or not self._ack_seen:
                        if self._ack_seen:
                            self._inflight += 1
                        break
                time.sleep(0.005)

        # 多帧: [topic, 8B_ts + 1B_ver + payload]（R3 统一帧格式）
        frame1 = ff.pack_frame(payload, timestamp_ns)
        self._pub.send_multipart([topic.encode("utf-8"), frame1])

        if self._max_inflight > 0:
            with self._ack_lock:
                self._publish_seq += 1
        # EOF 控制帧走 publish_eof()

    def publish_eof(self, timestamp_ns: int) -> None:
        """R4: 数据源读完后发布流结束控制帧到约定 topic（默认 __eof）。

        ⚠️ 消费端必须同时实现超时兜底——发布端可能异常退出而永远不发 EOF。
        """
        if not self._started or self._pub is None:
            return
        frame = ff.pack_eof_frame(timestamp_ns)
        self._pub.send_multipart([ff.EOF_TOPIC.encode("utf-8"), frame])
        _logger.info("[zmq] EOF frame published to %s (ts=%d)", ff.EOF_TOPIC, timestamp_ns)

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
