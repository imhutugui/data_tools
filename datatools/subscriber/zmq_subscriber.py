"""
datatools.subscriber.zmq_subscriber — ZMQ SUB 订阅端。

与 ZmqBackend (PUB) 配对，解析多帧消息 [topic, 1B_schema + payload]。
后台线程轮询 recv，按 topic 分发给注册的回调。

线上格式与 C++ datatools::MessageConsumer 完全一致：
  Frame 0: topic (UTF-8)
  Frame 1: [1B schema_version] + [protobuf payload]
"""

from __future__ import annotations

from datatools.lpp_log import get_logger
import threading
from typing import Callable, Dict, List, Optional

import zmq

from datatools.subscriber.base import SubBackend, SubConfig, SubscriptionHandle

_logger = get_logger(__name__)


class ZmqSubBackend(SubBackend):
    """ZMQ SUB 订阅端。"""

    def __init__(self, config: SubConfig):
        self._config = config
        self._ctx: Optional[zmq.Context] = None
        self._sub: Optional[zmq.Socket] = None
        self._poller: Optional[zmq.Poller] = None
        self._handles: Dict[SubscriptionHandle, str] = {}
        self._callbacks: Dict[str, List[Callable[[str, bytes], None]]] = {}
        self._counter: int = 0
        self._started = False
        self._thread: Optional[threading.Thread] = None
        self._running = False
        self._lock = threading.Lock()

    @property
    def name(self) -> str:
        return "zmq"

    def start(self) -> None:
        if self._started:
            return
        self._ctx = zmq.Context()
        self._sub = self._ctx.socket(zmq.SUB)
        self._sub.set_hwm(self._config.zmq_hwm)

        if self._config.zmq_ipc:
            connect_addr = "ipc:///tmp/datatools_pub.ipc"
        else:
            connect_addr = self._config.zmq_connect_addr

        # 先 connect 再 subscribe（SUB 端需要显式订阅）
        self._sub.connect(connect_addr)
        # 默认订阅所有 topic（空字符串 = 通配）
        self._sub.setsockopt_string(zmq.SUBSCRIBE, "")

        self._poller = zmq.Poller()
        self._poller.register(self._sub, zmq.POLLIN)
        self._started = True
        _logger.info("[zmq-sub] ZMQ sub connected to %s", connect_addr)

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self._sub is not None:
            self._sub.close()
            self._sub = None
        # pyzmq Poller 无 close()，置空即可（_recv_loop 会随 _running=False 退出）
        self._poller = None
        if self._ctx is not None:
            self._ctx.term()
            self._ctx = None
        self._started = False
        _logger.info("[zmq-sub] ZMQ sub stopped")

    def subscribe(self, topic: str, schema_desc: str = "") -> SubscriptionHandle:
        if not self._started:
            raise RuntimeError("ZMQ sub not started")
        self._counter += 1
        h = SubscriptionHandle(self._counter)
        self._handles[h] = topic
        _logger.debug("[zmq-sub] Subscribed to %s → handle %d", topic, self._counter)
        return h

    def add_callback(self, handle: SubscriptionHandle, cb: Callable[[str, bytes], None]) -> None:
        """给某个订阅句柄注册回调。payload 已去掉 1B schema 前缀。"""
        topic = self._handles.get(handle, "")
        with self._lock:
            self._callbacks.setdefault(topic, []).append(cb)

    def start_thread(self) -> None:
        """启动后台接收线程，按 topic 分发消息。"""
        if self._running:
            return
        self._running = True
        self._thread = threading.Thread(target=self._recv_loop, daemon=True)
        self._thread.start()
        _logger.info("[zmq-sub] ZMQ sub recv thread started")

    def _recv_loop(self) -> None:
        """后台轮询 recv，解析多帧消息，分发回调。"""
        import time
        while self._running:
            try:
                events = dict(self._poller.poll(timeout=100))
            except Exception as e:
                _logger.debug("[zmq-sub] Poller error: %s", e)
                break
            if self._sub in events:
                try:
                    frames = self._sub.recv_multipart()
                except Exception:
                    break
                if len(frames) < 2:
                    continue
                topic = frames[0].decode("utf-8", errors="replace")
                frame1 = frames[1]
                if len(frame1) < 1:
                    continue
                payload = frame1[1:]  # 去掉 1B schema_version
                self._dispatch(topic, payload)

    def _dispatch(self, topic: str, payload: bytes) -> None:
        with self._lock:
            cbs = list(self._callbacks.get(topic, []))
        for cb in cbs:
            try:
                cb(topic, payload)
            except Exception as e:
                _logger.warning("[zmq-sub] Callback error on %s: %s", topic, e)

    def is_healthy(self) -> bool:
        return self._started and self._sub is not None
