"""
datatools.subscriber.zmq_subscriber — ZMQ SUB 订阅端。

与 ZmqBackend (PUB) 配对，解析多帧消息：
  Frame 0: topic (UTF-8)
  Frame 1: [8B BE timestamp_ns] + [1B schema_ver] + [protobuf payload]
           （schema_ver=0x01 数据帧 / 0x00 EOF 控制帧，见 backend/frame_format.py）

回调签名 cb(topic, payload, timestamp_ns)；EOF 控制帧（topic "__eof"）
也会以 payload=b"" 分发，消费端应实现超时兜底（发布端可能异常退出）。

线上格式与 C++ datatools::MessageConsumer 完全一致。
"""

from __future__ import annotations

from datatools.lpp_log import get_logger
import threading
from typing import Callable, Dict, List, Optional

import zmq

from datatools.subscriber.base import SubBackend, SubConfig, SubscriptionHandle
from datatools.subscriber.ack_client import AckClient, make_ack_client
from datatools.backend import frame_format as ff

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
        # R5 背压消费端（见 subscriber/ack_client.py）
        self._ack: Optional[AckClient] = None

    @property
    def name(self) -> str:
        return "zmq"

    @property
    def ack_client(self) -> Optional[AckClient]:
        """R5 背压 ack 客户端（测试/监控用；未启用时为 None）。"""
        return self._ack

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

        # R5：connect ack 通道并发 hello ack（与发布端 AckBackpressure 配对）。
        # 必须在收到数据之前完成 —— 发布端可能已经在阻塞等首个 ack 解锁慢加入。
        self._ack = make_ack_client(self._config, data_connect_addr=connect_addr,
                                    owner="zmq-sub", ctx=self._ctx)
        if self._ack is not None:
            self._ack.start()

        self._poller = zmq.Poller()
        self._poller.register(self._sub, zmq.POLLIN)
        self._started = True
        _logger.info("[zmq-sub] ZMQ sub connected to %s", connect_addr)

    def stop(self) -> None:
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        if self._ack is not None:
            self._ack.stop()
            self._ack = None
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
        """给某个订阅句柄注册回调。

        payload 已去掉 8B ts + 1B schema 前缀；EOF 控制帧会以
        (topic="__eof", payload=b"", timestamp_ns=<最后一条消息 ts>) 分发。
        回调也接受可选第三参 timestamp_ns（向后兼容两参回调）。
        """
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
                parsed = ff.parse_frame(frame1)
                if parsed is None:
                    continue
                ts_ns, schema_ver, payload = parsed
                if schema_ver == ff.SCHEMA_VERSION_EOF or topic == ff.EOF_TOPIC:
                    # R4: EOF 控制帧 → 以约定 topic 分发，payload 为空
                    self._dispatch(ff.EOF_TOPIC, b"", ts_ns)
                    continue
                self._dispatch(topic, payload, ts_ns)

    def _dispatch(self, topic: str, payload: bytes, timestamp_ns: int = 0) -> None:
        with self._lock:
            if topic == ff.EOF_TOPIC:
                # EOF 是流级事件：分发给所有已注册回调（每个 cb 收到 ("__eof", b"", ts)）
                seen = set()
                cbs = []
                for cbs_list in self._callbacks.values():
                    for cb in cbs_list:
                        if id(cb) not in seen:
                            seen.add(id(cb))
                            cbs.append(cb)
            else:
                cbs = list(self._callbacks.get(topic, []))
                cbs += list(self._callbacks.get("*", []))
        for cb in cbs:
            try:
                # 新签名 cb(topic, payload, timestamp_ns)；旧两参回调
                # （cb(topic, payload)）调用时抛 TypeError → 降级重试。
                try:
                    cb(topic, payload, timestamp_ns)
                except TypeError:
                    cb(topic, payload)
            except Exception as e:
                _logger.warning("[zmq-sub] Callback error on %s: %s", topic, e)
        # R5：数据帧"处理完"（分发回调跑完）后回一条 ack。
        # EOF 控制帧不回 —— 发布端 publish_eof() 不经过 acquire()，
        # 多回一条会让在途计数多减 1。
        if topic != ff.EOF_TOPIC and self._ack is not None:
            self._ack.ack()

    def is_healthy(self) -> bool:
        return self._started and self._sub is not None
