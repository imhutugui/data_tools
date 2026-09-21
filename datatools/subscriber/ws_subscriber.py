"""
datatools.subscriber.ws_subscriber — Foxglove WebSocket 订阅端。

与 WsBackend (publish) 对称：作为 WebSocket 客户端连接 Foxglove WS 服务器，
按 Foxglove 协议 v1 完成 serverInfo → subscribe → 接收 binary 的完整握手，
解析 binary frame [8B_ts + payload]，按 channel/topic 分发给注册的回调。

两种 wire 格式支持：
  1. 标准 Foxglove WS（WsBackend 或 Foxglove Studio 作为 server）：
     - 客户端收 JSON: {"op":"serverInfo",...} / {"op":"advertise","channel":{...}}
     - 客户端发 JSON: {"op":"subscribe","channels":[...]}
     - 服务端发 binary frame: [8B_ts_ns(big-endian, signed)] + [payload]
       （前导的 JSON header {"op":"binary","channel":"id"} 与 binary 帧配对）
  2. 简单 1B-type 前缀流（run_slam_test_v2.py 的简易 WS server）：
     每帧 = [1B msg_type] + [protobuf payload]，无 Foxglove 握手。
     通过 config.ws_raw_prefix=True 启用。

macOS 可用（websockets 库），与 eCAL 不同。
"""

from __future__ import annotations

import asyncio
import json
import logging
import struct
import threading
from typing import Any, Callable, Dict, List, Optional

from datatools.subscriber.base import SubBackend, SubConfig, SubscriptionHandle

_logger = logging.getLogger(__name__)


class WsSubBackend(SubBackend):
    """Foxglove WebSocket 订阅端（客户端）。"""

    def __init__(self, config: SubConfig):
        self._config = config
        self._handles: Dict[SubscriptionHandle, str] = {}
        self._topic_by_channel: Dict[str, str] = {}   # channel id(str) -> topic
        self._callbacks: Dict[str, List[Callable[[str, bytes], None]]] = {}
        self._counter: int = 0
        self._started = False
        self._running = False
        self._lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None

        # asyncio 侧
        self._ws: Any = None
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._ready_event = threading.Event()

        # 1B-type 前缀模式
        self._raw_prefix: bool = getattr(config, "ws_raw_prefix", False)
        # 用于 raw 模式下把 msg_type byte 关联到 topic
        self._type_to_topic: Dict[int, str] = {}

    @property
    def name(self) -> str:
        return "ws"

    # ------------------------------------------------------------------
    # 生命周期
    # ------------------------------------------------------------------

    def start(self) -> None:
        if self._started:
            return
        try:
            import websockets  # noqa: F401
        except ImportError:
            raise RuntimeError(
                "websockets not installed. Install with: pip install websockets"
            )

        # 在后台线程中运行 asyncio 事件循环，建立 WebSocket 连接
        # 先置 running=True，确保连接建立后 recv 循环的 `if not self._running` 检查通过，
        # 否则帧到达时 _running 仍为 False，循环会立即 break 导致收不到任何数据。
        self._running = True
        self._thread = threading.Thread(target=self._run_ws_loop, daemon=True)
        self._thread.start()

        # 等待连接建立
        if not self._ready_event.wait(timeout=10.0):
            raise RuntimeError(
                f"WS connection to {self._config.ws_url} not established within 10s"
            )
        self._started = True
        _logger.info("WS sub connected to %s", self._config.ws_url)

    def stop(self) -> None:
        self._running = False
        if self._loop is not None:
            try:
                # 安全关闭 WebSocket（close 是 coroutine）
                fut = asyncio.run_coroutine_threadsafe(self._close_ws_coro(), self._loop)
                fut.result(timeout=3.0)
            except Exception:
                pass
            try:
                # 停止事件循环（_run_ws_loop 的 run_forever() 会因此返回）
                self._loop.call_soon_threadsafe(self._loop.stop)
            except Exception:
                pass
        if self._thread is not None:
            self._thread.join(timeout=3.0)
            self._thread = None
        self._started = False
        _logger.info("WS sub stopped")

    def _close_ws_coro(self) -> None:
        async def _do_close():
            if self._ws is not None:
                try:
                    await self._ws.close()
                except Exception:
                    pass
                self._ws = None
        return _do_close()

    def _run_ws_loop(self) -> None:
        """后台线程：运行 asyncio 事件循环，维持 WebSocket 连接。

        设计：
          - 先 run_until_complete 完成连接建立 + 初始握手
          - 然后 run_forever() 持续运行，接收循环作为后台任务
          - stop() 通过 loop.call_soon_threadsafe(loop.stop) 终止线程
        """
        self._loop = asyncio.new_event_loop()
        asyncio.set_event_loop(self._loop)

        # 保存 recv 任务，供 stop() 时取消
        self._recv_task: Optional[asyncio.Task] = None

        async def _connect_and_recv():
            """建立连接并进入接收循环。"""
            import websockets as ws_lib
            self._ws = await ws_lib.connect(self._config.ws_url)
            _logger.debug("WS connected to %s", self._config.ws_url)
            self._ready_event.set()

            if not self._raw_prefix:
                await self._send_initial_subscribe()

            # 接收循环
            async for raw in self._ws:
                if not self._running:
                    break
                await self._on_ws_message(raw)
            self._ws = None
            _logger.debug("WS recv loop ended (connection closed or stop requested)")

        try:
            # Phase 1: 建立连接 + 初始握手（run_until_complete 在此阻塞直到 ready）
            # 这里不用 run_until_complete，而是创建任务并等待 _ready_event
            self._recv_task = self._loop.create_task(_connect_and_recv())

            # Phase 2: 持续运行事件循环（stop() 通过 loop.stop() 终止）
            self._loop.run_forever()
        except asyncio.CancelledError:
            pass
        except Exception as e:
            _logger.warning("WS loop error: %s", e)
        finally:
            # 取消接收任务（若仍在运行）
            if self._recv_task is not None and not self._recv_task.done():
                self._recv_task.cancel()
                try:
                    self._loop.run_until_complete(
                        self._recv_task
                    )
                except Exception:
                    pass
            if not self._ready_event.is_set():
                self._ready_event.set()
            self._loop.close()

    async def _send_initial_subscribe(self) -> None:
        """Foxglove 协议：向 server 发送 subscribe 请求。"""
        if not self._handles:
            return
        ch_list = list(self._topic_by_channel.keys())
        if not ch_list:
            # 若还没有 advertise 过来的 channel，发一个空 subscribe 触发 server
            # 在收到 advertise 后补发
            return
        await self._ws.send(json.dumps({
            "op": "subscribe",
            "channels": ch_list,
        }))
        _logger.debug("Sent subscribe for channels %s", ch_list)

    async def _on_ws_message(self, raw: Any) -> None:
        """处理单条 WS 消息（JSON 或 binary）。"""
        if isinstance(raw, (bytes, bytearray)):
            self._on_binary(bytes(raw))
        else:
            # JSON 文本帧
            try:
                msg = json.loads(raw)
            except Exception:
                return
            op = msg.get("op", "")
            if op == "advertise":
                ch = msg.get("channel", {})
                ch_id = str(msg.get("id", ""))
                topic = ch.get("topic", "")
                if ch_id and topic:
                    self._topic_by_channel[ch_id] = topic
                    _logger.debug("Advertised channel %s → %s", ch_id, topic)
                    # 收到 advertise 后补发 subscribe
                    if self._handles and not self._raw_prefix:
                        ch_list = list(self._topic_by_channel.keys())
                        try:
                            await self._ws.send(json.dumps({
                                "op": "subscribe",
                                "channels": ch_list,
                            }))
                        except Exception:
                            pass
            elif op == "serverInfo":
                _logger.debug("Received serverInfo: %s", msg.get("name", ""))

    def _on_binary(self, data: bytes) -> None:
        """解析 binary frame 并分发（同步，运行在 recv 协程线程中）。"""
        if self._raw_prefix:
            # 1B-type 前缀模式：每帧 [1B msg_type] + [payload]
            if len(data) < 2:
                return
            type_byte = data[0]
            payload = data[1:]
            topic = self._type_to_topic.get(type_byte, f"raw:{type_byte}")
            self._dispatch(topic, payload)
        else:
            # 标准 Foxglove WS：[8B_ts_ns(signed big-endian)] + [payload]
            if len(data) < 9:
                return
            # 兼容说明：Python WsBackend 把 {"op":"binary"} JSON 头经
            # json.dumps().encode() 以二进制帧发出。protobuf 载荷首字节
            # 不可能是 '{'，遇 JSON 头直接跳过（数据在下一个二进制帧）。
            if data[:1] == b"{":
                try:
                    msg = json.loads(data.decode("utf-8"))
                except Exception:
                    return
                if isinstance(msg, dict) and msg.get("op") == "binary":
                    return
            ts_ns = struct.unpack(">q", data[:8])[0]
            payload = data[8:]
            # 优先用 advertise 建立的 channel→topic 映射；
            # 若映射为空（advertise 晚于 subscribe 或未收到），
            # 回退到已注册订阅的 topic，再回退到已注册回调的 topic。
            targets = list(self._topic_by_channel.values())
            if not targets:
                targets = [t for t in self._handles.values() if t]
            if not targets:
                # 兜底：向所有已注册回调的 topic 分发
                with self._lock:
                    targets = list(self._callbacks.keys())
            for topic in targets:
                self._dispatch(topic, payload)

    # ------------------------------------------------------------------
    # SubBackend 接口
    # ------------------------------------------------------------------

    def subscribe(self, topic: str, schema_desc: str = "") -> SubscriptionHandle:
        if not self._started:
            raise RuntimeError("WS sub not started")
        self._counter += 1
        h = SubscriptionHandle(self._counter)
        # 在 Foxglove 模式下，channel id 在 server advertise 后才分配；
        # 这里先用 topic 占位，_topic_by_channel 会在 receive advertise 后填充。
        self._handles[h] = topic
        _logger.debug("Subscribed to WS topic %s → handle %d", topic, self._counter)
        return h

    def add_callback(self, handle: SubscriptionHandle, cb: Callable[[str, bytes], None]) -> None:
        topic = self._handles.get(handle, "")
        with self._lock:
            self._callbacks.setdefault(topic, []).append(cb)

    def set_type_mapping(self, msg_type: int, topic: str) -> None:
        """raw 模式下把 msg_type byte 映射到 topic。"""
        self._type_to_topic[msg_type] = topic

    def start_thread(self) -> None:
        """WS 连接已在 start() 时建立，后台接收循环已运行；此方法为接口对齐。"""
        _logger.debug("WS sub recv already running (established in start())")

    def _dispatch(self, topic: str, payload: bytes) -> None:
        with self._lock:
            cbs = list(self._callbacks.get(topic, []))
        for cb in cbs:
            try:
                cb(topic, payload)
            except Exception as e:
                _logger.warning("WS callback error on %s: %s", topic, e)

    def is_healthy(self) -> bool:
        return self._started and self._ws is not None
