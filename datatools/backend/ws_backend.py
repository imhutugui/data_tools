"""
datatools.backend.ws_backend — Foxglove WebSocket 发布端。

用于 Foxglove Studio 可视化和远程监控。
支持两种模式：
  - foxglove: 使用 foxglove-websocket 包 (需要安装)
  - raw:      使用 websockets 包直接实现 Foxglove 协议 v1
"""

from __future__ import annotations

import asyncio
import base64
import json
from datatools.lpp_log import get_logger
import struct
from typing import Any, Dict, Optional

from datatools.backend.base import Backend, BackendConfig, ChannelId
from datatools.backend import frame_format as ff

_logger = get_logger(__name__)


class WsBackend(Backend):
    """
    Foxglove WebSocket 发布端。

    自动检测可用的 WebSocket 库：
    1. foxglove-websocket (优先)
    2. websockets (纯 Python 回退)
    """

    def __init__(self, config: BackendConfig):
        self._config = config
        self._mode: str = "foxglove"
        self._server = None

        # foxglove-websocket 模式
        self._foxglove_channel_ids: Dict[ChannelId, int] = {}
        self._fgl_loop: Optional[asyncio.AbstractEventLoop] = None

        # 纯 websockets 模式
        self._ws_server = None
        self._ws_channels: Dict[ChannelId, Dict] = {}
        self._ws_clients: set = set()
        self._ws_connections: Dict[int, Any] = {}   # client_id -> websocket
        self._ws_lock = asyncio.Lock()
        self._ws_loop: Optional[asyncio.AbstractEventLoop] = None
        self._ws_loop_alive: bool = False            # 后台线程 loop 存活标志

        self._counter: int = 0
        self._started: bool = False

    @property
    def name(self) -> str:
        return "ws"

    @property
    def bind_address(self) -> str:
        """D-2: 实际监听的 ws 地址；未启动为空。"""
        if not self._started:
            return ""
        return f"ws://{self._config.ws_host}:{self._config.ws_port}"

    # ------------------------------------------------------------------
    # 生命周期
    # ------------------------------------------------------------------

    def start(self) -> None:
        """启动 WebSocket 服务器。"""
        if self._started:
            return

        # 尝试 foxglove-websocket
        try:
            from foxglove_websocket.server import FoxgloveServer  # noqa: F401
        except ImportError:
            # 回退到纯 websockets 实现
            self._mode = "raw"
            self._start_raw_ws()
            return

        self._mode = "foxglove"
        import threading
        t = threading.Thread(target=self._run_foxglove_loop, daemon=True)
        t.start()

        # 等待后台 loop 内 server 就绪
        import time
        for _ in range(50):
            if self._server is not None and self._fgl_loop is not None:
                break
            time.sleep(0.1)
        if self._server is None:
            raise RuntimeError("foxglove-websocket server failed to start")

        self._started = True
        _logger.info("[ws] WS backend started (foxglove-websocket) on %s:%d",
                     self._config.ws_host, self._config.ws_port)

    def _run_foxglove_loop(self) -> None:
        """在后台线程运行 foxglove-websocket 的事件循环。"""
        from foxglove_websocket.server import FoxgloveServer
        loop = asyncio.new_event_loop()
        asyncio.set_event_loop(loop)
        self._fgl_loop = loop
        try:

            async def _bootstrap():
                self._server = FoxgloveServer(
                    self._config.ws_host,
                    self._config.ws_port,
                    "datatools",
                    supported_encodings=["protobuf", "json"],
                )
                self._server.start()

            loop.run_until_complete(_bootstrap())

            async def _keepalive():
                try:
                    while True:
                        await asyncio.sleep(0.5)
                except asyncio.CancelledError:
                    pass

            keepalive = loop.create_task(_keepalive())
            loop.run_forever()
            keepalive.cancel()
            loop.close()
        except Exception as e:
            _logger.warning("[ws] WS foxglove loop error: %s", e)
        finally:
            self._fgl_loop = None

    def _fgl_call(self, coro, timeout: float = 10.0):
        """把协程调度到 foxglove 后台 loop，阻塞等待结果。"""
        if self._fgl_loop is None:
            raise RuntimeError("foxglove loop not running")
        fut = asyncio.run_coroutine_threadsafe(coro, self._fgl_loop)
        return fut.result(timeout=timeout)

    def _fgl_submit(self, coro):
        """把协程调度到 foxglove 后台 loop，不阻塞（fire-and-forget）。"""
        if self._fgl_loop is None:
            _logger.warning("[ws] foxglove loop not running; msg dropped")
            return
        try:
            fut = asyncio.run_coroutine_threadsafe(coro, self._fgl_loop)
            fut.add_done_callback(_swallow_future_exception)
        except RuntimeError:
            pass

    def _start_raw_ws(self) -> None:
        """启动纯 websockets WebSocket 服务器（Foxglove 协议 v1）。"""
        try:
            import websockets
        except ImportError:
            raise RuntimeError(
                "No WebSocket library available. Install with: "
                "pip install foxglove-websocket  (preferred) "
                "or pip install websockets"
            )

        # 在后台线程中运行 asyncio 事件循环
        import threading
        t = threading.Thread(target=self._run_ws_loop, daemon=True)
        t.start()

        # 等待服务器就绪（同时等待 _ws_loop 由后台线程设置）
        import time
        for _ in range(50):
            if self._ws_server is not None and self._ws_loop is not None:
                break
            time.sleep(0.1)

        self._started = True
        _logger.info("[ws] WS backend started (raw websockets) on %s:%d",
                     self._config.ws_host, self._config.ws_port)

    def _run_ws_loop(self) -> None:
        """运行纯 websockets 的 asyncio 事件循环。"""
        import websockets
        try:
            loop = asyncio.new_event_loop()
            asyncio.set_event_loop(loop)
            self._ws_loop = loop   # 关键：让 publish() 的 call_soon_threadsafe 指向实际运行中的 loop

            async def _start():
                self._ws_server = await websockets.serve(
                    self._ws_handler,
                    self._config.ws_host,
                    self._config.ws_port,
                )

            loop.run_until_complete(_start())

            # 运行期保持 loop 存活：run_forever 会处理 call_soon_threadsafe 调度的
            # _broadcast_message 等回调；keepalive 避免无任务时 loop 提前退出。
            self._ws_loop_alive = True

            async def _keepalive():
                try:
                    while self._ws_loop_alive:
                        await asyncio.sleep(0.5)
                except asyncio.CancelledError:
                    pass

            keepalive_task = loop.create_task(_keepalive())
            loop.run_forever()
            # loop 停止后取消 keepalive
            keepalive_task.cancel()
            loop.close()
        except Exception as e:
            _logger.warning("[ws] WS raw loop error: %s", e)

    async def _ws_handler(self, websocket, path=None) -> None:
        """Foxglove 协议 v1 处理器。"""
        client_id = id(websocket)
        self._ws_clients.add(client_id)
        self._ws_connections[client_id] = websocket
        _logger.debug("[ws] WS client connected: %s (%d clients)",
                      websocket.remote_address, len(self._ws_clients))
        try:
            # 发送 serverInfo
            await websocket.send(json.dumps({
                "type": "serverInfo",
                "name": "datatools",
                "time": _now_ns(),
            }))
            # 发送所有已注册的 channel（advertise）
            for ch_id, ch_info in self._ws_channels.items():
                await websocket.send(json.dumps({
                    "op": "advertise",
                    "id": str(ch_id),
                    "channel": ch_info,
                }))
            # 阻塞在此等待客户端断开 — 保持连接活跃。
            # websockets v17: handler 返回即关闭连接，
            # 所以必须 await 接收循环直到连接关闭。
            # broadcast 通过 run_coroutine_threadsafe 调度到同一 loop，
            # 不会因 handler 阻塞而饿死。
            async for _raw in websocket:
                try:
                    msg = json.loads(_raw)
                    await self._handle_ws_message(msg)
                except Exception:
                    pass
        except Exception:
            pass
        finally:
            self._ws_clients.discard(client_id)
            self._ws_connections.pop(client_id, None)
            _logger.debug("[ws] WS client disconnected: %s (%d clients)",
                          websocket.remote_address, len(self._ws_clients))

    async def _handle_ws_message(self, msg: dict) -> None:
        """处理 Foxglove 客户端消息。"""
        op = msg.get("op")
        if op == "subscribe":
            for ch_ref in msg.get("channels", []):
                try:
                    channel_id = int(ch_ref)
                except (ValueError, TypeError):
                    continue
                ch = self._ws_channels.get(channel_id)
                if ch:
                    _logger.debug("[ws] Client subscribed to channel %d (%s)", channel_id, ch.get("topic"))
        elif op == "unsubscribe":
            pass
        elif op == "time":
            pass

    def stop(self) -> None:
        if self._mode == "foxglove" and self._server is not None:
            try:
                async def _close():
                    try:
                        self._server.close()
                        await self._server.wait_closed()
                    except Exception:
                        pass
                self._fgl_call(_close(), timeout=3.0)
            except Exception:
                pass
            if self._fgl_loop is not None:
                try:
                    self._fgl_loop.call_soon_threadsafe(self._fgl_loop.stop)
                except Exception:
                    pass
            self._server = None
        elif self._mode == "raw" and self._ws_server:
            try:
                if self._ws_loop and self._ws_loop.is_running():
                    self._ws_server.close()
                    self._ws_loop.call_soon_threadsafe(self._ws_loop.stop)
            except Exception:
                pass
            self._ws_server = None
        self._started = False
        _logger.info("[ws] WS backend stopped")

    # ------------------------------------------------------------------
    # advertise / publish
    # ------------------------------------------------------------------

    def advertise(self, topic: str, schema_desc: str = "") -> ChannelId:
        if not self._started:
            raise RuntimeError("WS backend not started")

        self._counter += 1
        ch_id = ChannelId(self._counter)

        if self._mode == "foxglove":
            from foxglove_websocket.types import ChannelWithoutId
            ch = ChannelWithoutId(
                topic=topic,
                encoding="protobuf",
                schema=schema_desc or None,
            )
            fid = self._fgl_call(self._server.add_channel(ch))
            self._foxglove_channel_ids[ch_id] = fid
        else:
            # 纯 websockets 模式：存储 channel 元信息
            info = {
                "topic": topic,
                "encoding": "protobuf",
                "schema": schema_desc or None,
                "schemaEncoding": "protobuf",
                "schemaName": _extract_schema_name(schema_desc),
            }
            self._ws_channels[ch_id] = info
            # 广播 advertise 给所有已连接客户端
            # run_coroutine_threadsafe 把协程调度到后台 loop，避免 coroutine never awaited
            if self._ws_loop is not None:
                try:
                    fut = asyncio.run_coroutine_threadsafe(
                        self._broadcast_advertise(ch_id, info), self._ws_loop
                    )
                    # 不阻塞等待，但保留引用防止 GC 回收
                    fut.add_done_callback(_swallow_future_exception)
                except RuntimeError:
                    pass

        _logger.debug("[ws] Advertised WS topic '%s' → channel %d", topic, ch_id)
        return ch_id

    async def _broadcast_advertise(self, ch_id: ChannelId, info: dict) -> None:
        """向所有已连接客户端广播新 channel。"""
        payload = json.dumps({
            "op": "advertise",
            "id": str(ch_id),
            "channel": info,
        })
        for cid in list(self._ws_clients):
            conn = self._ws_connections.get(cid)
            if conn is None:
                continue
            try:
                await conn.send(payload)
            except Exception:
                pass

    def publish(self, channel_id: ChannelId, payload: bytes, timestamp_ns: int) -> None:
        if not self._started:
            return

        if self._mode == "foxglove":
            fid = self._foxglove_channel_ids.get(channel_id)
            if fid is None:
                _logger.warning("[ws] Publish to unknown foxglove channel %d", channel_id)
                return
            # send_message 是协程，必须调度到 foxglove 后台 loop 才真正发出去。
            # 同一个 loop 的回调队列严格 FIFO，stop() 的 close 排在最后，
            # 因此 fire-and-forget 不会丢最后几帧。
            self._fgl_submit(self._server.send_message(fid, timestamp_ns, payload))
        else:
            # 纯 websockets 模式：向所有客户端广播
            # run_coroutine_threadsafe 把协程调度到后台 loop，避免 coroutine never awaited
            if self._ws_loop is not None:
                try:
                    fut = asyncio.run_coroutine_threadsafe(
                        self._broadcast_message(channel_id, timestamp_ns, payload),
                        self._ws_loop,
                    )
                    # 不阻塞等待，但保留引用防止 GC 回收
                    fut.add_done_callback(_swallow_future_exception)
                except RuntimeError:
                    # loop 已关闭，忽略
                    pass

    async def _broadcast_message(self, ch_id: ChannelId, ts_ns: int, payload: bytes) -> None:
        """向所有已连接客户端广播二进制消息。"""
        # WS 帧格式（R3 遗留，**仅 WS raw**；eCAL/ZMQ 已是载荷级裸 proto）:
        # [8B BE ts_ns] + [1B schema_ver] + [payload]
        binary_payload = ff.pack_frame(payload, ts_ns)
        frame = json.dumps({
            "op": "binary",
            "channel": str(ch_id),
        }).encode()
        # 先发 JSON 头，再发二进制（对每个已连接客户端直接 send）
        for cid in list(self._ws_clients):
            conn = self._ws_connections.get(cid)
            if conn is None:
                continue
            try:
                await conn.send(frame)
                await conn.send(binary_payload)
            except Exception:
                pass

    def publish_eof(self, timestamp_ns: int) -> None:
        """R4: 数据源读完后发流结束控制帧（raw 模式 binary 帧，schema_ver=0x00）。

        ⚠️ 消费端必须同时实现超时兜底——发布端可能异常退出而永远不发 EOF。
        """
        if not self._started:
            return
        if self._mode == "foxglove":
            _logger.warning("[ws] publish_eof not supported in foxglove mode (no raw binary channel)")
            return
        if self._ws_loop is not None:
            try:
                fut = asyncio.run_coroutine_threadsafe(
                    self._broadcast_eof(timestamp_ns), self._ws_loop,
                )
                fut.add_done_callback(_swallow_future_exception)
            except RuntimeError:
                pass

    async def _broadcast_eof(self, ts_ns: int) -> None:
        """向所有客户端广播 EOF 控制帧（与 _broadcast_message 同通道封装）。"""
        frame = json.dumps({"op": "binary", "channel": str(ff.EOF_TOPIC)}).encode()
        binary_payload = ff.pack_eof_frame(ts_ns)
        for cid in list(self._ws_clients):
            conn = self._ws_connections.get(cid)
            if conn is None:
                continue
            try:
                await conn.send(frame)
                await conn.send(binary_payload)
            except Exception:
                pass

    def is_healthy(self) -> bool:
        return self._started


def _now_ns() -> int:
    import time
    return int(time.time() * 1e9)


def _swallow_future_exception(fut) -> None:
    """消费 fire-and-forget future 的异常，避免 'exception was never retrieved' 噪音。

    发送失败在这里只是告警：发布端不该因为单个客户端断开而抛异常。
    """
    exc = fut.exception()
    if exc is not None:
        _logger.warning("[ws] WS async send failed: %s", exc)


def _extract_schema_name(schema_desc: str) -> str:
    """
    从 base64 编码的 FileDescriptorSet 里取出本体 message 全名。

    以前这里写死 ``return ""``——那时传进来的压根不是 FDS（是 schema_name 字符串），
    没法解。现在 advertise 传的是真 FDS（见 ``Context._schema_desc_for``），
    可以拿出形如 ``sensor_msgs.msg.pb.Imu`` 的全名给纯 WS 模式用。
    """
    if not schema_desc:
        return ""
    try:
        from google.protobuf import descriptor_pb2

        fds = descriptor_pb2.FileDescriptorSet()
        fds.ParseFromString(base64.b64decode(schema_desc))
        if not fds.file:
            return ""
        # 拓扑序里本体排在最后
        f = fds.file[-1]
        if not f.message_type:
            return ""
        return f"{f.package}.{f.message_type[0].name}"
    except Exception:                                # noqa: BLE001
        return ""
