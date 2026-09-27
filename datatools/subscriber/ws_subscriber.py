"""
datatools.subscriber.ws_subscriber — Foxglove WebSocket 订阅端。

与 WsBackend (publish) 对称：作为 WebSocket 客户端连接 Foxglove WS 服务器，
按 Foxglove 协议 v1 完成 serverInfo → subscribe → 接收 binary 的完整握手，
解析 binary frame [8B_ts + payload]，按 channel/topic 分发给注册的回调。

两种 wire 格式支持：
  1. 标准 Foxglove WS（WsBackend 或 Foxglove Studio 作为 server）：
     - 客户端收 JSON: {"op":"serverInfo",...} / {"op":"advertise","channel":{...}}
     - 客户端发 JSON: {"op":"subscribe","channels":[...]}
     - 服务端发 binary frame（R3 统一帧格式）:
       [8B_ts_ns(big-endian, signed)] + [1B schema_ver] + [payload]
       （前导的 JSON header {"op":"binary","channel":"id"} 与 binary 帧配对；
        schema_ver=0x00 为 EOF 控制帧，以 ("__eof", b"", ts) 分发）
  2. 简单 1B-type 前缀流（run_slam_test_v2.py 的简易 WS server）：
     每帧 = [1B msg_type] + [protobuf payload]，无 Foxglove 握手。
     通过 config.ws_raw_prefix=True 启用。

macOS 可用（websockets 库），与 eCAL 不同。
"""

from __future__ import annotations

import asyncio
import json
from datatools.lpp_log import get_logger
import struct
import threading
from typing import Any, Callable, Dict, List, Optional
from urllib.parse import urlparse

from datatools.subscriber.base import SubBackend, SubConfig, SubscriptionHandle
from datatools.backend import frame_format as ff

_logger = get_logger(__name__)


def _is_loopback_host(host: str) -> bool:
    """hostname 是否是环回地址（localhost / 127.x.x.x / ::1）。"""
    h = (host or "").strip().lower().strip("[]")
    return h in ("localhost", "::1", "0:0:0:0:0:0:0:1", "") or h.startswith("127.")


async def _ws_connect(ws_lib, url: str, **kwargs):
    """建立 WS 连接；**环回地址不走系统代理**。

    为什么需要这层包装：websockets ≥14 的 `connect()` 默认 `proxy=True`
    （trust environment），在 macOS 上会去读**系统代理配置**
    （`urllib.request.getproxies()` 内部走 SystemConfiguration）。于是连
    `ws://localhost:8765` 也会被送去 SOCKS 代理，代理用不了时报的错是

        ImportError: connecting through a SOCKS proxy requires python-socks

    这条信息与"连不上本机服务"毫无关联，能让人查半天。而且 websockets 只取
    代理地址、**不读系统的 ExceptionsList**，所以即便系统设置里把 localhost
    配成了例外也不管用 —— 只能自己判断。

    语义有点反直觉，别写错：`proxy=None` = 直连，`proxy=True`（默认）= 读环境，
    `proxy=False` 是非法值（抛 InvalidProxy）。
    """
    if _is_loopback_host(urlparse(url).hostname or ""):
        try:
            import inspect

            if "proxy" in inspect.signature(ws_lib.connect).parameters:
                kwargs["proxy"] = None  # 老版本 websockets 没有这个参数，跳过
        except (TypeError, ValueError):  # 拿不到签名就按老版本处理
            pass
    return await ws_lib.connect(url, **kwargs)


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

        # 服务端是不是真正的 foxglove-websocket（由 serverInfo 自动判定）。
        # 真正的 foxglove-websocket 与本项目 raw 回退实现（ws_backend.py 的
        # _start_raw_ws）协议细节不同：
        #   subscribe   foxglove: {"subscriptions":[{"id":N,"channelId":N}]}
        #               raw     : {"channels":[N]}
        #   advertise   foxglove: {"channels":[{...},{...}]}   (数组)
        #               raw     : {"id":N,"channel":{...}}     (单条)
        #   binary      foxglove: <B IQ> = 1B opcode + 4B subId + 8B ts (小端)
        #               raw     : 8B ts (大端) + payload，前面还有个 JSON 头帧
        # 两者必须分开解析，否则握手建不起来，一帧都收不到。
        self._foxglove_server: bool = False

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
        _logger.info("[ws-sub] WS sub connected to %s", self._config.ws_url)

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
        _logger.info("[ws-sub] WS sub stopped")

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
            self._ws = await _ws_connect(ws_lib, self._config.ws_url)
            _logger.debug("[ws-sub] WS connected to %s", self._config.ws_url)
            self._ready_event.set()

            if not self._raw_prefix:
                await self._send_initial_subscribe()

            # 接收循环
            async for raw in self._ws:
                if not self._running:
                    break
                await self._on_ws_message(raw)
            self._ws = None
            _logger.debug("[ws-sub] WS recv loop ended (connection closed or stop requested)")

        try:
            # Phase 1: 建立连接 + 初始握手（run_until_complete 在此阻塞直到 ready）
            # 这里不用 run_until_complete，而是创建任务并等待 _ready_event
            self._recv_task = self._loop.create_task(_connect_and_recv())

            # Phase 2: 持续运行事件循环（stop() 通过 loop.stop() 终止）
            self._loop.run_forever()
        except asyncio.CancelledError:
            pass
        except Exception as e:
            _logger.warning("[ws-sub] WS loop error: %s", e)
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

    def _subscribe_payload(self) -> Optional[dict]:
        """按服务端种类生成 subscribe 消息体；没有已 advertise 的 channel 时返回 None。

        channel id 必须是 int：foxglove 服务端用它在 _channels dict 里查表，
        传字符串会命中 "Channel X is not available" 而静默不订阅。
        这里让 subscription id 与 channel id 同值，便于二进制帧直接反查 topic。
        """
        if not self._handles:
            return None
        ch_ids = []
        for cid in self._topic_by_channel:
            try:
                ch_ids.append(int(cid))
            except (TypeError, ValueError):
                continue
        if not ch_ids:
            # 若还没有 advertise 过来的 channel，暂不发；收到 advertise 后补发
            return None
        if self._foxglove_server:
            return {
                "op": "subscribe",
                "subscriptions": [{"id": c, "channelId": c} for c in ch_ids],
            }
        return {"op": "subscribe", "channels": ch_ids}

    async def _send_initial_subscribe(self) -> None:
        """Foxglove 协议：向 server 发送 subscribe 请求。"""
        payload = self._subscribe_payload()
        if payload is None:
            return
        await self._ws.send(json.dumps(payload))
        _logger.debug("[ws-sub] Sent subscribe: %s", payload)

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
            op = msg.get("op", "") or msg.get("type", "")
            if op == "serverInfo":
                # 真正的 foxglove-websocket 会带 supportedEncodings；
                # 本项目 raw 回退实现只发 {"type":"serverInfo","name","time"}。
                self._foxglove_server = "supportedEncodings" in msg
                _logger.debug("[ws-sub] Received serverInfo: %s (foxglove=%s)",
                              msg.get("name", ""), self._foxglove_server)
            elif op == "advertise":
                # foxglove: {"channels":[{id,topic,...},...]}；raw: {"id","channel":{...}}
                channels = msg.get("channels")
                if not channels:
                    one = msg.get("channel")
                    if one:
                        channels = [dict(one, id=msg.get("id"))]
                for ch in channels or []:
                    cid = ch.get("id")
                    topic = ch.get("topic", "")
                    if cid is None or not topic:
                        continue
                    self._topic_by_channel[str(cid)] = topic
                    _logger.debug("[ws-sub] Advertised channel %s → %s", cid, topic)
                # 收到 advertise 后补发 subscribe
                if self._handles and not self._raw_prefix:
                    payload = self._subscribe_payload()
                    if payload is not None:
                        try:
                            await self._ws.send(json.dumps(payload))
                            _logger.debug("[ws-sub] Re-sent subscribe: %s", payload)
                        except Exception:
                            pass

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
        elif self._foxglove_server:
            # 真正的 foxglove-websocket：
            #   [1B opcode][4B subscriptionId][8B timestamp]（全部小端）+ payload
            #   opcode 1 = MESSAGE_DATA，2 = TIME（无 payload，直接丢）
            if len(data) < 13:
                return
            opcode = data[0]
            if opcode != 1:  # MESSAGE_DATA 之外的帧（TIME 等）不投递
                return
            sub_id, ts_ns = struct.unpack_from("<IQ", data, 1)
            payload = data[13:]
            # subscribe 时让 subscription id 与 channel id 同值，可直接反查
            targets = [self._topic_by_channel[str(sub_id)]] \
                if str(sub_id) in self._topic_by_channel else []
            for topic in targets:
                self._dispatch(topic, payload)
            return
        else:
            # raw 回退实现（R3 统一帧格式）：
            #   [8B_ts_ns(signed big-endian)] + [1B schema_ver] + [payload]
            if len(data) < ff.HEADER_SIZE:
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
                    # channel 字段是 EOF topic 时，载荷是 EOF 控制帧
                    if msg.get("channel") == ff.EOF_TOPIC:
                        parsed = ff.parse_frame(data)
                        if parsed is not None:
                            ts_ns, _ver, _p = parsed
                            self._dispatch(ff.EOF_TOPIC, b"", ts_ns)
                    return
            ts_ns, schema_ver, payload = ff.parse_frame(data)
            if schema_ver == ff.SCHEMA_VERSION_EOF:
                self._dispatch(ff.EOF_TOPIC, b"", ts_ns)
            else:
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
                    self._dispatch(topic, payload, ts_ns)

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
        # 服务端可能早已 advertise 完毕（单 channel 短生命周期场景常见），
        # 此时"收 advertise 后补订"的路径已错过 —— 必须在此补发一次 subscribe，
        # 否则订阅永久丢失（对齐 C++ ws_subscriber.cpp 的主动补订行为）。
        if not self._raw_prefix:
            self._schedule_resend_subscribe()
        _logger.debug("[ws-sub] Subscribed to WS topic %s → handle %d", topic, self._counter)
        return h

    def _schedule_resend_subscribe(self) -> None:
        """线程安全地调度一次 subscribe 补发（无已 advertise channel 时不发）。"""
        if self._loop is None or self._ws is None:
            return
        try:
            fut = asyncio.run_coroutine_threadsafe(self._resend_subscribe(), self._loop)
            fut.add_done_callback(lambda f: f.exception())
        except RuntimeError:
            pass

    async def _resend_subscribe(self) -> None:
        payload = self._subscribe_payload()
        if payload is None or self._ws is None:
            return
        try:
            await self._ws.send(json.dumps(payload))
            _logger.debug("[ws-sub] subscribe() 补发 subscribe: %s", payload)
        except Exception:
            pass

    def add_callback(self, handle: SubscriptionHandle, cb: Callable[[str, bytes], None]) -> None:
        """给某个订阅句柄注册回调。

        payload 已去掉 8B ts + 1B schema 前缀；EOF 控制帧以 ("__eof", b"", ts) 分发。
        回调也接受可选第三参 timestamp_ns（向后兼容两参回调）。
        """
        topic = self._handles.get(handle, "")
        with self._lock:
            self._callbacks.setdefault(topic, []).append(cb)

    def set_type_mapping(self, msg_type: int, topic: str) -> None:
        """raw 模式下把 msg_type byte 映射到 topic。"""
        self._type_to_topic[msg_type] = topic

    def start_thread(self) -> None:
        """WS 连接已在 start() 时建立，后台接收循环已运行；此方法为接口对齐。"""
        _logger.debug("[ws-sub] WS sub recv already running (established in start())")

    def _dispatch(self, topic: str, payload: bytes, timestamp_ns: int = 0) -> None:
        with self._lock:
            if topic == ff.EOF_TOPIC:
                # EOF 是流级事件：分发给所有已注册回调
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
                try:
                    cb(topic, payload, timestamp_ns)
                except TypeError:
                    cb(topic, payload)
            except Exception as e:
                _logger.warning("[ws-sub] WS callback error on %s: %s", topic, e)

    def is_healthy(self) -> bool:
        return self._started and self._ws is not None
