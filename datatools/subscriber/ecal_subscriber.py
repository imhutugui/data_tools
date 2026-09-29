"""
datatools.subscriber.ecal_subscriber — eCAL 5 订阅端。

与 EcalBackend (publish) 对称，从 eCAL 订阅 proto:{topic}，
解析 8B_ts + payload，按 topic 分发给注册的回调。

线上格式约定（R3 统一后，与 EcalBackend.publish 一致）：
  单帧: [8B BE timestamp_ns] + [1B schema_ver] + [protobuf payload]
  topic 名: "proto:{topic.lstrip('/')}"

回调签名 cb(topic, payload, timestamp_ns)；EOF 控制帧以 ("__eof", b"", ts) 分发。

实现说明：
  - 使用 eCAL subscriber 的内建回调机制（set_callback / set_receive_callback），
    由 eCAL 接收线程驱动，避免 Python 端忙轮询。
  - macOS 不推荐 eCAL（共享内存 IPC 不支持），start() 抛出可预期的异常以优雅降级。

eCAL Python 通用（非 String）订阅 API 形如：
    import ecal.core as ecal
    sub = ecal.subscriber("proto:imu", "proto")
    sub.set_callback(cb)          # 旧版
    # 或
    sub.set_receive_callback(cb)  # 新版（v5.x+）
回调签名：cb(topic_name, payload_bytes)
"""

from __future__ import annotations

from datatools.lpp_log import get_logger
import sys
import threading
from typing import Callable, Dict, List, Optional

from datatools.subscriber.base import SubBackend, SubConfig, SubscriptionHandle
from datatools.subscriber.ack_client import AckClient, make_ack_client
from datatools.backend import frame_format as ff
from datatools.platform_compat import describe_platform, require_platform

_logger = get_logger(__name__)


def _import_ecal_core():
    """导入 eCAL Python 核心 API，兼容新旧两种包结构（见 backend.ecal_backend）。"""
    import ecal.core as ecal
    if hasattr(ecal, "initialize"):
        return ecal
    from ecal.core import core as core_mod
    return core_mod


def _make_sub_callback(topic: str, dispatch: Callable[[str, bytes], None]):
    """构造 eCAL 订阅回调，解析统一帧格式后转发给 dispatch。

    回调签名兼容两种 eCAL API：旧版 f(topic, payload)，新版 f(topic, payload, time)。
    """

    def _on_receive(ecal_topic: str, payload: bytes, time=None):
        # eCAL 回调在 eCAL 内部接收线程中运行；保持轻量，不做重活
        parsed = ff.parse_frame(payload) if payload else None
        if parsed is None:
            return
        ts_ns, schema_ver, proto_payload = parsed
        if schema_ver == ff.SCHEMA_VERSION_EOF:
            # R4: EOF 控制帧 → 约定 topic，payload 为空
            dispatch(ff.EOF_TOPIC, b"", ts_ns)
            return
        dispatch(topic, proto_payload, ts_ns)

    return _on_receive


class EcalSubBackend(SubBackend):
    """eCAL 5 订阅端。"""

    def __init__(self, config: SubConfig):
        self._config = config
        self._ecal = None
        self._subs: Dict[SubscriptionHandle, object] = {}
        self._topics: Dict[SubscriptionHandle, str] = {}
        self._callbacks: Dict[str, List[Callable[[str, bytes], None]]] = {}
        self._counter: int = 0
        self._started = False
        self._running = False
        self._lock = threading.Lock()
        # R5 背压消费端。eCAL 没有 QOS/history depth 旋钮（v6.1.1 binding 只有
        # send/destroy），**背压完全靠这条外挂 ack 通道**，没有它就是在丢帧。
        self._ack: Optional[AckClient] = None

    @property
    def name(self) -> str:
        return "ecal"

    @property
    def ack_client(self) -> Optional[AckClient]:
        """R5 背压 ack 客户端（测试/监控用；未启用时为 None）。"""
        return self._ack

    def start(self) -> None:
        if self._started:
            return
        # 与发布端对称：macOS 上显式拒绝，而不是等 import 失败。
        require_platform(
            "eCAL 订阅端",
            blocked=("macos",),
            hint="请改用 zmq 或 ws 订阅端",
        )
        try:
            ecal = _import_ecal_core()
        except ImportError:
            raise RuntimeError(
                "eCAL not installed. Install with: pip install ecal5 "
                "(注意 eCAL 仅限 Linux/Windows，macOS 不支持共享内存 IPC)"
            )
        self._ecal = ecal
        ecal.initialize(sys.argv, self._config.ecal_process_name)
        try:
            ecal.mon_initialize()
        except Exception:
            pass
        # R5：eCAL 链路的 ack 通道在数据通道（eCAL）之外，走独立 ZMQ DEALER。
        # 发布端地址 = ecal_ack_bind_addr（默认 tcp://*:5556），见
        # backend/backpressure.py::DEFAULT_ACK_ADDR 与 ecal_backend._start_backpressure。
        # data_connect_addr 传空：eCAL 没有可推导的"数据端口 +1"。
        self._ack = make_ack_client(self._config, data_connect_addr="", owner="ecal-sub")
        if self._ack is not None:
            self._ack.start()

        self._started = True
        self._running = True
        _logger.info(
            "[ecal-sub] eCAL sub started (process=%s, %s)",
            self._config.ecal_process_name,
            describe_platform(),
        )

    def stop(self) -> None:
        self._running = False
        if self._ack is not None:
            self._ack.stop()
            self._ack = None
        for sub in self._subs.values():
            try:
                sub.destroy()
            except Exception:
                pass
        self._subs.clear()
        if self._ecal is not None:
            try:
                self._ecal.mon_finalize()
                self._ecal.finalize()
            except Exception:
                pass
        self._started = False
        self._ecal = None
        _logger.info("[ecal-sub] eCAL sub stopped")

    def subscribe(self, topic: str, schema_desc: str = "") -> SubscriptionHandle:
        if self._ecal is None:
            raise RuntimeError("eCAL sub not started")
        ecal_topic = f"proto:{topic.lstrip('/')}"
        sub = self._ecal.subscriber(ecal_topic, "proto")
        self._counter += 1
        h = SubscriptionHandle(self._counter)
        self._subs[h] = sub
        self._topics[h] = topic

        # 注册 eCAL 内建回调（eCAL 接收线程驱动）
        cb = _make_sub_callback(topic, self._dispatch)
        if hasattr(sub, "set_receive_callback"):
            sub.set_receive_callback(cb)
        elif hasattr(sub, "set_callback"):
            sub.set_callback(cb)
        else:
            _logger.warning(
                "[ecal-sub] eCAL subscriber %s has neither set_callback nor set_receive_callback; "
                "relying on manual poll() is unavailable — messages will not be delivered.",
                ecal_topic,
            )

        _logger.debug("[ecal-sub] Subscribed to eCAL topic %s → handle %d", ecal_topic, self._counter)
        return h

    def add_callback(self, handle: SubscriptionHandle, cb: Callable[[str, bytes], None]) -> None:
        """给某个订阅句柄注册 Python 侧回调。

        payload 已去掉 8B ts + 1B schema 前缀；EOF 控制帧以 ("__eof", b"", ts) 分发。
        回调也接受可选第三参 timestamp_ns（向后兼容两参回调）。
        """
        topic = self._topics.get(handle, "")
        with self._lock:
            self._callbacks.setdefault(topic, []).append(cb)

    def start_thread(self) -> None:
        """eCAL 订阅由 eCAL 内部接收线程驱动，无需 Python 后台线程。

        此方法保留以匹配 SubBackend 接口；实际消息分发在 eCAL 回调中完成。
        这里仅做状态标记，确保订阅已生效。
        """
        # 占位：eCAL 回调机制已就绪，无需额外线程
        _logger.debug("[ecal-sub] eCAL sub recv thread not needed (eCAL drives callbacks)")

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
                _logger.warning("[ecal-sub] Callback error on %s: %s", topic, e)
        # R5：数据帧处理完后回 ack；EOF 控制帧不回（发布端 publish_eof 不 acquire）
        if topic != ff.EOF_TOPIC and self._ack is not None:
            self._ack.ack()

    def is_healthy(self) -> bool:
        return self._started and self._ecal is not None
