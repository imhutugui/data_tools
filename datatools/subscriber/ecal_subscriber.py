"""
datatools.subscriber.ecal_subscriber — eCAL 5 订阅端。

与 EcalBackend (publish) 对称，从 eCAL 订阅 proto:{topic}，
解析 8B_ts + payload，按 topic 分发给注册的回调。

线上格式约定（与 EcalBackend.publish 一致）：
  单帧: [8B big_endian timestamp_ns] + [protobuf payload]
  topic 名: "proto:{topic.lstrip('/')}"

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
    """构造 eCAL 订阅回调，去掉 8B 时间戳前缀后转发给 dispatch。

    回调签名兼容两种 eCAL API：旧版 f(topic, payload)，新版 f(topic, payload, time)。
    """

    def _on_receive(ecal_topic: str, payload: bytes, time=None):
        # eCAL 回调在 eCAL 内部接收线程中运行；保持轻量，不做重活
        if payload is None or len(payload) < 9:
            return
        # 去掉 8B big_endian timestamp_ns 前缀
        proto_payload = payload[8:]
        dispatch(topic, proto_payload)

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

    @property
    def name(self) -> str:
        return "ecal"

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
        self._started = True
        self._running = True
        _logger.info(
            "[ecal-sub] eCAL sub started (process=%s, %s)",
            self._config.ecal_process_name,
            describe_platform(),
        )

    def stop(self) -> None:
        self._running = False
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
        """给某个订阅句柄注册 Python 侧回调。payload 已去掉 8B 时间戳前缀。"""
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

    def _dispatch(self, topic: str, payload: bytes) -> None:
        with self._lock:
            cbs = list(self._callbacks.get(topic, []))
        for cb in cbs:
            try:
                cb(topic, payload)
            except Exception as e:
                _logger.warning("[ecal-sub] Callback error on %s: %s", topic, e)

    def is_healthy(self) -> bool:
        return self._started and self._ecal is not None
