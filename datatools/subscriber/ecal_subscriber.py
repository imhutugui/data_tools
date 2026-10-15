"""
datatools.subscriber.ecal_subscriber — eCAL 5 订阅端。

与 EcalBackend (publish) 对称，从 eCAL 订阅 proto:{topic}，按 topic 分发给回调。

线上格式（**载荷级**，2026-10-14 起）：
  单帧: [protobuf payload]          ← 整帧就是 proto，**没有帧头**
  topic 名: "proto:{topic.lstrip('/')}"

回调签名 cb(topic, payload, timestamp_ns)。⚠️ `timestamp_ns` 一律为 0：帧头没了，
时间戳在消息自己的 `header.stamp` 里（数据时刻）。也**没有 EOF 控制帧**了 ——
流结束由消费者的空闲超时判定。理由见 backend/frame_format.py 的模块 docstring。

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
import threading
from typing import Callable, Dict, List, Optional

from datatools.subscriber.base import SubBackend, SubConfig, SubscriptionHandle
from datatools.subscriber.ack_client import AckClient, make_ack_client
from datatools.backend import frame_format as ff
# eCAL initialize 的 v5/v6 签名分派只有一份实现（发布端同一个），订阅端不要
# 另抄 —— 2026-10-16 实测: 装的是 eCAL 6.1.0 绑定时，旧写法
# `initialize(sys.argv, process_name)` 直接 TypeError，桥根本起不来。
from datatools.backend.ecal_backend import _initialize_ecal, _ecal_major_version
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
    """构造 eCAL 订阅回调，把**裸 proto 字节**转发给 dispatch。

    回调签名兼容两种 eCAL API：旧版 f(topic, payload)，新版 f(topic, payload, time)。
    """

    def _on_receive(ecal_topic: str, payload: bytes, time=None):
        # eCAL 回调在 eCAL 内部接收线程中运行；保持轻量，不做重活
        # 载荷级格式：整帧就是 proto，没有帧头可解，dispatch 的 ts 给 0。
        if not payload:
            return
        dispatch(topic, payload, 0)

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
        # v5 签名 (argv, unit_name) / v6 签名 (unit_name[, components]) 由
        # _initialize_ecal 按探测到的版本分派 + TypeError 兜底（与发布端同一份）。
        _initialize_ecal(ecal, self._config.ecal_process_name)
        # eCAL 6 起 mon_initialize/mon_finalize 已废弃为 no-op；旧版没有会抛。
        if hasattr(ecal, "mon_initialize"):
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
            "[ecal-sub] eCAL sub started (process=%s, eCAL v%d, %s)",
            self._config.ecal_process_name,
            _ecal_major_version(self._ecal),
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
                if hasattr(self._ecal, "mon_finalize"):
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

        payload 即整段裸 proto（2026-10-14 起无 8B ts / 1B schema 前缀），
        timestamp_ns 恒为 0；EOF 控制帧已取消（发布端不再发送）。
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
        # R5：每一条数据帧处理完都回 ack。
        # （过去这里排除了 EOF 控制帧，因为它不经 acquire()；现在没有 EOF 了，
        #  每一条都是数据帧。）
        if self._ack is not None:
            self._ack.ack()

    def is_healthy(self) -> bool:
        return self._started and self._ecal is not None
