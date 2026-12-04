"""
datatools.node — ROS 风格的节点封装。

提供 Node 类，用法对齐 rclpy，让你能像写 ROS 节点一样用 datatools：

    node = Node(backend="zmq")
    node.start()

    pub = node.create_publisher("/imu", Imu_pb2)
    pub.publish(imu_msg)                          # 传 proto 对象，自动序列化

    node.create_subscription("/imu", Imu_pb2, lambda msg: print(msg.header))

    node.create_timer(0.1, tick)                  # 10Hz 定时器
    node.spin()                                    # 处理订阅消息（可选）
    node.destroy()

对照 ROS：
    rclpy.init() + Node()    →  Node(backend=...) + start()
    create_publisher         →  node.create_publisher()
    create_subscription      →  node.create_subscription()
    create_timer             →  node.create_timer()
    executor.spin            →  node.spin()
    rclpy.shutdown           →  node.destroy()
"""

from __future__ import annotations

from datatools.lpp_log import get_logger
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, List, Optional, Type

import datatools.proto  # 触发 sys.path 注入
from datatools.backend.base import Backend, BackendConfig, ChannelId
from datatools.backend.factory import BackendFactory
from datatools.subscriber.base import SubConfig
from datatools.subscriber import create_sub_backend

_logger = get_logger(__name__)


# =========================================================================
# Publisher
# =========================================================================

class Publisher:
    """
    ROS 风格发布器。

    封装 Backend.advertise + publish，
    publish() 接受 proto 消息对象（自动 SerializeToString）或 bytes。
    """

    def __init__(self, backend: Backend, channel_id: ChannelId,
                 topic: str, msg_type: Any):
        self._backend = backend
        self._channel_id = channel_id
        self._topic = topic
        self._msg_type = msg_type
        self._count = 0

    @property
    def topic(self) -> str:
        return self._topic

    @property
    def num_acked(self) -> int:
        """已发布消息计数（近似值，ZMQ 无确认机制）。"""
        return self._count

    def publish(self, msg: Any) -> None:
        """
        发布一条消息。

        Args:
            msg: proto 消息对象（如 Imu_pb2.Imu()）或已序列化的 bytes
        """
        if isinstance(msg, bytes):
            payload = msg
        else:
            payload = msg.SerializeToString()

        # 时间戳：尝试从 proto 的 header.stamp 读取，否则用当前墙钟
        timestamp_ns = self._extract_timestamp(msg, payload)
        self._backend.publish(self._channel_id, payload, timestamp_ns)
        self._count += 1

    def _extract_timestamp(self, msg: Any, payload: bytes) -> int:
        """从 proto 消息的 header.stamp（sec+nanosec）读取时间戳。"""
        try:
            if hasattr(msg, "header") and hasattr(msg.header, "stamp"):
                sec = msg.header.stamp.sec
                nanosec = msg.header.stamp.nanosec
                return sec * 1_000_000_000 + nanosec
        except Exception:
            pass
        # 回退：当前墙钟
        return int(time.time() * 1e9)


# =========================================================================
# Subscription
# =========================================================================

class Subscription:
    """
    ROS 风格订阅器。

    封装 SubBackend.subscribe + 回调分发。
    后台线程收到消息后，将 payload 反序列化为 proto 对象，再调用用户回调。
    """

    def __init__(self, sub_backend, handle, topic: str,
                 msg_type: Any, callback: Callable[[Any], None]):
        self._sub_backend = sub_backend
        self._handle = handle
        self._topic = topic
        self._msg_type = msg_type
        self._callback = callback
        self._count = 0

    @property
    def topic(self) -> str:
        return self._topic

    @property
    def num_received(self) -> int:
        return self._count

    def _on_raw(self, topic: str, payload: bytes) -> None:
        """SubBackend 调用的底层回调（原始 bytes）。"""
        try:
            msg = self._msg_type()
            msg.ParseFromString(payload)
        except Exception as e:
            _logger.warning("[node] Failed to parse %s into %s: %s",
                            topic, self._msg_type.__name__ if hasattr(self._msg_type, "__name__") else type(self._msg_type).__name__, e)
            return
        self._count += 1
        self._callback(msg)


# =========================================================================
# Timer
# =========================================================================

class _Timer:
    """周期性定时器（后台线程 + Event 同步）。"""

    def __init__(self, period: float, callback: Callable[[], None]):
        self._period = period
        self._callback = callback
        self._thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self._fired = 0

    def start(self) -> None:
        if self._thread is not None:
            return
        self._stop_event.clear()
        self._thread = threading.Thread(target=self._loop, daemon=True)
        self._thread.start()

    def _loop(self) -> None:
        while not self._stop_event.is_set():
            t0 = time.time()
            try:
                self._callback()
            except Exception as e:
                _logger.warning("[node] Timer callback error: %s", e)
            self._fired += 1
            elapsed = time.time() - t0
            sleep_time = max(0.0, self._period - elapsed)
            self._stop_event.wait(sleep_time)

    def cancel(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
            self._thread = None

    @property
    def num_fired(self) -> int:
        return self._fired


# =========================================================================
# Node
# =========================================================================

class Node:
    """
    ROS 风格节点封装。

    同时支持发布（通过 Backend）和订阅（通过 SubBackend），
    可选定时器。生命周期对齐 rclpy：

        node = Node(backend="zmq", bind_addr="tcp://*:5555")
        node.start()
        pub = node.create_publisher("/imu", Imu_pb2)
        node.create_subscription("/imu", Imu_pb2, cb)
        node.create_timer(0.1, tick)
        node.spin()      # 可选，阻塞处理订阅
        node.destroy()

    Args:
        node_name: 节点名（日志用）
        backend: 发布后端 "zmq" / "ecal" / "ws" / "zmq,ws"
        bind_addr: ZMQ 发布端 bind 地址
        connect_addr: 订阅端 connect 地址
        ws_port: WS 端口
    """

    def __init__(
        self,
        node_name: str = "datatools_node",
        backend: str = "zmq",
        bind_addr: str = "tcp://*:5555",
        connect_addr: str = "tcp://localhost:5555",
        ws_port: int = 8765,
        zmq_ipc: bool = False,
        hwm: int = 10000,
    ):
        self._connect_addr = connect_addr
        self._node_name = node_name
        self._backend_name = backend
        self._ws_port = ws_port

        # 发布端后端
        pub_backend_names = backend.split(",") if "," in backend else [backend]
        self._backends: List[Backend] = []
        for bn in pub_backend_names:
            cfg = BackendConfig(
                name=bn.strip(),
                zmq_bind_addr=bind_addr,
                zmq_hwm=hwm,
                zmq_ipc=zmq_ipc,
                ws_port=ws_port,
            )
            self._backends.append(BackendFactory.create(cfg))

        # 订阅端后端（支持所有已实现的 SubBackend：zmq / ecal / ws）
        self._sub_backend = None
        # 只要后端包含任一可订阅后端即启用订阅
        subscribable = [b.strip() for b in pub_backend_names if b.strip() in ("zmq", "ecal", "ws")]
        self._sub_enabled = bool(subscribable)
        # 优先使用 ZMQ 作为订阅后端；否则用第一个可订阅后端
        if "zmq" in subscribable:
            self._sub_backend_name = "zmq"
        else:
            self._sub_backend_name = subscribable[0] if subscribable else None

        self._publishers: List[Publisher] = []
        self._subscriptions: List[Subscription] = []
        self._timers: List[_Timer] = []
        self._started = False
        self._destroyed = False

    # ------------------------------------------------------------------
    # 生命周期
    # ------------------------------------------------------------------

    def start(self) -> None:
        """启动所有后端 + 订阅端 + 定时器。"""
        if self._started:
            return

        # 1. 发布端
        for b in self._backends:
            b.start()

        # 2. 订阅端（若启用）
        if self._sub_enabled and self._sub_backend_name:
            sub_cfg = SubConfig(name=self._sub_backend_name)
            if self._sub_backend_name == "zmq":
                sub_cfg.zmq_connect_addr = self._connect_addr
                for b in self._backends:
                    if b.name == "zmq" and b._config.zmq_ipc:
                        sub_cfg.zmq_ipc = True
                        break
            elif self._sub_backend_name == "ws":
                sub_cfg.ws_url = f"ws://localhost:{self._ws_port}"
            elif self._sub_backend_name == "ecal":
                sub_cfg.ecal_process_name = f"{self._node_name}_sub"
            self._sub_backend = create_sub_backend(sub_cfg)
            self._sub_backend.start()
            self._sub_backend.start_thread()

        self._started = True
        _logger.info("[node] Node '%s' started (backend=%s)", self._node_name, self._backend_name)

    def destroy(self) -> None:
        """停止所有资源（等价 rclpy.shutdown + node.destroy）。"""
        if self._destroyed:
            return

        for t in self._timers:
            t.cancel()
        self._timers.clear()

        if self._sub_backend is not None:
            self._sub_backend.stop()
            self._sub_backend = None

        for b in self._backends:
            b.stop()
        self._backends.clear()

        self._started = False
        self._destroyed = True
        _logger.info("[node] Node '%s' destroyed", self._node_name)

    # ------------------------------------------------------------------
    # create_publisher
    # ------------------------------------------------------------------

    def create_publisher(
        self,
        topic: str,
        msg_type: Any,
        backend_index: int = 0,
    ) -> Publisher:
        """
        创建发布器（对齐 rclpy.create_publisher）。

        Args:
            topic: topic 名称（如 "/imu"）
            msg_type: proto 消息类（如 Imu_pb2.Imu）
            backend_index: 发布到第几个后端（默认第 0 个）
        """
        backend = self._backends[backend_index % len(self._backends)]
        # 带上真实 schema：eCAL 发布端据此通告类型，WS 端据此给 Foxglove 解码。
        schema_desc = ""
        try:
            from datatools.transform.proto_fds import fds_b64_for

            schema_desc = fds_b64_for(msg_type)
        except Exception:  # noqa: BLE001  非 proto 类型/缺 gencode 时退回占位
            pass
        channel_id = backend.advertise(topic, schema_desc)
        pub = Publisher(backend, channel_id, topic, msg_type)
        self._publishers.append(pub)
        _logger.debug("[node] Created publisher for %s (backend=%s)", topic, backend.name)
        return pub

    # ------------------------------------------------------------------
    # create_subscription
    # ------------------------------------------------------------------

    def create_subscription(
        self,
        topic: str,
        msg_type: Any,
        callback: Callable[[Any], None],
    ) -> Subscription:
        """
        创建订阅器（对齐 rclpy.create_subscription）。

        后台线程收到消息后反序列化为 proto 对象，调用 callback(msg)。

        Args:
            topic: topic 名称
            msg_type: proto 消息类
            callback: 接收解析后 proto 对象的回调
        """
        if self._sub_backend is None:
            raise RuntimeError(
                "Subscription not available. "
                "Node was created without ZMQ backend, or ZMQ sub not started. "
                "Ensure backend contains 'zmq' and call node.start() first."
            )

        handle = self._sub_backend.subscribe(topic)
        sub = Subscription(self._sub_backend, handle, topic, msg_type, callback)
        # 注册底层回调（分发解析后的 proto；ts 由帧头携带，Subscription 内部使用）
        self._sub_backend.add_callback(handle, lambda t, p, ts=0: sub._on_raw(t, p))
        self._subscriptions.append(sub)
        _logger.debug("[node] Created subscription for %s", topic)
        return sub

    # ------------------------------------------------------------------
    # create_timer
    # ------------------------------------------------------------------

    def create_timer(
        self,
        period: float,
        callback: Callable[[], None],
    ) -> _Timer:
        """
        创建定时器（对齐 rclpy.create_timer）。

        Args:
            period: 周期（秒），如 0.1 = 10Hz
            callback: 无参回调
        """
        timer = _Timer(period, callback)
        if self._started:
            timer.start()
        self._timers.append(timer)
        return timer

    # ------------------------------------------------------------------
    # spin
    # ------------------------------------------------------------------

    def spin(self, timeout: Optional[float] = None) -> None:
        """
        阻塞处理订阅消息（对齐 rclpy.spin）。

        实际订阅消息由后台线程自动处理（start() 时已启动 recv 线程），
        此方法主要用于：
        - 等待定时器运行
        - 提供明确的"运行中"语义
        - timeout 秒后返回（None = 直到 destroy）

        订阅回调在后台线程中自动触发，无需手动 spin。
        若你希望 spin 阻塞 N 秒再返回，传 timeout=N。
        """
        if self._started and timeout is None:
            # 永久阻塞直到被 destroy（或 Ctrl+C）
            try:
                while self._started and not self._destroyed:
                    time.sleep(0.5)
            except KeyboardInterrupt:
                _logger.info("[node] Interrupted, stopping spin")
                self.destroy()
        elif self._started and timeout is not None:
            time.sleep(timeout)
        else:
            _logger.warning("[node] Node not started, spin() is a no-op")

    # ------------------------------------------------------------------
    # 便捷属性
    # ------------------------------------------------------------------

    @property
    def node_name(self) -> str:
        return self._node_name

    @property
    def publishers(self) -> List[Publisher]:
        return list(self._publishers)

    @property
    def subscriptions(self) -> List[Subscription]:
        return list(self._subscriptions)

    @property
    def timers(self) -> List[_Timer]:
        return list(self._timers)

    def __enter__(self) -> "Node":
        self.start()
        return self

    def __exit__(self, *exc) -> None:
        self.destroy()
