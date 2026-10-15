"""
ros2_proto_bridge.receive_bridge — 订阅中间件 proto → ROS2 msg 的接收侧桥。

项目已有的正向链路是 ``bag / ROS2 msg → proto → 中间件发布``；本模块补齐反向：

    中间件订阅（datatools 多后端 zmq / eCAL / WS）
        → 反序列化 proto（载荷级裸 proto，无帧头）
        → :class:`~ros2_proto_bridge.proto_to_ros2.ProtoToRos2Converter` 转 ROS2 msg
        → 用户回调
        →（可选）再发布回 ROS2 topic（提供 rclpy node 时）

后端抽象复用 ``datatools.subscriber.create_sub_backend``：三个后端到回调手里都是
**裸 proto 字节**（eCAL/ZMQ 载荷级格式；WS raw 的 9B 帧头由 ws_subscriber 内部剥掉），
所以转换入口只有一条，与后端无关。

用法::

    from ros2_proto_bridge import TypeRegistry, ProtoToRos2Bridge

    reg = TypeRegistry("proto/python_ros2")
    bridge = ProtoToRos2Bridge(reg, backend="zmq",
                               connect_addr="tcp://localhost:5555")
    bridge.start()
    bridge.subscribe("/sensor_msgs/Imu", lambda msg: print(msg.header.frame_id))
    ...
    bridge.stop()

    # 有 ROS2 时：转换结果同时发布回 ROS2（msg 必须是真实 rclpy 对象）
    import rclpy
    rclpy.init()
    bridge.enable_ros2_republish(rclpy_node, qos_depth=10)

本机没有 ROS2 时一切照常，只是回调拿到的是 :class:`RosMsgNode`（结构等价的
字段树）—— 零 ROS 依赖，可在裸机/CI 上跑通与测通。
"""

from __future__ import annotations

import logging
import threading
from typing import Any, Callable, Dict, List, Optional, Tuple

from google.protobuf.message import Message

from .proto_to_ros2 import ProtoToRos2Converter, RosMsgNode
from .registry import TypeRegistry

_logger = logging.getLogger(__name__)

# 回调签名：拿到的是 ROS2 消息对象（真 rclpy msg 或 RosMsgNode）
Ros2Callback = Callable[[Any], None]


class _Subscription:
    """一个已注册的 topic 订阅（句柄 + 类型 + 回调 + 计数）。"""

    __slots__ = ("handle", "topic", "proto_cls", "callback", "count", "errors")

    def __init__(self, handle: int, topic: str, proto_cls: Any,
                 callback: Ros2Callback):
        self.handle = handle
        self.topic = topic
        self.proto_cls = proto_cls
        self.callback = callback
        self.count = 0
        self.errors = 0

    def __repr__(self) -> str:  # pragma: no cover - 调试辅助
        return f"<Subscription {self.topic} n={self.count} err={self.errors}>"


class ProtoToRos2Bridge:
    """中间件订阅端 → proto → ROS2 msg 的桥。

    Args:
        registry: ``TypeRegistry``（topic → ROS2 类型 → proto 类的查找表）。
        backend: ``"zmq"`` / ``"ecal"`` / ``"ws"``（对应 datatools SubBackend）。
        connect_addr: ZMQ 连接地址（backend="zmq" 时生效）。
        ws_url: WS 地址（backend="ws" 时生效）。
        ecal_process_name: eCAL 进程名（backend="ecal" 时生效）。
        sub_config: 直接给 ``datatools.subscriber.SubConfig``（给了就以上面
            各参数不再拼装）—— 背压 ack、HWM 等细项走这里。
        prefer_ros2: 透给转换器；False = 强制回退树。
        converter: 自备转换器（会覆盖 prefer_ros2）。

    生命周期::

        bridge.start()          # 建后端 + 起接收线程
        bridge.subscribe(...)   # start 前调也行，start() 时统一生效
        ...
        bridge.stop()

    线程安全：订阅回调由后端接收线程触发；subscribe/stop 用锁串行化。
    """

    def __init__(
        self,
        registry: TypeRegistry,
        *,
        backend: str = "zmq",
        connect_addr: Optional[str] = None,
        ws_url: Optional[str] = None,
        ecal_process_name: Optional[str] = None,
        sub_config: Any = None,
        prefer_ros2: bool = True,
        converter: Optional[ProtoToRos2Converter] = None,
    ):
        self._registry = registry
        self._backend_name = backend
        self._connect_addr = connect_addr
        self._ws_url = ws_url
        self._ecal_process_name = ecal_process_name
        self._given_sub_config = sub_config
        self.converter = converter or ProtoToRos2Converter(
            registry, prefer_ros2=prefer_ros2)

        self._sub: Any = None
        self._lock = threading.Lock()
        self._subs: Dict[int, _Subscription] = {}      # handle → 订阅
        self._pending: List[Tuple[str, Any, Ros2Callback]] = []  # start 前登记
        self._started = False

        # 可选：转发布回 ROS2
        self._ros2_node: Any = None
        self._ros2_qos_depth = 10
        self._ros2_pubs: Dict[Tuple[str, type], Any] = {}

    # ------------------------------------------------------------------
    # 生命周期
    # ------------------------------------------------------------------

    def _make_sub_config(self) -> Any:
        """拼 datatools SubConfig（惰性 import，保证本包 import 不依赖 datatools）。"""
        if self._given_sub_config is not None:
            return self._given_sub_config
        from datatools.subscriber.base import SubConfig  # 惰性

        cfg = SubConfig(name=self._backend_name)
        if self._backend_name == "zmq" and self._connect_addr:
            cfg.zmq_connect_addr = self._connect_addr
        if self._backend_name == "ws" and self._ws_url:
            cfg.ws_url = self._ws_url
        if self._backend_name == "ecal" and self._ecal_process_name:
            cfg.ecal_process_name = self._ecal_process_name
        return cfg

    def start(self) -> None:
        """建订阅后端 + 起接收线程，并把 start 前登记的订阅全部生效。"""
        with self._lock:
            if self._started:
                return
            from datatools.subscriber import create_sub_backend  # 惰性

            self._sub = create_sub_backend(self._make_sub_config())
            self._sub.start()
            pending, self._pending = list(self._pending), []
            self._started = True
            # 先把 start 前登记的订阅与回调挂上，再开接收线程 —— 避免开跑后
            # 有 handle 却无回调的窗口（ZmqSubBackend.subscribe 要求 start() 后调）。
            for topic, proto_cls, cb in pending:
                self._subscribe_locked(topic, proto_cls, cb)
            self._sub.start_thread()
        _logger.info("[ros2-bridge] started (backend=%s)", self._backend_name)

    def stop(self) -> None:
        """停接收线程与后端。"""
        with self._lock:
            if not self._started:
                return
            if self._sub is not None:
                self._sub.stop()
                self._sub = None
            self._subs.clear()
            self._pending.clear()
            self._started = False
        _logger.info("[ros2-bridge] stopped")

    def __enter__(self) -> "ProtoToRos2Bridge":
        self.start()
        return self

    def __exit__(self, *exc: Any) -> None:
        self.stop()

    # ------------------------------------------------------------------
    # 订阅
    # ------------------------------------------------------------------

    def subscribe(
        self,
        topic: str,
        callback: Ros2Callback,
        proto_cls: Optional[type] = None,
    ) -> int:
        """订阅一个 topic：裸 proto → ROS2 msg → ``callback(msg)``。

        Args:
            topic: 中间件 topic（如 ``/sensor_msgs/Imu``）。
            callback: 只接收一个参数 —— 转换后的 ROS2 消息对象。时间戳在
                消息自己的 ``header.stamp`` 里（载荷级线格式不再带帧头）。
            proto_cls: 该 topic 的 proto 消息类；缺省按 topic 名反推 ROS2 类型
                再查 registry（``/sensor_msgs/Imu`` → ``sensor_msgs.msg.Imu``）。
                自定义 topic 名与类型名不同构时**必须**显式给。

        Returns:
            订阅句柄（:meth:`unsubscribe` 用）。
        """
        if proto_cls is None:
            ros2_type = ProtoToRos2Converter.ros2_type_of_topic(topic)
            proto_cls = self._registry.get_proto_class(ros2_type)
            if proto_cls is None:
                raise ValueError(
                    f"cannot infer proto class for topic {topic!r} "
                    f"(ros2 type {ros2_type!r} not registered); pass proto_cls=")

        with self._lock:
            if not self._started:
                self._pending.append((topic, proto_cls, callback))
                return -1  # start() 后才有真句柄
            return self._subscribe_locked(topic, proto_cls, callback)

    def _subscribe_locked(self, topic: str, proto_cls: Any,
                          callback: Ros2Callback) -> int:
        handle = self._sub.subscribe(topic)
        sub = _Subscription(handle, topic, proto_cls, callback)
        self._subs[handle] = sub
        self._sub.add_callback(handle, lambda t, p, ts=0, _s=sub: self._on_msg(_s, t, p))
        _logger.debug("[ros2-bridge] subscribed %s (handle=%s)", topic, handle)
        return handle

    def unsubscribe(self, handle: int) -> None:
        with self._lock:
            sub = self._subs.pop(handle, None)
            if sub is not None and self._sub is not None:
                self._sub.unsubscribe(sub.topic)

    # ------------------------------------------------------------------
    # 消息路径
    # ------------------------------------------------------------------

    def _on_msg(self, sub: _Subscription, topic: str, payload: bytes) -> None:
        """后端接收线程 → 反序列化 → 转 ROS2 → 回调（+可选转发布）。"""
        try:
            msg: Message = sub.proto_cls()
            msg.ParseFromString(payload)
            ros2_msg = self.converter.convert(msg)
        except Exception as e:
            sub.errors += 1
            _logger.warning("[ros2-bridge] convert failed on %s: %s", topic, e)
            return

        sub.count += 1
        if self._ros2_node is not None:
            self._republish(topic, ros2_msg, sub)

        try:
            sub.callback(ros2_msg)
        except Exception as e:
            sub.errors += 1
            _logger.warning("[ros2-bridge] user callback error on %s: %s", topic, e)

    # ------------------------------------------------------------------
    # 可选：转发布回 ROS2
    # ------------------------------------------------------------------

    def enable_ros2_republish(self, rclpy_node: Any, *, qos_depth: int = 10) -> None:
        """把转换结果同时发布到 ROS2（需要 rclpy node + 真实 ROS2 消息类）。

        本机没有 ROS2 消息包时转换结果是 :class:`RosMsgNode`，无法 rclpy 发布，
        会记一条错误日志并跳过（不影响回调路径）。
        """
        self._ros2_node = rclpy_node
        self._ros2_qos_depth = qos_depth

    def disable_ros2_republish(self) -> None:
        self._ros2_node = None
        self._ros2_pubs.clear()

    def _republish(self, topic: str, ros2_msg: Any, sub: _Subscription) -> None:
        node = self._ros2_node
        if node is None:
            return
        if isinstance(ros2_msg, RosMsgNode):
            if sub.errors == 0:
                _logger.error(
                    "[ros2-bridge] %s: no ROS2 class for %s — cannot publish to "
                    "ROS2 (callback still receives RosMsgNode)",
                    topic, ros2_msg.ros2_type)
            sub.errors += 1
            return
        try:
            key = (topic, type(ros2_msg))
            pub = self._ros2_pubs.get(key)
            if pub is None:
                pub = node.create_publisher(type(ros2_msg), topic, self._ros2_qos_depth)
                self._ros2_pubs[key] = pub
            pub.publish(ros2_msg)
        except Exception as e:
            sub.errors += 1
            _logger.warning("[ros2-bridge] ROS2 publish failed on %s: %s", topic, e)

    # ------------------------------------------------------------------
    # 观测
    # ------------------------------------------------------------------

    @property
    def started(self) -> bool:
        return self._started

    @property
    def backend_name(self) -> str:
        return self._backend_name

    @property
    def native_ros2(self) -> bool:
        """转换是否走的是真实 rclpy 消息对象（False = 回退树）。"""
        return self.converter.native_used

    @property
    def stats(self) -> Dict[str, Dict[str, int]]:
        """``{topic: {"count": n, "errors": m}}``，便于 e2e 断言。"""
        return {s.topic: {"count": s.count, "errors": s.errors}
                for s in self._subs.values()}
