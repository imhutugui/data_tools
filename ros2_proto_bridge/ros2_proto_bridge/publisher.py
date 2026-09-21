"""
ZMQ Publisher: serialises protobuf messages and publishes them over ZMQ PUB.

The publisher uses a type→topic mapping derived from the proto package name,
mirroring the ROS2 topic convention:

    sensor_msgs.msg.Imu  →  /sensor_msgs/Imu
    nav_msgs.msg.Odometry  →  /nav_msgs/Odometry

Each message is published as a multi-part ZMQ message:
    Frame 0: topic name (UTF-8 bytes)
    Frame 1: serialised protobuf binary
"""

from __future__ import annotations

import logging
from typing import Optional

import zmq
from google.protobuf.message import Message

from .registry import TypeRegistry

_logger = logging.getLogger(__name__)


def ros2_type_to_zmq_topic(ros2_type: str) -> str:
    """
    "sensor_msgs.msg.Imu"  →  "/sensor_msgs/Imu"
    "nav_msgs.msg.Path"    →  "/nav_msgs/Path"
    "fast_lio.msg.Pose6D"  →  "/fast_lio/Pose6D"
    """
    parts = ros2_type.rsplit('.', 2)
    # parts ~ ["sensor_msgs", "msg", "Imu"] or ["geometry_msgs", "msg", "Pose"]
    if len(parts) == 3:
        return f"/{parts[0]}/{parts[2]}"
    # fallback
    return f"/{ros2_type.replace('.', '/')}"


class ZmqPublisher:
    """
    Push protobuf-converted ROS2 messages over ZMQ PUB.

    Usage::

        registry = TypeRegistry("/path/to/proto/python_ros2")
        pub = ZmqPublisher(registry, "tcp://*:5555")
        pub.publish(imu_msg)          # detect type, convert, publish
        pub.publish(odom_msg, "/odom") # custom topic override
    """

    def __init__(
        self,
        registry: TypeRegistry,
        bind_addr: str = "tcp://*:5555",
        *,
        topic_prefix: str = "",
        topic_suffix: str = "",
    ):
        """
        Args:
            registry: type registry with ROS2↔proto mappings.
            bind_addr: ZMQ bind address (PUB socket).
            topic_prefix: optional prefix prepended to every topic.
            topic_suffix: optional suffix appended to every topic.
        """
        self._registry = registry
        self._bind_addr = bind_addr
        self._topic_prefix = topic_prefix
        self._topic_suffix = topic_suffix

        self._ctx: Optional[zmq.Context] = None
        self._socket: Optional[zmq.Socket] = None

    @property
    def socket(self) -> zmq.Socket:
        if self._socket is None:
            raise RuntimeError("Publisher not started — call start() first")
        return self._socket

    # ------------------------------------------------------------------
    # Lifecycle
    # ------------------------------------------------------------------

    def start(self) -> None:
        """Create and bind the ZMQ PUB socket."""
        if self._ctx is not None:
            return
        self._ctx = zmq.Context.instance()
        self._socket = self._ctx.socket(zmq.PUB)
        # Set high-water-mark to avoid blocking on slow consumers
        self._socket.set_hwm(10000)
        self._socket.bind(self._bind_addr)
        _logger.info("ZMQ publisher bound to %s", self._bind_addr)

    def stop(self) -> None:
        """Close the socket and terminate the context."""
        if self._socket is not None:
            self._socket.close()
            self._socket = None
        if self._ctx is not None:
            self._ctx.term()
            self._ctx = None

    # ------------------------------------------------------------------
    # Publish
    # ------------------------------------------------------------------

    def publish(self, ros2_msg, topic: Optional[str] = None):
        """
        Convert *ros2_msg* to proto, serialise, and publish via ZMQ.

        Args:
            ros2_msg: a ROS2 Python message object.
            topic: optional explicit ZMQ topic. When omitted, derived
                   from the ROS2 type name.
        """
        ros2_type = self._registry._type_name_of(ros2_msg)

        # 1. Convert
        from .converter import MsgConverter
        converter = MsgConverter(self._registry)
        proto_msg = converter.convert(ros2_msg, ros2_type)

        # 2. Determine topic
        if topic is None:
            topic = ros2_type_to_zmq_topic(ros2_type)
        topic = self._topic_prefix + topic + self._topic_suffix

        # 3. Publish multi-part
        self.publish_raw(topic.encode('utf-8'), proto_msg.SerializeToString())

    def publish_raw(self, topic_bytes: bytes, payload: bytes):
        """Low-level: send a raw topic+payload as two-part ZMQ message."""
        self.socket.send_multipart([topic_bytes, payload])

    # ------------------------------------------------------------------
    # Convenience: subscribe wrapper
    # ------------------------------------------------------------------

    def subscribe(self, topic: str = "") -> zmq.Socket:
        """
        Create a ZMQ SUB socket subscribed to *topic* ('' = all)
        on the bind address.  Useful for local testing / mirroring.

        Returns:
            A zmq.SUB socket ready to recv_multipart().
        """
        ctx = zmq.Context.instance()
        sub = ctx.socket(zmq.SUB)
        sub.connect(self._bind_addr)
        sub.setsockopt_string(zmq.SUBSCRIBE, topic)
        return sub



class BridgeNode:
    """
    All-in-one bridge:
    1. TypeRegistry discovers proto types
    2. ZmqPublisher binds ZMQ PUB
    3. Accepts ROS2 msg objects → convert → publish

    Usage::

        bridge = BridgeNode("/path/to/proto/python_ros2", "tcp://*:5555")
        bridge.start()

        # In your ROS2 subscriber callback:
        bridge.send(ros2_msg)

        # Optional: custom topic
        bridge.send(ros2_msg, topic="/custom/imu")
    """

    def __init__(
        self,
        proto_python_dir: str,
        zmq_bind_addr: str = "tcp://*:5555",
        *,
        topic_prefix: str = "",
        topic_suffix: str = "",
    ):
        self._registry = TypeRegistry(proto_python_dir)
        self._publisher = ZmqPublisher(
            self._registry,
            zmq_bind_addr,
            topic_prefix=topic_prefix,
            topic_suffix=topic_suffix,
        )
        self._converter = None  # lazy, see _ensure_converter

    @property
    def registry(self) -> TypeRegistry:
        return self._registry

    @property
    def publisher(self) -> ZmqPublisher:
        return self._publisher

    def start(self):
        self._publisher.start()

    def stop(self):
        self._publisher.stop()

    def send(self, ros2_msg, topic: Optional[str] = None):
        self._ensure_converter()
        ros2_type = self._registry._type_name_of(ros2_msg)
        proto_msg = self._converter.convert(ros2_msg, ros2_type)

        if topic is None:
            topic = ros2_type_to_zmq_topic(ros2_type)
        topic = self._publisher._topic_prefix + topic + self._publisher._topic_suffix

        self._publisher.publish_raw(
            topic.encode('utf-8'),
            proto_msg.SerializeToString(),
        )

    def _ensure_converter(self):
        if self._converter is None:
            from .converter import MsgConverter
            self._converter = MsgConverter(self._registry)
