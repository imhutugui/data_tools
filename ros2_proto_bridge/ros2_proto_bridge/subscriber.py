"""
ZMQ Subscriber: receives protobuf messages published by ZmqPublisher.

Reverses the publishing format:
    Frame 0: topic name (UTF-8 bytes)
    Frame 1: serialised protobuf binary

Deserialisation uses the TypeRegistry to resolve the proto class from
the topic name.
"""

from __future__ import annotations

import logging
from typing import Iterator, Optional, Tuple, Type

import zmq
from google.protobuf.message import Message

from .registry import TypeRegistry

_logger = logging.getLogger(__name__)


def zmq_topic_to_ros2_type(topic: str) -> str:
    """
    Reverse of ros2_type_to_zmq_topic.

    "/sensor_msgs/Imu"    →  "sensor_msgs.msg.Imu"
    "/nav_msgs/Path"      →  "nav_msgs.msg.Path"
    "/fast_lio/Pose6D"    →  "fast_lio.msg.Pose6D"
    """
    topic = topic.lstrip('/')
    parts = topic.split('/', 1)
    if len(parts) == 2:
        return f"{parts[0]}.msg.{parts[1]}"
    return topic.replace('/', '.msg.')


class ZmqSubscriber:
    """
    Receive protobuf messages from a ZmqPublisher over ZMQ SUB.

    Usage::

        registry = TypeRegistry("/path/to/proto/python_ros2")
        sub = ZmqSubscriber(registry, "tcp://localhost:5555")
        sub.subscribe_all()

        for topic, proto_msg in sub:
            print(f"[{topic}] {proto_msg}")

        # or subscribe to a specific topic:
        sub = ZmqSubscriber(registry, "tcp://localhost:5555")
        sub.subscribe("/sensor_msgs/Imu")
        for _, imu in sub:
            print(imu.linear_acceleration.x)
    """

    def __init__(
        self,
        registry: TypeRegistry,
        connect_addr: str = "tcp://localhost:5555",
        *,
        topic_prefix: str = "",
        topic_suffix: str = "",
    ):
        self._registry = registry
        self._connect_addr = connect_addr
        self._topic_prefix = topic_prefix
        self._topic_suffix = topic_suffix

        self._ctx: Optional[zmq.Context] = None
        self._socket: Optional[zmq.Socket] = None

    @property
    def socket(self) -> zmq.Socket:
        if self._socket is None:
            raise RuntimeError("Subscriber not started — call subscribe() or subscribe_all() first")
        return self._socket

    def subscribe_all(self) -> None:
        """Subscribe to all topics (empty prefix)."""
        self._ensure_socket()
        self._socket.setsockopt_string(zmq.SUBSCRIBE, "")

    def subscribe(self, topic: str) -> None:
        """Subscribe to a specific ZMQ topic."""
        self._ensure_socket()
        topic = self._topic_prefix + topic + self._topic_suffix
        self._socket.setsockopt_string(zmq.SUBSCRIBE, topic)

    def unsubscribe(self, topic: str) -> None:
        if self._socket:
            topic = self._topic_prefix + topic + self._topic_suffix
            self._socket.setsockopt_string(zmq.UNSUBSCRIBE, topic)

    def _ensure_socket(self):
        if self._ctx is None:
            self._ctx = zmq.Context.instance()
            self._socket = self._ctx.socket(zmq.SUB)
            self._socket.connect(self._connect_addr)
            _logger.info("ZMQ subscriber connected to %s", self._connect_addr)

    def stop(self):
        if self._socket is not None:
            self._socket.close()
            self._socket = None
        if self._ctx is not None:
            self._ctx.term()
            self._ctx = None

    # ------------------------------------------------------------------
    # Iteration
    # ------------------------------------------------------------------

    def __iter__(self) -> Iterator[Tuple[str, Message]]:
        """Yields (zmq_topic, proto_message) tuples."""
        self._ensure_socket()
        while True:
            topic_bytes, payload = self._socket.recv_multipart()
            yield self._parse(topic_bytes, payload)

    def recv(self, timeout_ms: Optional[int] = None) -> Optional[Tuple[str, Message]]:
        """
        Non-blocking receive (if timeout_ms is 0) or timed receive.

        Returns (zmq_topic, proto_message) or None on timeout.
        """
        self._ensure_socket()
        try:
            if self._socket.poll(timeout=timeout_ms, flags=zmq.POLLIN):
                topic_bytes, payload = self._socket.recv_multipart()
                return self._parse(topic_bytes, payload)
            return None
        except zmq.ZMQError:
            return None

    def _parse(self, topic_bytes: bytes, payload: bytes) -> Tuple[str, Message]:
        topic = topic_bytes.decode('utf-8')

        # Strip prefix/suffix to get the canonical ROS2 topic
        canonical = topic
        if self._topic_prefix and canonical.startswith(self._topic_prefix):
            canonical = canonical[len(self._topic_prefix):]
        if self._topic_suffix and canonical.endswith(self._topic_suffix):
            canonical = canonical[:-len(self._topic_suffix)]

        ros2_type = zmq_topic_to_ros2_type(canonical)

        proto_cls = self._registry.get_proto_class(ros2_type)
        if proto_cls is None:
            raise ValueError(
                f"Unknown proto type for topic '{topic}' (ROS2 type: {ros2_type})"
            )

        msg: Message = proto_cls()
        msg.ParseFromString(payload)
        return topic, msg
