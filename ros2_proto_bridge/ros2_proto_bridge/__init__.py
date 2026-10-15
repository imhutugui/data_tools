"""
ros2_proto_bridge — Runtime ROS2 → Protobuf → ZMQ bridge

Setup::

    python3 -m pip install -e /path/to/ros2_proto_bridge

Quick start (inside a rclpy ROS2 node)::

    from ros2_proto_bridge import BridgeNode

    bridge = BridgeNode(
        proto_python_dir="/path/to/proto/python_ros2",
        zmq_bind_addr="tcp://*:5555",
    )
    bridge.start()

    # In your subscription callback:
    def imu_callback(self, msg):
        bridge.send(msg)           # → ZMQ topic: /sensor_msgs/Imu
        # bridge.send(msg, topic="/custom/topic")  # override

    bridge.stop()

Standalone (no ROS2 needed — manual type-lookup)::

    from ros2_proto_bridge import TypeRegistry, MsgConverter, ZmqPublisher

    registry  = TypeRegistry("/path/to/proto/python_ros2")
    converter = MsgConverter(registry)
    pub = ZmqPublisher(registry, "tcp://*:5555")
    pub.start()

    # Simulate receiving a ROS2-like object (any object with matching fields)
    from geometry_msgs.msg import Pose
    pose = Pose()
    pose.position.x = 1.0  # … etc.
    # self._fill(proto_pose, pose)

    proto = converter.convert(pose, "geometry_msgs.msg.Pose")
    pub.publish_raw(b"/test/pose", proto.SerializeToString())

Receive side::

    from ros2_proto_bridge import ZmqSubscriber

    sub = ZmqSubscriber(registry, "tcp://localhost:5555")
    sub.subscribe("/sensor_msgs/Imu")
    for topic, proto_msg in sub:
        print(f"[{topic}] {proto_msg}")
"""

from .registry import TypeRegistry
from .converter import MsgConverter, ConversionError
from .publisher import ZmqPublisher, BridgeNode, ros2_type_to_zmq_topic
from .subscriber import ZmqSubscriber
from .proto_to_ros2 import ProtoToRos2Converter, RosMsgNode
from .receive_bridge import ProtoToRos2Bridge

__version__ = "0.1.0"
__all__ = [
    "TypeRegistry",
    "MsgConverter",
    "ConversionError",
    "ZmqPublisher",
    "BridgeNode",
    "ZmqSubscriber",
    "ros2_type_to_zmq_topic",
    # 反向：订阅中间件 proto → ROS2 msg
    "ProtoToRos2Converter",
    "RosMsgNode",
    "ProtoToRos2Bridge",
]
