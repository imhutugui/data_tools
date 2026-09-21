"""Integration test: ZMQ pub/sub round-trip."""

import sys
import threading
import time
from pathlib import Path

import zmq

sys.path.insert(0, str(Path(__file__).resolve().parent))

from ros2_proto_bridge import TypeRegistry, MsgConverter
from ros2_proto_bridge.publisher import ros2_type_to_zmq_topic

PROTO_DIR = str(Path(__file__).resolve().parent.parent / "proto" / "python_ros2")


def test_zmq_roundtrip():
    print("=== Test: ZMQ pub/sub round-trip ===\n")

    reg = TypeRegistry(PROTO_DIR)
    conv = MsgConverter(reg)
    ctx = zmq.Context()

    addr = "tcp://127.0.0.1:5557"

    # --- PUB ---
    pub = ctx.socket(zmq.PUB)
    pub.bind(addr)

    # --- SUB ---
    sub = ctx.socket(zmq.SUB)
    sub.connect(addr)
    sub.setsockopt_string(zmq.SUBSCRIBE, "")
    # Allow sub to connect (PUB-SUB slow-joiner issue)
    time.sleep(0.3)

    from test_bridge import make_fake_ros2_obj

    # 1. Header
    fake_time = make_fake_ros2_obj("builtin_interfaces.msg.Time", {"sec": 1, "nanosec": 0})
    fake_header = make_fake_ros2_obj("std_msgs.msg.Header", {"stamp": fake_time, "frame_id": "map"})
    proto_h = conv.convert(fake_header)
    pub.send_multipart([b"/std_msgs/Header", proto_h.SerializeToString()])
    print("  Published: Header")

    # 2. Imu
    fake_quat = make_fake_ros2_obj("geometry_msgs.msg.Quaternion", {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0})
    fake_vec = make_fake_ros2_obj("geometry_msgs.msg.Vector3", {"x": 0.1, "y": 0.2, "z": 0.3})
    fake_imu = make_fake_ros2_obj("sensor_msgs.msg.Imu", {
        "header": fake_header,
        "orientation": fake_quat,
        "orientation_covariance": [0.01] * 9,
        "angular_velocity": fake_vec,
        "angular_velocity_covariance": [0.001] * 9,
        "linear_acceleration": fake_vec,
        "linear_acceleration_covariance": [0.0001] * 9,
    })
    proto_imu = conv.convert(fake_imu)
    pub.send_multipart([b"/sensor_msgs/Imu", proto_imu.SerializeToString()])
    print("  Published: Imu")

    # 3. Odometry
    fake_point = make_fake_ros2_obj("geometry_msgs.msg.Point", {"x": 1.0, "y": 2.0, "z": 0.0})
    fake_pose = make_fake_ros2_obj("geometry_msgs.msg.Pose", {"position": fake_point, "orientation": fake_quat})
    fake_pose_wc = make_fake_ros2_obj("geometry_msgs.msg.PoseWithCovariance", {"pose": fake_pose, "covariance": [0.0] * 36})
    fake_twist = make_fake_ros2_obj("geometry_msgs.msg.Twist", {"linear": fake_vec, "angular": fake_vec})
    fake_twist_wc = make_fake_ros2_obj("geometry_msgs.msg.TwistWithCovariance", {"twist": fake_twist, "covariance": [0.0] * 36})
    fake_odom = make_fake_ros2_obj("nav_msgs.msg.Odometry", {
        "header": fake_header,
        "child_frame_id": "base_link",
        "pose": fake_pose_wc,
        "twist": fake_twist_wc,
    })
    proto_odom = conv.convert(fake_odom)
    pub.send_multipart([b"/nav_msgs/Odometry", proto_odom.SerializeToString()])
    print("  Published: Odometry")

    # Receive
    received = []
    for _ in range(3):
        topic, payload = sub.recv_multipart()
        topic_str = topic.decode('utf-8')
        proto_cls = reg.get_proto_class(
            topic_str.replace('/', '.msg.', 1).lstrip('/').replace('/', '.')
        )
        # Use the converter's type registry mapping instead
        from ros2_proto_bridge.subscriber import zmq_topic_to_ros2_type
        ros2_type = zmq_topic_to_ros2_type(topic_str)
        proto_cls = reg.get_proto_class(ros2_type)
        msg = proto_cls()
        msg.ParseFromString(payload)
        received.append((topic_str, type(msg).__name__, len(payload)))
        print(f"  Received: [{topic_str}] {type(msg).__name__} ({len(payload)} bytes)")

    pub.close()
    sub.close()
    ctx.term()

    print(f"\n  Total received: {len(received)}")
    assert len(received) == 3, f"Expected 3, got {len(received)}"
    assert received[0][0] == "/std_msgs/Header"
    assert received[1][0] == "/sensor_msgs/Imu"
    assert received[2][0] == "/nav_msgs/Odometry"
    print("  ✅ ZMQ pub/sub round-trip OK")


if __name__ == "__main__":
    print("\n" + "=" * 60)
    print(" ros2_proto_bridge — ZMQ integration test")
    print("=" * 60 + "\n")
    test_zmq_roundtrip()
    print("\n" + "=" * 60)
    print(" ZMQ integration test passed! ✅")
    print("=" * 60)
