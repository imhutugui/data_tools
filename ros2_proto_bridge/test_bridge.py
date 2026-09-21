"""
Test registry + converter against the actual proto-generated Python modules
without requiring ROS2 to be installed.

We construct "fake" ROS2-like objects whose field names match the proto
field names and verify the converter produces correctly populated protos.
"""

import importlib
import os
import sys
from pathlib import Path
from unittest.mock import MagicMock

# Ensure we can import the ros2_proto_bridge package
BRIDGE_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(BRIDGE_DIR))

from ros2_proto_bridge import TypeRegistry, MsgConverter, ConversionError

PROTO_DIR = Path(__file__).resolve().parent.parent / "proto" / "python_ros2"
PROTO_DIR = str(PROTO_DIR.resolve())


def make_fake_ros2_obj(type_name: str, fields: dict):
    """
    Create a simple object whose __class__.__module__ and attributes
    mimic a ROS2 msg instance.

    *type_name* example: "sensor_msgs.msg.Imu"
    *fields*: dict of field_name → value
    """
    parts = type_name.rsplit('.', 2)
    pkg = '.'.join(parts[:2])
    cls_name = parts[-1]

    class FakeMsg:
        pass

    # Mimic ROS2 module convention: sensor_msgs.msg._imu
    FakeMsg.__module__ = pkg + f"._{cls_name.lower()}"
    FakeMsg.__name__ = cls_name

    obj = FakeMsg()
    for k, v in fields.items():
        setattr(obj, k, v)
    return obj


def test_registry_discovery():
    print("=== Test: TypeRegistry discovery ===")
    reg = TypeRegistry(PROTO_DIR)
    print(f"  Discovered {reg.type_count} proto types")

    # Spot-check well-known types
    for t in [
        "sensor_msgs.msg.Imu",
        "sensor_msgs.msg.PointCloud2",
        "sensor_msgs.msg.LaserScan",
        "nav_msgs.msg.Odometry",
        "nav_msgs.msg.Path",
        "geometry_msgs.msg.PoseStamped",
        "geometry_msgs.msg.TransformStamped",
        "std_msgs.msg.Header",
    ]:
        cls = reg.get_proto_class(t)
        status = "✓" if cls else "✗"
        print(f"  {status} {t} → {cls.DESCRIPTOR.full_name if cls else 'NOT FOUND'}")

    assert reg.get_proto_class("sensor_msgs.msg.Imu") is not None
    assert reg.get_proto_class("std_msgs.msg.Header") is not None
    print("  ✅ All spot-checks passed\n")


def test_convert_simple_types():
    print("=== Test: Convert simple scalar types ===")

    reg = TypeRegistry(PROTO_DIR)
    conv = MsgConverter(reg)

    # --- std_msgs/Header ---
    fake_time = make_fake_ros2_obj("builtin_interfaces.msg.Time", {"sec": 1234, "nanosec": 567890})
    fake_header = make_fake_ros2_obj("std_msgs.msg.Header", {
        "stamp": fake_time,
        "frame_id": "base_link",
    })

    proto = conv.convert(fake_header)
    print(f"  Header: sec={proto.stamp.sec}, nanosec={proto.stamp.nanosec}, frame_id={proto.frame_id}")
    assert proto.stamp.sec == 1234
    assert proto.stamp.nanosec == 567890
    assert proto.frame_id == "base_link"
    print("  ✅ Header conversion OK\n")


def test_convert_imu():
    print("=== Test: Convert sensor_msgs/Imu ===")

    reg = TypeRegistry(PROTO_DIR)
    conv = MsgConverter(reg)

    quat_cls = reg.get_proto_class("geometry_msgs.msg.Quaternion")
    print(f"  Quaternion proto class: {quat_cls}")
    vec3_cls = reg.get_proto_class("geometry_msgs.msg.Vector3")
    print(f"  Vector3 proto class: {vec3_cls}")

    # Use real proto objects for nested messages — the converter recurses
    # into sub-messages. Since we mock the ROS2 object, the converter will
    # try getattr(ros2_obj, field_name).  If the mock's attribute is another
    # mock, the converter will recurse.
    fake_time = make_fake_ros2_obj("builtin_interfaces.msg.Time", {"sec": 100, "nanosec": 500000})
    fake_header = make_fake_ros2_obj("std_msgs.msg.Header", {
        "stamp": fake_time,
        "frame_id": "imu_link",
    })
    fake_quat = make_fake_ros2_obj("geometry_msgs.msg.Quaternion", {
        "x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0,
    })
    fake_vec_av = make_fake_ros2_obj("geometry_msgs.msg.Vector3", {
        "x": 0.01, "y": 0.02, "z": 0.03,
    })
    fake_vec_la = make_fake_ros2_obj("geometry_msgs.msg.Vector3", {
        "x": 9.81, "y": 0.0, "z": 0.0,
    })

    fake_imu = make_fake_ros2_obj("sensor_msgs.msg.Imu", {
        "header": fake_header,
        "orientation": fake_quat,
        "orientation_covariance": [0.01] * 9,
        "angular_velocity": fake_vec_av,
        "angular_velocity_covariance": [0.001] * 9,
        "linear_acceleration": fake_vec_la,
        "linear_acceleration_covariance": [0.0001] * 9,
    })

    proto = conv.convert(fake_imu)
    print(f"  IMU: header.frame_id={proto.header.frame_id}")
    print(f"       orientation.w={proto.orientation.w}")
    print(f"       angular_velocity.x={proto.angular_velocity.x}")
    print(f"       linear_acceleration.x={proto.linear_acceleration.x}")
    print(f"       orientation_covariance[0]={proto.orientation_covariance[0]}")

    assert proto.header.frame_id == "imu_link"
    assert proto.orientation.w == 1.0
    assert abs(proto.angular_velocity.x - 0.01) < 0.001
    assert abs(proto.linear_acceleration.x - 9.81) < 0.001
    assert len(proto.orientation_covariance) == 9
    print("  ✅ IMU conversion OK\n")


def test_convert_navsatfix():
    print("=== Test: Convert sensor_msgs/NavSatFix ===")

    reg = TypeRegistry(PROTO_DIR)
    conv = MsgConverter(reg)

    fake_time = make_fake_ros2_obj("builtin_interfaces.msg.Time", {"sec": 2000, "nanosec": 0})
    fake_header = make_fake_ros2_obj("std_msgs.msg.Header", {
        "stamp": fake_time, "frame_id": "gps",
    })
    fake_status = make_fake_ros2_obj("sensor_msgs.msg.NavSatStatus", {
        "status": 0, "service": 1,
    })

    fake_nav = make_fake_ros2_obj("sensor_msgs.msg.NavSatFix", {
        "header": fake_header,
        "status": fake_status,
        "latitude": 39.9042,
        "longitude": 116.4074,
        "altitude": 50.0,
        "position_covariance": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        "position_covariance_type": 1,
    })

    proto = conv.convert(fake_nav)
    print(f"  NavSatFix: lat={proto.latitude}, lon={proto.longitude}, alt={proto.altitude}")
    print(f"             status.service={proto.status.service}, cov_type={proto.position_covariance_type}")
    assert abs(proto.latitude - 39.9042) < 0.0001
    assert abs(proto.longitude - 116.4074) < 0.0001
    assert abs(proto.altitude - 50.0) < 0.001
    assert proto.status.service == 1
    assert proto.position_covariance_type == 1
    print("  ✅ NavSatFix conversion OK\n")


def test_convert_pointcloud2():
    print("=== Test: Convert sensor_msgs/PointCloud2 ===")

    reg = TypeRegistry(PROTO_DIR)
    conv = MsgConverter(reg)

    fake_time = make_fake_ros2_obj("builtin_interfaces.msg.Time", {"sec": 3000, "nanosec": 0})
    fake_header = make_fake_ros2_obj("std_msgs.msg.Header", {
        "stamp": fake_time, "frame_id": "lidar",
    })

    # PointField: we expect name, offset, datatype, count
    fake_field = make_fake_ros2_obj("sensor_msgs.msg.PointField", {
        "name": "x", "offset": 0, "datatype": 7, "count": 1,
    })

    import struct
    point_data = struct.pack('fff', 1.0, 2.0, 3.0)

    fake_pc2 = make_fake_ros2_obj("sensor_msgs.msg.PointCloud2", {
        "header": fake_header,
        "height": 1,
        "width": 1,
        "fields": [fake_field],
        "is_bigendian": False,
        "point_step": 12,
        "row_step": 12,
        "data": point_data,
        "is_dense": True,
    })

    proto = conv.convert(fake_pc2)
    print(f"  PointCloud2: frame={proto.header.frame_id}, w×h={proto.width}×{proto.height}")
    print(f"               point_step={proto.point_step}, data_len={len(proto.data)}")
    print(f"               fields[0].name={proto.fields[0].name}")
    assert proto.header.frame_id == "lidar"
    assert proto.width == 1 and proto.height == 1
    assert proto.point_step == 12
    assert proto.fields[0].name == "x"
    assert proto.fields[0].datatype == 7
    print("  ✅ PointCloud2 conversion OK\n")


def test_convert_odometry():
    print("=== Test: Convert nav_msgs/Odometry ===")

    reg = TypeRegistry(PROTO_DIR)
    conv = MsgConverter(reg)

    fake_time = make_fake_ros2_obj("builtin_interfaces.msg.Time", {"sec": 4000, "nanosec": 0})
    fake_header = make_fake_ros2_obj("std_msgs.msg.Header", {
        "stamp": fake_time, "frame_id": "odom",
    })

    # Build PoseWithCovariance → Pose → Point + Quaternion
    fake_point = make_fake_ros2_obj("geometry_msgs.msg.Point", {
        "x": 10.0, "y": 20.0, "z": 0.0,
    })
    fake_quat = make_fake_ros2_obj("geometry_msgs.msg.Quaternion", {
        "x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0,
    })
    fake_pose = make_fake_ros2_obj("geometry_msgs.msg.Pose", {
        "position": fake_point, "orientation": fake_quat,
    })
    fake_pose_wc = make_fake_ros2_obj("geometry_msgs.msg.PoseWithCovariance", {
        "pose": fake_pose,
        "covariance": [0.0] * 36,
    })

    # Twist
    fake_vec_lin = make_fake_ros2_obj("geometry_msgs.msg.Vector3", {
        "x": 1.0, "y": 0.0, "z": 0.0,
    })
    fake_vec_ang = make_fake_ros2_obj("geometry_msgs.msg.Vector3", {
        "x": 0.0, "y": 0.0, "z": 0.1,
    })
    fake_twist = make_fake_ros2_obj("geometry_msgs.msg.Twist", {
        "linear": fake_vec_lin, "angular": fake_vec_ang,
    })
    fake_twist_wc = make_fake_ros2_obj("geometry_msgs.msg.TwistWithCovariance", {
        "twist": fake_twist,
        "covariance": [0.0] * 36,
    })

    fake_odom = make_fake_ros2_obj("nav_msgs.msg.Odometry", {
        "header": fake_header,
        "child_frame_id": "base_link",
        "pose": fake_pose_wc,
        "twist": fake_twist_wc,
    })

    proto = conv.convert(fake_odom)
    print(f"  Odometry: frame={proto.header.frame_id}, child={proto.child_frame_id}")
    print(f"            pose.position.x={proto.pose.pose.position.x}")
    print(f"            twist.linear.x={proto.twist.twist.linear.x}")
    print(f"            twist.angular.z={proto.twist.twist.angular.z}")

    assert proto.child_frame_id == "base_link"
    assert proto.pose.pose.position.x == 10.0
    assert proto.twist.twist.linear.x == 1.0
    assert abs(proto.twist.twist.angular.z - 0.1) < 0.001
    print("  ✅ Odometry conversion OK\n")


def test_serialisation():
    print("=== Test: Proto serialisation round-trip ===")

    reg = TypeRegistry(PROTO_DIR)
    conv = MsgConverter(reg)

    fake_time = make_fake_ros2_obj("builtin_interfaces.msg.Time", {"sec": 999, "nanosec": 888})
    fake_header = make_fake_ros2_obj("std_msgs.msg.Header", {
        "stamp": fake_time, "frame_id": "test_frame",
    })

    h = conv.convert(fake_header)
    data = h.SerializeToString()
    print(f"  Serialised Header: {len(data)} bytes")

    # Deserialise
    proto_cls = reg.get_proto_class("std_msgs.msg.Header")
    h2 = proto_cls()
    h2.ParseFromString(data)
    assert h2.stamp.sec == 999
    assert h2.stamp.nanosec == 888
    assert h2.frame_id == "test_frame"
    print("  ✅ Serialisation round-trip OK\n")


def test_topic_name_mapping():
    print("=== Test: Topic name mapping ===")

    from ros2_proto_bridge.publisher import ros2_type_to_zmq_topic
    from ros2_proto_bridge.subscriber import zmq_topic_to_ros2_type

    for ros2_t, zmq_t in [
        ("sensor_msgs.msg.Imu", "/sensor_msgs/Imu"),
        ("nav_msgs.msg.Odometry", "/nav_msgs/Odometry"),
        ("geometry_msgs.msg.PoseStamped", "/geometry_msgs/PoseStamped"),
        ("std_msgs.msg.Header", "/std_msgs/Header"),
        ("fast_lio.msg.Pose6D", "/fast_lio/Pose6D"),
    ]:
        assert ros2_type_to_zmq_topic(ros2_t) == zmq_t, f"{ros2_t} → {zmq_t}"
        assert zmq_topic_to_ros2_type(zmq_t) == ros2_t, f"{zmq_t} → {ros2_t}"
        print(f"  ✓ {ros2_t} ↔ {zmq_t}")

    print("  ✅ Topic mapping round-trip OK\n")


def test_unknown_type():
    print("=== Test: Unknown type raises ConversionError ===")
    reg = TypeRegistry(PROTO_DIR)
    conv = MsgConverter(reg)

    class FakeUnknown:
        pass

    FakeUnknown.__module__ = "nonexistent.msg._weird"
    FakeUnknown.__name__ = "Weird"

    obj = FakeUnknown()
    obj.some_field = 42

    try:
        conv.convert(obj)
        assert False, "Should have raised"
    except ConversionError as e:
        print(f"  Got expected error: {e}")
    print("  ✅ Unknown type correctly rejected\n")


if __name__ == "__main__":
    print("\n" + "=" * 60)
    print(" ros2_proto_bridge — test suite")
    print("=" * 60 + "\n")

    test_registry_discovery()
    test_convert_simple_types()
    test_convert_imu()
    test_convert_navsatfix()
    test_convert_pointcloud2()
    test_convert_odometry()
    test_serialisation()
    test_topic_name_mapping()
    test_unknown_type()

    print("=" * 60)
    print(" All tests passed! ✅")
    print("=" * 60)
