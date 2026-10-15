"""生成 C++ 夹具：rosbags(Fast-CDR 兼容) 参考字节 → C++ initializer 片段。"""
import numpy
from rosbags.typesys import get_typestore, Stores
ts = get_typestore(Stores.ROS2_HUMBLE)

def hdr(frame, sec=100, ns=200):
    return ts.types['std_msgs/msg/Header'](
        stamp=ts.types['builtin_interfaces/msg/Time'](sec=sec, nanosec=ns),
        frame_id=frame)

def emit(name, typename, msg, notes):
    raw = bytes(ts.serialize_cdr(msg, typename))
    print(f"// {typename} — {notes}")
    print(f"// 共 {len(raw)} 字节（4B 封装头 + {len(raw)-4}B 消息体）")
    print(f"const std::vector<uint8_t> ref_{name} = {{")
    for i in range(0, len(raw), 12):
        print("    " + ", ".join(f"0x{b:02X}" for b in raw[i:i+12]) + ",")
    print("};\n")

T = ts.types
Q = T['geometry_msgs/msg/Quaternion']
V3 = T['geometry_msgs/msg/Vector3']
P = T['geometry_msgs/msg/Point']
Pose = T['geometry_msgs/msg/Pose']

emit("header", "std_msgs/msg/Header",
     T['std_msgs/msg/Header'](stamp=T['builtin_interfaces/msg/Time'](sec=1, nanosec=2), frame_id="abc"),
     "基础：Time 嵌套 + string")

emit("navsatfix", "sensor_msgs/msg/NavSatFix",
     T['sensor_msgs/msg/NavSatFix'](
         header=hdr("gp"),
         status=T['sensor_msgs/msg/NavSatStatus'](status=1, service=3),
         latitude=39.9042, longitude=116.4074, altitude=50.5,
         position_covariance=numpy.array([1,0,0, 0,1,0, 0,0,1], dtype=numpy.float64),
         position_covariance_type=2),
     "★判别用例：frame_id=gp(2字符) → NavSatStatus.int8 落在 body 偏移 15（奇数位）")

emit("imu", "sensor_msgs/msg/Imu",
     T['sensor_msgs/msg/Imu'](
         header=hdr("imu_link", 1700000000, 42),
         orientation=Q(x=0.0, y=0.0, z=0.0, w=1.0),
         orientation_covariance=numpy.array([0.01]*9, dtype=numpy.float64),
         angular_velocity=V3(x=0.01, y=0.02, z=0.03),
         angular_velocity_covariance=numpy.array([0.001]*9, dtype=numpy.float64),
         linear_acceleration=V3(x=9.81, y=0.0, z=0.0),
         linear_acceleration_covariance=numpy.array([0.0001]*9, dtype=numpy.float64)),
     "嵌套 Vector3/Quaternion + 3 组 float64[9]")

emit("odometry", "nav_msgs/msg/Odometry",
     T['nav_msgs/msg/Odometry'](
         header=hdr("odom"), child_frame_id="base_link",
         pose=T['geometry_msgs/msg/PoseWithCovariance'](
             pose=Pose(position=P(x=10.5, y=-3.25, z=0.5), orientation=Q(x=0, y=0, z=0, w=1.0)),
             covariance=numpy.array([0.1]*36, dtype=numpy.float64)),
         twist=T['geometry_msgs/msg/TwistWithCovariance'](
             twist=T['geometry_msgs/msg/Twist'](linear=V3(x=1.0, y=0, z=0), angular=V3(x=0, y=0, z=0.1)),
             covariance=numpy.array([0.2]*36, dtype=numpy.float64))),
     "三层嵌套 + 2×36 float64 covariance（SLAM 主用消息）")

emit("pointcloud2", "sensor_msgs/msg/PointCloud2",
     T['sensor_msgs/msg/PointCloud2'](
         header=hdr("lidar"), height=1, width=2,
         fields=[T['sensor_msgs/msg/PointField'](name="x", offset=0, datatype=7, count=1),
                 T['sensor_msgs/msg/PointField'](name="y", offset=4, datatype=7, count=1),
                 T['sensor_msgs/msg/PointField'](name="i", offset=8, datatype=2, count=1)],
         is_bigendian=False, point_step=12, row_step=24,
         data=numpy.array(range(24), dtype=numpy.uint8), is_dense=True),
     "变长 uint8[] blob + repeated 子消息（含 enum 字段）")

emit("laserscan", "sensor_msgs/msg/LaserScan",
     T['sensor_msgs/msg/LaserScan'](
         header=hdr("scan"), angle_min=-3.14, angle_max=3.14, angle_increment=0.01,
         time_increment=0.001, scan_time=0.02, range_min=0.1, range_max=100.0,
         ranges=numpy.array([1.5, 2.25, 3.125], dtype=numpy.float32),
         intensities=numpy.array([0.5, 0.75], dtype=numpy.float32)),
     "float32 标量 + 变长 float32[]")

emit("path", "nav_msgs/msg/Path",
     T['nav_msgs/msg/Path'](
         header=hdr("map", 7, 8),
         poses=[T['geometry_msgs/msg/PoseStamped'](
                    header=hdr("map", i, 0),
                    pose=Pose(position=P(x=float(i), y=0, z=0), orientation=Q(x=0, y=0, z=0, w=1.0)))
                for i in range(2)]),
     "repeated 子消息（元素内含嵌套 Header）")

emit("tfmessage", "tf2_msgs/msg/TFMessage",
     T['tf2_msgs/msg/TFMessage'](
         transforms=[T['geometry_msgs/msg/TransformStamped'](
             header=hdr("map", 5, 6), child_frame_id="base",
             transform=T['geometry_msgs/msg/Transform'](
                 translation=V3(x=1.5, y=2.5, z=3.5), rotation=Q(x=0, y=0, z=0, w=1.0)))]),
     "repeated TransformStamped + Transform 嵌套")

emit("jointstate", "sensor_msgs/msg/JointState",
     T['sensor_msgs/msg/JointState'](
         header=hdr("robot"), name=["joint_a", "joint_bb"],
         position=numpy.array([1.0, 2.0], dtype=numpy.float64),
         velocity=numpy.array([0.1], dtype=numpy.float64),
         effort=numpy.array([], dtype=numpy.float64)),
     "string[] 序列 + 空 float64[]（count=0）")

# ---- 内嵌 .msg 定义（同一真值来源；本机缺 msg_from_ros2 语料时让用例自足）----
DEFS = [
    ("header", "std_msgs/msg/Header"),
    ("navsatfix", "sensor_msgs/msg/NavSatFix"),
    ("imu", "sensor_msgs/msg/Imu"),
    ("odometry", "nav_msgs/msg/Odometry"),
    ("pointcloud2", "sensor_msgs/msg/PointCloud2"),
    ("laserscan", "sensor_msgs/msg/LaserScan"),
    ("path", "nav_msgs/msg/Path"),
    ("tfmessage", "tf2_msgs/msg/TFMessage"),
    ("jointstate", "sensor_msgs/msg/JointState"),
]
print("// ---- 内嵌 .msg 定义（rosbags ROS2_Humble 语料生成，含依赖段）----")
for name, tn in DEFS:
    txt, _ = ts.generate_msgdef(tn, ros_version=2)
    print(f"constexpr const char* kdef_{name} = R\"====(")
    print(txt.rstrip())
    print(")====\";\n")
