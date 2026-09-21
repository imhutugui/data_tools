"""
datatools.proto — Protobuf 生成代码。

包含两套 proto：
  - ros2_std:          标准 ROS2 消息（从 proto/interfaces/proto_from_ros2 生成）
  - standalone_odometry: 项目自定义 LidarFrame/ImuData

import 方式（datatools.proto 导入时自动注入 sys.path）：
  from datatools.proto.ros2_std.sensor_msgs.msg import Imu_pb2
  from datatools.proto.ros2_std.nav_msgs.msg import Odometry_pb2, Path_pb2
  from datatools.proto.ros2_std.sensor_msgs.msg import PointCloud2_pb2, LaserScan_pb2
  from datatools.proto.standalone_odometry.msg import LidarImuData_pb2
"""

from __future__ import annotations

import os
import sys

# 将 datatools/proto 目录加入 sys.path（用于 standalone_odometry 等）
_PROTO_DIR = os.path.dirname(os.path.abspath(__file__))
if _PROTO_DIR not in sys.path:
    sys.path.insert(0, _PROTO_DIR)

# 将 datatools/proto/ros2_std 目录加入 sys.path
# 使 _pb2.py 内部的 "from geometry_msgs.msg import ..." 可正常解析
_ROS2_STD_DIR = os.path.join(_PROTO_DIR, "ros2_std")
if _ROS2_STD_DIR not in sys.path:
    sys.path.insert(0, _ROS2_STD_DIR)

__all__ = []
