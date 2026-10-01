"""
datatools.transform.converters — 各 ROS2 消息类型的 protobuf 转换器。
"""

from datatools.transform.converters.pointcloud2 import PointCloud2Converter
from datatools.transform.converters.livox_custommsg import LivoxCustomMsgConverter
from datatools.transform.converters.imu import ImuConverter
from datatools.transform.converters.odometry import OdometryConverter
from datatools.transform.converters.path import PathConverter
from datatools.transform.converters.laser_scan import LaserScanConverter
from datatools.transform.converters.generic import GenericRosConverter

__all__ = [
    "PointCloud2Converter",
    "LivoxCustomMsgConverter",
    "ImuConverter",
    "OdometryConverter",
    "PathConverter",
    "LaserScanConverter",
    # 定义驱动的兜底转换器：覆盖上述白名单之外、能解析出 msg 定义的任意类型
    "GenericRosConverter",
]
