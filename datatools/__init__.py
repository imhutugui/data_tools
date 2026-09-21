"""
datatools — 跨平台数据读取发布框架

读取 MCAP/rosbag2 文件，将 ROS2 CDR 消息转换为 Protobuf，
通过可插拔中间件后端 (ZMQ / eCAL / WebSocket) 发布给 SLAM/导航算法。

支持两种使用方式：
  1. Context：完整回放流水线（读取 → 转换 → 多后端发布）
  2. Node：ROS 风格节点（create_publisher / create_subscription / create_timer）
"""

__version__ = "0.2.0"

from datatools.context import Context, Config
from datatools.node import Node, Publisher, Subscription

__all__ = ["Context", "Config", "Node", "Publisher", "Subscription", "__version__"]
