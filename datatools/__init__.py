"""
datatools — 跨平台数据解析库。

读取 MCAP / rosbag2 / ROS1 bag，将 ROS2 CDR / ROS1 消息转换为 Protobuf。
播放与传输由 C++ 侧 datatools_cpp_play 承担。

用法::

    from datatools.context import Context, Config
    ctx = Context.from_config(Config(source_path="data.mcap"))
    topics = ctx.discover_topics()
"""

__version__ = "0.2.0"

from datatools.context import Context, Config

__all__ = ["Context", "Config", "__version__"]
