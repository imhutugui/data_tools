"""datatools.proto_gen — slam_common 自定义 proto 的 Python 生成代码。

来源：仓库根 proto/slam_common/**（R7，顺序字段号，与 ros2_std 镜像隔离）。
生成：python -m grpc_tools.protoc -Iproto --python_out=datatools/proto_gen ...

import 方式（本包导入时自动注入 sys.path，使 _pb2 内部的
"from slam_common.common.v0 import ..." 解析成功）：
  from datatools.proto_gen.slam_common.slam.v0 import LocalizationService_pb2
"""
from __future__ import annotations

import os
import sys

_GEN_DIR = os.path.dirname(os.path.abspath(__file__))
if _GEN_DIR not in sys.path:
    sys.path.insert(0, _GEN_DIR)
