"""
datatools.transform.proto_fds — proto message ↔ FileDescriptorSet（base64）互转。

为什么需要
----------
Foxglove Studio / WebSocket 消费端拿到的是 ``encoding == "protobuf"`` 的原始字节，
**没有 .proto 文件就无从解码**。协议规定 advertise 时要带
``schema`` 字段 = base64 编码的 ``FileDescriptorSet``（含全部依赖，依赖在前）。

``ConvertedMessage.schema_desc`` 就是这个 base64 串。C++ 侧同样能力在
``datatools_cpp/include/datatools_cpp/proto_schema.hpp``，Python 侧之前一直没做，
导致 ``Context.start()`` 只能把 **schema_name 当 schema_desc 传**（错误用法），
Studio 侧静默拿到一串垃圾 base64。本模块补上 Python 侧的正确实现。

用法::

    from datatools.transform.proto_fds import fds_b64_for, proto_class_for

    cls = proto_class_for("nav_msgs/msg/Odometry")     # -> Odometry 类 or None
    b64 = fds_b64_for(cls)                             # advertise 的 schema 参数
"""

from __future__ import annotations

import base64
import importlib
from typing import Any, Dict, List, Optional

from google.protobuf import descriptor_pb2, message


def normalize_schema_name(schema_name: str) -> str:
    """
    把各种写法的 ROS 类型名规范成 ``<pkg>/msg/<Type>``。

    ``sensor_msgs/Imu``       （ROS1 bag 里的写法）→ ``sensor_msgs/msg/Imu``
    ``sensor_msgs/msg/Imu``   （ROS2 / MCAP 写法） → 原样
    """
    if not schema_name:
        return ""
    name = schema_name.strip().strip("/")
    parts = [p for p in name.split("/") if p]
    if len(parts) == 3:
        return "/".join(parts) if parts[1] == "msg" else name
    if len(parts) == 2:
        return f"{parts[0]}/msg/{parts[1]}"
    return name


def _candidate_modules(type_name: str) -> List[str]:
    """返回该类型可能的 Python module 路径（按尝试顺序）。"""
    parts = [p for p in type_name.split("/") if p]
    if len(parts) != 3:
        return []
    pkg, kind, typ = parts
    if kind != "msg":
        return []                                  # srv / action 不进播放链路
    mod = f"{pkg}.{kind}.{typ}_pb2"
    # datatools.proto.ros2_std 已被注入 sys.path（见 datatools/proto/__init__.py），
    # 所以裸名就能 import；带前缀的写法作为兜底。
    return [mod, f"datatools.proto.ros2_std.{mod}"]


_proto_class_cache: Dict[str, Optional[Any]] = {}


def proto_class_for(type_name: str) -> Optional[Any]:
    """
    按规范类型名拿到 proto message 类。

    Args:
        type_name: 如 ``sensor_msgs/msg/Imu``（会先做 :func:`normalize_schema_name`）

    Returns:
        proto message 类，或 None（该类型没有对应 proto）。
    """
    canonical = normalize_schema_name(type_name)
    if not canonical:
        return None
    if canonical in _proto_class_cache:
        return _proto_class_cache[canonical]

    cls = None
    for mod in _candidate_modules(canonical):
        try:
            module = importlib.import_module(mod)
        except Exception:  # noqa: BLE001  ImportError / 版本校验失败 都算没有
            continue
        name = canonical.rsplit("/", 1)[-1]
        cls = getattr(module, name, None)
        if cls is not None:
            break
        cls = None

    _proto_class_cache[canonical] = cls
    return cls


def build_file_descriptor_set(msg_cls: Any) -> descriptor_pb2.FileDescriptorSet:
    """
    从 message 类构造包含全部依赖的 FileDescriptorSet，**依赖文件排在自己之前**。

    protobuf 要求 FileDescriptorSet 里的依赖必须先出现（否则
    ``Add`` / Studio 侧解析会因找不到依赖而失败）。
    """
    fds = descriptor_pb2.FileDescriptorSet()
    seen: set[str] = set()

    def visit(fd) -> None:
        if fd.name in seen:
            return
        seen.add(fd.name)
        for dep in fd.dependencies:      # 先依赖，后自己
            visit(dep)
        fd.CopyToProto(fds.file.add())

    visit(msg_cls.DESCRIPTOR.file)
    return fds


_fds_cache: Dict[str, str] = {}


def fds_b64_for(msg_cls: Any) -> str:
    """
    返回 advertise 用的 schema 字符串：base64(FileDescriptorSet)。

    结果按 message 全名缓存——每个 topic 都重算一次（含依赖树）没必要，
    而且 ``ws_backend`` 的 advertise 是每个 topic 调一次的。
    """
    key = msg_cls.DESCRIPTOR.full_name
    hit = _fds_cache.get(key)
    if hit is not None:
        return hit
    b64 = base64.b64encode(
        build_file_descriptor_set(msg_cls).SerializeToString()
    ).decode("ascii")
    _fds_cache[key] = b64
    return b64


def decode_message(msg_cls: Any, payload: bytes) -> Optional[message.Message]:
    """安全地把 payload 解析成 message；失败返回 None（不抛异常给主循环）。"""
    try:
        obj = msg_cls()
        obj.ParseFromString(payload)
        return obj
    except Exception:  # noqa: BLE001
        return None
