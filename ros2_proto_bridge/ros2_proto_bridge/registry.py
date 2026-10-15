"""
Type Registry: auto-discovers proto Python modules and builds ROS2↔Proto type mappings.

Convention:
  Proto package: sensor_msgs.msg.pb
  ROS2  package: sensor_msgs.msg
  Proto module:  sensor_msgs.msg.Imu_pb2  (file: sensor_msgs/msg/Imu_pb2.py)
  Proto class:   sensor_msgs.msg.pb.Imu   (DESCRIPTOR.full_name)
  ROS2  type:    sensor_msgs.msg.Imu
"""

from __future__ import annotations

import importlib
import os
import sys
from pathlib import Path
from typing import Dict, Optional, Type

from google.protobuf.descriptor import FieldDescriptor
from google.protobuf.message import Message
from google.protobuf import symbol_database

_sym_db = symbol_database.Default()


class TypeRegistry:
    """
    Discovers all protobuf message types under a generated-Python directory
    and builds a bidirectional mapping between ROS2 type names and proto classes.
    """

    def __init__(self, proto_python_dir: str):
        """
        Args:
            proto_python_dir: path to the directory containing generated
                              _pb2.py packages (e.g. .../proto/python_ros2).
        """
        self._proto_dir = Path(proto_python_dir).resolve()
        # ROS2-qualified-name → proto class object
        self._ros2_name_to_proto: Dict[str, Type[Message]] = {}
        # Proto DESCRIPTOR.full_name → proto class object
        self._proto_fullname_to_class: Dict[str, Type[Message]] = {}

        self._discover()

    # ------------------------------------------------------------------
    # Discovery
    # ------------------------------------------------------------------

    def _discover(self) -> None:
        """Walk the proto_python_dir and import every discovered _pb2 module."""
        # Ensure the parent of python_ros2 is on sys.path so intra-package
        # imports (e.g. ``from geometry_msgs.msg import ...``) resolve.
        parent = str(self._proto_dir.parent)
        if parent not in sys.path:
            sys.path.insert(0, parent)

        root = str(self._proto_dir)
        if root not in sys.path:
            sys.path.insert(0, root)

        for dirpath, _dirnames, filenames in os.walk(self._proto_dir):
            for fname in filenames:
                if fname.endswith('_pb2.py') and fname != '__init__.py':
                    rel = os.path.relpath(
                        os.path.join(dirpath, fname), self._proto_dir
                    )
                    # rel e.g.: sensor_msgs/msg/Imu_pb2.py
                    mod_path = rel[:-3].replace(os.sep, '.')  # → sensor_msgs.msg.Imu_pb2
                    try:
                        mod = importlib.import_module(mod_path)
                        self._register_module(mod)
                    except Exception as exc:
                        # Some modules may not be importable on this machine;
                        # skip gracefully.
                        print(f"[ros2_proto_bridge] skip {mod_path}: {exc}")

    def _register_module(self, mod) -> None:
        """Extract every protobuf message class from *mod* and register it."""
        for attr_name in dir(mod):
            attr = getattr(mod, attr_name, None)
            if not isinstance(attr, type):
                continue
            if not issubclass(attr, Message):
                continue
            if attr is Message or not hasattr(attr, 'DESCRIPTOR'):
                continue

            # descriptor.full_name → e.g. "sensor_msgs.msg.pb.Imu"
            full = attr.DESCRIPTOR.full_name
            ros2_name = self.proto_full_to_ros2(full)
            self._ros2_name_to_proto[ros2_name] = attr
            self._proto_fullname_to_class[full] = attr

    @staticmethod
    def proto_full_to_ros2(proto_full_name: str) -> str:
        """
        "sensor_msgs.msg.pb.Imu"  →  "sensor_msgs.msg.Imu"
        "fast_lio.msg.pb.Pose6D"  →  "fast_lio.msg.Pose6D"

        The ".pb" segment sits between the category (msg/srv/action) and the
        message name; we simply remove it.

        公开给反向转换器（proto_to_ros2）用：从 proto 描述符 full_name 推出
        对应 ROS2 类型名。
        """
        parts = proto_full_name.rsplit('.', 1)  # ["sensor_msgs.msg.pb", "Imu"]
        if len(parts) != 2:
            return proto_full_name
        pkg = parts[0].replace('.pb', '')  # → "sensor_msgs.msg"
        return f"{pkg}.{parts[1]}"

    # ------------------------------------------------------------------
    # Public API
    # ------------------------------------------------------------------

    def get_proto_class(self, ros2_type: str) -> Optional[Type[Message]]:
        """
        Look up the proto class for a ROS2 type name.

        Args:
            ros2_type: full-qualified ROS2 type, e.g. "sensor_msgs.msg.Imu".

        Returns:
            The protobuf message class, or None if unknown.
        """
        return self._ros2_name_to_proto.get(ros2_type)

    def get_proto_class_for_msg(self, ros2_msg) -> Optional[Type[Message]]:
        """
        Infer the ROS2 type name from a Python ROS2 msg instance and return
        the matching proto class.

        ros2_msg.__module__ is e.g. "sensor_msgs.msg._imu" → we trim the
        private-looking suffix to recover "sensor_msgs.msg.Imu".
        """
        ros2_type = self._type_name_of(ros2_msg)
        return self.get_proto_class(ros2_type)

    @staticmethod
    def _type_name_of(ros2_msg) -> str:
        mod = ros2_msg.__class__.__module__
        # Strip the trailing "_<name>" component: "sensor_msgs.msg._imu" → "sensor_msgs.msg"
        pkg = '.'.join(mod.split('.')[:-1]) if '.' in mod else mod
        return f"{pkg}.{ros2_msg.__class__.__name__}"

    def get_proto_class_by_fullname(self, proto_full_name: str) -> Optional[Type[Message]]:
        return self._proto_fullname_to_class.get(proto_full_name)

    @property
    def type_count(self) -> int:
        return len(self._ros2_name_to_proto)
