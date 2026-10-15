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
import types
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
        """Walk the proto_python_dir and import every discovered _pb2 module.

        ⚠️ 不再往 ``sys.path`` 插路径（2026-10-16 重做）。旧实现把 proto 目录
        插到 ``sys.path[0]``，本地 proto 包于是把系统里**真实的 ROS2 包整个
        遮蔽**：``import sensor_msgs.msg`` 解析到 proto 目录，只有 ``Imu_pb2``
        没有 ``Imu``，``load_ros2_class`` 永远返回 None → 原生 rclpy 路径成
        了死路；反过来若先 import 了真 ROS2，这里又会因真包里没有 ``*_pb2``
        而全部 skip —— 两种顺序互相破坏，必坏一边（本机实测）。

        现在改由 ``_ensure_package`` 在**真实包 ``__path__`` 的末尾追加 proto
        目录**（搜索路径扩展，不换包的身份）：
        - ``sensor_msgs.msg`` 这个名字的持有者仍是真 ROS2 包，``Imu`` 等真实
          类照常可取，``load_ros2_class`` 走原生路径；
        - ``*_pb2`` 子模块在真目录里不存在，import 系统自然落到追加的 proto
          目录 —— 生成码里 ``from pkg.msg import X_pb2`` 的递归依赖与
          descriptor pool 的加载顺序全由标准 import 机制保证（与旧实现靠
          shadow 时的行为一致）；
        - 本机没装对应 ROS2 包时才合成带 proto ``__path__`` 的空包（无 ROS
          机器上的回退分支）。
        """
        targets = []
        for dirpath, _dirnames, filenames in os.walk(self._proto_dir):
            for fname in filenames:
                if fname.endswith('_pb2.py') and fname != '__init__.py':
                    rel = os.path.relpath(
                        os.path.join(dirpath, fname), self._proto_dir
                    )
                    # rel e.g.: sensor_msgs/msg/Imu_pb2.py
                    mod_path = rel[:-3].replace(os.sep, '.')  # → sensor_msgs.msg.Imu_pb2
                    targets.append(mod_path)

        # 预先把**所有**父包一次性就位（真实优先 + 路径扩展）。生成码是跨包
        # 依赖的（Imu_pb2 → std_msgs.msg.Header_pb2 → …），只就位当前模块的
        # 父包会让依赖方的父包还没扩展，报 "cannot import name 'X_pb2'"。
        for mod_path in targets:
            parent_path, _, _child = mod_path.rpartition('.')
            if parent_path:
                self._ensure_package(
                    parent_path,
                    self._proto_dir.joinpath(*parent_path.split('.')))

        for mod_path in targets:
            try:
                mod = importlib.import_module(mod_path)
                self._register_module(mod)
            except Exception as exc:
                # Some modules may not be importable on this machine;
                # skip gracefully.
                print(f"[ros2_proto_bridge] skip {mod_path}: {exc}")

    @staticmethod
    def _ensure_package(dotted: str, hint: Path):
        """确保 ``dotted`` 包存在并返回，且它的 ``__path__`` 能找到 proto 目录。

        真实 ROS2 包优先：能 import 到就用它，只在 ``__path__`` **末尾**追加
        ``hint``（排在真实目录之后，真目录里的同名子模块永远优先，不会被
        proto 版本顶掉）。import 不到（没装 / 装坏了）才按 proto 目录合成
        一个空包 —— 无 ROS2 的机器上 proto 加载不依赖 ROS2 安装状态。
        """
        if dotted in sys.modules:
            pkg = sys.modules[dotted]
        else:
            try:
                # 此时 sys.path 是干净的：能 import 到 = 系统里真实安装的包。
                pkg = importlib.import_module(dotted)
            except Exception:
                # 没装（ModuleNotFoundError）或装坏了都退到合成包 —— 与旧实现
                # “单模块失败只跳过”的兜底精神一致。
                parent_name, _, child = dotted.rpartition('.')
                parent = (TypeRegistry._ensure_package(
                    parent_name, hint.parent) if parent_name else None)
                pkg = types.ModuleType(dotted)
                pkg.__path__ = [str(hint)]          # type: ignore[attr-defined]
                pkg.__package__ = dotted
                sys.modules[dotted] = pkg
                if parent is not None:
                    setattr(parent, child, pkg)
                return pkg
        # 真实包：把 proto 目录追加到搜索路径（幂等），*_pb2 从这里解析
        hint_s = str(hint)
        path = getattr(pkg, '__path__', None)
        if path is not None and hint_s not in list(path):
            pkg.__path__ = [*list(path), hint_s]    # type: ignore[attr-defined]
        return pkg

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
