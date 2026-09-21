"""
ROS2 msg → Protobuf converter.

Walks the fields of a ROS2 msg object and populates the corresponding proto
message.  Conversion is generic (field-name-driven) — no per-type glue code.
"""

from __future__ import annotations

import collections.abc
from typing import Any, Optional

from google.protobuf.descriptor import FieldDescriptor
from google.protobuf.internal.containers import RepeatedScalarFieldContainer
from google.protobuf.message import Message

from .registry import TypeRegistry

# Map ROS2 float/double arrays (which come as `array.array`) to proto wrappers.
try:
    import array as _array_mod
except ImportError:
    _array_mod = None


class ConversionError(Exception):
    """Raised when a value cannot be converted from ROS2 to proto."""


# ── scalar converters ──────────────────────────────────────────────

def _to_int(v: Any) -> int:
    return int(v)


def _to_float(v: Any) -> float:
    return float(v)


def _to_str(v: Any) -> str:
    return str(v)


def _to_bytes(v: Any) -> bytes:
    if isinstance(v, bytes):
        return v
    if isinstance(v, bytearray):
        return bytes(v)
    # ROS2 uses list[int] for sequences of uint8/byte
    if isinstance(v, (list, tuple)):
        return bytes(v)
    return bytes(v)


# Map cpp_type integer → converter function.
# These integers match FieldDescriptor.CPPTYPE_* constants.
_SCALAR_CONV = {
    FieldDescriptor.CPPTYPE_INT32:   _to_int,
    FieldDescriptor.CPPTYPE_INT64:   _to_int,
    FieldDescriptor.CPPTYPE_UINT32:  _to_int,
    FieldDescriptor.CPPTYPE_UINT64:  _to_int,
    FieldDescriptor.CPPTYPE_FLOAT:   _to_float,
    FieldDescriptor.CPPTYPE_DOUBLE:  _to_float,
    FieldDescriptor.CPPTYPE_BOOL:    bool,
    FieldDescriptor.CPPTYPE_STRING:  _to_str,
}


class MsgConverter:
    """
    Generic converter: ROS2 Python msg → Protobuf Message.

    Usage::

        registry  = TypeRegistry("/path/to/proto/python_ros2")
        converter = MsgConverter(registry)

        proto_msg = converter.convert(ros2_msg)              # auto-detect
        proto_imu = converter.convert(imu, "sensor_msgs.msg.Imu")
    """

    def __init__(self, registry: TypeRegistry):
        self._registry = registry

    def convert(
        self, ros2_msg, ros2_type: Optional[str] = None
    ) -> Message:
        """
        Convert *ros2_msg* to its protobuf equivalent.

        Args:
            ros2_msg: a ROS2 Python message object.
            ros2_type: optional full type name; auto-detected when omitted.

        Returns:
            The populated protobuf Message.

        Raises:
            ConversionError: unknown type or fatal conversion failure.
        """
        if ros2_type is None:
            ros2_type = self._registry._type_name_of(ros2_msg)

        proto_cls = self._registry.get_proto_class(ros2_type)
        if proto_cls is None:
            raise ConversionError(
                f"No proto class registered for ROS2 type '{ros2_type}'"
            )

        proto_msg: Message = proto_cls()
        self._fill(proto_msg, ros2_msg)
        return proto_msg

    # ------------------------------------------------------------------
    # Internal recursive fill
    # ------------------------------------------------------------------

    def _fill(self, proto_msg: Message, ros2_msg) -> None:
        """Walk proto fields and pull the matching values from *ros2_msg*."""
        for field in proto_msg.DESCRIPTOR.fields:
            try:
                ros2_val = getattr(ros2_msg, field.name, None)
            except Exception:
                continue
            if ros2_val is None:
                continue

            if field.is_repeated:
                self._fill_repeated(proto_msg, field, ros2_val)
            else:
                self._fill_singular(proto_msg, field, ros2_val)

    # ---- singular ---------------------------------------------------

    def _fill_singular(self, proto_msg: Message, field, ros2_val: Any) -> None:
        if field.type == FieldDescriptor.TYPE_MESSAGE:
            sub = getattr(proto_msg, field.name)
            if sub is None:
                return
            self._fill(sub, ros2_val)
        elif field.type == FieldDescriptor.TYPE_ENUM:
            setattr(proto_msg, field.name, int(ros2_val))
        elif field.type == FieldDescriptor.TYPE_BYTES:
            setattr(proto_msg, field.name, _to_bytes(ros2_val))
        elif field.type in (
            FieldDescriptor.TYPE_FIXED32, FieldDescriptor.TYPE_SFIXED32,
            FieldDescriptor.TYPE_FIXED64, FieldDescriptor.TYPE_SFIXED64,
        ):
            setattr(proto_msg, field.name, int(ros2_val))
        else:
            conv = _SCALAR_CONV.get(field.cpp_type)
            if conv is None:
                try:
                    setattr(proto_msg, field.name, ros2_val)
                except Exception:
                    pass
                return
            setattr(proto_msg, field.name, conv(ros2_val))

    # ---- repeated ---------------------------------------------------

    def _fill_repeated(self, proto_msg: Message, field, ros2_val: Any) -> None:
        """Fill a proto repeated field from a ROS2 sequence value."""
        seq = self._to_iterable(ros2_val)
        if seq is None:
            return

        target = getattr(proto_msg, field.name)

        if field.type == FieldDescriptor.TYPE_MESSAGE:
            for item in seq:
                if item is None:
                    continue
                sub = target.add()
                self._fill(sub, item)
        elif field.type == FieldDescriptor.TYPE_ENUM:
            for item in seq:
                target.append(int(item))
        elif field.type == FieldDescriptor.TYPE_BYTES:
            for item in seq:
                target.append(_to_bytes(item))
        elif field.type in (
            FieldDescriptor.TYPE_FIXED32, FieldDescriptor.TYPE_SFIXED32,
            FieldDescriptor.TYPE_FIXED64, FieldDescriptor.TYPE_SFIXED64,
        ):
            for item in seq:
                target.append(int(item))
        else:
            conv = _SCALAR_CONV.get(field.cpp_type)
            if conv is not None:
                # Bulk-extend for speed when possible
                if isinstance(target, RepeatedScalarFieldContainer) and conv in (
                    _to_int, _to_float, bool
                ):
                    try:
                        target.extend(conv(v) for v in seq)
                        return
                    except Exception:
                        pass
                for item in seq:
                    target.append(conv(item))
            else:
                for item in seq:
                    try:
                        target.append(item)
                    except Exception:
                        pass

    # ---- utilities --------------------------------------------------

    @staticmethod
    def _to_iterable(val: Any):
        """Normalise ROS2 sequence types into an iterable."""
        if isinstance(val, (list, tuple)):
            return val
        if _array_mod and isinstance(val, _array_mod.array):
            return val.tolist()
        try:
            import numpy as np
            if isinstance(val, np.ndarray):
                return val.tolist()
        except ImportError:
            pass
        if isinstance(val, collections.abc.Iterable) and not isinstance(val, (str, bytes)):
            return list(val)
        return None
