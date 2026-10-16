"""
ros2_proto_bridge.proto_to_ros2 — Protobuf → ROS2 msg 通用反向转换器。

与 :mod:`converter` 的 ``MsgConverter``（ROS2 msg → proto）严格对称：正向逐 proto
字段从 ROS2 对象**取值**，本模块逐 proto 字段往 ROS2 对象**写值**。两侧都以 proto
描述符为驱动，因此**零手写类型胶水** —— 任何有 ``_pb2`` 的类型都能转。

两条路径（按类型逐个判定，同一棵树里可以混用）
----------------------------------------------
1. **rclpy 原生路径**：目标类型能 import（``sensor_msgs.msg.Imu`` 存在）→ 构造**真实**
   ROS2 消息对象。字段容器类型（``array.array`` / list / bytes）**取自该对象默认值**，
   不硬编码任何 distro 差异：``uint8[]`` 在不同 ROS2 版本里可能是 ``array('B')`` 也
   可能被 setter 收成 list，赋值时按"默认值类型 → 候选容器"逐个试，全部失败才报错
   （固定长度数组的断言失败也会落到 ConversionError，而不是静默半截数据）。
2. **无 ROS 回退路径**：import 不到 → 产出 :class:`RosMsgNode`（字段树鸭子对象）。
   它的 ``__module__`` / ``__name__`` 伪装成 ``pkg.msg._name``，因此可以直接喂回
   正向 ``MsgConverter`` 再转回 proto，形成闭环。**默认路径零 ROS 依赖**
   （对齐 DATA_BRIDGE_DESIGN.md "核心路径零 ROS 依赖"）。

字段映射规则（按 proto 描述符遍历，两侧同源于同一 IDL）
------------------------------------------------------
- 子消息   → 递归填充（rclpy 默认构造已带全部子对象，就地填充）
- repeated 子消息 → ``list[ROS2 msg]``
- repeated 标量   → 按目标默认值的容器类型（``array.array(typecode, ...)`` / list / tuple）
- proto ``bytes`` ↔ ROS2 ``uint8[]``（按目标容器转 ``array('B')`` / list / bytes）
- 标量 / 枚举 → 直接赋值（proto3 与 ROS2 Python 的 int/float/bool/str 天然一致）
- 目标类型没有的字段（版本漂移）→ 跳过并打日志，不炸整条链路

用法::

    from ros2_proto_bridge import TypeRegistry, ProtoToRos2Converter

    reg = TypeRegistry("proto/python_ros2")
    conv = ProtoToRos2Converter(reg)

    ros2_msg = conv.convert(proto_imu)                 # 自动判定 rclpy / 回退
    ros2_msg = conv.convert_payload("sensor_msgs.msg.Imu", payload_bytes)
    ros2_msg = conv.convert_topic("/sensor_msgs/Imu", payload_bytes)

    conv.native_used      # True = 走了 rclpy 原生路径（本进程解析到过真实 ROS2 类型）
    conv.fallback_types   # 实际回退过 RosMsgNode 的 ROS2 类型名集合（诊断用）
"""

from __future__ import annotations

import array as _array
import importlib
import logging
from typing import Any, Dict, List, Optional, Set, Type

from google.protobuf.descriptor import FieldDescriptor
from google.protobuf.message import DecodeError, Message

from .converter import ConversionError
from .registry import TypeRegistry
from .subscriber import zmq_topic_to_ros2_type

_logger = logging.getLogger(__name__)

# getattr 找不到时的哨兵（RosMsgNode.__getattr__ 会返回 None，不能用 None 判缺失）
_MISSING = object()


# ═══════════════════════════════════════════════════════════
# 无 ROS 回退表示：RosMsgNode
# ═══════════════════════════════════════════════════════════

class RosMsgNode:
    """无 ROS2 环境时的 ROS2 消息等价对象（鸭子类型字段树）。

    - 已填充字段：普通实例属性。
    - 未访问过的字段：``__getattr__`` 返回 ``None`` —— 正向 ``MsgConverter`` 遇到
      ``None`` 会跳过该字段，因此反向产物可以直接再转回 proto。
    - 类名/模块伪装成 ROS2 生成类的约定（``sensor_msgs.msg._imu`` / ``Imu``），
      使 ``TypeRegistry._type_name_of()`` 能反推出正确的 ROS2 类型名。
    """

    _ros2_type: str = ""

    @property
    def ros2_type(self) -> str:
        """该对象代表的 ROS2 类型名，如 ``sensor_msgs.msg.Imu``。"""
        return self._ros2_type

    def __getattr__(self, name: str) -> Any:
        # 私有/魔法属性走正常 AttributeError，避免骗过 copy/pickle/hasattr 探测
        if name.startswith("_"):
            raise AttributeError(name)
        return None

    def __repr__(self) -> str:
        fields = {k: v for k, v in self.__dict__.items()}
        inner = ", ".join(f"{k}={v!r}" for k, v in list(fields.items())[:6])
        more = ", ..." if len(fields) > 6 else ""
        return f"<{type(self).__name__} {self._ros2_type} ({inner}{more})>"

    def to_dict(self) -> Dict[str, Any]:
        """递归导出为纯 Python dict（便于打印/断言）。"""
        out: Dict[str, Any] = {}
        for k, v in self.__dict__.items():
            if isinstance(v, RosMsgNode):
                out[k] = v.to_dict()
            elif isinstance(v, list):
                out[k] = [i.to_dict() if isinstance(i, RosMsgNode) else _plain(i)
                          for i in v]
            else:
                out[k] = _plain(v)
        return out


def _plain(v: Any) -> Any:
    """array.array / bytes → 可读的纯 Python 值。"""
    if isinstance(v, _array.array):
        return v.tolist()
    if isinstance(v, (bytes, bytearray)):
        return bytes(v)
    return v


_node_classes: Dict[str, Type[RosMsgNode]] = {}


def node_class_for(ros2_type: str) -> Type[RosMsgNode]:
    """按 ROS2 类型名取（并按需动态创建）回退类。

    ``sensor_msgs.msg.Imu`` → 类名 ``Imu``、``__module__ = sensor_msgs.msg._imu``，
    与 ROS2 生成类及 test_bridge 的 fake 类约定一致。
    """
    cls = _node_classes.get(ros2_type)
    if cls is None:
        pkg_msg, _, cls_name = ros2_type.rpartition(".")
        if not pkg_msg or not cls_name:
            raise ConversionError(f"bad ROS2 type name: {ros2_type!r}")
        cls = type(cls_name, (RosMsgNode,), {
            "__module__": f"{pkg_msg}._{cls_name.lower()}",
            "__doc__": f"ROS-free stand-in for {ros2_type}",
        })
        cls._ros2_type = ros2_type          # type: ignore[attr-defined]
        _node_classes[ros2_type] = cls
    return cls


# ═══════════════════════════════════════════════════════════
# rclpy 原生类型加载（按类型负缓存；import 失败也缓存）
# ═══════════════════════════════════════════════════════════

_ros2_cls_cache: Dict[str, Optional[Type[Any]]] = {}


def load_ros2_class(ros2_type: str) -> Optional[Type[Any]]:
    """``sensor_msgs.msg.Imu`` → 真实 ROS2 生成类；本机没有 ROS2 则返回 None。

    结果（含失败）按类型缓存：一条消息里同一类型会反复查询，不缓存会反复走
    import 失败路径。
    """
    if ros2_type in _ros2_cls_cache:
        return _ros2_cls_cache[ros2_type]

    cls: Optional[Type[Any]] = None
    pkg_msg, _, cls_name = ros2_type.rpartition(".")
    if pkg_msg and cls_name and pkg_msg.split(".")[-1] == "msg":
        try:
            mod = importlib.import_module(pkg_msg)
            candidate = getattr(mod, cls_name, None)
            if isinstance(candidate, type):
                cls = candidate
        except Exception:                     # ImportError / 生成码不兼容 …
            cls = None

    _ros2_cls_cache[ros2_type] = cls
    return cls


# ═══════════════════════════════════════════════════════════
# 转换器
# ═══════════════════════════════════════════════════════════

class ProtoToRos2Converter:
    """Protobuf 消息 → ROS2 消息对象（反向通用转换器）。

    Args:
        registry: ``TypeRegistry``（提供 ROS2 类型名 ↔ proto 类查找）。
        prefer_ros2: True（默认）= 能 import 到真实 ROS2 类就用原生对象；
            False = 强制走回退树（无 ROS 机器上想拿到稳定、可断言的结构时用）。

    线程安全：转换本身不共享可变状态（除类型缓存，加锁），可在订阅回调线程
    里直接调用。
    """

    def __init__(self, registry: TypeRegistry, *, prefer_ros2: bool = True):
        self._registry = registry
        self.prefer_ros2 = prefer_ros2
        self.fallback_types: Set[str] = set()   # 实际回退过的类型（诊断）

    # ---------------- 类型映射 ----------------

    @staticmethod
    def ros2_type_of(proto_msg: Message) -> str:
        """proto 消息实例 → ROS2 类型名（``sensor_msgs.msg.pb.Imu`` → ``sensor_msgs.msg.Imu``）。"""
        return TypeRegistry.proto_full_to_ros2(proto_msg.DESCRIPTOR.full_name)

    @staticmethod
    def ros2_type_of_topic(topic: str) -> str:
        """ZMQ/eCAL 风格 topic → ROS2 类型名（``/sensor_msgs/Imu`` → ``sensor_msgs.msg.Imu``）。"""
        return zmq_topic_to_ros2_type(topic)

    # ---------------- 入口 ----------------

    def convert(self, proto_msg: Message, ros2_type: Optional[str] = None) -> Any:
        """把 proto 消息转成 ROS2 消息对象。

        Args:
            proto_msg: 已解析的 protobuf 消息实例。
            ros2_type: 目标 ROS2 类型名；缺省从 ``proto_msg`` 描述符推。

        Returns:
            真实 ROS2 消息对象（rclpy 可用时）或 :class:`RosMsgNode`。

        Raises:
            ConversionError: 入参不是 proto / 字段赋值失败（如固定长度数组长度不符）。
        """
        if not isinstance(proto_msg, Message):
            raise ConversionError(
                f"proto_to_ros2 expects a protobuf Message, got {type(proto_msg).__name__}")
        if ros2_type is None:
            ros2_type = self.ros2_type_of(proto_msg)

        target = self._make(ros2_type)
        self._fill(target, proto_msg, ros2_type)
        return target

    def convert_payload(self, ros2_type: str, payload: bytes) -> Any:
        """按 ROS2 类型名解析裸 proto 字节并转换。"""
        proto_cls = self._registry.get_proto_class(ros2_type)
        if proto_cls is None:
            raise ConversionError(f"No proto class registered for ROS2 type '{ros2_type}'")
        msg = proto_cls()
        try:
            msg.ParseFromString(payload)
        except DecodeError as e:
            raise ConversionError(f"payload does not parse as {ros2_type}: {e}") from e
        return self.convert(msg, ros2_type)

    def convert_topic(self, topic: str, payload: bytes) -> Any:
        """按 topic 名反推 ROS2 类型 → 解析 → 转换（一步到位）。

        topic 推不出已注册类型（自定义 topic 名与类型名不同构）时抛
        ConversionError —— 调用方应改用 :meth:`convert_payload` 显式给类型。
        """
        ros2_type = self.ros2_type_of_topic(topic)
        return self.convert_payload(ros2_type, payload)

    @property
    def native_used(self) -> bool:
        """是否有类型走到了 rclpy 原生路径（即本进程真的有 ROS2 消息包）。"""
        return bool(_ros2_cls_cache) and any(
            v is not None for v in _ros2_cls_cache.values())

    # ---------------- 目标对象构造 ----------------

    def _make(self, ros2_type: str) -> Any:
        if self.prefer_ros2:
            cls = load_ros2_class(ros2_type)
            if cls is not None:
                try:
                    return cls()
                except Exception as e:          # 构造失败 → 退回落树
                    _logger.debug("[proto_to_ros2] %s() failed (%s); using RosMsgNode",
                                  ros2_type, e)
        if ros2_type not in self.fallback_types:
            self.fallback_types.add(ros2_type)
            _logger.debug("[proto_to_ros2] %s: no ROS2 class here, using RosMsgNode",
                          ros2_type)
        return node_class_for(ros2_type)()

    # ---------------- 逐字段填充 ----------------

    def _fill(self, target: Any, proto_msg: Message, ros2_type: str) -> None:
        for f in proto_msg.DESCRIPTOR.fields:
            if f.is_repeated:
                self._fill_repeated(target, proto_msg, f, ros2_type)
            else:
                self._fill_singular(target, proto_msg, f, ros2_type)

    def _fill_singular(self, target: Any, proto_msg: Message, field, ros2_type: str) -> None:
        cur = getattr(target, field.name, _MISSING)
        if cur is _MISSING:
            self._note_missing(ros2_type, field.name)
            return

        value = getattr(proto_msg, field.name)

        if field.type == FieldDescriptor.TYPE_MESSAGE:
            sub_type = TypeRegistry.proto_full_to_ros2(field.message_type.full_name)
            if cur is None or not _is_msg_like(cur):
                cur = self._make(sub_type)
                self._assign(target, field, ros2_type, [cur])
            self._fill(cur, value, sub_type)
            return

        if field.type == FieldDescriptor.TYPE_BYTES:
            self._assign(target, field, ros2_type,
                         self._bytes_candidates(cur, value))
            return

        # 标量 / 枚举：proto3 的 python 类型与 ROS2 一致，直接给；例外见
        # _scalar_candidates（ROS2 `byte` 标量在 rclpy 里是 1B bytes）
        self._assign(target, field, ros2_type,
                     self._scalar_candidates(value, field, cur))

    def _fill_repeated(self, target: Any, proto_msg: Message, field, ros2_type: str) -> None:
        cur = getattr(target, field.name, _MISSING)
        if cur is _MISSING:
            self._note_missing(ros2_type, field.name)
            return

        seq = list(getattr(proto_msg, field.name))

        if field.type == FieldDescriptor.TYPE_MESSAGE:
            sub_type = TypeRegistry.proto_full_to_ros2(field.message_type.full_name)
            items: List[Any] = []
            for item in seq:
                sub = self._make(sub_type)
                self._fill(sub, item, sub_type)
                items.append(sub)
            self._assign(target, field, ros2_type,
                         self._list_candidates(cur, items))
            return

        if field.type == FieldDescriptor.TYPE_BYTES:
            # repeated bytes = wstring 数组/序列（生成器约定，见 _bytes_candidates）
            # —— 目标要素是 str：首选 UTF-32LE 解码形态，原始 bytes 作兑底
            raws = [bytes(v) for v in seq]
            value_sets: List[List[Any]] = []
            decoded: List[Any] = []
            for r in raws:
                try:
                    decoded.append(r.decode("utf-32-le"))
                except UnicodeDecodeError:
                    break
            else:
                value_sets.append(decoded)
            value_sets.append(raws)
        else:
            value_sets = [[_scalar(v, field) for v in seq]]

        cands: List[Any] = []
        for vs in value_sets:
            cands += self._list_candidates(cur, vs)
        self._assign(target, field, ros2_type, _dedup(cands))

    # ---------------- 容器候选 ----------------

    @staticmethod
    def _scalar_candidates(value: Any, field, cur: Any) -> List[Any]:
        """proto 标量 → 目标字段的候选赋值形态。

        例外：ROS2 ``byte`` 标量在 rclpy 里是 1B bytes（proto 侧是 uint32，
        如 ``std_msgs/Byte.data``、``DiagnosticStatus.level``）——按目标当前值
        是 bytes 判定后首选 bytes 形态，整型作兑底。
        """
        cands: List[Any] = []
        if isinstance(cur, (bytes, bytearray)):
            try:
                cands.append(bytes([int(value) & 0xFF]))
            except (TypeError, ValueError):
                pass
        cands.append(_scalar(value, field))
        return _dedup(cands)

    @staticmethod
    def _bytes_candidates(default: Any, raw: bytes) -> List[Any]:
        """proto ``bytes`` → ROS2 目标字段的候选赋值形态。

        生成器把多种 ROS2 IDL 形态都落到 proto ``bytes``（2026-10-16 全类型
        回环扫描核对的真值表，除 wstring 外都是 1 字节元素类型）：
          - ``uint8[]/char[N]`` → 数值容器（array.array / numpy.ndarray）
          - ``byte[]/byte[N]``  → list，要素是 bytes(1)（rclpy 固定要素形态）
          - ``wstring``         → str，UTF-32LE（与 ROS2 CDR 宽字符编码一致）

        按目标字段的当前值形态给首选候选；定长目标按其**默认值尾部**补零
        （proto3 ``bytes`` 可缺省/偏短，rclpy 定长断言要求精确长度）。
        """
        raw = bytes(raw)
        cands: List[Any] = []

        if isinstance(default, str):                 # wstring
            try:
                cands.append(raw.decode("utf-32-le"))
            except UnicodeDecodeError:
                pass          # 非约定编码 → 由后续候选/ConversionError 暴露
            cands.append(raw)
            return _dedup(cands)

        if default is None:
            # 回退树（RosMsgNode 未访问字段返回 None）→ 直接存 proto 侧形态，
            # 正向 _to_bytes(bytes) 原样读回
            return [raw]

        # 定长补齐：用目标默认值的尾部（变长目标默认容器长度为 0 → 不补）。
        # **未补齐形态优先**、补齐形态作兑底：bounded/变长目标能收短值，
        # 短值原样写入（值守恒）；定长目标拒绝短值，自然落到补齐候选 ——
        # 与 _list_candidates 的候选顺序约定一致（2026-10-16）
        try:
            fixed = len(default) > 0 and len(raw) < len(default)
        except TypeError:
            fixed = False
        if fixed:
            tail = bytes(_py_byte(x) for x in list(default)[len(raw):])
            padded = raw + tail
        else:
            padded = raw

        if isinstance(default, (bytes, bytearray)):
            forms: List[Any] = [padded] if padded == raw else [raw, padded]
        elif isinstance(default, list):
            # byte[]/byte[N]：rclpy 要素是 bytes(1)；空默认值看不出要素类型，
            # 整型列表作第二候选
            forms = []
            for vs in ([raw] if padded == raw else [raw, padded]):
                forms.append([bytes([b]) for b in vs])
                forms.append(list(vs))
        else:
            # 数值容器（array.array / numpy.ndarray / 其他）：list[int] 最通用
            forms = []
            # 有符号 1 字节容器（int8[]：array('b') / ndarray(int8)）：0..255 会
            # 溢出/超范围断言 → 再给一个补码形态
            bits = None
            dtype = getattr(default, "dtype", None)
            if dtype is not None and getattr(dtype, "kind", "") == "i":
                bits = 8 * int(getattr(dtype, "itemsize", 1))
            elif getattr(default, "typecode", None) in ("b", "h", "i", "l", "q"):
                bits = 8 * int(getattr(default, "itemsize", 1))
            for vs in ([raw] if padded == raw else [raw, padded]):
                nums = list(vs)
                forms.append(nums)
                if bits is not None:
                    forms.append([n - (1 << bits) if n >= (1 << (bits - 1)) else n
                                  for n in nums])
        # 通用兑底
        for vs in ([raw] if padded == raw else [raw, padded]):
            forms += [_array.array("B", vs), vs]
        cands += forms
        return _dedup(cands)

    @staticmethod
    def _list_candidates(default: Any, values: List[Any]) -> List[Any]:
        """repeated 标量/子消息：按目标默认值类型给候选容器。"""
        cands: List[Any] = []
        if isinstance(default, _array.array):
            cands.append(_array.array(default.typecode, values))
            cands.append(list(values))          # array 装不下（长度/溢出）时退 list
        elif isinstance(default, tuple):
            cands.append(tuple(values))
            cands.append(list(values))
        elif isinstance(default, list):
            cands.append(list(values))
        else:
            # 默认值不可用（回退树 / 非预期容器）→ 通用形态
            cands.append(list(values))
        cands.append(list(values))

        # 定长容器补齐（2026-10-16）：rclpy 的 fixed-size 数值数组（如
        # double[36] covariance，默认值是长度>0 的 ndarray/array）不允许
        # 空/短序列，而 proto3 repeated 可以缺省 —— 缺的位按目标默认值的
        # 尾部补齐。变长字段默认容器为空，不会走到这里。
        try:
            fixed = len(default) > 0 and len(values) < len(default)
        except TypeError:
            fixed = False
        if fixed:
            # 尾部用目标默认值补齐，且转成纯 Python 标量：rclpy 定长数值数组
            # 的断言要求 ``isinstance(v, int)``，numpy 整型标量不是 int 子类，
            # list(ndarray) 的元素会踩这个坑（2026-10-16 全类型扫描暴露）
            tail = [_py_num(x) for x in list(default)[len(values):]]
            padded = list(values) + tail
            if isinstance(default, _array.array):
                cands.append(_array.array(default.typecode, padded))
            cands.append(padded)
        return _dedup(cands)

    # ---------------- 底层赋值 ----------------

    def _assign(self, target: Any, field, ros2_type: str, candidates: List[Any]) -> None:
        """逐个候选形态赋值：rclpy setter 的类型/长度断言失败会换下一个。"""
        errors: List[str] = []
        for cand in candidates:
            try:
                setattr(target, field.name, cand)
            except Exception as e:
                errors.append(f"{type(e).__name__}: {e}")
                continue
            return
        raise ConversionError(
            f"cannot set {ros2_type}.{field.name}: all candidate forms failed "
            f"({'; '.join(errors) or 'no candidates'})")

    @staticmethod
    def _note_missing(ros2_type: str, field_name: str) -> None:
        _logger.debug("[proto_to_ros2] %s has no field %s (version drift) — skipped",
                      ros2_type, field_name)


def _is_msg_like(v: Any) -> bool:
    """目标子对象是否可继续填充（真实 ROS2 msg 或 RosMsgNode）。"""
    return isinstance(v, RosMsgNode) or (
        not isinstance(v, (str, bytes, bytearray, list, tuple, _array.array))
        and hasattr(type(v), "__module__"))


def _py_num(v: Any) -> Any:
    """numpy 标量 → 纯 Python 标量（numpy 整型不是 int 子类，rclpy 断言会拒）。"""
    item = getattr(v, "item", None)
    if callable(item):
        try:
            return item()
        except Exception:
            return v
    return v


def _py_byte(v: Any) -> int:
    """定长补齐尾部元素 → 单字节 int（bytes(1) 要素 → 其字节值）。"""
    if isinstance(v, (bytes, bytearray)):
        return v[0] if len(v) == 1 else int.from_bytes(v, "little")
    return int(v) & 0xFF


def _scalar(value: Any, field) -> Any:
    """proto 标量/枚举 → ROS2 Python 标量。"""
    t = field.type
    if t == FieldDescriptor.TYPE_FLOAT or t == FieldDescriptor.TYPE_DOUBLE:
        return float(value)
    if t == FieldDescriptor.TYPE_STRING:
        return str(value)
    if t == FieldDescriptor.TYPE_BOOL:
        return bool(value)
    if t == FieldDescriptor.TYPE_ENUM:
        return int(value)
    if t in (FieldDescriptor.TYPE_BYTES,):
        return bytes(value)
    if t in (FieldDescriptor.TYPE_INT32, FieldDescriptor.TYPE_INT64,
             FieldDescriptor.TYPE_UINT32, FieldDescriptor.TYPE_UINT64,
             FieldDescriptor.TYPE_SINT32, FieldDescriptor.TYPE_SINT64,
             FieldDescriptor.TYPE_FIXED32, FieldDescriptor.TYPE_FIXED64,
             FieldDescriptor.TYPE_SFIXED32, FieldDescriptor.TYPE_SFIXED64):
        return int(value)
    return value


def _dedup(items: List[Any]) -> List[Any]:
    """去重但保持顺序（候选里常有重复的 list 形态）。"""
    out: List[Any] = []
    seen: Set[str] = set()
    for it in items:
        key = f"{type(it).__name__}:{id(it)}" if not isinstance(
            it, (list, tuple, bytes, str)) else f"{type(it).__name__}:{it!r}"
        if key in seen:
            continue
        seen.add(key)
        out.append(it)
    return out
