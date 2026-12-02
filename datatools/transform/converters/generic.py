"""
datatools.transform.converters.generic — 定义驱动的通用 ROS → protobuf 转换器。

这是"任意 msg 类型都能自动播放"的实现本体。与其余 6 个手写 converter 的区别：

| 手写 converter (imu/path/...)    | 本通用转换器                          |
|----------------------------------|---------------------------------------|
| 一个类型一个文件，硬编码偏移量    | 由 msg 定义文本驱动，覆盖任意类型       |
| 性能好（可为 PointCloud2 优化）   | 通用路径，未做逐类型优化                |
| 新增类型要写代码                  | 只要有 .msg 定义 + 对应 proto 即可      |

**注册顺序即优先级**：必须在手写 converter **之后**注册，让热点类型先命中；
本 converter 只作为兜底（见 :meth:`ConverterRegistry.register_standard_types`）。

布局来源为什么必须是 msg 定义，而不是 proto descriptor
------------------------------------------------------
rosidl_adapter_proto 把 ROS 类型有损映射到 proto：``uint8``→``uint32``、
``uint32``→``fixed32``、``uint8[]``→``bytes``。反推不出真实位宽，而 CDR 的字节
布局**严格依赖真实位宽**（1 字节 vs 4 字节差一个数量级）。所以：
CDR 由 msg 定义驱动，proto 只提供目标结构（字段名 + 嵌套关系 + repeated 标记）。

ROS1 / ROS2 走两条不同的读法
----------------------------
- ROS2 CDR：有对齐 padding，交给 ``mcap_ros2._cdr.CdrReader``（内部 ``_align``）。
- ROS1：紧凑无对齐，走 :class:`ros1_parser.Ros1Schema` 先解成 dict，再回填 proto。
  （ROS1 Header 有 ``uint32 seq`` 而 ROS2 proto 没有该字段 → 读出来后丢弃，
  **绝不能跳过读取**，否则后续字段全部错位。）

用法::

    from datatools.transform.converters.generic import GenericRosConverter

    conv = GenericRosConverter()
    out = conv.convert("/imu", cdr_bytes, ts_ns, "cdr", schema_text)
"""

from __future__ import annotations

from typing import Any, Dict, List, Optional

from datatools.lpp_log import get_logger
from datatools.transform.base import ConvertedMessage, TopicConverter
from datatools.transform.proto_fds import fds_b64_for, proto_class_for
from datatools.transform.rosmsg_defs import (
    BuiltinDuration,
    BuiltinTime,
    MsgFileIndex,
    RosMsgField,
    TypeTree,
    normalize_ref,
    resolve_type,
)

_logger = get_logger(__name__)

# ROS2 标量 → CdrReader 的方法名前缀（单值与 _array 批量方法同名）
_SCALAR_READER: Dict[str, str] = {
    "bool": "boolean",
    "byte": "uint8",      # ROS2 IDL: byte == octet == uint8
    "char": "uint8",      # ROS2 IDL: char == uint8
    "int8": "int8",
    "uint8": "uint8",
    "int16": "int16",
    "uint16": "uint16",
    "int32": "int32",
    "uint32": "uint32",
    "int64": "int64",
    "uint64": "uint64",
    "float32": "float32",
    "float64": "float64",
}


class GenericRosConverter(TopicConverter):
    """
    由 msg 定义驱动的通用转换器（ROS2 CDR / ROS1 均支持）。

    Args:
        index:            本地 .msg 仓库索引，缺省用进程级共享实例。
        attach_schema:    是否在 ConvertedMessage 里附带 base64 FileDescriptorSet
                          （给 Foxglove / WS 消费端解码用）。默认 True。
        strict:           True 时解析失败抛异常（调试用）；生产保持 False，
                          失败返回 None 让注册表的下一个 converter 或主循环兜底。
    """

    def __init__(
        self,
        index: Optional[MsgFileIndex] = None,
        attach_schema: bool = True,
        strict: bool = False,
    ) -> None:
        self._index = index
        self._attach_schema = attach_schema
        self._strict = strict
        self._cls_cache: Dict[str, Optional[Any]] = {}         # canonical -> proto cls
        self._tree_cache: Dict[tuple, Optional[TypeTree]] = {}  # (canonical, has_inline) -> tree

    # ------------------------------------------------------------------
    # TopicConverter 接口
    # ------------------------------------------------------------------

    def can_convert(self, schema_name: str) -> bool:
        """
        能否转换：有能力解析出类型树 **且** 找得到对应 proto 类。

        注意这里只用 schema_name 判断，不看定义文本——因为定义文本是在
        ``convert()`` 时才随消息带进来的。首次调用会触发一次本地索引加载
        （懒加载，之后纯内存查表）。

        ⚠️ 只表示"有能力"，不代表该 topic 的数据一定合法：坏数据仍在 convert()
        里被兜住并返回 None。
        """
        canonical = normalize_ref(schema_name)
        if not canonical:
            return False
        # 有对应 proto 类就认领。can_convert() 拿不到消息自带的 .msg 定义文本
        # （只有 convert() 才有），所以这里不能靠本地 .msg 仓库的索引做判据：
        # ROS1 bag / 带 ros2msg 的 MCAP 里，本地仓库没有的类型会被误判为
        # "不支持"，整个 topic 被 registry 丢弃。能否真正解析留给 convert()
        # 用消息自带的定义决定（失败返回 None，registry 继续尝试 / 计 skipped）。
        return self._proto_class(canonical) is not None

    def convert(
        self,
        topic: str,
        data: bytes,
        timestamp_ns: int,
        message_encoding: str = "cdr",
        schema_definition: bytes = b"",
        schema_name: str = "",
    ) -> Optional[ConvertedMessage]:
        """
        把一条 ROS2 CDR / ROS1 消息转成对应 protobuf 二进制。

        **整个方法不向外抛异常**：任何解析失败都返回 None，让registry 继续
        尝试下一个 converter（或让主循环计 skipped）。这是播放主循环能长期
        稳定跑的前提——一条坏数据不该让整个回放挂掉。
        """
        lowered = (message_encoding or "").lower()
        if lowered.startswith("protobuf"):
            # 容器里已经是 protobuf（罕见）：原样透传，不再解释
            return self._passthrough(topic, data, timestamp_ns)

        canonical = normalize_ref(schema_name)
        if not canonical:
            return None

        proto_cls = self._proto_class(canonical)
        if proto_cls is None:
            return None

        tree = self._tree(canonical, bool(schema_definition), schema_definition)
        if tree is None:
            return None

        # 结构自检：proto 需要的每个顶层字段，msg 定义里都得有。
        # 这是 ROS1 → ROS2 proto 的**结构性差异检测**：ROS1 的 Imu.msg 是扁平的
        # (seq / time stamp / string frame_id 直接挂在顶层)，而 ROS2 proto 是
        # header{} 嵌套。若不做这一步，会静默产出"前半段对、header 全空"的
        # proto——比直接失败危险得多，因为下游看不出问题。
        if not self._structure_compatible(proto_cls, tree, canonical):
            _logger.debug(
                "[generic] topic='%s' type='%s' 结构与 proto 不兼容（多为 ROS1 扁平 Header "
                "vs ROS2 嵌套 header），跳过", topic, canonical)
            return None

        try:
            if lowered.startswith("ros1"):
                msg = self._from_ros1(canonical, tree, proto_cls, schema_definition, data)
            else:
                msg = self._from_cdr(canonical, tree, proto_cls, data)
        except Exception as exc:                       # noqa: BLE001  兜底 locust
            if self._strict:
                raise
            _logger.warning(
                "[generic] 转换 topic='%s' type='%s' 失败: %s", topic, canonical, exc)
            return None

        if msg is None:
            return None

        return ConvertedMessage(
            topic=topic,
            payload=msg.SerializeToString(),
            timestamp_ns=timestamp_ns,
            schema_desc=fds_b64_for(proto_cls) if self._attach_schema else None,
        )

    # ------------------------------------------------------------------
    # 类型解析（两处缓存：proto 类 + 类型树）
    # ------------------------------------------------------------------

    def _proto_class(self, canonical: str) -> Optional[Any]:
        if canonical not in self._cls_cache:
            self._cls_cache[canonical] = proto_class_for(canonical)
        return self._cls_cache[canonical]

    def _tree(
        self, canonical: str, has_inline: bool, schema_definition: bytes
    ) -> Optional[TypeTree]:
        """
        取类型树。同一类型在有/无内联定义时结构可能不同，所以 key 带上 has_inline。

        MCAP 自带 ros2msg 文本时优先用它（自定义类型本地仓库里没有）；
        db3 没有文本，只能按类型名到本地 .msg 仓库查。
        """
        key = (canonical, has_inline)
        if key in self._tree_cache:
            return self._tree_cache[key]

        tree = None
        if has_inline:
            text = (schema_definition or b"").decode("utf-8", "replace")
            if text:
                tree = resolve_type(canonical, text, index=self._index)
        if tree is None:
            tree = resolve_type(canonical, index=self._index)

        self._tree_cache[key] = tree
        return tree

    @staticmethod
    def _structure_compatible(proto_cls: Any, tree: TypeTree, canonical: str) -> bool:
        """
        proto 的每个顶层字段都必须能在 msg 定义里找到同名项。

        rosidl_adapter_proto 是 1:1 映射，proto 不会凭空多出字段，所以这条判据
        等价于"两边嵌套结构一致"——它是发现 ROS1/ROS2 结构漂移的最便宜手段。
        """
        proto_names = {fd.name for fd in proto_cls.DESCRIPTOR.fields}
        if not proto_names:
            return False
        msg_names = {f.name for f in tree.fields(canonical) if not f.is_constant}
        return proto_names <= msg_names

    # ------------------------------------------------------------------
    # ROS2: CDR → proto（一边读一边填，无中间 dict）
    # ------------------------------------------------------------------

    def _from_cdr(
        self,
        canonical: str,
        tree: TypeTree,
        proto_cls: Any,
        data: bytes,
    ) -> Optional[Any]:
        from mcap_ros2._cdr import CdrReader

        reader = CdrReader(data)
        msg = proto_cls()
        self._fill_message(msg, canonical, tree, reader)
        return msg

    def _fill_message(
        self, obj: Any, type_name: str, tree: TypeTree, r: Any
    ) -> None:
        """按 msg 定义顺序递归填充 proto 对象（顺序 = CDR 布局，不可打乱）。"""
        for f in tree.defs.get(type_name, []):
            self._fill_field(obj, f, tree, r)

    def _fill_field(self, obj: Any, f: RosMsgField, tree: TypeTree, r: Any) -> None:
        if f.is_constant:
            return                                    # 常量不参与序列化

        fd = obj.DESCRIPTOR.fields_by_name.get(f.name)

        # --- 标量 / 字符串 ---
        reader = _SCALAR_READER.get(f.base)
        if reader is not None or f.base == "string":
            n = f.array_len if f.array_len is not None else (
                r.sequence_length() if f.is_array else 1)
            if n == 0:
                values: List[Any] = []
            elif f.is_array:
                values = getattr(r, f"{reader or 'string'}_array")(n)
            else:
                values = [getattr(r, reader or "string")()]
            if fd is None:
                return                                # proto 无此字段 → 丢弃已读字节
            self._assign(obj, fd, values if f.is_array else values[0])
            return

        # --- ROS1 time/duration（CDR 路径下不会出现，防御用）---
        if f.base in ("time", "duration"):
            secs, nsecs = r.int32(), r.uint32()
            if fd is not None:
                sub = self._message_slot(obj, fd)
                if sub is not None:
                    self._set_time_value(sub, secs, nsecs)
            return

        # --- 嵌套消息 / builtin_interfaces Time-Duration ---
        n = f.array_len if f.array_len is not None else (
            r.sequence_length() if f.is_array else 1)
        dep = normalize_ref(f.base, f.pkg)
        if dep not in tree.defs:
            # 依赖缺失 → 后面字段的偏移量必然全错，直接抛错让调用方放弃该类型
            raise KeyError(f"依赖类型 '{dep}' 未解析（字段 '{f.name}'）")

        if fd is None:
            # proto 侧没有这个字段，但字节流里确实有这段 ↓ 仍必须跳过
            for _ in range(n):
                self._skip_message(dep, tree, r)
            return

        if f.is_array:
            slot = getattr(obj, fd.name)
            for _ in range(n):
                self._fill_message(slot.add(), dep, tree, r)
        else:
            sub = self._message_slot(obj, fd)
            if sub is not None:
                self._fill_message(sub, dep, tree, r)

    def _skip_message(self, type_name: str, tree: TypeTree, r: Any) -> None:
        """proto 里不存在的嵌套消息：仍需按定义消耗掉字节。"""
        for f in tree.defs.get(type_name, []):
            if f.is_constant:
                continue
            n = f.array_len if f.array_len is not None else (
                r.sequence_length() if f.is_array else 1)
            reader = _SCALAR_READER.get(f.base)
            if reader is not None or f.base == "string":
                if f.is_array:
                    getattr(r, f"{reader or 'string'}_array")(n)
                else:
                    getattr(r, reader or "string")()
            elif f.base in ("time", "duration"):
                r.int32(); r.uint32()
            else:
                dep = normalize_ref(f.base, f.pkg)
                for _ in range(n):
                    self._skip_message(dep, tree, r)

    # ------------------------------------------------------------------
    # ROS1: Ros1Schema(dict) → proto
    # ------------------------------------------------------------------

    def _from_ros1(
        self,
        canonical: str,
        tree: TypeTree,
        proto_cls: Any,
        schema_definition: bytes,
        data: bytes,
    ) -> Optional[Any]:
        from datatools.transform.ros1_parser import Ros1Schema

        text = (schema_definition or b"").decode("utf-8", "replace")
        if not text:
            return None
        parsed = Ros1Schema(text, root_type=canonical).deserialize(data)
        msg = proto_cls()
        self._fill_from_dict(msg, canonical, tree, parsed)
        return msg

    def _fill_from_dict(
        self, obj: Any, type_name: str, tree: TypeTree, values: Dict[str, Any]
    ) -> None:
        for f in tree.defs.get(type_name, []):
            if f.is_constant:
                continue
            fd = obj.DESCRIPTOR.fields_by_name.get(f.name)
            if fd is None:
                continue                              # ROS1 Header.seq 等

            if f.base in ("time", "duration"):
                # ROS1 给的是 {"secs","nsecs"}，proto 侧是 sec / nanosec
                v = values.get(f.name) or {}
                sub = self._message_slot(obj, fd)
                if sub is not None:
                    self._set_time_value(sub, v.get("secs", 0), v.get("nsecs", 0))
                continue

            v = values.get(f.name)

            reader = _SCALAR_READER.get(f.base)
            if reader is not None or f.base == "string":
                if v is None:
                    continue
                self._assign(obj, fd, v if f.is_array else v)
                continue

            dep = normalize_ref(f.base, f.pkg)
            if dep not in tree.defs or v is None:
                continue
            if f.is_array:
                slot = getattr(obj, fd.name)
                for item in v:
                    self._fill_from_dict(slot.add(), dep, tree, item)
            else:
                sub = self._message_slot(obj, fd)
                if sub is not None:
                    self._fill_from_dict(sub, dep, tree, v)

    # ------------------------------------------------------------------
    # proto 赋值助手
    # ------------------------------------------------------------------

    @staticmethod
    def _message_slot(obj: Any, fd: Any) -> Optional[Any]:
        """取一个 message 字段的可写子对象；不是 message 类型则返回 None。"""
        try:
            from google.protobuf.descriptor import FieldDescriptor as FD
        except Exception:                              # noqa: BLE001  极简依赖兜底
            return getattr(obj, fd.name, None)
        if fd.type != FD.TYPE_MESSAGE:
            return None
        return getattr(obj, fd.name, None)

    @staticmethod
    def _set_time_value(sub: Any, secs: int, nsecs: int) -> None:
        """填 Time/Duration：ROS2 proto 用 sec/nanosec，ROS1 dict 是 secs/nsecs。"""
        if hasattr(sub, "sec"):
            sub.sec = int(secs)
        if hasattr(sub, "nanosec"):
            sub.nanosec = int(nsecs)
        if hasattr(sub, "nsec"):        # 少数自定义 proto 用 nsec
            sub.nsec = int(nsecs)

    @staticmethod
    def _assign(obj: Any, fd: Any, value: Any) -> None:
        try:
            from google.protobuf.descriptor import FieldDescriptor as FD
        except Exception:                              # noqa: BLE001
            setattr(obj, fd.name, value)
            return

        repeated = fd.is_repeated
        if fd.type == FD.TYPE_BYTES and not repeated:
            setattr(obj, fd.name, value if isinstance(value, bytes) else bytes(value))
        elif repeated:
            slot = getattr(obj, fd.name)
            if isinstance(value, (bytes, bytearray)):
                slot.extend(value)                     # repeated bytes 少见但合法
            elif isinstance(value, (list, tuple)):
                slot.extend(value)
            else:
                slot.append(value)
        else:
            setattr(obj, fd.name, value)

    def _passthrough(
        self, topic: str, data: bytes, timestamp_ns: int
    ) -> ConvertedMessage:
        """容器里已经是 protobuf：只包装，不重解。"""
        return ConvertedMessage(
            topic=topic, payload=data, timestamp_ns=timestamp_ns
        )
