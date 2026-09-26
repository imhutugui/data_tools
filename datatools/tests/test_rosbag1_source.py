#!/usr/bin/env python3
"""
datatools ROS1 bag (rosbag v2.0) 数据源测试。

用**合成 bag**（逐字节手工拼装容器记录）验证 :class:`Ros1BagSource`：

  * 容器嗅探 / RosbagSource 委托
  * discover()：topic、类型、内嵌 ros1msg 定义、消息计数（来自 CHUNK_INFO 的
    ``(conn_id, count)`` 二元组，而非条目数）
  * iter_messages()：payload 字节、``time``(secs+nsecs)→纳秒、message_encoding、
    schema_definition
  * chunk 压缩（none / bz2）与未分块（顶层 MSG_DATA）两种布局
  * topic_filter / start / end / max_frames 过滤
  * 下游链路：通用解析器（Ros1Schema）与专用转换器（LivoxCustomMsg）直接消费
  * CLI：list / topic / decode

用法::

    python -m datatools.tests.test_rosbag1_source
    python datatools/tests/test_rosbag1_source.py

退出码 0 = 通过，1 = 失败。
"""

from __future__ import annotations

import argparse
import bz2
import contextlib
import io
import os
import struct
import sys
import tempfile
from typing import List, Optional, Tuple

_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _PROJECT_ROOT not in sys.path:
    sys.path.insert(0, _PROJECT_ROOT)

from datatools import cli
from datatools.source.rosbag1_source import Ros1BagError, Ros1BagSource, is_rosbag1
from datatools.source.rosbag_source import RosbagSource
from datatools.transform.registry import ConverterRegistry
from datatools.transform.ros1_parser import Ros1Schema


# ═══════════════════════════════════════════════════════════
# 合成 bag 构造
# ═══════════════════════════════════════════════════════════
_MAGIC = b"#ROSBAG V2.0\n"


def _u32(v: int) -> bytes:
    return struct.pack("<I", v)


def _time(secs: int, nsecs: int) -> bytes:
    """ROS1 bag 时间字段 = uint32 secs + uint32 nsecs。"""
    return struct.pack("<II", secs, nsecs)


def _fields(pairs: List[Tuple[str, bytes]]) -> bytes:
    return b"".join(
        _u32(len(name) + 1 + len(value)) + name.encode() + b"=" + value
        for name, value in pairs
    )


def _record(op: int, header: List[Tuple[str, bytes]], data: bytes = b"") -> bytes:
    hdr = _fields([("op", bytes([op]))] + header)
    return _u32(len(hdr)) + hdr + _u32(len(data)) + data


def _connection(conn_id: int, topic: str, msgtype: str, definition: str) -> bytes:
    data = _fields([
        ("topic", topic.encode()),
        ("type", msgtype.encode()),
        ("md5sum", b"0123456789abcdef0123456789abcdef"),
        ("message_definition", definition.encode()),
        ("callerid", b"/test_writer"),
        ("latching", b"0"),
    ])
    return _record(0x07, [("conn", _u32(conn_id)), ("topic", topic.encode())], data)


def _msg(conn_id: int, secs: int, nsecs: int, payload: bytes) -> bytes:
    return _record(0x02, [("conn", _u32(conn_id)), ("time", _time(secs, nsecs))], payload)


def _chunk(records: bytes, compression: str = "none") -> bytes:
    data = bz2.compress(records) if compression == "bz2" else records
    return _record(0x05, [("compression", compression.encode()),
                          ("size", _u32(len(records)))], data)


def _chunk_info(chunk_pos: int, start: Tuple[int, int], end: Tuple[int, int],
                entries: List[Tuple[int, int]]) -> bytes:
    data = b"".join(struct.pack("<II", cid, n) for cid, n in entries)
    return _record(0x06, [
        ("ver", _u32(1)),
        ("chunk_pos", struct.pack("<Q", chunk_pos)),
        ("start_time", _time(*start)),
        ("end_time", _time(*end)),
        ("count", _u32(len(entries))),
    ], data)


def _bag_header(index_pos: int, conn_count: int, chunk_count: int) -> bytes:
    return _record(0x03, [
        ("index_pos", struct.pack("<Q", index_pos)),
        ("conn_count", _u32(conn_count)),
        ("chunk_count", _u32(chunk_count)),
    ], b" " * 4096)  # 官方实现用空格填充到 4096


def _index_data(conn_id: int, entries: int) -> bytes:
    return _record(0x04, [("ver", _u32(1)), ("conn", _u32(conn_id)),
                          ("count", _u32(entries))], b"\0" * (12 * entries))


# ── 两种消息类型：一个自定义简单消息 + 一个真实 Livox CustomMsg ──
_SIMPLE_TYPE = "my_pkg/Simple"
_SIMPLE_DEF = "uint32 a\nfloat32[2] b\nstring s\n"

_LIVOX_TYPE = "livox_ros_driver2/CustomMsg"
_LIVOX_DEF = """\
std_msgs/Header header
uint64 timebase
uint32 point_num
uint8  lidar_id
uint8[3]  rsvd
CustomPoint[] points

================================================================================
MSG: std_msgs/Header
uint32 seq
time stamp
string frame_id

================================================================================
MSG: livox_ros_driver2/CustomPoint
uint32 offset_time
float32 x
float32 y
float32 z
uint8 reflectivity
uint8 tag
uint8 line
"""

# (conn_id, secs, nsecs) 时间序列
_T_SIMPLE = [(1700000000, 0), (1700000000, 1_000_000), (1700000000, 2_000_000)]
_T_LIVOX = [(1700000000, 500_000), (1700000000, 1_500_000), (1700000000, 2_500_000)]


def _simple_payload(value: int) -> bytes:
    s = b"x"
    return struct.pack("<I", value) + struct.pack("<2f", 1.5, 2.5) + _u32(len(s)) + s


def _livox_payload(n_points: int = 3) -> bytes:
    """紧凑 ROS1 布局：header + 固定字段 + 逐点 19 字节。"""
    secs, nsecs = _T_LIVOX[0]
    out = struct.pack("<III", 7, secs, nsecs)              # seq / stamp
    frame = b"livox_frame"
    out += _u32(len(frame)) + frame
    out += struct.pack("<Q", secs * 1_000_000_000 + nsecs)  # timebase
    out += _u32(n_points)                                   # point_num
    out += struct.pack("<B", 0x01)                          # lidar_id
    out += struct.pack("<3B", 0, 0, 0)                      # rsvd
    out += _u32(n_points)                                   # points[]
    for i in range(n_points):
        out += struct.pack("<IfffBBB", i * 100, 1.0 + i, 2.0 + i, 3.0 + i, 10 + i, 0, i)
    return out


def _create_bag(path: str, chunked: bool = True) -> None:
    """
    写一个 2 topic 的 bag：
      conn 0 = /simple      (my_pkg/Simple)              共 3 条
      conn 1 = /livox/lidar (livox_ros_driver2/CustomMsg) 共 3 条
    分块时第 2 个 chunk 用 bz2 压缩；CHUNK_INFO 的计数刻意不等于条目数。
    """
    simple = [_simple_payload(42 + i) for i in range(3)]
    livox = [_livox_payload(n) for n in (3, 4, 5)]

    body = bytearray()
    conns = ([(0, "/simple", _SIMPLE_TYPE, _SIMPLE_DEF),
              (1, "/livox/lidar", _LIVOX_TYPE, _LIVOX_DEF)])

    if not chunked:
        # 未分块：连接 + 顶层 MSG_DATA，无 CHUNK_INFO
        for cid, topic, mtype, cdef in conns:
            body += _connection(cid, topic, mtype, cdef)
        for i, (secs, nsecs) in enumerate(_T_SIMPLE):
            body += _msg(0, secs, nsecs, simple[i])
        for i, (secs, nsecs) in enumerate(_T_LIVOX):
            body += _msg(1, secs, nsecs, livox[i])
        with open(path, "wb") as f:
            f.write(_MAGIC + _bag_header(0, 2, 0) + bytes(body))
        return

    # 分块布局
    c1 = _msg(0, *_T_SIMPLE[0], simple[0]) + _msg(0, *_T_SIMPLE[1], simple[1]) \
        + _msg(1, *_T_LIVOX[0], livox[0])
    c2 = _msg(1, *_T_LIVOX[1], livox[1]) + _msg(1, *_T_LIVOX[2], livox[2]) \
        + _msg(0, *_T_SIMPLE[2], simple[2])

    head = bytearray(_MAGIC)
    head += _bag_header(0, 2, 2)          # index_pos 由读取器忽略
    for cid, topic, mtype, cdef in conns:
        head += _connection(cid, topic, mtype, cdef)

    chunk1 = _chunk(c1, "none")
    chunk2 = _chunk(c2, "bz2")
    pos1 = len(head)
    pos2 = pos1 + len(chunk1)

    body += chunk1 + chunk2
    # CHUNK_INFO：条目数 2，但各 conn 的消息数分别是 2/1 与 1/2（总和 3/3）
    body += _chunk_info(pos1, _T_SIMPLE[0], _T_SIMPLE[1], [(0, 2), (1, 1)])
    body += _chunk_info(pos2, _T_LIVOX[0], _T_LIVOX[2], [(1, 2), (0, 1)])
    body += _index_data(0, 3) + _index_data(1, 3)

    with open(path, "wb") as f:
        f.write(bytes(head) + bytes(body))


def _ns(t: Tuple[int, int]) -> int:
    return t[0] * 1_000_000_000 + t[1]


# ═══════════════════════════════════════════════════════════
# 测试框架
# ═══════════════════════════════════════════════════════════
class _Checker:
    def __init__(self) -> None:
        self.failures: List[str] = []

    def check(self, name: str, cond: bool, detail: str = "") -> None:
        if cond:
            print(f"    OK   {name}")
        else:
            msg = f"    FAIL {name}" + (f"  ({detail})" if detail else "")
            print(msg)
            self.failures.append(msg)


def _tmp(suffix: str) -> str:
    fd, path = tempfile.mkstemp(suffix=suffix)
    os.close(fd)
    return path


def _test_container_detection(check: _Checker, bag: str, not_bag: str) -> None:
    print("\n[1] 容器嗅探")
    check.check("is_rosbag1(bag)", is_rosbag1(bag) is True)
    check.check("is_rosbag1(非 bag)", is_rosbag1(not_bag) is False)
    src = RosbagSource(bag)
    check.check("RosbagSource 委托 → format=='rosbag1'", src.format == "rosbag1", src.format)
    check.check("RosbagSource 底层为 Ros1BagSource", isinstance(src._impl, Ros1BagSource))

    bad = Ros1BagSource(not_bag)
    try:
        bad.open()
        check.check("非 bag 打开应报错", False, "未抛异常")
    except Ros1BagError:
        check.check("非 bag 打开报 Ros1BagError", True)


def _test_discover(check: _Checker, bag: str) -> None:
    print("\n[2] discover()：topic / 类型 / 定义 / 消息计数")
    src = Ros1BagSource(bag)
    src.open()
    try:
        topics = {t.name: t for t in src.discover()}
        check.check("2 个 topic", len(topics) == 2, str(sorted(topics)))
        check.check("topic 名", sorted(topics) == ["/livox/lidar", "/simple"], str(sorted(topics)))

        s, lv = topics["/simple"], topics["/livox/lidar"]
        check.check("类型 (Simple)", s.schema_name == _SIMPLE_TYPE, s.schema_name)
        check.check("类型 (CustomMsg)", lv.schema_name == _LIVOX_TYPE, lv.schema_name)
        check.check("schema_encoding=='ros1msg'", s.schema_encoding == "ros1msg" and
                    lv.schema_encoding == "ros1msg")
        check.check("定义文本 (Simple)",
                    s.schema_definition.decode() == _SIMPLE_DEF,
                    repr(s.schema_definition[:40]))
        check.check("定义文本 (CustomMsg) 含依赖段",
                    "MSG: livox_ros_driver2/CustomPoint" in lv.schema_definition.decode())
        # 计数来自 CHUNK_INFO 的 (conn, count) 对，而非条目数（2）
        check.check("消息计数 /simple==3", s.message_count == 3, str(s.message_count))
        check.check("消息计数 /livox/lidar==3", lv.message_count == 3, str(lv.message_count))
    finally:
        src.close()


def _test_iter_messages(check: _Checker, bag: str) -> None:
    print("\n[3] iter_messages()：字节 / 时间戳 / 编码 / 定义（含 bz2 chunk）")
    src = Ros1BagSource(bag)
    src.open()
    try:
        raws = list(src.iter_messages())
        check.check("共 6 条消息", len(raws) == 6, str(len(raws)))

        # 文件顺序：chunk1(simple0,simple1,livox0) + chunk2(livox1,livox2,simple2)
        seq = [("/simple", 0), ("/simple", 1), ("/livox/lidar", 0),
               ("/livox/lidar", 1), ("/livox/lidar", 2), ("/simple", 2)]
        ok = all(r.topic == t for r, (t, _) in zip(raws, seq))
        check.check("消息顺序 = 文件顺序（跨 chunk）", ok, str([r.topic for r in raws]))

        n_ok = enc_ok = def_ok = ts_ok = True
        for i, raw in enumerate(raws):
            topic, k = seq[i]
            if topic == "/simple":
                n_ok &= raw.data == _simple_payload(42 + k)
                ts_ok &= raw.timestamp_ns == _ns(_T_SIMPLE[k])
                def_ok &= raw.schema_definition.decode() == _SIMPLE_DEF
            else:
                n_ok &= raw.data == _livox_payload((3, 4, 5)[k])
                ts_ok &= raw.timestamp_ns == _ns(_T_LIVOX[k])
                def_ok &= "MSG:" in raw.schema_definition.decode()
            enc_ok &= raw.message_encoding == "ros1"
        check.check("payload 字节一致", n_ok)
        check.check("time(secs+nsecs) → 纳秒正确", ts_ok,
                    str([(r.topic, r.timestamp_ns) for r in raws[:3]]))
        check.check("message_encoding=='ros1'", enc_ok)
        check.check("每条携带 schema_definition", def_ok)

        # 过滤：topic_filter / max_frames / 时间窗
        only = list(src.iter_messages(topic_filter={"/livox/lidar"}))
        check.check("topic_filter 只返回 livox", len(only) == 3 and
                    all(r.topic == "/livox/lidar" for r in only), str(len(only)))
        capped = list(src.iter_messages(max_frames=2))
        check.check("max_frames=2", len(capped) == 2, str(len(capped)))
        # 闭区间 [livox0, simple1]：应含 livox0 与 simple1 两条
        # （迭代按**文件顺序**，同一 chunk 内先 simple1 后 livox0，故此处不比较顺序）
        windowed = list(src.iter_messages(
            start_time_ns=_ns(_T_LIVOX[0]), end_time_ns=_ns(_T_SIMPLE[1])))
        check.check("时间窗过滤（闭区间，含端点）",
                    sorted(r.timestamp_ns for r in windowed) ==
                    sorted([_ns(_T_LIVOX[0]), _ns(_T_SIMPLE[1])]),
                    str([(r.topic, r.timestamp_ns) for r in windowed]))
        late = list(src.iter_messages(start_time_ns=_ns(_T_LIVOX[2]) + 1))
        check.check("起始时间之后无消息", late == [], str(late))
    finally:
        src.close()


def _test_unchunked(check: _Checker, path: str) -> None:
    print("\n[4] 未分块 bag（顶层 MSG_DATA，无 CHUNK_INFO）")
    _create_bag(path, chunked=False)
    src = Ros1BagSource(path)
    src.open()
    try:
        topics = {t.name: t for t in src.discover()}
        check.check("2 个 topic", len(topics) == 2, str(sorted(topics)))
        check.check("计数仍然正确 (/simple==3)", topics["/simple"].message_count == 3,
                    str(topics["/simple"].message_count))
        check.check("计数仍然正确 (lidar==3)",
                    topics["/livox/lidar"].message_count == 3,
                    str(topics["/livox/lidar"].message_count))
        raws = list(src.iter_messages())
        check.check("6 条消息", len(raws) == 6, str(len(raws)))
        check.check("首条为 /simple", raws[0].topic == "/simple", raws[0].topic)
        check.check("payload 一致", raws[0].data == _simple_payload(42))
    finally:
        src.close()


def _test_downstream(check: _Checker, bag: str) -> None:
    print("\n[5] 下游消费：通用解析器 + 专用转换器")
    src = Ros1BagSource(bag)
    src.open()
    try:
        raws = list(src.iter_messages(topic_filter={"/livox/lidar"}))
        raw = raws[0]

        # 通用解析器：直接用 bag 内嵌定义
        schema = Ros1Schema(raw.schema_definition.decode(), root_type=raw.schema_name)
        msg = schema.deserialize(raw.data)
        check.check("通用解析: point_num", msg["point_num"] == 3, str(msg.get("point_num")))
        check.check("通用解析: frame_id", msg["header"]["frame_id"] == "livox_frame",
                    str(msg["header"]))
        check.check("通用解析: 点数 == len(points)", msg["point_num"] == len(msg["points"]))
        check.check("通用解析: rsvd 长度 3", msg["rsvd"] == [0, 0, 0], str(msg["rsvd"]))
        p1 = msg["points"][1]
        check.check("通用解析: 第2点 x/y/z",
                    (p1["x"], p1["y"], p1["z"]) == (2.0, 3.0, 4.0), str(p1))
        check.check("通用解析: 第2点 offset_time", p1["offset_time"] == 100, str(p1))

        # 专用转换器：message_encoding='ros1' → PointCloud2 proto
        reg = ConverterRegistry()
        reg.register_standard_types()
        converted = reg.convert(raw)
        check.check("转换器产出非空", converted is not None)
        if converted is not None:
            from datatools.proto.ros2_std.sensor_msgs.msg import PointCloud2_pb2
            pcl = PointCloud2_pb2.PointCloud2()
            pcl.ParseFromString(converted.payload)
            check.check("PointCloud2 width == 3", pcl.width == 3, str(pcl.width))
            check.check("PointCloud2 point_step == 20", pcl.point_step == 20,
                        str(pcl.point_step))
            check.check("PointCloud2 header stamp 秒",
                        pcl.header.stamp.sec == _T_LIVOX[0][0], str(pcl.header.stamp.sec))

        # Simple 消息无专用转换器 → 通用解析兜底（这正是 decode 的行为）
        simple_raw = list(src.iter_messages(topic_filter={"/simple"}))[0]
        check.check("Simple 无标准转换器（走通用解析）", reg.convert(simple_raw) is None)
    finally:
        src.close()


def _test_seek(check: _Checker, bag: str, unchunked: str) -> None:
    """R8: 真 seek——CHUNK_INFO 时间索引定位 + 迭代从目标 chunk 起读。"""
    print("\n[seek] seek_to / supports_seek")
    src = Ros1BagSource(bag)
    src.open()
    check.check("supports_seek()", src.supports_seek() is True)

    # 目标 = 第 2 个 chunk 的起点（_T_LIVOX[1] = 1700000000s + 1.5ms），
    # 应定位到 chunk2，chunk1 的消息不再出现
    target = _ns(_T_LIVOX[1])
    ok = src.seek_to(target)
    check.check("seek_to(chunk2 起点) 返回 True", ok is True)
    got = [m.timestamp_ns for m in src.iter_messages()]
    check.check("seek 后不丢消息（3 条）", len(got) == 3, str(len(got)))
    check.check("seek 后全部 >= 目标时间", all(t >= target for t in got), str(got))
    check.check("第一条 = 目标时间的下一条",
                got and got[0] == min(t for t in got), str(got[:1]))

    # 目标早于所有 chunk → 从头读
    src.seek_to(_ns(_T_SIMPLE[0]))
    got2 = [m.timestamp_ns for m in src.iter_messages()]
    check.check("seek 到起点 → 全量 6 条", len(got2) == 6, str(len(got2)))

    # 目标晚于全部数据 → 空迭代（EOF 语义）
    src.seek_to(_ns(_T_SIMPLE[2]) + 1_000_000_000)
    got3 = [m.timestamp_ns for m in src.iter_messages()]
    check.check("seek 越过末尾 → 空迭代", got3 == [], str(got3))
    src.close()

    # 未分块 bag：seek 可用（线性退化，正确性不变）
    src2 = Ros1BagSource(unchunked)
    src2.open()
    check.check("未分块 supports_seek()（线性退化）", src2.supports_seek() is True)
    src2.seek_to(_ns(_T_LIVOX[1]))
    got4 = [m.timestamp_ns for m in src2.iter_messages()]
    # 目标 1.5ms 之后：livox@1.5ms、simple@2ms、livox@2.5ms 共 3 条
    check.check("未分块 seek 后剩下界内的 3 条（正确性）",
                len(got4) == 3 and all(t >= _ns(_T_LIVOX[1]) for t in got4),
                str(got4))
    src2.close()

    # seek 状态一次迭代即失效（重复迭代回到全量）
    src3 = Ros1BagSource(bag)
    src3.open()
    src3.seek_to(target)
    _ = list(src3.iter_messages())
    got5 = [m.timestamp_ns for m in src3.iter_messages()]
    check.check("seek 状态消费后失效 → 再次迭代全量 6 条", len(got5) == 6, str(len(got5)))
    src3.close()


def _test_cli(check: _Checker, bag: str) -> None:
    print("\n[6] CLI：list / topic / decode")
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        cli._cmd_list(bag, None, True)
    out = buf.getvalue()
    check.check("cli list: 列出 topic", "/livox/lidar" in out and "/simple" in out)
    rows = [l.strip() for l in out.splitlines() if l.strip().startswith("/")]
    check.check("cli list: 计数列", sorted(rows)[0].endswith("3"), str(rows))
    check.check("cli list --definitions: 含定义", "MSG: livox_ros_driver2/CustomPoint" in out)

    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        cli._cmd_topic(bag, "/livox/lidar", False)
    out = buf.getvalue()
    check.check("cli topic: 显示类型", _LIVOX_TYPE in out)
    check.check("cli topic: 显示编码", "ros1msg" in out)
    check.check("cli topic: message_count==3", "message_count   : 3" in out, out)

    ns = argparse.Namespace(file=bag, topic="/livox/lidar", count=1, skip=0,
                            json=False, full=False, max_list=2)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        cli._cmd_decode(ns)
    out = buf.getvalue()
    check.check("cli decode: enc=ros1", "enc=ros1" in out, out[:200])
    check.check("cli decode: point_num", '"point_num": 3' in out, out[-300:])

    ns = argparse.Namespace(file=bag, topic="/simple", count=1, skip=0,
                            json=True, full=True, max_list=3)
    buf = io.StringIO()
    with contextlib.redirect_stdout(buf):
        cli._cmd_decode(ns)
    import json as _json
    recs = [_json.loads(l) for l in buf.getvalue().splitlines() if l.strip().startswith("{")]
    check.check("cli decode --json: kind==ros1", bool(recs) and recs[0].get("kind") == "ros1",
                str(recs[:1]))
    check.check("cli decode --json: a==42",
                bool(recs) and recs[0]["message_fields"].get("a") == 42)


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    print("=" * 64)
    print("  datatools ROS1 bag source test")
    print("=" * 64)
    check = _Checker()

    bag = _tmp(".bag")
    unchunked = _tmp(".bag")
    not_bag = _tmp(".txt")
    try:
        _create_bag(bag, chunked=True)
        with open(not_bag, "wb") as f:
            f.write(b"this is not a rosbag\n")

        _test_container_detection(check, bag, not_bag)
        _test_discover(check, bag)
        _test_iter_messages(check, bag)
        _test_unchunked(check, unchunked)
        _test_downstream(check, bag)
        _test_cli(check, bag)
        _test_seek(check, bag, unchunked)
    finally:
        for p in (bag, unchunked, not_bag):
            try:
                os.unlink(p)
            except OSError:
                pass

    print("-" * 64)
    if check.failures:
        print(f"❌ FAILED: {len(check.failures)} check(s)")
        return 1
    print("✅ ALL ROS1 BAG SOURCE TESTS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
