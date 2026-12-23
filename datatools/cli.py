"""
datatools.cli — 命令行入口。

用法::

    # 列出 topic（容器按文件头自动识别：.mcap / rosbag2 / ROS1 .bag）
    python -m datatools list /path/to/data.mcap
    python -m datatools list /path/to/data.bag --filter imu

    # 机器可读输出（供 slam_common 的 slam_runner 子进程消费，见 D-1）：
    # 单个 JSON 对象 {"file","duration_ns","topics":[{name,schema,count,hz?}]}
    python -m datatools list /path/to/data.bag --json

    # 消息定义预览（ros1msg / ros2msg，供通用 ROS1 解析器参考）
    python -m datatools list /path/to/data.mcap --definitions
    python -m datatools topic /path/to/data.mcap /livox/lidar

    # 通用解码（用 ros1msg 定义解析任意 topic，打印样例）
    python -m datatools decode /path/to/data.mcap --topic /livox/lidar --count 2
    python -m datatools decode /path/to/data.mcap --json --full
"""

from __future__ import annotations

import argparse
import json
import logging
import sys
from typing import Any, Dict, Optional, Tuple

from datatools.context import Context, Config
from datatools.lpp_log import get_logger, install

_logger = get_logger("datatools")


def main() -> None:
    parser = argparse.ArgumentParser(
        prog="datatools",
        description="Cross-platform data parser: MCAP/rosbag2/ROS1 bag → Protobuf",
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    # ── list 命令 ──
    p_list = subparsers.add_parser("list", help="List topics in a data file")
    p_list.add_argument("file", help="Path to MCAP / rosbag2 / ROS1 bag file")
    p_list.add_argument("--filter", help="Only show matching topics (substring)")
    p_list.add_argument("--definitions", action="store_true",
                        help="同时打印每个 topic 的消息定义 (ros1msg/ros2msg)")
    p_list.add_argument("--json", action="store_true",
                        help="输出单个 JSON 对象（机器可读，供 slam_runner 等子进程消费）")

    # ── topic 命令 ──
    p_topic = subparsers.add_parser(
        "topic", help="Show a single topic's details + message definition")
    p_topic.add_argument("file", help="Path to MCAP / rosbag2 / ROS1 bag file")
    p_topic.add_argument("topic", help="Topic name (exact match; or substring)")
    p_topic.add_argument("--no-definition", action="store_true",
                         help="Do not print the message definition text")

    # ── decode 命令 ──
    p_decode = subparsers.add_parser(
        "decode", help="Decode message samples with the generic parser")
    p_decode.add_argument("file", help="Path to MCAP / rosbag2 / ROS1 bag file")
    p_decode.add_argument("--topic", default=None,
                          help="Topic (exact or substring); default: one sample per topic")
    p_decode.add_argument("--count", type=int, default=1,
                          help="Number of samples per topic (default 1)")
    p_decode.add_argument("--skip", type=int, default=0,
                          help="Skip the first N messages of each topic (default 0)")
    p_decode.add_argument("--json", action="store_true", help="Output JSON")
    p_decode.add_argument("--full", action="store_true",
                          help="Do not truncate long arrays (default: truncate)")
    p_decode.add_argument("--max-list", type=int, default=3,
                          help="Array preview length when truncating (default 3)")

    # ── validate 命令（R11 契约自检） ──
    p_validate = subparsers.add_parser(
        "validate",
        help="契约自检：抽取前校验字段是否满足 SLAM 消费方要求")
    p_validate.add_argument("file", help="Path to MCAP / rosbag2 / ROS1 bag file")
    p_validate.add_argument("--time-mode", choices=("hw", "yaw", "auto"),
                            default="auto", help="R6.2 逐点时刻策略")
    p_validate.add_argument("--n-scans", type=int, default=6,
                            help="雷达线数，yaw 外推用 (MID360 = 6)")
    p_validate.add_argument("--scan-rate", type=float, default=10.0,
                            help="扫描频率 Hz，yaw 外推用")
    p_validate.add_argument("--samples", type=int, default=3,
                            help="每个 topic 抽几条做校验 (默认 3)")
    p_validate.add_argument("--strict", action="store_true",
                            help="有任何 FAIL 就以退出码 1 结束（默认同样如此，"
                                 "此开关用于显式表达意图）")

    args = parser.parse_args()

    # 统一日志格式：与 C++ 侧（thirdparty/lpp/datatools_logging.hpp）及
    # slam_common 完全一致 —— "YYYY-MM-DD HH:MM:SS.mmm LEVEL 消息"。
    # 此前这里是 logging.basicConfig 自建的 "%H:%M:%S [%(name)s] LEVEL: ..."，
    # 没有日期与毫秒、级别写法也不同，回放几百秒的数据时无法定位时间点，
    # 也无法和 C++ 侧的日志混合排序。
    # -v/--verbose 显式开 DEBUG；否则听 LPP_LOG_LEVEL（未设 = INFO）。
    verbose = getattr(args, "verbose", False)
    install(level=logging.DEBUG if verbose else None)

    if args.command == "list":
        _cmd_list(args.file, args.filter, args.definitions, as_json=args.json)
    elif args.command == "topic":
        _cmd_topic(args.file, args.topic, args.no_definition)
    elif args.command == "decode":
        _cmd_decode(args)
    elif args.command == "validate":
        _cmd_validate(args)


def _definition_text(definition: bytes) -> str:
    """把 schema 定义字节解码为文本（容忍非 UTF-8）。"""
    if not definition:
        return ""
    return definition.decode("utf-8", errors="replace")


def _print_definition(schema_name: str, definition: bytes, indent: str = "") -> None:
    """打印一个消息类型定义（带分隔头）。"""
    text = _definition_text(definition)
    print(f"{indent}--- definition: {schema_name or '<unknown>'} ---")
    if not text:
        print(f"{indent}(无内嵌定义)")
        return
    for line in text.splitlines():
        print(f"{indent}{line}")


def _cmd_list(file_path: str, filter_str: Optional[str],
              definitions: bool = False, as_json: bool = False) -> None:
    """列出文件中的所有 topic；可选打印消息定义；--json 输出机器可读 JSON (D-1)。"""
    if as_json:
        # 机器可读路径与人类表格路径分开：整段 stdout 只放一个 JSON 对象
        _cmd_list_json(file_path, filter_str)
        return

    config = Config(source_path=file_path)
    ctx = Context.from_config(config)

    try:
        topics = ctx.discover_topics()
        shown = []
        for t in topics:
            if filter_str and filter_str not in t.name and filter_str not in t.schema_name:
                continue
            shown.append(t)
            print(f"{t.name:<50s} {t.schema_name:<40s} {t.message_count:>10d}")
        print(f"\nTotal: {len(shown)} topics")

        if definitions:
            print()
            seen: set[str] = set()
            for t in shown:
                if t.schema_name in seen:
                    continue
                seen.add(t.schema_name)
                print()
                _print_definition(t.schema_name, t.schema_definition)
    finally:
        ctx.stop()


def _cmd_list_json(file_path: str, filter_str: Optional[str]) -> None:
    """
    D-1: ``list --json`` —— 向 stdout 打印**单个** JSON 对象。

    契约（slam_common ``docs/WEB_DATASET_WORKFLOW_DESIGN.md`` §5.3 D-1，
    字段名不得改动）::

        {"file": "<原样传入的路径>",
         "duration_ns": <int|null>,
         "topics": [{"name": str, "schema": str, "count": int, "hz": <float 可省>}]}

    三条硬约束：
      1. stdout 除这一个对象外不得有任何其它内容 —— lpp 日志的 INFO 默认写
         stdout（见 :mod:`datatools.lpp_log`），所以这里把 root level 抬到
         WARNING，旁白一律走 stderr，人类可读表格路径不受影响。
      2. duration/hz 拿不到就给 null / 省略键，不臆造数值。
      3. 只读容器索引/统计（ROS1 的 CHUNK_INFO、MCAP 的 summary Statistics、
         db3 的 SQL 聚合），不解码任何消息载荷。
    """
    from datatools.source.rosbag_source import RosbagSource

    root = logging.getLogger()
    if root.level < logging.WARNING:
        root.setLevel(logging.WARNING)

    src = RosbagSource(file_path)
    try:
        src.open()
        topics = src.discover()
        time_range = src.time_range_ns()
    finally:
        src.close()

    duration_ns: Optional[int] = None
    if time_range is not None:
        delta = int(time_range[1]) - int(time_range[0])
        if delta > 0:
            duration_ns = delta

    out_topics = []
    for t in topics:
        if filter_str and filter_str not in t.name and filter_str not in t.schema_name:
            continue
        entry: Dict[str, Any] = {
            "name": t.name,
            "schema": t.schema_name,
            "count": int(t.message_count),
        }
        if duration_ns is not None:
            # count 为 0 时 hz 就是 0，属正常值而非"估算不出"
            entry["hz"] = round(int(t.message_count) * 1e9 / duration_ns, 3)
        out_topics.append(entry)

    payload = {"file": file_path, "duration_ns": duration_ns, "topics": out_topics}
    print(json.dumps(payload, ensure_ascii=False), flush=True)


def _cmd_topic(file_path: str, topic_query: str, no_definition: bool = False) -> None:
    """显示单个 topic 的详情与消息定义。"""
    config = Config(source_path=file_path)
    ctx = Context.from_config(config)

    try:
        topics = ctx.discover_topics()
        # 精确匹配优先，否则子串匹配（取第一个）
        target = next((t for t in topics if t.name == topic_query), None)
        if target is None:
            cands = [t for t in topics if topic_query in t.name]
            if len(cands) == 1:
                target = cands[0]
            elif len(cands) > 1:
                print(f"error: 多个 topic 匹配 '{topic_query}':")
                for t in cands:
                    print(f"  {t.name}")
                sys.exit(1)

        if target is None:
            print(f"error: topic 未找到: {topic_query}")
            print("available topics:")
            for t in topics:
                print(f"  {t.name}")
            sys.exit(1)

        print(f"topic           : {target.name}")
        print(f"message         : {target.schema_name}")
        print(f"message_encoding: {target.schema_encoding}")
        print(f"message_count   : {target.message_count}")
        print(f"definition_bytes: {len(target.schema_definition)}")

        if not no_definition:
            print()
            _print_definition(target.schema_name, target.schema_definition)
    finally:
        ctx.stop()


# ── decode 命令 ────────────────────────────────────────────────

_LIST_PREVIEW = 3
_PROTO_TEXT_MAX = 4000


def _truncate(obj: Any, max_list: int, full: bool) -> Any:
    """递归截断过长数组/字符串，便于预览打印。"""
    if isinstance(obj, list):
        if not full and len(obj) > max_list:
            head = [_truncate(x, max_list, full) for x in obj[:max_list]]
            return head + [f"<... {len(obj)} items total>"]
        return [_truncate(x, max_list, full) for x in obj]
    if isinstance(obj, dict):
        return {k: _truncate(v, max_list, full) for k, v in obj.items()}
    if isinstance(obj, bytes):
        return obj.decode("utf-8", errors="replace")
    return obj


def _proto_to_text(schema_name: str, payload: bytes) -> Optional[str]:
    """把标准 proto payload 渲染为文本（已知类型）。未知类型返回 None。"""
    try:
        from google.protobuf import text_format
        import datatools.proto  # noqa: F401  注入 ros2_std 路径
        from datatools.proto.ros2_std.sensor_msgs.msg import (
            Imu_pb2, LaserScan_pb2, PointCloud2_pb2,
        )
        from datatools.proto.ros2_std.nav_msgs.msg import Odometry_pb2, Path_pb2
    except ImportError:
        return None

    table = (
        ("Imu", Imu_pb2.Imu),
        ("LaserScan", LaserScan_pb2.LaserScan),
        ("PointCloud2", PointCloud2_pb2.PointCloud2),
        ("Odometry", Odometry_pb2.Odometry),
        ("Path", Path_pb2.Path),
    )
    for key, cls in table:
        if key in schema_name:
            m = cls()
            m.ParseFromString(payload)
            text = text_format.MessageToString(m)
            if len(text) > _PROTO_TEXT_MAX:
                text = text[:_PROTO_TEXT_MAX] + f"\n... ({len(text)} chars total)"
            return text
    return None


def _decode_sample(raw, schemas: Dict[str, Any], registry, max_list: int, full: bool):
    """解码单条 RawMessage。返回 (kind, message_or_proto_text, note)。"""
    enc = raw.message_encoding or ""
    is_ros1 = enc.startswith("ros1") or ("ros1msg" in (raw.schema_definition or b"").decode("ascii", "ignore")[:64])
    if is_ros1:
        if not raw.schema_definition:
            return "ros1", None, "无内嵌定义，无法通用解析"
        from datatools.transform.ros1_parser import Ros1Schema
        schema = schemas.get(raw.schema_name)
        if schema is None:
            schema = Ros1Schema(raw.schema_definition.decode("utf-8", "replace"),
                                root_type=raw.schema_name)
            schemas[raw.schema_name] = schema
        msg = schema.deserialize(raw.data)
        return "ros1", _truncate(msg, max_list, full), ""

    # 非 ROS1：退回标准转换器 + proto 文本
    converted = registry.convert(raw)
    if converted is None:
        return enc or "unknown", None, "无通用解析器且无匹配的标准转换器"
    text = _proto_to_text(raw.schema_name, converted.payload)
    if text is None:
        return enc or "unknown", None, \
            f"已转为标准 proto ({len(converted.payload)} 字节)，但类型未识别，无文本渲染"
    return "proto", text, ""


def _cmd_decode(args) -> None:
    """用通用解析器打印任意 topic 的解码样例。"""
    from datatools.transform.registry import ConverterRegistry

    config = Config(source_path=args.file)
    ctx = Context.from_config(config)
    registry = ConverterRegistry()
    registry.register_standard_types()
    schema_cache: Dict[str, Any] = {}

    try:
        topics = ctx.discover_topics()
        if args.topic:
            exact = [t for t in topics if t.name == args.topic]
            subs = [t for t in topics if args.topic in t.name]
            targets = exact or subs
            if not targets:
                print(f"error: topic 未找到: {args.topic}")
                for t in topics:
                    print(f"  {t.name}")
                sys.exit(1)
            if not exact and len(subs) > 1:
                print(f"error: 多个 topic 匹配 '{args.topic}':")
                for t in subs:
                    print(f"  {t.name}")
                sys.exit(1)
        else:
            targets = list(topics)

        remaining = {t.name: args.count for t in targets}
        skip = {t.name: args.skip for t in targets}
        topic_filter = set(remaining.keys())

        print(f"  Data source : {args.file}")
        print(f"  Topics      : {sorted(topic_filter)}")
        print(f"  Samples/topic: {args.count} (skip {args.skip})")
        print()

        n_done = 0
        src = ctx.source
        for raw in src.iter_messages(topic_filter=topic_filter):
            if raw.topic not in remaining:
                continue
            if skip[raw.topic] > 0:
                skip[raw.topic] -= 1
                continue

            kind, decoded, note = _decode_sample(
                raw, schema_cache, registry, args.max_list, args.full)

            if args.json:
                rec = {
                    "topic": raw.topic,
                    "message": raw.schema_name,
                    "message_encoding": raw.message_encoding,
                    "kind": kind,
                }
                if kind == "proto":
                    rec["proto_text"] = decoded
                elif decoded is not None:
                    rec["message_fields"] = decoded
                if note:
                    rec["note"] = note
                print(json.dumps(rec, ensure_ascii=False, default=str))
            else:
                print(f"──── {raw.topic}  [{raw.schema_name}]  enc={raw.message_encoding} ────")
                if note:
                    print(f"  ({note})")
                if decoded is not None:
                    if kind == "ros1":
                        print(json.dumps(decoded, ensure_ascii=False, default=str, indent=2))
                    else:
                        print(decoded)
                print()

            remaining[raw.topic] -= 1
            if remaining[raw.topic] <= 0:
                n_done += 1
            if n_done >= len(remaining):
                break
    finally:
        ctx.stop()


def _cmd_validate(args) -> None:
    """R11 契约自检：抽取前校验字段是否满足 SLAM 消费方要求。"""
    from datatools.validate import summarize, validate_contract

    results = validate_contract(
        args.file,
        time_mode=args.time_mode,
        n_scans=args.n_scans,
        scan_rate=args.scan_rate,
        samples=args.samples,
    )
    ok = summarize(results)
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
