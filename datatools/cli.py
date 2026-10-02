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

    # 启动服务（默认 ZMQ TCP）
    python -m datatools serve /path/to/data.mcap --backend zmq --topics /imu,/lidar

    # 多后端 + 倍速
    python -m datatools serve /path/to/data.mcap --backend zmq,ws --speed 2.0

    # 从 YAML 配置文件启动
    python -m datatools serve --config config.yaml

    # 监控模式：打印每 1 秒的吞吐量统计
    python -m datatools serve /path/to/data.mcap --monitor
"""

from __future__ import annotations

import argparse
import json
import logging
import sys
import threading
import time
from typing import Any, Dict, Optional, Tuple

from datatools.context import Context, Config
from datatools.lpp_log import get_logger, install

_logger = get_logger("datatools")


def main() -> None:
    parser = argparse.ArgumentParser(
        prog="datatools",
        description="Cross-platform data bridge: MCAP/rosbag2/ROS1 bag → Protobuf → Middleware",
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

    # ── serve 命令 ──
    p_serve = subparsers.add_parser("serve", help="Start serving data via middleware backend")
    p_serve.add_argument("file", nargs="?", default=None,
                         help="Path to MCAP / rosbag2 / ROS1 bag file (omit when --config is used)")
    p_serve.add_argument(
        "--config", default=None,
        help="YAML config file (overrides individual CLI flags)",
    )
    p_serve.add_argument(
        "--backend", default="zmq",
        help="Backend: zmq, ecal, ws, or comma-separated (default: zmq)",
    )
    p_serve.add_argument(
        "--topics", default=None,
        help="Comma-separated topic filter (default: all)",
    )
    p_serve.add_argument(
        "--bind", default="tcp://*:5555",
        help="ZMQ bind address (default: tcp://*:5555)",
    )
    p_serve.add_argument(
        "--ipc", action="store_true",
        help="Use ZMQ IPC (shared memory) instead of TCP",
    )
    p_serve.add_argument(
        "--ws-port", type=int, default=8765,
        help="WebSocket port (default: 8765)",
    )
    p_serve.add_argument(
        "--speed", type=float, default=1.0,
        help="Playback speed multiplier (0 = full speed, default: 1.0)",
    )
    p_serve.add_argument(
        "--max-inflight", type=int, default=0,
        help="ZMQ 背压: 最大在途未确认消息数 (0 = 关闭)。"
             "消费端须 connect 数据端口+1 的 ack 通道，先发 hello ack 再逐条回 8B BE seq。",
    )
    p_serve.add_argument(
        "--ecal-max-inflight", type=int, default=0,
        help="eCAL 背压: 最大在途未确认消息数 (0 = 关闭)。语义与 --max-inflight 一致，"
             "ack 通道默认 tcp://*:5556（可用 --ecal-ack-addr 覆盖）。",
    )
    p_serve.add_argument(
        "--ack-timeout", type=float, default=10.0,
        help="背压降级阈值: 连续阻塞这么久仍无任何 ack 则关闭背压并继续发布 (秒, 默认 10)。"
             "防止无人应答时永久挂死。",
    )
    p_serve.add_argument(
        "--time-mode", choices=("hw", "yaw", "auto"), default="auto",
        help="R6.2 逐点时刻策略: hw=只用硬件时刻(缺则报错) / yaw=强制 yaw 外推 / "
             "auto=有硬件时刻就用，没有就走 yaw 外推 (默认)。",
    )
    p_serve.add_argument(
        "--n-scans", type=int, default=6,
        help="雷达线数，yaw 外推用 (MID360 = 6)。layer >= n_scans 的点会被丢弃。",
    )
    p_serve.add_argument(
        "--scan-rate", type=float, default=10.0,
        help="扫描频率 Hz，yaw 外推用 (决定固定角速度 omega = 0.361 * scan_rate deg/ms)。",
    )
    p_serve.add_argument(
        "--validate", action="store_true",
        help="R11: 开跑前先做契约自检，有 FAIL 就不启动（避免等 SLAM 跑飞才发现）",
    )
    p_serve.add_argument(
        "--eof-topic", default=None,
        help="Topic name for end-of-stream control frame (default: __eof)",
    )
    p_serve.add_argument(
        "--start", type=float, default=None,
        help="Start time in seconds (from file start)",
    )
    p_serve.add_argument(
        "--end", type=float, default=None,
        help="End time in seconds (from file start)",
    )
    p_serve.add_argument(
        "--max-frames", type=int, default=-1,
        help="Max frames to publish (-1 = all)",
    )
    p_serve.add_argument(
        "--warmup", type=float, default=0.0,
        help="绑定后先睡这么久再开始发布（秒）。ZMQ PUB 对当时还没连上的订阅者"
             "直接丢消息，消费端比 serve 晚起或还在重连窗口里时会丢掉开头几帧"
             "—— 对「同一条流跑两遍要逐点对齐」的验收是致命的。",
    )
    p_serve.add_argument(
        "--monitor", action="store_true",
        help="Print throughput stats every second",
    )
    p_serve.add_argument(
        "-v", "--verbose", action="store_true",
        help="Verbose logging",
    )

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
    elif args.command == "serve":
        _cmd_serve(args)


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


def _print_ready_line(backend) -> None:
    """
    D-2：serve 的启动就绪行 —— 一行 JSON 并 flush。

    ``{"event": "ready", "bind": "<实际绑定地址>"}``（单后端 zmq 的默认路径，
    如 ``tcp://*:5555``；IPC 为 ``ipc://...``，eCAL/ws 各自给自身通道地址）。
    消费端逐行读 stdout，非 JSON 的横幅/统计行自然被跳过。
    """
    addr = getattr(backend, "bind_address", "") or ""
    print(json.dumps({"event": "ready", "bind": addr}, ensure_ascii=False),
          flush=True)


def _cmd_serve(args) -> None:
    """启动数据服务。"""

    # R11：开跑前先做契约自检，有 FAIL 就不启动
    if getattr(args, "validate", False):
        from datatools.validate import summarize, validate_contract

        print("  --validate：开跑前契约自检")
        results = validate_contract(
            args.file or (args.config and ""),
            time_mode=getattr(args, "time_mode", "auto"),
            n_scans=getattr(args, "n_scans", 6),
            scan_rate=getattr(args, "scan_rate", 10.0),
        )
        if not summarize(results):
            print("\n  serve 已中止（--validate 发现 FAIL）。"
                  "加 --time-mode 或修数据源后重试；确认要忽略请用不带 --validate 的命令行。")
            sys.exit(1)
        print()

    # 若使用 --config，以 YAML 为基础，CLI 参数覆盖
    if args.config:
        ctx = Context.from_yaml(args.config)
        # 用 CLI 参数覆盖部分字段（非 None/默认值）
        if args.file:
            ctx._config.source_path = args.file
        if args.topics:
            ctx._config.topic_filter = set(t.strip() for t in args.topics.split(",") if t.strip())
        if args.speed != 1.0:
            ctx._config.playback_speed = args.speed
        if args.bind and args.bind != "tcp://*:5555":
            ctx._config.backend_config.zmq_bind_addr = args.bind
        if args.ws_port != 8765:
            ctx._config.backend_config.ws_port = args.ws_port
    else:
        if not args.file:
            print("error: file argument required (or use --config)", file=sys.stderr)
            sys.exit(1)
        topic_filter = None
        if args.topics:
            topic_filter = set(t.strip() for t in args.topics.split(",") if t.strip())
        start_ns = int(args.start * 1e9) if args.start is not None else None
        end_ns = int(args.end * 1e9) if args.end is not None else None

        config = Config(
            source_path=args.file,
            topic_filter=topic_filter,
            start_time_ns=start_ns,
            end_time_ns=end_ns,
            max_frames=args.max_frames,
            backend=args.backend,
            playback_speed=args.speed,
            max_inflight=args.max_inflight,
            ecal_max_inflight=getattr(args, "ecal_max_inflight", 0),
            ack_timeout=getattr(args, "ack_timeout", 10.0),
            time_mode=getattr(args, "time_mode", "auto"),
            n_scans=getattr(args, "n_scans", 6),
            scan_rate=getattr(args, "scan_rate", 10.0),
        )
        if args.eof_topic:
            from datatools.backend import frame_format as ff
            ff.EOF_TOPIC = args.eof_topic
        if "zmq" in args.backend:
            config.backend_config.zmq_bind_addr = args.bind
            config.backend_config.zmq_ipc = args.ipc
        if "ws" in args.backend:
            config.backend_config.ws_port = args.ws_port
        ctx = Context.from_config(config)

    print(f"  Data source : {ctx._config.source_path}")
    print(f"  Backend(s)  : {ctx._config.backend}")
    print(f"  Speed       : {ctx._config.playback_speed}x"
          + (" (full speed)" if ctx._config.playback_speed == 0 else ""))
    if args.max_inflight > 0:
        print(f"  Backpressure: max_inflight={args.max_inflight} "
              f"(zmq ack channel, timeout={args.ack_timeout}s)")
    if getattr(args, "ecal_max_inflight", 0) > 0:
        print(f"  Backpressure: ecal_max_inflight={args.ecal_max_inflight} "
              f"(ack channel, timeout={args.ack_timeout}s)")
    print(f"  Time mode   : {args.time_mode}"
          + (f" (n_scans={args.n_scans}, scan_rate={args.scan_rate}Hz)"
             if args.time_mode in ("yaw", "auto") else ""))
    if ctx._config.topic_filter:
        print(f"  Topic filter: {ctx._config.topic_filter}")
    print()

    # 监控线程（可选）
    stop_monitor = threading.Event()

    def _monitor_loop():
        last_published = 0
        last_time = time.time()
        while not stop_monitor.is_set():
            time.sleep(1.0)
            now = time.time()
            stats = ctx.stats
            published = stats.messages_published
            throughput = published - last_published
            elapsed = now - last_time
            rate = throughput / elapsed if elapsed > 0 else 0.0
            print(
                f"\r  [{published:>7d} msgs] "
                f"conv={stats.messages_converted:>7d} "
                f"skip={stats.messages_skipped:>7d} "
                f"rate={rate:6.0f} msg/s "
                f"uptime={now - ctx._stats.start_time:6.0f}s",
                end="", flush=True,
            )
            last_published = published
            last_time = now

    if args.monitor:
        monitor_thread = threading.Thread(target=_monitor_loop, daemon=True)
        monitor_thread.start()

    try:
        ctx.start()
        # D-2：就绪行。此刻所有选定 backend 已完成 bind / 发布通道建立，
        # 而 run() 一条消息都还没发 —— slam_runner 用它做子进程启动同步
        # （不必猜端口再探测）。多后端时每个已建立的通道各一行。
        # bind 失败会在这里之前抛异常，错误路径不会打出 ready。
        for backend in ctx.backends:
            _print_ready_line(backend)
        if args.warmup > 0:
            # 必须在 bind 之后、发布循环之前睡 —— 让消费端的 SUB 完成
            # ZMTP 握手 + SUBSCRIBE 递送。晚一秒都行，晚一毫秒都不行
            # （实测 ZF0701: 不加这个，第一帧 10Hz 有一半概率发不到）。
            print(f"  Warmup     : {args.warmup}s（等消费端连上再发）", flush=True)
            time.sleep(args.warmup)
        stats = ctx.run()
        print(f"\n  Done: {stats.summary()}")
    except KeyboardInterrupt:
        print("\n  Interrupted by user")
    finally:
        stop_monitor.set()
        ctx.stop()


if __name__ == "__main__":
    main()
