"""
datatools.cli — 命令行入口。

用法::

    # 列出 topic
    python -m datatools list /path/to/data.mcap
    python -m datatools list /path/to/data.mcap --filter imu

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
import logging
import sys
import threading
import time
from typing import Optional

from datatools.context import Context, Config

_logger = logging.getLogger("datatools")


def main() -> None:
    parser = argparse.ArgumentParser(
        prog="datatools",
        description="Cross-platform data bridge: MCAP/rosbag2 → Protobuf → Middleware",
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    # ── list 命令 ──
    p_list = subparsers.add_parser("list", help="List topics in a data file")
    p_list.add_argument("file", help="Path to MCAP/rosbag file")
    p_list.add_argument("--filter", help="Only show matching topics (substring)")

    # ── serve 命令 ──
    p_serve = subparsers.add_parser("serve", help="Start serving data via middleware backend")
    p_serve.add_argument("file", nargs="?", default=None,
                         help="Path to MCAP/rosbag file (omit when --config is used)")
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
        help="Playback speed multiplier (default: 1.0)",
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
        "--monitor", action="store_true",
        help="Print throughput stats every second",
    )
    p_serve.add_argument(
        "-v", "--verbose", action="store_true",
        help="Verbose logging",
    )

    args = parser.parse_args()

    # 设置日志级别
    verbose = getattr(args, "verbose", False)
    level = logging.DEBUG if verbose else logging.INFO
    logging.basicConfig(
        level=level,
        format="%(asctime)s [%(name)s] %(levelname)s: %(message)s",
        datefmt="%H:%M:%S",
    )

    if args.command == "list":
        _cmd_list(args.file, args.filter)
    elif args.command == "serve":
        _cmd_serve(args)


def _cmd_list(file_path: str, filter_str: Optional[str]) -> None:
    """列出文件中的所有 topic。"""
    config = Config(source_path=file_path)
    ctx = Context.from_config(config)

    try:
        topics = ctx.discover_topics()
        for t in topics:
            if filter_str and filter_str not in t.name and filter_str not in t.schema_name:
                continue
            print(f"{t.name:<50s} {t.schema_name:<40s} {t.message_count:>10d}")
        print(f"\nTotal: {len(topics)} topics")
    finally:
        ctx.stop()


def _cmd_serve(args) -> None:
    """启动数据服务。"""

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
        )
        if "zmq" in args.backend:
            config.backend_config.zmq_bind_addr = args.bind
            config.backend_config.zmq_ipc = args.ipc
        if "ws" in args.backend:
            config.backend_config.ws_port = args.ws_port
        ctx = Context.from_config(config)

    print(f"  Data source : {ctx._config.source_path}")
    print(f"  Backend(s)  : {ctx._config.backend}")
    print(f"  Speed       : {ctx._config.playback_speed}x")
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
        stats = ctx.run()
        print(f"\n  Done: {stats.summary()}")
    except KeyboardInterrupt:
        print("\n  Interrupted by user")
    finally:
        stop_monitor.set()
        ctx.stop()


if __name__ == "__main__":
    main()
