#!/usr/bin/env python3
"""
datatools 测试合集（子命令分发）。

用法::

    python -m datatools.tests.test_e2e            # 默认: e2e（合成 MCAP → CDR → proto → ZMQ → 消费验证）
    python -m datatools.tests.test_e2e node       # Node API 同进程（pub + sub + timer）
    python -m datatools.tests.test_e2e cross      # Node API 跨进程（发布/订阅分离进程）
    python -m datatools.tests.test_e2e ws         # WS 订阅端双模式（raw 1B-prefix + Foxglove v1）
    python -m datatools.tests.test_e2e all        # 依次全部（任一失败即退出码 1）

合并自原根目录的 test_node_api.py / test_node_cross_process.py /
test_ws_subscriber.py（原文件已删除，无外部引用）。
"""

from __future__ import annotations

import os
import struct
import sys
import threading
import time
import math
from typing import Dict, List, NamedTuple, Optional

import zmq

# ── 配置 datatools 导入路径 ──
_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _PROJECT_ROOT not in sys.path:
    sys.path.insert(0, _PROJECT_ROOT)

from datatools.source.mcap_source import McapSource
from datatools.transform.registry import ConverterRegistry
from datatools.backend.zmq_backend import ZmqBackend
from datatools.backend.base import BackendConfig
from datatools.backend import frame_format as ff

# proto
import datatools.proto
from datatools.proto.ros2_std.sensor_msgs.msg import Imu_pb2, PointCloud2_pb2


# ═══════════════════════════════════════════════════════════
# 构造测试 MCAP 文件
# ═══════════════════════════════════════════════════════════

def _make_imu_cdr(
    sec: int, ns: int,
    ax: float, ay: float, az: float,
    wx: float, wy: float, wz: float,
) -> bytes:
    """
    构造 ROS2 sensor_msgs/Imu 的 CDR 字节（用 CdrWriter 保证对齐正确）。

    字段顺序: header.stamp(sec+nanosec) / header.frame_id / orientation(4d) /
    orientation_cov(9d) / angular_velocity(3d) / angular_velocity_cov(9d) /
    linear_acceleration(3d) / linear_acceleration_cov(9d)
    """
    import io
    from mcap_ros2._cdr import CdrWriter

    buf = io.BytesIO()
    w = CdrWriter(buf)
    w.write_int32(sec)
    w.write_uint32(ns)
    w.write_string("")                                     # frame_id
    w.write_float64_array([0.0, 0.0, 0.0, 1.0])             # orientation
    w.write_float64_array([0.0] * 9)                        # orientation_cov
    w.write_float64_array([wx, wy, wz])                     # angular_velocity
    w.write_float64_array([0.0] * 9)                        # angular_velocity_cov
    w.write_float64_array([ax, ay, az])                     # linear_acceleration
    w.write_float64_array([0.0] * 9)                        # linear_acceleration_cov
    return buf.getvalue()


def _make_pointcloud2_cdr(
    sec: int, ns: int,
    x: List[float], y: List[float], z: List[float],
    line: Optional[List[int]] = None,
) -> bytes:
    """
    构造 ROS2 sensor_msgs/PointCloud2 的 CDR 字节（用 CdrWriter 保证对齐）。
    每个点: x (float32), y (float32), z (float32), intensity (float32),
            line (uint16)

    ``line`` 不能省：PointCloud2Converter 默认 ``time_mode=auto``，帧里既没有
    逐点硬件时刻时它会走 yaw 外推，而 yaw 外推**必须**有 line/ring 字段才能算出
    逐点时刻（见 time_extrap.yaw_time_offsets）。缺了会抛 TimeExtrapError。
    真实雷达本来也都有这个字段，之前夹具漏了才让 e2e 挂掉。
    """
    import io
    from mcap_ros2._cdr import CdrWriter

    n = len(x)
    assert len(y) == n and len(z) == n
    if line is None:
        line = [i % _PCL_N_LINES for i in range(n)]
    assert len(line) == n

    # x,y,z,intensity = 16B + line(uint16) = 18B，补齐到 20B
    point_step = 20

    buf = io.BytesIO()
    w = CdrWriter(buf)
    w.write_int32(sec)
    w.write_uint32(ns)
    w.write_string("")                          # frame_id
    w.write_uint32(1)                           # height
    w.write_uint32(n)                           # width
    fields = [
        ("x", 0, 7),    # float32 = datatype 7
        ("y", 4, 7),
        ("z", 8, 7),
        ("intensity", 12, 7),
        ("line", 16, 4),     # uint16 = datatype 4
    ]
    w.write_uint32(len(fields))
    for name, offset, dtype in fields:
        w.write_string(name)
        w.write_uint32(offset)
        w.write_uint8(dtype)
        w.write_uint32(1)                       # count
    w.write_boolean(False)                      # is_bigendian
    w.write_uint32(point_step)
    w.write_uint32(point_step * n)              # row_step
    data = bytearray()
    for i in range(n):
        data += struct.pack("<4fH", x[i], y[i], z[i], 0.5, line[i])
        data += b"\x00\x00"                     # 补齐 18 -> 20
    # ROS2 的 uint8[] data 是带 uint32 长度前缀的序列；
    # CdrWriter.write_bytes 只写裸字节，长度前缀需自行补上（parser 按带前缀读）。
    w.write_uint32(len(data))
    w.write_bytes(bytes(data))
    w.write_boolean(True)                       # is_dense
    return buf.getvalue()


# 点云夹具的扫描形状。**每条线至少要 2 个点**：yaw 外推把每条线的第一个点
# 当作锚点（用于定 yaw 起点）且不入输出，每线只有 1 个点会被全部丢光。
_PCL_N_LINES = 6
_PCL_PTS_PER_LINE = 4


def _make_scan_cloud() -> tuple:
    """
    造一帧像样的机械雷达点云：``_PCL_N_LINES`` 条线，每条线上 yaw 递增。

    Returns:
        (x, y, z, line) 四个等长列表
    """
    x, y, z, line = [], [], [], []
    for ln in range(_PCL_N_LINES):
        radius = 2.0 + 0.5 * ln              # 每条线半径不同，看起来像同心环
        for k in range(_PCL_PTS_PER_LINE):
            angle = 2.0 * math.pi * k / _PCL_PTS_PER_LINE
            x.append(radius * math.cos(angle))
            y.append(radius * math.sin(angle))
            z.append(0.1 * ln)
            line.append(ln)
    return x, y, z, line


def _create_test_mcap(path: str, num_imu: int = 10, num_pc: int = 5) -> None:
    """创建一个包含 Imu 和 PointCloud2 消息的 MCAP 测试文件。"""
    from mcap.writer import Writer

    with open(path, "wb") as f:
        writer = Writer(f)

        # mcap >=1.4 需显式 start() 写文件头 magic，否则产出无 magic 的坏文件
        # （读取端报 InvalidMagic），旧版行为不同，这里统一显式调用。
        writer.start()

        # 注册 schema
        schema_imu = writer.register_schema(
            name="sensor_msgs/msg/Imu",
            encoding="ros2msg",
            data=b"",
        )
        schema_pc = writer.register_schema(
            name="sensor_msgs/msg/PointCloud2",
            encoding="ros2msg",
            data=b"",
        )

        ch_imu = writer.register_channel(
            topic="/imu", message_encoding="cdr", schema_id=schema_imu
        )
        ch_pc = writer.register_channel(
            topic="/lidar/points", message_encoding="cdr", schema_id=schema_pc
        )

        # IMU messages
        for i in range(num_imu):
            cdr = _make_imu_cdr(
                sec=1700000000 + i, ns=0,
                ax=9.81, ay=0.0, az=0.0,
                wx=0.01 * i, wy=0.02 * i, wz=0.03 * i,
            )
            writer.add_message(
                channel_id=ch_imu,
                log_time=(1700000000 + i) * 1_000_000_000,
                data=cdr,
                publish_time=(1700000000 + i) * 1_000_000_000,
            )

        # PointCloud2 messages
        for i in range(num_pc):
            x, y, z, line = _make_scan_cloud()
            cdr = _make_pointcloud2_cdr(
                sec=1700000000 + i, ns=0,
                x=x, y=y, z=z, line=line,
            )
            writer.add_message(
                channel_id=ch_pc,
                log_time=(1700000000 + i) * 1_000_000_000,
                data=cdr,
                publish_time=(1700000000 + i) * 1_000_000_000,
            )

        writer.finish()

    size = os.path.getsize(path)
    print(f"  Created test MCAP: {path} ({size} bytes, "
          f"{num_imu} IMU + {num_pc} PCL frames)")


# ═══════════════════════════════════════════════════════════
# ZMQ 消费者
# ═══════════════════════════════════════════════════════════

class CollectedMsg(NamedTuple):
    topic: str
    payload: bytes
    version: int
    timestamp_ns: int


def start_zmq_consumer(
    connect_addr: str,
    topics: List[str],
    stop_event: threading.Event,
    results: Dict[str, CollectedMsg],
    expected_counts: Dict[str, int],
    timeout_s: float = 10.0,
    ready_event: "threading.Event | None" = None,
) -> None:
    """ZMQ SUB socket 消费线程。

    ready_event: 订阅设置完成后置位，供发布端同步。
        ZMQ PUB/SUB 存在 slow-joiner 问题 —— SUB 端 setsockopt(SUBSCRIBE)
        之后，订阅要异步传播到 PUB 端才会生效。若发布端不等这个信号就发，
        消息会被静默丢弃（实测 macOS 上 15 条全丢，Windows 上靠时序侥幸收到）。
        调用方拿到该事件后仍应留出少量传播余量。
    """
    ctx = zmq.Context()
    sub = ctx.socket(zmq.SUB)
    sub.connect(connect_addr)
    for t in topics:
        sub.setsockopt_string(zmq.SUBSCRIBE, t)

    if ready_event is not None:
        ready_event.set()

    poller = zmq.Poller()
    poller.register(sub, zmq.POLLIN)
    counts: Dict[str, int] = {}
    t0 = time.time()

    while not stop_event.is_set() and (time.time() - t0) < timeout_s:
        socks = dict(poller.poll(timeout=500))
        if sub in socks:
            topic_b, frame_b = sub.recv_multipart()
            topic = topic_b.decode("utf-8")
            # 载荷级格式（2026-10-14）：Frame1 **就是** proto 字节，没有帧头。
            # ⚠️ 不要再用 ff.parse_frame —— 它对裸 proto 会把前 9 个字节当帧头
            #    吃掉，返回一条被砍头的 payload（"收得到但字段少一截"）。
            # 时间戳同理：在消息自己的 header.stamp 里，帧里没有了。
            payload = frame_b
            version = ff.SCHEMA_VERSION_PROTO
            ts_ns = 0

            results[topic] = CollectedMsg(
                topic=topic, payload=payload, version=version, timestamp_ns=ts_ns
            )
            counts[topic] = counts.get(topic, 0) + 1

            # 检查是否所有 topic 都达到期望数量
            if all(
                counts.get(t, 0) >= expected_counts.get(t, 0)
                for t in expected_counts
            ):
                break

    sub.close()
    ctx.term()


# ═══════════════════════════════════════════════════════════
# E2E 测试
# ═══════════════════════════════════════════════════════════

def run_e2e_test(mcap_path: str, max_frames: int = 20,
                 bind_addr: str = "tcp://*:5555") -> bool:
    """
    完整 E2E 测试: MCAP → CDR → Proto → ZMQ → 消费验证。

    Returns:
        True 如果测试通过
    """
    print(f"  MCAP file : {mcap_path}")
    print(f"  Max frames: {max_frames}")
    print(f"  ZMQ bind  : {bind_addr}")
    print()

    # ── 1. 发现 topic ──
    source = McapSource(mcap_path)
    source.open()
    topics = source.discover()
    print(f"  Discovered {len(topics)} topics:")
    for t in topics:
        print(f"    {t.name:<50s} {t.schema_name:<40s} {t.message_count:>10d}")

    # 找到 Imu 和 PointCloud2 topic
    imu_topics = [t.name for t in topics if "Imu" in t.schema_name]
    lidar_topics = [t.name for t in topics if "PointCloud2" in t.schema_name]

    if not imu_topics:
        print("  WARN: No Imu topic found")
    if not lidar_topics:
        print("  WARN: No PointCloud2 topic found")

    target_topics = set(imu_topics[:1] + lidar_topics[:1])
    if not target_topics:
        print("  ERROR: No target topics found in MCAP file")
        source.close()
        return False
    print(f"  Target topics: {target_topics}")

    # ── 2. 启动 ZMQ 消费者 (后台线程) ──
    stop_event = threading.Event()
    results: Dict[str, CollectedMsg] = {}
    # 期望: 每个 topic 收到 1 条即可验证
    expected = {t: 1 for t in target_topics}
    connect_addr = bind_addr.replace("*", "localhost")

    consumer_thread = threading.Thread(
        target=start_zmq_consumer,
        args=(connect_addr, list(target_topics), stop_event, results, expected),
        daemon=True,
    )

    # ── 3. 启动 ZMQ 发布端 ──
    config = BackendConfig(name="zmq", zmq_bind_addr=bind_addr)
    backend = ZmqBackend(config)
    backend.start()
    time.sleep(0.1)  # 等待 socket 就绪

    # 注册 channel
    ch_map: Dict[str, int] = {}
    for topic_name in target_topics:
        ch = backend.advertise(topic_name)
        ch_map[topic_name] = ch

    # 启动消费者 (需要等 backend bind 完成)
    ready_event = threading.Event()
    consumer_thread = threading.Thread(
        target=start_zmq_consumer,
        args=(connect_addr, list(target_topics), stop_event, results, expected),
        kwargs={"ready_event": ready_event},
        daemon=True,
    )
    consumer_thread.start()

    # 必须等订阅真正生效再发，否则 PUB/SUB slow-joiner 会静默丢掉全部消息
    if not ready_event.wait(timeout=5):
        print("  ERROR: consumer 订阅未在 5s 内就绪")
        stop_event.set()
        consumer_thread.join(timeout=5)
        backend.stop()
        source.close()
        return False
    time.sleep(0.5)  # 订阅从 SUB 传播到 PUB 的余量

    # 转换器
    registry = ConverterRegistry()
    registry.register_standard_types()

    # ── 4. 读取 MCAP 并发布 ──
    published = 0
    converted = 0
    skipped = 0
    t0 = time.time()

    # 多读一些消息确保点云 topic 也被覆盖 (IMU 远多于 PCL)
    max_frames_total = max(50, max_frames * 10)
    for raw in source.iter_messages(topic_filter=target_topics, max_frames=max_frames_total):
        converted_msg = registry.convert(raw)
        if converted_msg is None:
            skipped += 1
            continue

        converted += 1
        ch = ch_map.get(converted_msg.topic)
        if ch is not None:
            backend.publish(ch, converted_msg.payload, converted_msg.timestamp_ns)
            published += 1

    elapsed = time.time() - t0
    print(f"\n  Published {published} msgs in {elapsed:.2f}s "
          f"(skipped {skipped}, converted {converted})")

    # ── 5. 等待消费者收集到所有 topic ──
    deadline = time.time() + 5
    while time.time() < deadline:
        if all(t in results for t in target_topics):
            break
        time.sleep(0.2)
    stop_event.set()
    consumer_thread.join(timeout=5)

    # ── 6. 验证收到的 protobuf 消息 ──
    print("\n  === Validation ===")
    success = True
    for topic in target_topics:
        msg = results.get(topic)
        if msg is None:
            print(f"  FAIL: {topic} — no message received")
            success = False
            continue

        # 转换器输出标准 ROS2 proto（ros2_std），按 schema 路由校验
        if "Imu" in topic:
            imu = Imu_pb2.Imu()
            imu.ParseFromString(msg.payload)
            ts = imu.header.stamp.sec + imu.header.stamp.nanosec * 1e-9
            print(f"  OK: {topic}")
            print(f"      stamp={ts:.6f}s frame_id={imu.header.frame_id!r}")
            print(f"      wx={imu.angular_velocity.wx:.4f} wy={imu.angular_velocity.wy:.4f} "
                  f"wz={imu.angular_velocity.wz:.4f}")
            print(f"      ax={imu.linear_acceleration.ax:.4f} ay={imu.linear_acceleration.ay:.4f} "
                  f"az={imu.linear_acceleration.az:.4f}")

            if abs(imu.linear_acceleration.ax - 9.81) > 0.1:
                print(f"      WARN: expected ax≈9.81, got {imu.linear_acceleration.ax}")
        elif "PointCloud2" in topic or "points" in topic:
            pc = PointCloud2_pb2.PointCloud2()
            pc.ParseFromString(msg.payload)
            n_points = pc.width * pc.height
            print(f"  OK: {topic}")
            print(f"      stamp={pc.header.stamp.sec + pc.header.stamp.nanosec * 1e-9:.6f}s "
                  f"width={pc.width} height={pc.height} point_step={pc.point_step}")
            if n_points > 0:
                print(f"      data bytes={len(pc.data)} (expect {n_points * pc.point_step})")
                if len(pc.data) != n_points * pc.point_step:
                    print(f"      WARN: data size mismatch")

    # ── 清理 ──
    backend.stop()
    source.close()

    if success:
        print("\n  ✅ E2E test PASSED")
    else:
        print("\n  ❌ E2E test FAILED")

    return success


def run_self_test() -> bool:
    """
    自测模式：构造 MCAP → 读取 → CDR → Proto → ZMQ → 消费验证。
    不依赖外部 MCAP 文件。
    """
    import tempfile

    print("  Self-test mode (creating synthetic MCAP)")

    # 创建临时 MCAP 文件
    tmpdir = tempfile.mkdtemp(prefix="datatools_test_")
    mcap_path = os.path.join(tmpdir, "test_data.mcap")
    _create_test_mcap(mcap_path, num_imu=10, num_pc=5)

    # 运行 E2E 测试
    success = run_e2e_test(mcap_path, max_frames=10)

    # 清理
    os.remove(mcap_path)
    os.rmdir(tmpdir)
    return success


def main() -> None:
    import argparse
    parser = argparse.ArgumentParser(description="datatools 测试合集")
    parser.add_argument("suite", nargs="?", default="e2e",
                        choices=["e2e", "node", "cross", "ws", "all"],
                        help="要运行的测试套件（默认 e2e）")
    parser.add_argument("mcap_file", nargs="?", help="e2e 用: Path to MCAP file")
    parser.add_argument("--max-frames", type=int, default=20,
                        help="e2e 用: Max frames per topic")
    parser.add_argument("--bind", default="tcp://*:5555",
                        help="e2e 用: ZMQ bind address")
    args = parser.parse_args()

    suites = {
        "e2e": _run_e2e_suite,
        "node": _run_node_suite,
        "cross": _run_cross_suite,
        "ws": _run_ws_suite,
    }

    if args.suite == "all":
        order = ["e2e", "node", "cross", "ws"]
    else:
        order = [args.suite]

    failed = []
    for name in order:
        ok = suites[name](args)
        if not ok:
            failed.append(name)

    if failed:
        print(f"\n❌ FAILED suites: {', '.join(failed)}")
        sys.exit(1)
    print(f"\n✅ ALL REQUESTED SUITES PASSED ({', '.join(order)})")
    sys.exit(0)


def _run_e2e_suite(args) -> bool:
    if args.mcap_file:
        return run_e2e_test(args.mcap_file, args.max_frames, args.bind)
    return run_self_test()


def _run_node_suite(args) -> bool:
    """原根目录 test_node_api.py：Node API 同进程 pub + sub + timer。"""
    return _node_api_impl()


def _node_api_impl() -> bool:
    from datatools.node import Node
    from datatools.proto.ros2_std.sensor_msgs.msg import Imu_pb2 as _imu_pb2

    result = {"received": 0, "timer_fired": 0}
    lock = threading.Lock()

    def on_imu(msg):
        with lock:
            result["received"] += 1

    def tick():
        with lock:
            result["timer_fired"] += 1

    print("=" * 60)
    print("  Node API — E2E Test (pub + sub + timer)")
    print("=" * 60)

    node = Node(node_name="test_node", backend="zmq",
                bind_addr="tcp://*:5555", connect_addr="tcp://localhost:5555")
    node.start()
    sub = node.create_subscription("/imu", _imu_pb2.Imu, on_imu)
    timer = node.create_timer(0.1, tick)
    pub = node.create_publisher("/imu", _imu_pb2.Imu)
    time.sleep(1.0)  # ZMQ SUB 慢启动

    for i in range(50):
        imu = _imu_pb2.Imu()
        imu.header.stamp.sec = 100
        imu.header.stamp.nanosec = i * 10_000_000
        imu.angular_velocity.x = 0.001 * i
        imu.linear_acceleration.x = 9.81
        pub.publish(imu)
        time.sleep(0.01)

    deadline = time.time() + 5.0
    with lock:
        while result["received"] < 50 and time.time() < deadline:
            time.sleep(0.1)
    with lock:
        received, timer_fired = result["received"], result["timer_fired"]
    node.destroy()

    ok = received >= 45 and timer_fired >= 5
    print(f"  IMU received: {received}/50   Timer fired: {timer_fired}")
    print(f"  {'✅ NODE API TEST PASSED' if ok else '❌ NODE API TEST FAILED'}")
    return ok


def _run_cross_suite(args) -> bool:
    """原根目录 test_node_cross_process.py：Node API 跨进程。"""
    return _node_cross_process_impl()


def _node_cross_process_impl() -> bool:
    import subprocess
    from datatools.node import Node
    from datatools.proto.ros2_std.sensor_msgs.msg import Imu_pb2 as _imu_pb2
    from datatools.proto.ros2_std.sensor_msgs.msg import PointCloud2_pb2 as _pcl_pb2

    publisher_script = r"""
import sys, os, time, struct
sys.path.insert(0, os.environ["DATATOOLS_DIR"])
import datatools.proto
from datatools.node import Node
from datatools.proto.ros2_std.sensor_msgs.msg import Imu_pb2, PointCloud2_pb2, PointField_pb2

node = Node(node_name="pub_node", backend="zmq",
            bind_addr="tcp://*:5566", connect_addr="tcp://localhost:5566")
node.start()
pub_imu = node.create_publisher("/imu", Imu_pb2.Imu)
pub_pcl = node.create_publisher("/pcl", PointCloud2_pb2.PointCloud2)
time.sleep(1.5)
for i in range(30):
    imu = Imu_pb2.Imu()
    imu.header.stamp.sec = 200
    imu.header.stamp.nanosec = i * 10_000_000
    imu.linear_acceleration.x = 9.81
    imu.angular_velocity.z = 0.01 * i
    pub_imu.publish(imu)
    time.sleep(0.005)
for j in range(5):
    pcl = PointCloud2_pb2.PointCloud2()
    pcl.header.stamp.sec = 200
    pcl.header.stamp.nanosec = (j + 1) * 100_000_000
    pcl.height = 1
    pcl.width = 10
    pcl.point_step = 4
    pcl.row_step = 40
    pcl.is_dense = True
    pf = pcl.fields.add()
    pf.name = "x"; pf.offset = 0; pf.datatype = 7; pf.count = 1
    pcl.data = struct.pack("<10f", *[float(j*10+k) for k in range(10)])
    pub_pcl.publish(pcl)
    time.sleep(0.01)
time.sleep(2.0)
node.destroy()
print("[pub] done")
"""

    print("=" * 60)
    print("  Node API — Cross-Process Test")
    print("=" * 60)

    env = os.environ.copy()
    env["DATATOOLS_DIR"] = _PROJECT_ROOT
    pub_proc = subprocess.Popen(
        [sys.executable, "-c", publisher_script],
        env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

    received = {"imu": 0, "pcl": 0}
    lock = threading.Lock()

    def on_imu(msg):
        with lock:
            received["imu"] += 1

    def on_pcl(msg):
        with lock:
            received["pcl"] += 1

    node = Node(node_name="sub_node", backend="zmq",
                bind_addr="tcp://*:5567", connect_addr="tcp://localhost:5566")
    node.start()
    node.create_subscription("/imu", _imu_pb2.Imu, on_imu)
    node.create_subscription("/pcl", _pcl_pb2.PointCloud2, on_pcl)

    deadline = time.time() + 30
    while time.time() < deadline:
        time.sleep(0.5)
        with lock:
            if received["imu"] >= 30 and received["pcl"] >= 5:
                break
        if pub_proc.poll() is not None:
            time.sleep(1.0)
            break

    try:
        pub_proc.wait(timeout=5)
    except Exception:
        pub_proc.kill()
    pub_out = pub_proc.stdout.read() if pub_proc.stdout else ""
    node.destroy()

    with lock:
        imu_count, pcl_count = received["imu"], received["pcl"]

    ok = imu_count >= 25 and pcl_count >= 4
    print(f"  IMU: {imu_count}/30   PCL: {pcl_count}/5")
    print(f"  {'✅ CROSS-PROCESS TEST PASSED' if ok else '❌ CROSS-PROCESS TEST FAILED'}")
    return ok


def _run_ws_suite(args) -> bool:
    """原根目录 test_ws_subscriber.py：WS 订阅端双模式。"""
    return _ws_subscriber_impl()


def _ws_subscriber_impl() -> bool:
    import asyncio
    import json
    from datatools.subscriber.base import SubConfig
    from datatools.subscriber import create_sub_backend
    from datatools.subscriber.ws_subscriber import WsSubBackend
    from datatools.backend.factory import BackendFactory

    ws_port_raw = 8899
    ws_port_foxglove = 8901

    # --- 模式 1：raw 1B-type 前缀流（模拟 run_slam_test_v2.py）---
    def test_raw_prefix_mode() -> bool:
        print(f"\nTEST 1: raw 1B-type prefix WS (port {ws_port_raw})")
        import websockets

        received = []
        srv_ready = threading.Event()
        srv_sent = threading.Event()

        async def handle_client(ws):
            for i in range(20):
                msg = Imu_pb2.Imu()
                h = type(msg.header)()
                h.stamp.sec = 100 + i // 100
                h.stamp.nanosec = (i % 100) * 10_000_000
                h.frame_id = "imu"
                msg.header.CopyFrom(h)
                msg.angular_velocity.y = 0.001 * i
                msg.linear_acceleration.z = 9.81
                try:
                    await ws.send(bytes([0x01]) + msg.SerializeToString())
                except Exception:
                    break
                await asyncio.sleep(0.005)
            srv_sent.set()
            await asyncio.sleep(3.0)

        async def run_server():
            async with websockets.serve(handle_client, "0.0.0.0", ws_port_raw):
                srv_ready.set()
                await asyncio.Future()

        t = threading.Thread(target=lambda: asyncio.run(run_server()), daemon=True)
        t.start()
        srv_ready.wait(timeout=5.0)

        cfg = SubConfig(name="ws", ws_url=f"ws://localhost:{ws_port_raw}",
                        ws_raw_prefix=True)
        sub = WsSubBackend(cfg)
        sub.start()
        handle = sub.subscribe("/imu")
        sub.add_callback(handle, lambda topic, payload: received.append(payload))
        sub.set_type_mapping(0x01, "/imu")

        srv_sent.wait(timeout=5.0)
        for _ in range(20):
            if len(received) >= 15:
                break
            time.sleep(0.1)

        ok = len(received) >= 15
        print(f"  raw-mode: received {len(received)}/20 frames")
        sub.stop()
        return ok

    # --- 模式 2：标准 Foxglove WS（WsBackend 作为 server）---
    def test_foxglove_mode() -> bool:
        print(f"\nTEST 2: standard Foxglove WS (port {ws_port_foxglove})")

        cfg = BackendConfig(name="ws", ws_port=ws_port_foxglove)
        wsb = BackendFactory.create(cfg)
        wsb.start()
        ch_id = wsb.advertise("/imu")
        time.sleep(0.5)

        sub_cfg = SubConfig(name="ws", ws_url=f"ws://localhost:{ws_port_foxglove}",
                            ws_raw_prefix=False)
        sub = WsSubBackend(sub_cfg)
        sub.start()
        handle = sub.subscribe("/imu")
        received = []
        sub.add_callback(handle, lambda topic, payload: received.append(payload))
        time.sleep(0.5)

        for i in range(30):
            msg = Imu_pb2.Imu()
            h = type(msg.header)()
            h.stamp.sec = 200 + i // 100
            h.stamp.nanosec = (i % 100) * 10_000_000
            h.frame_id = "imu"
            msg.header.CopyFrom(h)
            msg.linear_acceleration.z = 9.81
            ts_ns = h.stamp.sec * 1_000_000_000 + h.stamp.nanosec
            wsb.publish(ch_id, msg.SerializeToString(), ts_ns)
            time.sleep(0.02)

        time.sleep(2.0)
        ok = len(received) >= 10
        print(f"  foxglove-mode: received {len(received)}/30 frames")
        sub.stop()
        wsb.stop()
        return ok

    overall = True
    for fn in (test_raw_prefix_mode, test_foxglove_mode):
        try:
            overall = fn() and overall
        except Exception as e:
            print(f"  ❌ {fn.__name__} error: {e}")
            import traceback
            traceback.print_exc()
            overall = False

    print(f"\n  WS SUBSCRIBER E2E: {'PASS' if overall else 'FAIL'}")
    return overall


if __name__ == "__main__":
    main()
