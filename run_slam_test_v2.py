#!/usr/bin/env python3
"""
run_slam_test_v2.py — Standalone Odometry Test with Standard ROS2 Proto

Pipeline:
  1. Use datatools framework to read MCAP data + CDR parse + convert to standard ROS2 proto
  2. Stream protobuf messages via raw WebSocket (1B type prefix format, compatible with C++ ws_interface.cc)
  3. C++ standalone_odometry connects, processes SLAM, outputs trajectory + PCD
  4. Monitor progress and check results

Data flow:
  MCAP (CDR) → datatools.source + datatools.transform (standard ROS2 proto)
    → WebSocket server (1B type + protobuf payload)
    → standalone_odometry C++ (sensor_msgs::msg::pb::Imu / PointCloud2)
    → SLAM result (traj + PCD files)

Usage:
  python run_slam_test_v2.py --quick      # 50 LiDAR frames, 120s timeout
  python run_slam_test_v2.py --medium     # 300 LiDAR frames, 180s timeout
  python run_slam_test_v2.py              # full dataset
"""
import sys
import os
import time
import struct
import subprocess
import threading
import asyncio

SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))

# Ensure datatools is importable
DATATOOLS_DIR = os.path.join(SCRIPT_DIR, "datatools")
if DATATOOLS_DIR not in sys.path:
    sys.path.insert(0, SCRIPT_DIR)

# datatools import triggers proto sys.path injection
import datatools.proto  # noqa: F401

MCAP_FILE = os.environ.get("DATATOOLS_MCAP_FILE", "/home/admins/projects/temp/ZF0701.mcap")
ODOMETRY_BIN = os.environ.get("DATATOOLS_ODOMETRY_BIN") or next(
    (p for p in [
        os.path.join(SCRIPT_DIR, "standalone_odometry/build/windows/x64/release/standalone_odometry.exe"),
        os.path.join(SCRIPT_DIR, "standalone_odometry/build_lnx/standalone_odometry"),
        os.path.join(SCRIPT_DIR, "standalone_odometry/build/standalone_odometry"),
    ] if os.path.exists(p)),
    os.path.join(SCRIPT_DIR, "standalone_odometry/build/standalone_odometry"),
)

def kill_odometry():
    """跨平台清理旧 odometry 进程（Windows 无 pkill）。"""
    if os.name == "nt":
        subprocess.run(["taskkill", "/F", "/IM", "standalone_odometry.exe"],
                       capture_output=True)
    else:
        subprocess.run(["pkill", "-f", "standalone_odometry"], capture_output=True)
CONFIG_FILE = os.environ.get("DATATOOLS_CONFIG_FILE") or os.path.join(
    SCRIPT_DIR, "standalone_odometry/config/config_vanjee.yaml")
RESULT_DIR = os.path.join(SCRIPT_DIR, "standalone_odometry/result")
WS_PORT = 8765

# Message type bytes (must match ws_interface.cc)
MSG_LIDAR_FRAME = 0x01
MSG_IMU_DATA = 0x02


def build_stream_gen(mcap_path: str, max_frames: int = -1):
    """
    流式转换生成器：MCAP (CDR) → 标准 ROS2 proto，边读边转边产出。

    取代旧的 build_data_queue（全量攒 list 对 1GB LiDAR 数据会 OOM），
    内存占用有界（同一时刻只保留一条消息的 protobuf）。
    Yields (msg_type, proto_bytes) tuples, ready for WebSocket streaming.
    """
    # RosbagSource 自动嗅探容器：MCAP / ROS1 bag(.bag) 都可直接喂入
    from datatools.source.rosbag_source import RosbagSource
    from datatools.transform.registry import ConverterRegistry

    registry = ConverterRegistry()
    registry.register_standard_types()

    source = RosbagSource(mcap_path)
    source.open()
    lidar_count = 0
    # 达到 LiDAR 帧数上限后，超过最后帧结束时刻（+200ms 余量）的后续消息
    # （主要是 IMU）不再发送——否则 quick/medium 模式仍会推完全部 IMU，
    # 白白拖到超时。尾部 IMU 对 SLAM 无用（syncPackage 只消费 lidar_end 之前的）。
    cutoff_ns = None
    try:
        for raw in source.iter_messages():
            if cutoff_ns is not None and raw.timestamp_ns > cutoff_ns:
                break

            # Identify which message type
            if "Imu" in raw.schema_name:
                msg_type = MSG_IMU_DATA
            elif "PointCloud2" in raw.schema_name or "CustomMsg" in raw.schema_name:
                # CustomMsg (livox) 由 LivoxCustomMsgConverter 转为标准 PointCloud2 proto
                msg_type = MSG_LIDAR_FRAME
            else:
                continue

            # Apply max_frames limit to LiDAR only (skip before convert = cheap drain)
            if msg_type == MSG_LIDAR_FRAME and max_frames > 0 and lidar_count >= max_frames:
                continue

            converted = registry.convert(raw)
            if converted is None:
                continue

            if msg_type == MSG_LIDAR_FRAME:
                lidar_count += 1
                if max_frames > 0 and lidar_count >= max_frames:
                    cutoff_ns = raw.timestamp_ns + 200_000_000  # +200ms
            yield msg_type, converted.payload
    finally:
        source.close()


def run_websocket_server(stream_gen, ws_port: int, server_ready: threading.Event):
    """
    Run a simple WebSocket server that streams protobuf messages to one client.

    stream_gen 是共享的流式生成器：连接断开后重连会从流的中断处继续
    （不是从头重发）。发送端受 C++ 处理速度的 TCP 背压自然限速。
    """
    import websockets

    state = {"connected": False, "sent": 0, "lidar_sent": 0}

    async def handle_client(ws):
        if not state["connected"]:
            print(f"  ✅ C++ client connected!", flush=True)
            state["connected"] = True
        else:
            print(f"  🔄 C++ client reconnected (continuing from stream position)", flush=True)

        t0 = time.time()
        sent_this = 0
        try:
            for msg_type, proto_bytes in stream_gen:
                packed = bytes([msg_type]) + proto_bytes
                await ws.send(packed)
                sent_this += 1
                state["sent"] += 1
                if msg_type == MSG_LIDAR_FRAME:
                    state["lidar_sent"] += 1
                    if state["lidar_sent"] % 100 == 0:
                        print(f"  Sent {state['lidar_sent']} LiDAR frames ({time.time()-t0:.0f}s)", flush=True)
                await asyncio.sleep(0.0002)
            print(f"  ✅ Stream complete: {state['sent']} msgs in {time.time()-t0:.1f}s", flush=True)
        except Exception as e:
            print(f"  Send stopped after {sent_this} msgs: {e}", flush=True)
        # handler 返回 → 连接关闭 → C++ 端置位 slam_stopped 并 flush 轨迹

    async def main():
        async with websockets.serve(handle_client, "0.0.0.0", ws_port):
            server_ready.set()
            print(f"  WS server ready on ws://0.0.0.0:{ws_port}", flush=True)
            print(f"  ⏳ Waiting for standalone_odometry to connect...")
            sys.stdout.flush()
            await asyncio.Future()

    t = threading.Thread(target=lambda: asyncio.run(main()), daemon=True)
    t.start()
    server_ready.wait(timeout=10)
    time.sleep(0.5)


def check_results():
    """Check SLAM output files."""
    print("\n" + "=" * 60)
    print("PHASE 4: RESULTS")
    print("=" * 60)

    traj_dir = os.path.join(RESULT_DIR, "traj")
    traj_files = sorted(os.listdir(traj_dir)) if os.path.isdir(traj_dir) else []
    total_poses = 0
    for tf in traj_files[-5:]:
        fpath = os.path.join(traj_dir, tf)
        try:
            with open(fpath) as f:
                total_poses = sum(1 for _ in f)
            print(f"  {tf}: {total_poses} poses")
        except:
            pass

    pcd_dir = os.path.join(RESULT_DIR, "PCD")
    pcd_dirs = sorted(os.listdir(pcd_dir)) if os.path.isdir(pcd_dir) else []
    pcd_count = 0
    pcd_size = 0
    for pd in pcd_dirs[:5]:
        pd_path = os.path.join(pcd_dir, pd)
        if os.path.isdir(pd_path):
            pcds = [f for f in os.listdir(pd_path) if f.endswith('.pcd')]
            pcd_count += len(pcds)
            pcd_size += sum(os.path.getsize(os.path.join(pd_path, f)) for f in pcds)
    print(f"  PCD: {pcd_count} files, {pcd_size/1024/1024:.1f} MB")

    print("\n" + "=" * 65)
    if total_poses > 0:
        print(f"  ✅ TEST PASSED — {total_poses} trajectory poses generated")
    else:
        print(f"  ⚠️  No trajectory found — check odometry_test.log")
    print("=" * 65)


def main():
    import signal

    print("\n" + "=" * 65)
    print("  🚀 STANDALONE ODOMETRY — STANDARD ROS2 PROTO TEST (datatools)")
    print("=" * 65)

    # Parse args
    max_frames = -1
    timeout = 300
    for arg in sys.argv[1:]:
        if arg.startswith("--frames="):
            max_frames = int(arg.split("=")[1])
        elif arg == "--quick":
            max_frames = 50
            timeout = 120
        elif arg == "--medium":
            max_frames = 300
            timeout = 180
        elif arg.startswith("--timeout="):
            timeout = int(arg.split("=")[1])

    mode = "FULL" if max_frames <= 0 else f"{max_frames} frames"
    print(f"Mode: {mode}, Timeout: {timeout}s")
    sys.stdout.flush()

    # Check C++ binary exists
    if not os.path.exists(ODOMETRY_BIN):
        print(f"\n❌ C++ binary not found: {ODOMETRY_BIN}")
        print("   Build it first: cd standalone_odometry && cmake -B build && cmake --build build -j4")
        sys.exit(1)

    # Clean up old processes
    kill_odometry()
    time.sleep(1)

    # Clean old results
    for d in ["temp", "traj", "PCD"]:
        dpath = os.path.join(RESULT_DIR, d)
        if os.path.isdir(dpath):
            for f in os.listdir(dpath):
                fp = os.path.join(dpath, f)
                if os.path.isfile(fp):
                    os.remove(fp)

    # Phase 1: Discover topics (流式转换在发送时进行，不预载数据)
    print("\n" + "=" * 60)
    print("PHASE 1: input data via datatools (standard ROS2 proto)")
    print("=" * 60)
    print(f"File: {MCAP_FILE}")
    sys.stdout.flush()

    from datatools.source.rosbag_source import RosbagSource
    src = RosbagSource(MCAP_FILE)
    src.open()
    print(f"  Container   : {src.format}")
    topics = src.discover()
    lidar_count = imu_count = 0
    for t in topics:
        print(f"  {t.name}: {t.schema_name} (count={t.message_count})")
        if "PointCloud2" in t.schema_name or "CustomMsg" in t.schema_name:
            lidar_count = t.message_count
        elif "Imu" in t.schema_name:
            imu_count = t.message_count
    src.close()
    if max_frames > 0:
        lidar_count = min(lidar_count, max_frames)
    if lidar_count == 0:
        print("❌ No LiDAR data found!")
        sys.exit(1)
    print(f"\n📊 Data: {lidar_count} LiDAR + {imu_count} IMU (streaming conversion)")
    sys.stdout.flush()

    # Phase 2: Start WebSocket server
    print("\n" + "=" * 60)
    print(f"PHASE 2: WebSocket server on port {WS_PORT}")
    print("=" * 60)
    sys.stdout.flush()

    # Phase 2: Start WebSocket server (流式生成器在连接建立后才开始消费)
    print("\n" + "=" * 60)
    print(f"PHASE 2: WebSocket server on port {WS_PORT}")
    print("=" * 60)
    sys.stdout.flush()

    stream_gen = build_stream_gen(MCAP_FILE, max_frames)
    server_ready = threading.Event()
    run_websocket_server(stream_gen, WS_PORT, server_ready)

    # Phase 3: Start standalone_odometry
    print("\n" + "=" * 60)
    print(f"PHASE 3: standalone_odometry (standard ROS2 proto)")
    print("=" * 60)
    print(f"Config: {CONFIG_FILE}")
    sys.stdout.flush()

    odom_log = os.path.join(SCRIPT_DIR, "odometry_test.log")
    with open(odom_log, 'w') as lf:
        proc = subprocess.Popen(
            [ODOMETRY_BIN, f"--config_file={CONFIG_FILE}", f"--ws_url=ws://localhost:{WS_PORT}"],
            stdout=lf, stderr=subprocess.STDOUT, cwd=SCRIPT_DIR,
        )
        print(f"PID: {proc.pid}", flush=True)

        t0 = time.time()
        last_count = 0
        while time.time() - t0 < timeout:
            time.sleep(5)

            if proc.poll() is not None:
                print(f"Odometry exited with code {proc.poll()} at {time.time()-t0:.0f}s", flush=True)
                break

            try:
                with open(odom_log) as f:
                    log = f.read()
            except:
                log = ""

            if "Standalone Odometry Node Ends" in log:
                print(f"✅ Odometry finished at {time.time()-t0:.0f}s!", flush=True)
                time.sleep(2)
                break

            frame_lines = [l for l in log.split('\n') if 'Lidar frame' in l]
            current = len(frame_lines)
            if current > last_count:
                print(f"  {current}/{lidar_count} frames ({time.time()-t0:.0f}s)", flush=True)
                last_count = current

            if "connected" in log.lower() and last_count == 0:
                print(f"  ✅ Connected to WS server!", flush=True)

            for line in log.split('\n')[-3:]:
                if 'ERROR' in line or 'WARNING' in line or 'Lidar' in line:
                    print(f"     {line.strip()}", flush=True)

        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=10)
            except:
                proc.kill()
            print(f"⏹️  Terminated after {time.time()-t0:.0f}s", flush=True)

    # Cleanup
    kill_odometry()
    time.sleep(1)

    # Phase 4: Check results
    check_results()


if __name__ == "__main__":
    main()
