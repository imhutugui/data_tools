#!/usr/bin/env python3
"""互验②：Python WsBackend (raw 模式) → C++ WsSubscriber (raw)。

Python 端用 datatools WsBackend 以 raw 格式发布：
  text  {"op":"advertise","id":"1","channel":{...}}
  text  {"op":"binary","channel":"1"}
  bin   [8B 大端 ts_ns] + [Imu payload]
C++ WsSubscriber 以 Raw 协议订阅，RESULT received=N 即为帧解析正确。

用法: py_ws_backend_to_cxx.py <port> <frames> <cxx_consumer_bin> <pyproto_dir>
"""

import os
import subprocess
import sys
import time
import types

_here = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(_here)))
sys.path.insert(0, REPO_ROOT)
sys.path.insert(0, sys.argv[4])

try:
    import mcap_ros2  # noqa: F401
except ImportError:
    _m = types.ModuleType("mcap_ros2")
    sys.modules.setdefault("mcap_ros2", _m)
    _c = types.ModuleType("mcap_ros2._cdr")
    _c.CdrReader = object
    sys.modules.setdefault("mcap_ros2._cdr", _c)

from sensor_msgs.msg import Imu_pb2  # noqa: E402
from datatools.backend.base import BackendConfig  # noqa: E402
from datatools.backend.ws_backend import WsBackend  # noqa: E402


def main() -> int:
    port, frames = int(sys.argv[1]), int(sys.argv[2])
    consumer_bin = sys.argv[3]

    backend = WsBackend(BackendConfig(name="ws", ws_host="0.0.0.0", ws_port=port))
    backend.start()
    ch = backend.advertise("/sensor_msgs/Imu")

    # C++ 订阅端（连接 → advertise → subscribe → 收帧），主线程同时发布
    consumer = subprocess.Popen(
        [consumer_bin, f"ws://127.0.0.1:{port}", "/sensor_msgs/Imu", "raw",
         str(frames), "30"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)

    # 等 C++ 连接就绪，再发帧
    time.sleep(1.5)
    for seq in range(frames):
        imu = Imu_pb2.Imu()
        imu.header.frame_id = "imu"
        ts_ns = time.time_ns()
        imu.header.stamp.sec = ts_ns // 1_000_000_000
        imu.header.stamp.nanosec = ts_ns % 1_000_000_000
        imu.angular_velocity.x = float(seq)
        imu.linear_acceleration.z = 9.81
        payload = imu.SerializeToString()
        backend.publish(ch, payload, ts_ns)
        time.sleep(0.002)
    print(f"[py] published {frames} frames")

    out, _ = consumer.communicate(timeout=60)
    result_line = ""
    for line in out.splitlines():
        if "RESULT" in line:
            result_line = line.strip()

    backend.stop()

    ok = consumer.returncode == 0
    print(f"[py] consumer rc={consumer.returncode} {result_line}")
    # Python 侧确认自己真的广播了 frames 帧（stats 按 channel 计数）
    stats = backend.stats() if hasattr(backend, "stats") else {}
    print(f"[py] published_stats={stats}")
    if not ok:
        print("[py] FAIL")
        return 1
    print("[py] PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
