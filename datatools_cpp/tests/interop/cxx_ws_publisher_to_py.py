#!/usr/bin/env python3
"""互验①：C++ WsPublisher (raw 模式) → Python WsSubBackend。

C++ 端以 Python WsBackend 兼容的 raw 格式发布 Imu protobuf：
  text  {"op":"advertise","id":"1","channel":{...}}
  text  {"op":"binary","channel":"1"}
  bin   [8B 大端 ts_ns] + [Imu payload]
Python WsSubBackend 订阅、解码、分发回调；这里用 pb2 真解析并校验
序号连续性与时间戳。

注：raw 格式的二进制帧不含 channel id，Python 端按订阅的 topic 广播分发，
因此本场景只用单 topic（多 topic 由 foxglove 场景覆盖）。

用法: cxx_ws_publisher_to_py.py <port> <frames> <cxx_publisher_bin> <pyproto_dir>
"""

import base64
import os
import struct
import sys
import time
import types

# 仓库根加入 sys.path（python3 script.py 的 sys.path[0] 是脚本目录）
_here = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(_here)))
sys.path.insert(0, REPO_ROOT)

# datatools/__init__ 会连带导入 transform → mcap_ros2（互验用不到，缺则 stub）
try:
    import mcap_ros2  # noqa: F401
except ImportError:
    _m = types.ModuleType("mcap_ros2")
    sys.modules.setdefault("mcap_ros2", _m)
    _c = types.ModuleType("mcap_ros2._cdr")
    _c.CdrReader = object
    sys.modules.setdefault("mcap_ros2._cdr", _c)

sys.path.insert(0, sys.argv[4])  # 本机 protoc 生成的 pb2 目录

from sensor_msgs.msg import Imu_pb2  # noqa: E402
from datatools.subscriber.base import SubConfig  # noqa: E402
from datatools.subscriber.ws_subscriber import WsSubBackend  # noqa: E402


def main() -> int:
    port, frames = int(sys.argv[1]), int(sys.argv[2])

    received = []

    cfg = SubConfig(name="ws", ws_url=f"ws://127.0.0.1:{port}", ws_raw_prefix=False)
    sub = WsSubBackend(cfg)
    sub.start()
    h = sub.subscribe("/sensor_msgs/Imu")
    sub.add_callback(h, lambda topic, payload: received.append(payload))
    sub.start_thread()

    # 等 Python 端收满全部帧（C++ publisher 发完会自行退出）
    deadline = time.time() + 30
    while len(received) < frames and time.time() < deadline:
        time.sleep(0.1)

    # 校验
    ok = True
    seqs, tss = [], []
    for payload in received:
        imu = Imu_pb2.Imu()
        try:
            imu.ParseFromString(payload)
        except Exception as e:  # noqa: BLE001
            print(f"[py] FAIL: protobuf parse error: {e}")
            ok = False
            break
        seqs.append(int(imu.angular_velocity.x))
        tss.append(imu.header.stamp.sec * 1_000_000_000 + imu.header.stamp.nanosec)

    if ok:
        n = len(seqs)
        contiguous = n == frames and seqs == list(range(frames))
        mono = all(b >= a for a, b in zip(tss, tss[1:]))
        print(f"[py] received={n}/{frames} contiguous={contiguous} ts_mono={mono}")
        if not (n == frames and contiguous and mono):
            ok = False

    sub.stop()
    print("[py] PASS" if ok else "[py] FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
