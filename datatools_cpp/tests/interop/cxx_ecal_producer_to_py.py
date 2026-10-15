#!/usr/bin/env python3
"""互验⑤：C++ eCAL producer → Python EcalSubBackend。

C++ datatools_ecal_producer_example 发布裸 Imu protobuf（载荷级格式，无帧头）到
eCAL topic "proto:sensor_msgs/Imu"；Python EcalSubBackend 订阅、pb2 真解析
并校验序号连续性（时间戳取 header.stamp）。

用法: cxx_ecal_producer_to_py.py <frames> <cxx_producer_bin> <pyproto_dir>
"""

import os
import subprocess
import sys
import time
import types

_here = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(_here)))
sys.path.insert(0, REPO_ROOT)
sys.path.insert(0, sys.argv[3])

try:
    import mcap_ros2  # noqa: F401
except ImportError:
    _m = types.ModuleType("mcap_ros2")
    sys.modules.setdefault("mcap_ros2", _m)
    _c = types.ModuleType("mcap_ros2._cdr")
    _c.CdrReader = object
    sys.modules.setdefault("mcap_ros2._cdr", _c)

from sensor_msgs.msg import Imu_pb2  # noqa: E402
from datatools.subscriber.base import SubConfig  # noqa: E402
from datatools.subscriber.ecal_subscriber import EcalSubBackend  # noqa: E402


def main() -> int:
    frames = int(sys.argv[1])
    producer_bin = sys.argv[2]

    received = []
    cfg = SubConfig(name="ecal", ecal_process_name="py_interop_sub")
    sub = EcalSubBackend(cfg)
    sub.start()
    h = sub.subscribe("/sensor_msgs/Imu")
    sub.add_callback(h, lambda topic, payload: received.append(payload))
    sub.start_thread()

    # 等 eCAL 发现就绪，再启动 C++ producer
    time.sleep(2.0)
    producer = subprocess.run(
        [producer_bin, str(frames), "/sensor_msgs/Imu", "0"],
        capture_output=True, text=True, timeout=120)

    # 等 producer 末尾帧送达
    time.sleep(2.0)

    ok = producer.returncode == 0
    print(f"[py] producer rc={producer.returncode} "
          f"last={producer.stdout.strip().splitlines()[-1:]}")

    seqs, tss = [], []
    for payload in received:
        imu = Imu_pb2.Imu()
        imu.ParseFromString(payload)
        seqs.append(int(imu.angular_velocity.x))
        tss.append(imu.header.stamp.sec * 1_000_000_000 + imu.header.stamp.nanosec)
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
