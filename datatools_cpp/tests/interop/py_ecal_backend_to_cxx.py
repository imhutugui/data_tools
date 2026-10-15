#!/usr/bin/env python3
"""互验⑥：Python EcalBackend → C++ eCAL consumer。

Python EcalBackend 发布裸 Imu protobuf（载荷级格式，无帧头）到
eCAL topic "proto:sensor_msgs/Imu"；C++ datatools_ecal_consumer_example
订阅、protobuf 解析并校验序号连续性（RESULT PASS）。

用法: py_ecal_backend_to_cxx.py <frames> <cxx_consumer_bin> <pyproto_dir>
"""

import os
import struct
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
from datatools.backend.base import BackendConfig  # noqa: E402
from datatools.backend.ecal_backend import EcalBackend  # noqa: E402


def main() -> int:
    frames = int(sys.argv[1])
    consumer_bin = sys.argv[2]

    backend = EcalBackend(BackendConfig(name="ecal",
                                        ecal_process_name="py_interop_pub"))
    backend.start()
    ch = backend.advertise("/sensor_msgs/Imu")

    # 先起 C++ 订阅端，等 eCAL 发现完成后再发
    consumer = subprocess.Popen(
        [consumer_bin, "/sensor_msgs/Imu", str(frames), "60"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    time.sleep(3.0)

    t0 = time.time_ns()
    for seq in range(frames):
        imu = Imu_pb2.Imu()
        imu.header.frame_id = "imu"
        ts_ns = time.time_ns()
        imu.header.stamp.sec = ts_ns // 1_000_000_000
        imu.header.stamp.nanosec = ts_ns % 1_000_000_000
        imu.angular_velocity.x = float(seq)
        imu.linear_acceleration.z = 9.81
        # 载荷级格式（2026-10-14）：publish() 直接把入参发上线，无任何前缀；
        # 入参 ts_ns 不上线 —— 时间戳由消息自己的 header.stamp 携带。
        backend.publish(ch, imu.SerializeToString(), ts_ns)
        # 与其它场景相同的节拍，避免超过订阅端处理速率
        time.sleep(0.005)
    print(f"[py] published {frames} frames in "
          f"{(time.time_ns() - t0) / 1e6:.0f}ms")

    out, _ = consumer.communicate(timeout=90)
    result = ""
    for line in out.splitlines():
        if "RESULT" in line or "PASS" in line or "FAIL" in line:
            result = line.strip()
    print(f"[py] consumer rc={consumer.returncode} {result}")

    backend.stop()

    ok = consumer.returncode == 0 and "PASS" in result
    print("[py] PASS" if ok else "[py] FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
