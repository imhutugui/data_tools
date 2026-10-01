"""端到端编排验证：spawn play → 订阅 ZMQ → 1 秒窗口统计频率 → kill play。

用法: python verify_replay_rate.py [时长s] [zmq端点] [play路径] [数据路径]
"""

import os
import struct
import subprocess
import sys
import time
from collections import defaultdict

import zmq

DURATION_S = float(sys.argv[1]) if len(sys.argv) > 1 else 15.0
ENDPOINT = sys.argv[2] if len(sys.argv) > 2 else "tcp://localhost:5556"
PLAY = (sys.argv[3] if len(sys.argv) > 3 else
        r"E:\work\data_tools\build\windows\x64\release\datatools_cpp_play.exe")
DATA = sys.argv[4] if len(sys.argv) > 4 else r"E:\dataset\ZF0701\ZF0701_0.db3"
SPEED = sys.argv[5] if len(sys.argv) > 5 else "1.0"

env = dict(os.environ)
# 防止 Git Bash/MSYS 环境干扰（若有）
proc = subprocess.Popen(
    [PLAY, DATA, "--backend", "zmq", "--speed", SPEED],
    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, env=env)

ctx = zmq.Context()
sub = ctx.socket(zmq.SUB)
sub.setsockopt(zmq.RCVHWM, 100000)
sub.setsockopt(zmq.SUBSCRIBE, b"")
sub.connect(ENDPOINT)
poller = zmq.Poller()
poller.register(sub, zmq.POLLIN)

per_sec = defaultdict(lambda: defaultdict(int))
arrivals = defaultdict(list)
got_any = False
t_start = time.monotonic()
t_end = t_start + DURATION_S + 3.0  # 额外 3s 等待首帧

try:
    while time.monotonic() < t_end:
        events = dict(poller.poll(timeout=500))
        if sub not in events:
            if not got_any and time.monotonic() - t_start > DURATION_S + 2:
                break
            continue
        if not got_any:
            got_any = True
            t_end = time.monotonic() + DURATION_S
        topic = sub.recv(zmq.NOBLOCK).decode("utf-8", "replace")
        payload = sub.recv(zmq.NOBLOCK)
        now = time.monotonic()
        per_sec[int(now)][topic] += 1
        ts = struct.unpack_from(">Q", payload, 0)[0] if len(payload) >= 8 else 0
        arrivals[topic].append((now, ts))

    if not got_any:
        try:
            out = proc.communicate(timeout=2)[0].decode("utf-8", "replace")
        except subprocess.TimeoutExpired:
            out = "(play 仍在运行，无输出)"
        print("NO DATA received.\n--- play 输出 ---\n" + out)
        sys.exit(1)
finally:
    proc.kill()

print(f"=== 1s 窗口帧数（{DURATION_S:.0f}s）===")
secs = sorted(per_sec)
topics = sorted({t for d in per_sec.values() for t in d})
print("sec  " + "  ".join(f"{t.split('/')[-1][:24]:>24s}" for t in topics))
for s in secs:
    print(f"{s % 1000:3d}  " +
          "  ".join(f"{per_sec[s].get(t, 0):>24d}" for t in topics))

print("\n=== 频率统计（录制值: points 10.01Hz / imu_packets 200.04Hz）===")
for t in topics:
    arr = [a[0] for a in arrivals[t]]
    if len(arr) < 2:
        print(f"{t}: {len(arr)} 帧，样本不足")
        continue
    dur = arr[-1] - arr[0]
    hz = (len(arr) - 1) / dur if dur > 0 else 0.0
    gaps = sorted(b - a for a, b in zip(arr, arr[1:]))
    p50 = gaps[len(gaps) // 2] * 1000
    p95 = gaps[min(int(len(gaps) * 0.95), len(gaps) - 1)] * 1000
    ts_vals = [a[1] for a in arrivals[t]]
    mono = all(b >= a for a, b in zip(ts_vals, ts_vals[1:]))
    print(f"{t}: {len(arr)} 帧, {hz:.2f} Hz, gap p50={p50:.1f}ms p95={p95:.1f}ms, "
          f"录制ts单调={mono}")
