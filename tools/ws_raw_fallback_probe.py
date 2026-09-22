#!/usr/bin/env python3
"""探针：强制 WsBackend 走 raw 回退路径（屏蔽 foxglove_websocket），验证收发链路。

不属于 CTest 套件，仅用于人工验证；验证完可删除。
"""
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

# 关键：让 `from foxglove_websocket.server import FoxgloveServer` 抛 ImportError，
# sys.modules 置 None 时 import a.b 会抛 ImportError("None in sys.modules")
for k in [m for m in sys.modules if m.startswith("foxglove_websocket")]:
    del sys.modules[k]
sys.modules["foxglove_websocket"] = None
sys.modules["foxglove_websocket.server"] = None

from datatools.backend.factory import BackendFactory          # noqa: E402
from datatools.backend.base import BackendConfig              # noqa: E402
from datatools.subscriber.base import SubConfig               # noqa: E402
from datatools.subscriber.ws_subscriber import WsSubBackend   # noqa: E402

PORT = 8931
cfg = BackendConfig(name="ws", ws_host="0.0.0.0", ws_port=PORT)
wsp = BackendFactory.create(cfg)
wsp.start()
assert wsp._mode == "raw", f"expected raw mode, got {wsp._mode}"
ch = wsp.advertise("/imu")
print(f"mode={wsp._mode} channel={ch}")

sub = WsSubBackend(SubConfig(name="ws", ws_url=f"ws://127.0.0.1:{PORT}", ws_raw_prefix=False))
sub.start()
h = sub.subscribe("/imu")
got = []
sub.add_callback(h, lambda topic, payload: got.append(payload))
time.sleep(1.0)

N = 20
for i in range(N):
    wsp.publish(ch, f"frame-{i:03d}".encode(), 1_700_000_000_000_000_000 + i)
    time.sleep(0.01)

for _ in range(30):
    if len(got) >= N:
        break
    time.sleep(0.1)

print(f"received {len(got)}/{N}: {got[:3]} ... {got[-1:] if got else []}")
sub.stop()
wsp.stop()
ok = len(got) == N and got[0] == b"frame-000" and got[-1] == f"frame-{N-1:03d}".encode()
print("PASS" if ok else "FAIL")
sys.exit(0 if ok else 1)
