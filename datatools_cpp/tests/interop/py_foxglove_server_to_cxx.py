#!/usr/bin/env python3
"""互验④：Python websockets Foxglove 服务端 → C++ WsSubscriber (foxglove)。

Python 端用 websockets.serve 起标准 Foxglove v1 服务：
  text  {"op":"serverInfo",...}
  text  {"op":"advertise","channels":[{"id":1,...}]}
  bin   [0x01][u32 LE channelId][u64 LE ts_ns][Imu payload]
C++ WsSubscriber 以 Foxglove 协议订阅并回发 subscribe；Python 校验
subscribe 请求后开始发帧。

用法: py_foxglove_server_to_cxx.py <port> <frames> <cxx_consumer_bin> <pyproto_dir>
"""

import asyncio
import json
import os
import subprocess
import sys
import time

_here = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(_here)))
sys.path.insert(0, REPO_ROOT)
sys.path.insert(0, sys.argv[4])

import websockets  # noqa: E402
from sensor_msgs.msg import Imu_pb2  # noqa: E402

PORT = int(sys.argv[1])
FRAMES = int(sys.argv[2])
CONSUMER_BIN = sys.argv[3]

state = {"subscribed": False}


def make_frame(ch_id: int, ts_ns: int, seq: int) -> bytes:
    imu = Imu_pb2.Imu()
    imu.header.frame_id = "imu"
    imu.header.stamp.sec = ts_ns // 1_000_000_000
    imu.header.stamp.nanosec = ts_ns % 1_000_000_000
    imu.angular_velocity.x = float(seq)
    payload = imu.SerializeToString()
    return (b"\x01" + ch_id.to_bytes(4, "little") + ts_ns.to_bytes(8, "little")
            + payload)


async def handler(ws) -> None:
    await ws.send(json.dumps({"op": "serverInfo", "name": "py-interop",
                              "capabilities": [], "supportedEncodings": ["protobuf"],
                              "metadata": {}}))
    await ws.send(json.dumps({"op": "advertise", "channels": [
        {"id": 1, "topic": "/sensor_msgs/Imu", "encoding": "protobuf",
         "schemaName": "sensor_msgs.msg.pb.Imu", "schemaEncoding": "protobuf",
         "schema": ""}]}))
    # 注意：handler 返回即关闭连接，必须持续 await 到对端断开
    async for raw in ws:
        msg = json.loads(raw)
        if msg.get("op") == "subscribe":
            ids = [s["channelId"] for s in msg.get("subscriptions", [])]
            state["subscribed"] = 1 in ids
            print(f"[py] subscribe received: {msg}")


async def serve_and_drive() -> bool:
    async with websockets.serve(handler, "127.0.0.1", PORT,
                                max_size=None) as server:
        # 起 C++ 订阅端
        proc = await asyncio.create_subprocess_exec(
            CONSUMER_BIN, f"ws://127.0.0.1:{PORT}", "/sensor_msgs/Imu",
            "foxglove", str(FRAMES), "30",
            stdout=asyncio.subprocess.PIPE, stderr=subprocess.STDOUT)
        # 等待 subscribe 到达（handler 里已置位）
        deadline = time.time() + 15
        while not state["subscribed"] and time.time() < deadline:
            await asyncio.sleep(0.05)
        if not state["subscribed"]:
            print("[py] FAIL: no subscribe from C++ within 15s")
            proc.kill()
            return False

        # 发帧：[0x01][u32 LE ch][u64 LE ts][payload]
        for seq in range(FRAMES):
            ts_ns = time.time_ns()
            ws_conn = next(iter(server.websockets))  # websockets 13.x: set
            await ws_conn.send(make_frame(1, ts_ns, seq))
            await asyncio.sleep(0.002)

        out, _ = await asyncio.wait_for(proc.communicate(), timeout=40)
        result = ""
        for line in out.decode().splitlines():
            if "RESULT" in line:
                result = line.strip()
        print(f"[py] consumer rc={proc.returncode} {result}")
        if proc.returncode != 0 or f"received={FRAMES}" not in result:
            return False
        return True


def main() -> int:
    try:
        ok = asyncio.run(serve_and_drive())
    except Exception as e:  # noqa: BLE001
        print(f"[py] FAIL: {type(e).__name__}: {e}")
        return 1
    print("[py] PASS" if ok else "[py] FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
