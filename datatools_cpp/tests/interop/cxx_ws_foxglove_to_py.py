#!/usr/bin/env python3
"""互验③：C++ WsPublisher (foxglove 模式) → Python websockets 客户端。

C++ 端以标准 Foxglove WS v1 发布：
  text  {"op":"serverInfo",...}
  text  {"op":"advertise","channels":[{"id":1,"topic":..,"encoding":"protobuf",
         "schemaName":"sensor_msgs.msg.pb.Imu","schema":"<base64 FDS>"}]}
  bin   [0x01][u32 LE channelId][u64 LE ts_ns][Imu payload]
Python 客户端回选子协议 foxglove.websocket.v1，解析 advertise 里的
FileDescriptorSet 构建 message class，真解码 payload 并校验 seq/ts。

用法: cxx_ws_foxglove_to_py.py <port> <frames> <cxx_publisher_bin> <pyproto_dir>
"""

import base64
import json
import os
import sys
import time
import types

_here = os.path.dirname(os.path.abspath(__file__))
REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(_here)))
sys.path.insert(0, REPO_ROOT)
sys.path.insert(0, sys.argv[4])

import asyncio  # noqa: E402
import websockets  # noqa: E402
from google.protobuf import descriptor_pb2, descriptor_pool, message_factory  # noqa: E402


def build_class_from_fds(schema_b64: str):
    """从 base64 FileDescriptorSet 构建消息类（与 Foxglove Studio 同路径）。"""
    fds = descriptor_pb2.FileDescriptorSet()
    fds.ParseFromString(base64.b64decode(schema_b64))
    pool = descriptor_pool.DescriptorPool()
    for f in fds.file:
        pool.Add(f)
    desc = pool.FindMessageTypeByName("sensor_msgs.msg.pb.Imu")
    try:
        return message_factory.GetMessageClass(desc)      # protobuf >= 4.21
    except AttributeError:
        pass
    try:
        return message_factory.MakeClass(desc)            # protobuf >= 4.22（若存在）
    except AttributeError:
        return message_factory.MessageFactory().GetPrototype(desc)  # 旧 API（3.x）


def decode_binary(frame: bytes):
    """Foxglove v1 消息帧: [0x01][u32 LE ch][u64 LE ts][payload]。"""
    assert frame[0] == 0x01, f"bad opcode {frame[0]:#x}"
    ch = int.from_bytes(frame[1:5], "little")
    ts = int.from_bytes(frame[5:13], "little")
    return ch, ts, frame[13:]


async def run(port: int, frames: int) -> bool:
    ok = True
    async with websockets.connect(
            f"ws://127.0.0.1:{port}",
            subprotocols=["foxglove.websocket.v1"]) as ws:
        assert ws.subprotocol == "foxglove.websocket.v1", ws.subprotocol

        # serverInfo
        info = json.loads(await ws.recv())
        assert info["op"] == "serverInfo", info

        # advertise → schema
        adv = json.loads(await ws.recv())
        assert adv["op"] == "advertise", adv
        chans = {c["id"]: c for c in adv["channels"]}
        assert "/sensor_msgs/Imu" in [c["topic"] for c in chans.values()], adv
        ch_id = next(i for i, c in chans.items() if c["topic"] == "/sensor_msgs/Imu")
        ch = chans[ch_id]
        assert ch["encoding"] == "protobuf", ch
        assert ch["schemaName"] == "sensor_msgs.msg.pb.Imu", ch
        Imu = build_class_from_fds(ch["schema"])
        print(f"[py] channel={ch_id} schemaName={ch['schemaName']} "
              f"FDS={len(base64.b64decode(ch['schema']))}B — class built")

        # subscribe
        await ws.send(json.dumps(
            {"op": "subscribe",
             "subscriptions": [{"id": 1, "channelId": ch_id}]}))

        # 收帧
        seqs, tss, frame_tss = [], [], []
        deadline = time.time() + 30
        while len(seqs) < frames and time.time() < deadline:
            frame = await asyncio.wait_for(ws.recv(), timeout=5)
            if isinstance(frame, str):
                continue  # 可能的其它文本消息
            c, ts, payload = decode_binary(frame)
            assert c == ch_id, f"channel mismatch {c}"
            imu = Imu()
            imu.ParseFromString(payload)
            seqs.append(int(imu.angular_velocity.x))
            stamp = imu.header.stamp.sec * 1_000_000_000 + imu.header.stamp.nanosec
            tss.append(stamp)
            frame_tss.append(ts)

        n = len(seqs)
        contiguous = seqs == list(range(frames))
        ts_match = tss == frame_tss
        print(f"[py] received={n}/{frames} contiguous={contiguous} "
              f"frame_ts==header_stamp={ts_match}")
        if not (n == frames and contiguous and ts_match):
            ok = False
    return ok


def main() -> int:
    port, frames = int(sys.argv[1]), int(sys.argv[2])
    try:
        ok = asyncio.run(run(port, frames))
    except Exception as e:  # noqa: BLE001
        print(f"[py] FAIL: {type(e).__name__}: {e}")
        return 1
    print("[py] PASS" if ok else "[py] FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
