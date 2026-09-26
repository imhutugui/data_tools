"""
datatools.backend.frame_format — 线上帧格式的编解码（单一事实来源）。

三个后端（ZMQ / eCAL / WS）统一使用同一种载荷帧格式（v2，2026-09-26 起）::

    [8B 大端 timestamp_ns]  [1B schema_ver]  [protobuf payload]

- ZMQ:    多帧消息 Frame0 = topic (UTF-8)，Frame1 = 上述格式
- eCAL:   单帧 = 上述格式（eCAL topic 名 "proto:{topic}"）
- WS raw: binary 帧 = 上述格式（foxglove 模式走协议自带 ts，不用本格式）

时间戳随帧携带，消费端无需反序列化 protobuf 即可拿到（R3 的核心动机：
SLAM 在线端按时间戳归并多 topic，0.5~5 MB 的点云帧不值得为拿时间戳整帧解）。

schema_ver 取值:
    0x01  protobuf 数据帧（payload = protobuf 序列化结果）
    0x00  EOF 控制帧（无 payload；见 eof_frame()）
    其余  保留

EOF 语义（R4）:
    数据源读完后，发布端向约定 topic（默认 "__eof"，--eof-topic 可配）发一条
    schema_ver=0x00 的控制帧，timestamp = 最后一条数据消息的时间戳。
    ⚠️ 消费端必须同时实现超时兜底（如 3 s 无新帧判定结束）——发布端可能异常
    退出而永远不发 EOF。

ZMQ ack 语义（R5，仅 ZMQ，可选启用）:
    --max-inflight N 时，发布端额外 bind 一个 DEALER（默认 tcp://*:5556）；
    协作型消费端连接后，每处理完一条消息回发 [8B 大端 seq]。发布端在途未确认
    数超过 N 时阻塞发布（SLAM 场景要的是阻塞，不是 HWM 那种丢最旧——丢 IMU
    会让去畸变崩）。首个 ack 会把在途数归零（覆盖订阅端慢加入期被 PUB 丢弃
    的消息，避免永久死锁）。
"""

from __future__ import annotations

import struct

# schema 版本号：protobuf 数据帧
SCHEMA_VERSION_PROTO = 0x01
# schema 版本号：EOF 控制帧（流结束标记，无 payload）
SCHEMA_VERSION_EOF = 0x00

# 帧头大小：8B timestamp + 1B schema_ver
HEADER_SIZE = 9
TS_PREFIX_SIZE = 8  # 8B 大端时间戳（保持与 C++ TS_PREFIX_SIZE 同名对齐）

# R4 约定：EOF 控制帧使用的 topic 名（--eof-topic 可覆盖）
EOF_TOPIC = "__eof"

# R5 约定：ack 帧大小（8B 大端 seq）
ACK_SIZE = 8


def pack_frame(payload: bytes, timestamp_ns: int,
               schema_version: int = SCHEMA_VERSION_PROTO) -> bytes:
    """打包为 [8B BE ts][1B schema_ver][payload]。"""
    header = struct.pack(">qB", timestamp_ns, schema_version)
    if not payload:
        return header
    return header + payload


def pack_eof_frame(timestamp_ns: int) -> bytes:
    """EOF 控制帧：[8B BE ts][0x00]，无 payload。"""
    return struct.pack(">qB", timestamp_ns, SCHEMA_VERSION_EOF)


def parse_frame(frame: bytes):
    """解析载荷帧。

    Returns:
        (timestamp_ns, schema_version, payload)；
        frame 过短时返回 None。
    """
    if len(frame) < HEADER_SIZE:
        return None
    ts_ns, ver = struct.unpack_from(">qB", frame, 0)
    return ts_ns, ver, frame[HEADER_SIZE:]


def is_eof_frame(frame: bytes) -> bool:
    """是否 EOF 控制帧（schema_ver 字节 == 0x00）。"""
    return len(frame) >= HEADER_SIZE and frame[TS_PREFIX_SIZE] == SCHEMA_VERSION_EOF


def pack_ack(seq: int) -> bytes:
    """ack 帧：[8B 大端 seq]（消费端处理完 seq 号消息后回发）。"""
    return struct.pack(">q", seq)


def parse_ack(frame: bytes):
    """解析 ack 帧。过短返回 None。"""
    if len(frame) < ACK_SIZE:
        return None
    return struct.unpack(">q", frame[:ACK_SIZE])[0]
