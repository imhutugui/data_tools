"""
datatools.backend.frame_format — 线上帧格式的编解码（单一事实来源）。

⚠️ **2026-10-14 起 eCAL / ZMQ 的线上载荷是裸 proto，不再有任何帧头。**
本模块因此分成两套，**不要混用**：

一、eCAL / ZMQ（载荷级，现役）::

    [protobuf payload]

    - ZMQ:  多帧消息 Frame0 = topic (UTF-8)，Frame1 = **裸 proto 字节**
      （Frame0 是**寻址**不是载荷信封；两个 topic 在同一端口上靠它区分）
    - eCAL: 单帧 = 裸 proto 字节（eCAL topic 名 "proto:{topic}"）

    为什么要去掉帧头（原 R3 格式 `[8B ts][1B ver][payload]`）：
      * 帧头让**任何外部工具都解不开**这段数据 —— eCAL Monitor / PlotJuggler /
        任何按 schema 解 proto 的工具拿到的前 9 个字节不是合法 proto 字段。
        "载荷是标准 proto"这个结论在带头时是**不成立**的。
      * 帧头是**冗余**的：时间戳本来就在消息自己的 `header.stamp` 里，而它是
        数据时刻（采集时刻），帧头带的是发布时刻 —— 回放场景下两者毫不相关，
        用后者归并多传感器反而会错。
      * `schema_ver` 只在"有没有 EOF 控制帧"这一件事上有信息量，而 EOF 已经
        去掉（见下）。

    ⚠️ 真实失去的东西，写清楚不藏：**"不反序列化就能拿到时间戳"没有了**。
    读时间戳现在必须解一次 proto 的 `header.stamp`。对 SLAM 在线端无损失
    （它本来就要整帧解码），对“只想按时间排序”的轻量消费者是个真代价。

二、WS raw（带帧头，**仅此一处保留**）::

    [8B 大端 timestamp_ns]  [1B schema_ver]  [payload]

    浏览器侧（`@mcap/core` / 现有前端）按这个格式解析，本仓不在本轮改它 ——
    后端与订阅端都**不改**。改动 eCAL/ZMQ 时不要顺手改这个。

schema_ver（仅 WS）:
    0x01  protobuf 数据帧
    0x00  EOF 控制帧（无 payload）

EOF（R4，⚠️ 2026-10-14 起不再是通用语义）:
    过去所有后端都发一个 `schema_ver=0x00` 的控制帧表示流结束，**载体就是帧头**。
    帧头拿掉之后 eCAL/ZMQ **不再有 EOF 帧**：流结束完全由消费者的**空闲超时**
    判定（消费端本来就**必须**实现超时兜底 —— 发布端可能异常退出而永远不发
    EOF，所以超时从来不是可选项）。`pack_eof_frame` / `EOF_TOPIC` 现在只有 WS
    在用。

ZMQ ack 语义（R5，仅 ZMQ，可选启用）:
    --max-inflight N 时，发布端额外 bind 一个 DEALER（默认 tcp://*:5556）；
    协作型消费端连接后，每处理完一条消息回发 [8B 大端 seq]。发布端在途未确认
    数超过 N 时阻塞发布（SLAM 场景要的是阻塞，不是 HWM 那种丢最旧——丢 IMU
    会让去畸变崩）。首个 ack 会把在途数归零（覆盖订阅端慢加入期被 PUB 丢弃
    的消息，避免永久死锁）。
"""

from __future__ import annotations

import struct

# ── 仅 WS raw 在用（见模块 docstring 的"两套格式"）──────────────
# schema 版本号：protobuf 数据帧
SCHEMA_VERSION_PROTO = 0x01
# schema 版本号：EOF 控制帧（流结束标记，无 payload）
SCHEMA_VERSION_EOF = 0x00

# 帧头大小：8B timestamp + 1B schema_ver（**仅 WS**；eCAL/ZMQ 无帧头）
HEADER_SIZE = 9
TS_PREFIX_SIZE = 8  # 8B 大端时间戳（保持与 C++ TS_PREFIX_SIZE 同名对齐）

# R4 约定：EOF 控制帧使用的 topic 名（--eof-topic 可覆盖）
EOF_TOPIC = "__eof"

# R5 约定：ack 帧大小（8B 大端 seq）
ACK_SIZE = 8


def pack_frame(payload: bytes, timestamp_ns: int,
               schema_version: int = SCHEMA_VERSION_PROTO) -> bytes:
    """打包为 [8B BE ts][1B schema_ver][payload]。

    ⚠️ **仅 WS raw 用**。eCAL/ZMQ 直接发裸 payload，不要调本函数。
    """
    header = struct.pack(">qB", timestamp_ns, schema_version)
    if not payload:
        return header
    return header + payload


def pack_eof_frame(timestamp_ns: int) -> bytes:
    """EOF 控制帧：[8B BE ts][0x00]，无 payload。"""
    return struct.pack(">qB", timestamp_ns, SCHEMA_VERSION_EOF)


def parse_frame(frame: bytes):
    """解析**带帧头**的载荷帧（仅 WS raw）。

    Returns:
        (timestamp_ns, schema_version, payload)；
        frame 过短时返回 None。

    ⚠️ 不要拿它去解 eCAL/ZMQ 的帧：现在那边整帧就是 proto，`len(frame) >= 9`
    永远成立，于是它会把 proto 的前 9 个字节当帧头吃掉，返回一条**被砍掉头**的
    payload —— 故障形态是"消息收得到、字段少一截"，比直接报错难查得多。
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
