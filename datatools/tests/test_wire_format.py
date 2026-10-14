"""test_wire_format.py — eCAL / ZMQ 的载荷是**裸 proto**（零信封）的可执行判据。

2026-10-14 起 eCAL / ZMQ 去掉了 `[8B BE ts][1B schema_ver]` 帧头与 EOF 控制帧
（理由与代价见 `backend/frame_format.py` 的模块 docstring）。这个文件存在的意义是
**唯一**能防止帧头悄悄回来的那一层：

  * ZMQ：用**裸 SUB socket** 直接收，断言 `frame[1]` 与发出去的 payload
    **逐字节相同** —— 多一个字节（帧头）或两层（信封）都会当场红；
  * eCAL：直接驱动订阅回调，断言 dispatch 出去的 payload 与进来的 payload
    逐字节相同，且 `timestamp_ns == 0`（帧头没了，时间戳在 `header.stamp` 里）。

为什么不用带帧头时代的 `ff.parse_frame` 做判据：它对裸 proto 会把前 9 个字节当
帧头吃掉，返回一条**被砍头**的 payload —— \"收得到但字段少一截\"，比直接报错难查。
所以这里的判据是**字节相等**，不是\"能解出来\"。
"""

from __future__ import annotations

import time

import pytest

zmq = pytest.importorskip("zmq")

from datatools.backend import frame_format as ff            # noqa: E402
from datatools.backend.base import BackendConfig            # noqa: E402
from datatools.backend.zmq_backend import ZmqBackend         # noqa: E402


def _free_port() -> int:
    """取一个当前空闲的 TCP 端口（bind 后立即释放）。"""
    ctx = zmq.Context()
    sock = ctx.socket(zmq.PUB)
    port = sock.bind_to_random_port("tcp://*")
    sock.close()
    ctx.term()
    return port


# 一段\"看起来像 proto\"的任意字节：字段 1 varint 1、字段 2 长度 3 \"abc\"。
# 用真 proto 序列化结果也行，但这里要的是**逐字节相同**这个判据本身，
# 用固定字节更能说明\"一个字节都没多\"。
_PROTO_BYTES = b"\x08\x01\x12\x03abc"


def test_zmq_payload_frame_is_bare_proto():
    """ZMQ: `[topic, payload]` 两帧，且 payload 与发出去的字节**完全相同**。"""
    port = _free_port()
    cfg = BackendConfig(name="zmq", zmq_bind_addr=f"tcp://*:{port}")
    backend = ZmqBackend(cfg)
    backend.start()
    try:
        ch = backend.advertise("/imu")

        ctx = zmq.Context()
        sub = ctx.socket(zmq.SUB)
        sub.setsockopt(zmq.SUBSCRIBE, b"")
        sub.connect(f"tcp://127.0.0.1:{port}")
        # 慢加入者：PUB 要等握手才知道有订阅者，这之前发的会被静默丢弃。
        # 所以重试到收到为止，而不是发一条就断言。
        frames = None
        for _ in range(100):
            backend.publish(ch, _PROTO_BYTES, 123456789)
            if sub.poll(20):
                frames = sub.recv_multipart()
                break
        sub.close(linger=0)
        ctx.term()

        assert frames is not None, "5s 内没收到任何帧（端口/握手问题，不是格式问题）"
        assert len(frames) == 2, f"必须是 [topic, payload] 两帧，实际 {len(frames)} 帧"
        assert frames[0] == b"/imu", "frame[0] 是 topic（寻址）"
        assert frames[1] == _PROTO_BYTES, (
            "frame[1] 必须与发出去的 proto 字节逐字节相同 —— "
            f"多/少了 {len(frames[1]) - len(_PROTO_BYTES)} 字节（帧头回来了？）"
        )
    finally:
        backend.stop()


def test_zmq_subscriber_forwards_bare_payload_and_zero_ts():
    """ZMQ 订阅端：dispatch 出去的就是 frame[1]，ts 恒为 0。"""
    from datatools.subscriber.zmq_subscriber import ZmqSubBackend
    from datatools.subscriber.base import SubConfig

    port = _free_port()
    pub = ZmqBackend(BackendConfig(name="zmq", zmq_bind_addr=f"tcp://*:{port}"))
    pub.start()
    # ack_enabled=False：本用例只验格式，不需要背压通道（留着会去 connect
    # 数据端口 +1，那是另一条链路的关注点）。
    sub = ZmqSubBackend(
        SubConfig(name="zmq", zmq_connect_addr=f"tcp://127.0.0.1:{port}",
                  ack_enabled=False)
    )
    got: list = []
    try:
        sub.start()
        sub.start_thread()   # 接收线程是单独一步
        handle = sub.subscribe("/imu")
        sub.add_callback(handle, lambda t, p, ts: got.append((t, p, ts)))
        ch = pub.advertise("/imu")
        for _ in range(100):
            pub.publish(ch, _PROTO_BYTES, 999)
            if got:
                break
            time.sleep(0.02)
        assert got, "5s 内订阅端没收到（端口/握手问题，不是格式问题）"
        topic, payload, ts = got[0]
        assert topic == "/imu"
        assert payload == _PROTO_BYTES, "订阅端转发的必须是裸 proto，不是被砍头的 payload"
        assert ts == 0, "载荷级格式下没有帧头可解，timestamp_ns 必须为 0（时间在 header.stamp）"
    finally:
        sub.stop()
        pub.stop()


def test_ecal_callback_forwards_bare_payload():
    """eCAL 订阅回调：进来的整段就是 payload，不被砍头，ts 为 0。

    不依赖本机装 eCAL —— 这个回调是纯 Python 的，直接调。
    """
    from datatools.subscriber.ecal_subscriber import _make_sub_callback

    got: list = []
    cb = _make_sub_callback("/imu", lambda t, p, ts: got.append((t, p, ts)))

    cb("proto:imu", _PROTO_BYTES)
    assert got == [("/imu", _PROTO_BYTES, 0)], (
        "整帧必须是 payload（帧头没了），且 local topic 名按注册的给"
    )

    # 空载荷不派发：它解不出任何类型。
    got.clear()
    cb("proto:imu", b"")
    assert got == []


def test_pack_frame_is_now_ws_only():
    """带帧头的 pack/parse 只剩 WS 在用；eCAL/ZMQ 路径不应再碰它们。

    这条是文档型断言：`ff.pack_frame` 仍然可用（WS 需要），但
    `ZmqBackend.publish` / `EcalBackend.publish` 的载荷不再经过它 ——
    上面两条逐字节相等的用例已经在行为上钉住了这一点。
    """
    packed = ff.pack_frame(_PROTO_BYTES, 123456789)
    assert len(packed) == ff.HEADER_SIZE + len(_PROTO_BYTES)
    ts_ns, ver, payload = ff.parse_frame(packed)
    assert (ts_ns, ver, payload) == (123456789, ff.SCHEMA_VERSION_PROTO, _PROTO_BYTES)
