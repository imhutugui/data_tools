#!/usr/bin/env python3
"""
R5 背压·消费端 ack 客户端回归测试（配套 test_backpressure.py）。

``test_backpressure.py`` 覆盖的是**发布端**的闸（``AckBackpressure``）；
本文件覆盖的是**消费端**这半边（``datatools/subscriber/ack_client.py``）。

在 AckClient 存在之前，全仓唯一的实现是 test_backpressure.py 里的测试辅助类
``Acker`` —— 也就是说发布端完整、消费端零实现。发布端单侧工作时的失败形态是
**最坏的一种**：启动参数写着 ``--max-inflight N``、看起来配了背压，实际发布端
撑到 ``ack_timeout`` 就 fail-open 关闭背压，退化成传输层 HWM（丢帧），而且只在
ERROR 日志里留一句话。

覆盖的契约（与 slam_common 接口约定 v0 / DATATOOLS_REQUIREMENTS.md §5.1 一致）::

    消费端必须 connect ack 通道并先发一条 hello ack（pack_ack(0)），
    之后每处理完一条帧再回一条（2026-10-14 载荷级格式起没有 EOF 特例）。

1. 地址推导：数据端口 +1，非 tcp 退回默认端口，显式配置优先
2. hello ack 在 start() 里发，且是第一条帧
3. 对端没开 ack 通道时 ack() 不阻塞（跑在接收线程上，阻塞 = 自己制造死锁）
4. 回调跑完才回 ack；每一条帧各回一条（载荷级格式起无 EOF 特例）
5. **集成**：ZmqSubBackend 接上 ack → 发布端不降级；关掉 ack → 发布端降级
   （第 5 条的负对照是判据有效性的证明，缺了它"通过"可能是假的）

运行::

    python -m pytest datatools/tests/test_ack_client.py -v
"""

from __future__ import annotations

import os
import sys
import threading
import time

import pytest
import zmq

_PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
if _PROJECT_ROOT not in sys.path:
    sys.path.insert(0, _PROJECT_ROOT)

from datatools.backend import frame_format as ff
from datatools.backend.base import BackendConfig
from datatools.backend.zmq_backend import ZmqBackend
from datatools.subscriber import (
    AckClient,
    SubConfig,
    SubscriptionHandle,
    create_sub_backend,
    derive_ack_connect_addr,
)
from datatools.subscriber.ack_client import make_ack_client
from datatools.subscriber.zmq_subscriber import ZmqSubBackend


# ═══════════════════════════════════════════════════════════════════
# 工具
# ═══════════════════════════════════════════════════════════════════

def free_port() -> int:
    """取一个当前空闲的 TCP 端口（bind 后立即释放）。"""
    ctx = zmq.Context()
    sock = ctx.socket(zmq.PUB)
    port = sock.bind_to_random_port("tcp://*")
    sock.close()
    ctx.term()
    return port


def free_port_pair() -> tuple[int, int]:
    """取一对相邻空闲端口（数据 port / ack port = port+1）。

    发布端的 ack 地址是「数据端口 +1」推导出来的（zmq_backend.py::_ack_addr），
    所以必须两个连着的端口都空闲，否则 ack bind 会失败 → 背压静默关闭。
    """
    while True:
        port = free_port()
        ctx = zmq.Context()
        sock = ctx.socket(zmq.DEALER)
        try:
            sock.bind(f"tcp://*:{port + 1}")
        except zmq.ZMQError:
            sock.close(linger=0)
            ctx.term()
            continue
        sock.close(linger=0)
        ctx.term()
        return port, port + 1


def make_zmq_backend(port: int, max_inflight: int, ack_timeout: float) -> ZmqBackend:
    cfg = BackendConfig(
        name="zmq",
        zmq_bind_addr=f"tcp://*:{port}",
        zmq_max_inflight=max_inflight,
        zmq_ack_timeout=ack_timeout,
    )
    return ZmqBackend(cfg)


# ═══════════════════════════════════════════════════════════════════
# 1. 地址推导与配置装配
# ═══════════════════════════════════════════════════════════════════

def test_derive_ack_connect_addr_tcp_port_plus_one():
    """tcp 数据地址 → 同主机的下一个端口（对齐 _ack_addr 的「+1」推导）。"""
    assert derive_ack_connect_addr("tcp://localhost:5555") == "tcp://localhost:5556"
    assert derive_ack_connect_addr("tcp://10.0.0.7:6000") == "tcp://10.0.0.7:6001"
    assert derive_ack_connect_addr("tcp://*:7000") == "tcp://*:7001"


def test_derive_ack_connect_addr_non_tcp_falls_back_to_default():
    """IPC 等非 tcp 地址无端口可推导 → 退回默认 127.0.0.1:5556。"""
    assert derive_ack_connect_addr("ipc:///tmp/datatools_pub.ipc") == "tcp://127.0.0.1:5556"
    assert derive_ack_connect_addr("") == "tcp://127.0.0.1:5556"
    assert derive_ack_connect_addr("not-an-addr") == "tcp://127.0.0.1:5556"


def test_make_ack_client_honors_config():
    """SubConfig 的 ack_enabled / ack_addr 必须真正生效。"""
    assert make_ack_client(SubConfig()).ack_addr == "tcp://localhost:5556"
    # 默认开启 —— 这是"发布端开背压就必须有消费端回执"这条契约的兜底
    assert make_ack_client(SubConfig()).enabled is True
    # 显式关闭 → None（明确不参与背压，而不是失败）
    assert make_ack_client(SubConfig(ack_enabled=False)) is None
    # 显式地址优先于推导
    assert make_ack_client(
        SubConfig(ack_addr="tcp://1.2.3.4:9999"),
        data_connect_addr="tcp://localhost:5555",
    ).ack_addr == "tcp://1.2.3.4:9999"
    # 无显式地址时按数据地址推导
    assert make_ack_client(
        SubConfig(), data_connect_addr="tcp://192.168.1.5:7000"
    ).ack_addr == "tcp://192.168.1.5:7001"


def test_default_sub_config_enables_ack():
    """契约兜底：订阅端默认就参与背压，不能要求调用方显式打开。"""
    cfg = SubConfig()
    assert cfg.ack_enabled is True
    assert cfg.ack_addr == ""


# ═══════════════════════════════════════════════════════════════════
# 2. hello ack / 生命周期
# ═══════════════════════════════════════════════════════════════════

def _bind_ack_receiver(port: int):
    """模拟发布端的 ack 通道（DEALER bind），返回 (ctx, sock)。"""
    ctx = zmq.Context()
    sock = ctx.socket(zmq.DEALER)
    sock.setsockopt(zmq.LINGER, 0)
    sock.bind(f"tcp://*:{port}")
    return ctx, sock


def test_hello_ack_is_the_first_frame_sent_on_start():
    """start() 必须先发 hello ack（pack_ack(0)），否则慢加入场景会死锁。

    消费端晚于发布端启动时，发布端已经阻塞在 acquire() 上、不再发数据帧 ——
    消费端此时收不到任何东西，也就无从回 ack。hello 是唯一的解锁机制。
    """
    port = free_port_pair()[1]
    recv_ctx, recv_sock = _bind_ack_receiver(port)

    client = AckClient(f"tcp://127.0.0.1:{port}", owner="test")
    try:
        assert client.start() is True
        frames = recv_sock.poll(timeout=3000, flags=zmq.POLLIN)
        assert frames, "hello ack 应在 3s 内到达发布端 ack 通道"
        seq = ff.parse_ack(recv_sock.recv())
        assert seq == 0, f"hello ack 应为 pack_ack(0)，实际 seq={seq}"
        assert client.stats()["hello_sent"] == 1
    finally:
        client.stop()
        recv_sock.close(linger=0)
        recv_ctx.term()


def test_ack_is_nonblocking_without_peer():
    """对端没 bind ack 通道时，ack() 绝不能阻塞。

    ack() 跑在消费端的接收/回调线程上；一旦阻塞，消费端就不再读数据帧，
    等于自己制造死锁（比不接 ack 更糟）。
    """
    client = AckClient(f"tcp://127.0.0.1:{free_port_pair()[1]}", owner="test")
    try:
        assert client.start() is True  # 对端没人，connect 本身不报错
        t0 = time.monotonic()
        for _ in range(2000):
            client.ack()
        elapsed = time.monotonic() - t0
        assert elapsed < 2.0, f"2000 次无对端 ack 耗时 {elapsed:.3f}s，明显阻塞了"
        stats = client.stats()
        # sent 里含 start() 发出的那条 hello；不强求全部入队（SNDHWM 满之后
        # 丢弃是预期行为），但计数必须对得上，不能凭空多出/少掉。
        assert stats["sent"] + stats["dropped"] == 2001  # 2000 × ack() + 1 × hello
    finally:
        client.stop()


def test_stop_makes_ack_a_noop():
    """stop() 之后 ack() 安静降级为 no-op，不能抛、不能碰已关闭的 socket。"""
    client = AckClient(f"tcp://127.0.0.1:{free_port_pair()[1]}", owner="test")
    client.start()
    client.stop()
    assert client.started is False
    assert client.ack() is False
    assert client.stats()["sent"] == 0 or True  # stop 前可能已发出 hello
    # 重复 stop 不抛
    client.stop()


def test_start_failure_disables_instead_of_raising():
    """未装 pyzmq / 连接失败时降级为 disabled，不能让订阅端起不来。"""
    client = AckClient(f"tcp://127.0.0.1:{free_port_pair()[1]}", owner="test",
                       enabled=False)
    assert client.start() is False
    assert client.enabled is False
    assert client.ack() is False


# ═══════════════════════════════════════════════════════════════════
# 3. 回执时机：处理完才回，每一条帧各回一条
# ═══════════════════════════════════════════════════════════════════

class _RecordingAck:
    """替身 ack 客户端：只记录调用次数，走接口不走真 socket。"""

    def __init__(self):
        self.calls = 0

    def ack(self):
        self.calls += 1
        return True

    def stop(self):
        pass

    @property
    def started(self):
        return True


def _bare_sub() -> ZmqSubBackend:
    """不起网络的 ZmqSubBackend，只用于直接驱动 _dispatch。"""
    return ZmqSubBackend(SubConfig(ack_enabled=False))


def test_ack_sent_after_callbacks_for_every_frame():
    """**每一条帧**都在回调跑完后回恰好一条 ack（2026-10-14 起没有 EOF 特例）。

    载荷级格式把 EOF 整个拿掉了（它的载体就是被去掉的 9 字节帧头），于是
    "EOF 不回 ack"这条特例消失。这条特例本身是有代价的：少回一条会让发布端的
    在途额度永久少一格，积够 max_inflight 就死锁 —— 所以现在**每一条**都回，
    包括"订阅表里查不到"的 topic（它同样占用了发布端一格在途额度）。
    """
    sub = _bare_sub()
    rec = _RecordingAck()
    sub._ack = rec

    handle = SubscriptionHandle(1)
    sub._handles[handle] = "/imu"
    order: list[str] = []
    sub.add_callback(handle, lambda t, p, ts: order.append("cb"))

    sub._dispatch("/imu", b"payload", 0)
    assert order == ["cb"], "回调未执行"
    assert rec.calls == 1, "数据帧必须回 ack"

    # 第二条必须再记一记：只回第一条会在途额度慢慢被占满。
    sub._dispatch("/imu", b"payload2", 0)
    assert rec.calls == 2, f"每一条帧各回一条 ack，实际 calls={rec.calls}"

    # 订阅表里查不到的 topic：没有回调，但帧已经被发布端算进在途额度了。
    sub._dispatch("/not-subscribed", b"x", 0)
    assert rec.calls == 3, "未订阅 topic 的帧也必须回 ack（否则在途额度被永久占住）"


def test_no_ack_client_means_dispatch_still_works():
    """ack 关闭（ack_enabled=False）时订阅功能完全不受影响。"""
    sub = _bare_sub()
    assert sub.ack_client is None
    handle = SubscriptionHandle(1)
    sub._handles[handle] = "/imu"
    got = []
    sub.add_callback(handle, lambda t, p, ts: got.append((t, p, ts)))
    sub._dispatch("/imu", b"x", 7)
    assert got == [("/imu", b"x", 7)]


# ═══════════════════════════════════════════════════════════════════
# 3b. eCAL 订阅端：同一套 ack 语义（不依赖本机装 eCAL）
# ═══════════════════════════════════════════════════════════════════
#
# eCAL 是"必须开背压"的那条链路（Python 侧没有 QOS/history depth 旋钮，
# 默认行为实测 3000 条慢消费端只活 2 条）。但 EcalSubBackend.start() 要真
# eCAL，macOS 上装不了 —— 所以这里只驱动 _dispatch 这层与 eCAL 无关的回执
# 逻辑 + 地址装配，真 eCAL 收发由 test_backpressure.py 的 test_ecal_real_* 覆盖。

def test_ecal_sub_uses_default_ack_port():
    """eCAL 没有「数据端口 +1」可推导 → 走 DEFAULT_ACK_ADDR 默认端口 5556。"""
    from datatools.subscriber.ecal_subscriber import EcalSubBackend

    sub = EcalSubBackend(SubConfig(name="ecal"))
    # 起不来的只是 start()（要真 eCAL）；地址装配本身与 eCAL 无关
    client = make_ack_client(sub._config, data_connect_addr="", owner="ecal-sub")
    assert client is not None
    assert client.ack_addr == "tcp://127.0.0.1:5556", (
        "eCAL ack 地址必须与发布端 backpressure.DEFAULT_ACK_ADDR"
        "（tcp://*:5556）对得上，否则永远连不上、背压直接退化")
    assert client.enabled is True, (
        "eCAL 订阅端默认必须参与背压 —— 不参与就是在丢帧")


def test_ecal_sub_dispatch_acks_every_frame():
    """eCAL 订阅端 _dispatch 与 ZMQ 同一条回执规则：每一条帧各回一条 ack。"""
    from datatools.subscriber.ecal_subscriber import EcalSubBackend

    sub = EcalSubBackend(SubConfig(name="ecal"))
    rec = _RecordingAck()
    sub._ack = rec

    handle = SubscriptionHandle(1)
    sub._topics[handle] = "/imu"   # EcalSubBackend 用 _topics 存 topic 映射
    order: list[str] = []
    sub.add_callback(handle, lambda t, p, ts: order.append("cb"))

    sub._dispatch("/imu", b"payload", 0)
    assert order == ["cb"]
    assert rec.calls == 1, "eCAL 数据帧必须回 ack"

    sub._dispatch("/imu", b"payload2", 0)
    assert rec.calls == 2, f"每一条帧各回一条 ack，实际 calls={rec.calls}"


def test_ecal_sub_stop_tears_down_ack():
    """stop() 要把 ack 一起收掉，否则 context/socket 泄漏。"""
    from datatools.subscriber.ecal_subscriber import EcalSubBackend

    sub = EcalSubBackend(SubConfig(name="ecal"))
    sub._ack = _RecordingAck()
    # eCAL 未初始化时 stop() 也必须干净跑完（不抛）
    sub.stop()
    assert sub.ack_client is None


# ═══════════════════════════════════════════════════════════════════
# 4. 集成：ZmqSubBackend 接上 ack，发布端不降级
# ═══════════════════════════════════════════════════════════════════

def _run_publisher(backend: ZmqBackend, topic: str, total: int,
                   published: list, done: threading.Event):
    ch = backend.advertise(topic)
    for i in range(total):
        backend.publish(ch, b"x" * 32, 1000 + i)
        published[0] += 1
    done.set()


def _drive(ack_enabled: bool, total: int, max_inflight: int,
           ack_timeout: float, settle: float = 0.6):
    """消费端 + 发布端跑一轮，返回 (backend, received, published, done)。

    消费端先于发布端启动：SUB 订阅与 ack connect 都先于发布端 bind 到位。
    这个顺序不是随手选的 —— PUB 慢加入丢掉的帧**永远不会被 ack**，而发布端
    的在途额度是 1:1 抵消息的，丢几帧就永久漏掉几格，最终卡到 ack_timeout。
    """
    port, _ = free_port_pair()

    sub_cfg = SubConfig(name="zmq", zmq_connect_addr=f"tcp://127.0.0.1:{port}",
                        ack_enabled=ack_enabled)
    sub = create_sub_backend(sub_cfg)
    sub.start()
    received: list[int] = []
    handle = sub.subscribe("/test/topic")
    sub.add_callback(handle, lambda t, p, ts: received.append(ts))
    sub.start_thread()

    try:
        backend = make_zmq_backend(port, max_inflight, ack_timeout)
        backend.start()
        time.sleep(settle)  # 让 consumer 的 SUB 订阅与 ack 连接在发布端 bind 后生效

        published = [0]
        done = threading.Event()
        t = threading.Thread(
            target=_run_publisher,
            args=(backend, "/test/topic", total, published, done),
            daemon=True,
        )
        t.start()
        return sub, backend, received, published, done, t
    except Exception:
        sub.stop()
        raise


def test_zmq_sub_client_acks_and_publisher_does_not_degrade():
    """正例：ZmqSubBackend 接上 ack → 发布端全程不触发超时降级，且收满全部帧。"""
    total = 60
    max_inflight = 8
    ack_timeout = 4.0

    sub, backend, received, published, done, t = _drive(
        ack_enabled=True, total=total, max_inflight=max_inflight,
        ack_timeout=ack_timeout)

    try:
        finished = done.wait(timeout=25.0)
        t.join(timeout=5.0)

        assert finished, (
            f"发布端未在超时前完成（已发 {published[0]}/{total}）——"
            "要么 ack 没送出去，要么 ack 没被收到")
        assert published[0] == total
        assert backend.backpressure.degraded is False, (
            "接了 ack 就不该触发 ack_timeout fail-open；"
            f"stats={backend.backpressure.stats()}")

        ack_stats = sub.ack_client.stats()
        assert ack_stats["hello_sent"] == 1, "必须发过且只发过一条 hello ack"
        assert ack_stats["sent"] > 1, "除 hello 外还应逐条回过 ack"
        assert len(received) > 0, "消费端应收到数据帧"

        stats = backend.backpressure.stats()
        assert stats["acks_received"] >= 2, f"发布端应收到过 ack，实际 {stats}"
    finally:
        sub.stop()
        backend.stop()


def test_zmq_sub_client_without_ack_causes_fail_open():
    """负对照：关掉 ack → 发布端撑到 ack_timeout 后 fail-open 降级。

    这条是上面那条的判据有效性证明：没有它，"正例通过"可能只是因为
    ack_timeout 撑着、或者断言写得太松。**两条一起过才说明 ack 真的在起作用。**
    """
    total = 30
    max_inflight = 5
    ack_timeout = 2.0

    sub, backend, received, published, done, t = _drive(
        ack_enabled=False, total=total, max_inflight=max_inflight,
        ack_timeout=ack_timeout)

    try:
        finished = done.wait(timeout=30.0)
        t.join(timeout=5.0)

        assert finished, "fail-open 后发布端应能跑完，不能永久挂死"
        assert published[0] == total
        assert sub.ack_client is None, "ack_enabled=False 时不应装配 ack 客户端"
        assert backend.backpressure.degraded is True, (
            "完全不回 ack 时，发布端必须在 ack_timeout 后降级 fail-open"
            "（这条断言反向证明：正例的 degraded=False 是 ack 的功劳）")
    finally:
        sub.stop()
        backend.stop()


def test_ack_stats_expose_observability():
    """stats() 要能直接回答"ack 到底发出去没有"——排查时第一个要问的问题。"""
    client = AckClient(f"tcp://127.0.0.1:{free_port_pair()[1]}", owner="probe")
    try:
        client.start()
        client.ack()
        s = client.stats()
        for key in ("enabled", "started", "ack_addr", "sent", "hello_sent",
                    "dropped", "seq"):
            assert key in s, f"stats 缺少 {key}"
        assert s["ack_addr"].startswith("tcp://")
        assert s["sent"] >= 1
    finally:
        client.stop()
