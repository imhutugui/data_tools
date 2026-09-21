#!/usr/bin/env bash
# datatools_cpp — WebSocket (Foxglove) 后端跨进程测试。
#
# 验证内容：
#   1. json_lite 自检（解析不可信输入）
#   2. Foxglove 协议 v1：serverInfo → advertise → subscribe → binary
#      [0x01][u32 LE channel][u64 LE ts][payload]
#   3. Python WsBackend raw 兼容格式：{"op":"binary"} 头 + [8B 大端 ts][payload]
#   4. 多 topic 同时收发（每 topic 独立校验，frame_id 防串流）
#   5. 多客户端扇出（同一条消息发给多个订阅端）
#   6. 子协议协商：请求 foxglove.websocket.v1 时服务器回选（Foxglove Studio 必需）
#   7. advertise 内嵌 schema：base64 FileDescriptorSet 可被解析回消息类型
#      （Python protobuf 独立解码，验证 Foxglove Studio 能直接解码 protobuf）
#
# 用法:
#   ./tests/test_ws_roundtrip.sh
#   FRAMES=50 ./tests/test_ws_roundtrip.sh
#
# 退出码:
#   0  通过
#   1  失败
#   77 跳过（未找到 Boost.Beast 或构建失败）

set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CPP_DIR="$(dirname "$SCRIPT_DIR")"
BUILD_DIR="${DATATOOLS_CPP_WS_BUILD_DIR:-$CPP_DIR/build_ws}"

FRAMES="${FRAMES:-100}"
TOPIC="${TOPIC:-/sensor_msgs/Imu}"
TOPIC2="${TOPIC2:-/nav_msgs/Odometry}"
TIMEOUT_S="${TIMEOUT_S:-20}"
PORT_BASE="${PORT_BASE:-18770}"

PUBLISHER="$BUILD_DIR/datatools_ws_publisher_example"
SUBSCRIBER="$BUILD_DIR/datatools_ws_subscriber_example"
JSON_SELFTEST="$BUILD_DIR/datatools_cpp_json_selftest"

# --- 1. Boost.Beast 可用性检查 ---
if ! find /usr/lib /usr/local/lib /opt -maxdepth 5 -name "BoostConfig.cmake" 2>/dev/null | grep -q .; then
    echo "[test] SKIP: Boost (Beast) not found (install libboost-dev libboost-system-dev)"
    exit 77
fi

# --- 2. 配置 + 编译 ---
cmake -S "$CPP_DIR" -B "$BUILD_DIR" \
    -DCMAKE_BUILD_TYPE=Release \
    -DDATATOOLS_CPP_ENABLE_ZMQ=OFF \
    -DDATATOOLS_CPP_ENABLE_WS=ON >/dev/null || {
    echo "[test] ERROR: cmake configure failed"
    exit 1
}

cmake --build "$BUILD_DIR" -j"$(nproc)" \
    --target datatools_ws_publisher_example datatools_ws_subscriber_example \
             datatools_cpp_json_selftest || {
    echo "[test] ERROR: build failed"
    exit 1
}

FAILED=0

echo "--- [json-selftest] ---"
if "$JSON_SELFTEST"; then
    echo "[test]   ok: json_lite"
else
    echo "[test] FAIL [json-selftest]"
    FAILED=1
fi

# run_case <label> <protocol> <frames> <topics> <expected> <port>
run_case() {
    local label="$1" protocol="$2" frames="$3" topics="$4" expected="$5" port="$6"

    local pub_log sub_log ppid rc
    pub_log="$(mktemp)"
    sub_log="$(mktemp)"

    "$PUBLISHER" "$frames" "$topics" "$protocol" "$port" >"$pub_log" 2>&1 &
    ppid=$!
    sleep 1
    "$SUBSCRIBER" "ws://127.0.0.1:$port" "$topics" "$expected" "$TIMEOUT_S" \
        --protocol "$protocol" >"$sub_log" 2>&1
    rc=$?
    wait "$ppid"
    local pub_rc=$?

    echo "--- [$label] publisher ---"
    tail -1 "$pub_log"
    echo "--- [$label] subscriber ---"
    grep -E "RESULT|PASS|FAIL" "$sub_log"

    if [ "$rc" -ne 0 ] || ! grep -q "PASS" "$sub_log"; then
        echo "[test] FAIL [$label]: subscriber exit=$rc"
        FAILED=1
    fi
    if [ "$pub_rc" -ne 0 ]; then
        echo "[test] FAIL [$label]: publisher exit=$pub_rc"
        FAILED=1
    fi
    if ! grep -q "unknown_channel=0" "$sub_log"; then
        echo "[test] FAIL [$label]: frames arrived on unmapped channels"
        FAILED=1
    fi

    rm -f "$pub_log" "$sub_log"
}

# 场景 A：Foxglove 单 topic
run_case "foxglove-single" foxglove "$FRAMES" "$TOPIC" "$FRAMES" "$PORT_BASE"

# 场景 B：Foxglove 多 topic（Imu + Odometry 交错）
run_case "foxglove-multi" foxglove "$FRAMES" "$TOPIC,$TOPIC2" \
    "$(( FRAMES * 2 ))" "$(( PORT_BASE + 1 ))"

# 场景 C：raw 单 topic（对齐 Python WsBackend）
run_case "raw-single" raw "$FRAMES" "$TOPIC" "$FRAMES" "$(( PORT_BASE + 2 ))"

# 场景 D：raw 多 topic
run_case "raw-multi" raw "$FRAMES" "$TOPIC,$TOPIC2" \
    "$(( FRAMES * 2 ))" "$(( PORT_BASE + 3 ))"

# 场景 E：多客户端扇出（同一条消息发给 2 个订阅端）
run_multi_client_case() {
    local label="multi-client" frames="$1" port="$2"
    local pub_log a_log b_log ppid rc_a rc_b

    pub_log="$(mktemp)"; a_log="$(mktemp)"; b_log="$(mktemp)"

    "$PUBLISHER" "$frames" "$TOPIC" foxglove "$port" >"$pub_log" 2>&1 &
    ppid=$!
    sleep 0.5
    "$SUBSCRIBER" "ws://127.0.0.1:$port" "$TOPIC" "$frames" "$TIMEOUT_S" \
        --protocol foxglove >"$a_log" 2>&1 &
    local a_pid=$!
    "$SUBSCRIBER" "ws://127.0.0.1:$port" "$TOPIC" "$frames" "$TIMEOUT_S" \
        --protocol foxglove >"$b_log" 2>&1 &
    local b_pid=$!
    wait "$a_pid"; rc_a=$?
    wait "$b_pid"; rc_b=$?
    wait "$ppid"

    echo "--- [$label] subscriber A ---"
    grep -E "RESULT|PASS|FAIL" "$a_log"
    echo "--- [$label] subscriber B ---"
    grep -E "RESULT|PASS|FAIL" "$b_log"

    if [ "$rc_a" -ne 0 ] || ! grep -q "PASS" "$a_log"; then
        echo "[test] FAIL [$label]: subscriber A exit=$rc_a"
        FAILED=1
    fi
    if [ "$rc_b" -ne 0 ] || ! grep -q "PASS" "$b_log"; then
        echo "[test] FAIL [$label]: subscriber B exit=$rc_b"
        FAILED=1
    fi
    rm -f "$pub_log" "$a_log" "$b_log"
}

run_multi_client_case "$(( FRAMES / 2 ))" "$(( PORT_BASE + 4 ))"

# 场景 F：子协议协商（独立实现，不复用 C++ 客户端代码）
if command -v python3 >/dev/null 2>&1 && [ "${SKIP_HANDSHAKE:-0}" != "1" ]; then
    handshake_port="$(( PORT_BASE + 5 ))"
    pub_log="$(mktemp)"
    "$PUBLISHER" 20 "$TOPIC" foxglove "$handshake_port" >"$pub_log" 2>&1 &
    ppid=$!
    sleep 1
    if python3 - "$handshake_port" <<'PY'
import base64
import json
import os
import socket
import sys

port = int(sys.argv[1])


def handshake(subproto):
    sock = socket.create_connection(("127.0.0.1", port), timeout=5)
    key = base64.b64encode(os.urandom(16)).decode()
    req = (
        f"GET / HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n"
        "Upgrade: websocket\r\nConnection: Upgrade\r\n"
        f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n"
    )
    if subproto:
        req += f"Sec-WebSocket-Protocol: {subproto}\r\n"
    req += "\r\n"
    sock.sendall(req.encode())

    buf = b""
    while b"\r\n\r\n" not in buf:
        chunk = sock.recv(4096)
        if not chunk:
            raise RuntimeError("connection closed during handshake")
        buf += chunk
    head, _, rest = buf.partition(b"\r\n\r\n")
    lines = head.decode(errors="replace").split("\r\n")

    data = rest
    while len(data) < 2:
        data += sock.recv(4096)
    length = data[1] & 0x7F
    idx = 2
    if length == 126:
        while len(data) < 4:
            data += sock.recv(4096)
        length = int.from_bytes(data[2:4], "big")
        idx = 4
    elif length == 127:
        while len(data) < 10:
            data += sock.recv(4096)
        length = int.from_bytes(data[2:10], "big")
        idx = 10
    while len(data) < idx + length:
        data += sock.recv(4096)
    sock.close()
    return lines, data[idx:idx + length].decode(errors="replace")


def header(lines, name):
    for line in lines[1:]:
        k, _, v = line.partition(":")
        if k.strip().lower() == name:
            return v.strip()
    return ""


ok = True

lines, first = handshake("foxglove.websocket.v1")
if not lines[0].startswith("HTTP/1.1 101"):
    print("  FAIL: no 101 upgrade response")
    ok = False
if header(lines, "sec-websocket-protocol").lower() != "foxglove.websocket.v1":
    print("  FAIL: server did not echo the requested subprotocol")
    ok = False
info = json.loads(first)
if info.get("op") != "serverInfo":
    print(f"  FAIL: first frame is not serverInfo: {first}")
    ok = False
if "protobuf" not in info.get("supportedEncodings", []):
    print("  FAIL: supportedEncodings missing protobuf")
    ok = False

lines2, first2 = handshake(None)
if header(lines2, "sec-websocket-protocol"):
    print("  FAIL: server echoed a subprotocol that was not requested")
    ok = False

print("  ok: handshake + serverInfo + subprotocol negotiation")
sys.exit(0 if ok else 1)
PY
    then
        echo "[test]   ok: subprotocol negotiation"
    else
        echo "[test] FAIL [handshake]: subprotocol negotiation"
        FAILED=1
    fi
    wait "$ppid"
    rm -f "$pub_log"
else
    echo "[test] WARN: skipping handshake case (python3 unavailable)"
fi

# 场景 G：advertise 内嵌 schema（FileDescriptorSet）——用 Python protobuf 独立解码
# 验证 schemaName 与 schema 自洽，且消息类型可被反查，Foxglove Studio 才能直接解码。
if command -v python3 >/dev/null 2>&1 && [ "${SKIP_SCHEMA:-0}" != "1" ]; then
    schema_port="$(( PORT_BASE + 6 ))"
    pub_log="$(mktemp)"
    "$PUBLISHER" 20 "$TOPIC" foxglove "$schema_port" >"$pub_log" 2>&1 &
    ppid=$!
    sleep 1
    python3 - "$schema_port" <<'PY'
import base64
import json
import os
import socket
import sys

try:
    from google.protobuf import descriptor_pb2, descriptor_pool
except Exception as exc:  # pragma: no cover
    print(f"  SKIP: python protobuf unavailable: {exc}")
    sys.exit(77)

port = int(sys.argv[1])
sock = socket.create_connection(("127.0.0.1", port), timeout=5)
key = base64.b64encode(os.urandom(16)).decode()
req = (
    f"GET / HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\n"
    "Upgrade: websocket\r\nConnection: Upgrade\r\n"
    f"Sec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n"
    "Sec-WebSocket-Protocol: foxglove.websocket.v1\r\n\r\n"
)
sock.sendall(req.encode())

buf = b""
while b"\r\n\r\n" not in buf:
    buf += sock.recv(4096)
head, _, buf = buf.partition(b"\r\n\r\n")
if not head.startswith(b"HTTP/1.1 101"):
    print(f"  FAIL: no 101 upgrade: {head!r}")
    sys.exit(1)


def read_text():
    """读取一个未掩码的服务端文本帧（跳过 ping/pong）。"""
    global buf
    while True:
        while len(buf) < 2:
            buf += sock.recv(65536)
        opcode = buf[0] & 0x0F
        length = buf[1] & 0x7F
        idx = 2
        if length == 126:
            while len(buf) < 4:
                buf += sock.recv(65536)
            length = int.from_bytes(buf[2:4], "big")
            idx = 4
        elif length == 127:
            while len(buf) < 10:
                buf += sock.recv(65536)
            length = int.from_bytes(buf[2:10], "big")
            idx = 10
        while len(buf) < idx + length:
            buf += sock.recv(65536)
        payload = buf[idx:idx + length]
        buf = buf[idx + length:]
        if opcode == 0x1:
            return payload.decode()
        # 非文本（ping/pong/binary）继续读


ok = True
info = json.loads(read_text())
if info.get("op") != "serverInfo":
    print(f"  FAIL: expected serverInfo, got {info}")
    ok = False

adv = json.loads(read_text())
while adv.get("op") != "advertise":
    adv = json.loads(read_text())

channels = adv.get("channels", [])
if not channels:
    print("  FAIL: advertise carried no channels")
    ok = False

for ch in channels:
    if ch.get("encoding") != "protobuf":
        print(f"  FAIL: encoding != protobuf: {ch.get('encoding')}")
        ok = False
    if ch.get("schemaEncoding") != "protobuf":
        print("  FAIL: schemaEncoding != protobuf")
        ok = False
    name = ch.get("schemaName")
    blob = ch.get("schema")
    if not name or not blob:
        print("  FAIL: schemaName/schema missing")
        ok = False
        continue
    try:
        raw = base64.b64decode(blob, validate=True)
    except Exception as exc:
        print(f"  FAIL: schema is not valid base64: {exc}")
        ok = False
        continue
    fds = descriptor_pb2.FileDescriptorSet()
    try:
        fds.ParseFromString(raw)
    except Exception as exc:
        print(f"  FAIL: schema is not a FileDescriptorSet: {exc}")
        ok = False
        continue
    pool = descriptor_pool.DescriptorPool()
    try:
        for f in fds.file:
            pool.Add(f)
        desc = pool.FindMessageTypeByName(name)
    except Exception as exc:
        print(f"  FAIL: cannot resolve {name} from decoded FDS: {exc}")
        ok = False
        continue
    if desc.full_name != name:
        print(f"  FAIL: descriptor full_name {desc.full_name} != {name}")
        ok = False
    else:
        deps = [f.name for f in fds.file]
        print(f"  ok: {ch.get('topic')} schema={name} (FDS {len(raw)}B, {len(deps)} file(s))")

sock.close()
sys.exit(0 if ok else 1)
PY
    rc=$?
    if [ "$rc" -eq 0 ]; then
        echo "[test]   ok: advertise embeds a decodable FileDescriptorSet"
    elif [ "$rc" -eq 77 ]; then
        echo "[test] SKIP [schema]: python protobuf unavailable"
    else
        echo "[test] FAIL [schema]: advertise schema is not decodable"
        FAILED=1
    fi
    wait "$ppid"
    rm -f "$pub_log"
else
    echo "[test] WARN: skipping schema case (python3 unavailable)"
fi

if [ "$FAILED" -eq 0 ]; then
    echo "[test] PASS: WebSocket (Foxglove) round-trip (foxglove + raw + multi-topic + multi-client + subprotocol + schema)"
    exit 0
fi

echo "[test] FAIL: WebSocket (Foxglove) round-trip"
exit 1
