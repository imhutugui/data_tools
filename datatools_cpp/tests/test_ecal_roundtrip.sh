#!/usr/bin/env bash
# datatools_cpp — eCAL 跨进程 round-trip 测试。
#
# 验证内容：
#   1. EcalPublisher 能以 [8B 大端 ts + protobuf] 格式发布到 eCAL topic "proto:{topic}"
#   2. EcalConsumer 能订阅、剥离 8B 前缀、解析 protobuf、还原时间戳
#   3. 跨进程无丢帧、序号连续、时间戳单调
#   4. 大载荷（~320KB/帧，模拟 PointCloud2）在 eCAL 共享内存下完整传输
#   5. 多 topic 同时收发：每 topic 独立校验（无串流、序号各自连续）
#   6. 订阅端中途离线：消费者发到一半退出后，发布端不受影响，
#      新订阅端仍能接入并收到数据
#
# 用法:
#   ./tests/test_ecal_roundtrip.sh                    # 默认全部场景
#   FRAMES=500 ./tests/test_ecal_roundtrip.sh
#   SKIP_BIG=1 ./tests/test_ecal_roundtrip.sh         # 跳过大载荷场景
#   SKIP_OFFLINE=1 ./tests/test_ecal_roundtrip.sh     # 跳过订阅端离线场景
#
# 退出码:
#   0  通过
#   1  失败
#   77 跳过（未安装 eCAL）

set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CPP_DIR="$(dirname "$SCRIPT_DIR")"
BUILD_DIR="${DATATOOLS_CPP_BUILD_DIR:-$CPP_DIR/build}"

FRAMES="${FRAMES:-100}"
TOPIC="${TOPIC:-/sensor_msgs/Imu}"
TOPIC2="${TOPIC2:-/nav_msgs/Odometry}"
TIMEOUT_S="${TIMEOUT_S:-20}"

CONSUMER="$BUILD_DIR/datatools_ecal_consumer_example"
PRODUCER="$BUILD_DIR/datatools_ecal_producer_example"

# --- 1. eCAL 可用性检查 ---
if ! find /usr /usr/local /opt -maxdepth 6 -name "eCALConfig.cmake" 2>/dev/null | grep -q .; then
    echo "[test] SKIP: eCAL not found (install eCAL 5.x to run this test)"
    exit 77
fi

# --- 2. proto C++ 代码 ---
# CMake 会自动探测仓库预生成的 proto 代码是否与本机 protobuf runtime 兼容；
# 不兼容时用本机 protoc 自动重新生成（DATATOOLS_CPP_PROTO_AUTOGEN=ON，默认开启）。
# 这里只做提示性检查。
if command -v protoc >/dev/null 2>&1; then
    echo "[test] protoc: $(protoc --version) — CMake will regenerate proto if pre-generated code is incompatible"
else
    echo "[test] WARN: protoc not found; relying on pre-generated proto headers"
fi

# --- 3. 配置 + 编译（仅 eCAL 目标）---
cmake -S "$CPP_DIR" -B "$BUILD_DIR" \
    -DCMAKE_BUILD_TYPE=Release \
    -DDATATOOLS_CPP_ENABLE_ECAL=ON >/dev/null || {
    echo "[test] ERROR: cmake configure failed"
    exit 1
}

cmake --build "$BUILD_DIR" -j"$(nproc)" \
    --target datatools_ecal_consumer_example datatools_ecal_producer_example || {
    echo "[test] ERROR: build failed"
    exit 1
}

FAILED=0

# wait_for_grep <file> <pattern> <timeout_s> → 0 若 pattern 出现
wait_for_grep() {
    local file="$1" pattern="$2" timeout="${3:-15}"
    local end=$(( $(date +%s) + timeout ))
    while [ "$(date +%s)" -lt "$end" ]; do
        if grep -q -- "$pattern" "$file" 2>/dev/null; then
            return 0
        fi
        sleep 0.1
    done
    return 1
}

# run_case <label> <frames> <topic> <pad> <min_max_payload>
run_case() {
    local label="$1" frames="$2" topic="$3" pad="$4" min_payload="$5"

    local consumer_log producer_log cpid rc
    consumer_log="$(mktemp)"
    producer_log="$(mktemp)"

    "$CONSUMER" "$topic" "$frames" "$TIMEOUT_S" >"$consumer_log" 2>&1 &
    cpid=$!
    sleep 1
    "$PRODUCER" "$frames" "$topic" "$pad" >"$producer_log" 2>&1
    wait "$cpid"
    rc=$?

    echo "--- [$label] producer ---"
    tail -2 "$producer_log"
    echo "--- [$label] consumer ---"
    tail -2 "$consumer_log"

    if [ "$rc" -ne 0 ] || ! grep -q "PASS" "$consumer_log"; then
        echo "[test] FAIL [$label]: consumer exit=$rc"
        FAILED=1
    elif [ "$min_payload" -gt 0 ]; then
        local got_payload
        got_payload="$(sed -n 's/.*max_payload=\([0-9]*\).*/\1/p' "$consumer_log" | tail -1)"
        if [ -z "$got_payload" ] || [ "$got_payload" -lt "$min_payload" ]; then
            echo "[test] FAIL [$label]: max_payload=$got_payload < expected $min_payload"
            FAILED=1
        fi
    fi

    rm -f "$consumer_log" "$producer_log"
}

# run_multi_topic_case <label> <frames_per_topic> <topic_a> <topic_b>
# 两个 topic 交错发布，消费者同时订阅；断言每 topic 独立收到且无串流。
run_multi_topic_case() {
    local label="$1" frames="$2" ta="$3" tb="$4"
    local expected=$(( frames * 2 ))

    local consumer_log producer_log cpid rc
    consumer_log="$(mktemp)"
    producer_log="$(mktemp)"

    "$CONSUMER" "$ta,$tb" "$expected" "$TIMEOUT_S" >"$consumer_log" 2>&1 &
    cpid=$!
    sleep 1
    "$PRODUCER" "$frames" "$ta,$tb" 0 >"$producer_log" 2>&1
    wait "$cpid"
    rc=$?

    echo "--- [$label] producer ---"
    tail -2 "$producer_log"
    echo "--- [$label] consumer ---"
    grep -E "RESULT|TOPIC|PASS|FAIL" "$consumer_log"

    if [ "$rc" -ne 0 ] || ! grep -q "PASS" "$consumer_log"; then
        echo "[test] FAIL [$label]: consumer exit=$rc"
        FAILED=1
    fi
    if ! grep -q "topics=2" "$consumer_log"; then
        echo "[test] FAIL [$label]: expected 2 topics in RESULT"
        FAILED=1
    fi
    # 每个 topic 独立收到 frames 帧，且序号连续（disc=0）
    for t in "$ta" "$tb"; do
        if grep -q "TOPIC $t n=$frames disc=0 ts_mono=1 invalid=0 wrong_topic=0" "$consumer_log"; then
            echo "[test]   ok: $t n=$frames disc=0"
        else
            echo "[test] FAIL [$label]: topic $t did not receive $frames clean frames"
            FAILED=1
        fi
    done

    rm -f "$consumer_log" "$producer_log"
}

# run_offline_case <label> <producer_frames> <a_frames> <b_frames>
# 订阅端 A 收到 a_frames 后优雅退出（中途离线），随后订阅端 B 接入；
# 发布端必须全程存活并正常结束。
run_offline_case() {
    local label="$1" producer_frames="$2" a_frames="$3" b_frames="$4"

    local a_log b_log producer_log ppid rc
    a_log="$(mktemp)"
    b_log="$(mktemp)"
    producer_log="$(mktemp)"

    "$PRODUCER" "$producer_frames" "$TOPIC" 0 >"$producer_log" 2>&1 &
    ppid=$!
    sleep 0.5

    # A：收到 a_frames 后主动 stop() 并退出（模拟订阅端中途离线）
    "$CONSUMER" "$TOPIC" "$a_frames" "$TIMEOUT_S" --exit-after "$a_frames" \
        >"$a_log" 2>&1
    rc=$?
    echo "--- [$label] consumer A ---"
    grep -E "RESULT|PASS|FAIL" "$a_log"
    if [ "$rc" -ne 0 ] || ! grep -q "PASS" "$a_log"; then
        echo "[test] FAIL [$label]: consumer A exit=$rc (expected graceful mid-stream exit)"
        FAILED=1
    fi

    # 发布端必须仍存活
    if kill -0 "$ppid" 2>/dev/null; then
        echo "[test]   ok: producer still alive after A went offline"
    else
        echo "[test] FAIL [$label]: producer died when A went offline"
        FAILED=1
        wait "$ppid" 2>/dev/null
        rm -f "$a_log" "$b_log" "$producer_log"
        return
    fi

    sleep 0.5
    # B：新订阅端接入仍在发布的 producer
    "$CONSUMER" "$TOPIC" "$b_frames" "$TIMEOUT_S" >"$b_log" 2>&1
    rc=$?
    echo "--- [$label] consumer B ---"
    grep -E "RESULT|PASS|FAIL" "$b_log"
    if [ "$rc" -ne 0 ] || ! grep -q "PASS" "$b_log"; then
        echo "[test] FAIL [$label]: consumer B exit=$rc (re-attach failed)"
        FAILED=1
    fi

    wait "$ppid"
    rc=$?
    echo "--- [$label] producer ---"
    tail -2 "$producer_log"
    if [ "$rc" -ne 0 ]; then
        echo "[test] FAIL [$label]: producer exit=$rc after subscriber churn"
        FAILED=1
    else
        echo "[test]   ok: producer completed normally (published all frames)"
    fi

    rm -f "$a_log" "$b_log" "$producer_log"
}

# run_killed_case <label> <producer_frames> <b_frames>
# 订阅端 A 在收到数据途中被 SIGKILL（非正常离线）；发布端必须存活，
# 且新订阅端 B 仍能接入。
run_killed_case() {
    local label="$1" producer_frames="$2" b_frames="$3"

    local a_log b_log producer_log ppid apid rc
    a_log="$(mktemp)"
    b_log="$(mktemp)"
    producer_log="$(mktemp)"

    "$PRODUCER" "$producer_frames" "$TOPIC" 0 >"$producer_log" 2>&1 &
    ppid=$!
    sleep 0.5

    # A：长时间运行（expected 很大、超时很长），等它确实收到数据后再 SIGKILL
    "$CONSUMER" "$TOPIC" 9999 60 >"$a_log" 2>&1 &
    apid=$!

    if wait_for_grep "$a_log" "#20" 20; then
        echo "[test]   ok: consumer A was mid-stream before being killed"
    else
        echo "[test] WARN [$label]: A showed no frames before kill (timing)"
    fi
    kill -9 "$apid" 2>/dev/null
    wait "$apid" 2>/dev/null

    if kill -0 "$ppid" 2>/dev/null; then
        echo "[test]   ok: producer still alive after A was SIGKILLed"
    else
        echo "[test] FAIL [$label]: producer died when A was killed"
        FAILED=1
        wait "$ppid" 2>/dev/null
        rm -f "$a_log" "$b_log" "$producer_log"
        return
    fi

    sleep 0.5
    "$CONSUMER" "$TOPIC" "$b_frames" "$TIMEOUT_S" >"$b_log" 2>&1
    rc=$?
    echo "--- [$label] consumer B ---"
    grep -E "RESULT|PASS|FAIL" "$b_log"
    if [ "$rc" -ne 0 ] || ! grep -q "PASS" "$b_log"; then
        echo "[test] FAIL [$label]: consumer B exit=$rc (re-attach after kill failed)"
        FAILED=1
    fi

    wait "$ppid"
    rc=$?
    echo "--- [$label] producer ---"
    tail -2 "$producer_log"
    if [ "$rc" -ne 0 ]; then
        echo "[test] FAIL [$label]: producer exit=$rc after SIGKILL"
        FAILED=1
    else
        echo "[test]   ok: producer completed normally after SIGKILL"
    fi

    rm -f "$a_log" "$b_log" "$producer_log"
}

# 场景 1：小载荷（IMU proto，~40B/帧）
run_case "small-payload" "$FRAMES" "$TOPIC" 0 0

# 场景 2：大载荷（40960 个 double ≈ 320KB/帧，模拟 PointCloud2）
if [ "${SKIP_BIG:-0}" != "1" ]; then
    run_case "big-payload" 20 "$TOPIC" 40960 300000
fi

# 场景 3：多 topic 同时收发（Imu + Odometry）
run_multi_topic_case "multi-topic" "$FRAMES" "$TOPIC" "$TOPIC2"

# 场景 4/5：订阅端中途离线（优雅退出 + SIGKILL）
if [ "${SKIP_OFFLINE:-0}" != "1" ]; then
    run_offline_case "subscriber-offline" 400 30 100
    run_killed_case  "subscriber-killed"  400 100
fi

if [ "$FAILED" -eq 0 ]; then
    echo "[test] PASS: eCAL round-trip (small + big payload + multi-topic + subscriber-offline)"
    exit 0
fi

echo "[test] FAIL: eCAL round-trip"
exit 1
