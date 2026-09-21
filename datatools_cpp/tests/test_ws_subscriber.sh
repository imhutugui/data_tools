#!/usr/bin/env bash
# datatools_cpp — WebSocket 订阅端（WsSubscriber）功能测试。
#
# 验证内容：
#   1. foxglove 单 topic：发布端 WsPublisher(Foxglove) → WsSubscriber
#   2. foxglove 多 topic（Imu + Odometry 交错）
#   3. foxglove 订阅过滤：发布端 advertise 2 个 topic，客户端只订阅 1 个
#   4. raw（Python WsBackend 兼容格式）单 / 多 topic
#   5. rawprefix（1B msg_type 前缀流）：测试程序内嵌服务端模拟
#      run_slam_test_v2.py 的简易 WS server（C++ 侧没有该协议的发布端）
#   6. wss://（TLS）：内嵌 TLS 服务端 + 自签名证书（需要 OpenSSL）
#   7. 断线自动重连：服务端断开后重连（rawprefix），以及 foxglove 模式下
#      发布端重启（重新 advertise → 客户端重新 subscribe）
#
# 用法:
#   ./tests/test_ws_subscriber.sh
#   FRAMES=50 ./tests/test_ws_subscriber.sh
#
# 退出码:
#   0  通过
#   1  失败
#   77 跳过（未找到 Boost.Beast 或构建失败）

set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CPP_DIR="$(dirname "$SCRIPT_DIR")"
BUILD_DIR="${DATATOOLS_CPP_WS_SUB_BUILD_DIR:-$CPP_DIR/build_ws_sub}"

FRAMES="${FRAMES:-100}"
TOPIC="${TOPIC:-/sensor_msgs/Imu}"
TOPIC2="${TOPIC2:-/nav_msgs/Odometry}"
TIMEOUT_S="${TIMEOUT_S:-20}"
PORT_BASE="${PORT_BASE:-18870}"

PUBLISHER="$BUILD_DIR/datatools_ws_publisher_example"
SUB_TEST="$BUILD_DIR/datatools_cpp_ws_subscriber_test"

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
    --target datatools_ws_publisher_example datatools_cpp_ws_subscriber_test || {
    echo "[test] ERROR: build failed"
    exit 1
}

FAILED=0

# run_case <label> <protocol> <frames> <adv_topics> <sub_topics> <expected> <port>
run_case() {
    local label="$1" protocol="$2" frames="$3" adv_topics="$4" sub_topics="$5"
    local expected="$6" port="$7"

    local pub_log sub_log ppid rc
    pub_log="$(mktemp)"
    sub_log="$(mktemp)"

    "$PUBLISHER" "$frames" "$adv_topics" "$protocol" "$port" >"$pub_log" 2>&1 &
    ppid=$!
    sleep 1
    "$SUB_TEST" "ws://127.0.0.1:$port" "$protocol" "$sub_topics" "$expected" \
        "$TIMEOUT_S" >"$sub_log" 2>&1
    rc=$?
    wait "$ppid"
    local pub_rc=$?

    echo "--- [$label] publisher ---"
    tail -1 "$pub_log"
    echo "--- [$label] subscriber ---"
    grep -E "RESULT|TOPIC|PASS|FAIL" "$sub_log"

    if [ "$rc" -ne 0 ] || ! grep -q "PASS" "$sub_log"; then
        echo "[test] FAIL [$label]: subscriber exit=$rc"
        FAILED=1
    fi
    if [ "$pub_rc" -ne 0 ]; then
        echo "[test] FAIL [$label]: publisher exit=$pub_rc"
        FAILED=1
    fi

    rm -f "$pub_log" "$sub_log"
}

# 场景 A/B：foxglove 单 / 多 topic
run_case "foxglove-single" foxglove "$FRAMES" "$TOPIC" "$TOPIC" "$FRAMES" "$PORT_BASE"
run_case "foxglove-multi" foxglove "$FRAMES" "$TOPIC,$TOPIC2" "$TOPIC,$TOPIC2" \
    "$(( FRAMES * 2 ))" "$(( PORT_BASE + 1 ))"

# 场景 C：foxglove 订阅过滤（发布端 advertise 2 个 topic，只订阅 Imu）
run_case "foxglove-filter" foxglove "$FRAMES" "$TOPIC,$TOPIC2" "$TOPIC" "$FRAMES" \
    "$(( PORT_BASE + 2 ))"

# 场景 D/E：raw 单 / 多 topic
run_case "raw-single" raw "$FRAMES" "$TOPIC" "$TOPIC" "$FRAMES" "$(( PORT_BASE + 3 ))"
run_case "raw-multi" raw "$FRAMES" "$TOPIC,$TOPIC2" "$TOPIC,$TOPIC2" \
    "$(( FRAMES * 2 ))" "$(( PORT_BASE + 4 ))"

# 场景 F：rawprefix（1B 前缀流）
run_prefix_case() {
    local frames="$1" port="$2"
    local srv_log cli_log spid rc
    srv_log="$(mktemp)"
    cli_log="$(mktemp)"

    "$SUB_TEST" --serve-prefix "$port" "$frames" >"$srv_log" 2>&1 &
    spid=$!

    # 等服务端进入监听（避免客户端先于 bind 连接失败）
    local deadline=$(( SECONDS + 10 ))
    while [ "$SECONDS" -lt "$deadline" ]; do
        if grep -q "listening" "$srv_log" 2>/dev/null; then
            break
        fi
        sleep 0.1
    done

    "$SUB_TEST" "ws://127.0.0.1:$port" rawprefix "$TOPIC" "$frames" \
        "$TIMEOUT_S" >"$cli_log" 2>&1
    rc=$?
    wait "$spid"

    echo "--- [rawprefix] server ---"
    tail -1 "$srv_log"
    echo "--- [rawprefix] subscriber ---"
    grep -E "RESULT|TOPIC|PASS|FAIL" "$cli_log"

    if [ "$rc" -ne 0 ] || ! grep -q "PASS" "$cli_log"; then
        echo "[test] FAIL [rawprefix]: subscriber exit=$rc"
        FAILED=1
    fi

    rm -f "$srv_log" "$cli_log"
}

run_prefix_case "$FRAMES" "$(( PORT_BASE + 5 ))"

# 场景 G：wss://（TLS）
run_tls_case() {
    local frames="$1" port="$2"
    local cert_dir srv_log cli_log spid rc
    cert_dir="$(mktemp -d)"
    if ! openssl req -x509 -newkey rsa:2048 -nodes \
            -keyout "$cert_dir/key.pem" -out "$cert_dir/cert.pem" \
            -days 2 -subj "/CN=localhost" >/dev/null 2>&1; then
        echo "[test] SKIP [tls]: 无法生成自签名证书（openssl CLI？）"
        rm -rf "$cert_dir"
        return
    fi
    srv_log="$(mktemp)"
    cli_log="$(mktemp)"

    "$SUB_TEST" --serve-tls-prefix "$port" "$frames" \
        "$cert_dir/cert.pem" "$cert_dir/key.pem" >"$srv_log" 2>&1 &
    spid=$!
    local deadline=$(( SECONDS + 10 ))
    while [ "$SECONDS" -lt "$deadline" ]; do
        if grep -q "listening" "$srv_log" 2>/dev/null; then
            break
        fi
        sleep 0.1
    done

    "$SUB_TEST" "wss://127.0.0.1:$port" rawprefix "$TOPIC" "$frames" \
        "$TIMEOUT_S" --tls-insecure >"$cli_log" 2>&1
    rc=$?
    wait "$spid"

    echo "--- [tls] server ---"
    tail -1 "$srv_log"
    echo "--- [tls] subscriber ---"
    grep -E "RESULT|TOPIC|PASS|FAIL" "$cli_log"

    if [ "$rc" -ne 0 ] || ! grep -q "PASS" "$cli_log"; then
        echo "[test] FAIL [tls]: subscriber exit=$rc"
        FAILED=1
    fi

    rm -rf "$cert_dir"
    rm -f "$srv_log" "$cli_log"
}

if [ "$("$SUB_TEST" --caps 2>/dev/null)" = "tls=1" ] && command -v openssl >/dev/null 2>&1; then
    run_tls_case "$FRAMES" "$(( PORT_BASE + 6 ))"
else
    echo "[test] SKIP [tls]: 该构建未启用 OpenSSL（wss:// 不可用）"
fi

# 场景 H：断线自动重连（rawprefix：服务端断开后重连）
run_reconnect_case() {
    local frames1="$1" frames2="$2" port="$3"
    local srv_log cli_log spid rc
    srv_log="$(mktemp)"
    cli_log="$(mktemp)"

    "$SUB_TEST" --serve-restart-prefix "$port" "$frames1" "$frames2" \
        >"$srv_log" 2>&1 &
    spid=$!
    local deadline=$(( SECONDS + 10 ))
    while [ "$SECONDS" -lt "$deadline" ]; do
        if grep -q "listening" "$srv_log" 2>/dev/null; then
            break
        fi
        sleep 0.1
    done

    "$SUB_TEST" "ws://127.0.0.1:$port" rawprefix "$TOPIC" \
        "$(( frames1 + frames2 ))" "$TIMEOUT_S" --reconnect >"$cli_log" 2>&1
    rc=$?
    wait "$spid"

    echo "--- [reconnect] server ---"
    tail -1 "$srv_log"
    echo "--- [reconnect] subscriber ---"
    grep -E "RESULT|TOPIC|PASS|FAIL" "$cli_log"

    if [ "$rc" -ne 0 ] || ! grep -q "PASS" "$cli_log"; then
        echo "[test] FAIL [reconnect]: subscriber exit=$rc"
        FAILED=1
    fi
    if ! grep -q "connects=2" "$cli_log"; then
        echo "[test] FAIL [reconnect]: 未发生重连（期望 connects=2）"
        FAILED=1
    fi

    rm -f "$srv_log" "$cli_log"
}

run_reconnect_case "$(( FRAMES / 2 ))" "$(( FRAMES / 3 ))" "$(( PORT_BASE + 7 ))"

# 场景 I：foxglove 模式下发布端重启（重连后重新 advertise → 重新 subscribe）
run_foxglove_reconnect_case() {
    local frames1="$1" frames2="$2" port="$3"
    local pub1_log pub2_log sub_log pid_a pid_s rc
    pub1_log="$(mktemp)"
    pub2_log="$(mktemp)"
    sub_log="$(mktemp)"

    "$PUBLISHER" "$frames1" "$TOPIC" foxglove "$port" >"$pub1_log" 2>&1 &
    pid_a=$!
    sleep 1
    "$SUB_TEST" "ws://127.0.0.1:$port" foxglove "$TOPIC" \
        "$(( frames1 + frames2 ))" "$TIMEOUT_S" --reconnect >"$sub_log" 2>&1 &
    pid_s=$!

    wait "$pid_a"          # 第一个发布端发完并退出 → 连接断开，客户端进入重连等待
    sleep 1
    # 同一个端口上重新启动发布端（会重新 advertise）
    "$PUBLISHER" "$frames2" "$TOPIC" foxglove "$port" >"$pub2_log" 2>&1

    # 客户端收满总额后会自行退出；此处只做兼底等待
    local deadline=$(( SECONDS + TIMEOUT_S ))
    while kill -0 "$pid_s" 2>/dev/null && [ "$SECONDS" -lt "$deadline" ]; do
        sleep 0.2
    done
    kill "$pid_s" 2>/dev/null
    wait "$pid_s" 2>/dev/null
    rc=$?

    echo "--- [foxglove-reconnect] publisher #1 ---"
    tail -1 "$pub1_log"
    echo "--- [foxglove-reconnect] publisher #2 ---"
    tail -1 "$pub2_log"
    echo "--- [foxglove-reconnect] subscriber ---"
    grep -E "RESULT|TOPIC|PASS|FAIL" "$sub_log"

    if ! grep -q "PASS" "$sub_log"; then
        echo "[test] FAIL [foxglove-reconnect]: subscriber exit=$rc"
        FAILED=1
    fi
    if ! grep -q "connects=2" "$sub_log"; then
        echo "[test] FAIL [foxglove-reconnect]: 未发生重连（期望 connects=2）"
        FAILED=1
    fi

    rm -f "$pub1_log" "$pub2_log" "$sub_log"
}

run_foxglove_reconnect_case "$(( FRAMES / 5 + 5 ))" "$(( FRAMES / 5 ))" \
    "$(( PORT_BASE + 8 ))"

if [ "$FAILED" -ne 0 ]; then
    echo "[test] FAIL: WsSubscriber tests failed"
    exit 1
fi
echo "[test] PASS: WsSubscriber (foxglove + filter + raw + rawprefix + tls + reconnect)"
exit 0
