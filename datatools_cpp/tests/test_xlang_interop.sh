#!/usr/bin/env bash
# datatools_cpp — 跨语言互验（C++ ↔ Python datatools）。
#
# 六个场景（每对后端 × 发布/订阅两个方向）：
#   1. C++ WsPublisher(raw)       → Python WsSubBackend      (WS raw)
#   2. Python WsBackend(raw)      → C++ WsSubscriber(Raw)    (WS raw)
#   3. C++ WsPublisher(foxglove)  → Python websockets 客户端  (WS foxglove + FDS schema)
#   4. Python foxglove 服务端      → C++ WsSubscriber(Foxglove)(WS foxglove)
#   5. C++ eCAL producer          → Python EcalSubBackend    (eCAL)
#   6. Python EcalBackend         → C++ eCAL consumer        (eCAL)
#
# 用法:
#   ./tests/test_xlang_interop.sh                 # 全部场景
#   SCENARIOS="1,3" ./tests/test_xlang_interop.sh # 只跑指定场景
#   FRAMES=100 ./tests/test_xlang_interop.sh
#
# 依赖（缺失时退出 77，CTest 显示 Skipped）:
#   python3 + websockets + protobuf + ecal Python（场景 5/6）
#   C++ 构建产物（本脚本自行配置构建，与其它测试脚本约定一致）
#
# 退出码: 0 通过 / 1 失败 / 77 跳过

set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CPP_DIR="$(dirname "$SCRIPT_DIR")"
REPO_ROOT="$(dirname "$CPP_DIR")"
BUILD_DIR="${DATATOOLS_CPP_BUILD_DIR:-$CPP_DIR/build}"
FRAMES="${FRAMES:-100}"
SCENARIOS="${SCENARIOS:-1,2,3,4,5,6}"
PORT_BASE="${PORT_BASE:-18830}"

echo "[test] repo_root=$REPO_ROOT build_dir=$BUILD_DIR frames=$FRAMES scenarios=$SCENARIOS"

# --- 1. Python 依赖检查 ---
PYOK=1
python3 -c "import websockets" 2>/dev/null || { echo "[test] SKIP: python websockets not installed"; PYOK=0; }
python3 -c "import google.protobuf" 2>/dev/null || { echo "[test] SKIP: python protobuf not installed"; PYOK=0; }
[ "$PYOK" = "1" ] || exit 77

# eCAL Python（仅场景 5/6 需要）
ECAL_PY=1
python3 -c "import ecal.core.core" 2>/dev/null || ECAL_PY=0

# eCAL C++（仅场景 5/6 需要；缺失时构建改为 ZMQ+WS，只跑 WS 场景）
ECAL_CXX=1
if ! find /usr /usr/local /opt -maxdepth 6 -name "eCALConfig.cmake" 2>/dev/null | grep -q .; then
    ECAL_CXX=0
fi
if [ "$ECAL_CXX" = "1" ] && [ "$ECAL_PY" = "1" ]; then
    ECAL_FLAG=ON
else
    ECAL_FLAG=OFF
    echo "[test] note: eCAL python/c++ unavailable — scenarios 5/6 will be skipped"
fi

# --- 2. C++ 构建（全部示例目标）---
cmake -S "$CPP_DIR" -B "$BUILD_DIR" -DCMAKE_BUILD_TYPE=Release \
    -DDATATOOLS_CPP_ENABLE_ECAL=$ECAL_FLAG -DDATATOOLS_CPP_ENABLE_WS=ON >/dev/null || {
    echo "[test] ERROR: cmake configure failed"; exit 1; }
cmake --build "$BUILD_DIR" -j"$(nproc)" \
    --target datatools_ws_publisher_example datatools_ws_consumer_example \
             datatools_ecal_producer_example datatools_ecal_consumer_example \
    >/dev/null || { echo "[test] ERROR: build failed"; exit 1; }

WS_PUB="$BUILD_DIR/datatools_ws_publisher_example"
WS_SUB="$BUILD_DIR/datatools_ws_consumer_example"
ECAL_PUB="$BUILD_DIR/datatools_ecal_producer_example"
ECAL_SUB="$BUILD_DIR/datatools_ecal_consumer_example"

# --- 3. 用本机 protoc 生成 Python pb2（proto/python_ros2 是新 protoc 生成的，与系统 protobuf 不兼容）---
PYPROTO="${PYPROTO_DIR:-/tmp/datatools_xlang_pyproto}"
if [ ! -f "$PYPROTO/sensor_msgs/msg/Imu_pb2.py" ]; then
    mkdir -p "$PYPROTO"
    protoc --python_out "$PYPROTO" \
        -I "$REPO_ROOT/proto/interfaces/proto_from_ros2" \
        $(find "$REPO_ROOT/proto/interfaces/proto_from_ros2" -name "*.proto") >/dev/null || {
        echo "[test] ERROR: protoc --python_out failed"; exit 1; }
    # 补 __init__.py：否则同名包会落到系统/ROS 的 sensor_msgs 等包上
    find "$PYPROTO" -type d -exec touch {}/__init__.py \;
    echo "[test] generated python pb2 → $PYPROTO"
fi

FAILED=0
run_scenario() {
    local id="$1" script="$2"; shift 2
    echo ""
    echo "===== 场景 $id: $script ====="
    if python3 "$SCRIPT_DIR/interop/$script" "$@"; then
        echo "[test] scenario $id PASS"
    else
        echo "[test] scenario $id FAIL"
        FAILED=1
    fi
}

want() { case ",$SCENARIOS," in *",$1,"*) return 0;; *) return 1;; esac; }

# 场景 1: C++ WsPublisher(raw) → Python WsSubBackend
if want 1; then
    PORT=$((PORT_BASE + 1))
    "$WS_PUB" "$FRAMES" "/sensor_msgs/Imu" raw "$PORT" >/tmp/xlang_p1.log 2>&1 &
    PUB_PID=$!
    sleep 1
    run_scenario 1 cxx_ws_publisher_to_py.py "$PORT" "$FRAMES" "$WS_PUB" "$PYPROTO"
    kill "$PUB_PID" 2>/dev/null; wait "$PUB_PID" 2>/dev/null
fi

# 场景 2: Python WsBackend(raw) → C++ WsSubscriber
if want 2; then
    run_scenario 2 py_ws_backend_to_cxx.py $((PORT_BASE + 2)) "$FRAMES" "$WS_SUB" "$PYPROTO"
fi

# 场景 3: C++ WsPublisher(foxglove) → Python websockets 客户端
if want 3; then
    PORT=$((PORT_BASE + 3))
    "$WS_PUB" "$FRAMES" "/sensor_msgs/Imu" foxglove "$PORT" >/tmp/xlang_p3.log 2>&1 &
    PUB_PID=$!
    sleep 1
    run_scenario 3 cxx_ws_foxglove_to_py.py "$PORT" "$FRAMES" "$WS_PUB" "$PYPROTO"
    kill "$PUB_PID" 2>/dev/null; wait "$PUB_PID" 2>/dev/null
fi

# 场景 4: Python foxglove 服务端 → C++ WsSubscriber
if want 4; then
    run_scenario 4 py_foxglove_server_to_cxx.py $((PORT_BASE + 4)) "$FRAMES" "$WS_SUB" "$PYPROTO"
fi

# 场景 5/6: eCAL（需要 eCAL Python + C++ eCAL 支持）
if [ "$ECAL_FLAG" != "ON" ]; then
    echo ""
    echo "[test] SKIP: scenarios 5/6 (eCAL python/c++ not available)"
else
    if want 5; then
        run_scenario 5 cxx_ecal_producer_to_py.py "$FRAMES" "$ECAL_PUB" "$PYPROTO"
    fi
    if want 6; then
        run_scenario 6 py_ecal_backend_to_cxx.py "$FRAMES" "$ECAL_SUB" "$PYPROTO"
    fi
fi

echo ""
if [ "$FAILED" -eq 0 ]; then
    echo "[test] PASS: cross-language interop (WS raw/foxglove × pub/sub + eCAL × pub/sub)"
    exit 0
fi
echo "[test] FAIL: cross-language interop"
exit 1
