#!/usr/bin/env bash
# datatools Python 测试套件 → CTest 入口。
#
# 运行 datatools/tests 下的 Python 测试套件：
#   test_e2e.py 的四个子命令（e2e/node/cross/ws）
#   test_converters.py / test_ros1_parser.py / test_source_ros1.py / test_rosbag1_source.py
# 任一失败即整体失败。缺 Python 依赖时以退出码 77 跳过（CTest 显示 Skipped）。
#
# 环境变量：
#   PYTHON        — Python 解释器（默认 python3）
#   PY_SUITES     — 要跑的套件（默认 "e2e node cross ws"）
set -u

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd "$HERE/../.." && pwd)"
PYTHON="${PYTHON:-python3}"
SUITES="${PY_SUITES:-e2e node cross ws}"

skip() {
    echo "SKIP [datatools_py]: $1"
    exit 77
}

# ---- 依赖探测（缺什么就跳过，不算失败）----
command -v "$PYTHON" >/dev/null 2>&1 || skip "no python3"
"$PYTHON" - "$PROJECT_ROOT" <<'EOF' || skip "missing python deps (zmq/pyyaml/mcap/mcap_ros2/websockets/protobuf)"
import sys

root = sys.argv[1]
sys.path.insert(0, root)

missing = []

# 硬依赖：四个套件都要用
for mod in ("zmq", "yaml", "mcap", "mcap_ros2", "google.protobuf"):
    try:
        __import__(mod)
    except Exception:
        missing.append(mod)

# ws 套件需要 websockets；缺了只影响 ws（e2e/node/cross 仍可跑）
try:
    import websockets  # noqa: F401
except Exception:
    # websockets 是可选依赖：缺省时从套件列表里去掉 ws，
    # 由 run_all 时的过滤逻辑处理 —— 这里仅在只剩 ws 时提示。
    pass

if missing:
    print("missing:", ", ".join(missing))
    sys.exit(1)
EOF

HAVE_WEBSOCKETS=1
"$PYTHON" -c "import websockets" 2>/dev/null || HAVE_WEBSOCKETS=0

# websockets 缺失时从套件列表剔除 ws
if [ "$HAVE_WEBSOCKETS" = "0" ]; then
    FILTERED=""
    for s in $SUITES; do
        [ "$s" = "ws" ] && { echo "SKIP ws (no websockets module)"; continue; }
        FILTERED="$FILTERED $s"
    done
    SUITES="${FILTERED# }"
    [ -z "$SUITES" ] && skip "no suites runnable (websockets missing)"
    echo "NOTE: websockets missing -> running only:$SUITES"
fi

# ---- 逐套件运行 ----
FAILED=""
for s in $SUITES; do
    echo ""
    echo "===== datatools py suite: $s ====="
    if ! "$PYTHON" "$HERE/test_e2e.py" "$s"; then
        FAILED="$FAILED $s"
    fi
done

echo ""
echo "===== datatools py suite: converters ====="
if ! "$PYTHON" "$HERE/test_converters.py"; then
    FAILED="$FAILED converters"
fi

echo ""
echo "===== datatools py suite: ros1_parser ====="
if ! "$PYTHON" "$HERE/test_ros1_parser.py"; then
    FAILED="$FAILED ros1_parser"
fi

echo ""
echo "===== datatools py suite: source_ros1 ====="
if ! "$PYTHON" "$HERE/test_source_ros1.py"; then
    FAILED="$FAILED source_ros1"
fi

echo ""
echo "===== datatools py suite: rosbag1 ====="
if ! "$PYTHON" "$HERE/test_rosbag1_source.py"; then
    FAILED="$FAILED rosbag1"
fi

echo ""
echo "===== datatools py suite: rosbag2 ====="
if ! "$PYTHON" "$HERE/test_rosbag2_source.py"; then
    FAILED="$FAILED rosbag2"
fi

echo ""
echo "===== datatools py suite: platform_compat ====="
if ! "$PYTHON" "$HERE/test_platform_compat.py"; then
    FAILED="$FAILED platform_compat"
fi

echo ""
echo "===== datatools py suite: lpp_log ====="
if ! "$PYTHON" "$HERE/test_lpp_log.py"; then
    FAILED="$FAILED lpp_log"
fi

if [ -n "$FAILED" ]; then
    echo ""
    echo "FAIL datatools_py: failed suites:$FAILED"
    exit 1
fi

echo ""
echo "PASS datatools_py ($SUITES)"
exit 0
