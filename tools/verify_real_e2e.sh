#!/bin/bash
# 真实数据全链路 E2E：真实 rosbag2/db3 -> datatools serve (WS) -> C++ 消费端 + proto 字段值校验
#
# 闭环 NEXT_STEPS.md P1-2 / ARCHITECTURE.md P0-2：
#   「用真实数据启动 datatools serve，用 C++ consumer_example 订阅，
#     验证 protobuf 消息字段值正确性（不只是消息数）」
#
# 在 WSL / Linux 下运行（需要 datatools_cpp 已构建出 datatools_ws_consumer_example）：
#   bash tools/verify_real_e2e.sh
#   bash tools/verify_real_e2e.sh /mnt/e/dataset/RESPLE_dataset/HelmDyn02/HelmDyn02.db3
#   bash tools/verify_real_e2e.sh <db3> <port> <topics> <max_msgs>
#
# 退出码: 0 = PASS（两个 topic 都收到且字段校验全过）；非 0 = FAIL

set -u

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PYTHON="${PYTHON:-python3}"
DATASET="${1:-/mnt/e/dataset/RESPLE_dataset/HelmDyn01/HelmDyn01.db3}"
PORT="${2:-8765}"
TOPICS="${3:-/livox/imu,/livox/lidar}"
MAX_MSGS="${4:-300}"
BIN="$REPO/datatools_cpp/build/linux/x86_64/release/datatools_ws_consumer_example"
LOGDIR="$REPO/.e2e_real"

mkdir -p "$LOGDIR"
export PATH="$HOME/.local/bin:/usr/bin:/bin:$PATH"
export PYTHONPATH="$REPO"
export PYTHONUNBUFFERED=1

echo "=== 真实数据全链路 E2E (db3 -> serve -> C++ consumer + validate) ==="
echo "dataset : $DATASET"
echo "topics  : $TOPICS"

if [ ! -f "$DATASET" ]; then
    echo "FAIL: 数据集不存在: $DATASET"
    exit 1
fi
if [ ! -x "$BIN" ]; then
    echo "FAIL: C++ 消费端未构建: $BIN"
    echo "      先构建: cd datatools_cpp && xmake f -y --ws=y --examples=y --ecal=y --tests=y && xmake build"
    exit 1
fi

echo
echo "=== [0] 探测 WS 后端模式 ==="
# ws_backend.py:70-77 —— 装了 foxglove_websocket 走 foxglove，否则回落 raw
if "$PYTHON" -c "import foxglove_websocket" 2>/dev/null; then
    PROTO=foxglove
    echo "foxglove_websocket 已安装 -> protocol=foxglove"
else
    PROTO=raw
    echo "foxglove_websocket 未安装 -> 后端回落 raw -> protocol=raw"
fi

echo
echo "=== [1] 源数据 ==="
"$PYTHON" -m datatools list "$DATASET" 2>&1 | head -12

echo
echo "=== [2] 先启动 C++ 消费端（处于连接等待态）==="
# 时序关键：serve 发完即退出，必须先让消费端等待，再启动 serve，
# 否则消费端连上时服务器已关（首次跑就是栽在这里）。
"$BIN" "ws://127.0.0.1:$PORT" "$TOPICS" "$PROTO" "$MAX_MSGS" 60 1 \
    > "$LOGDIR/consumer.log" 2>&1 &
CONSUMER_PID=$!
echo "consumer pid=$CONSUMER_PID"
sleep 3

echo
echo "=== [3] 启动 datatools serve (backend=ws) ==="
"$PYTHON" -m datatools serve "$DATASET" \
    --backend ws \
    --topics "$TOPICS" \
    --ws-port "$PORT" \
    --speed 2.0 \
    --max-frames 3000 \
    --monitor > "$LOGDIR/serve.log" 2>&1 &
SERVE_PID=$!

echo
echo "=== [4] 等待消费端结束 ==="
wait $CONSUMER_PID
CONSUMER_RC=$?
echo "CONSUMER_RC=$CONSUMER_RC"
echo "--- consumer.log ---"
cat "$LOGDIR/consumer.log"

kill $SERVE_PID 2>/dev/null
wait $SERVE_PID 2>/dev/null

echo
echo "=== [5] serve 关键日志 ==="
grep -E "WS backend started|Run complete|listening|channels|ERROR" "$LOGDIR/serve.log" | head -10

echo
echo "=== RESULT ==="
if [ "$CONSUMER_RC" -eq 0 ]; then
    echo "E2E_RESULT=PASS (真实数据 -> C++ 消费端，字段值校验全过)"
else
    echo "E2E_RESULT=FAIL (consumer rc=$CONSUMER_RC)"
fi
exit "$CONSUMER_RC"
