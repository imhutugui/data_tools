#!/usr/bin/env bash
# datatools_cpp — CMake proto 自动生成逻辑测试（不需要 eCAL）。
#
# 验证 DATATOOLS_CPP_PROTO_AUTOGEN 的四种情形：
#   A. 预生成 proto 与本机 protobuf runtime 不兼容 → 自动用本机 protoc 生成
#   B. 预生成 proto 兼容                        → 直接使用，不重新生成
#   C. 预生成目录不存在                         → 自动生成
#   D. DATATOOLS_CPP_PROTO_AUTOGEN=OFF          → 不生成
#
# 用法:
#   ./tests/test_proto_autogen.sh
#
# 退出码:
#   0  通过
#   1  失败
#   77 跳过（缺 protobuf/protoc 或 libzmq）

set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
CPP_DIR="$(dirname "$SCRIPT_DIR")"
PREGEN_DIR="$CPP_DIR/../standalone_odometry/proto_gen/cpp/ros2_std/gen"
WORK_DIR="${DATATOOLS_CPP_AUTOGEN_TEST_DIR:-$CPP_DIR/build/autogen_test}"

command -v protoc >/dev/null 2>&1 || { echo "[test] SKIP: protoc not found"; exit 77; }
command -v cmake  >/dev/null 2>&1 || { echo "[test] SKIP: cmake not found"; exit 77; }
if ! find /usr /usr/local /opt -maxdepth 6 -name "libzmq.so*" 2>/dev/null | grep -q .; then
    echo "[test] SKIP: libzmq not found"
    exit 77
fi

FAILED=0
check() {  # check <label> <expected-substring> <logfile>
    if grep -qF -- "$2" "$3"; then
        echo "[test]   ok: $1"
    else
        echo "[test]   FAIL: $1 (expected \"$2\" in $3)"
        FAILED=1
    fi
}

rm -rf "$WORK_DIR"
mkdir -p "$WORK_DIR"

# 自建一个"与本机 protobuf 不兼容"的预生成目录：复制仓库预生成 proto 后，
# 将探测目标 Imu.pb.h 替换为必然编译失败的文件。
# （不再依赖仓库预生成 proto 恰好与本机 protobuf 不兼容——本机 protoc 与
#   仓库生成版本一致时，仓库文件是兼容的，用例 A/D 会失去意义。）
PREGEN_BAD="$WORK_DIR/pregen_bad"
if [ -d "$PREGEN_DIR" ]; then
    cp -r "$PREGEN_DIR" "$PREGEN_BAD"
else
    mkdir -p "$PREGEN_BAD"
fi
# 把所有 .pb.h 换成必然编译失败的桩：CMake 探测只取 glob 的第一个 .pb.h，
# 只改一个文件可能探测不到。
find "$PREGEN_BAD" -name "*.pb.h" -exec sh -c \
    'echo "#error \"datatools_cpp autogen test: deliberately incompatible pre-generated proto\"" > "$1"' _ {} \;

# --- A. 不兼容的预生成 proto → 自动生成 ---
echo "[test] case A: incompatible pre-generated proto"
cfg_log="$WORK_DIR/caseA.log"
cmake -S "$CPP_DIR" -B "$WORK_DIR/caseA" \
    -DCMAKE_BUILD_TYPE=Release \
    -DDATATOOLS_CPP_ENABLE_ZMQ=ON \
    -DDATATOOLS_CPP_PROTO_GEN_DIR="$PREGEN_BAD" >"$cfg_log" 2>&1
check "detects incompatibility" "pre-generated proto is incompatible" "$cfg_log"
check "schedules regeneration"  "will regenerate" "$cfg_log"
cmake --build "$WORK_DIR/caseA" -j"$(nproc)" --target datatools_cpp >"$WORK_DIR/caseA.build.log" 2>&1 || {
    echo "[test]   FAIL: build failed (see $WORK_DIR/caseA.build.log)"; FAILED=1; }
[ -f "$WORK_DIR/caseA/proto_gen/sensor_msgs/msg/Imu.pb.h" ] \
    && echo "[test]   ok: generated Imu.pb.h" \
    || { echo "[test]   FAIL: Imu.pb.h not generated"; FAILED=1; }
# 重新生成的头不应再是坏桩（注意：不能裸 grep #error，protobuf 3.x 生成的头
# 自带版本守卫 #error 文案）
grep -qF "deliberately incompatible" "$WORK_DIR/caseA/proto_gen/sensor_msgs/msg/Imu.pb.h" 2>/dev/null \
    && { echo "[test]   FAIL: regenerated Imu.pb.h is still the broken stub"; FAILED=1; } \
    || echo "[test]   ok: regenerated header is valid"

# --- B. 兼容的预生成 proto（用 case A 的产物）→ 直接使用 ---
echo "[test] case B: compatible pre-generated proto"
cfg_log="$WORK_DIR/caseB.log"
cmake -S "$CPP_DIR" -B "$WORK_DIR/caseB" \
    -DCMAKE_BUILD_TYPE=Release \
    -DDATATOOLS_CPP_ENABLE_ZMQ=ON \
    -DDATATOOLS_CPP_PROTO_GEN_DIR="$WORK_DIR/caseA/proto_gen" >"$cfg_log" 2>&1
check "uses pre-generated proto" "using pre-generated proto" "$cfg_log"
grep -qF "will regenerate" "$cfg_log" \
    && { echo "[test]   FAIL: should not regenerate compatible proto"; FAILED=1; } \
    || echo "[test]   ok: no regeneration scheduled"

# --- C. 预生成目录不存在 → 自动生成 ---
echo "[test] case C: missing pre-generated proto"
cfg_log="$WORK_DIR/caseC.log"
cmake -S "$CPP_DIR" -B "$WORK_DIR/caseC" \
    -DCMAKE_BUILD_TYPE=Release \
    -DDATATOOLS_CPP_ENABLE_ZMQ=ON \
    -DDATATOOLS_CPP_PROTO_GEN_DIR="$WORK_DIR/does_not_exist" >"$cfg_log" 2>&1
check "schedules regeneration" "will regenerate" "$cfg_log"

# --- D. 关闭自动生成 ---
echo "[test] case D: DATATOOLS_CPP_PROTO_AUTOGEN=OFF"
cfg_log="$WORK_DIR/caseD.log"
cmake -S "$CPP_DIR" -B "$WORK_DIR/caseD" \
    -DCMAKE_BUILD_TYPE=Release \
    -DDATATOOLS_CPP_ENABLE_ZMQ=ON \
    -DDATATOOLS_CPP_PROTO_GEN_DIR="$PREGEN_BAD" \
    -DDATATOOLS_CPP_PROTO_AUTOGEN=OFF >"$cfg_log" 2>&1
check "still reports incompatibility" "pre-generated proto is incompatible" "$cfg_log"
grep -qF "will regenerate" "$cfg_log" \
    && { echo "[test]   FAIL: regeneration must be disabled"; FAILED=1; } \
    || echo "[test]   ok: regeneration disabled"

if [ "$FAILED" -eq 0 ]; then
    echo "[test] PASS: proto autogen logic"
    exit 0
fi
echo "[test] FAIL: proto autogen logic"
exit 1
