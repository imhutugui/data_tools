#!/usr/bin/env bash
# ============================================================================
# data_tools — Linux / WSL 侧构建与测试全量验证
#
# 本仓库的三份 xmake.lua 与 Python 侧测试此前**只在 Windows/MSVC 上验证过**，
# 而项目定位是 Ubuntu/macOS 优先。这个脚本把 Linux 侧的验证流程固化下来，
# 拿到 Linux 机器（或解除 wsl.exe 黑名单后的 WSL）后一条命令跑完：
#
#   bash tools/verify_linux.sh                 # 常规验证
#   bash tools/verify_linux.sh --with-zstd     # 额外验证 --zstd=y（需联网）
#   bash tools/verify_linux.sh --skip-odometry # 跳过最重的 standalone_odometry
#
#   # 阶段 6 默认用 RESPLE HelmDyn01.db3，可用环境变量换数据集：
#   DATATOOLS_REAL_DATASET=/mnt/e/dataset/xxx/x.mcap bash tools/verify_linux.sh
#
# 各阶段独立记录结果，最后汇总；单个阶段失败不中断其余阶段。
# 退出码：0=全绿，1=有失败项。缺依赖的阶段记 SKIP（不算失败）。
#
# ⚠️ 前提：xmake 需要联网拉包（PCL / Ceres / TBB / Boost 等）。
#    standalone_odometry 依赖极重，首次配置可能是 30 分钟量级的源码编译。
# ============================================================================
set -u

WITH_ZSTD=0
SKIP_ODOMETRY=0
for arg in "$@"; do
    case "$arg" in
        --with-zstd)     WITH_ZSTD=1 ;;
        --skip-odometry) SKIP_ODOMETRY=1 ;;
        -h|--help)       sed -n '3,20p' "$0"; exit 0 ;;
        *) echo "unknown arg: $arg"; exit 2 ;;
    esac
done

PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PYTHON="${PYTHON:-python3}"

FAILED=""
SKIPPED=""
note_fail()   { echo "  → FAIL: $1"; FAILED="$FAILED$1;"; }
note_skip()   { echo "  → SKIP: $1"; SKIPPED="$SKIPPED$1;"; }

hr() { echo ""; echo "==================== $* ===================="; }

# ---------------------------------------------------------------- 阶段 0: 环境
hr "stage 0: environment"
echo "project root : $PROJECT_ROOT"
echo "kernel       : $(uname -srm)"
if command -v xmake >/dev/null 2>&1; then
    echo "xmake        : $(xmake --version 2>/dev/null | head -1)"
else
    echo "xmake        : NOT FOUND"
    echo "  安装: curl -fsSL https://xmake.io/shget.text | bash   (或见 https://xmake.io)"
    echo "  没有 xmake 无法继续，退出。"
    exit 1
fi
echo "cc           : $(command -v gcc || command -v clang || echo NOT-FOUND)"
echo "python       : $(command -v "$PYTHON" || echo NOT-FOUND)"

# ⚠️ WSL 的 /mnt/<drive> 是 9p 挂载，不是 Linux 原生文件系统：
#    现场编译 PCL / Ceres / TBB 会明显变慢，而且能直接看到 Windows 侧残留的
#    build/ 产物，两个平台的问题容易混在一起排查。不是硬错误，但强烈建议换盘。
case "$PROJECT_ROOT" in
    /mnt/*)
        echo ""
        echo "⚠️  项目位于 $PROJECT_ROOT —— 这是 WSL 的 9p 挂载（Windows 盘）。"
        echo "    xmake 现场编译 PCL/Ceres/TBB 会明显变慢，且会看到 Windows 侧的"
        echo "    build/ 残留产物。建议先复制到 WSL 原生盘再验证："
        echo "      cp -r \"$PROJECT_ROOT\" ~/data_tools"
        echo "      cd ~/data_tools && bash tools/verify_linux.sh"
        echo "    （复制前可先删掉 build/ 与 .xmake_tests/ 省时间与空间）"
        echo ""
        ;;
esac

# ------------------------------------------------------- 阶段 1: Python datatools
hr "stage 1: datatools (Python)"
# 固定到项目根：run_ctest.sh 内部用绝对路径找测试文件，但 test_e2e.py 等脚本
# 对 cwd 的依赖记录并不完整（历史上出现过从非根目录跑时随机失败）。
cd "$PROJECT_ROOT" || exit 1
if ! command -v "$PYTHON" >/dev/null 2>&1; then
    note_skip "python-suites (no $PYTHON)"
else
    MISSING=$("$PYTHON" - <<'EOF'
import sys
mods = ("zmq", "yaml", "mcap", "mcap_ros2", "google.protobuf", "websockets")
miss = []
for m in mods:
    try:
        __import__(m)
    except Exception:
        miss.append(m)
print(" ".join(miss))
EOF
)
    if [ -n "$MISSING" ]; then
        echo "  缺 Python 依赖: $MISSING"
        echo "  安装: $PYTHON -m pip install pyzmq pyyaml mcap mcap-ros2-support protobuf websockets"
        note_skip "python-suites (missing: $MISSING)"
    elif ! "$PYTHON" -c "import sys; sys.path.insert(0,'$PROJECT_ROOT'); import datatools" 2>/dev/null; then
        echo "  datatools 包导入失败（需要在仓库根目录运行，或 PYTHONPATH 未包含项目根）"
        note_skip "python-suites (import failed)"
    else
        # ⚠️ run_ctest.sh 缺依赖时以退出码 77 表示 SKIP（CTest 约定），
        #    不能把它和真实失败一样记成 FAIL —— 否则 Linux 上会报出假的
        #    "python-suites FAIL"，让人误判成移植问题。
        PYTHON="$PYTHON" bash "$PROJECT_ROOT/datatools/tests/run_ctest.sh"
        rc=$?
        if [ "$rc" = "0" ]; then
            echo "  → PASS: python-suites"
        elif [ "$rc" = "77" ]; then
            note_skip "python-suites (run_ctest.sh 返回 77 = 缺依赖跳过)"
        else
            note_fail "python-suites (exit=$rc)"
        fi
    fi
fi

# ---------------------------------------------------- 阶段 2: datatools_cpp (C++)
hr "stage 2: datatools_cpp (C++ build + suites)"
cd "$PROJECT_ROOT/datatools_cpp" || exit 1

CFG=(xmake f -m release --zmq=y --ws=y --source=y --tests=y --examples=y -y)
echo "  configure: ${CFG[*]}"
if ! "${CFG[@]}" >/tmp/dt_cfg.log 2>&1; then
    echo "  ---- xmake f 输出（尾部）----"; tail -25 /tmp/dt_cfg.log
    note_fail "datatools_cpp-configure"
else
    if xmake build -y >/tmp/dt_build.log 2>&1; then
        echo "  → PASS: datatools_cpp-build"
        # vcpkg 污染回潮检查：本项目依赖策略是纯 xrepo，不得出现 vcpkg
        if xmake show -t datatools_cpp 2>/dev/null | grep -iq vcpkg; then
            note_fail "no-vcpkg-policy (vcpkg leaked into datatools_cpp)"
        else
            echo "  → PASS: no-vcpkg-policy"
        fi
        if "$PYTHON" tests/run_tests.py; then
            echo "  → PASS: datatools_cpp-suites"
        else
            note_fail "datatools_cpp-suites"
        fi
    else
        echo "  ---- xmake build 输出（尾部）----"; tail -30 /tmp/dt_build.log
        note_fail "datatools_cpp-build"
    fi
fi

# ------------------------------------------- 阶段 3(可选): --zstd=y 分支验证
hr "stage 3: datatools_cpp --zstd=y (optional)"
if [ "$WITH_ZSTD" = "0" ]; then
    note_skip "zstd-branch (加 --with-zstd 开启)"
else
    # 独立输出目录，避免污染阶段 2 的配置
    echo "  ⚠️ 需要联网从 xrepo 拉 zstd；无网会卡在下载，属预期行为。"
    if xmake f -m release --zmq=y --ws=y --source=y --zstd=y -o .xmake_zstd -y \
        >/tmp/dt_zstd_cfg.log 2>&1; then
        if xmake build -y >/tmp/dt_zstd_build.log 2>&1; then
            echo "  → PASS: zstd-branch (build)"
            echo "  ⚠️ 仍需实跑一次 zstd 压缩的 mcap 才算完全验证（见 src/source/zstd_util.hpp）"
        else
            echo "  ---- zstd build 输出（尾部）----"; tail -30 /tmp/dt_zstd_build.log
            note_fail "zstd-branch (build)"
        fi
    else
        echo "  ---- zstd configure 输出（尾部）----"; tail -20 /tmp/dt_zstd_cfg.log
        note_fail "zstd-branch (configure)"
    fi
fi

# ------------------------------------------------------------------ 阶段 4: tf2_zmq
hr "stage 4: tf2_zmq"
cd "$PROJECT_ROOT/tf2_zmq" || exit 1
if xmake f -m release -y >/tmp/tf2_cfg.log 2>&1 && xmake build -y >/tmp/tf2_build.log 2>&1; then
    echo "  → PASS: tf2_zmq-build"
else
    echo "  ---- tf2_zmq 输出（尾部）----"; tail -25 /tmp/tf2_build.log 2>/dev/null || tail -25 /tmp/tf2_cfg.log
    note_fail "tf2_zmq-build"
fi

# ------------------------------------------------------- 阶段 5: standalone_odometry
hr "stage 5: standalone_odometry"
if [ "$SKIP_ODOMETRY" = "0" ]; then
    echo "  ⚠️ 依赖极重（PCL / Ceres / TBB），首次配置可能是 30 分钟量级。"
    cd "$PROJECT_ROOT/standalone_odometry" || exit 1
    if xmake f -y >/tmp/so_cfg.log 2>&1 && xmake build -y >/tmp/so_build.log 2>&1; then
        echo "  → PASS: standalone_odometry-build"
        if xmake show -t standalone_odometry 2>/dev/null | grep -iq vcpkg; then
            note_fail "no-vcpkg-policy (vcpkg leaked into standalone_odometry)"
        else
            echo "  → PASS: no-vcpkg-policy"
        fi
    else
        echo "  ---- standalone_odometry 输出（尾部）----"; tail -30 /tmp/so_build.log 2>/dev/null || tail -30 /tmp/so_cfg.log
        note_fail "standalone_odometry-build"
    fi
else
    note_skip "standalone_odometry (--skip-odometry)"
fi

# --------------------------------------- 阶段 6: 真实数据全链路 E2E（P1-2 / P0-2）
hr "stage 6: real-data E2E (真实数据 -> serve -> C++ 消费端 + proto 字段校验)"
cd "$PROJECT_ROOT" || exit 1
# 数据集可用 DATATOOLS_REAL_DATASET 覆盖；默认用 RESPLE HelmDyn01.db3
REAL_DATASET="${DATATOOLS_REAL_DATASET:-/mnt/e/dataset/RESPLE_dataset/HelmDyn01/HelmDyn01.db3}"
# 消费端由阶段 2 产出（需 --ws=y --examples=y，见 stage 2 的 CFG）
REAL_BIN="$PROJECT_ROOT/datatools_cpp/build/linux/x86_64/release/datatools_ws_consumer_example"
if [ ! -f "$REAL_DATASET" ]; then
    note_skip "real-e2e (数据集不存在: $REAL_DATASET；用 DATATOOLS_REAL_DATASET 指定)"
elif [ ! -x "$REAL_BIN" ]; then
    note_skip "real-e2e (C++ 消费端缺失: $REAL_BIN；阶段 2 需带 --ws=y --examples=y)"
else
    echo "  dataset : $REAL_DATASET"
    PYTHON="$PYTHON" bash "$PROJECT_ROOT/tools/verify_real_e2e.sh" "$REAL_DATASET"
    rc=$?
    if [ "$rc" = "0" ]; then
        echo "  → PASS: real-e2e (真实数据 -> C++ 消费端，字段校验全过)"
    else
        echo "  ---- 详细日志见 .e2e_real/consumer.log 与 .e2e_real/serve.log ----"
        note_fail "real-e2e (exit=$rc)"
    fi
fi

# ------------------------------------------------------------------------ 汇总
hr "SUMMARY"
echo "FAILED  : ${FAILED:-(none)}"
echo "SKIPPED : ${SKIPPED:-(none)}"
if [ -n "$FAILED" ]; then
    echo ""
    echo "RESULT: FAIL"
    exit 1
fi
echo ""
echo "RESULT: PASS"
exit 0
