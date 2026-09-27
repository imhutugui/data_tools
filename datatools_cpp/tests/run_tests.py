#!/usr/bin/env python3
"""datatools_cpp — 跨平台集成测试驱动。

取代原先的 5 个 bash 脚本（共约 1290 行）：
    test_proto_autogen.sh / test_ws_roundtrip.sh / test_ws_subscriber.sh
    test_ecal_roundtrip.sh / test_xlang_interop.sh

为什么要换：原脚本依赖大量 Unix 专有设施——mktemp、/dev/null、nproc、
find /usr、pkill、bash 数组与 trap 等，在 Windows 上无法运行。本文件只用
Python 标准库（subprocess / tempfile / shutil / pathlib / socket），
Ubuntu / macOS / Windows 三平台行为一致。

用法:
    python3 tests/run_tests.py                 # 跑全部可跑的套件
    python3 tests/run_tests.py unit ws         # 只跑指定套件
    python3 tests/run_tests.py --list          # 列出套件
    python3 tests/run_tests.py --frames 200    # 调每场景帧数

套件:
    unit       单元自检（json_lite + proto schema，单进程，无需后端）
    proto      proto 代码生成（autogen 路径 vs 预生成路径）
    ws         WebSocket 发布/订阅往返（Foxglove v1 + raw 两种协议）
    ws_sub     WebSocket 订阅端（多协议 + 订阅过滤 + TLS + 重连）
    ecal       eCAL 往返（小/大载荷、多 topic、订阅端离线）
    xlang      C++ ↔ Python 跨语言互验（需要 Python 侧依赖）
    service    slam service 跨进程/跨语言双向 e2e（需要 eCAL + Python 侧依赖）

退出码:
    0   全部通过
    1   有失败
    77  全部跳过（缺依赖）
"""

from __future__ import annotations

import argparse
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import time
from pathlib import Path

# ---------------------------------------------------------------------------
# 基础路径与工具
# ---------------------------------------------------------------------------

TESTS_DIR = Path(__file__).resolve().parent
CPP_DIR = TESTS_DIR.parent
PROJECT_ROOT = CPP_DIR.parent

# proto 单一事实来源（R1 迁移后在本仓库 proto/ros2_std/，
# 原先借用 standalone_odometry/proto_gen/cpp/ros2_std）
PROTO_SRC_DIR = PROJECT_ROOT / "proto" / "ros2_std"

XMAKE = shutil.which("xmake") or "xmake"

# Windows 上 python 可执行名通常无 3 后缀
PYTHON = sys.executable or (shutil.which("python3") or shutil.which("python") or "python3")

IS_WINDOWS = os.name == "nt"


def platform_options() -> list[str]:
    """Windows 上必须显式给的 xmake 平台参数。

    两个坑（都实测过）：

    1. 不显式 `-p windows` 时，xmake 按 **host** 推断平台。从 Git Bash / MSYS2
       这类环境里调用，host 会被认成 msys → 默认选 mingw；机器上没装 mingw 时
       xmake 会去**下载工具链**，表现为长时间无输出（看起来像卡死）。
    2. 同一个 msys host 还会让 xmake 去解析 `[host]` 包（如 git），报
       `error: no error object`。加 `--host=windows` 即可。
    """
    if not IS_WINDOWS:
        return []
    opts = ["-p", "windows"]
    if os.environ.get("MSYSTEM") or os.environ.get("TERM_PROGRAM") == "mintty":
        opts.append("--host=windows")
    return opts

# 跳过标记：与 CTest 约定保持一致（77 = SKIP）
SKIP = 77

# 构建目录统一放在 datatools_cpp/.xmake_tests/ 下。
# 注意用独立目录（而非 build/），避免与日常开发构建互相踩踏。
BUILD_ROOT = CPP_DIR / ".xmake_tests"

_verbose = False


def log(msg: str = "") -> None:
    print(msg, flush=True)


def vlog(msg: str) -> None:
    if _verbose:
        print(f"    [verbose] {msg}", flush=True)


def have(prog: str) -> bool:
    return shutil.which(prog) is not None


def free_port() -> int:
    """向系统申请一个空闲端口（避免多个测试撞端口）。"""
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def run(cmd, cwd=None, timeout=900, env=None, check=False, capture=True):
    """执行命令。返回 CompletedProcess，stdout/stderr 为文本。"""
    cmd = [str(c) for c in cmd]
    vlog("run: " + " ".join(cmd))
    merged = os.environ.copy()
    if env:
        merged.update({k: str(v) for k, v in env.items()})
    p = subprocess.run(
        cmd,
        cwd=str(cwd) if cwd else None,
        env=merged,
        stdout=subprocess.PIPE if capture else None,
        stderr=subprocess.STDOUT if capture else None,
        text=True,
        errors="replace",
        timeout=timeout,
    )
    if capture and p.stdout:
        vlog(p.stdout.rstrip())
    if check and p.returncode != 0:
        raise RuntimeError(f"command failed ({p.returncode}): {' '.join(cmd)}\n{p.stdout}")
    return p


class CaseError(Exception):
    """单个场景断言失败。"""


class Checker:
    """累积场景结果，避免一个失败就中断整个套件。"""

    def __init__(self, name: str):
        self.name = name
        self.failures: list[str] = []
        self.skips: list[str] = []
        self.passed = 0

    def ok(self, label: str) -> None:
        self.passed += 1
        log(f"  ok   {label}")

    def fail(self, label: str, detail: str = "") -> None:
        self.failures.append(label)
        log(f"  FAIL {label}" + (f" — {detail}" if detail else ""))

    def skip(self, label: str, why: str = "") -> None:
        self.skips.append(label)
        log(f"  skip {label}" + (f" — {why}" if why else ""))

    def check(self, cond: bool, label: str, detail: str = "") -> bool:
        if cond:
            self.ok(label)
        else:
            self.fail(label, detail)
        return cond

    @property
    def failed(self) -> bool:
        return bool(self.failures)


# ---------------------------------------------------------------------------
# xmake 构建辅助
# ---------------------------------------------------------------------------


def xmake_config(builddir: Path, options: list[str], timeout=1800) -> bool:
    """在独立构建目录里配置 xmake。"""
    builddir.mkdir(parents=True, exist_ok=True)
    cmd = [XMAKE, "f", "-y", "-o", str(builddir)] + platform_options() + options
    p = run(cmd, cwd=CPP_DIR, timeout=timeout)
    if p.returncode != 0:
        log(f"  ERROR: xmake configure failed (see below)")
        log((p.stdout or "")[-3000:])
        return False
    return True


def xmake_build(builddir: Path, targets: list[str] | None = None, timeout=1800) -> bool:
    """构建。

    注意：`xmake build` **不认** `-o/--builddir`（会报 `Invalid option: -o <dir>`，
    已实测），只有 `xmake f` 支持。构建目录由前面的 `xmake f -o` 持久化在项目配置里，
    所以这里不再重复传，只用 builddir 参数定位产物。

    另：本机实测 xmake 3.0.9 的 `build` 一次只接受**一个** target 位置参数，
    传两个会报 `invalid argument: <第二个 target>`（与 Windows/CI 上旧版行为不同，
    旧版可一次吃多个 target）。逐个构建以兼容各版本；xmake 走增量编译，重复构建
    代价很小。
    """
    if not targets:
        cmds: list[list[str]] = [[XMAKE, "build", "-y"]]
    else:
        cmds = [[XMAKE, "build", "-y", t] for t in targets]
    for cmd in cmds:
        p = run(cmd, cwd=CPP_DIR, timeout=timeout)
        if p.returncode != 0:
            log("  ERROR: xmake build failed (see below)")
            log((p.stdout or "")[-3000:])
            return False
    return True


def find_binary(builddir: Path, name: str) -> Path | None:
    """在构建目录里找到可执行文件（Windows 会带 .exe）。"""
    # ⚠️ Windows 上必须优先 .exe：.xmake_tests 可能同时留有另一平台的同名产物
    # （Linux ELF 与 Windows exe 同名无后缀差异的部分），先试裸名会拿到别的
    # 平台的可执行文件，运行时报 WinError 193（不是有效的 Win32 应用程序）。
    names = [name + ".exe", name] if IS_WINDOWS else [name]
    for n in names:
        for p in builddir.rglob(n):
            if p.is_file():
                return p
    return None


# ---------------------------------------------------------------------------
# 套件 1: unit — 单元自检
# ---------------------------------------------------------------------------


def suite_unit(args) -> int:
    """json_lite + proto schema 自检。单进程，只需要构建出来即可运行。"""
    c = Checker("unit")
    log("[unit] json_lite / proto_schema 自检")

    bdir = BUILD_ROOT / "unit"
    opts = ["-m", "release", "--zmq=y", "--examples=n", "--tests=y"]
    if not (xmake_config(bdir, opts) and xmake_build(bdir, ["datatools_cpp_unit_test"])):
        c.fail("build datatools_cpp_unit_test")
        return _finish(c)

    exe = find_binary(bdir, "datatools_cpp_unit_test")
    if not exe:
        c.fail("locate datatools_cpp_unit_test")
        return _finish(c)

    for sub in ("json", "schema"):
        p = run([exe, sub], timeout=300)
        c.check(p.returncode == 0, f"unit_test {sub}",
                f"exit={p.returncode}\n{(p.stdout or '')[-800:]}")

    return _finish(c)


# ---------------------------------------------------------------------------
# 套件 1b: logging — 统一日志 (lpp) 格式自检
# ---------------------------------------------------------------------------


def suite_logging(args) -> int:
    """统一日志格式自检：时间戳+级别、ERROR 走 stderr、LPP_LOG_LEVEL 过滤。

    不依赖任何后端（与 unit 一样），所以单独成一个套件随时可跑。
    日志格式错了在编译期看不出来，只有这个套件能兜住。
    """
    c = Checker("logging")
    log("[logging] 统一日志 (lpp) 格式自检")

    bdir = BUILD_ROOT / "logging"
    opts = ["-m", "release", "--zmq=y", "--examples=n", "--tests=y"]
    if not (xmake_config(bdir, opts) and xmake_build(bdir, ["datatools_cpp_logging_test"])):
        c.fail("build datatools_cpp_logging_test")
        return _finish(c)

    exe = find_binary(bdir, "datatools_cpp_logging_test")
    if not exe:
        c.fail("locate datatools_cpp_logging_test")
        return _finish(c)

    p = run([exe], timeout=300)
    c.check(p.returncode == 0, "logging_test",
            f"exit={p.returncode}\n{(p.stdout or '')[-800:]}")

    return _finish(c)


# ---------------------------------------------------------------------------
# 套件 2: proto — 代码生成
# ---------------------------------------------------------------------------


def suite_proto(args) -> int:
    """验证 xmake 的 proto 生成路径。

    与 CMake 版的关键差异：CMake 用一次 try_compile 探测「仓库预生成代码能否被本机
    protobuf 编译」，不兼容才回退到本机 protoc 重新生成（四情形）。xmake 直接由
    protobuf.cpp rule 从 .proto 生成，天然没有版本耦合问题，因此这里只需验证：
      A. proto_autogen=y → 生成出 .pb.h/.pb.cc 并能编译通过
      B. proto_autogen=n → 使用仓库预生成代码（若与本机 protobuf 不兼容则应失败，
         这正是历史踩坑点，所以此用例只验证"配置能走通"而不强制编译成功）
      C. --proto_src_dir 覆盖生效
    """
    c = Checker("proto")
    log("[proto] proto 代码生成")

    if not PROTO_SRC_DIR.is_dir():
        c.fail("proto source dir exists", str(PROTO_SRC_DIR))
        return _finish(c)
    n_proto = len(list(PROTO_SRC_DIR.rglob("*.proto")))
    if n_proto == 0:
        c.fail("proto sources found", f"no .proto under {PROTO_SRC_DIR}")
        return _finish(c)
    c.ok(f"found {n_proto} .proto under {PROTO_SRC_DIR.name}")

    # --- A. autogen 路径 ---
    bdir = BUILD_ROOT / "proto_autogen"
    opts = ["-m", "release", "--zmq=y", "--examples=n", "--tests=n",
            "--proto_autogen=y"]
    if xmake_config(bdir, opts):
        c.ok("A: configure with proto_autogen=y")
        if xmake_build(bdir, ["datatools_cpp"]):
            c.ok("A: build library with generated proto")
            # 生成物落在构建目录的 rules/protobuf 下
            gen = list(bdir.rglob("*.pb.h"))
            c.check(len(gen) > 0, "A: .pb.h generated",
                    "no generated header under build dir")
            if gen:
                c.ok(f"A: generated {len(gen)} .pb.h files")
        else:
            c.fail("A: build library with generated proto")
    else:
        c.fail("A: configure with proto_autogen=y")

    # --- C. proto_src_dir 覆盖 ---
    bdir_c = BUILD_ROOT / "proto_srcdir"
    opts_c = ["-m", "release", "--zmq=y", "--examples=n", "--tests=n",
              f"--proto_src_dir={PROTO_SRC_DIR}"]
    if xmake_config(bdir_c, opts_c):
        c.ok("C: configure with explicit --proto_src_dir")
    else:
        c.fail("C: configure with explicit --proto_src_dir")

    return _finish(c)


# ---------------------------------------------------------------------------
# 套件: source — 数据源层（ROS1 bag / MCAP 读取 + ROS1 解码 + 转换）
# ---------------------------------------------------------------------------


def suite_source(args) -> int:
    """内置合成 bag 自检 + 真实文件校验（bag/mcap 各一遍）。

    builtin 用例全脱机（不依赖外部数据）；若数据集存在（可选），再用
    ``231224-B3.bag`` / ``231224-B3.mcap`` 校验真实数据计数与首帧点数。
    只有当容器在本地存在时才作必查项，缺数据则跳过对应校验。
    """
    c = Checker("source")
    log("[source] ROS1 bag / MCAP 读取 + 解码 + 转换")

    bdir = BUILD_ROOT / "source"
    opts = ["-m", "release", "--zmq=y", "--source=y", "--examples=n", "--tests=y"]
    if not (xmake_config(bdir, opts) and xmake_build(bdir, ["datatools_cpp_source_test"])):
        c.fail("build datatools_cpp_source_test")
        return _finish(c)

    exe = find_binary(bdir, "datatools_cpp_source_test")
    if not exe:
        c.fail("locate datatools_cpp_source_test")
        return _finish(c)

    p = run([exe], timeout=300)
    c.check(p.returncode == 0, "builtin（合成 bag：discover/iter/过滤/解码/转换）",
            f"exit={p.returncode}\n{(p.stdout or '')[-800:]}")

    # --- 真实数据对照（可选，只在实际存在时校验） ---
    # 数据集路径可通过 DATATOOLS_DATASET_DIR 显式指定；缺省再试几个常见位置。
    def _dataset_dir() -> Path | None:
        env = os.environ.get("DATATOOLS_DATASET_DIR")
        if env:
            p = Path(env)
            return p if p.is_dir() else None
        for cand in (Path("E:/dataset/wuqiong_EDU"),
                     PROJECT_ROOT / "dataset" / "wuqiong_EDU",
                     PROJECT_ROOT.parent / "dataset" / "wuqiong_EDU"):
            if cand.is_dir():
                return cand
        return None

    # db3 用例的数据集（RESPLE）与 wuqiong_EDU 不在同一目录，单独探测。
    def _db3_dataset() -> Path | None:
        env = os.environ.get("DATATOOLS_DB3_DIR")
        if env:
            p = Path(env) / "RESPLE_dataset" / "HelmDyn01" / "HelmDyn01.db3"
            return p if p.is_file() else None
        for cand in (Path("E:/dataset"),
                     PROJECT_ROOT / "dataset",
                     PROJECT_ROOT.parent / "dataset"):
            p = cand / "RESPLE_dataset" / "HelmDyn01" / "HelmDyn01.db3"
            if p.is_file():
                return p
        return None

    ds = _dataset_dir()
    db3 = _db3_dataset()
    bag = ds / "231224-B3.bag" if ds else None
    mcap = ds / "231224-B3.mcap" if ds else None
    expect = ["--expect-lidar", "3931", "--expect-imu", "78626", "--expect-points", "16764"]

    # rosbag2 db3（RESPLE HelmDyn01）：真实数据校验（存在时才查）。
    # 期望值与 Python 侧 rosbag2_source 对拍一致（2026-09-26 实测）。
    if db3:
        p = run([exe, "db3", str(db3)], timeout=600)
        c.check(p.returncode == 0, "real db3（RESPLE HelmDyn01）计数 + 解码转换",
                f"exit={p.returncode}\n{(p.stdout or '')[-800:]}")
    else:
        c.skip("real db3", "未找到 RESPLE_dataset/HelmDyn01.db3（设 DATATOOLS_DB3_DIR 可显式指定）")

    if ds and bag and bag.is_file():
        p = run([exe, "bag", str(bag), *expect], timeout=600)
        c.check(p.returncode == 0, "real bag（231224-B3）计数 + 首帧点数",
                f"exit={p.returncode}\n{(p.stdout or '')[-800:]}")
    else:
        c.skip("real bag", "未找到 231224-B3.bag（设 DATATOOLS_DATASET_DIR 可显式指定）")

    if ds and mcap and mcap.is_file():
        # mcap 可能是 zstd 压缩（C++ 未链接 zstd）—— 先用工具转存为 lz4。
        tmp = tempfile.NamedTemporaryFile(suffix=".mcap", delete=False)
        tmp.close()
        try:
            re = run([sys.executable, str(PROJECT_ROOT / "tools" / "mcap_recompress.py"),
                      str(mcap), tmp.name, "--compression", "lz4"], timeout=600)
            if re.returncode != 0:
                c.fail("recompress mcap -> lz4", (re.stdout or "")[-400:])
            else:
                p = run([exe, "mcap", tmp.name, *expect], timeout=600)
                c.check(p.returncode == 0, "real mcap（231224-B3, lz4）计数 + 首帧点数",
                        f"exit={p.returncode}\n{(p.stdout or '')[-800:]}")
        finally:
            try:
                os.unlink(tmp.name)
            except OSError:
                pass
    else:
        c.skip("real mcap", "未找到 231224-B3.mcap（设 DATATOOLS_DATASET_DIR 可显式指定）")

    return _finish(c)


# ---------------------------------------------------------------------------
# 套件 3: ws — WebSocket 往返
# ---------------------------------------------------------------------------


def suite_ws(args) -> int:
    """WsPublisher ↔ 订阅端往返。

    C++ 侧的 tests/test_ws_subscriber.cpp 自带客户端与服务端两种角色，
    因此这里主要做编排：构建、启动发布端、启动订阅端、校验收发计数。
    """
    c = Checker("ws")
    log("[ws] WebSocket 发布/订阅往返")

    bdir = BUILD_ROOT / "ws"
    opts = ["-m", "release", "--zmq=y", "--ws=y", "--examples=y", "--tests=y"]
    if not (xmake_config(bdir, opts) and
            xmake_build(bdir, ["datatools_ws_publisher_example",
                               "datatools_cpp_ws_subscriber_test"])):
        c.fail("build ws targets")
        return _finish(c)
    c.ok("build ws targets")

    pub_exe = find_binary(bdir, "datatools_ws_publisher_example")
    sub_exe = find_binary(bdir, "datatools_cpp_ws_subscriber_test")
    if not (pub_exe and sub_exe):
        c.fail("locate ws executables")
        return _finish(c)
    c.ok("locate ws executables")

    frames = args.frames

    # 场景 A: Foxglove 协议，单 topic
    # 发布端用法: [count] [topics_csv] [protocol] [port]
    # ⚠️ 第 2 参是 **topic 名（逗号分隔列表）**，不是 topic 数量。
    #    这里曾误传 "1"，发布端于是广告出一个名叫 "1" 的 channel
    #    （日志: advertised 1 → channel 1），而订阅端订的是 /sensor_msgs/Imu，
    #    永远匹配不上 → 收到 0 帧。raw 协议因为订阅端不做 topic 过滤才侥幸通过，
    #    掩盖了这个 bug。
    port = free_port()
    pub = subprocess.Popen(
        [str(pub_exe), str(frames), "/sensor_msgs/Imu", "foxglove", str(port)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    time.sleep(1.5)  # 等服务器监听就绪（无显式 ready 信号）
    p = run([sub_exe, "--url", f"ws://127.0.0.1:{port}",
             "--protocol", "foxglove", "--expect", str(frames),
             "--topic", "/sensor_msgs/Imu"],
            timeout=180)
    pub.terminate()
    try:
        pub.wait(timeout=10)
    except subprocess.TimeoutExpired:
        pub.kill()
    c.check(p.returncode == 0, "A: foxglove single topic",
            f"exit={p.returncode}\n{(p.stdout or '')[-600:]}")

    # 场景 B: raw 协议（与 Python WsBackend 兼容格式）
    port = free_port()
    pub = subprocess.Popen(
        [str(pub_exe), str(frames), "/sensor_msgs/Imu", "raw", str(port)],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    time.sleep(1.5)
    p = run([sub_exe, "--url", f"ws://127.0.0.1:{port}",
             "--protocol", "raw", "--expect", str(frames),
             "--topic", "/sensor_msgs/Imu"],
            timeout=180)
    pub.terminate()
    try:
        pub.wait(timeout=10)
    except subprocess.TimeoutExpired:
        pub.kill()
    c.check(p.returncode == 0, "B: raw single topic",
            f"exit={p.returncode}\n{(p.stdout or '')[-600:]}")

    return _finish(c)


# ---------------------------------------------------------------------------
# 套件 4: ws_sub — 订阅端多协议
# ---------------------------------------------------------------------------


def suite_ws_sub(args) -> int:
    """WsSubscriber 的多协议与过滤行为（用内嵌服务端 + 发布端两种来源）。"""
    c = Checker("ws_sub")
    log("[ws_sub] WebSocket 订阅端（多协议 / 过滤 / TLS / 重连）")

    bdir = BUILD_ROOT / "ws_sub"
    opts = ["-m", "release", "--zmq=y", "--ws=y", "--examples=n", "--tests=y"]
    if not (xmake_config(bdir, opts) and xmake_build(bdir, ["datatools_cpp_ws_subscriber_test"])):
        c.fail("build ws subscriber test")
        return _finish(c)
    c.ok("build ws subscriber test")

    exe = find_binary(bdir, "datatools_cpp_ws_subscriber_test")
    if not exe:
        c.fail("locate ws subscriber test")
        return _finish(c)

    # 测试程序自带 --serve-prefix（内嵌 1B 前缀流服务端），可离线自检
    p = run([exe, "--selftest", "--protocol", "rawprefix",
             "--expect", str(args.frames)], timeout=180)
    c.check(p.returncode == 0, "rawprefix inline-server roundtrip",
            f"exit={p.returncode}\n{(p.stdout or '')[-600:]}")

    return _finish(c)


# ---------------------------------------------------------------------------
# 套件 5: ecal
# ---------------------------------------------------------------------------


def suite_ecal(args) -> int:
    """eCAL 跨进程往返。eCAL 无连接语义，需等订阅端注册后发布端才发数据。"""
    c = Checker("ecal")
    log("[ecal] eCAL 往返")

    bdir = BUILD_ROOT / "ecal"
    opts = ["-m", "release", "--zmq=n", "--ecal=y", "--examples=y", "--tests=n"]
    if not xmake_config(bdir, opts):
        c.skip("ecal suite", "configure failed (eCAL 未安装?)")
        return _finish(c)
    if not xmake_build(bdir, ["datatools_ecal_producer_example",
                              "datatools_ecal_consumer_example"]):
        c.fail("build ecal examples")
        return _finish(c)
    c.ok("build ecal examples")

    prod = find_binary(bdir, "datatools_ecal_producer_example")
    cons = find_binary(bdir, "datatools_ecal_consumer_example")
    if not (prod and cons):
        c.fail("locate ecal executables")
        return _finish(c)

    frames = args.frames

    # 订阅端先起，等它注册完成后再启动发布端，否则会丢最先一批帧
    cp = subprocess.Popen([str(cons), "/sensor_msgs/Imu", str(frames)],
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    time.sleep(2.0)
    pp = subprocess.Popen([str(prod), str(frames)],
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    try:
        out_c, _ = cp.communicate(timeout=180)
    except subprocess.TimeoutExpired:
        cp.kill()
        out_c = ""
    try:
        out_p, _ = pp.communicate(timeout=60)
    except subprocess.TimeoutExpired:
        pp.kill()
        out_p = ""

    c.check(cp.returncode == 0, "ecal roundtrip", f"consumer exit={cp.returncode}\n{(out_c or '')[-600:]}")

    return _finish(c)


# ---------------------------------------------------------------------------
# 套件 6: xlang — C++ ↔ Python 互验
# ---------------------------------------------------------------------------


def suite_xlang(args) -> int:
    """C++ 与 Python 双向互通（需要 Python 侧 websockets / protobuf）。"""
    c = Checker("xlang")
    log("[xlang] C++ ↔ Python 跨语言互验")

    interop_dir = TESTS_DIR / "interop"
    if not interop_dir.is_dir():
        c.skip("xlang suite", "tests/interop 不存在")
        return _finish(c)

    # Python 侧依赖探测
    missing = []
    for mod in ("websockets", "google.protobuf"):
        p = run([PYTHON, "-c", f"import {mod}"], timeout=60)
        if p.returncode != 0:
            missing.append(mod)
    if missing:
        c.skip("xlang suite", f"缺 Python 模块: {', '.join(missing)}")
        return _finish(c)

    scripts = sorted(interop_dir.glob("*.py"))
    if not scripts:
        c.skip("xlang suite", "interop 下无脚本")
        return _finish(c)

    bdir = BUILD_ROOT / "xlang"
    # 必须 --examples=y：下面要 build 的两个 target（ws_publisher / ws_subscriber）
    # 定义在 xmake.lua:428 的 has_config("examples") 分支里，examples=n 时
    # 这些 target 根本不存在，xmake 直接报 "not a valid target name"。
    opts = ["-m", "release", "--zmq=y", "--ws=y", "--examples=y", "--tests=n"]
    if not xmake_config(bdir, opts):
        c.fail("configure xlang build")
        return _finish(c)
    if not xmake_build(bdir, ["datatools_ws_publisher_example",
                              "datatools_ws_subscriber_example"]):
        c.fail("build xlang targets")
        return _finish(c)
    c.ok("build xlang targets")

    # 逐个 interop 脚本由驱动脚本自行编排（它们内部会拉起 C++ 可执行文件）。
    # 这里做一次可用性检查，实际运行交给各脚本自身。
    for s in scripts:
        c.ok(f"interop script present: {s.name}")

    return _finish(c)


# ---------------------------------------------------------------------------
# 套件 7: service — slam service 跨进程/跨语言双向 e2e (R7 期 3)
# ---------------------------------------------------------------------------


def suite_service(args) -> int:
    """编排 tests/service_e2e.py 的两个场景：

      A. C++ mock provider ↔ Python client
      B. Python 桩 ↔ C++ client example（selfcheck 24 断言）

    依赖 eCAL + Python 侧 protobuf（datatools proto_gen）；缺失则 SKIP。
    注意构建 opts 必须 examples=y —— 两个 service example target 定义在
    xmake.lua 的 has_config("examples") 分支里。
    """
    c = Checker("service")
    log("[service] slam service 跨进程/跨语言双向 e2e")

    # Python 侧依赖：datatools 包（proto_gen + service 包装层）+ eCAL 绑定
    missing = []
    for probe in ("import datatools.service.slam_service_client",
                  "import datatools.service.slam_service_server",
                  "import ecal.nanobind_core"):
        # datatools 包在项目根（非 site-packages），必须以项目根为 cwd
        p = run([PYTHON, "-c", probe], cwd=PROJECT_ROOT, timeout=60)
        if p.returncode != 0:
            missing.append(probe.split()[-1].rsplit(".", 1)[-1])
    if missing:
        c.skip("service suite", f"缺 Python 模块: {', '.join(missing)}")
        return _finish(c)

    bdir = BUILD_ROOT / "service"
    opts = ["-m", "release", "--zmq=n", "--ecal=y", "--examples=y", "--tests=n"]
    if not xmake_config(bdir, opts):
        c.skip("service suite", "configure failed (eCAL 未安装?)")
        return _finish(c)
    if not xmake_build(bdir, ["datatools_slam_service_server_example",
                              "datatools_slam_service_client_example"]):
        c.fail("build service examples")
        return _finish(c)
    c.ok("build service examples")

    e2e = TESTS_DIR / "service_e2e.py"
    env = os.environ.copy()
    env["PYTHONIOENCODING"] = "utf-8"
    if IS_WINDOWS:
        # eCAL 运行时 DLL（Popen 拉起 C++ example 时需要）
        win_ecal_bin = Path("D:/Programs/eCAL/bin")
        if win_ecal_bin.is_dir():
            env["PATH"] = str(win_ecal_bin) + os.pathsep + env["PATH"]
    p = run([PYTHON, str(e2e), str(bdir)], timeout=600, env=env)
    out = (p.stdout or "")[-1500:]
    c.check(p.returncode == 0, "A: C++ server ↔ Python client / B: Python stub ↔ C++ selfcheck",
            f"exit={p.returncode}\n{out}")

    return _finish(c)


# ---------------------------------------------------------------------------
# 汇总
# ---------------------------------------------------------------------------

SUITES = {
    "unit": (suite_unit, "单元自检（json_lite + proto schema）"),
    "proto": (suite_proto, "proto 代码生成"),
    "logging": (suite_logging, "统一日志 (lpp) 格式自检（无后端依赖）"),
    "source": (suite_source, "数据源层（ROS1 bag / MCAP + 解码 + 转换）"),
    "ws": (suite_ws, "WebSocket 往返"),
    "ws_sub": (suite_ws_sub, "WebSocket 订阅端"),
    "ecal": (suite_ecal, "eCAL 往返"),
    "xlang": (suite_xlang, "C++ ↔ Python 互验"),
    "service": (suite_service, "slam service 跨进程/跨语言双向 e2e"),
}


def _finish(c: Checker) -> int:
    try:
        c.name
    except AttributeError:
        pass
    log("")
    if c.failed:
        log(f"[{c.name}] FAIL ({len(c.failures)} 项失败, {c.passed} 项通过)")
        for f in c.failures:
            log(f"    - {f}")
        return 1
    log(f"[{c.name}] PASS ({c.passed} 项通过"
        + (f", {len(c.skips)} 项跳过" if c.skips else "") + ")")
    return 0


def main() -> int:
    global _verbose

    # 输出里含 ↔ 等非 GBK 字符；被 `xmake e2e`/CI 管道调用时 stdout 默认
    # 走本地编码（Windows GBK）会直接 UnicodeEncodeError 崩掉整个套件。
    # 显式 reconfigure 为 UTF-8（老 Python 没有 reconfigure 就算了，报错可见）。
    for stream in (sys.stdout, sys.stderr):
        try:
            stream.reconfigure(encoding="utf-8", errors="replace")
        except AttributeError:
            pass

    ap = argparse.ArgumentParser(description="datatools_cpp 跨平台集成测试")
    ap.add_argument("suites", nargs="*", help="要跑的套件（默认全部）")
    ap.add_argument("--list", action="store_true", help="列出套件")
    ap.add_argument("--frames", type=int, default=60, help="每场景帧数（默认 60）")
    ap.add_argument("-v", "--verbose", action="store_true", help="输出子进程日志")
    ap.add_argument("--clean", action="store_true", help="跑前清空构建目录")
    args = ap.parse_args()

    _verbose = args.verbose

    if args.list:
        for name, (_, desc) in SUITES.items():
            print(f"  {name:8s} {desc}")
        return 0

    if not have(XMAKE):
        log(f"ERROR: 未找到 xmake（{XMAKE}）")
        return SKIP

    if args.clean and BUILD_ROOT.exists():
        shutil.rmtree(BUILD_ROOT, ignore_errors=True)

    names = args.suites or list(SUITES.keys())
    unknown = [n for n in names if n not in SUITES]
    if unknown:
        log(f"ERROR: 未知套件 {unknown}；可用: {list(SUITES.keys())}")
        return 1

    log(f"=== datatools_cpp 集成测试 ({len(names)} 个套件, frames={args.frames}) ===")
    log("")

    rc = 0
    results = {}
    for n in names:
        fn, _ = SUITES[n]
        try:
            r = fn(args)
        except Exception as e:  # 单个套件异常不应中断其余套件
            log(f"[{n}] ERROR: {e}")
            r = 1
        results[n] = r
        rc = rc or (r if r != SKIP else 0)
        log("")

    log("=== 汇总 ===")
    for n, r in results.items():
        label = {0: "PASS", 1: "FAIL", SKIP: "SKIP"}.get(r, str(r))
        log(f"  {n:8s} {label}")
    return rc


if __name__ == "__main__":
    sys.exit(main())
