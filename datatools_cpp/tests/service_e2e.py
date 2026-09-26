#!/usr/bin/env python3
"""service 套件 — R7 期 3：slam service 跨进程/跨语言双向互验。

场景（对应 docs/R7_RPC_PLAN.md §6 期 3 第 1 条）：
  A. C++ mock provider（slam_service_server_example）↔ Python client
  B. Python 桩（slam_service_server.SlamServiceStubServer）↔ C++ client example

C++ 内部一致性（同进程单测 + 跨进程 selfcheck）由 datatools_cpp_service_test
与 selfcheck 模式覆盖；本套件专注双向跨语言。

⚠️ eCAL 6.1 client 注册暖机（~1-2s）由两侧 client 包装层自行处理
（Python: wait_for_service()；C++: 构造期 IsConnected 轮询），
编排层只需给 server 留出注册时间。
"""
from __future__ import annotations

import os
import shutil
import subprocess
import sys
import time
from pathlib import Path

# 子进程输出统一按 UTF-8 读（Windows 默认 GBK，中文日志会炸解码）
_ENV_ENCODING = dict(encoding="utf-8", errors="replace")

TESTS_DIR = Path(__file__).resolve().parent
CPP_DIR = TESTS_DIR.parent
PROJECT_ROOT = CPP_DIR.parent

IS_WINDOWS = os.name == "nt"


def _find_binary(builddir: Path, name: str) -> Path | None:
    names = [name + ".exe", name] if IS_WINDOWS else [name]
    for n in names:
        for p in sorted(builddir.rglob(n)):
            if p.is_file():
                return p
    return None


def main() -> int:
    # 可选 argv[1] = 构建目录（run_tests.py 传 .xmake_tests/service；
    # 缺省用日常开发构建的 build/）
    build_root = Path(sys.argv[1]) if len(sys.argv) > 1 else CPP_DIR / "build"
    srv_exe = _find_binary(build_root, "datatools_slam_service_server_example")
    cli_exe = _find_binary(build_root, "datatools_slam_service_client_example")
    if not srv_exe or not cli_exe:
        print("SKIP: service examples not built (need --ecal=y --examples=y)")
        return 77

    env = os.environ.copy()
    passed = 0
    failed = 0

    def check(label: str, ok: bool, detail: str = "") -> None:
        nonlocal passed, failed
        print(f"  {'OK  ' if ok else 'FAIL'} {label}" + (f" ({detail})" if detail else ""),
              flush=True)
        if ok:
            passed += 1
        else:
            failed += 1

    py = sys.executable
    win_ecal_bin = Path("D:/Programs/eCAL/bin")
    if IS_WINDOWS and win_ecal_bin.is_dir():
        env["PATH"] = str(win_ecal_bin) + os.pathsep + env["PATH"]

    root = str(PROJECT_ROOT)
    py_client_snippet = (
        "import sys; sys.path.insert(0, r'" + root + "')\n"
        "from datatools.service.slam_service_client import SlamServiceClient\n"
        "c = SlamServiceClient()\n"
        "assert c.wait_for_service(5000), 'client never connected'\n"
        "r = c.get_pose(timeout_ms=3000)\n"
        "assert r.transport_ok and r.status.code == 0, f'GetPose failed: {r.status.message}'\n"
        "assert abs(r.pose.x - 1.5) < 1e-9 and abs(r.pose.y + 2.0) < 1e-9\n"
        "assert r.stamp_ns == 1734946645319000000\n"
        "d, cr = c.get_costmap(timeout_ms=5000)\n"
        "assert len(d) == cr.total_bytes == 2500000, f'costmap {len(d)} vs {cr.total_bytes}'\n"
        "assert cr.chunk_count == 3\n"
        "assert d[123456] == (123456 * 31 + 7) % 256\n"
        "st = c.get_status(timeout_ms=3000)\n"
        "assert st.transport_ok and st.mode == 'navigating'\n"
        "print('PY_CHECKS_OK')\n"
    )

    # ------------------------------------------------------------------
    # 场景 A: C++ mock server ↔ Python client
    # ------------------------------------------------------------------
    print("[A] C++ slam_service_server_example ↔ Python client")
    srv = subprocess.Popen([str(srv_exe), "slam"],
                           stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT,
                           env=env)
    try:
        time.sleep(2.5)  # server 注册
        p = subprocess.run([py, "-c", py_client_snippet],
                           capture_output=True, text=True,
                           timeout=60, env=env, cwd=root, **_ENV_ENCODING)
        out = (p.stdout or "") + (p.stderr or "")
        check("A1 GetPose/GetCostmap/GetStatus roundtrip",
              "PY_CHECKS_OK" in out,
              out.strip().splitlines()[-1][:120] if out.strip() else "no output")
    finally:
        srv.terminate()
        try:
            srv.wait(timeout=10)
        except subprocess.TimeoutExpired:
            srv.kill()

    time.sleep(1.0)  # 等 server 注册完全过期，避免污染场景 B

    # ------------------------------------------------------------------
    # 场景 B: Python 桩 server ↔ C++ client example
    # ------------------------------------------------------------------
    print("[B] Python stub server ↔ C++ slam_service_client_example")
    stub = subprocess.Popen(
        [py, "-c",
         "import sys, time; sys.path.insert(0, r'" + root + "')\n"
         "from datatools.service.slam_service_server import SlamServiceStubServer\n"
         "stub = SlamServiceStubServer(); stub.start()\n"
         "stub.mock_full_contract()\n"
         "print('STUB_READY', flush=True)\n"
         "time.sleep(30)\n"],
        stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        env={**env, "PYTHONIOENCODING": "utf-8"}, **_ENV_ENCODING)
    try:
        # 等 STUB_READY（最多 10s）
        line = ""
        t0 = time.monotonic()
        while time.monotonic() - t0 < 10:
            line = stub.stdout.readline().strip() if stub.stdout else ""
            if "STUB_READY" in line:
                break
            time.sleep(0.1)
        time.sleep(1.0)  # 注册传播

        p = subprocess.run([str(cli_exe), "--selfcheck", "slam"],
                           capture_output=True, text=True,
                           timeout=120, env=env, **_ENV_ENCODING)
        out = (p.stdout or "") + (p.stderr or "")
        check("B1 C++ selfcheck vs Python stub (24 checks)",
              p.returncode == 0 and "PASS" in out,
              out.strip().splitlines()[-1][:120] if out.strip() else "no output")
    finally:
        stub.kill()

    print("-" * 60)
    print(f"RESULT: {'PASS' if failed == 0 else 'FAIL'}  ({passed} passed, {failed} failed)")
    return 0 if failed == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
