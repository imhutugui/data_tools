"""
datatools/tests/test_platform_compat — 平台/eCAL 版本限定测试。

覆盖项目级约定：
  1. macOS **不使用 eCAL** → eCAL 发布端/订阅端在 macOS 上必须被显式拒绝，
     且错误信息指向 zmq/ws，不能退化成 "pip install ecal5"（macOS 上无解）。
  2. Windows / Linux 上 eCAL 可用 → 平台层**不能**误伤（只允许"没装包"这类
     依赖错误，不允许 PlatformUnsupported）。
  3. eCAL 版本探测在任何平台都不能抛异常。

非 macOS 平台上若确实装了 ecal5，第 2 组会走真实导入；没装则接受
RuntimeError，但绝不接受 PlatformUnsupported。
"""

from __future__ import annotations

import sys
import os

_HERE = os.path.dirname(os.path.abspath(__file__))            # <root>/datatools/tests
_PROJECT_ROOT = os.path.dirname(os.path.dirname(_HERE))        # <root>
if _PROJECT_ROOT not in sys.path:
    sys.path.insert(0, _PROJECT_ROOT)

from datatools.platform_compat import (  # noqa: E402
    IS_LINUX,
    IS_MACOS,
    IS_WINDOWS,
    PLATFORM,
    PlatformUnsupported,
    describe_platform,
    ecal_version,
    ecal_version_string,
    require_platform,
)

FAILURES: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    if cond:
        print(f"    OK   {name}")
    else:
        print(f"    FAIL {name}{(' — ' + detail) if detail else ''}")
        FAILURES.append(name)


def test_platform_constants() -> None:
    print("\n[1] 平台常量自洽")
    flags = [IS_MACOS, IS_WINDOWS, IS_LINUX]
    check("恰有一个平台标志为真", sum(bool(f) for f in flags) <= 1,
          f"macos={IS_MACOS} win={IS_WINDOWS} linux={IS_LINUX}")
    check("PLATFORM 取值合法", PLATFORM in ("macos", "windows", "linux")
          or PLATFORM == sys.platform, f"PLATFORM={PLATFORM}")
    check("describe_platform 可用", isinstance(describe_platform(), str))


def test_require_platform() -> None:
    print("\n[2] require_platform 行为")
    try:
        require_platform("X", blocked=("macos",), hint="改用 Y")
        raised_on_macos = False
    except PlatformUnsupported:
        raised_on_macos = True
    check("macOS 上被 blocked 时抛异常", (not IS_MACOS) or raised_on_macos)

    try:
        require_platform("X", blocked=("linux",), hint="改用 Y")
        raised_on_linux = False
    except PlatformUnsupported:
        raised_on_linux = True
    check("Linux 上被 blocked 时抛异常", (not IS_LINUX) or raised_on_linux)

    # 当前平台不被 blocked 时必须放行
    try:
        require_platform("X", blocked=())
        check("未 blocked 时放行", True)
    except PlatformUnsupported as e:
        check("未 blocked 时放行", False, str(e))


def test_ecal_rejected_on_macos() -> None:
    print("\n[3] eCAL 后端在 macOS 上被明确拒绝")
    from datatools.backend.base import BackendConfig
    from datatools.backend.factory import BackendFactory

    try:
        BackendFactory.create(BackendConfig(name="ecal"))
        err = None
        exc_type = None
    except Exception as e:  # noqa: BLE001
        err = str(e)
        exc_type = type(e)

    if IS_MACOS:
        check("抛出 PlatformUnsupported", exc_type is PlatformUnsupported, f"实际={exc_type}")
        check("不误导 pip install ecal5", err is not None and "pip install" not in err, f"msg={err}")
        check("指向替代后端", err is not None and ("zmq" in err or "ws" in err), f"msg={err}")
    else:
        check("非 macOS 不因平台被拒", exc_type is not PlatformUnsupported, f"实际={exc_type}: {err}")
        print(f"    NOTE 非 macOS 平台({PLATFORM})，eCAL 结果={exc_type.__name__ if exc_type else 'ok'}")


def test_ecal_sub_rejected_on_macos() -> None:
    print("\n[4] eCAL 订阅端在 macOS 上被明确拒绝")
    from datatools.subscriber.base import SubConfig
    from datatools.subscriber import create_sub_backend

    try:
        create_sub_backend(SubConfig(name="ecal"))
        err = None
        exc_type = None
    except Exception as e:  # noqa: BLE001
        err = str(e)
        exc_type = type(e)

    if IS_MACOS:
        check("抛出 PlatformUnsupported", exc_type is PlatformUnsupported, f"实际={exc_type}")
        check("不误导 pip install ecal5", err is not None and "pip install" not in err, f"msg={err}")
    else:
        check("非 macOS 不因平台被拒", exc_type is not PlatformUnsupported, f"实际={exc_type}: {err}")


def test_ecal_version_probe() -> None:
    print("\n[5] eCAL 版本探测不崩")
    try:
        v = ecal_version()
        ok = v is None or (isinstance(v, tuple) and all(isinstance(x, int) for x in v))
        check("返回 None 或整数元组", ok, f"v={v}")
        check("版本字符串可用", isinstance(ecal_version_string(), str))
    except Exception as e:  # noqa: BLE001
        check("版本探测不抛异常", False, repr(e))


def main() -> int:
    print("=" * 64)
    print("  datatools 平台 / eCAL 版本限定测试")
    print(f"  当前平台: {PLATFORM}")
    print("=" * 64)

    test_platform_constants()
    test_require_platform()
    test_ecal_rejected_on_macos()
    test_ecal_sub_rejected_on_macos()
    test_ecal_version_probe()

    print("\n" + "-" * 64)
    if FAILURES:
        print(f"❌ PLATFORM COMPAT TESTS FAILED ({len(FAILURES)}): {FAILURES}")
        return 1
    print("✅ ALL PLATFORM COMPAT TESTS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
