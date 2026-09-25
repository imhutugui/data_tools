"""
datatools.platform_compat — 平台能力与 eCAL 版本探测。

项目级硬性约定（跨平台开发时必须遵守）
--------------------------------------

1. **macOS 不使用 eCAL**。eCAL 无官方 macOS 构建，共享内存 IPC 不可用。
   因此 macOS 上 eCAL 后端必须**显式拒绝**，而不是等 ``import ecal``
   失败后提示 "pip install ecal5" —— 那条提示在 macOS 上是错的，
   会误导人去装一个装不上的包。

2. **Windows / Linux 用 eCAL，但两端版本可能不一致**。eCAL Python API
   在 5.12 前后发生过位置调整（``ecal.core`` → ``ecal.core.core``），
   订阅回调签名也从 2 参变成 3 参。所以任何依赖 eCAL 的代码都必须
   **按探测到的版本分派**，不能写死某一个版本的 API。

3. **eCAL 与 protobuf 版本强绑定**。eCAL 安装树自带一份 protobuf 运行时；
   开启 eCAL 时必须用它自带的那份，与 xrepo/系统的 protobuf 混链会出现
   符号对不上（LNK2019 / undefined symbol）。版本信息一并返回，便于排查。

通用原则：无法确定是否跨平台的代码，一律用条件编译（C++）或本模块的
平台判定（Python）显式限定平台，不要靠"运行时碰巧报错"。
"""

from __future__ import annotations

import platform
import sys
from typing import Optional, Tuple

__all__ = [
    "IS_MACOS",
    "IS_WINDOWS",
    "IS_LINUX",
    "PLATFORM",
    "PlatformUnsupported",
    "require_platform",
    "ecal_version",
    "ecal_version_string",
    "describe_platform",
]

IS_MACOS = sys.platform == "darwin"
IS_WINDOWS = sys.platform == "win32"
IS_LINUX = sys.platform.startswith("linux")

PLATFORM = "macos" if IS_MACOS else ("windows" if IS_WINDOWS else ("linux" if IS_LINUX else sys.platform))


class PlatformUnsupported(RuntimeError):
    """当前平台不支持该功能（明确、可预期，区别于"依赖没装"）。"""


def require_platform(feature: str, *, blocked: Tuple[str, ...], hint: str = "") -> None:
    """断言当前平台不在 blocked 列表里，否则抛 PlatformUnsupported。

    Args:
        feature: 功能名，用于错误信息
        blocked: 被禁用的平台标识，取值 "macos" / "windows" / "linux"
        hint:    附加提示（如"请改用 zmq / ws 后端"）
    """
    if PLATFORM in blocked:
        msg = f"{feature} 在当前平台 ({PLATFORM}) 不受支持"
        if "macos" in blocked and IS_MACOS:
            msg += "：eCAL 无官方 macOS 构建，共享内存 IPC 不可用"
        if hint:
            msg += f"。{hint}"
        raise PlatformUnsupported(msg)


def _import_ecal_core():
    """导入 eCAL Python 核心模块，兼容新旧包结构。

    新版 pip ecal5 (>=5.12) 把 initialize/publisher/subscriber 放在
    ``ecal.core.core``；旧版直接在 ``ecal.core`` 命名空间。
    """
    import ecal.core as ecal
    if hasattr(ecal, "initialize"):
        return ecal
    from ecal.core import core as core_mod
    return core_mod


def ecal_version() -> Optional[Tuple[int, ...]]:
    """探测已安装的 eCAL 版本，返回 (major, minor, patch)；不可用返回 None。

    不同 eCAL 版本暴露版本信息的方式不一致，这里逐个探测候选，
    全部失败时返回 None（表示"装了但拿不到版本"，调用方应按未知版本处理）。
    """
    try:
        core = _import_ecal_core()
    except Exception:
        return None

    for attr in ("getversion", "get_version", "version", "__version__"):
        fn = getattr(core, attr, None)
        if fn is None:
            continue
        try:
            raw = fn() if callable(fn) else fn
        except Exception:
            continue
        parsed = _parse_version(raw)
        if parsed:
            return parsed
    return None


def _parse_version(raw) -> Optional[Tuple[int, ...]]:
    """把 '5.12.7' / b'5.12.7' / 'eCAL 5.12.7' 之类解析成整数元组。"""
    if isinstance(raw, (bytes, bytearray)):
        raw = raw.decode("utf-8", "replace")
    if not isinstance(raw, str):
        return None
    parts: list[int] = []
    for chunk in raw.replace("-", ".").split("."):
        digits = "".join(ch for ch in chunk if ch.isdigit())
        if not digits:
            continue
        parts.append(int(digits))
        if len(parts) == 3:
            break
    return tuple(parts) if parts else None


def ecal_version_string() -> str:
    """eCAL 版本的可读描述，用于日志与错误排查。"""
    v = ecal_version()
    if v is None:
        return "unknown"
    return ".".join(str(x) for x in v)


def describe_platform() -> str:
    """一行描述当前平台 + eCAL 状况，便于日志与 bug 报告。"""
    base = f"platform={PLATFORM} ({platform.platform()})"
    if IS_MACOS:
        return f"{base}, eCAL=unsupported"
    return f"{base}, eCAL={ecal_version_string()}"
