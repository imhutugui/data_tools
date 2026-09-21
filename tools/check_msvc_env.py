#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""check_msvc_env.py —— 诊断 Windows + MSVC 构建环境（不用 reg.exe）

为什么需要它：
    xmake 的 MSVC 环境探测结果会持久化到
        %LOCALAPPDATA%\\.xmake\\cache\\detect
    一旦在某次探测失败（例如 reg.exe 被安全策略拦截、vcvarsall.bat 定位不到
    Windows SDK）时被写进去，之后**所有** xmake 命令都会命中这份脏数据，
    且不会再调用 vcvarsall.bat。表现是：
        - C1083: 无法打开包括文件 "stdio.h" / "crtdbg.h"
        - CMake 报 CMAKE_MT-NOTFOUND，'command "rc" failed: no such file or directory'
    本脚本把整条链路上的每一项都单独验一遍，指出到底断在哪。

本脚本只用标准库，读注册表走 winreg（不经 reg.exe），
因此在 reg.exe 被拦截的受限环境里也能跑。

用法：
    python check_msvc_env.py            # 只诊断
    python check_msvc_env.py --clean    # 诊断后备份并删除被污染的 xmake 探测缓存
"""

import argparse
import datetime
import glob
import os
import shutil
import sys

OK = "[ OK ]"
BAD = "[FAIL]"
WARN = "[WARN]"
INFO = "[INFO]"

_verdict = []


def emit(tag, msg):
    print(f"{tag} {msg}")


def note(level, msg):
    _verdict.append((level, msg))


# ---------------------------------------------------------------- 注册表

def read_kits_root():
    """读 HKLM 的 KitsRoot10（64 位与 32 位视图都读）。不用 reg.exe。"""
    try:
        import winreg
    except ImportError:
        emit(WARN, "非 Windows 或缺少 winreg 模块，跳过注册表检查")
        return {}

    results = {}
    sub = r"SOFTWARE\Microsoft\Windows Kits\Installed Roots"
    for label, flag in (("64位视图", 0),
                        ("32位视图", getattr(winreg, "KEY_WOW64_32KEY", 0))):
        try:
            key = winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, sub, 0,
                                 winreg.KEY_READ | flag)
            value, _ = winreg.QueryValueEx(key, "KitsRoot10")
            results[label] = value
        except OSError as exc:
            results[label] = f"<读取失败 {exc.winerror}>"
    return results


# ---------------------------------------------------------------- SDK 目录

def pick_template_version(sdk_root, subdir):
    """取 Windows Kits\\10\\<subdir> 下版本号最大的一项，例如 10.0.26100.0"""
    base = os.path.join(sdk_root, subdir)
    if not os.path.isdir(base):
        return None, base
    cands = [os.path.basename(p) for p in glob.glob(os.path.join(base, "10.*"))
             if os.path.isdir(p)]
    if not cands:
        return None, base

    def key(name):
        try:
            return tuple(int(x) for x in name.split("."))
        except ValueError:
            return (0,)

    return max(cands, key=key), base


def check_sdk(sdk_root):
    """确认 SDK 的 include / lib / bin 三处布局是否齐全。"""
    emit(INFO, f"Windows SDK 根目录: {sdk_root}")

    if not os.path.isdir(sdk_root):
        emit(BAD, f"SDK 根目录不存在: {sdk_root}")
        note("fail", "Windows SDK 未安装或注册表路径错误")
        return

    ver_inc, _ = pick_template_version(sdk_root, "Include")
    ver_lib, _ = pick_template_version(sdk_root, "Lib")
    ver_bin, _ = pick_template_version(sdk_root, "bin")
    emit(INFO, f"Include 版本: {ver_inc}   Lib 版本: {ver_lib}   bin 版本: {ver_bin}")

    for label, root, version, leaf in (
        ("UCRT 头文件", "Include", ver_inc, os.path.join("ucrt", "stdio.h")),
        ("UCRT 头文件", "Include", ver_inc, os.path.join("ucrt", "crtdbg.h")),
        ("UCRT 库", "Lib", ver_lib, os.path.join("ucrt", "x64", "ucrt.lib")),
    ):
        if not version:
            emit(BAD, f"{label}: 找不到版本目录 {os.path.join(sdk_root, root)}")
            note("fail", f"{label} 缺失")
            continue
        target = os.path.join(sdk_root, root, version, leaf)
        if os.path.isfile(target):
            emit(OK, f"{label}: {target}")
        else:
            emit(BAD, f"{label} 缺失: {target}")
            note("fail", f"{label} 缺失")

    # rc.exe / mt.exe 只在 bin\<ver>\x64\ 下，bin\<ver>\ 根目录没有它们
    if not ver_bin:
        emit(BAD, "bin 目录下找不到版本子目录")
        note("fail", "SDK bin 目录异常")
    else:
        arch_dir = os.path.join(sdk_root, "bin", ver_bin, "x64")
        for exe in ("rc.exe", "mt.exe"):
            target = os.path.join(arch_dir, exe)
            if os.path.isfile(target):
                emit(OK, f"{exe}: {target}")
            else:
                emit(BAD, f"{exe} 缺失: {target}")
                note("fail", f"{exe} 缺失")

        root_of_ver = os.path.join(sdk_root, "bin", ver_bin)
        stray = sorted(f for f in os.listdir(root_of_ver) if f.lower() == "rc.exe")
        if stray:
            emit(WARN, f"bin\\{ver_bin}\\ 根目录下居然有 {stray}（非标准布局）")
        else:
            emit(INFO, f"bin\\{ver_bin}\\ 根目录无可执行文件（正常，只有架构子目录）")


# ---------------------------------------------------------------- xmake 缓存

def find_detect_cache():
    local = os.environ.get("LOCALAPPDATA")
    if not local:
        return None
    for cand in (os.path.join(local, ".xmake", "cache", "detect"),
                 os.path.join(os.path.expanduser("~"), ".xmake", "cache", "detect")):
        if os.path.isfile(cand):
            return cand
    return None


def check_detect_cache(path):
    """判断 xmake 缓存的 vcvars 里是否带上了 Windows SDK。"""
    if not path:
        emit(INFO, "xmake 全局探测缓存不存在（下次 xmake f 会重新探测，这是健康的）")
        return "clean"

    emit(INFO, f"xmake 全局探测缓存: {path}")

    try:
        with open(path, encoding="utf-8", errors="replace") as fh:
            text = fh.read()
    except OSError as exc:
        emit(WARN, f"读取失败: {exc}")
        return "unknown"

    idx = text.find("vstudio = {")
    if idx < 0:
        emit(INFO, "缓存里没有 vstudio 条目（下次 xmake f 会重新探测，正常）")
        return "clean"

    seg = text[idx:]
    n_kits = seg.count("Windows Kits")
    has_ucrt_inc = "Include\\\\" in seg and "ucrt" in seg
    has_ucrt_lib = "Lib\\\\" in seg and "ucrt" in seg
    has_sdk_bin = "Kits\\\\10\\\\bin" in seg or "Kits\\10\\bin" in seg

    emit(INFO, f"缓存内 vstudio 段长度 {len(seg)} 字符，出现 'Windows Kits' {n_kits} 次")

    if n_kits == 0:
        emit(BAD, "缓存里的 MSVC 环境完全不含 Windows SDK —— 已污染")
    else:
        emit(OK, "缓存里的 MSVC 环境含 Windows SDK 路径")

    for label, present in (("Include\\ucrt", has_ucrt_inc),
                           ("Lib\\ucrt", has_ucrt_lib),
                           ("bin\\<ver>\\x64", has_sdk_bin)):
        emit(OK if present else BAD, f"缓存中的 {label}: {'在' if present else '不在'}")

    if n_kits == 0 or not has_sdk_bin or not has_ucrt_inc:
        note("fail", "xmake 全局探测缓存被污染，必须删除后重新探测")
        return "poisoned"
    return "clean"


def scan_genvcvars():
    """列出 xmake 生成的 vcvars 探测脚本及其时间，用于判断是否真的重新探测过。"""
    import tempfile
    base = os.path.join(tempfile.gettempdir(), ".xmake")
    if not os.path.isdir(base):
        emit(INFO, "未找到 %TEMP%\\.xmake 目录（本机没跑过会触发探测的 xmake 命令）")
        return []
    found = []
    for path in glob.glob(os.path.join(base, "*", "*_genvcvars.bat")):
        try:
            found.append((os.path.getmtime(path), path))
        except OSError:
            pass
    found.sort(reverse=True)
    if not found:
        emit(INFO, "%TEMP%\\.xmake 下没有 *_genvcvars.bat（说明至今没成功跑过 vcvarsall）")
        return found
    emit(INFO, f"最近的 vcvars 探测脚本（{len(found)} 个，最新的在前）：")
    for mtime, path in found[:5]:
        stamp = datetime.datetime.fromtimestamp(mtime).strftime("%Y-%m-%d %H:%M:%S")
        print(f"         {stamp}  {path}")
    note("info", "本次若未出现新的 _genvcvars.bat，说明 xmake 命中了缓存、没有重新探测")
    return found


# ---------------------------------------------------------------- 处置

def clean_cache(path):
    if not path or not os.path.isfile(path):
        emit(INFO, "没有需要清理的缓存")
        return
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    backup = f"{path}.bak-poisoned-{stamp}"
    try:
        shutil.copy2(path, backup)
        os.remove(path)
        emit(OK, f"已备份 -> {backup}")
        emit(OK, f"已删除 -> {path}（下次 xmake f 会重新探测）")
        note("fixed", "已清除被污染的 xmake 探测缓存")
    except OSError as exc:
        emit(BAD, f"清理失败: {exc}")
        note("fail", "缓存清理失败，请手工删除 %LOCALAPPDATA%\\.xmake\\cache\\detect")


# ---------------------------------------------------------------- 主流程

def main():
    parser = argparse.ArgumentParser(
        description="诊断 Windows + MSVC 构建环境（尤其针对 xmake 探测缓存污染）")
    parser.add_argument("--clean", action="store_true",
                        help="诊断后备份并删除被污染的 xmake 探测缓存")
    args = parser.parse_args()

    print("=" * 68)
    print(" Windows / MSVC 构建环境诊断")
    print("=" * 68)

    print("\n-- 1. Windows SDK 注册表项 ------------------------------------")
    roots = read_kits_root()
    sdk_root = None
    for label, value in roots.items():
        if isinstance(value, str) and not value.startswith("<"):
            emit(OK, f"{label} KitsRoot10 = {value}")
            sdk_root = sdk_root or value.rstrip("\\")
        else:
            emit(BAD, f"{label} KitsRoot10 = {value}")
    if not sdk_root:
        note("fail", "注册表里读不到 KitsRoot10 —— vcvarsall.bat 必然定位不到 SDK")

    print("\n-- 2. Windows SDK 目录布局 -----------------------------------")
    if sdk_root:
        check_sdk(sdk_root)
    else:
        emit(BAD, "跳过（上一步没拿到 SDK 根目录）")

    print("\n-- 3. vcvarsall.bat 是否存在 --------------------------------")
    bat = None
    for drive in "CDEFG":
        for edition in ("Community", "Professional", "Enterprise", "BuildTools"):
            cand = (f"{drive}:\\Programs\\Microsoft Visual Studio\\18\\{edition}"
                    f"\\VC\\Auxiliary\\Build\\vcvars64.bat")
            if os.path.isfile(cand):
                bat = cand
                break
        if bat:
            break
    if bat:
        emit(OK, f"vcvars64.bat: {bat}")
        emit(INFO, "自检命令（在 cmd 里执行，能列出 rc.exe/mt.exe 就说明该终端可用）：")
        print(f'         cmd /c ""{bat}" >nul 2>&1 & where rc.exe & where mt.exe"')
    else:
        emit(WARN, "在常见路径下没找到 vcvars64.bat（VS 可能装在别处，不影响后续判断）")

    print("\n-- 4. xmake 全局探测缓存 -------------------------------------")
    cache = find_detect_cache()
    state = check_detect_cache(cache)

    print("\n-- 5. vcvars 探测脚本时间线 ----------------------------------")
    scan_genvcvars()

    print("\n" + "=" * 68)
    print(" 结论")
    print("=" * 68)
    fails = [msg for level, msg in _verdict if level == "fail"]
    fixed = [msg for level, msg in _verdict if level == "fixed"]

    if state == "poisoned":
        emit(BAD, "xmake 的 MSVC 探测缓存被污染，这是当前构建失败的**直接原因**。")
    for msg in fails:
        emit(BAD, msg)
    for msg in fixed:
        emit(OK, msg)

    if not fails and state == "clean":
        emit(OK, "环境看起来正常。若仍构建失败，请贴出新的 CMake 日志。")

    if state == "poisoned" and not args.clean:
        print("\n建议执行（会先备份再删除）：")
        print(f"         python {os.path.basename(__file__)} --clean")
        print("然后**换一个系统原生终端**（Windows Terminal / cmd / VS 开发者命令行）重跑：")
        print("         xmake f -m release --toolchain=msvc --zmq=y --ws=y --tls=n")
        print("         xmake")
    elif args.clean and state == "poisoned":
        print("\n下一步：换一个系统原生终端重跑 xmake f / xmake。")
        print("若 WorkBuddy 内置终端里仍复现同样报错，说明该终端同样受沙箱策略限制，")
        print("请改用 Windows Terminal 或 cmd。")

    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
