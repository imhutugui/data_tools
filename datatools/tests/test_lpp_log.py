#!/usr/bin/env python3
"""datatools 统一日志（lpp 格式）自检。

为什么要给日志写测试：日志格式是排障的依据。时间戳缺失、级别写错、
错误没走 stderr，这些错误**在编译/导入时全都看不出来**，只有线上排查时
才会咬人。slam_common 那边（tests/test_logging.cpp）也是同样的理由。

本测试检查五件事：

1. 输出行匹配 `YYYY-MM-DD HH:MM:SS.mmm LEVEL  消息`，级别名与 lpp 一致
   （`INFO ` / `WARN ` 带尾空格做宽度对齐）；
2. DEBUG/INFO → stdout，WARNING/ERROR/CRITICAL → stderr（可 `2>err.log` 单捞）；
3. `LPP_LOG_LEVEL` 过滤生效，取值集合与 C++ 侧一致（含单字母 `D/I/W/E/F`）；
4. 级别名与 C++ 侧 `thirdparty/lpp/datatools_logging.hpp` **不漂移** ——
   直接去读那个头文件里 `display_level = "..."` 的字面量比对；
5. `get_logger()` 幂等：重复 install 不会叠加 handler（否则每条日志打 N 遍）；
6. 文件 sink：`LPP_LOG_FILE` / `install(log_file=...)` 打开后，终端照旧输出、
   文件里是**同一行**（格式不会两边漂移）。

用法:
    python3 datatools/tests/test_lpp_log.py
退出码: 0 全部通过；1 有失败。
"""

from __future__ import annotations

import io
import logging
import os
import re
import sys
from pathlib import Path

_PROJECT_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(_PROJECT_ROOT))

from datatools.lpp_log import LppFormatter, get_logger, install  # noqa: E402

# 期望的行首：`2026-09-26 01:03:11.007 INFO  [source] 打开 mcap`
# 级别固定 5 字符宽（INFO / WARN 各带一个尾空格），所以后面是两个空格。
_LINE = re.compile(
    r"^(?P<ts>\d{4}-\d{2}-\d{2} \d{2}:\d{2}:\d{2}\.\d{3}) "
    r"(?P<level>DEBUG|INFO |WARN |ERROR|FATAL) "
    r"(?P<msg>.*)$"
)

# C++ 侧封装头（用于跨语言一致性检查）
_CPP_HEADER = _PROJECT_ROOT / "thirdparty" / "lpp" / "datatools_logging.hpp"

FAILURES: list[str] = []


def check(name: str, cond: bool, detail: str = "") -> None:
    if cond:
        print(f"    OK   {name}")
    else:
        msg = f"    FAIL {name}" + (f"  ({detail})" if detail else "")
        print(msg)
        FAILURES.append(msg)


def capture(fn, level: int | None = None, log_file: str | None = None) -> tuple[str, str]:
    """install() 后执行 fn，分别返回 (stdout, stderr) 文本。

    注意不能用 `contextlib.redirect_stdout`：StreamHandler 在**创建时**就持有
    了 sys.stdout 这个对象，之后替换 sys.stdout 对它无效（这是很容易踩的坑，
    表现为"断言拿到的永远是空字符串"）。这里直接换掉 handler 的 stream。
    install() 保证 handlers == [out(stdout), err(stderr), file?] 这个顺序。
    FileHandler **必须跳过**：给它 setStream 会把文件句柄顶掉，日志就写不进
    文件了（而且症状是"文件为空"，很容易误判成 FileHandler 没挂上）。
    """
    install(level=level, log_file=log_file)
    root = logging.getLogger()
    handlers = list(root.handlers)

    out, err = io.StringIO(), io.StringIO()
    streams = [out, err]
    saved = []
    idx = 0
    for h in handlers:
        if isinstance(h, logging.FileHandler):
            continue
        saved.append((h, h.stream))
        h.setStream(streams[idx])
        idx += 1
    try:
        fn()
    finally:
        for h, stream in saved:
            h.setStream(stream)
    return out.getvalue(), err.getvalue()


def test_format_and_levels() -> None:
    print("\n[1] 行格式与级别名")

    def emit() -> None:
        log = get_logger("t")
        log.debug("debug 消息")
        log.info("info 消息")
        log.warning("warn 消息")
        log.error("error 消息")
        log.critical("fatal 消息")

    out, err = capture(emit, level=logging.DEBUG)
    lines = [ln for ln in (out + err).splitlines() if ln]

    check("五条日志都输出了", len(lines) == 5, f"实际 {len(lines)} 行: {lines}")
    if len(lines) != 5:
        return

    got_levels = []
    for ln in lines:
        m = _LINE.match(ln)
        check(f"行匹配格式: {ln!r}", m is not None)
        if m:
            got_levels.append(m.group("level"))
            check(f"时间戳 23 字符: {m.group('ts')}", len(m.group("ts")) == 23)

    check(
        "级别顺序/写法与 lpp 一致",
        got_levels == ["DEBUG", "INFO ", "WARN ", "ERROR", "FATAL"],
        f"实际 {got_levels}",
    )


def test_stream_split() -> None:
    print("\n[2] stdout / stderr 分流")

    def emit() -> None:
        log = get_logger("t")
        log.debug("d")
        log.info("i")
        log.warning("w")
        log.error("e")
        log.critical("c")

    out, err = capture(emit, level=logging.DEBUG)
    check("DEBUG/INFO 走 stdout", out.count("DEBUG") == 1 and out.count("INFO") == 1,
          f"stdout={out!r}")
    check("WARN/ERROR/FATAL 走 stderr",
          err.count("WARN") == 1 and err.count("ERROR") == 1 and err.count("FATAL") == 1,
          f"stderr={err!r}")
    check("stdout 不含错误级", "ERROR" not in out, f"stdout={out!r}")


def test_env_filter() -> None:
    print("\n[3] LPP_LOG_LEVEL 过滤")

    def emit() -> None:
        log = get_logger("t")
        log.debug("d")
        log.info("i")
        log.warning("w")
        log.error("e")

    cases = {
        "DEBUG": 4,
        "INFO": 3,
        "WARN": 2,
        "ERROR": 1,
        "E": 1,          # 单字母（与 C++ 侧一致）
        "warn": 2,       # 大小写不敏感
        "  ERROR  ": 1,  # 前后空格
        " nonsense ": 3,  # 无法识别 -> 回落 INFO
    }
    old = os.environ.get("LPP_LOG_LEVEL")
    try:
        for value, expected in cases.items():
            os.environ["LPP_LOG_LEVEL"] = value
            out, err = capture(emit)
            n = len([ln for ln in (out + err).splitlines() if ln])
            check(f"LPP_LOG_LEVEL={value!r} -> {expected} 条", n == expected,
                  f"实际 {n} 条")
    finally:
        if old is None:
            os.environ.pop("LPP_LOG_LEVEL", None)
        else:
            os.environ["LPP_LOG_LEVEL"] = old

    # 未设置 -> INFO（与 C++ 侧默认 DEBUG 不同，这里必须确认是 INFO）
    os.environ.pop("LPP_LOG_LEVEL", None)
    out, err = capture(emit)
    check("未设置时默认 INFO（不打 DEBUG）", "DEBUG" not in (out + err),
          f"输出={out + err!r}")


def test_cpp_alignment() -> None:
    print("\n[4] 与 C++ 侧级别名不漂移")
    if not _CPP_HEADER.exists():
        check(f"C++ 封装头存在: {_CPP_HEADER}", False, "未找到，lpp 是否未 vendor？")
        return
    check(f"C++ 封装头存在: {_CPP_HEADER.name}", True)

    text = _CPP_HEADER.read_text(encoding="utf-8")
    # 形如: display_level = "INFO ";
    cpp = set(re.findall(r'display_level = "([^"]*)"', text))
    expected = {"DEBUG", "INFO ", "WARN ", "ERROR", "FATAL"}
    check("C++ 侧级别名字面量与 Python 一致", cpp == expected,
          f"C++={sorted(cpp)} Python={sorted(expected)}")

    # 两边读同一个环境变量
    check("C++ 侧也读 LPP_LOG_LEVEL", "LPP_LOG_LEVEL" in text)


def test_install_idempotent() -> None:
    print("\n[5] install() 幂等（不叠加 handler）")
    # 清掉 LPP_LOG_FILE：否则下面"2 个 handler"的断言会变成 3 个（多一个 FileHandler）
    os.environ.pop("LPP_LOG_FILE", None)
    root = logging.getLogger()
    install()
    n1 = len(root.handlers)
    install()
    install()
    n2 = len(root.handlers)
    check("重复 install 不增加 handler", n1 == n2 and n1 == 2,
          f"第一次 {n1} 个，三次后 {n2} 个")

    out, err = capture(lambda: get_logger("t").info("只应出现一次"), level=logging.DEBUG)
    check("日志不会被重复输出", (out + err).count("只应出现一次") == 1,
          f"出现 {(out + err).count('只应出现一次')} 次")


def test_formatter_does_not_mutate_record() -> None:
    print("\n[6] LppFormatter 不污染 record")
    rec = logging.LogRecord("n", logging.WARNING, "p", 1, "msg", None, None)
    fmt = LppFormatter("%(asctime)s.%(msecs)03d %(levelname)s %(message)s",
                       datefmt="%Y-%m-%d %H:%M:%S")
    fmt.format(rec)
    check("record.levelname 未被改写（否则影响其它 handler）",
          rec.levelname == "WARNING", f"实际 {rec.levelname!r}")


def test_file_sink() -> None:
    print("\n[7] 文件 sink：终端照旧 + 文件同样格式")

    import tempfile

    with tempfile.TemporaryDirectory() as tmp:
        path = os.path.join(tmp, "run.log")

        # A) install(log_file=...) 显式指定
        install(level=logging.DEBUG, log_file=path)
        root = logging.getLogger()
        n_file = sum(1 for h in root.handlers if isinstance(h, logging.FileHandler))
        check("挂载了 FileHandler", n_file == 1, f"实际 {n_file} 个")

        def emit() -> None:
            log = get_logger("t")
            log.info("[file] 落文件的信息")
            log.error("[file] 落文件的错误")

        out, err = capture(emit, level=logging.DEBUG, log_file=path)
        check("终端仍有输出（文件 sink 不影响终端）",
              "落文件的信息" in out and "落文件的错误" in err,
              f"out={out!r} err={err!r}")

        text = Path(path).read_text(encoding="utf-8")
        lines = [ln for ln in text.splitlines() if ln]
        check("文件里有 2 行", len(lines) == 2, f"实际 {len(lines)} 行: {lines!r}")
        if len(lines) == 2:
            m0, m1 = _LINE.match(lines[0]), _LINE.match(lines[1])
            check("文件行格式与终端一致", m0 is not None and m1 is not None,
                  f"{lines!r}")
            if m0 and m1:
                check("文件里的级别顺序正确",
                      [m0.group("level"), m1.group("level")] == ["INFO ", "ERROR"],
                      f"{[m0.group('level'), m1.group('level')]}")
            # 终端行与文件行逐字符相同（格式不会漂移）
            term = [ln for ln in (out + err).splitlines() if ln]
            check("终端行与文件行逐字符相同", term == lines,
                  f"terminal={term!r} file={lines!r}")

        # B) 追加：再 install 一次同路径后写一条，应是 3 行而不是被截断
        install(level=logging.DEBUG, log_file=path)
        get_logger("t").info("[file] 追加的第二条")
        lines2 = [ln for ln in Path(path).read_text(encoding="utf-8").splitlines()
                  if ln]
        check("追加模式：第二条后共 3 行", len(lines2) == 3, f"实际 {len(lines2)} 行")

        # C) 环境变量 LPP_LOG_FILE（与 C++ 侧同一个变量）
        env_path = os.path.join(tmp, "env.log")
        old = os.environ.get("LPP_LOG_FILE")
        os.environ["LPP_LOG_FILE"] = env_path
        try:
            install(level=logging.DEBUG)
            get_logger("t").info("[file] 由环境变量打开")
            check("LPP_LOG_FILE 生效", Path(env_path).exists(),
                  f"{env_path} 未创建")
            if Path(env_path).exists():
                got = Path(env_path).read_text(encoding="utf-8")
                check("环境变量打开的文件内容正确", "由环境变量打开" in got,
                      f"{got!r}")
        finally:
            if old is None:
                os.environ.pop("LPP_LOG_FILE", None)
            else:
                os.environ["LPP_LOG_FILE"] = old

        # D) 打不开的路径不能让程序崩，且不拖累终端输出
        install(level=logging.DEBUG, log_file="/nonexistent_dir_xyz/a.log")
        try:
            get_logger("t").info("[file] 仍应输出")
            ok = True
        except Exception as e:  # noqa: BLE001
            ok = False
            check(f"不可写路径不应抛异常: {e}", False)
        check("不可写路径不影响终端日志", ok)

    install()  # 还原成不带文件的配置


def main() -> int:
    sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    print("=" * 64)
    print("  datatools 统一日志 (lpp 格式) 测试")
    print("=" * 64)

    test_format_and_levels()
    test_stream_split()
    test_env_filter()
    test_cpp_alignment()
    test_install_idempotent()
    test_formatter_does_not_mutate_record()
    test_file_sink()

    print("\n" + "-" * 64)
    if FAILURES:
        print(f"❌ LPP LOG TESTS FAILED ({len(FAILURES)}): {FAILURES}")
        return 1
    print("✅ ALL LPP LOG TESTS PASSED")
    return 0


if __name__ == "__main__":
    sys.exit(main())
