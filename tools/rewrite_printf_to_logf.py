#!/usr/bin/env python3
"""把 std::printf 机械改写成 lpp 的 LOGF(级别, ...)。

一次性迁移工具，不是构建产物。用法：
    python3 tools/rewrite_printf_to_logf.py <file.cpp> [...]

为什么是 LOGF 而不是直接改写成 `LOG(I, "x=" << x)`：
项目里存在 `%.1f` / `%.6f` / `%zu` 这类精度与宽度限定，机械改流式会
**静默改变输出**（`%.1f` 的 3.2 会变成默认精度的 3.200000）。LOGF 走
datatools::logging::format()，格式串与参数原封不动，输出消息逐字符保持原样。

改写规则：
    printf("x=%d\n", i);            ->  LOGF(I, "x=%d", i);
    printf("[m] FAIL: %s\n", w);    ->  LOGF(E, "[m] FAIL: %s", w);
    printf("hi\n");                 ->  LOGF(I, "hi");

级别判定看格式串里的关键字（FAIL/ERROR -> E，WARN -> W，否则 I）。
改完必须逐个编译校验，并人工扫一遍 diff。
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

_CALL = re.compile(r"\b(std::)?printf\s*\(")
_FMT_HEAD = re.compile(r'^(\s*(?:"(?:[^"\\]|\\.)*"\s*)+)')


def skip_string(text: str, i: int) -> int:
    """text[i] == '"'，返回字符串字面量结束后的下标。"""
    i += 1
    while i < len(text):
        if text[i] == "\\":
            i += 2
            continue
        if text[i] == '"':
            return i + 1
        i += 1
    return i


def find_calls(text: str):
    """产出 (call_start, call_end, inner_args)。"""
    for m in _CALL.finditer(text):
        i = m.end() - 1  # '(' 的位置
        depth, j = 0, i
        while j < len(text):
            c = text[j]
            if c == "(":
                depth += 1
            elif c == ")":
                depth -= 1
                if depth == 0:
                    break
            elif c == '"':
                j = skip_string(text, j)
                continue
            j += 1
        yield m.start(), j + 1, text[i + 1 : j]


def strip_trailing_newline(fmt: str) -> str:
    """去掉格式串最后一个字面量末尾的 \\n。"""
    stripped = fmt.rstrip()
    if stripped.endswith('\\n"'):
        return stripped[: -len('\\n"')] + '"'
    return fmt


def level_for(fmt: str) -> str:
    if "FAIL" in fmt or "ERROR" in fmt or "error:" in fmt:
        return "E"
    if "WARN" in fmt or "Warning" in fmt:
        return "W"
    return "I"


def transform(text: str) -> tuple[str, int]:
    edits = []
    for start, end, inner in find_calls(text):
        m = _FMT_HEAD.match(inner)
        if not m:
            print(f"  ! 跳过（首个参数不是字面量）: {inner[:60]!r}")
            continue
        fmt = m.group(1)
        rest = inner[m.end() :]
        new_fmt = strip_trailing_newline(fmt)
        level = level_for(fmt)
        edits.append((start, end, f"LOGF({level}, {new_fmt}{rest})"))

    for start, end, repl in reversed(edits):
        text = text[:start] + repl + text[end:]
    return text, len(edits)


def ensure_include(text: str) -> str:
    if "datatools_logging.hpp" in text:
        return text
    lines = text.split("\n")
    # 插到最后一条**引号形式**的 #include 之后（这类文件的习惯是
    # "项目头/生成头" 在前、"标准库头" 在后），没有引号形式就退化为最后一条。
    last_quoted = -1
    last_any = -1
    for i, line in enumerate(lines):
        s = line.lstrip()
        if s.startswith("#include"):
            last_any = i
            if '"' in s:
                last_quoted = i
    at = last_quoted if last_quoted >= 0 else last_any
    if at < 0:
        return '#include "datatools_logging.hpp"\n' + text
    lines.insert(at + 1, '#include "datatools_logging.hpp"')
    return "\n".join(lines)


def drop_flush(text: str) -> str:
    """LOG 自带换行并直接写流，printf 时代的 std::flush 已无意义。"""
    return re.sub(r"^[ \t]*std::flush\(std::(?:cout|cerr)\);[ \t]*\n", "",
                  text, flags=re.MULTILINE)


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    for path in sys.argv[1:]:
        p = Path(path)
        text = p.read_text(encoding="utf-8")
        new, count = transform(text)
        if count == 0:
            print(f"{path}: 无可改写的 printf")
            continue
        new = drop_flush(ensure_include(new))
        p.write_text(new, encoding="utf-8")
        print(f"{path}: 改写 {count} 处")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
