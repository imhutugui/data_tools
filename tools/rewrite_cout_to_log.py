#!/usr/bin/env python3
"""把 std::cout / std::cerr 语句机械改写成 lpp 的 LOG(I, ...) / LOG(E, ...)。

一次性迁移工具，不是构建产物。用法：
    python3 tools/rewrite_cout_to_log.py <file.cpp> [...]

规则：
    std::cout << A << B << std::endl;   ->  LOG(I, A << B);
    std::cerr << A << B << std::endl;   ->  LOG(E, A << B);
    std::flush(std::cout);              ->  （删除，LOG 自带换行）

不处理 printf（格式串无法机械映射），那些留在文件里由人工改。
转换后必须逐个编译校验：std::cout 语句可能在宏/条件编译里，自动改写
只保证"形似"，不保证语义。
"""
from __future__ import annotations

import re
import sys
from pathlib import Path

_START = re.compile(r"^(\s*)std::(cout|cerr)\s*<<(.*)$")
_FLUSH = re.compile(r"^\s*std::flush\(std::(cout|cerr)\);\s*$")
_TRAILED = (
    re.compile(r"<<\s*std::endl\s*$"),
    re.compile(r'<<\s*"\\n"\s*$'),
    re.compile(r"<<\s*'\\n'\s*$"),
    re.compile(r"<<\s*std::flush\s*$"),
)


def ensure_include(text: str) -> str:
    """补 #include "datatools_logging.hpp"，插到最后一条引号形式的 include 之后。"""
    if "datatools_logging.hpp" in text:
        return text
    lines = text.split("\n")
    last_quoted, last_any = -1, -1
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


def transform(text: str) -> tuple[str, int]:
    lines = text.split("\n")
    out: list[str] = []
    i, n, count = 0, len(lines), 0
    while i < n:
        line = lines[i]
        m = _START.match(line)
        if m:
            indent, stream, first = m.group(1), m.group(2), m.group(3)
            parts = [first]
            if not first.rstrip().endswith(";"):
                i += 1
                while i < n and not lines[i].rstrip().endswith(";"):
                    parts.append(lines[i])
                    i += 1
                if i < n:
                    parts.append(lines[i])
            joined = " ".join(p.strip() for p in parts).rstrip()
            if not joined.endswith(";"):
                # 没找到语句结尾（异常文件），原样吐回，交给人工
                out.extend(line for line in [lines[i] for i in range(i - len(parts) + 1, i + 1)])
                i += 1
                continue
            body = joined[:-1].rstrip()
            for pat in _TRAILED:
                body = pat.sub("", body).rstrip()
            if not body:
                body = '""'
            level = "E" if stream == "cerr" else "I"
            out.append(f"{indent}LOG({level}, {body});")
            count += 1
            i += 1
            continue
        if _FLUSH.match(line):
            i += 1
            continue
        out.append(line)
        i += 1
    return "\n".join(out), count


def main() -> int:
    if len(sys.argv) < 2:
        print(__doc__)
        return 2
    for path in sys.argv[1:]:
        p = Path(path)
        text = p.read_text(encoding="utf-8")
        new, count = transform(text)
        if count == 0:
            print(f"{path}: 无 std::cout/cerr 语句，跳过")
            continue
        p.write_text(ensure_include(new), encoding="utf-8")
        print(f"{path}: 改写 {count} 处")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
