"""Python 侧日志 —— 与 C++ 侧 lpp 输出格式对齐。

## 为什么不是直接用 lpp 的 Python 包

lpp 的 Python 绑定（`python/lpp/`）依赖 `from ._lpp import`，而 `_lpp` 是
**nanobind 编译出来的 C++ 扩展**，需要 scikit-build-core + nanobind + CMake
才能构建。为一个纯 Python 的数据桥引入这套构建链，成本与收益不成比例。

所以本模块用标准库 `logging` **复刻 C++ 侧的格式**，而不是引入那个扩展。
与 `~/projects/slam_common/tools/lpp_log.py` 同源（那边是链路另一端的 SLAM
侧），**格式逐字符一致**，两侧日志混排时可以按时间/级别一起过滤。

## 对齐的格式

C++ 侧（`thirdparty/lpp/datatools_logging.hpp`，基于 lpp）：

```text
2026-09-26 01:03:11.007 INFO  [source] 打开 mcap: /data/a.mcap
2026-09-26 01:03:11.008 ERROR 绑定失败: Address already in use
```

Python 侧完全一致：

```text
2026-09-26 01:03:11.007 INFO  [zmq] 已发布 2003 帧
2026-09-26 01:03:11.008 ERROR 无法打开 bag
```

级别名与 lpp 保持一致（**注意宽度对齐**，这是混排时能一眼扫开的关键）：

| Python | 输出 | lpp |
|---|---|---|
| DEBUG | `DEBUG` | `D` |
| INFO | `INFO ` | `I` |
| WARNING | `WARN ` | `W` |
| ERROR | `ERROR` | `E` |
| CRITICAL | `FATAL` | `F` |

## 用法

```python
from datatools.lpp_log import get_logger
log = get_logger("zmq")

log.info("已发布 %d 帧", n)
log.warning("退化: dof=%.2f", dof)
log.error("无法打开 bag")
```

与 `print()` 相比的好处：级别可过滤（`LPP_LOG_LEVEL=WARNING`）、错误走 stderr、
时间戳自动带。

## 与 C++ 侧的唯一差异

C++ 侧 `minLevelFromEnv()` 读**同一个**环境变量、取值集合一致
（`DEBUG|INFO|WARN|WARNING|ERROR|FATAL` + 单字母 `D/I/W/E/F`，大小写不敏感）；
差异只在未设置时的默认值：

- Python 默认 **INFO**
- C++ 默认 **DEBUG**（不过滤）

C++ 侧逐帧的 `LOG(D, ...)` 调试输出若默认过滤会改变既有行为，理由见
`datatools_logging.hpp`。Python 侧默认 INFO 是因为库里 `log.debug` 多是
逐消息级别（每帧一条），默认全开会把正常输出淹掉。

## 同时写文件（tee）
##
## 终端照旧输出，另外把同样格式的一行追加写进文件。三种开法任一生效：
##
## ```bash
## LPP_LOG_FILE=/tmp/run.log python -m datatools ...     # 环境变量
## ```
##
## ```python
## from datatools.lpp_log import install
## install(log_file="/tmp/run.log")      # 追加（默认）
## ```
##
## 文件与终端的行**格式逐字符一致**（同一个 LppFormatter），所以
## `grep ERROR run.log` 和看终端得到同样的东西；`LPP_LOG_LEVEL` 过滤对
## 两处同时生效 —— 不会出现"终端没有但文件里有"的对不上。
##
## 与 C++ 侧 `thirdparty/lpp/datatools_logging.hpp` 读**同一个**环境变量
## `LPP_LOG_FILE`，所以一次导出就能让两侧的进程都落盘到同一个文件。
## 注意文件不区分 stdout/stderr：终端的分流是为了 `2>err.log` 现场单捞，
## 落盘时合并成一处更便于按时间排序回看。

## 什么时候不该用它

**CLI 的表格/列表输出不是日志**，应当继续用 `print()`。判断标准：这条信息是
"程序的结果"（用户要的数据）还是"程序的状态"（排障用的旁白）。`list` 命令
打出的 topic 表是前者，`[source] 打开 mcap` 是后者。
"""

from __future__ import annotations

import logging
import os
import sys
from typing import Optional

__all__ = ["get_logger", "LppFormatter", "install"]

# 级别名与 C++ 侧 lpp 对齐，宽度补到 5 字符（"INFO " 与 "WARN " 各带一个尾空格）
_LEVEL_NAMES = {
    logging.DEBUG: "DEBUG",
    logging.INFO: "INFO ",
    logging.WARNING: "WARN ",
    logging.ERROR: "ERROR",
    logging.CRITICAL: "FATAL",
}

# %(asctime)s 由 datefmt 给出到秒，毫秒用 %(msecs)03d 补在后面，
# 与 C++ 侧 "YYYY-MM-DD HH:MM:SS.mmm" 完全一致。
_FMT = "%(asctime)s.%(msecs)03d %(levelname)s %(message)s"
_DATEFMT = "%Y-%m-%d %H:%M:%S"


class LppFormatter(logging.Formatter):
    """把 Python 的 levelname 换成 lpp 的级别名（含宽度对齐）。"""

    def format(self, record: logging.LogRecord) -> str:
        # 不改 record 本身（会污染其它 handler），只替换本次输出
        record = logging.makeLogRecord(record.__dict__)
        record.levelname = _LEVEL_NAMES.get(record.levelno, record.levelname)
        return super().format(record)


def _root_level() -> int:
    """从环境变量读取级别，默认 INFO。

    LPP_LOG_LEVEL=DEBUG|INFO|WARN|ERROR|FATAL
    """
    name = os.environ.get("LPP_LOG_LEVEL", "INFO").strip().upper()
    return {
        "D": logging.DEBUG,
        "DEBUG": logging.DEBUG,
        "I": logging.INFO,
        "INFO": logging.INFO,
        "W": logging.WARNING,
        "WARN": logging.WARNING,
        "WARNING": logging.WARNING,
        "E": logging.ERROR,
        "ERROR": logging.ERROR,
        "F": logging.CRITICAL,
        "FATAL": logging.CRITICAL,
    }.get(name, logging.INFO)


def _log_file_from_env() -> str:
    """读 LPP_LOG_FILE（与 C++ 侧同一个环境变量）。未设置/只有空白 = ""（不写文件）。"""
    return os.environ.get("LPP_LOG_FILE", "").strip()


def install(level: Optional[int] = None, log_file: Optional[str] = None) -> None:
    """给 root logger 装上 lpp 格式的 handler。

    - INFO 及以下 → stdout
    - WARNING 及以上 → stderr（与 C++ 侧 "ERROR 及以上走 stderr" 略有差异：
      Python 侧把 WARNING 也放 stderr，因为 Python 生态惯例如此；ERROR 的分流
      行为与 C++ 一致）
    - 若指定/配置了日志文件，额外挂一个 FileHandler（追加模式）

    Args:
        level: root logger 级别；None = 读 `LPP_LOG_LEVEL`（默认 INFO）。
        log_file: 日志文件路径；None = 读 `LPP_LOG_FILE`；"" = 明确不写文件。
            文件打开失败不会抛异常（日志写不出来不该让程序起不来），只在
            stderr 打一条提示。
    """
    root = logging.getLogger()
    root.setLevel(level if level is not None else _root_level())
    # 重复调用时不要叠加 handler。必须 close()：FileHandler 持有文件描述符，
    # 只 removeHandler 会泄漏句柄（跑久了撞 ulimit -n）。
    for h in list(root.handlers):
        root.removeHandler(h)
        try:
            h.close()
        except Exception:  # noqa: BLE001 - 关不掉就算了，不能因此起不来
            pass

    fmt = LppFormatter(_FMT, datefmt=_DATEFMT)

    out = logging.StreamHandler(sys.stdout)
    out.setFormatter(fmt)
    out.setLevel(logging.DEBUG)
    out.addFilter(lambda r: r.levelno < logging.WARNING)
    root.addHandler(out)

    err = logging.StreamHandler(sys.stderr)
    err.setFormatter(fmt)
    err.setLevel(logging.WARNING)
    root.addHandler(err)

    path = _log_file_from_env() if log_file is None else log_file
    if path:
        try:
            fh = logging.FileHandler(path, mode="a", encoding="utf-8")
        except OSError as e:
            # 打不到日志文件也要让程序继续跑 —— 只是没文件而已
            print(f"无法打开日志文件 {path}: {e}", file=sys.stderr)
        else:
            fh.setFormatter(fmt)
            fh.setLevel(logging.DEBUG)
            root.addHandler(fh)


def get_logger(name: str = "datatools") -> logging.Logger:
    """取得一个按 lpp 格式输出的 logger。

    首次调用会自动 install()。模块名通常传 `[xxx]` 之外的短名，消息里再写
    前缀（如 `log.info("[zmq] ...")`），以与 C++ 侧保持同样的观感。
    """
    root = logging.getLogger()
    if not root.handlers:
        install()
    return logging.getLogger(name)


if __name__ == "__main__":
    # 自检：直接 `python -m datatools.lpp_log` 可看各级别的实际输出。
    # 不传 level，让 LPP_LOG_LEVEL 生效（便于验证过滤）：
    #   LPP_LOG_LEVEL=WARN python -m datatools.lpp_log
    install()
    log = get_logger("demo")
    log.debug("debug 消息")
    log.info("[source] 打开 mcap")
    log.warning("退化: dof=%.2f", 3.2)
    log.error("初始化失败: %s", "boom")
    log.critical("致命: %s", "fatal")
