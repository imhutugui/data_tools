/**
 * @file datatools_logging.hpp
 * @brief data_tools 统一日志入口（C++ 侧）
 *
 * ## 为什么引入 lpp
 *
 * 本项目此前 C++ 侧没有日志规范：`datatools_cpp` 库本体**一行日志都不打**
 * （排障只能靠外部现象猜），examples/tests 里则是 `std::cout` 与 `std::cerr`
 * 混用，级别靠手写前缀表达，没有时间戳，错误与警告的分流全凭自觉。
 * `tf2_zmq` 的 `buffer_core.cpp` 同样在库代码里直接 `std::cout`。
 * 结果是**日志无法过滤、无法按时间定位**。
 *
 * 现在统一走 lpp（Log++，ETHZ ASL，BSD-3，header-only，见本目录 `log++.h`）：
 *
 * ```cpp
 * #include "datatools_logging.hpp"
 * datatools::logging::install();      // 一般不用手动调，见下方"自动安装"
 *
 * LOG(I, "[source] 打开 mcap: " << path);
 * LOG(W, "帧序回退: seq " << prev << " -> " << cur);
 * LOG(E, "绑定失败: " << what);
 * ```
 *
 * 严重程度：`D` debug / `I` info / `W` warn / `E` error / `F` fatal。
 *
 * ## 与 slam_common 的格式对齐
 *
 * 本项目与 `~/projects/slam_common` 是同一条链路上的两端（那边出 SLAM 结果、
 * 这边供数据），日志经常要放在一起看，所以**格式逐字符对齐**：
 *
 * ```text
 * 2026-09-24 01:45:12.345 INFO  [comm] 收到 pause
 * 2026-09-26 01:03:11.007 ERROR 绑定失败: Address already in use
 * ```
 *
 * 即：`YYYY-MM-DD HH:MM:SS.mmm` + 空格 + 5 字符级别名（`INFO ` / `WARN `
 * 各带一个尾空格，为了混排时一眼扫开）+ 空格 + 消息。
 * Python 侧 `datatools/lpp_log.py` 输出完全相同的格式。
 *
 * ## 同时写文件（tee）
 *
 * lpp 上游**没有**文件输出能力，也没有 tee / 多 sink 概念（详见 FileSink
 * 注释）。这里补齐：终端照旧输出，同时把同一行追加写进文件。三种开法，
 * 任一生效：
 *
 * ```cpp
 * // 1) 环境变量（最省事，不用改代码）
 * //    LPP_LOG_FILE=/tmp/run.log ./your_program
 *
 * // 2) 显式调用（要在日志产生前，比如 main() 开头）
 * datatools::logging::openLogFile("/tmp/run.log");   // 追加
 * datatools::logging::openLogFile("/tmp/run.log", false);  // 覆盖
 *
 * // 3) install 参数
 * datatools::logging::install(true, "/tmp/run.log");
 * ```
 *
 * 文件与终端的行**格式逐字符一致**，所以 `grep ERROR run.log` 与看终端得
 * 到同样的东西；级别过滤（`LPP_LOG_LEVEL`）对两处同时生效。
 *
 * 注意：**不逐条 flush**（热路径每次 flush 会明显拖慢），进程崩溃时可能
 * 丢失最后几条。关键节点（如退出前、长任务告一段落）手动
 * `datatools::logging::flushLogFile()`。
 *
 * ## 本项目定制的三件事
 *
 * lpp 的 `MODE_LPP` 默认只输出 `INFO  <msg>`，**没有时间戳**。这里用
 * `setLoggingFunction()` 补上：
 *
 * 1. **时间戳**（回放几百秒的数据时，没有时间戳就答不出"卡在第几帧"）；
 * 2. **ERROR / FATAL 走 stderr**，其余走 stdout —— 这样 `2>err.log` 就能
 *    单独看错误，不必在一屏正常输出里捞；
 * 3. **`LPP_LOG_LEVEL` 级别过滤**（详见 `minLevelFromEnv()`），与 Python 侧
 *    `datatools/lpp_log.py::_root_level()` 读**同一个**环境变量。
 *
 * ## 使用注意
 *
 * 1. `LOG(I, ...)` 里用 `<<` 串接，与 `std::cout` 习惯一致，改造成本低：
 *    `std::cout << "x=" << x << "\n"` → `LOG(I, "x=" << x)`。
 * 2. 本头**只能**被链接了 lpp include 路径的 target 使用（xmake 里
 *    `add_includedirs("thirdparty/lpp")` + `add_defines("MODE_LPP")`）。
 * 3. 不要在头文件里用 LOG 做高频输出 —— 与 std::cout 一样，锁与格式化都有
 *    成本，热路径（每帧回调）应当自行节流。
 * 4. **不要在本项目里再引入 glog 的 `LOG(INFO)` 语法**。lpp 的 `LOG` 是靠
 *    参数个数重载的宏，`MODE_GLOG` 下 `LOG(INFO)` 会走 glog 分支；两边同时
 *    存在时语义会打架。这也是 `standalone_odometry`（深度使用 glog）
 *    暂不接入 lpp 的原因。
 * 5. 模块前缀写在消息里，如 `LOG(I, "[ws] 客户端已连接")`，与 slam_common
 *    的 `[comm]` 习惯一致；`get_logger()` 不接受前缀参数。
 */

#pragma once

// Windows 兼容（文件级防护，理由同 log++.h 顶部注释）：本文件自己也用
// ERROR 作枚举常量名（SE::ERROR / BaseSeverity::ERROR），include 本头前若
// 已链入 windows.h（wingdi.h 的 #define ERROR 0），使用处会报 C2589。
#ifdef _WIN32
#pragma push_macro("ERROR")
#pragma push_macro("DEBUG")
#pragma push_macro("WARNING")
#undef ERROR
#undef DEBUG
#undef WARNING
#endif

#include <log++.h>   // NOLINT (thirdparty/lpp)

#include <algorithm>
#include <cctype>
#include <chrono>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace datatools {
namespace logging {

/// 一次日志事件（供 sink / 测试使用，字段与输出行一一对应）。
struct LogEvent {
  std::string timestamp;  ///< "YYYY-MM-DD HH:MM:SS.mmm"（23 字符）
  std::string level;      ///< DEBUG / INFO / WARN / ERROR / FATAL
  std::string message;
  std::string stream;     ///< "stdout" / "stderr"
};

using LogSink = std::function<void(const LogEvent&)>;
using LogSinkId = std::uint64_t;

struct LogSinkRegistration {
  LogSinkId id{0};
  LogSink sink;
};

inline std::mutex& logSinkMutex() {
  static std::mutex mutex;
  return mutex;
}

inline std::vector<LogSinkRegistration>& logSinks() {
  static std::vector<LogSinkRegistration> sinks;
  return sinks;
}

inline LogSinkId& nextLogSinkId() {
  static LogSinkId id = 1;
  return id;
}

/// 注册一个旁路观察者（测试里用来断言级别/分流，不影响输出）。返回 0 表示失败。
inline LogSinkId addLogSink(LogSink sink) {
  if (!sink) return 0;
  std::lock_guard<std::mutex> lock(logSinkMutex());
  const LogSinkId id = nextLogSinkId()++;
  logSinks().push_back(LogSinkRegistration{id, std::move(sink)});
  return id;
}

inline void removeLogSink(LogSinkId id) {
  if (id == 0) return;
  std::lock_guard<std::mutex> lock(logSinkMutex());
  auto& sinks = logSinks();
  sinks.erase(std::remove_if(sinks.begin(), sinks.end(),
                             [id](const LogSinkRegistration& item) {
                               return item.id == id;
                             }),
              sinks.end());
}

inline void dispatchLogSinks(const LogEvent& event) {
  // 先拷一份再派发：sink 内部可能注销自己，直接遍历会迭代器失效。
  std::vector<LogSink> sinks;
  {
    std::lock_guard<std::mutex> lock(logSinkMutex());
    sinks.reserve(logSinks().size());
    for (const auto& item : logSinks()) sinks.push_back(item.sink);
  }
  for (const auto& sink : sinks) {
    try {
      sink(event);
    } catch (...) {
      // 日志旁路不能反过来把业务搞崩
    }
  }
}

/// 日志文件 sink —— 终端照旧输出，同时把同一行追加写进指定文件。
///
/// ## 为什么 lpp 没有、而我们得自己加
///
/// lpp 上游唯一的输出扩展点是 `lpp::internal::Logging::setLoggingFunction()`：
/// 它是**覆盖式赋值**（不是 add），一个进程只能装一个 callback，默认实现只
/// 往 `std::cout` 打。上游既没有 tee，也没有文件 sink，更没有按大小滚动。
/// `MODE_SYSD` 那条路走的是 systemd journald（只有 Linux 有），跟"写到我
/// 指定的文件"不是一回事 —— 排查现场常常得把日志拷走，journald 拷不走。
///
/// 所以这里做成旁路：install() 的 callback 拼好行之后，既写终端又写文件。
/// **没有**用 `addLogSink()` 实现 —— 那是给测试观察用的，sink 里抛异常会被
/// 吞掉，文件写失败就没人知道了。
///
/// ## 线程安全
///
/// `write()` 内部加锁，因此**文件里不会出现两行交错**。这顺带绕开了终端侧
/// 的既有问题：终端输出是多个 `<<`，跨线程不保证整行原子（log++.h 的行为），
/// 并发日志在屏幕上仍可能串行错位 —— 要查并发问题，以文件为准。
class FileSink {
 public:
  static FileSink& instance() {
    static FileSink sink;  // C++11 起：局部静态初始化线程安全
    return sink;
  }

  /// 打开日志文件，成功返回 true。
  ///
  /// 同一路径重复调用视为**幂等成功**：本头有"每个翻译单元自动安装"的机制，
  /// install() 会在每个 .cpp 里各跑一次，不能因此开出一堆句柄。
  ///
  /// @param append true = 追加（默认，多次运行能连着看）；false = 覆盖重写
  bool open(const std::string& path, bool append = true) {
    if (path.empty()) return false;
    std::lock_guard<std::mutex> lock(mutex_);
    if (opened_ && path_ == path) return true;

    std::ofstream file(path, append ? (std::ios::out | std::ios::app)
                                    : (std::ios::out | std::ios::trunc));
    if (!file.is_open()) return false;
    if (os_.is_open()) os_.close();  // 换目标文件：先关掉旧的
    os_ = std::move(file);
    path_ = path;
    opened_ = true;
    return true;
  }

  /// 追加一行（不含换行符）。未打开时静默忽略 —— 日志写不出来不该把业务搞崩。
  void write(const std::string& line) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!os_.is_open()) return;
    os_ << line << '\n';  // 不用 std::endl：避免逐条 flush
  }

  void flush() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (os_.is_open()) os_.flush();
  }

  void close() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (os_.is_open()) {
      os_.flush();
      os_.close();
    }
    opened_ = false;
  }

  bool isOpen() {
    std::lock_guard<std::mutex> lock(mutex_);
    return os_.is_open();
  }

  std::string path() {
    std::lock_guard<std::mutex> lock(mutex_);
    return path_;
  }

 private:
  FileSink() = default;
  ~FileSink() {
    // 正常退出时保证落盘（崩溃时救不回来，见文件头"注意"）
    if (os_.is_open()) {
      os_.flush();
      os_.close();
    }
  }
  FileSink(const FileSink&) = delete;
  FileSink& operator=(const FileSink&) = delete;

  std::mutex mutex_;
  std::ofstream os_;
  std::string path_;
  bool opened_ = false;
};

/// `LPP_LOG_FILE` —— 与 Python 侧 `datatools/lpp_log.py` 读**同一个**环境变量。
/// 未设置或只有空白 = 不写文件。
inline std::string logFileFromEnv() {
  const char* raw = std::getenv("LPP_LOG_FILE");
  if (raw == nullptr) return {};
  std::string v(raw);
  const auto not_space = [](unsigned char c) { return !std::isspace(c); };
  v.erase(v.begin(), std::find_if(v.begin(), v.end(), not_space));
  v.erase(std::find_if(v.rbegin(), v.rend(), not_space).base(), v.end());
  return v;
}

/// @brief 打开日志文件（追加/覆盖）。见 FileSink::open()。
inline bool openLogFile(const std::string& path, bool append = true) {
  return FileSink::instance().open(path, append);
}
/// 把缓冲里的日志刷到磁盘。见文件头"注意"：默认不逐条 flush。
inline void flushLogFile() { FileSink::instance().flush(); }
inline void closeLogFile() { FileSink::instance().close(); }
inline std::string logFilePath() { return FileSink::instance().path(); }

inline std::string formatLogTimestamp() {
  const auto now = std::chrono::system_clock::now();
  const std::time_t t = std::chrono::system_clock::to_time_t(now);
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                      now.time_since_epoch()) %
                  1000;
  std::tm tm{};
#if defined(_WIN32)
  localtime_s(&tm, &t);
#else
  localtime_r(&t, &tm);
#endif

  std::ostringstream oss;
  oss << std::put_time(&tm, "%Y-%m-%d %H:%M:%S") << '.' << std::setfill('0')
      << std::setw(3) << ms.count();
  return oss.str();
}

/// 解析环境变量 `LPP_LOG_LEVEL`，返回**最低输出级别**（低于它的 LOG 不写出）。
///
/// 取值与 Python 侧 `datatools/lpp_log.py::_root_level()` 对齐：
/// `DEBUG|INFO|WARN|WARNING|ERROR|FATAL`，大小写不敏感，也认 lpp 习惯的
/// 单字母 `D|I|W|E|F`。
///
/// - **未设置 → DEBUG（不过滤）**。与 Python 侧默认 INFO 不同：C++ 侧逐帧
///   的 `LOG(D, ...)` 调试输出，默认过滤会把它们藏掉，改变既有行为。
/// - 无法识别 → 同未设置（拿不准时宁可多打，不静默吞日志）。
///
/// 过滤发生在输出端：`LOG(D, ...)` 的消息仍会被拼装一遍，只是不写出 ——
/// 热路径该节流的仍要自己节流（见文件头使用注意 3）。
inline lpp::internal::BaseSeverity minLevelFromEnv() {
  const char* raw = std::getenv("LPP_LOG_LEVEL");
  if (raw == nullptr) return lpp::internal::BaseSeverity::DEBUG;

  std::string v(raw);
  const auto not_space = [](unsigned char c) { return !std::isspace(c); };
  v.erase(v.begin(), std::find_if(v.begin(), v.end(), not_space));
  v.erase(std::find_if(v.rbegin(), v.rend(), not_space).base(), v.end());
  std::transform(v.begin(), v.end(), v.begin(), [](unsigned char c) {
    return static_cast<char>(std::toupper(c));
  });

  using SE = lpp::internal::BaseSeverity;
  if (v == "D" || v == "DEBUG") return SE::DEBUG;
  if (v == "I" || v == "INFO") return SE::INFO;
  if (v == "W" || v == "WARN" || v == "WARNING") return SE::WARN;
  if (v == "E" || v == "ERROR") return SE::ERROR;
  if (v == "F" || v == "FATAL") return SE::FATAL;
  return SE::DEBUG;
}

/// printf 风格格式化，返回 std::string（供 LOGF / 需要拼接后一次性打出的场景）。
///
/// 为什么需要它：本项目的 examples/tests 历史上有 100+ 处 `std::printf`，
/// 其中带 `%.1f` / `%.6f` / `%zu` 这类精度与宽度限定。若机械改写成
/// `LOG(I, "x=" << x)`，**浮点精度会被静默改变**（`%.1f` 的 3.2 变成
/// 默认的 3.200000），这是排障时最难发现的一类回归。用 format() 可以把
/// 格式串与参数原封不动搬过来，输出消息逐字符保持原样。
///
/// GCC/Clang 下带 `format(printf, 1, 2)` 属性，写错参数类型会在**编译期**
/// 报 -Wformat（例如把 std::string 直接传给 %s）。MSVC 没有这个属性，
/// 靠人工保证 —— 传 std::string 记得 .c_str()。
inline std::string format(const char* fmt, ...)
#if defined(__GNUC__) || defined(__clang__)
    __attribute__((format(printf, 1, 2)))
#endif
    ;

inline std::string format(const char* fmt, ...) {
  std::va_list ap;
  va_start(ap, fmt);
  const int n = std::vsnprintf(nullptr, 0, fmt, ap);
  va_end(ap);
  if (n < 0) return std::string(fmt);

  std::string out(static_cast<std::size_t>(n) + 1, '\0');
  va_start(ap, fmt);
  std::vsnprintf(out.data(), out.size(), fmt, ap);
  va_end(ap);
  out.resize(static_cast<std::size_t>(n));
  return out;
}

/// 安装项目统一的日志格式。进程启动时调用一次即可（重复调用是幂等的）。
/// 每次调用都会**重新读取** `LPP_LOG_LEVEL`，因此 setenv 之后再调一次即生效。
///
/// @param use_stderr_for_error  ERROR / FATAL 是否输出到 stderr（便于重定向分流）
/// @param log_file              日志文件路径；留空则读 `LPP_LOG_FILE`；
///                              两者都为空 = 只写终端。详见文件头"同时写文件"。
inline void install(bool use_stderr_for_error = true,
                    const std::string& log_file = "") {
  const lpp::internal::BaseSeverity min_level = minLevelFromEnv();

  const std::string want_file = log_file.empty() ? logFileFromEnv() : log_file;
  if (!want_file.empty() && !FileSink::instance().open(want_file)) {
    // 打开失败只在第一次报一次：每 TU 自动安装会让 install() 跑 N 遍，
    // 不加这个闸门的话启动时会刷 N 条同样的警告。
    static bool warned = false;
    if (!warned) {
      warned = true;
      std::cerr << formatLogTimestamp()
                << " WARN  无法打开日志文件: " << want_file << std::endl;
    }
  }

  lpp::internal::logging.setLoggingFunction(
      [use_stderr_for_error, min_level](lpp::internal::BaseSeverity severity,
                                        const std::string& msg) {
        if (severity < min_level) return;
        std::string level = "DEBUG";
        std::string stream = "stdout";
        const char* display_level = "DEBUG";
        bool to_err = false;
        switch (severity) {
          case lpp::internal::BaseSeverity::DEBUG:
            break;
          case lpp::internal::BaseSeverity::INFO:
            level = "INFO";
            display_level = "INFO ";
            break;
          case lpp::internal::BaseSeverity::WARN:
            level = "WARN";
            display_level = "WARN ";
            break;
          case lpp::internal::BaseSeverity::ERROR:
            level = "ERROR";
            display_level = "ERROR";
            to_err = true;
            break;
          case lpp::internal::BaseSeverity::FATAL:
            level = "FATAL";
            display_level = "FATAL";
            to_err = true;
            break;
        }
        if (to_err && use_stderr_for_error) stream = "stderr";

        const std::string timestamp = formatLogTimestamp();
        dispatchLogSinks(LogEvent{timestamp, level, msg, stream});

        std::string line = timestamp;
        line += ' ';
        line += display_level;
        line += ' ';
        line += msg;

        // 终端与文件写**同一行**，格式不可能漂移；级别过滤在上面已做，
        // 所以文件里不会出现"终端没有但文件里有"这种对不上的情况。
        FileSink::instance().write(line);

        auto& out = (to_err && use_stderr_for_error) ? std::cerr : std::cout;
        out << line << std::endl;
      });
}

}  // namespace logging
}  // namespace datatools

/// printf 风格打日志。与 `LOG` 的区别只是消息部分用格式化串：
///     LOGF(I, "已发布 %d/%d 帧", i, total);
///     LOGF(E, "绑定失败: %s", what.c_str());
///
/// 迁移既有 `std::printf("...\n", a, b)` 时用它最省事：去掉末尾 `\n`
/// （LOG 自带换行）、`printf` 换成 `LOGF` 即可，输出消息与原来完全一致。
///
/// 历史注记（2026-09-26）：早先版本经 LOG 的变参派发转发
/// （LOGF(...) → LOG(severity, format(...))），但 MSVC 2026 的传统预处理器
/// 在「变参宏套变参宏」时会把内层 __VA_ARGS__ 粘成单个实参，导致 LPP_VA_SIZE
/// 计数错误、派发到 LOG_1（C4002/C2838/C2086，实测 examples/*.cpp 全线报错；
/// 普通两参 LOG 不受影响，GCC 11 也正常）。改为直接路由到 LOG_2
/// （MODE_LPP 下就是“级别 + 消息”形态），绕开派发宏。
#define LOGF(severity, ...) \
  LOG_2(severity, datatools::logging::format(__VA_ARGS__))

// ───────────────────────────────────────────────────────────────
//  每个翻译单元自动安装
//
//  为什么需要这一步：本项目 C++ 侧是**库**（datatools_cpp / tf2_zmq），
//  没有单一的 main() 可供调用 install()，而上游 lpp 把 logging 实例声明为
//      inline static Logging logging;      (log++.h)
//  在**命名空间作用域**里 static 胜出 —— 即内部链接，每个翻译单元各有一份
//  副本。于是在某一个 .cpp 里调用 install() 只会改到那一个 .cpp 自己的实例，
//  其它 .cpp 照旧输出 lpp 默认的、没有时间戳的格式（同一个进程里两种格式
//  并存，排查时极具误导性）。
//
//  本目录的 log++.h 已去掉 static（见 README），但为防后续有人直接从上游
//  覆盖这个文件导致改动丢失，这里仍保留每 TU 安装：匿名 namespace 在每个
//  TU 各自一份，正好保证 include 了本头的每个 .cpp 都装上同一套格式。
//  install() 只是赋一个 std::function，幂等且开销可忽略。
//
//  库的使用方若想完全自控，定义 DATATOOLS_NO_AUTO_LOGGING_INSTALL 即可关闭。
// ───────────────────────────────────────────────────────────────
#ifndef DATATOOLS_NO_AUTO_LOGGING_INSTALL
namespace datatools_logging_autoinstall {
struct Installer {
  Installer() { datatools::logging::install(); }
};
// 用类而不是 bool 常量：const bool 一旦被编译器判定为"未使用"，其初始化
// 可能被整体优化掉（slam_common 实测过，日志格式就没装上）。非 POD 静态
// 对象的构造是必然执行的。
[[maybe_unused]] static const Installer kInstaller;
}  // namespace datatools_logging_autoinstall
#endif

#ifdef _WIN32
#pragma pop_macro("ERROR")
#pragma pop_macro("DEBUG")
#pragma pop_macro("WARNING")
#endif
