// datatools_cpp — 统一日志（lpp）格式自检
//
// 为什么要给日志写测试：日志格式是排障的依据。时间戳缺失、级别写错、
// 错误没走 stderr，这些错误**在编译时全都看不出来**，只有线上排查时才会咬人。
// 兄弟项目 slam_common（链路另一端的 SLAM 侧）也有同名的 tests/test_logging.cpp，
// 两边格式必须逐字符一致，否则混排日志没法按时间排序。
//
// 本测试自己检查五件事：
//   1. 输出行是 "YYYY-MM-DD HH:MM:SS.mmm LEVEL  消息"，级别名宽度对齐；
//   2. ERROR/FATAL 走 stderr、DEBUG/INFO/WARN 走 stdout（可 2>err.log 单独捞）；
//   3. `<<` 串接与 std::cout 习惯一致（改造时可直接平移）；
//   4. LOGF 的 printf 格式串被**原样保留**（`%.1f` 的 3.25 必须还是 3.2，
//      这是当初没改成流式 `<<` 的唯一理由，得有测试钉住）；
//   5. LPP_LOG_LEVEL 过滤生效，取值集合与 Python 侧 datatools/lpp_log.py 对齐
//      （含单字母 D/I/W/E/F 与"未设置 = 不过滤"）。
//   6. 文件 sink：终端照旧输出，同时把**同一行**写进文件（格式不漂移）。
//
// 不测 FATAL：lpp 的 FATAL 语义是终止进程，不适合放进测试。

#include "datatools_logging.hpp"

#include <atomic>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#if defined(_WIN32)
#include <cstdlib>  // _putenv_s
#else
#include <cstdlib>  // setenv / unsetenv
#endif

namespace {

int g_failed = 0;
int g_total = 0;

void check(bool ok, const std::string& what) {
  ++g_total;
  if (!ok) {
    ++g_failed;
    LOGF(E, "  FAIL: %s", what.c_str());
  }
}

void set_env(const char* name, const char* value) {
#if defined(_WIN32)
  _putenv_s(name, value);
#else
  setenv(name, value, 1);
#endif
}

void clear_env(const char* name) {
#if defined(_WIN32)
  _putenv_s(name, "");
#else
  unsetenv(name);
#endif
}

/// 期望: "YYYY-MM-DD HH:MM:SS.mmm LEVEL ..."，级别从第 24 个字符开始。
bool lineMatches(const std::string& line, const char* level) {
  if (line.size() < 24 + std::string(level).size()) return false;
  const bool digits =
      std::isdigit(static_cast<unsigned char>(line[0])) &&
      std::isdigit(static_cast<unsigned char>(line[1])) &&
      std::isdigit(static_cast<unsigned char>(line[2])) &&
      std::isdigit(static_cast<unsigned char>(line[3])) && line[4] == '-' &&
      line[7] == '-' && line[10] == ' ' && line[13] == ':' &&
      line[16] == ':' && line[19] == '.';
  if (!digits) return false;
  return line.compare(24, std::string(level).size(), level) == 0;
}

/// 把 std::cout / std::cerr 的 rdbuf 换成 stringstream，抓到实际输出行。
///
/// 为什么不用 freopen/pipe：install() 的 lambda 直接写 std::cout 这个**对象**，
/// 换它的 rdbuf 就能接到，跨平台且不碰文件描述符。
struct Capture {
  std::ostringstream out;
  std::ostringstream err;
  std::streambuf* old_out = nullptr;
  std::streambuf* old_err = nullptr;

  void begin() {
    old_out = std::cout.rdbuf(out.rdbuf());
    old_err = std::cerr.rdbuf(err.rdbuf());
  }
  void end() {
    std::cout.rdbuf(old_out);
    std::cerr.rdbuf(old_err);
  }
  std::vector<std::string> outLines() const { return split(out.str()); }
  std::vector<std::string> errLines() const { return split(err.str()); }

 private:
  static std::vector<std::string> split(const std::string& s) {
    std::vector<std::string> lines;
    std::istringstream is(s);
    std::string line;
    while (std::getline(is, line))
      if (!line.empty()) lines.push_back(line);
    return lines;
  }
};

void test_basic_format() {
  datatools::logging::install();
  Capture cap;
  cap.begin();
  LOG(D, "[test] debug");
  LOG(I, "[test] info");
  LOG(W, "[test] warn");
  LOG(E, "[test] error");
  cap.end();

  const auto outs = cap.outLines();
  const auto errs = cap.errLines();

  // 1. DEBUG/INFO/WARN → stdout，ERROR → stderr
  check(outs.size() == 3, "stdout 应有 3 行 (D/I/W)");
  check(errs.size() == 1, "stderr 应有 1 行 (E)");
  if (outs.size() != 3 || errs.size() != 1) {
    LOGF(W, "  stdout=%zu stderr=%zu 行", outs.size(), errs.size());
    return;
  }

  // 2. 行格式 + 级别名宽度对齐（"INFO " / "WARN " 各带一个尾空格，
  //    所以消息前是两个空格）
  check(lineMatches(outs[0], "DEBUG"), "DEBUG 行格式");
  check(lineMatches(outs[1], "INFO "), "INFO 行格式（含尾空格对齐）");
  check(lineMatches(outs[2], "WARN "), "WARN 行格式（含尾空格对齐）");
  check(lineMatches(errs[0], "ERROR"), "ERROR 行格式");

  // 3. 消息内容没被吃掉
  check(outs[1].find("[test] info") != std::string::npos, "INFO 消息内容完整");
}

void test_stream_syntax() {
  // `<<` 串接必须与 std::cout 习惯一致，否则改造旧代码时容易改错
  datatools::logging::install();
  Capture cap;
  cap.begin();
  LOG(I, "[test] x=" << 42 << " y=" << 3.5);
  cap.end();
  const auto outs = cap.outLines();
  check(outs.size() == 1, "流式 LOG 产生 1 行");
  if (outs.size() == 1) {
    check(outs[0].find("x=42 y=3.5") != std::string::npos,
          "<< 串接结果正确: " + outs[0]);
  }
}

void test_logf_keeps_printf_precision() {
  // 这是 LOGF 存在的理由：%.1f 必须保留，不能退化成默认精度的 3.250000
  datatools::logging::install();
  Capture cap;
  cap.begin();
  LOGF(I, "[test] v=%.1f n=%zu", 3.25, static_cast<std::size_t>(9));
  cap.end();
  const auto outs = cap.outLines();
  check(outs.size() == 1, "LOGF 产生 1 行");
  if (outs.size() == 1) {
    check(outs[0].find("v=3.2 ") != std::string::npos ||
              outs[0].find("v=3.2") != std::string::npos,
          "%.1f 精度保留: " + outs[0]);
    check(outs[0].find("3.250000") == std::string::npos,
          "%.1f 未退化成默认精度: " + outs[0]);
    check(outs[0].find("n=9") != std::string::npos, "%zu 正确: " + outs[0]);
  }
}

void test_sink() {
  datatools::logging::install();

  std::vector<datatools::logging::LogEvent> events;
  const auto id = datatools::logging::addLogSink(
      [&events](const datatools::logging::LogEvent& e) { events.push_back(e); });
  check(id != 0, "addLogSink 返回非 0");

  LOG(I, "sink 事件");
  const bool got = events.size() == 1 && events[0].level == "INFO" &&
                   events[0].stream == "stdout" &&
                   events[0].message == "sink 事件" &&
                   events[0].timestamp.size() == 23;
  check(got, "sink 收到结构化事件（级别/流/消息/时间戳齐全）");

  LOG(E, "sink 错误事件");
  check(events.size() == 2 && events.back().level == "ERROR" &&
            events.back().stream == "stderr",
        "ERROR 事件的 stream 字段为 stderr");

  datatools::logging::removeLogSink(id);
  const std::size_t after = events.size();
  LOG(I, "注销后不应再收到");
  check(events.size() == after, "removeLogSink 后不再派发");
}

void test_concurrent_sinks() {
  // 真实场景：回放线程 + WS io 线程 + 控制线程同时打日志。
  // dispatchLogSinks 若在持有锁时派发、或注销时与派发竞态，这里会崩。
  datatools::logging::install();
  std::atomic<int> count{0};
  const auto cid = datatools::logging::addLogSink(
      [&count](const datatools::logging::LogEvent&) {
        count.fetch_add(1, std::memory_order_relaxed);
      });

  // 注意：这里只断言"事件不丢"，不断言"整行不交错" —— lpp 的一次 LOG 是
  // 多个 `<<` 落到 std::cout，跨线程不保证整行原子（slam_common 同样如此）。
  // 真要彻底不交错得在 install() 里加互斥，代价是热路径上每条日志都加锁；
  // 这里保持与兄弟项目一致，把代价和现象都写清楚，别让人误以为是 bug。
  constexpr int kThreads = 4;
  constexpr int kPerThread = 50;
  {
    std::vector<std::thread> workers;
    for (int t = 0; t < kThreads; ++t) {
      workers.emplace_back([t, kPerThread] {
        for (int i = 0; i < kPerThread; ++i) LOGF(I, "t%d i%d", t, i);
      });
    }
    for (auto& w : workers) w.join();
  }
  check(count.load() == kThreads * kPerThread,
        "并发日志事件不丢: " + std::to_string(count.load()) + "/" +
            std::to_string(kThreads * kPerThread));
  datatools::logging::removeLogSink(cid);
}

void test_env_filter() {
  // 未设置 = 不过滤（C++ 侧默认 DEBUG，与 Python 侧默认 INFO 不同，别搞混）
  clear_env("LPP_LOG_LEVEL");
  {
    datatools::logging::install();
    Capture cap;
    cap.begin();
    LOG(D, "d");
    LOG(I, "i");
    LOG(W, "w");
    LOG(E, "e");
    cap.end();
    check(cap.outLines().size() + cap.errLines().size() == 4,
          "未设置 LPP_LOG_LEVEL 时不过滤（4 行）");
  }

  struct Case {
    const char* value;
    std::size_t expected;
  };
  const Case cases[] = {
      {"DEBUG", 4}, {"INFO", 3}, {"WARN", 2}, {"E", 1},
      {"warn", 2},  {"FATAL", 0}, {" nonsense ", 4},
  };
  for (const auto& c : cases) {
    set_env("LPP_LOG_LEVEL", c.value);
    datatools::logging::install();
    Capture cap;
    cap.begin();
    LOG(D, "d");
    LOG(I, "i");
    LOG(W, "w");
    LOG(E, "e");
    cap.end();
    const std::size_t got = cap.outLines().size() + cap.errLines().size();
    check(got == c.expected, std::string("LPP_LOG_LEVEL=") + c.value + " -> " +
                                 std::to_string(c.expected) + " 行，实际 " +
                                 std::to_string(got));
  }

  clear_env("LPP_LOG_LEVEL");
  datatools::logging::install();  // 还原，免得影响后续
}

/// 文件 sink（tee）：终端照旧，同时把同一行写进文件。
///
/// 只测 `openLogFile()` / `install(, path)` 两条入口。`LPP_LOG_FILE` 那条路
/// 在**静态初始化期**就被消费掉了（本头有每 TU 自动安装机制），进程内再
/// setenv 已经来不及，所以这里只验 `logFileFromEnv()` 的解析；端到端靠
/// 手动跑 `LPP_LOG_FILE=/tmp/x.log ./bin` 确认。
void test_file_sink() {
  const std::string path =
      (std::filesystem::temp_directory_path() / "dt_logging_file_sink.log")
          .string();
  std::error_code ec;
  std::filesystem::remove(path, ec);

  check(datatools::logging::openLogFile(path, false),
        "openLogFile 打开成功（覆盖模式）");
  check(datatools::logging::logFilePath() == path, "logFilePath 回读一致");
  check(datatools::logging::FileSink::instance().isOpen(), "FileSink 已打开");

  std::vector<std::string> outs, errs;
  {
    Capture cap;
    cap.begin();
    LOG(I, "[test] 落文件的信息");
    LOG(E, "[test] 落文件的错误");
    cap.end();
    outs = cap.outLines();
    errs = cap.errLines();
  }
  check(outs.size() == 1 && errs.size() == 1,
        "终端输出不受文件 sink 影响（stdout/stderr 各 1 行）");

  // 幂等：每 TU 自动安装会让 install() 跑很多次，同路径重复 open 不能重开
  check(datatools::logging::openLogFile(path, false),
        "同路径重复 open 幂等成功（不能截断已有内容）");

  datatools::logging::flushLogFile();

  std::ifstream in(path);
  std::vector<std::string> lines;
  std::string line;
  while (std::getline(in, line)) {
    if (!line.empty()) lines.push_back(line);
  }
  in.close();

  check(lines.size() == 2, "文件里有 2 行");
  if (lines.size() == 2) {
    check(lineMatches(lines[0], "INFO "), "文件行格式与终端一致 (INFO )");
    check(lineMatches(lines[1], "ERROR"), "文件行格式与终端一致 (ERROR)");
    check(lines[0].find("[test] 落文件的信息") != std::string::npos,
          "文件内容含完整消息");
    if (!outs.empty()) {
      check(outs[0] == lines[0], "终端行与文件行逐字符相同（格式不会漂移）");
    }
  }

  {
    Capture cap;
    cap.begin();
    LOG(I, "[test] 追加的第二条");
    cap.end();
  }
  datatools::logging::flushLogFile();
  std::ifstream in2(path);
  std::size_t n = 0;
  std::string l;
  while (std::getline(in2, l)) {
    if (!l.empty()) ++n;
  }
  check(n == 3, "追加模式：再打一条后共 3 行（不是被覆盖成 1 行）");

  // 并发：终端侧是多个 `<<`，跨线程**不保证整行原子**（上面
  // test_concurrent_sinks 的输出里能看到两行粘在一起）。文件 sink 内部加锁，
  // 每一行都必须完整 —— 这正是"查并发问题以文件为准"的依据。
  //
  // 这里**不能**用 Capture 静音：Capture 把 rdbuf 换成 ostringstream，而
  // ostringstream 本身不是线程安全的，多线程同时写会直接 abort（实测 SIGABRT）。
  // 所以让这 200 行进真实 stdout，代价只是测试输出长一点。
  {
    std::vector<std::thread> workers;
    for (int t = 0; t < 4; ++t) {
      workers.emplace_back([t] {
        for (int i = 0; i < 50; ++i) LOGF(I, "[t%d] i%d", t, i);
      });
    }
    for (auto& w : workers) w.join();
  }
  datatools::logging::flushLogFile();

  std::ifstream in3(path);
  std::vector<std::string> all;
  std::string l3;
  while (std::getline(in3, l3)) {
    if (!l3.empty()) all.push_back(l3);
  }
  check(all.size() == 3 + 200, "并发 200 条全部落文件（无丢失）");
  std::size_t bad = 0;
  for (const auto& s : all) {
    bool ok = false;
    for (const char* lv : {"DEBUG", "INFO ", "WARN ", "ERROR", "FATAL"}) {
      if (lineMatches(s, lv)) { ok = true; break; }
    }
    if (!ok) ++bad;
  }
  check(bad == 0, "文件里没有交错/截断的行（终端会有，文件不会）");

  set_env("LPP_LOG_FILE", path.c_str());
  check(datatools::logging::logFileFromEnv() == path,
        "logFileFromEnv 读到 LPP_LOG_FILE");
  clear_env("LPP_LOG_FILE");
  check(datatools::logging::logFileFromEnv().empty(),
        "未设置时 logFileFromEnv 为空（= 不写文件）");

  datatools::logging::closeLogFile();
  check(!datatools::logging::FileSink::instance().isOpen(),
        "closeLogFile 后已关闭（免得影响后续用例）");
  std::filesystem::remove(path, ec);
}

}  // namespace

int main() {
  test_basic_format();
  test_stream_syntax();
  test_logf_keeps_printf_precision();
  test_sink();
  test_concurrent_sinks();
  test_env_filter();
  test_file_sink();

  if (g_failed == 0) {
    LOGF(I, "[logging] PASS (%d checks)", g_total);
    return 0;
  }
  LOGF(E, "[logging] FAIL (%d/%d checks failed)", g_failed, g_total);
  return 1;
}
