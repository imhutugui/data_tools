/**
 * subprocess_integration_test.cpp
 *
 * End-to-end integration test that launches tf2_broadcaster_example and
 * tf2_listener_example as SEPARATE OS-LEVEL PROCESSES using fork() + exec().
 *
 * This tests the actual inter-process communication path:
 *   - Independent address spaces (different process memories)
 *   - Real ZMQ PUB/SUB socket communication across processes
 *   - Protobuf serialization/deserialization across process boundaries
 *   - Independent ZMQ context initialization in each process
 *
 * Unlike the thread-based zmq_integration_test, this validates that
 * the full binary executables work correctly when run standalone.
 */

#include <cerrno>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <string>
#include <thread>


#if defined(_WIN32)

// Windows 没有 fork()/exec()/waitpid()，本测试的重型 POSIX 依赖无法简单移植。
// 这里显式跳过（退出码 77，与 tests/run_tests.py 的 skip 约定一致），
// 而不是把 target 从构建里摘掉——保证 `xmake build` 在三平台都完整通过，
// 同时“跳过”这件事是可见的，不会被误当成通过。
#include <cstdio>
#include "datatools_logging.hpp"   // LOGF（此前靠其它头文件的传递包含，脆弱）

int main()
{
    LOGF(I, "[subprocess_integration] SKIP: POSIX-only test "
                "(fork/exec/waitpid/sigaction)");
    return 77;
}

#else  // !_WIN32

#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>
#include "datatools_logging.hpp"

// 可执行文件定位：构建产物布局与构建器相关 —— CMake 是 build/examples/，
// xmake 是 build/<plat>/<arch>/release/ 平铺目录（测试与示例同目录）。
// 用 /proc/self/exe 解析本测试可执行文件所在目录，再拼接示例名，
// 从任意工作目录启动都能找到被测进程。
static std::string examplePath(const char * name)
{
  char buf[4096];
  ssize_t n = readlink("/proc/self/exe", buf, sizeof(buf) - 1);
  std::string dir = ".";
  if (n > 0) {
    buf[n] = '\0';
    std::string self(buf);
    size_t slash = self.find_last_of('/');
    dir = (slash == std::string::npos) ? std::string(".") : self.substr(0, slash);
  }
  return dir + "/" + name;
}
static std::string BROADCASTER_PATH = examplePath("tf2_broadcaster_example");
static std::string LISTENER_PATH = examplePath("tf2_listener_example");

// Maximum time to wait for listener to finish
static const int LISTENER_TIMEOUT_SEC = 15;

// Signal handler for alarm-based timeout
static volatile sig_atomic_t timeout_expired = 0;
extern "C" void handle_alarm(int /*sig*/)
{
  timeout_expired = 1;
}

// Read all available data from a file descriptor until EOF
static std::string readAll(int fd)
{
  std::string result;
  char buf[4096];
  ssize_t n;
  while ((n = read(fd, buf, sizeof(buf) - 1)) > 0) {
    buf[n] = '\0';
    result += buf;
  }
  return result;
}

// Check if an executable exists and is executable
static bool executableExists(const std::string & path)
{
  return access(path.c_str(), X_OK) == 0;
}

int main()
{
  int passed = 0;
  int failed = 0;

  auto check = [&](bool condition, const std::string & name) {
    if (condition) {
      LOG(I, "  PASS: " << name);
      passed++;
    } else {
      LOG(E, "  FAIL: " << name);
      failed++;
    }
  };

  LOG(I, "============================================");
  LOG(I, "Subprocess ZMQ Integration Test");
  LOG(I, "(fork+exec: separate OS processes)");
  LOG(I, "============================================");

  // Verify executables exist before trying to launch them
  check(executableExists(BROADCASTER_PATH),
        std::string("Broadcaster executable exists: ") + BROADCASTER_PATH);
  check(executableExists(LISTENER_PATH),
        std::string("Listener executable exists: ") + LISTENER_PATH);

  if (!executableExists(BROADCASTER_PATH) || !executableExists(LISTENER_PATH)) {
    LOG(E, "\nERROR: Missing executables. Build the project first.");
    LOG(E, "  xmake build -y");
    return 1;
  }

  // ==============================================================
  // Launch broadcaster as a separate process
  // ==============================================================
  LOG(I, "--- Launching broadcaster process ---");

  pid_t broadcaster_pid = fork();
  if (broadcaster_pid == -1) {
    LOG(E, "FATAL: fork() failed for broadcaster");
    return 1;
  }

  if (broadcaster_pid == 0) {
    // ---- CHILD PROCESS: Broadcaster ----
    // Small delay to let parent set up before broadcast starts
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // Replace this process with the broadcaster executable
    // The broadcaster runs forever publishing map->base_link transforms
    execlp(BROADCASTER_PATH.c_str(), BROADCASTER_PATH.c_str(), static_cast<char *>(nullptr));

    // If exec returns, it failed
    LOG(E, "FATAL: Failed to exec broadcaster: " << strerror(errno));
    _exit(1);
  }

  LOG(I, "  Broadcaster PID: " << broadcaster_pid);
  LOG(I, "  Waiting for broadcaster to bind ZMQ socket...");

  // Give the broadcaster time to bind its PUB socket before starting listener
  // (child sleeps 200ms then execs; parent gives 500ms total)
  std::this_thread::sleep_for(std::chrono::milliseconds(500));

  // Verify the broadcaster process started successfully (didn't fail exec)
  {
    int bcast_status = 0;
    pid_t bcast_result = waitpid(broadcaster_pid, &bcast_status, WNOHANG);
    if (bcast_result == broadcaster_pid) {
      LOG(E, "ERROR: Broadcaster process exited prematurely (status=" << bcast_status << ")");
      // The listener hasn't been launched yet, no cleanup needed for it
      kill(broadcaster_pid, SIGKILL);
      waitpid(broadcaster_pid, nullptr, 0);
      return 1;
    }
    LOG(I, "  Broadcaster process is alive");
  }

  // ==============================================================
  // Launch listener as a separate process with stdout captured
  // ==============================================================
  LOG(I, "--- Launching listener process ---");

  // Create a pipe to capture listener's stdout
  int listener_stdout[2];
  if (pipe(listener_stdout) == -1) {
    LOG(E, "FATAL: pipe() failed");
    kill(broadcaster_pid, SIGTERM);
    waitpid(broadcaster_pid, nullptr, 0);
    return 1;
  }

  pid_t listener_pid = fork();
  if (listener_pid == -1) {
    LOG(E, "FATAL: fork() failed for listener");
    close(listener_stdout[0]);
    close(listener_stdout[1]);
    kill(broadcaster_pid, SIGTERM);
    waitpid(broadcaster_pid, nullptr, 0);
    return 1;
  }

  if (listener_pid == 0) {
    // ---- CHILD PROCESS: Listener ----
    // Redirect stdout to the pipe write end
    dup2(listener_stdout[1], STDOUT_FILENO);
    close(listener_stdout[0]);   // Close unused read end
    close(listener_stdout[1]);   // dup2'd version remains open

    // Replace this process with the listener executable
    // The listener runs ~50 iterations (10 seconds) then exits
    execlp(LISTENER_PATH.c_str(), LISTENER_PATH.c_str(), static_cast<char *>(nullptr));

    // If exec returns, it failed
    LOG(E, "FATAL: Failed to exec listener: " << strerror(errno));
    _exit(1);
  }

  LOG(I, "  Listener PID: " << listener_pid);
  LOG(I, "  Waiting up to " << LISTENER_TIMEOUT_SEC << "s for listener to finish...");

  // ---- PARENT PROCESS ----
  // Close write end of pipe (only children should write)
  close(listener_stdout[1]);

  // Set up alarm for timeout to prevent hanging
  struct sigaction sa;
  sa.sa_handler = handle_alarm;
  sigemptyset(&sa.sa_mask);
  sa.sa_flags = 0;
  sigaction(SIGALRM, &sa, nullptr);

  alarm(LISTENER_TIMEOUT_SEC);

  // Wait for listener to exit (it has a built-in ~10s loop)
  int listener_status = 0;
  pid_t wait_result = waitpid(listener_pid, &listener_status, 0);

  // Cancel alarm
  alarm(0);

  bool listener_timed_out = false;
  if (wait_result == -1 && timeout_expired) {
    LOG(I, "  Listener timed out after " << LISTENER_TIMEOUT_SEC << "s");
    listener_timed_out = true;
    kill(listener_pid, SIGTERM);
    // Give it a moment, then force kill
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    kill(listener_pid, SIGKILL);
    waitpid(listener_pid, nullptr, 0);
    listener_status = -1;
  }

  // Read all of listener's stdout from the pipe
  std::string listener_output = readAll(listener_stdout[0]);
  close(listener_stdout[0]);

  // ==============================================================
  // Clean up: kill broadcaster (it runs forever)
  // ==============================================================
  LOG(I, "--- Cleaning up ---");
  LOG(I, "  Killing broadcaster (PID " << broadcaster_pid << ")...");
  kill(broadcaster_pid, SIGTERM);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  kill(broadcaster_pid, SIGKILL);
  waitpid(broadcaster_pid, nullptr, 0);
  LOG(I, "  Broadcaster terminated.");

  // ==============================================================
  // Verify listener output
  // ==============================================================
  LOG(I, "--- Listener Output ---");
  LOG(I, listener_output);
  LOG(I, "--- End Listener Output ---");

  LOG(I, "--------------------------------------------");
  LOG(I, "Test Results");
  LOG(I, "--------------------------------------------");

  // Test 1: Listener should have exited normally (not timed out)
  check(!listener_timed_out,
        "Listener process did not time out");

  // Test 2: Listener exited with status 0
  if (WIFEXITED(listener_status)) {
    int exit_code = WEXITSTATUS(listener_status);
    check(exit_code == 0,
          "Listener process exited with code 0 (got " + std::to_string(exit_code) + ")");
  } else if (listener_status != -1) {
    check(false, "Listener process did not exit normally (status=" +
                   std::to_string(listener_status) + ")");
  }

  // Test 3: Listener printed the startup message
  check(listener_output.find("Listening for transforms") != std::string::npos,
        "Listener printed startup message");

  // Test 4: Listener received at least one transform
  check(listener_output.find("Got transform") != std::string::npos,
        "Listener received at least one transform (slow-joiner handled)");

  // Test 5: Listener printed translation data with non-initial value
  // The broadcaster starts at x=0.0 and increments by 0.1 every 100ms.
  // After 500ms delay + ~500ms for ZMQ connect + retries, it should
  // have received a transform with x > 0.
  {
    // Look for "Translation: x.y" pattern in the output
    // The listener prints "  Translation: 0.5, 0, 0"
    bool found_positive_x = false;
    std::string search_for = "Translation:";
    size_t pos = listener_output.find(search_for);
    if (pos != std::string::npos) {
      // Extract the line
      size_t line_start = listener_output.rfind('\n', pos);
      if (line_start == std::string::npos) line_start = 0;
      size_t line_end = listener_output.find('\n', pos);
      if (line_end == std::string::npos) line_end = listener_output.length();
      std::string line = listener_output.substr(line_start, line_end - line_start);
      LOG(I, "  [debug] Translation line: \"" << line << "\"");

      // Find the first number in the line (skip leading whitespace \n and spaces)
      size_t colon_pos = line.find(':');
      size_t num_start = line.find_first_of("-0123456789",
        colon_pos != std::string::npos ? colon_pos + 1 : 0);
      if (num_start != std::string::npos) {
        size_t num_end = line.find_first_not_of("-0123456789.", num_start);
        if (num_end == std::string::npos) num_end = line.length();
        std::string x_str = line.substr(num_start, num_end - num_start);
        double x_val = std::stod(x_str);
        LOG(I, "  [debug] x value: " << x_val);
        // The lookupTransform returns the inverse, so x can be negative.
        // Check that the absolute value is non-zero (i.e., transform was updated).
        found_positive_x = (std::abs(x_val) > 0.001);
      }
    }
    check(found_positive_x,
          "Listener received non-zero translation (broadcaster was publishing)");

  }

  // Test 6: Listener printed rotation data
  check(listener_output.find("Rotation:") != std::string::npos,
        "Listener printed rotation data");

  // ==============================================================
  // Summary
  // ==============================================================
  LOG(I, "============================================");
  LOG(I, "Subprocess Integration Test Results: " << passed << " passed, " << failed << " failed");
  LOG(I, "============================================");

  return failed > 0 ? 1 : 0;
}

#endif  // !_WIN32
