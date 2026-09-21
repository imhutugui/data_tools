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

int main()
{
    std::printf("[subprocess_integration] SKIP: POSIX-only test "
                "(fork/exec/waitpid/sigaction)\n");
    return 77;
}

#else  // !_WIN32

#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

// Paths to example executables (relative to build/ directory root)
static const char * BROADCASTER = "./examples/tf2_broadcaster_example";
static const char * LISTENER = "./examples/tf2_listener_example";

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
      std::cout << "  PASS: " << name << std::endl;
      passed++;
    } else {
      std::cout << "  FAIL: " << name << std::endl;
      failed++;
    }
  };

  std::cout << "\n============================================" << std::endl;
  std::cout << "Subprocess ZMQ Integration Test" << std::endl;
  std::cout << "(fork+exec: separate OS processes)" << std::endl;
  std::cout << "============================================" << std::endl;

  // Verify executables exist before trying to launch them
  check(executableExists(BROADCASTER),
        std::string("Broadcaster executable exists: ") + BROADCASTER);
  check(executableExists(LISTENER),
        std::string("Listener executable exists: ") + LISTENER);

  if (!executableExists(BROADCASTER) || !executableExists(LISTENER)) {
    std::cerr << "\nERROR: Missing executables. Build the project first." << std::endl;
    std::cerr << "  cd build && make -j$(nproc)" << std::endl;
    return 1;
  }

  // ==============================================================
  // Launch broadcaster as a separate process
  // ==============================================================
  std::cout << "\n--- Launching broadcaster process ---" << std::endl;

  pid_t broadcaster_pid = fork();
  if (broadcaster_pid == -1) {
    std::cerr << "FATAL: fork() failed for broadcaster" << std::endl;
    return 1;
  }

  if (broadcaster_pid == 0) {
    // ---- CHILD PROCESS: Broadcaster ----
    // Small delay to let parent set up before broadcast starts
    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    // Replace this process with the broadcaster executable
    // The broadcaster runs forever publishing map->base_link transforms
    execlp(BROADCASTER, BROADCASTER, static_cast<char *>(nullptr));

    // If exec returns, it failed
    std::cerr << "FATAL: Failed to exec broadcaster: " << strerror(errno) << std::endl;
    _exit(1);
  }

  std::cout << "  Broadcaster PID: " << broadcaster_pid << std::endl;
  std::cout << "  Waiting for broadcaster to bind ZMQ socket..." << std::endl;

  // Give the broadcaster time to bind its PUB socket before starting listener
  // (child sleeps 200ms then execs; parent gives 500ms total)
  std::this_thread::sleep_for(std::chrono::milliseconds(500));

  // Verify the broadcaster process started successfully (didn't fail exec)
  {
    int bcast_status = 0;
    pid_t bcast_result = waitpid(broadcaster_pid, &bcast_status, WNOHANG);
    if (bcast_result == broadcaster_pid) {
      std::cerr << "ERROR: Broadcaster process exited prematurely (status="
                << bcast_status << ")" << std::endl;
      // The listener hasn't been launched yet, no cleanup needed for it
      kill(broadcaster_pid, SIGKILL);
      waitpid(broadcaster_pid, nullptr, 0);
      return 1;
    }
    std::cout << "  Broadcaster process is alive" << std::endl;
  }

  // ==============================================================
  // Launch listener as a separate process with stdout captured
  // ==============================================================
  std::cout << "\n--- Launching listener process ---" << std::endl;

  // Create a pipe to capture listener's stdout
  int listener_stdout[2];
  if (pipe(listener_stdout) == -1) {
    std::cerr << "FATAL: pipe() failed" << std::endl;
    kill(broadcaster_pid, SIGTERM);
    waitpid(broadcaster_pid, nullptr, 0);
    return 1;
  }

  pid_t listener_pid = fork();
  if (listener_pid == -1) {
    std::cerr << "FATAL: fork() failed for listener" << std::endl;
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
    execlp(LISTENER, LISTENER, static_cast<char *>(nullptr));

    // If exec returns, it failed
    std::cerr << "FATAL: Failed to exec listener: " << strerror(errno) << std::endl;
    _exit(1);
  }

  std::cout << "  Listener PID: " << listener_pid << std::endl;
  std::cout << "  Waiting up to " << LISTENER_TIMEOUT_SEC
            << "s for listener to finish..." << std::endl;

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
    std::cout << "  Listener timed out after " << LISTENER_TIMEOUT_SEC << "s" << std::endl;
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
  std::cout << "\n--- Cleaning up ---" << std::endl;
  std::cout << "  Killing broadcaster (PID " << broadcaster_pid << ")..." << std::endl;
  kill(broadcaster_pid, SIGTERM);
  std::this_thread::sleep_for(std::chrono::milliseconds(200));
  kill(broadcaster_pid, SIGKILL);
  waitpid(broadcaster_pid, nullptr, 0);
  std::cout << "  Broadcaster terminated." << std::endl;

  // ==============================================================
  // Verify listener output
  // ==============================================================
  std::cout << "\n--- Listener Output ---" << std::endl;
  std::cout << listener_output << std::endl;
  std::cout << "--- End Listener Output ---" << std::endl;

  std::cout << "\n--------------------------------------------" << std::endl;
  std::cout << "Test Results" << std::endl;
  std::cout << "--------------------------------------------" << std::endl;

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
      std::cout << "  [debug] Translation line: \"" << line << "\"" << std::endl;

      // Find the first number in the line (skip leading whitespace \n and spaces)
      size_t colon_pos = line.find(':');
      size_t num_start = line.find_first_of("-0123456789",
        colon_pos != std::string::npos ? colon_pos + 1 : 0);
      if (num_start != std::string::npos) {
        size_t num_end = line.find_first_not_of("-0123456789.", num_start);
        if (num_end == std::string::npos) num_end = line.length();
        std::string x_str = line.substr(num_start, num_end - num_start);
        double x_val = std::stod(x_str);
        std::cout << "  [debug] x value: " << x_val << std::endl;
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
  std::cout << "\n============================================" << std::endl;
  std::cout << "Subprocess Integration Test Results: "
            << passed << " passed, " << failed << " failed" << std::endl;
  std::cout << "============================================" << std::endl;

  return failed > 0 ? 1 : 0;
}

#endif  // !_WIN32
