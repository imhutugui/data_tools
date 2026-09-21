// SPDX-License-Identifier: MIT
// @file main.cc
// @brief Main entry point for standalone odometry (no ROS dependencies).
// 
// Usage:
//   standalone_odometry --config_file=config.yaml [--ws_url=ws://localhost:8765]
//
// The program connects to a WebSocket server that publishes lidar and IMU data
// as protocol buffer messages, runs SLAM odometry, and saves trajectory + point clouds.

#include <csignal>
#include <memory>
#include <string>
#include <thread>
#include <vector>

// 注意: 原文件在此包含 <getopt.h> 与 <unistd.h>，但代码并未使用 getopt/optarg/optind
// 等 POSIX 接口——命令行解析实际由 gflags 的 google::ParseCommandLineFlags 完成。
// 这两个头文件在 Windows/MSVC 下不存在，会直接导致编译失败，故移除。
// （本文件仅依赖 <csignal> 的 signal/SIGINT，属标准 C++，三平台通用。）

#include <glog/logging.h>
#include <pcl/console/print.h>

#include "common/glog_utils.hpp"
#include "common/timer_utils.hpp"
#include "ws_interface.h"

// Viewer is optional - only include when IRIDESCENCE_VIEWER is enabled
// The SLAM system can run without a graphical viewer

DEFINE_string(config_file, "config/config_lio.yaml", "Path to the YAML config file");
DEFINE_string(ws_url, "ws://localhost:8765", "WebSocket server URL");

namespace {
volatile std::sig_atomic_t shutdown_requested = 0;
}

void sigHandle(int sig) { shutdown_requested = 1; }

int main(int argc, char** argv) {
    // Parse command line arguments
    google::ParseCommandLineFlags(&argc, &argv, true);

    signal(SIGINT, sigHandle);
    pcl::console::setVerbosityLevel(pcl::console::L_ERROR);

    std::unique_ptr<legkilo::Logging> logging =
        std::make_unique<legkilo::Logging>(argc, argv, "logs", 20);

    if (FLAGS_config_file.empty()) {
        LOG(ERROR) << "YAML configuration file path not provided. Use --config_file=<path>.";
        return -1;
    }

    LOG(INFO) << "Standalone Odometry starting...";
    LOG(INFO) << "Config file: " << FLAGS_config_file;
    LOG(INFO) << "WebSocket URL: " << FLAGS_ws_url;

    // Initialize WebSocket interface (no viewer needed for headless operation)
    auto ws_interface = std::make_unique<legkilo::WsInterface>(nullptr);
    ws_interface->init(FLAGS_config_file);

    // Start WebSocket client in a separate thread
    std::thread ws_thread([&ws_interface]() {
        ws_interface->connectAndLoop(FLAGS_ws_url);
    });

    LOG(INFO) << "Standalone Odometry Node Starts";

    // Main loop
    constexpr double kRunningHz = 100.0;
    constexpr double kIdleHz = 10.0;
    const auto running_period = std::chrono::duration<double>(1.0 / kRunningHz);
    const auto idle_period = std::chrono::duration<double>(1.0 / kIdleHz);

    while (!shutdown_requested && !ws_interface->isSlamStopped()) {
        ws_interface->run();

        if (ws_interface->isSlamStopped()) {
            std::this_thread::sleep_for(idle_period);
        } else {
            std::this_thread::sleep_for(running_period);
        }
    }

    // Wait for WebSocket thread to finish
    if (ws_thread.joinable()) {
        ws_thread.join();
    }

    ws_interface->stop();
    ws_interface.reset();

    LOG(INFO) << "Standalone Odometry Node Ends";

    legkilo::Timer::logAllAverTime();
    logging->flushLogFiles();

    return 0;
}
