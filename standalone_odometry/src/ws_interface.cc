// SPDX-License-Identifier: MIT
// @file ws_interface.cc
// @brief WebSocket interface using Boost.Beast (protobuf version with reconnect).
#include "ws_interface.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <functional>
#include <iomanip>
#include <sstream>
#include <thread>

#include <boost/asio/connect.hpp>
#include <boost/beast/core.hpp>
#include <boost/beast/websocket.hpp>
#include <boost/beast/version.hpp>
#include <glog/logging.h>

#include "common/timer_utils.hpp"
#include "common/yaml_helper.hpp"
#include "core/slam/frontend/KILO.h"
#include "interface/common/options.h"
#include "preprocess/lidar_processing.h"
#include "sensor_msgs/msg/PointCloud2.pb.h"
#include "sensor_msgs/msg/Imu.pb.h"
#include "std_msgs/msg/Header.pb.h"

// Message type constants (1 byte prefix) - must match datatools WsBackend
// New format: [8B timestamp_ns][1B msg_type][protobuf payload]
namespace {
constexpr uint8_t kMsgLidarFrame = 0x01;
constexpr uint8_t kMsgImuData = 0x02;
constexpr uint8_t kMsgSensorBundle = 0x03;
}  // namespace

namespace legkilo {

WsInterface::WsInterface(ViewerSlamInterface* viewer_interface)
    : viewer_interface_(viewer_interface) {
    LOG(INFO) << "WebSocket Interface (Boost.Beast) is being Constructed";
}

WsInterface::~WsInterface() {
    LOG(INFO) << "WebSocket Interface is being Destructed";
    this->stop();
}

bool WsInterface::initParamAndReset(const std::string& config_file) {
    YamlHelper yaml_helper(config_file);

    options::FLAG_EXIT.store(false);

    options::kLidarTopic = yaml_helper.get<std::string>("lidar_topic");
    options::kSensorType = common::parseSensorType(yaml_helper.get<std::string>("sensor_type"));
    options::kRedundancy = yaml_helper.get<bool>("redundancy", false);
    if (options::useImu()) {
        options::kImuTopic = yaml_helper.get<std::string>("imu_topic");
    }

    kilo_ = std::make_unique<KILO>(config_file);
    backend_ = std::make_unique<Backend>(config_file);
    backend_->setViewerInterface(viewer_interface_);
    backend_->start();

    LidarProcessing::Config lidar_process_config;
    lidar_process_config.min_range_ = yaml_helper.get<float>("min_range", 0.1f);
    lidar_process_config.max_range_ = yaml_helper.get<float>("max_range", 100.0f);
    lidar_process_config.filter_num_ = yaml_helper.get<int>("filter_num", 1);
    lidar_process_config.time_scale_ = yaml_helper.get<double>("time_scale");
    lidar_process_config.lidar_type_ = static_cast<common::LidarType>(yaml_helper.get<int>("lidar_type"));
    lidar_processing_ = std::make_unique<LidarProcessing>(lidar_process_config);

    traj_saver_ = std::make_unique<TrajectorySaver>();
    pcd_saver_ = std::make_unique<PcdSaver>(100, 0.1);

    return true;
}

void WsInterface::init(const std::string& config_file) {
    this->initParamAndReset(config_file);
}

void WsInterface::feedLidarData(double begin_time, double end_time, CloudPtr cloud) {
    if (!cloud || cloud->empty()) return;
    if (slam_stopped_.load(std::memory_order_acquire)) return;

    std::lock_guard<std::mutex> lk(queue_mutex_);
    lidar_queue_.emplace_back(begin_time, end_time, cloud);
    data_available_.store(true, std::memory_order_release);
}

void WsInterface::feedImuData(double timestamp, const Eigen::Vector3d& acc, const Eigen::Vector3d& gyr) {
    if (slam_stopped_.load(std::memory_order_acquire)) return;

    // Double-check IMU data validity
    if (!acc.allFinite() || !gyr.allFinite()) {
        LOG_EVERY_N(WARNING, 100) << "feedImuData: Skipping NaN/Inf IMU at t=" << timestamp;
        return;
    }

    std::lock_guard<std::mutex> lk(queue_mutex_);
    common::ImuData imu;
    imu.timestamp = timestamp;
    imu.acc = acc;
    imu.gyr = gyr;
    imu_queue_.push_back(imu);
    data_available_.store(true, std::memory_order_release);
}

bool WsInterface::syncPackage() {
    std::lock_guard<std::mutex> lk(queue_mutex_);

    if (options::useLidarOnly()) {
        if (lidar_queue_.empty()) return false;
        const auto& [lb, le, lc] = lidar_queue_.front();
        measure_.lidar_scan_.cloud_ = lc;
        measure_.lidar_scan_.lidar_end_time_ = le;
        measure_.imus_.clear();
        measure_.kin_imus_.clear();
        lidar_queue_.pop_front();
        return true;
    }

    if (lidar_queue_.empty()) return false;

    auto& [lidar_begin, lidar_end, lidar_cloud] = lidar_queue_.front();
    measure_.lidar_scan_.cloud_ = lidar_cloud;
    measure_.lidar_scan_.lidar_begin_time_ = lidar_begin;
    measure_.lidar_scan_.lidar_end_time_ = lidar_end;
    measure_.kin_imus_.clear();
    measure_.imus_.clear();
    while (!imu_queue_.empty() && imu_queue_.front().timestamp < lidar_end) {
        measure_.imus_.push_back(imu_queue_.front());
        imu_queue_.pop_front();
    }
    lidar_queue_.pop_front();
    return true;
}

void WsInterface::writeTrajectory(double end_time, const Eigen::Vector3d& pos, const Eigen::Matrix3d& rot) {
    traj_saver_->write(end_time, rot, pos);
}

void WsInterface::savePointCloud(const CloudPtr& cloud_world) {
    if (!cloud_world || cloud_world->empty()) return;
    pcd_saver_->save(cloud_world);
}

void WsInterface::run() {
    if (slam_stopped_.load(std::memory_order_acquire)) return;
    if (!data_available_.load(std::memory_order_acquire)) return;
    if (!this->syncPackage()) {
        data_available_.store(false, std::memory_order_release);
        return;
    }

    ProcessResult process_result = kilo_->process(measure_);
    LOG_EVERY_N(INFO, 20) << process_result;
    if (!process_result.valid) return;

    const double end_time = measure_.lidar_scan_.lidar_end_time_;
    backend_->addFrame(process_result.cloud_body,
                       makeIsometry3d(kilo_->getRotImu(), kilo_->getPosImu()),
                       end_time, process_result.match_types);

    CloudPtr cloud_world = process_result.cloud_world;
    this->writeTrajectory(end_time, kilo_->getPosImu(), kilo_->getRotImu());
    this->savePointCloud(cloud_world);
}

// ---------------------------------------------------------------------------
// Protobuf message handlers
// ---------------------------------------------------------------------------

void WsInterface::handleLidarFrameProto(const std::string& payload) {
    // datatools WsBackend 使用标准 ROS2 proto，二进制 blob 格式为 PointField 描述 + 打包数据
    sensor_msgs::msg::pb::PointCloud2 pcl_msg;
    if (!pcl_msg.ParseFromString(payload)) {
        LOG(WARNING) << "Failed to parse PointCloud2 protobuf";
        return;
    }

    double begin_time = pcl_msg.header().stamp().sec()
                       + pcl_msg.header().stamp().nanosec() * 1e-9;

    // 解析 PointField 布局，从二进制 blob 中提取 x/y/z/intensity/time_offset
    const std::string& blob = pcl_msg.data();
    uint32_t point_step = pcl_msg.point_step();
    int n = (int)(blob.size() / point_step);
    if (n == 0) return;

    // 构建字段查找表
    int x_off = -1, y_off = -1, z_off = -1, intensity_off = -1, time_off = -1;
    for (int i = 0; i < (int)pcl_msg.fields_size(); ++i) {
        const auto& pf = pcl_msg.fields(i);
        if (pf.name() == "x") x_off = pf.offset();
        else if (pf.name() == "y") y_off = pf.offset();
        else if (pf.name() == "z") z_off = pf.offset();
        else if (pf.name() == "intensity") intensity_off = pf.offset();
        else if (pf.name() == "time" || pf.name() == "time_offset") time_off = pf.offset();
    }

    auto read_f32 = [&](int byte_off) -> float {
        if (byte_off < 0 || byte_off + 4 > (int)blob.size()) return 0.0f;
        float val;
        std::memcpy(&val, blob.data() + byte_off, 4);
        return val;
    };

    CloudPtr cloud(new PointCloudType());
    cloud->points.reserve(n);
    for (int i = 0; i < n; ++i) {
        int base = i * point_step;
        PointType pt;
        pt.x = read_f32(base + x_off);
        pt.y = read_f32(base + y_off);
        pt.z = read_f32(base + z_off);
        pt.intensity = read_f32(base + intensity_off);
        pt.curvature = read_f32(base + time_off);
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
            LOG_EVERY_N(WARNING, 1000) << "Skipping NaN/Inf point at index " << i
                << ": (" << pt.x << ", " << pt.y << ", " << pt.z << ")";
            continue;
        }
        cloud->points.push_back(pt);
    }
    LOG(INFO) << "Lidar frame (std ROS2): " << n << " raw -> " << cloud->size() << " valid points";
    cloud->width = static_cast<uint32_t>(n);
    cloud->height = 1;
    cloud->is_dense = false;

    common::LidarScan lidar_scan;
    lidar_processing_->processRaw(cloud, begin_time, lidar_scan);
    feedLidarData(lidar_scan.lidar_begin_time_, lidar_scan.lidar_end_time_, lidar_scan.cloud_);
}

void WsInterface::handleImuDataProto(const std::string& payload) {
    // datatools WsBackend 使用标准 ROS2 proto
    sensor_msgs::msg::pb::Imu imu_msg;
    if (!imu_msg.ParseFromString(payload)) {
        LOG(WARNING) << "Failed to parse Imu protobuf";
        return;
    }
    double timestamp = imu_msg.header().stamp().sec()
                     + imu_msg.header().stamp().nanosec() * 1e-9;
    Eigen::Vector3d acc(imu_msg.linear_acceleration().x(),
                       imu_msg.linear_acceleration().y(),
                       imu_msg.linear_acceleration().z());
    Eigen::Vector3d gyr(imu_msg.angular_velocity().x(),
                       imu_msg.angular_velocity().y(),
                       imu_msg.angular_velocity().z());

    // Validate IMU data - skip NaN/Inf values
    if (!acc.allFinite() || !gyr.allFinite()) {
        LOG_EVERY_N(WARNING, 100) << "Skipping IMU with NaN/Inf values at t=" << timestamp
            << ": acc=(" << acc.transpose() << "), gyr=(" << gyr.transpose() << ")";
        return;
    }

    feedImuData(timestamp, acc, gyr);
}

void WsInterface::handleWebSocketMessage(const std::string& payload) {
    if (payload.empty()) {
        LOG(WARNING) << "Empty WebSocket message";
        return;
    }
    uint8_t msg_type = static_cast<uint8_t>(payload[0]);
    std::string proto_payload = payload.substr(1);

    switch (msg_type) {
        case kMsgLidarFrame:
            handleLidarFrameProto(proto_payload);
            break;
        case kMsgImuData:
            handleImuDataProto(proto_payload);
            break;
        case kMsgSensorBundle:
            LOG(INFO) << "SensorBundle received (not yet implemented)";
            break;
        default:
            LOG(WARNING) << "Unknown message type: " << static_cast<int>(msg_type);
            break;
    }
}

// ---------------------------------------------------------------------------
// Boost.Beast WebSocket client with reconnection
// ---------------------------------------------------------------------------

void WsInterface::connectOnce(const std::string& host, const std::string& port) {
    connected_.store(false, std::memory_order_release);
    server_closed_.store(false, std::memory_order_release);
    ws_stream_.reset();
    ioc_.reset();

    try {
        ioc_ = std::make_unique<net::io_context>();

        // Resolve the hostname
        tcp::resolver resolver(*ioc_);
        auto const results = resolver.resolve(host, port);

        // Create and connect the socket
        ws_stream_ = std::make_unique<websocket::stream<tcp::socket>>(*ioc_);
        auto& socket = ws_stream_->next_layer();
        net::connect(socket, results.begin(), results.end());

        // Perform WebSocket handshake
        ws_stream_->handshake(host, "/");
        connected_.store(true, std::memory_order_release);
        LOG(INFO) << "WebSocket connected to " << host << ":" << port;

        // Read loop
        beast::flat_buffer buffer;
        while (!options::FLAG_EXIT.load(std::memory_order_acquire) &&
               !slam_stopped_.load(std::memory_order_acquire)) {
            buffer.clear();
            beast::error_code ec;

            // Read a binary message
            ws_stream_->read(buffer, ec);

            if (ec == beast::websocket::error::closed) {
                // 服务端发来 close frame = 数据流结束（离线回放场景）。
                // 视为正常完成，交由外层停止 SLAM 并落盘结果，不再重连。
                LOG(INFO) << "WebSocket connection closed by server";
                server_closed_.store(true, std::memory_order_release);
                break;
            }
            if (ec) {
                LOG(ERROR) << "WebSocket read error: " << ec.message();
                break;
            }

            // Process the message
            std::string payload = beast::buffers_to_string(buffer.data());
            handleWebSocketMessage(payload);
        }

        // Graceful close
        beast::error_code close_ec;
        ws_stream_->close(beast::websocket::close_code::normal, close_ec);
        if (close_ec && close_ec != beast::websocket::error::closed) {
            LOG(WARNING) << "WebSocket close error: " << close_ec.message();
        }

    } catch (const std::exception& e) {
        LOG(ERROR) << "WebSocket connection error: " << e.what();
    }

    connected_.store(false, std::memory_order_release);
    LOG(INFO) << "WebSocket client disconnected";
}

void WsInterface::connectAndLoop(const std::string& ws_url) {
    // Parse ws://host:port  or  host:port
    std::string host = ws_url;
    std::string port = "8765";
    std::string scheme = "ws";

    // Strip ws:// prefix
    auto ws_pos = host.find("ws://");
    if (ws_pos == 0) {
        host = host.substr(5);
    }

    // Split host:port
    auto colon_pos = host.rfind(':');
    if (colon_pos != std::string::npos && colon_pos > 0) {
        port = host.substr(colon_pos + 1);
        host = host.substr(0, colon_pos);
    }

    // Strip trailing /
    if (!host.empty() && host.back() == '/') {
        host.pop_back();
    }

    const RetryConfig& cfg = retry_config_;
    int retry_count = 0;

    LOG(INFO) << "WebSocket reconnection loop: " << host << ":" << port;
    LOG(INFO) << "Max retries: " << (cfg.max_retries < 0 ? "infinite" : std::to_string(cfg.max_retries))
              << ", base delay: " << cfg.retry_delay.count() << "s"
              << (cfg.use_exponential_backoff ? " (exponential backoff)" : "");

    while (true) {
        if (options::FLAG_EXIT.load(std::memory_order_acquire)) {
            LOG(INFO) << "Shutdown requested, exiting reconnect loop";
            break;
        }

        // 服务端干净关闭 = 回放数据流结束，完成后退出循环。
        // 等 LiDAR 队列排空（网络发送完 ≠ 处理完），否则尾部帧会被 clear() 丢弃。
        // 注意：尾部 IMU（晚于最后一帧 lidar_end）不会被 syncPackage 消费，属正常残留。
        if (server_closed_.load(std::memory_order_acquire)) {
            LOG(INFO) << "Server closed the stream: draining remaining data before finalizing SLAM";
            auto drain_deadline = std::chrono::steady_clock::now() + std::chrono::seconds(120);
            while (std::chrono::steady_clock::now() < drain_deadline) {
                if (options::FLAG_EXIT.load(std::memory_order_acquire)) break;
                size_t lidar_n = 0;
                {
                    std::lock_guard<std::mutex> lk(queue_mutex_);
                    lidar_n = lidar_queue_.size();
                }
                if (lidar_n == 0) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
            }
            // 宽限 0.5s 让主线程完成最后一帧的处理，再停止并落盘
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            LOG(INFO) << "Drain done, finalizing SLAM";
            this->stopSlam();
            break;
        }

        if (cfg.max_retries >= 0 && retry_count >= cfg.max_retries) {
            LOG(ERROR) << "Max retries (" << cfg.max_retries << ") reached. "
                       << "Could not connect to " << host << ":" << port;
            this->stopSlam();
            break;
        }

        if (retry_count > 0) {
            auto delay = cfg.retry_delay;
            if (cfg.use_exponential_backoff) {
                int64_t backoff_ms = cfg.retry_delay.count() * 1000LL * (1LL << (retry_count - 1));
                auto max_ms = std::chrono::duration_cast<std::chrono::milliseconds>(cfg.retry_delay_max).count();
                auto backoff = std::chrono::milliseconds(std::min(backoff_ms, max_ms));
                delay = std::chrono::duration_cast<std::chrono::seconds>(backoff);
                if (delay.count() < 1) delay = std::chrono::seconds(1);
            }

            LOG(INFO) << "Reconnecting in " << delay.count() << "s... (attempt "
                      << (retry_count + 1) << "/" << (cfg.max_retries < 0 ? "inf" : std::to_string(cfg.max_retries)) << ")";

            // Check FLAG_EXIT during sleep
            auto sleep_end = std::chrono::steady_clock::now() + delay;
            while (std::chrono::steady_clock::now() < sleep_end) {
                if (options::FLAG_EXIT.load(std::memory_order_acquire)) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }
            if (options::FLAG_EXIT.load(std::memory_order_acquire)) break;
        }

        retry_count_.store(retry_count, std::memory_order_release);
        connectOnce(host, port);
        // 连接成功（未因退出请求而结束）后重置重试计数：
        // 一次断线不应烧光整个 10 次重试预算
        if (!options::FLAG_EXIT.load(std::memory_order_acquire) &&
            !server_closed_.load(std::memory_order_acquire)) {
            retry_count = 0;
        }
        retry_count++;
    }

    ws_stream_.reset();
    ioc_.reset();
}

void WsInterface::stop() {
    options::FLAG_EXIT.store(true);

    // Close WebSocket stream to unblock read loop
    if (ws_stream_ && ws_stream_->is_open()) {
        beast::error_code ec;
        ws_stream_->close(beast::websocket::close_code::going_away, ec);
        if (ec && ec != beast::websocket::error::closed) {
            LOG(WARNING) << "Error closing WebSocket: " << ec.message();
        }
    }

    this->stopSlam();
}

void WsInterface::stopSlam() {
    if (slam_stopped_.exchange(true, std::memory_order_acq_rel)) return;

    {
        std::lock_guard<std::mutex> lk(queue_mutex_);
        lidar_queue_.clear();
        imu_queue_.clear();
    }

    if (backend_) {
        backend_->stop();
        LOG(INFO) << "Backend stopped";
    }

    if (traj_saver_) {
        traj_saver_->flush();
        LOG(INFO) << "Trajectory saved";
    }
}

}  // namespace legkilo
