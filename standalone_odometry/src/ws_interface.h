// SPDX-License-Identifier: MIT
// @file ws_interface.h
// @brief WebSocket interface using Boost.Beast (replaces websocketpp).
#ifndef STANDALONE_WS_INTERFACE_H_
#define STANDALONE_WS_INTERFACE_H_

#include <atomic>
#include <chrono>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include <boost/asio.hpp>
#include <boost/beast.hpp>
#include <boost/beast/websocket.hpp>
#include <glog/logging.h>

#include "common/math_utils.hpp"
#include "common/pcl_types.h"
#include "common/sensor_types.hpp"
#include "common/trajectory_saver.hpp"
#include "common/pcd_saver.hpp"
#include "core/slam/backend/backend.h"
#include "core/slam/frontend/KILO.h"
#include "preprocess/lidar_processing.h"

namespace beast = boost::beast;
namespace websocket = beast::websocket;
namespace net = boost::asio;
using tcp = net::ip::tcp;

namespace legkilo {

// Forward declaration (outside class to avoid nested name)
class ViewerSlamInterface;

class WsInterface {
   public:
    /// Reconnection configuration
    struct RetryConfig {
        int max_retries = 10;
        std::chrono::seconds retry_delay{3};
        std::chrono::seconds retry_delay_max{30};
        bool use_exponential_backoff = true;
    };

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    WsInterface(ViewerSlamInterface* viewer_interface);
    ~WsInterface();

    void init(const std::string& config_file);
    void run();
    void stopSlam();
    void stop();

    bool isSlamStopped() const { return slam_stopped_.load(std::memory_order_acquire); }
    bool isConnected() const { return connected_.load(std::memory_order_acquire); }
    int getRetryCount() const { return retry_count_.load(std::memory_order_acquire); }

    void feedLidarData(double begin_time, double end_time, CloudPtr cloud);
    void feedImuData(double timestamp, const Eigen::Vector3d& acc, const Eigen::Vector3d& gyr);

    void connectAndLoop(const std::string& ws_url);
    void setRetryConfig(const RetryConfig& config) { retry_config_ = config; }

   private:
    void connectOnce(const std::string& host, const std::string& port);
    void handleWebSocketMessage(const std::string& payload);
    void handleLidarFrameProto(const std::string& payload);
    void handleImuDataProto(const std::string& payload);
    bool initParamAndReset(const std::string& config_file);
    bool syncPackage();
    void writeTrajectory(double end_time, const Eigen::Vector3d& pos, const Eigen::Matrix3d& rot);
    void savePointCloud(const CloudPtr& cloud_world);

    // Core SLAM
    std::unique_ptr<LidarProcessing> lidar_processing_;
    std::unique_ptr<KILO> kilo_;
    std::unique_ptr<Backend> backend_;
    ViewerSlamInterface* viewer_interface_ = nullptr;

    // Boost.Beast WebSocket
    std::unique_ptr<net::io_context> ioc_;
    std::unique_ptr<websocket::stream<tcp::socket>> ws_stream_;

    // Connection state
    std::atomic<bool> connected_{false};
    // 服务端主动干净关闭连接（close frame）= 数据流发送完毕，不应重连
    std::atomic<bool> server_closed_{false};
    std::atomic<int> retry_count_{0};
    RetryConfig retry_config_;

    // Data queues (thread-safe) - stores (begin_time, end_time, cloud)
    std::deque<std::tuple<double, double, CloudPtr>> lidar_queue_;
    std::deque<common::ImuData> imu_queue_;
    std::mutex queue_mutex_;

    // Cached measure group for SLAM
    common::MeasGroup measure_;
    std::atomic<bool> data_available_{false};

    // Result savers
    std::unique_ptr<TrajectorySaver> traj_saver_;
    std::unique_ptr<PcdSaver> pcd_saver_;

    std::atomic_bool slam_stopped_{false};
};

}  // namespace legkilo

#endif  // STANDALONE_WS_INTERFACE_H_
