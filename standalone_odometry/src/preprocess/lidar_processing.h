// SPDX-License-Identifier: MIT
// @file lidar_processing.h
// @brief Lidar data processing - ROS-independent version.
#ifndef STANDALONE_LIDAR_PROCESSING_H_
#define STANDALONE_LIDAR_PROCESSING_H_

#include <memory>

#include <glog/logging.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "common/pcl_types.h"
#include "common/sensor_types.hpp"

namespace legkilo {

// Custom point structures for different lidar formats
// (point fields needed for RAW PointCloud2 binary parsing)
// Note: Custom point structs (velodyne_ros::Point, etc.) are not needed here
// because the standalone version receives pre-processed point clouds via protobuf WebSocket,
// not raw PointCloud2 binary data. The lidar type specific time extraction is done
// in processRaw() by reading the curvature field that was populated during protobuf parsing.
//
// The original legkilo code requires these for pcl::fromROSMsg() which is ROS-dependent.
// We use processRaw() instead which takes a pre-built PCL point cloud.

class LidarProcessing {
   public:
    struct Config {
        float min_range_ = 0.1f;
        float max_range_ = 100.0f;
        int filter_num_ = 1;
        double time_scale_ = 1.0;
        common::LidarType lidar_type_ = common::LidarType::VEL;
    };

    explicit LidarProcessing(Config config);
    ~LidarProcessing();

    common::LidarType getLidarType() const { return config_.lidar_type_; }
    Config getConfig() const { return config_; }

    // Process a PCL point cloud with timestamp directly (ROS-free version).
    // The input cloud should have x, y, z, intensity fields.
    // time_field_name: "time" (velodyne), "t" (ouster), "timestamp" (hesai), or "" (kitti, uses scan_period)
    // stamp: the reference timestamp (e.g., header stamp from MCAP)
    // time_scale: scale factor applied to time field values
    void processRaw(const CloudConstPtr& raw_cloud, double stamp, common::LidarScan& lidar_scan);

   private:
    void processVelodyne(const CloudConstPtr& raw_cloud, double stamp, double time_scale,
                         common::LidarScan& lidar_scan);
    void processOuster(const CloudConstPtr& raw_cloud, double stamp, double time_scale,
                       common::LidarScan& lidar_scan);
    void processHesai(const CloudConstPtr& raw_cloud, double stamp, double time_scale,
                      common::LidarScan& lidar_scan);
    void processKitti(const CloudConstPtr& raw_cloud, double stamp, common::LidarScan& lidar_scan);

    template <typename T>
    inline bool rangeCheck(const T& pt) const {
        const float sq_dist = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
        return (sq_dist < min_range2_) || (sq_dist > max_range2_);
    }

    template <typename T>
    inline bool nanCheck(const T& pt) const {
        return std::isnan(pt.x) || std::isnan(pt.y) || std::isnan(pt.z);
    }

    Config config_;
    float min_range2_ = 0.0f;
    float max_range2_ = 0.0f;
};

}  // namespace legkilo

#endif  // STANDALONE_LIDAR_PROCESSING_H_
