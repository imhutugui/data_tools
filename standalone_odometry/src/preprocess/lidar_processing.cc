// SPDX-License-Identifier: MIT
// @file lidar_processing.cc
// @brief Lidar data processing - ROS-independent version.
#include "preprocess/lidar_processing.h"

namespace legkilo {

LidarProcessing::LidarProcessing(LidarProcessing::Config config) : config_(config) {
    LOG(INFO) << "Lidar Processing (standalone) is Constructed";
    min_range2_ = config_.min_range_ * config_.min_range_;
    max_range2_ = config_.max_range_ * config_.max_range_;
}

LidarProcessing::~LidarProcessing() { LOG(INFO) << "Lidar Processing (standalone) is Destructed"; }

void LidarProcessing::processRaw(const CloudConstPtr& raw_cloud, double stamp, common::LidarScan& lidar_scan) {
    if (!raw_cloud || raw_cloud->empty()) return;

    switch (config_.lidar_type_) {
        case common::LidarType::VEL:
            processVelodyne(raw_cloud, stamp, config_.time_scale_, lidar_scan);
            break;
        case common::LidarType::OUSTER:
            processOuster(raw_cloud, stamp, config_.time_scale_, lidar_scan);
            break;
        case common::LidarType::HESAI:
            processHesai(raw_cloud, stamp, config_.time_scale_, lidar_scan);
            break;
        case common::LidarType::KITTI:
            processKitti(raw_cloud, stamp, lidar_scan);
            break;
        case common::LidarType::LIVOX:
            // Livox (CustomMsg) 的每点时间为相对扫描起点的偏移，与机械式雷达一致，
            // 直接复用 Velodyne 的相对时间处理（time_scale 负责单位换算）。
            processVelodyne(raw_cloud, stamp, config_.time_scale_, lidar_scan);
            break;
        default:
            LOG(ERROR) << "Lidar Type is Not Currently Available: " << static_cast<int>(config_.lidar_type_);
            break;
    }
}

void LidarProcessing::processVelodyne(const CloudConstPtr& raw_cloud, double stamp, double time_scale,
                                       common::LidarScan& lidar_scan) {
    lidar_scan.cloud_.reset(new PointCloudType());

    auto [min_it, max_it] =
        std::minmax_element(raw_cloud->points.begin(), raw_cloud->points.end(),
                            [](const PointType& a, const PointType& b) { return a.curvature < b.curvature; });

    double first_point_time = time_scale * static_cast<double>(min_it->curvature);
    double last_point_time = time_scale * static_cast<double>(max_it->curvature);

    lidar_scan.lidar_begin_time_ = stamp + first_point_time;
    lidar_scan.lidar_end_time_ = stamp + last_point_time;

    int cloud_size = raw_cloud->points.size();
    lidar_scan.cloud_->points.reserve(cloud_size);

    for (int i = 0; i < cloud_size; ++i) {
        const auto& pt = raw_cloud->points[i];
        if ((i % config_.filter_num_) || rangeCheck(pt)) continue;
        if (nanCheck(pt)) continue;
        double cur_point_time = time_scale * static_cast<double>(pt.curvature);
        PointType new_pt = pt;
        new_pt.curvature = std::round((cur_point_time - first_point_time) * 500.0) / 500.0;
        lidar_scan.cloud_->points.push_back(new_pt);
    }
}

void LidarProcessing::processOuster(const CloudConstPtr& raw_cloud, double stamp, double time_scale,
                                     common::LidarScan& lidar_scan) {
    lidar_scan.cloud_.reset(new PointCloudType());

    auto [min_it, max_it] =
        std::minmax_element(raw_cloud->points.begin(), raw_cloud->points.end(),
                            [](const PointType& a, const PointType& b) { return a.curvature < b.curvature; });

    double first_point_time = time_scale * static_cast<double>(min_it->curvature);
    double last_point_time = time_scale * static_cast<double>(max_it->curvature);

    lidar_scan.lidar_begin_time_ = stamp + first_point_time;
    lidar_scan.lidar_end_time_ = stamp + last_point_time;

    int cloud_size = raw_cloud->points.size();
    lidar_scan.cloud_->points.reserve(cloud_size);

    for (int i = 0; i < cloud_size; ++i) {
        const auto& pt = raw_cloud->points[i];
        if ((i % config_.filter_num_) || rangeCheck(pt)) continue;
        if (nanCheck(pt)) continue;
        double cur_point_time = time_scale * static_cast<double>(pt.curvature);
        PointType new_pt = pt;
        new_pt.curvature = std::round((cur_point_time - first_point_time) * 500.0) / 500.0;
        lidar_scan.cloud_->points.push_back(new_pt);
    }
}

void LidarProcessing::processHesai(const CloudConstPtr& raw_cloud, double stamp, double time_scale,
                                    common::LidarScan& lidar_scan) {
    lidar_scan.cloud_.reset(new PointCloudType());

    auto [min_it, max_it] =
        std::minmax_element(raw_cloud->points.begin(), raw_cloud->points.end(),
                            [](const PointType& a, const PointType& b) { return a.curvature < b.curvature; });

    double first_point_time = time_scale * static_cast<double>(min_it->curvature);
    double last_point_time = time_scale * static_cast<double>(max_it->curvature);

    lidar_scan.lidar_begin_time_ = first_point_time;  // Hesai uses absolute timestamps
    lidar_scan.lidar_end_time_ = last_point_time;

    int cloud_size = raw_cloud->points.size();
    lidar_scan.cloud_->points.reserve(cloud_size);

    for (int i = 0; i < cloud_size; ++i) {
        const auto& pt = raw_cloud->points[i];
        if ((i % config_.filter_num_) || rangeCheck(pt)) continue;
        if (nanCheck(pt)) continue;
        double cur_point_time = time_scale * static_cast<double>(pt.curvature);
        PointType new_pt = pt;
        new_pt.curvature = std::round((cur_point_time - first_point_time) * 500.0) / 500.0;
        lidar_scan.cloud_->points.push_back(new_pt);
    }
}

void LidarProcessing::processKitti(const CloudConstPtr& raw_cloud, double stamp, common::LidarScan& lidar_scan) {
    lidar_scan.cloud_.reset(new PointCloudType());

    static constexpr double kScanPeriod = 0.1;
    static constexpr double kVerticalAngleOffsetRad = 0.205 * M_PI / 180.0;
    static constexpr double kAxisNormEps = 1e-12;
    static const Eigen::Vector3d kZAxis(0.0, 0.0, 1.0);
    bool if_calib = true;

    const size_t cloud_size = raw_cloud->points.size();

    lidar_scan.lidar_begin_time_ = stamp;
    lidar_scan.lidar_end_time_ = stamp;

    lidar_scan.cloud_->points.reserve(cloud_size);

    for (size_t i = 0; i < cloud_size; ++i) {
        const auto& pt = raw_cloud->points[i];
        if ((i % config_.filter_num_) || rangeCheck(pt)) { continue; }
        if (nanCheck(pt)) { continue; }

        PointType q;
        q.x = pt.x;
        q.y = pt.y;
        q.z = pt.z;

        // KISS-ICP style KITTI scan correction:
        if (if_calib) {
            const Eigen::Vector3d p(static_cast<double>(q.x), static_cast<double>(q.y), static_cast<double>(q.z));
            const Eigen::Vector3d rotation_vec = p.cross(kZAxis);
            const double axis_norm = rotation_vec.norm();
            if (axis_norm > kAxisNormEps) {
                const Eigen::Vector3d axis = rotation_vec / axis_norm;
                const Eigen::AngleAxisd aa(kVerticalAngleOffsetRad, axis);
                const Eigen::Vector3d p_corr = aa * p;
                q.x = static_cast<float>(p_corr.x());
                q.y = static_cast<float>(p_corr.y());
                q.z = static_cast<float>(p_corr.z());
            }
        }

        q.intensity = pt.intensity;
        q.curvature = 0.0f;
        lidar_scan.cloud_->points.push_back(q);
    }

    lidar_scan.cloud_->width = static_cast<uint32_t>(lidar_scan.cloud_->points.size());
    lidar_scan.cloud_->height = 1;
    lidar_scan.cloud_->is_dense = false;
}

}  // namespace legkilo
